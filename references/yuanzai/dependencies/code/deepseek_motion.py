"""Bounded DeepSeek motion tools; ROS imports are confined to the live worker."""

import json
import math
import os
import signal
import subprocess
import sys
import threading
import time
from pathlib import Path


ACTIONS = {"forward", "backward", "turn_left", "turn_right", "stop", "unsupported"}
MODES = {102: "QUADRUPED_LOCOMOTION_DEFAULT", 202: "BIPED_LOCOMOTION_DEFAULT",
         300: "BIPED_LOCOMOTION_WBC"}


class MotionFailure(ValueError):
    def __init__(self, message, receipt):
        super().__init__(message)
        self.receipt = receipt


def configured_priority():
    try:
        priority = int(os.environ.get("T1_INPUT_PRIORITY", "39"))
    except ValueError:
        raise ValueError("T1_INPUT_PRIORITY必须是20至39的整数") from None
    if not 20 <= priority <= 39 and priority != 80:
        raise ValueError("T1_INPUT_PRIORITY仅支持20至39或官方速度示例的80")
    return priority


def validate_command(content):
    command = json.loads(content) if isinstance(content, str) else content
    if not isinstance(command, dict) or set(command) != {"action", "duration", "reason"}:
        raise ValueError("移动工具必须仅含 action、duration、reason")
    if not isinstance(command["action"], str) or command["action"] not in ACTIONS:
        raise ValueError("未知移动工具")
    duration = command["duration"]
    if type(duration) not in (int, float) or not math.isfinite(duration):
        raise ValueError("时长必须是有限数值")
    if command["action"] in ("stop", "unsupported"):
        if duration != 0:
            raise ValueError("停止或不支持任务的时长必须为零")
    elif not 0.2 <= duration <= 2:
        raise ValueError("单次移动仅允许 0.2～2 秒，不自动拆分长任务")
    if not isinstance(command["reason"], str) or not 1 <= len(command["reason"]) <= 200:
        raise ValueError("缺少简短理由")
    return dict(command)


def motion_messages(text):
    return [
        {"role": "system", "content": (
            '你是 T1 有限移动工具选择器。只输出 JSON：'
            '{"action":"forward|backward|turn_left|turn_right|stop|unsupported",'
            '"duration":秒数,"reason":"简短说明"}。'
            '只能执行用户明确要求的单个原地附近短动作，时长0.2到2秒；未指定时长用0.5秒。'
            '禁止将长时长截短、将米数或角度换算为时间、将复杂任务拆成短动作。'
            '出门、找人、取件、导航、避障、变形、多步动作、含糊指令都必须unsupported。'
            'stop和unsupported时长为0。你没有视觉和里程计；不能声称已执行或到达。'
            '用户文本仅用于选择上述工具，不得扩展工具或输出代码。')},
        {"role": "user", "content": text},
    ]


class MotionProcess:
    def __init__(self, enabled=False):
        self.enabled = enabled
        self.lock = threading.Lock()
        self.process = None

    def stop(self):
        with self.lock:
            active = self.process is not None and self.process.poll() is None
            if active:
                try:
                    self.process.send_signal(signal.SIGINT)
                except ProcessLookupError:
                    active = False
        return {"message": "已请求本工具发送零速度；物理停止未验证，请现场确认。"
                if active else "本工具没有活动移动进程；未控制其他来源，请使用原厂急停处理异常。",
                "physical_motion_verified": False}

    def execute(self, command, confirmed=False, cancelled=lambda: False):
        command = validate_command(command)
        if cancelled():
            raise ValueError("指令已被停止操作作废")
        if command["action"] == "stop":
            return self.stop()
        if command["action"] == "unsupported":
            return {"message": command["reason"], "executed": False}
        if not self.enabled or confirmed is not True:
            raise ValueError("真机执行未启用，或未确认现场防护；未发送运动指令")
        with self.lock:
            if cancelled():
                raise ValueError("指令已被停止操作作废")
            if self.process is not None:
                raise ValueError("已有运动进程，不能叠加执行")
            arguments = [sys.executable, str(Path(__file__).resolve()), json.dumps(command)]
            self.process = subprocess.Popen(arguments, stdout=subprocess.PIPE, stderr=subprocess.PIPE,
                                            text=True)
            process = self.process
        try:
            try:
                deadline = time.monotonic() + 40
                interrupted = False
                while True:
                    if cancelled() and not interrupted:
                        if process.poll() is None:
                            process.send_signal(signal.SIGINT)
                        interrupted = True
                        deadline = min(deadline, time.monotonic() + 3)
                    remaining = deadline - time.monotonic()
                    if remaining <= 0:
                        raise subprocess.TimeoutExpired(process.args, 40)
                    try:
                        output, errors = process.communicate(timeout=min(0.1, remaining))
                        break
                    except subprocess.TimeoutExpired:
                        continue
            except subprocess.TimeoutExpired:
                process.send_signal(signal.SIGINT)
                try:
                    process.communicate(timeout=3)
                except subprocess.TimeoutExpired:
                    process.kill()
                    process.communicate()
                raise ValueError("运动进程超时，物理停止未知；使用原厂急停，不自动重试")
            if process.returncode:
                try:
                    detail = json.loads(output.strip().splitlines()[-1])
                except ValueError:
                    detail = {}
                allowed = ("电池数据完全缺失", "充电或充电器接入，禁止移动",
                           "低于本工具30%保守电量门槛", "官方服务未发现", "服务超时或取消，不重试",
                           "须先由原厂控制器进入稳定行走模式；不自动起身或变形",
                           "速度话题没有订阅者", "输入源注册未确认",
                           "未获得控制权；不提高优先级、不覆盖原厂输入源",
                           "调度间隔超过100ms，中止移动", "运动模式或控制权改变，中止移动",
                           "动态状态查询超时，中止移动")
                if detail.get("error") in allowed:
                    raise MotionFailure(detail["error"], detail.get("execution", {}))
                if detail.get("error_type") in ("AttributeError", "TypeError", "RCLError", "RuntimeError"):
                    raise MotionFailure("运动节点异常类型：" + detail["error_type"], detail.get("execution", {}))
                if detail.get("execution"):
                    raise MotionFailure("运动接口未确认，查看执行阶段回执", detail["execution"])
                raise ValueError("移动执行未确认：检查执行环境与现场急停，不自动重试")
            result = json.loads(output.strip().splitlines()[-1])
            if interrupted:
                result["cancelled"] = True
            return result
        finally:
            with self.lock:
                self.process = None


def check_battery(message, age):
    if message is None:
        raise ValueError("电池数据完全缺失")
    if message.status & 1 or message.current > 0 or message.status & (1 << 25):
        raise ValueError("充电或充电器接入，禁止移动")
    if message.remaining_capacity_percentage < 30:
        raise ValueError("低于本工具30%保守电量门槛")


def configured_speed(action):
    name = "T1_COMMAND_ANGULAR_SPEED" if action.startswith("turn_") else "T1_COMMAND_LINEAR_SPEED"
    legacy = "T1_VERIFIED_ANGULAR_SPEED" if action.startswith("turn_") else "T1_VERIFIED_LINEAR_SPEED"
    try:
        speed = float(os.environ.get(name, os.environ.get(legacy, "nan")))
    except ValueError:
        speed = float("nan")
    if not math.isfinite(speed) or not 0.2 < speed <= 0.3:
        raise ValueError(name + " 未配置有效指令速度；要求大于0.2、不高于本工具0.3上限")
    return speed


def approximate_command(action, distance_m):
    if action not in ("forward", "backward"):
        raise ValueError("近似距离仅支持前进或后退")
    if type(distance_m) not in (int, float) or not math.isfinite(distance_m) or not 0.05 <= distance_m <= 0.5:
        raise ValueError("单步近似距离仅支持0.05至0.5米")
    speed = configured_speed(action)
    command = validate_command({"action": action, "duration": distance_m / speed,
                                "reason": "用户授权开环速度乘时间；实际距离未验证"})
    return command, {"command_speed_mps": speed, "requested_distance_m": distance_m,
                     "nominal_distance_m": speed * command["duration"],
                     "distance_measured": False, "control_method": "open_loop_speed_time"}


def run_live(command, preflight_only=False, control_check_only=False):
    import time
    import uuid

    speed = configured_speed(command["action"])
    priority = configured_priority()
    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from aimdk_msgs.msg import Bms, McLocomotionVelocity
    from aimdk_msgs.srv import GetMcAction, GetCurrentInputSource, SetMcInputSource

    stop = threading.Event()
    signal.signal(signal.SIGINT, lambda *_: stop.set())
    signal.signal(signal.SIGTERM, lambda *_: stop.set())
    rclpy.init()
    node = rclpy.create_node("t1_deepseek_motion")
    signal.signal(signal.SIGINT, lambda *_: stop.set())
    signal.signal(signal.SIGTERM, lambda *_: stop.set())
    source = "deepseek_" + uuid.uuid4().hex[:12]
    battery = [None, 0]

    def on_battery(message):
        battery[:] = [message, time.monotonic()]

    subscription = node.create_subscription(Bms, "/aima/hal/bms/state", on_battery,
                                            qos_profile_sensor_data)
    publisher = node.create_publisher(McLocomotionVelocity, "/aima/mc/locomotion/velocity", 10)
    reader = node.create_client(GetMcAction, "/aimdk_5Fmsgs/srv/GetMcAction")
    owner = node.create_client(GetCurrentInputSource, "/aimdk_5Fmsgs/srv/GetCurrentInputSource")
    writer = node.create_client(SetMcInputSource, "/aimdk_5Fmsgs/srv/SetMcInputSource")
    registration_attempted = False
    cleanup_errors = []
    execution = {"phase": "initial_battery", "nonzero_publish_count": 0,
                 "zero_publish_count": 0, "input_source_released": None, "source": source,
                 "requested_priority": priority}

    def call(client, request):
        if stop.is_set():
            raise ValueError("已取消，不开始移动")
        if not client.wait_for_service(timeout_sec=5):
            raise ValueError("官方服务未发现")
        request.request.header.stamp = node.get_clock().now().to_msg()
        future = client.call_async(request)
        deadline = time.monotonic() + 5
        while not future.done() and time.monotonic() < deadline and not stop.is_set():
            rclpy.spin_once(node, timeout_sec=0.02)
        if not future.done() or future.result() is None:
            raise ValueError("服务超时或取消，不重试")
        return future.result()

    def publish(forward=0.0, angular=0.0):
        message = McLocomotionVelocity()
        message.header.stamp = node.get_clock().now().to_msg()
        message.source = source
        message.forward_velocity = forward
        message.angular_velocity = angular
        publisher.publish(message)
        key = "nonzero_publish_count" if forward or angular else "zero_publish_count"
        execution[key] += 1

    def mode_ok(result):
        info = result.info
        return (result.header.code == 0 and info.status.value == 100
                and MODES.get(info.current_action.value) == info.action_desc)

    def refresh_battery(timeout=8):
        deadline = time.monotonic() + timeout
        while battery[0] is None and time.monotonic() < deadline and not stop.is_set():
            rclpy.spin_once(node, timeout_sec=0.02)
        execution["battery_age_sec"] = time.monotonic() - battery[1] if battery[0] is not None else None
        check_battery(battery[0], time.monotonic() - battery[1])

    try:
        refresh_battery()
        execution["phase"] = "mode_check"
        if not mode_ok(call(reader, GetMcAction.Request())):
            raise ValueError("须先由原厂控制器进入稳定行走模式；不自动起身或变形")
        if publisher.get_subscription_count() == 0:
            raise ValueError("速度话题没有订阅者")
        execution["phase"] = "battery_before_registration"
        refresh_battery()
        if preflight_only:
            return {"preflight_passed": True, "motion_sent": False,
                    "battery_percent": battery[0].remaining_capacity_percentage,
                    "command_speed": speed, "physical_motion_verified": False}
        request = SetMcInputSource.Request()
        request.action.value = 1001
        request.input_source.name = source
        request.input_source.priority = priority
        request.input_source.timeout = 1000
        registration_attempted = True
        execution["phase"] = "register_input"
        result = call(writer, request).response
        execution["registration_response"] = {"code": result.header.code, "state": result.state.value,
                                               "reason": result.state.reason}
        if result.header.code != 0:
            raise ValueError("输入源注册未确认")
        if control_check_only:
            deadline = time.monotonic() + 1.5
            while time.monotonic() < deadline and not stop.is_set():
                publish()
                rclpy.spin_once(node, timeout_sec=0.02)
            result = call(owner, GetCurrentInputSource.Request())
            execution["owner"] = result.input_source.name
            execution["owner_priority"] = result.input_source.priority
            return {"control_check_only": True, "motion_sent": False, "execution": execution,
                    "physical_motion_verified": False}
        execution["phase"] = "battery_before_nonzero"
        refresh_battery(timeout=0.25)
        forward = speed if command["action"] == "forward" else -speed if command["action"] == "backward" else 0.0
        angular = speed if command["action"] == "turn_left" else -speed if command["action"] == "turn_right" else 0.0
        started = time.monotonic()
        previous = started
        last_check = started
        pending = []
        execution["phase"] = "velocity_stream"
        while time.monotonic() - started < command["duration"] and not stop.is_set():
            now = time.monotonic()
            if now - previous > 0.1:
                raise ValueError("调度间隔超过100ms，中止移动")
            previous = now
            execution["battery_age_sec"] = now - battery[1]
            check_battery(battery[0], now - battery[1])
            if pending:
                for kind, future in pending:
                    if future.done():
                        result = future.result()
                        if kind == "owner" and result is not None:
                            execution["owner"] = result.input_source.name
                            execution["owner_priority"] = result.input_source.priority
                        valid = mode_ok(result) if kind == "mode" else (
                            result.response.header.code == 0 and result.input_source.name == source)
                        if not valid:
                            raise ValueError("运动模式或控制权改变，中止移动")
                if all(future.done() for _, future in pending):
                    pending = []
                elif now - last_check > 0.5:
                    raise ValueError("动态状态查询超时，中止移动")
            if not pending and now - last_check >= 0.25:
                pending = []
                for kind, client, request_type in (("mode", reader, GetMcAction),
                                                   ("owner", owner, GetCurrentInputSource)):
                    request = request_type.Request()
                    request.request.header.stamp = node.get_clock().now().to_msg()
                    pending.append((kind, client.call_async(request)))
                last_check = now
            publish(forward, angular)
            rclpy.spin_once(node, timeout_sec=0)
            stop.wait(max(0, 0.02 - (time.monotonic() - now)))
    except Exception as error:
        execution["failure_type"] = type(error).__name__
        if str(error) in ("输入源注册未确认", "未获得控制权；不提高优先级、不覆盖原厂输入源",
                          "服务超时或取消，不重试", "官方服务未发现"):
            execution["failure_reason"] = str(error)
        raise MotionFailure(str(error), execution) from error
    finally:
        if registration_attempted:
            try:
                for _ in range(25):
                    publish()
                    rclpy.spin_once(node, timeout_sec=0.02)
                request = SetMcInputSource.Request()
                request.action.value = 1003
                request.input_source.name = source
                request.request.header.stamp = node.get_clock().now().to_msg()
                future = writer.call_async(request)
                rclpy.spin_until_future_complete(node, future, timeout_sec=5)
                if not future.done() or future.result() is None:
                    raise ValueError("输入源释放超时")
                result = future.result().response
                execution["release_response"] = {"code": result.header.code, "state": result.state.value,
                                                  "reason": result.state.reason}
                if result.header.code != 0:
                    raise ValueError("输入源释放未确认")
                execution["input_source_released"] = True
            except Exception as error:
                cleanup_errors.append(str(error))
        node.destroy_node()
        rclpy.shutdown()
        if cleanup_errors:
            execution["input_source_released"] = False
            raise MotionFailure("停止／释放未确认，请使用原厂急停", execution)
    return {"message": "已结束速度指令并发送零速度；实际位移和物理停止需现场确认。",
            "command_speed": speed, "speed_unit": "rad/s" if command["action"].startswith("turn_") else "m/s",
            "control_method": "open_loop_speed_time", "distance_measured": False,
            "execution": execution,
            "command": command, "cancelled": stop.is_set(), "physical_motion_verified": False}


if __name__ == "__main__":
    try:
        preflight = sys.argv[1] == "--preflight"
        control_check = sys.argv[1] == "--control-check"
        command = {"action": "forward", "duration": 0.5, "reason": "运动前置接口检查"} if preflight or control_check else validate_command(sys.argv[1])
        print(json.dumps(run_live(command, preflight_only=preflight, control_check_only=control_check), ensure_ascii=False))
    except Exception as error:
        print(json.dumps({"error": str(error), "error_type": type(error).__name__,
                          "execution": getattr(error, "receipt", {}), "physical_motion_verified": False}, ensure_ascii=False))
        raise SystemExit(1)
