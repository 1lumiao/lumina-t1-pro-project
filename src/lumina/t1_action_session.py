"""Run correlated Codex actions through one persistent T1 execution session."""
import json
import queue
import sys
import threading
import time
from pathlib import Path
from uuid import uuid4

from .t1_dialogue_model import REQUEST_ID, json_bytes, write_packet
from .t1_factory_tools import TOOLS, FactoryTools, validate_parameters
from .t1_motion_modes import CUSTOM_UPPER, WBC

DIRECT_TOOLS = {tool: spec for tool, spec in TOOLS.items() if tool not in ("wait", "navigate_to_stop")}
DIRECT_TOOLS["observe"] = {"parameters": {}, "purpose": "采集本次同帧 RGB-D 与可用的原厂地图位姿"}
UPPER_TOOLS = {"upper_joint", "upper_pose", "upper_release", "preset_motion"}
TERMINAL = {"completed", "cancelled", "failed", "stop_unconfirmed", "interrupted"}
LEASE_S = 15


def upper_stop_receipt(state, dispatched):
    receipt = state.get("last_action") or {}
    feedback = state.get("feedback", {})
    result = {"status": state["status"], "stop_confirmed": receipt.get("stop_confirmed") is True,
              "stopped_ns": receipt.get("stopped_ns"), "error": receipt.get("stop_error"),
              "motion_frames": feedback.get("motion_frames", 0)}
    if "upper_hold" in feedback:
        result["upper_hold"] = feedback["upper_hold"]
    if "upper_release" in receipt:
        result["upper_release"] = receipt["upper_release"]
    elif dispatched and result["motion_frames"] and feedback.get("mode") == CUSTOM_UPPER:
        result["upper_release"] = {"released": False, "error": "运控板仍在原厂自定义上肢模式"}
    return result


def validate_dispatch(command):
    tool, parameters = command["tool"], command["parameters"]
    if tool not in DIRECT_TOOLS:
        raise ValueError("该工具不属于直接控制，请使用现有地图或示教入口")
    if tool == "observe":
        if parameters != {}:
            raise ValueError("observe 使用空 JSON 对象")
    else:
        validate_parameters(tool, parameters)


class ActionSession:
    def __init__(self, run_id, mode, cue, backend_factory, *, revision=1):
        self.run_id, self.mode, self.cue = run_id, mode, cue
        self.lock = threading.RLock()
        self.cancel = threading.Event()
        self.revision = revision
        self.active = self.last = self.next_cue = None
        self.commands = {}
        self.status = "awaiting_decision"
        self.cancel_requested = False
        self.backend = backend_factory(self.cancel)
        self.worker = None
        self.last_feedback = {}

    def snapshot(self):
        with self.lock:
            try:
                feedback = self.backend.feedback()
            except (RuntimeError, OSError) as error:
                feedback = {**self.last_feedback, "feedback_error": str(error)}
            else:
                self.last_feedback = feedback
            return {"run_id": self.run_id, "mode": self.mode, "status": self.status,
                    "revision": self.revision, "cue": self.cue, "active": self.active,
                    "pending_revision": self.next_cue, "last_action": self.last,
                    "cancel_requested": self.cancel_requested, "feedback": feedback,
                    "sampled_ns": time.time_ns()}

    def request(self, command):
        with self.lock:
            action = command["action"]
            command_id = command.get("id")
            if action == "status":
                return self.snapshot()
            if action not in ("dispatch", "modify", "stop", "finish"):
                raise ValueError("未知控制请求")
            if not isinstance(command_id, str) or not REQUEST_ID.fullmatch(command_id):
                raise ValueError("控制请求需要唯一编号")
            retry_stop = action == "stop" and self.stop_needs_recovery()
            if command_id in self.commands:
                if self.commands[command_id] != command:
                    raise ValueError("同一编号不能提交不同请求")
                if not retry_stop:
                    return {**self.snapshot(), "accepted_id": command_id, "duplicate": True}
            if self.status in TERMINAL and not retry_stop:
                raise ValueError("本次控制已进入终态")
            if action in ("dispatch", "finish") and (
                    command.get("revision") != self.revision or self.status != "awaiting_decision"):
                raise ValueError("当前阶段不能派发，先读取同一运行的最新回执和修订号")
            if action == "dispatch":
                validate_dispatch(command)
                tool, parameters = command["tool"], command["parameters"]
                self.active = {"id": command_id, "tool": tool, "parameters": parameters,
                               "reason": command.get("reason"), "revision": self.revision,
                               "accepted_ns": time.time_ns(), "phase": "accepted"}
                self.status = "tool_received"
                self.start_worker(self.execute, self.active)
            elif action == "modify":
                cue = command["cue"]
                if not isinstance(cue, str) or not cue.strip() or self.status in ("stopping", "finishing"):
                    raise ValueError("当前无法修改指令")
                if self.active:
                    self.next_cue = cue.strip()
                    self.status = "revising"
                    self.cancel.set()
                else:
                    self.cue, self.revision = cue.strip(), self.revision + 1
            elif action == "stop":
                already_stopping = self.status in ("stopping", "finishing")
                self.cancel_requested = True
                self.next_cue = None
                self.cancel.set()
                self.status = "stopping"
                if not self.active and not already_stopping:
                    self.start_worker(self.stop_idle)
            else:
                if not self.last or self.last.get("revision") != self.revision or self.last["status"] != "verified":
                    raise ValueError("本轮还没有可支撑完成的执行回执")
                if self.backend.has_upper_control():
                    self.status = "finishing"
                    self.start_worker(self.finish)
                else:
                    self.status = "completed"
            self.commands[command_id] = command
            return {**self.snapshot(), "accepted_id": command_id}

    def start_worker(self, target, *args):
        self.worker = threading.Thread(target=target, args=args, daemon=True)
        self.worker.start()

    def execute(self, active):
        with self.lock:
            self.active = {**active, "phase": "executing", "started_ns": time.time_ns()}
            if self.status == "tool_received":
                self.status = "executing"
        receipt = {}
        try:
            result = self.backend.dispatch(active["tool"], active["parameters"])
            receipt = {"status": "verified" if result.get("verified") is True else "unverified", "result": result}
        except Exception as error:
            receipt = {"status": "interrupted" if self.cancel.is_set() else "failed",
                       "error": f"{type(error).__name__}: {error}"}
            if hasattr(error, "detail"):
                receipt["detail"] = error.detail
        with self.lock:
            needs_stop = self.cancel.is_set() or receipt["status"] == "failed"
            if not needs_stop:
                self.record_action(active, receipt)
                self.status = "awaiting_decision"
                return
            self.cancel.set()
            self.active = {**self.active, "phase": "confirming_stop"}
        stop = self.confirm_stop(active["tool"])
        with self.lock:
            if stop["stop_confirmed"] and not self.cancel_requested and self.next_cue is not None:
                self.record_action(active, {**receipt, **stop})
                self.cue, self.revision = self.next_cue, self.revision + 1
                self.next_cue = None
                self.cancel.clear()
                self.status = "awaiting_decision"
                return
            self.status = "stopping"
        release = self.release_upper()
        with self.lock:
            self.record_action(active, {**receipt, **stop, **release})
            self.status = ("stop_unconfirmed" if not stop["stop_confirmed"] else
                           "cancelled" if self.cancel_requested else "failed")

    def release_upper(self):
        try:
            receipt = self.backend.finish_upper_control()
        except Exception as error:
            receipt = {"released": False, "error": f"{type(error).__name__}: {error}"}
        return {"upper_release": receipt} if receipt is not None else {}

    def stop_needs_recovery(self):
        last = self.last or {}
        return self.status in TERMINAL and (
            last.get("stop_confirmed") is False or last.get("upper_release", {}).get("released") is False)

    def finish(self):
        release = self.release_upper()
        with self.lock:
            if not self.cancel_requested:
                self.last.update(release)
                self.status = "completed" if release.get("upper_release", {}).get("released") else "failed"
                return
        stop = self.confirm_stop(None)
        with self.lock:
            self.last.update(release, **stop)
            self.status = "cancelled" if stop["stop_confirmed"] else "stop_unconfirmed"

    def record_action(self, active, receipt):
        self.last = {**(self.active or active), **receipt, "ended_ns": time.time_ns()}
        self.active = None

    def confirm_stop(self, tool):
        try:
            return {"stop_confirmed": True, **self.backend.confirm_stop(tool)}
        except Exception as error:
            return {"stop_confirmed": False, "stop_error": f"{type(error).__name__}: {error}"}

    def stop_idle(self):
        unverified = self.last and self.last.get("status") == "unverified"
        stop = self.confirm_stop(self.last["tool"] if unverified else None)
        release = self.release_upper()
        with self.lock:
            self.last = {**(self.last or {}), **stop, **release}
            self.status = "cancelled" if stop["stop_confirmed"] else "stop_unconfirmed"

    def close(self):
        if self.status not in TERMINAL:
            self.request({"action": "stop", "id": uuid4().hex})
        if self.worker:
            self.worker.join()
        self.backend.close()


class FactoryBackend:
    def __init__(self, node, profile, cancel, folder):
        from .t1_visual_runtime import Robot
        self.robot = Robot(node, profile, True, cancel.is_set)
        self.tools = FactoryTools(self.robot)
        self.folder = folder
        self.navigation = None
        self.boot_id = Path("/proc/sys/kernel/random/boot_id").read_text().strip()
        self.observation = None
        self.observed_after_motion = False
        self.robot.start_background_feedback()
        self.joint_error = None
        self.joint_thread_stop = threading.Event()
        self.joint_thread = threading.Thread(target=self.poll_joints, daemon=True)
        self.joint_thread.start()

    def poll_joints(self):
        while not self.joint_thread_stop.is_set():
            try:
                self.tools.joints(wait=False)
                self.joint_error = None
            except (RuntimeError, ValueError, OSError) as error:
                self.joint_error = str(error)
            self.joint_thread_stop.wait(.08)

    def feedback(self):
        from .t1_visual_runtime import STATE
        robot = self.robot
        result = {"source": "factory", "motion_frames": robot.motion_frames, "upper_hold": self.tools.upper_status(),
                  "observation": self.observation}
        try:
            state = robot.fresh(STATE, .35)
            result.update(mode=state.action_info.action_desc, form=state.form_state.current_form,
                          moving=state.is_moving, fallen=state.is_fallen)
            self.tools.battery()
            result["state_ready"] = state.action_info.status.value == 100 and not state.is_fallen
        except RuntimeError as error:
            result.update(state_ready=False, state_error=str(error))
        try:
            result["odom_pose"] = robot.pose()
            result["odom_stamp_ns"] = robot.odom_stamp_ns()
        except RuntimeError as error:
            result["odom_error"] = str(error)
        joint = self.tools.current_joint_feedback()
        result.update(joint_feedback=joint, upper_ready=bool(result["state_ready"] and joint
                      and time.monotonic_ns() - joint["received_monotonic_ns"] <= 180_000_000
                      and -50_000_000 <= time.time_ns() - joint["source_ns"] <= 350_000_000
                      and result.get("form") == 2 and not result.get("moving")
                      and result.get("mode") in (WBC, CUSTOM_UPPER)
                      and "positions_rad" in joint and not self.joint_error and not robot.feedback_error),
                      joint_error=self.joint_error or robot.feedback_error)
        return result

    def dispatch(self, tool, parameters):
        if tool == "observe":
            from .t1_chat_control import capture_view
            from .t1_native_navigation import FactoryNavigation

            if self.navigation is None:
                self.navigation = FactoryNavigation(self.robot)
            folder = self.folder / ("observation_" + uuid4().hex)
            folder.mkdir()
            last_stamp = self.observation["capture_ns"] if self.observation else 0
            self.observation = capture_view(self.robot, self.navigation, folder,
                self.boot_id, after_ns=last_stamp)
            self.observed_after_motion = True
            return {"tool": tool, "verified": True, "observation": self.observation}
        if tool == "move_base" and not self.observed_after_motion:
            return {"tool": tool, "verified": False, "blocked": "先采集并查看本次动作前的环境观察"}
        if tool != "speak":
            self.observed_after_motion = False
        return self.tools.dispatch(tool, parameters)

    def has_hold(self):
        return bool(self.tools.upper_session_home is not None or self.tools.upper_status().get("holding"))

    def hold_completion(self, hold_id):
        hold = self.tools.upper_hold
        return hold.completion(hold_id) if hold is not None else None

    def has_upper_control(self):
        return self.tools.upper_control_active

    def finish_upper_control(self):
        return self.tools.finish_upper_control()

    def confirm_stop(self, tool):
        # A preset is managed by MC after acceptance. A base stillness result cannot certify its stop.
        if tool in ("preset_motion", "set_motion_mode", "transform"):
            raise RuntimeError("原厂受理后未提供该动作的取消终态")
        pose, stamp = self.robot.wait_until_still(confirm_cancel=True)
        result = {"stopped_ns": stamp, "stopped_odom_pose": pose}
        if tool in UPPER_TOOLS or self.has_hold():
            reference = None
            started, source_start = time.monotonic_ns(), time.time_ns()
            deadline = time.monotonic() + 2
            while time.monotonic() < deadline:
                try:
                    joints = self.tools.joints(full=True, wait=False)
                except RuntimeError:
                    reference = None
                else:
                    feedback = self.tools.current_joint_feedback()
                    received = feedback["received_monotonic_ns"]
                    if (received > started and feedback["source_ns"] > source_start
                            and all(abs(row["velocity"]) <= .05 for row in joints.values())):
                        reference = reference or received
                        if received - reference >= 250_000_000:
                            return {**result, "stopped_joint_feedback": feedback}
                    else:
                        reference = None
                self.robot.spin(.02)
            raise RuntimeError("未取得连续的新鲜上肢静止反馈")
        return result

    def close(self):
        self.joint_thread_stop.set()
        self.joint_thread.join()
        try:
            self.tools.close()
        finally:
            self.robot.close_background_feedback()


class SimulatedBackend:
    """Exercise the same command, cancellation and receipt lifecycle with no hardware imports."""
    def __init__(self, cancelled, scenario="normal"):
        self.cancelled, self.scenario = cancelled, scenario
        self.frames = 0
        self.progress = 0.
        self.moving = False
        self.pose = [0., 0., 0.]

    def feedback(self):
        return {"source": "simulation", "state_ready": True, "upper_ready": True, "motion_frames": self.frames,
                "moving": self.moving, "fraction": self.progress, "odom_pose": list(self.pose),
                "odom_stamp_ns": time.time_ns()}

    def dispatch(self, tool, parameters):
        self.moving = tool == "move_base"
        self.progress = 0.
        try:
            for step in range(32):
                if self.cancelled.wait(.08):
                    raise InterruptedError("模拟执行已停止")
                self.frames += 1
                self.progress = (step + 1) / 32
                if tool == "move_base":
                    self.pose[0] += parameters["forward_m_s"] * .08
                    self.pose[1] += parameters["lateral_m_s"] * .08
                    self.pose[2] += parameters["yaw_rad_s"] * .08
                if step == 5 and self.scenario == "fault":
                    raise RuntimeError("模拟原厂反馈中断")
            return {"verified": True, "tool": tool, "parameters": parameters, "source": "simulation"}
        finally:
            self.moving = False

    def confirm_stop(self, tool):
        if self.scenario == "unconfirmed":
            raise RuntimeError("模拟停稳反馈缺失")
        return {"stopped_ns": time.time_ns(), "stopped_odom_pose": self.pose.copy(), "source": "simulation"}

    def has_upper_control(self):
        return False

    def finish_upper_control(self):
        return None

    def close(self):
        pass


def serve_board(session, folder):
    """Keep ROS alive behind one SSH channel. EOF and lease loss request local cancellation."""
    inbox = queue.Queue()

    def read():
        for line in sys.stdin.buffer:
            inbox.put(line)
        inbox.put(None)

    threading.Thread(target=read, daemon=True).start()
    try:
        sys.stdout.buffer.write(json_bytes({"control": session.snapshot()}))
        sys.stdout.buffer.flush()
        while True:
            try:
                line = inbox.get(timeout=LEASE_S)
            except queue.Empty:
                break
            if line is None:
                break
            try:
                response = session.request(json.loads(line))
            except (ValueError, KeyError, TypeError) as error:
                response = {"status": "rejected", "error": str(error)}
            sys.stdout.buffer.write(json_bytes({"control": response}))
            sys.stdout.buffer.flush()
    finally:
        session.close()
        write_packet(folder / "control-terminal.json", session.snapshot())
