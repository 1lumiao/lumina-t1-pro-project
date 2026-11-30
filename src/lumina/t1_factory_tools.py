"""Translate model-selected task actions to the documented T1 factory interfaces."""

import json
import math
import threading
import time
from uuid import uuid4

from .t1_motion_modes import (ACTION_IDS, CUSTOM_UPPER, ENUM_ONLY, GAITS, GESTURES,
                              GROUNDED, MIMIC_MOTIONS, POWER_MODES, QUAD, RECOVERY, SPECIAL,
                              TRANSFORM, WBC, mode_request)
from .t1_teaching_capture import JOINT, JointEcho, joint_readings, preferred_joint_feedback_backend
from .t1_upper_compensation import DEADBAND_RAD, POSE_SLEW, UpperCompensation
from .t1_upper_protection import MeasuredUpperJoints, SDK_MAX_JOINT_TORQUE_NM, UpperProtectionMonitor


UPPER = "/aima/mc/custom/joint/command"
BMS = "/aima/hal/bms/state"
TTS_STATUS = "/interaction/tts_status"
LIMITS = {f"{side}_{axis}_Joint": limits for side in ("FL", "FR") for axis, limits in (
    ("HIP_ROLL", (-.4712, .4712)), ("HIP_PITCH", (-1.2217, 4.3633)), ("KNEE", (-2.618, 2.618)))}
# Physical sides on this T1 are measured from the robot's own perspective.
UPPER_JOINT_ALIASES = {
    f"{side}_{part}": f"{prefix}_{axis}_Joint"
    for side, prefix in (("right", "FL"), ("left", "FR"))
    for part, axis in (("shoulder_roll", "HIP_ROLL"), ("shoulder_pitch", "HIP_PITCH"), ("elbow", "KNEE"))
}
UPPER_JOINT_NAMES = {**UPPER_JOINT_ALIASES, **{name: name for name in LIMITS}}
UPPER_START_SETTLE_S = 10.0
PRESET = {2015: "原厂双手抬起并保持", 100: "恢复本次双手抬起前的姿态"}
MODES = {
    "quadruped": (1, "BIPED_TO_QUADRUPED"),
    "biped": (2, "QUADRUPED_TO_BIPED"),
}


class FactoryModeRejected(RuntimeError):
    pass

TOOLS = {
    "wait": {"parameters": {"reobserve_after_s": "再次观察前等待的秒数。省略时，已有上肢持位则继续观察，否则结束本次运行。"},
             "optional": ["reobserve_after_s"], "purpose": "原地等待，按需要再次观察"},
    "navigate_to_stop": {"parameters": {
        "candidate_id": "可选：本次 navigation_options 的候选点编号；选编号时省略 forward_m/left_m，仍需给 yaw_rad",
        "forward_m": "相对本次观测时的机身，前方为正，单位米",
        "left_m": "相对本次观测时的机身，左侧为正，单位米",
        "yaw_rad": "到点后的机身朝向相对本次观测的航向，左转为正，单位弧度",
    }, "optional": ["candidate_id", "forward_m", "left_m"],
        "alternatives": ["candidate_id + yaw_rad", "forward_m + left_m + yaw_rad"],
        "purpose": "选择现场可达候选点或直接指定停靠位姿；由实时局部栅格规划、原厂路径跟踪执行"},
    "move_base": {"endpoint": "/aima/mc/locomotion/velocity", "parameters": {
        "forward_m_s": "正前进，负后退，未使用填 0",
        "lateral_m_s": "正左移，负右移，未使用填 0",
        "yaw_rad_s": "正左转，负右转，未使用填 0",
        "duration_s": "任选一种结束条件：持续秒数",
        "distance_m": "任选一种结束条件：沿指令方向的里程计累计米数",
        "angle_rad": "任选一种结束条件：沿指令方向的里程计累计转角",
        "reobserve_after_s": "从开始发速度到本次复看点前发零速的秒数。按当前 RGB-D 的可确认通行范围选择，预留停稳距离。到时先停稳再取图。",
    }, "optional": ["duration_s", "distance_m", "angle_rad"],
        "purpose": "按现场决定的速度移动，在目标或复看时机先到时归零，确认停稳后重新观察"},
    "body_level": {"endpoint": "/aima/mc/locomotion/velocity", "parameters": {
        "level": "原厂 WBC 高度调节输入，-1 至 1，不能换算成米", "duration_s": "施加时长",
    }, "purpose": "稳定双足 WBC 下调节机身高度并记录实际机身高度变化"},
    "set_motion_mode": {"endpoint": ["SetMcAction", "SetMcMotion"], "parameters": {
        "mode": list(ACTION_IDS), "motion": MIMIC_MOTIONS,
    }, "optional": ["motion"],
        "enum_only": ENUM_ONLY,
        "purpose": "按原厂状态机选择 T1 模式。模仿模式需要 motion，其余省略"},
    "preset_motion": {"endpoint": "SetMcPresetMotion", "parameters": {"motion_id": PRESET},
                      "purpose": "执行有实测反馈的原厂上肢预置动作"},
    "upper_joint": {"endpoint": UPPER, "parameters": {
        "joint": list(UPPER_JOINT_NAMES), "delta_rad": "相对实时角度的非零目标增量，实际目标须在原厂限位内",
        "max_velocity_rad_s": "模型给定的正速度上限",
        "finish": "hold 或 return；默认 hold，持续保持到下一次上肢指令或 upper_release",
    }, "optional": ["finish"], "physical_joint_aliases": UPPER_JOINT_ALIASES,
        "purpose": "原厂单关节动作，模型选择保持或回撤。用户指定左右臂时用物理侧别名，以机器人自身为准"},
    "upper_pose": {"endpoint": UPPER, "parameters": {
        "targets": {"joint_names": list(UPPER_JOINT_NAMES),
                    "fields": "每个关节提供 position_rad 或 delta_rad 二选一，可附 effort_nm。允许仅给 effort_nm；未提供的字段沿用当前持位目标，没有持位时用实测角度和零前馈"},
        "max_velocity_rad_s": "模型给定的正速度上限",
        "hold_s": "选填。任务要求到位后核验一段明确时长时才给秒数；默认 0，不额外等待",
        "finish": "hold 或 return；默认 hold，在观察、推理和 move_base 期间持续保持，不自动收臂；return 平滑回到本次上肢会话起姿",
    }, "optional": ["finish", "hold_s"], "physical_joint_aliases": UPPER_JOINT_ALIASES,
        "purpose": "联动六个原厂上肢关节。用户指定左右臂时用物理侧别名，以机器人自身为准。模型选择姿态、前馈力矩和保持或回撤"},
    "upper_release": {"parameters": {"max_velocity_rad_s": "模型给定的正回撤速度上限"},
        "purpose": "先确认底盘停稳，平滑回到本次上肢会话起姿并卸掉前馈力矩，再交还WBC"},
    "transform": {"endpoint": "SetMcAction", "parameters": {"form": list(MODES)},
                  "purpose": "切换双足或四足形态"},
    "speak": {"endpoint": "PlayTts", "parameters": {"text": "来自当前任务的播报文本，原厂建议每次不超过 100 字"},
              "purpose": "原厂语音播报，固件仅提供入队回执"},
}


def bounded(value, low, high):
    return type(value) in (int, float) and low <= value <= high


def finite_number(value):
    try:
        return type(value) in (int, float) and math.isfinite(value)
    except OverflowError:
        return False


def validate_parameters(action, parameters):
    if not isinstance(parameters, dict):
        raise ValueError("工具参数必须为 JSON 对象")
    spec = TOOLS.get(action, {})
    expected = set(spec.get("parameters", {}))
    if not expected.difference(spec.get("optional", ())) <= parameters.keys() <= expected:
        raise ValueError(f"原厂工具参数不匹配：{action}")
    if action == "set_motion_mode":
        mode_request(**parameters)
    if action == "wait" and "reobserve_after_s" in parameters:
        if not finite_number(parameters["reobserve_after_s"]) or parameters["reobserve_after_s"] <= 0:
            raise ValueError("重新观察前的等待时长须为正数")
    if action == "navigate_to_stop":
        if "candidate_id" in parameters:
            if (set(parameters) != {"candidate_id", "yaw_rad"} or not isinstance(parameters["candidate_id"], str)
                    or not parameters["candidate_id"] or not finite_number(parameters["yaw_rad"])):
                raise ValueError("候选停靠需要本次编号及有限的到点朝向")
        elif set(parameters) != {"forward_m", "left_m", "yaw_rad"} or not all(map(finite_number, parameters.values())):
            raise ValueError("停靠位姿需要有限的位置与朝向")
    if action == "move_base":
        forward, lateral, yaw = (parameters[key] for key in ("forward_m_s", "lateral_m_s", "yaw_rad_s"))
        review = parameters["reobserve_after_s"]
        goals = parameters.keys() & {"duration_s", "distance_m", "angle_rad"}
        if (not all(map(finite_number, (forward, lateral, yaw))) or not any((forward, lateral, yaw))
                or len(goals) != 1 or any(not finite_number(parameters[key]) or parameters[key] <= 0 for key in goals)
                or "distance_m" in goals and not (forward or lateral)
                or "angle_rad" in goals and not yaw):
            raise ValueError("移动须给出有效速度，并选择一个可观测的结束条件")
        if not finite_number(review) or review <= 0:
            raise ValueError("移动须给出正数的停稳复看时机")
    if action == "body_level":
        if (not bounded(parameters["level"], -1, 1) or parameters["level"] == 0
                or not finite_number(parameters["duration_s"]) or parameters["duration_s"] <= 0):
            raise ValueError("须给出原厂非零 level 及正的施加时长")
    if action == "preset_motion" and (type(parameters["motion_id"]) is not int or parameters["motion_id"] not in PRESET):
        raise ValueError("未接入此原厂预置动作")
    if action == "transform" and (not isinstance(parameters["form"], str) or parameters["form"] not in MODES):
        raise ValueError("未知形态")
    if action == "speak":
        text = parameters["text"]
        if not isinstance(text, str) or not text.strip():
            raise ValueError("语音播报须给出文本")
    if action == "upper_joint":
        delta, speed = parameters["delta_rad"], parameters["max_velocity_rad_s"]
        if (not isinstance(parameters["joint"], str) or parameters["joint"] not in UPPER_JOINT_NAMES
                or not finite_number(delta) or delta == 0 or not finite_number(speed) or speed <= 0):
            raise ValueError("上肢工具须给出物理侧别名或原厂关节名、有效增量和正速度")
    if action in ('upper_joint', 'upper_pose') and parameters.get('finish', 'hold') not in ('hold', 'return'):
        raise ValueError('上肢结束方式须为 hold 或 return')
    if action == 'upper_release' and (not finite_number(parameters['max_velocity_rad_s']) or parameters['max_velocity_rad_s'] <= 0):
        raise ValueError('回撤速度须为正数')
    if action == "upper_pose":
        targets = parameters["targets"]
        hold_s = parameters.get('hold_s', 0.)
        if (not isinstance(targets, dict) or not targets or not targets.keys() <= UPPER_JOINT_NAMES.keys()
                or not finite_number(parameters["max_velocity_rad_s"]) or parameters["max_velocity_rad_s"] <= 0
                or not finite_number(hold_s) or hold_s < 0):
            raise ValueError("上肢关节、持位时间或速度参数无效")
        resolved = set()
        for name, values in targets.items():
            joint = UPPER_JOINT_NAMES[name]
            if joint in resolved:
                raise ValueError(f"上肢目标重复指定同一原厂关节：{joint}")
            resolved.add(joint)
            if not isinstance(values, dict) or not values or not values.keys() <= {"position_rad", "delta_rad", "effort_nm"}:
                raise ValueError(f"上肢目标字段无效：{name}")
            if ("position_rad" in values and ("delta_rad" in values or not bounded(values["position_rad"], *LIMITS[joint]))
                    or "delta_rad" in values and not finite_number(values["delta_rad"])
                    or not bounded(values.get("effort_nm", 0), -SDK_MAX_JOINT_TORQUE_NM, SDK_MAX_JOINT_TORQUE_NM)):
                raise ValueError(f"上肢角度或前馈力矩超出允许范围：{name}")


class FactoryTools:
    def __init__(self, robot):
        self.robot = robot
        self.upper_home = None
        self.echo = None
        self.echo_error = None
        self.joint_lock = threading.Lock()
        self.joint_frames = {}
        self.joint_feedback = None
        self.arm_publisher = None
        self.arm_command_kinds = None
        self.arm_sequence = 0
        self.upper_hold = None
        self._upper_compensation = UpperCompensation()
        self._hold_protection = UpperProtectionMonitor()
        self.upper_session_home = None
        self.upper_entered_from_wbc = False
        self.upper_control_active = False
        self.upper_release_sent = False
        self._cancelled = robot.cancelled

    def close(self):
        if self.upper_hold:
            self.upper_hold.close()
        if self.echo:
            self.echo.close()

    def upper_status(self, *, audit=False):
        if not self.upper_hold:
            return {'holding': False, 'fault': None}
        return self.upper_hold.audit() if audit else self.upper_hold.snapshot()

    def finish_upper_control(self):
        if not self.upper_control_active:
            return None
        # Stop custom frames before handing control to MC, even after cancellation.
        if self.upper_hold:
            self.upper_hold.pause()
        try:
            state = self.state(wait=False)
            mode = state.action_info.action_desc
            if mode == CUSTOM_UPPER:
                if state.form_state.current_form != 2:
                    raise RuntimeError('原厂上肢交还要求双足模式')
                self._handoff_upper_to_wbc(confirm_cancel=True)
                mode = WBC
        except (RuntimeError, OSError) as error:
            return {'released': False, 'error': str(error)}
        self.upper_control_active = self.upper_entered_from_wbc = self.upper_release_sent = False
        self.upper_session_home = None
        return {'released': True, 'mode': mode}

    def _handoff_upper_to_wbc(self, *, confirm_cancel=False):
        if not self.upper_release_sent:
            self.upper_release_sent = True
            try:
                self.set_action(ACTION_IDS[WBC])
            except FactoryModeRejected:
                self.upper_release_sent = False
                raise
        self.await_mode(WBC, 2, confirm_cancel=confirm_cancel)
        self.upper_control_active = self.upper_entered_from_wbc = self.upper_release_sent = False

    def _enable_upper_hold(self):
        if self.upper_hold is None:
            from .t1_upper_hold import UpperHold
            self.robot.start_background_feedback()
            self.upper_hold = UpperHold(self._publish_hold, self._check_hold, self._cancelled,
                                        reset=self._hold_protection.reset, compensation=self._upper_compensation)
            self.robot.cancelled = lambda: (self._cancelled() or self.upper_hold.error is not None
                                           or getattr(self.robot, 'feedback_error', None) is not None)

    def _check_hold(self):
        # Every frame repeats an established target. A missing sample is not a new fault.
        state, _ = self.robot.latest.get('/aima/mc/common/state', (None, 0))
        if state is not None and (state.action_info.action_desc != CUSTOM_UPPER
                                  or state.action_info.status.value != 100
                                  or state.form_state.current_form != 2 or state.is_fallen):
            raise RuntimeError('原厂模式变化或倒地，清除持位目标')
        if getattr(self.robot, 'feedback_error', None):
            raise RuntimeError(self.robot.feedback_error)
        battery, _ = self.robot.latest.get(BMS, (None, 0))
        if battery is not None:
            self._check_battery(battery)
        try:
            measured = self.joints(full=True, wait=False)
        except (ModuleNotFoundError, RuntimeError):
            self._hold_protection.reset()
            return None
        self._hold_protection.check(self.upper_hold.target[0], measured, time.monotonic())
        return measured

    def _publish_hold(self, positions, efforts):
        self._publish_upper((name, positions[name], 0., efforts[name]) for name in LIMITS)

    def _publish_upper(self, commands):
        command_kind, joint_kind = self.arm_command_kinds
        message = command_kind()
        message.header.stamp = self.robot.node.get_clock().now().to_msg()
        message.header.sequence = self.arm_sequence
        self.arm_sequence += 1
        for name, position, velocity, effort in commands:
            item = joint_kind()
            item.name, item.position, item.velocity = name, float(position), float(velocity)
            item.effort, item.stiffness, item.damping = float(effort), 20.0, 3.0
            message.joints.append(item)
        self.arm_publisher.publish(message)
        self.robot.motion_frames += 1

    def dispatch(self, action, parameters):
        if action not in TOOLS:
            raise ValueError(f"未知原厂工具：{action}")
        validate_parameters(action, parameters)
        if self.robot.cancelled():
            raise InterruptedError("运行已取消")
        if action in ("move_base", "body_level"):
            return {"tool": action, **getattr(self.robot, action)(**parameters)}
        if action == "upper_joint":
            parameters = {**parameters, "joint": UPPER_JOINT_NAMES[parameters["joint"]]}
        elif action == "upper_pose":
            parameters = {**parameters, "targets": {
                UPPER_JOINT_NAMES[name]: target for name, target in parameters["targets"].items()}}
        return {"tool": action, **getattr(self, action)(**parameters)}

    def state(self, mode=None, form=None, *, wait=True, settle_until=None):
        from .t1_visual_runtime import STATE

        if wait:
            self.robot.spin(.04)
        modes = (mode,) if isinstance(mode, str) else mode
        while True:
            remaining = settle_until - time.monotonic() if settle_until is not None else 0.
            try:
                state = self.robot.fresh(STATE, .35)
            except RuntimeError:
                if remaining <= 0:
                    raise
            else:
                action = state.action_info
                current_form = state.form_state.current_form
                incompatible = (state.is_fallen or (modes and action.action_desc not in modes)
                                or (form and current_form != form))
                if not incompatible and not state.is_moving and action.status.value == 100:
                    return state
                if incompatible or remaining <= 0:
                    error = RuntimeError(f"当前运控状态不满足工具要求（模式 {action.action_desc}，"
                                         f"状态码 {action.status.value}，形态 {current_form}，"
                                         f"运动 {state.is_moving}，倒地 {state.is_fallen}）")
                    error.detail = {"mode": action.action_desc, "action_status": action.status.value,
                                    "form": current_form, "moving": state.is_moving, "fallen": state.is_fallen}
                    raise error
            if self.robot.cancelled():
                raise InterruptedError("运行已取消")
            self.robot.spin(min(.02, remaining))

    def battery(self):
        self._check_battery(self.robot.fresh(BMS, 2))

    @staticmethod
    def _check_battery(bms):
        if bms.current > 0 or bms.status & ((1 << 25) | 1):
            raise RuntimeError("充电状态禁止当前运动动作")

    def current_joint_feedback(self):
        with self.joint_lock:
            return self.joint_feedback

    def _validated_joint_frame(self, source, raw, convert, now, monotonic_now):
        if raw is None:
            raise RuntimeError(f"{source} 没有收到原厂关节反馈")
        value, received_ns, received_monotonic = raw
        if not 0 <= monotonic_now - received_monotonic <= 180_000_000:
            raise RuntimeError(f"{source} 原厂关节反馈接收过期")
        previous = self.joint_frames.get(source)
        if previous and previous[0] is raw:
            _, feedback, measured = previous
        else:
            payload = convert(value)
            header = payload.get("header", {})
            stamp = header.get("stamp", {})
            measurement = header.get("meas_stamp", {})
            source_ns = stamp.get("sec", 0) * 10**9 + stamp.get("nanosec", 0)
            measurement_ns = measurement.get("sec", 0) * 10**9 + measurement.get("nanosec", 0)
            feedback = {"source": source, "source_ns": source_ns, "measurement_ns": measurement_ns,
                        "received_ns": received_ns, "received_monotonic_ns": received_monotonic}
            if source == "iceoryx":
                feedback["iceoryx_backend"] = self.echo.backend
            self.joint_feedback = feedback
            if (source_ns <= 0 or not -50_000_000 <= received_ns - source_ns <= 350_000_000
                    or (previous and source_ns <= previous[1]["source_ns"])):
                raise RuntimeError(f"{source} 原厂关节源时间戳缺失、倒退、重复或未对齐")
            measured = None
        if not -50_000_000 <= now - feedback["source_ns"] <= 350_000_000:
            raise RuntimeError(f"{source} 原厂关节源时间戳过期")
        if measured is None:
            rows = payload["joints"]
            feedback = {**feedback, "joints": joint_readings(rows)}
            self.joint_feedback = feedback
            measured = MeasuredUpperJoints(((row["name"], row) for row in rows if row.get("name") in LIMITS),
                                           received_monotonic)
            if measured.keys() != LIMITS.keys():
                raise RuntimeError(f"{source} 原厂实测反馈缺少上肢关节")
            for name, row in measured.items():
                if (not all(finite_number(row[key]) for key in ("position", "velocity", "effort"))
                        or not LIMITS[name][0] <= row["position"] <= LIMITS[name][1]):
                    raise RuntimeError(f"{source} 原厂上肢反馈无效或超出关节限位：{name}")
            feedback = {**feedback, "positions_rad": {name: row["position"] for name, row in measured.items()}}
            self.joint_frames[source] = raw, feedback, measured
        self.joint_feedback = feedback
        return measured

    def joints(self, *, full=False, wait=True):
        from rosidl_runtime_py.convert import message_to_ordereddict

        errors = []
        for attempt in range(11 if wait else 1):
            if attempt:
                self.robot.spin(.05)
            with self.joint_lock:
                errors = []
                observed = None
                for source, convert in (("ros", message_to_ordereddict), ("iceoryx", json.loads)):
                    prior_feedback = self.joint_feedback
                    try:
                        if source == "ros":
                            raw = getattr(self.robot, "joint_frame", None)
                        else:
                            if self.echo is None and self.echo_error is None:
                                try:
                                    self.echo = JointEcho(backend=preferred_joint_feedback_backend())
                                except OSError as error:
                                    self.echo_error = error
                            if self.echo_error:
                                raise RuntimeError(str(self.echo_error))
                            raw = self.echo.latest
                        measured = self._validated_joint_frame(source, raw, convert, time.time_ns(), time.monotonic_ns())
                        return measured if full else {name: row["position"] for name, row in measured.items()}
                    except (ValueError, KeyError, TypeError, RuntimeError) as error:
                        errors.append(str(error))
                        if self.joint_feedback is not prior_feedback and self.joint_feedback.get("joints"):
                            observed = observed or self.joint_feedback
                if observed is not None:
                    self.joint_feedback = observed
        raise RuntimeError("未取得有效的原厂关节反馈：" + "；".join(errors))

    def prepare_motion(self, mode, form):
        self.state(mode, form)
        self.battery()
        self.robot.check_obstacles((1, 2, 4, 8, 16), form)
        if self.robot.cancelled():
            raise InterruptedError("运行已取消")
        self.state(mode, form)

    def set_action(self, value):
        request = self.robot.call("SetMcAction")
        request.source, request.command.action.value = "sdk_rpc", value
        answer = self.robot.call("SetMcAction", request).response
        if answer.header.code != 0 or answer.state.value != 1:
            raise FactoryModeRejected(f"原厂拒绝运动模式请求：{answer.state.value}")
        self.robot.motion_frames += 1

    def await_mode(self, expected, form, *, confirm_cancel=False):
        from .t1_visual_runtime import STATE

        until = time.monotonic() + 15
        while time.monotonic() < until:
            if self.robot.cancelled() and not confirm_cancel:
                raise InterruptedError("运行已取消")
            try:
                state = self.robot.fresh(STATE)
            except RuntimeError:
                pass
            else:
                if state.is_fallen:
                    raise RuntimeError("原厂报告倒地，停止推进任务")
                if (state.form_state.current_form == form and state.action_info.action_desc == expected
                        and state.action_info.status.value == 100 and not state.is_moving):
                    return
            self.robot.spin(.10)
        raise RuntimeError(f"未收到原厂模式完成反馈：{expected}")

    def set_motion_mode(self, mode, motion=None):
        from .t1_visual_runtime import STATE

        robot = self.robot
        mode_request(mode, motion)
        action_id = ACTION_IDS[mode]
        installed = robot.message("aimdk_msgs/msg/McAction")
        if getattr(installed, mode, None) != action_id:
            raise RuntimeError(f"当前固件没有与 SDK 一致的模式编号：{mode}")
        try:
            state = robot.fresh(STATE, .35)
        except RuntimeError:
            robot.spin(.08)
            state = robot.fresh(STATE, .35)
        form = state.form_state.current_form
        source = state.action_info.action_desc
        if mode not in TRANSFORM and mode not in RECOVERY and mode not in GESTURES and motion is None:
            if source == mode and state.action_info.status.value == 100 and not state.is_fallen:
                return {"verified": True, "mode": mode, "already_satisfied": True}
        if state.is_moving or state.is_fallen != (mode in RECOVERY):
            raise RuntimeError("当前机身运动或倒地状态与模式请求不匹配")
        if mode in POWER_MODES and source not in GROUNDED:
            raise RuntimeError("被动或阻尼模式要求原厂已处于趴卧或停机状态")
        goal_form = TRANSFORM.get(mode, RECOVERY.get(mode, form))
        if mode in TRANSFORM and (form not in GAITS or form == goal_form or source not in GAITS[form]):
            raise RuntimeError("形态切换要求从另一种形态的原厂行走模式开始")
        if mode not in TRANSFORM and mode not in RECOVERY and mode not in POWER_MODES:
            mode_form = 2 if mode.startswith("BIPED_") else 1
            if form != mode_form:
                raise RuntimeError(f"{mode} 需要先切换到形态 {mode_form}")
        if motion and (form != (2 if mode == "BIPED_MIMIC" else 1) or source != (WBC if form == 2 else QUAD)):
            raise RuntimeError("当前形态或基础运控模式不支持该原厂全身动作")
        self.battery()
        if source == CUSTOM_UPPER and mode == WBC and motion is None:
            if state.action_info.status.value != 100 or robot.cancelled():
                raise RuntimeError("当前运控状态不满足上肢交还要求")
            if self.upper_hold:
                self.upper_hold.pause()
            self._handoff_upper_to_wbc()
            self.upper_session_home = None
            return {"verified": True, "mode": WBC, "requested_mode": WBC, "form": form, "motion": None}
        robot.check_obstacles((1, 2, 4, 8, 16), form, distance=1.5 if mode in SPECIAL else .75)
        if robot.cancelled():
            raise InterruptedError("运行已取消")
        state = robot.fresh(STATE, .35)
        if (state.action_info.action_desc != source or state.action_info.status.value != 100
                or state.is_moving or state.is_fallen != (mode in RECOVERY)):
            raise RuntimeError("机身状态在切换前已改变")
        if motion:
            request = robot.call("SetMcMotion")
            request.source, request.motion = "sdk_rpc", motion
            request.type, request.operation = request.MIMIC_QY, request.EXECUTION
            response = robot.call("SetMcMotion", request).response
            if response.header.code != 0 or response.state.value < 0:
                raise RuntimeError("原厂未受理全身动作")
            robot.motion_frames += 1
        else:
            if self.upper_hold and mode != CUSTOM_UPPER:
                self.upper_hold.pause()
                self.upper_session_home = None
                self.upper_entered_from_wbc = False
            if mode == CUSTOM_UPPER:
                self.upper_control_active = True
            self.set_action(action_id)

        # Transform and recovery land in a different mode; gestures must first
        # appear in feedback before a return to the base gait can count.
        goal_mode = (WBC if goal_form == 2 else QUAD) if mode in TRANSFORM or mode in RECOVERY else mode
        automatic_return = mode in GESTURES or motion is not None
        observed, stable_since = False, None
        until = time.monotonic() + (50 if motion else 20)
        while time.monotonic() < until:
            if robot.cancelled():
                raise InterruptedError("已停止等待，原厂已受理的动作由 MC 管理")
            robot.spin(.08)
            state = robot.fresh(STATE)
            info = state.action_info
            if state.is_fallen and mode not in RECOVERY:
                raise RuntimeError("原厂报告倒地，停止推进任务")
            observed |= info.action_desc == mode or info.current_action.value == action_id
            arrived = (observed and info.action_desc in GAITS.get(goal_form, ()) if automatic_return
                       else info.action_desc == goal_mode)
            if arrived and state.form_state.current_form == goal_form and not state.is_moving and not state.is_fallen and info.status.value == 100:
                stable_since = stable_since or time.monotonic()
                if time.monotonic() - stable_since >= .25:
                    if info.action_desc != CUSTOM_UPPER:
                        self.upper_control_active = self.upper_release_sent = False
                    return {"verified": True, "mode": info.action_desc, "requested_mode": mode,
                            "form": goal_form, "motion": motion}
            else:
                stable_since = None
        raise RuntimeError(f"原厂已受理 {mode}，但没有取得可核验的完成反馈")

    def transform(self, form):
        after, action = MODES[form]
        if self.state().form_state.current_form == after:
            return {"verified": True, "form": after, "already_satisfied": True}
        return self.set_motion_mode(action)

    def speak(self, text, *, wait_for_completion=True):
        from rclpy.qos import qos_profile_sensor_data

        robot = self.robot
        try:
            status_type = robot.message("aimdk_msgs/msg/TtsStatus") if wait_for_completion else None
        except (ImportError, ValueError):
            status_type = None
        fields = status_type.get_fields_and_field_types() if status_type else {}
        # Some firmware exposes a status topic; only use it when the schema
        # unambiguously links a playback terminal state to this request.
        finished = {
            getattr(status_type, name) for name in dir(status_type)
            if name.isupper() and "PLAY" in name and name.endswith(("_FINISHED", "_COMPLETED", "_COMPLETE", "_ENDED"))
            and type(getattr(status_type, name)) is int
        }
        request = self.robot.call("PlayTts")
        request.tts_req.text = text.strip()
        request.tts_req.priority_level.value = 6
        request.tts_req.domain = "lumina"
        request.tts_req.trace_id = uuid4().hex
        trace_id = request.tts_req.trace_id
        completed = False

        def receive(event):
            nonlocal completed
            if event.trace_id == trace_id and event.status in finished:
                completed = True

        subscription = None
        if finished and fields.get("trace_id") == "string" and fields.get("status") in {
            "uint8", "int8", "uint16", "int16", "uint32", "int32", "uint64", "int64",
        }:
            try:
                subscription = robot.node.create_subscription(status_type, TTS_STATUS, receive, qos_profile_sensor_data)
            except (AttributeError, ImportError, RuntimeError, ValueError):
                pass
        try:
            answer = robot.call("PlayTts", request)
            if answer.header.header.code != 0 or not answer.tts_resp.is_success:
                raise RuntimeError("原厂语音服务未确认入队")
            if subscription:
                deadline = time.monotonic() + 8 + len(text) * .3
                while not completed and time.monotonic() < deadline:
                    if robot.cancelled():
                        raise InterruptedError("已停止等待语音，原厂已受理的播报由原厂服务管理")
                    robot.spin(.1)
            return {"verified": completed, "accepted": True, "trace_id": trace_id,
                    "detail": "原厂确认此请求播报结束" if completed else "已入队，未收到可关联的原厂播报完成回执"}
        finally:
            if subscription:
                robot.node.destroy_subscription(subscription)

    def preset_motion(self, motion_id):
        self.prepare_motion("BIPED_LOCOMOTION_WBC", 2)
        initial = self.joints()
        home = self.upper_home
        if motion_id == 100 and home is None:
            raise RuntimeError("本次任务未记录双手抬起前的实时姿态")
        request = self.robot.call("SetMcPresetMotion")
        request.source, request.motion.value, request.interrupt = "sdk_rpc", motion_id, motion_id == 100
        response = self.robot.call("SetMcPresetMotion", request).response
        if response.header.code != 0:
            raise RuntimeError("原厂未受理预置动作")
        self.robot.motion_frames += 1
        started = time.monotonic()
        last, stable = None, None
        while time.monotonic() - started < 14:
            if self.robot.cancelled():
                raise InterruptedError("停止后续任务，原厂已受理的预置动作由 MC 管理")
            self.state("BIPED_LOCOMOTION_WBC", 2)
            self.battery()
            pose = self.joints()
            reached = (all(abs(pose[n] - initial[n]) >= .12 for n in LIMITS if "ROLL" not in n)
                       if motion_id == 2015 else max(abs(pose[n] - home[n]) for n in LIMITS) <= .12)
            if reached and last and max(abs(pose[n] - last[n]) for n in LIMITS) <= .03:
                stable = stable or time.monotonic()
                if time.monotonic() - stable >= .4:
                    self.upper_home = initial if motion_id == 2015 else None
                    return {"verified": True, "motion_id": motion_id, "factory_task_id": str(response.task_id)}
            else:
                stable = None
            last = pose
        raise RuntimeError("原厂已受理预置动作，但实测关节未确认完成")

    def upper_joint(self, joint, delta_rad, max_velocity_rad_s, finish='hold'):
        result = self.upper_pose({joint: {"delta_rad": delta_rad}}, max_velocity_rad_s, 0, finish=finish)
        return {**result, "joint": joint, "target_rad": result["target_positions_rad"][joint]}

    def upper_release(self, max_velocity_rad_s):
        if self.upper_session_home is None:
            raise RuntimeError('本次没有已记录的上肢会话起姿')
        targets = {name: {'position_rad': value, 'effort_nm': 0.0} for name, value in self.upper_session_home.items()}
        result = self.upper_pose(targets, max_velocity_rad_s, 0, finish='return')
        release = self.finish_upper_control()
        if release and not release['released']:
            raise RuntimeError(release['error'])
        return {**result, 'released': True}

    def upper_pose(self, targets, max_velocity_rad_s, hold_s=0., finish='hold'):
        from rclpy.qos import qos_profile_sensor_data
        from rosidl_runtime_py.utilities import get_message

        robot = self.robot
        settle_until = time.monotonic() + UPPER_START_SETTLE_S
        mode = self.state((WBC, CUSTOM_UPPER), 2, wait=False, settle_until=settle_until).action_info.action_desc
        self.battery()
        entered_here = mode == WBC
        if entered_here:
            self.joints()
            if robot.cancelled():
                raise InterruptedError("运行已取消")
            self.state(WBC, 2, wait=False, settle_until=settle_until)
            self.upper_control_active = True
            self.set_action(ACTION_IDS[CUSTOM_UPPER])
            self.await_mode(CUSTOM_UPPER, 2)
        self.upper_entered_from_wbc |= entered_here
        baseline_frames = robot.motion_frames
        returned = return_finished = False
        monitor = UpperProtectionMonitor(self._hold_protection.config)

        comp = self._upper_compensation

        def phase(initial, goal, from_effort, to_effort, settle, duration=None, retract=False):
            if duration is None:
                duration = max(.01, 1.5 * max(abs(goal[n] - initial[n]) for n in LIMITS) / max_velocity_rad_s)
            if retract:
                # Smoothstep peaks at 1.5 / duration, even for a torque-only release.
                duration = max(duration, 1.5 * max(map(abs, from_effort.values())) / POSE_SLEW)
                comp.reset()
            previous_desired = initial
            began, good_since = time.monotonic(), None
            while True:
                tick = time.monotonic()
                state = robot.fresh("/aima/mc/common/state", .35)
                if (state.action_info.action_desc != CUSTOM_UPPER or state.action_info.status.value != 100
                        or state.is_fallen or state.is_moving):
                    raise RuntimeError("上肢控制模式发生变化")
                self.battery()
                actual = self.joints(full=True, wait=False)
                x = min(1.0, (tick - began) / duration) if duration else 1.0
                smooth = x * x * (3 - 2 * x)
                velocity_scale = 6 * x * (1 - x) / duration if duration else 0.
                if robot.cancelled():
                    raise InterruptedError("已停止发出上肢指令")
                desired_positions = {name: initial[name] + (goal[name] - initial[name]) * smooth
                                     for name in LIMITS}
                monitor.check(desired_positions, actual, tick)
                self.upper_control_active = True
                velocities = {n: (goal[n] - initial[n]) * velocity_scale for n in LIMITS}
                base = to_effort if x == 1 else {
                    n: from_effort[n] + (to_effort[n] - from_effort[n]) * smooth for n in LIMITS}
                applied = base if retract else comp.update(
                    base, previous_desired, actual, tick, velocities=velocities if duration else None,
                    deadbands=deadbands, commanded=desired_positions)
                self._publish_upper((n, desired_positions[n], velocities[n], applied[n]) for n in LIMITS)
                previous_desired = desired_positions
                tracked = all(abs(actual[name]["position"] - goal[name]) <= tolerance[name] for name in LIMITS)
                if x == 1 and tracked:
                    good_since = good_since or tick
                    if tick - good_since >= settle:
                        return True, actual, applied
                else:
                    good_since = None
                if tick - began > duration + settle + .7:
                    return False, actual, applied
                robot.spin(max(0.0, .01 - (time.monotonic() - tick)))

        try:
            start = self.joints()
            if self.upper_session_home is None:
                self.upper_session_home = dict(start)
            held_state = self.upper_status()
            previous_target = held_state.get('target_positions_rad') or start
            target = {name: (values['position_rad'] if 'position_rad' in values else
                            start[name] + values['delta_rad'] if 'delta_rad' in values else previous_target[name])
                      for name, values in ((name, targets.get(name, {})) for name in LIMITS)}
            if any(not bounded(target[name], *LIMITS[name]) for name in LIMITS):
                raise ValueError("现场目标超出原厂关节限位")
            zeros = dict.fromkeys(LIMITS, 0.0)
            prior_effort = held_state.get('requested_effort_nm') or held_state.get('feedforward_effort_nm') or zeros
            effort = {name: targets.get(name, {}).get("effort_nm", prior_effort[name]) for name in LIMITS}
            tolerance = {name: min(.05, abs(target[name] - start[name]) / 2)
                         if target[name] != start[name] else .05 for name in LIMITS}
            deadbands = {n: min(DEADBAND_RAD, limit / 2) for n, limit in tolerance.items()}
            if self.arm_publisher is None:
                kind = get_message("aimdk_msgs/msg/McCustomJointCommand")
                self.arm_command_kinds = (kind, get_message("aimdk_msgs/msg/JointCommand"))
                self.arm_publisher = robot.node.create_publisher(kind, UPPER, qos_profile_sensor_data)
            discovery_until = time.monotonic() + .20
            while not self.arm_publisher.get_subscription_count():
                if robot.cancelled():
                    raise InterruptedError("运行已取消")
                remaining = discovery_until - time.monotonic()
                if remaining <= 0:
                    raise RuntimeError("当前固件未发现原厂上肢控制订阅")
                robot.spin(min(.02, remaining))
            if finish == 'hold':
                self._enable_upper_hold()
            if self.upper_hold:
                self.upper_hold.require_healthy()
                self.upper_hold.pause()
            if not held_state.get('holding'):
                comp.reset()
            home_leg = finish == 'return' and target == self.upper_session_home and effort == zeros
            initial_effort = comp.efforts(prior_effort) if home_leg else prior_effort
            arrived, observed, applied = phase(start, target, initial_effort, effort, .20, retract=home_leg)
            held = arrived
            if arrived and hold_s:
                held, observed, applied = phase(target, target, effort, effort, hold_s, duration=0, retract=home_leg)
            actual = {name: row["position"] for name, row in observed.items()}
            if finish == 'return':
                if home_leg:
                    returned = held
                else:
                    returned, _, applied = phase(actual, self.upper_session_home, applied, zeros, .20, retract=True)
                return_finished = True
                if returned:
                    self.upper_session_home = None
            else:
                self.upper_hold.set_target(target, effort)
            return {"verified": arrived and held and (finish == 'hold' or returned),
                    "target_reached": arrived, "hold_verified": held,
                    "target_positions_rad": target, "hold_s": hold_s, "returned": returned,
                    'finish': finish, 'holding': finish == 'hold',
                    "observed_positions_rad": actual, "feedforward_effort_nm": applied,
                    "observed_effort_nm": {name: row["effort"] for name, row in observed.items()},
                    "feedback": "目标角度与实测角度见回执。holding 表示继续发送持位目标。"}
        finally:
            if self.upper_entered_from_wbc and not robot.cancelled() and (return_finished or robot.motion_frames == baseline_frames):
                self._handoff_upper_to_wbc()
                self.upper_session_home = None
