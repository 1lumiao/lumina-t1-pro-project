"""Offline candidate generation, with no ROS dependencies or execution path."""

import math


LIMITS = {
    "FL_HIP_ROLL_Joint": (-0.4712, 0.4712),
    "FL_HIP_PITCH_Joint": (-1.2217, 4.3633),
    "FL_KNEE_Joint": (-2.618, 2.618),
    "FR_HIP_ROLL_Joint": (-0.4712, 0.4712),
    "FR_HIP_PITCH_Joint": (-1.2217, 4.3633),
    "FR_KNEE_Joint": (-2.618, 2.618),
}


def number(value):
    return not isinstance(value, bool) and isinstance(value, (float, int)) and math.isfinite(value)


def validate_pose(pose):
    if not isinstance(pose, dict) or set(pose) != set(LIMITS):
        raise ValueError("必须且只能包含六个正式上肢关节")
    for name, value in pose.items():
        lower, upper = LIMITS[name]
        if not number(value) or not lower <= value <= upper:
            raise ValueError("非有限角度或超出官方限位：" + name)


def round_trip(initial, joint_name, displacement=0.03, leg_seconds=2.0):
    validate_pose(initial)
    if joint_name not in LIMITS:
        raise ValueError("不支持的上肢关节")
    if not number(displacement) or not 0 < abs(displacement) <= 0.03:
        raise ValueError("候选单项幅度限定为非零且不超过0.03rad")
    if not number(leg_seconds) or not 2 <= leg_seconds <= 10:
        raise ValueError("单程时长须为2至10秒")
    target = {**initial, joint_name: initial[joint_name] + displacement}
    validate_pose(target)
    steps = math.ceil(leg_seconds * 100)
    actual_seconds = steps / 100
    frames = []
    for index in range(2 * steps + 1):
        outward = index <= steps
        phase = index / steps if outward else (index - steps) / steps
        smooth = 10 * phase ** 3 - 15 * phase ** 4 + 6 * phase ** 5
        derivative = (30 * phase ** 2 - 60 * phase ** 3 + 30 * phase ** 4) / actual_seconds
        offset = displacement * (smooth if outward else 1 - smooth)
        velocity = displacement * derivative * (1 if outward else -1)
        positions = {**initial, joint_name: initial[joint_name] + offset}
        validate_pose(positions)
        frames.append({"time_seconds": index / 100, "positions": positions,
                       "velocities": {name: velocity if name == joint_name else 0.0 for name in LIMITS}})
    return {"simulation_only": True, "hardware_execution_approved": False,
            "frequency_hz": 100, "joint": joint_name, "frames": frames,
            "limitations": ["仅检查角度限位及数值连续性，不检查碰撞、负载或机身平衡。",
                            "调用方须实时读取初态；历史状态不能用于真机初始化。",
                            "实验幅度和时长是候选限制，不是已验证安全参数。"]}
