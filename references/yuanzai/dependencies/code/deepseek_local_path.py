"""Evaluate a short planar action against an OccupancyGrid and measured pose."""

import json
import math
import os
import time


def quaternion_yaw(orientation):
    values = [orientation.x, orientation.y, orientation.z, orientation.w]
    if not all(math.isfinite(value) for value in values) or abs(sum(value * value for value in values) - 1) > .05:
        raise ValueError("位姿四元数无效")
    rotation_x, rotation_y, rotation_z, rotation_w = values
    return math.atan2(2 * (rotation_w * rotation_z + rotation_x * rotation_y),
                      1 - 2 * (rotation_y ** 2 + rotation_z ** 2))


def load_path_config():
    path = os.environ.get("T1_LOCAL_PATH_CONFIG")
    if not path:
        return None
    with open(path) as stream:
        config = json.load(stream)
    for field in ("footprint_radius_m", "linear_speed_mps", "angular_speed_radps", "max_observation_age_sec"):
        value = config[field]
        if type(value) not in (float, int) or not math.isfinite(value) or value <= 0:
            raise ValueError("局部通路配置数值无效：" + field)
    if not .2 < config["linear_speed_mps"] <= .3 or not .2 < config["angular_speed_radps"] <= .3:
        raise ValueError("局部通路速度必须与受限移动执行器一致")
    if not isinstance(config.get("base_frame"), str) or not config["base_frame"]:
        raise ValueError("局部通路配置缺少实际机体frame")
    if not isinstance(config.get("map_topic"), str) or not config["map_topic"]:
        raise ValueError("局部通路配置缺少实际地图Topic")
    values = config.get("free_values")
    if not isinstance(values, list) or not values or any(type(value) is not int or not 0 <= value <= 100 for value in values):
        raise ValueError("局部通路配置必须明确可通行地图值")
    if config.get("map_semantics_confirmed") is not True:
        raise ValueError("局部地图代价值语义尚未确认")
    return config


def check_local_path(decision, grid, pose, config, map_age_sec, pose_age_sec):
    from deepseek_visual_navigation import validate_decision
    decision = validate_decision(decision)
    blocked = {"allowed": False, "motion_sent": False}
    if decision["state"] != "step":
        return {**blocked, "reason": "decision_not_a_motion_step"}
    if grid is None or pose is None:
        return {**blocked, "reason": "map_or_pose_missing"}
    if config.get("map_semantics_confirmed") is not True:
        return {**blocked, "reason": "map_semantics_not_confirmed"}
    ages = (map_age_sec, pose_age_sec)
    if any(not math.isfinite(age) or age < 0 or age + decision["duration"] > config["max_observation_age_sec"] for age in ages):
        return {**blocked, "reason": "map_or_pose_not_current_for_step"}
    info = grid.info
    if not grid.header.frame_id or pose["frame_id"] != grid.header.frame_id or pose["child_frame_id"] != config["base_frame"]:
        return {**blocked, "reason": "map_pose_frame_mismatch"}
    if info.width <= 0 or info.height <= 0 or not math.isfinite(info.resolution) or info.resolution <= 0 or len(grid.data) != info.width * info.height:
        return {**blocked, "reason": "invalid_grid_layout"}
    origin = info.origin
    if abs(origin.orientation.x) > 1e-6 or abs(origin.orientation.y) > 1e-6:
        return {**blocked, "reason": "nonplanar_map_origin"}
    yaw_origin = quaternion_yaw(origin.orientation)
    position = pose["position_xyz_m"]
    yaw = pose["yaw_rad"]
    if not all(math.isfinite(value) for value in position + [yaw, origin.position.x, origin.position.y]):
        return {**blocked, "reason": "invalid_planar_pose"}
    radius = config["footprint_radius_m"]
    action = decision["action"]
    distance = config["linear_speed_mps"] * decision["duration"] if action in ("forward", "backward") else 0
    if action == "backward":
        distance = -distance
    count = max(1, math.ceil(abs(distance) / (info.resolution * .5)))
    origin_cosine, origin_sine = math.cos(yaw_origin), math.sin(yaw_origin)
    endpoints = []
    for fraction in (0, 1):
        world_x = position[0] + distance * fraction * math.cos(yaw)
        world_y = position[1] + distance * fraction * math.sin(yaw)
        delta_x, delta_y = world_x - origin.position.x, world_y - origin.position.y
        endpoints.append((origin_cosine * delta_x + origin_sine * delta_y,
                          -origin_sine * delta_x + origin_cosine * delta_y))
    effective_radius = radius + abs(distance) / count / 2
    visited = set()
    for index in range(count + 1):
        fraction = index / count
        center_x = endpoints[0][0] + (endpoints[1][0] - endpoints[0][0]) * fraction
        center_y = endpoints[0][1] + (endpoints[1][1] - endpoints[0][1]) * fraction
        if center_x - effective_radius < 0 or center_y - effective_radius < 0 or center_x + effective_radius >= info.width * info.resolution or center_y + effective_radius >= info.height * info.resolution:
            return {**blocked, "reason": "swept_footprint_outside_map"}
        for row in range(math.floor((center_y - effective_radius) / info.resolution), math.floor((center_y + effective_radius) / info.resolution) + 1):
            for column in range(math.floor((center_x - effective_radius) / info.resolution), math.floor((center_x + effective_radius) / info.resolution) + 1):
                nearest_x = min(max(center_x, column * info.resolution), (column + 1) * info.resolution)
                nearest_y = min(max(center_y, row * info.resolution), (row + 1) * info.resolution)
                if (nearest_x - center_x) ** 2 + (nearest_y - center_y) ** 2 > effective_radius ** 2:
                    continue
                visited.add((column, row))
                value = int(grid.data[row * info.width + column])
                if value not in config["free_values"]:
                    return {**blocked, "reason": "swept_footprint_not_free", "cell": [column, row], "value": value}
    return {"allowed": True, "method": "occupancy_grid_swept_disk", "motion_sent": False,
            "checked_cells": len(visited), "map_frame": grid.header.frame_id,
            "map_age_sec": map_age_sec, "pose_age_sec": pose_age_sec,
            "footprint_radius_m": radius, "nominal_step_distance_m": distance,
            "duration_sec": decision["duration"], "action": action,
            "moving_obstacles_predicted": False, "arrival_verified": False}


def authorize_from_observations(observations, decision):
    config = load_path_config()
    if config is None:
        return {"allowed": False, "reason": "local_path_config_missing", "motion_sent": False}
    if observations.local_path_config != config:
        return {"allowed": False, "reason": "path_config_changed_restart_worker", "motion_sent": False}
    from deepseek_motion import configured_speed
    field = "angular_speed_radps" if decision["action"].startswith("turn_") else "linear_speed_mps"
    if not math.isclose(config[field], configured_speed(decision["action"]), rel_tol=1e-9):
        return {"allowed": False, "reason": "path_and_executor_speed_mismatch", "motion_sent": False}
    grid_sample = observations.samples.get("planning_map")
    pose_sample = observations.samples.get("odometry")
    if grid_sample is None or pose_sample is None:
        return {"allowed": False, "reason": "map_or_pose_missing", "motion_sent": False}
    from deepseek_depth import summarize_odometry
    pose = summarize_odometry(pose_sample[0])
    if not pose.get("available"):
        return {"allowed": False, "reason": "invalid_odometry", "motion_sent": False}
    now = time.monotonic()
    return check_local_path(decision, grid_sample[0], pose, config,
                            now - grid_sample[1], now - pose_sample[1])
