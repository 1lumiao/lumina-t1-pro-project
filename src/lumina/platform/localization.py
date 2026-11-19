"""Check recorded factory localization evidence without importing ROS or driving.

Porting reference: yuanzai deepseek_mapping_finish.check_localization.
Adds explicit map identity, finite-value and heading consistency checks.
This is an offline evidence check, not permission or sufficient proof to navigate.
"""
from __future__ import annotations

import math
from typing import Any


def _number(value: Any) -> bool:
    return isinstance(value, (int, float)) and not isinstance(value, bool) and math.isfinite(value)


def check_localization(snapshot: dict[str, Any]) -> dict[str, Any]:
    """Evaluate one captured record, using its captured ROS and wall clocks."""
    issues: list[str] = []
    result = {"localization_consistency_passed": False, "issues": issues, "map_coverage": "position_unverified",
              "mode": "offline_record_check", "navigation_execution_verified": False,
              "motion_authorized": False, "footprint_clearance_verified": False}
    if not isinstance(snapshot, dict) or type(snapshot.get("schema_version")) is not int or snapshot["schema_version"] != 1:
        issues.append("invalid_schema_version")
        return result
    if snapshot.get("capture_issues"):
        issues.append("capture_contract_or_conversion_error")
    required = ("expected_map", "grid", "slam", "tf_pose", "localization_pose")
    if any(not isinstance(snapshot.get(key), dict) for key in required):
        issues.append("missing_record_section")
        return result
    ros_now, wall_now = snapshot.get("ros_now_sec"), snapshot.get("wall_now_sec")
    if not _number(ros_now) or not _number(wall_now):
        issues.append("invalid_capture_clocks")
        return result
    expected, grid, slam, pose, loc = (snapshot[key] for key in required)
    if not isinstance(expected.get("map_id"), str) or not expected["map_id"]:
        issues.append("missing_expected_map_id")
    elif snapshot.get("loaded_map_id") != expected["map_id"]:
        issues.append("wrong_loaded_map")
    frame = expected.get("frame_id")
    if not isinstance(frame, str) or not frame:
        issues.append("invalid_map_frame")

    def fresh(stamp: Any, now: float, maximum: float) -> bool:
        return _number(stamp) and 0 <= now - stamp <= maximum

    if slam.get("state") != "kLoc:kTracking":
        issues.append("factory_not_tracking")
    if not fresh(slam.get("received_wall_sec"), wall_now, 5.0):
        issues.append("stale_slam_state")
    if snapshot.get("tf_error"):
        issues.append("tf_error")
    for label, value in (("tf", pose), ("localization", loc)):
        if value.get("frame_id") != frame:
            issues.append(label + "_frame_mismatch")
        if not fresh(value.get("stamp_ros_sec"), ros_now, 1.0):
            issues.append(label + "_timestamp_invalid")
        if not all(_number(value.get(key)) for key in ("x", "y", "yaw")):
            issues.append(label + "_pose_invalid")

    geometry_valid = True
    coverage = "position_unverified"
    for label, value in (("expected", expected), ("grid", grid)):
        origin = value.get("origin")
        valid = (all(type(value.get(key)) is int and value[key] > 0 for key in ("width", "height"))
                 and _number(value.get("resolution")) and value["resolution"] > 0
                 and isinstance(origin, dict) and all(_number(origin.get(key)) for key in ("x", "y", "yaw")))
        if not valid:
            geometry_valid = False
            issues.append(label + "_geometry_invalid")
    if grid.get("frame_id") != frame:
        issues.append("grid_frame_mismatch")
    if geometry_valid:
        same = (all(grid[key] == expected[key] for key in ("width", "height"))
                and abs(grid["resolution"] - expected["resolution"]) <= 1e-6
                and all(abs(grid["origin"][key] - expected["origin"][key]) < 0.002 for key in ("x", "y"))
                and abs(math.remainder(grid["origin"]["yaw"] - expected["origin"]["yaw"], 2 * math.pi)) < 0.002)
        if not same:
            issues.append("map_geometry_mismatch")
        cells = grid.get("data")
        if (not isinstance(cells, list) or len(cells) != grid["width"] * grid["height"]
                or any(type(cell) is not int or not -1 <= cell <= 100 for cell in cells)):
            issues.append("grid_data_invalid")
        elif all(_number(pose.get(key)) for key in ("x", "y")):
            dx, dy = pose["x"] - grid["origin"]["x"], pose["y"] - grid["origin"]["y"]
            yaw = grid["origin"]["yaw"]
            column = math.floor((math.cos(yaw) * dx + math.sin(yaw) * dy) / grid["resolution"])
            row = math.floor((-math.sin(yaw) * dx + math.cos(yaw) * dy) / grid["resolution"])
            if not (0 <= column < grid["width"] and 0 <= row < grid["height"]):
                coverage = "outside_grid"
                issues.append("pose_outside_map")
            else:
                cell = cells[row * grid["width"] + column]
                coverage = "unknown_cell" if cell == -1 else "known_free" if cell == 0 else "occupied_cell"
                if cell != 0:
                    issues.append("pose_not_in_known_free_cell")
    if all(_number(value.get(key)) for value in (pose, loc) for key in ("x", "y", "yaw")):
        position_error = math.hypot(pose["x"] - loc["x"], pose["y"] - loc["y"])
        heading_error = abs(math.remainder(pose["yaw"] - loc["yaw"], 2 * math.pi))
        result.update(position_disagreement_m=position_error, heading_disagreement_rad=heading_error)
        if position_error > 0.5:
            issues.append("tf_localization_position_disagreement")
        if heading_error > 0.25:
            issues.append("tf_localization_heading_disagreement")
    result["localization_consistency_passed"] = not issues
    if not set(issues).difference(("pose_outside_map", "pose_not_in_known_free_cell")):
        result["map_coverage"] = coverage
    return result
