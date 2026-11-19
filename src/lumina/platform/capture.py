"""Pure conversion of captured factory data into offline localization records."""
from __future__ import annotations

import copy
import hashlib
import json
import math


TOPICS = {
    "slam": ("/slam_state", "aimdk_msgs/msg/SlamState"),
    "grid": ("/grid_map_origin", "nav_msgs/msg/OccupancyGrid"),
    "localization": ("/loc_pose", "nav_msgs/msg/Odometry"),
    "navigation": ("/aima/algo/navi/state", "aimdk_msgs/msg/NaviState"),
}
CURRENT_MAP = ("/aimdk_5Fmsgs/srv/GetCurrentMap", "aimdk_msgs/srv/GetCurrentMap")


def validate_profile(profile):
    """Profile cannot expand this reader into a publisher or command client."""
    if type(profile.get("schema_version")) is not int or profile["schema_version"] != 1:
        raise ValueError("Unsupported capture profile")
    if profile.get("base_frame") != "base_link" or profile.get("map_frame") != "map":
        raise ValueError("Frame changes require a reviewed contract, not a guessed profile")
    if set(profile.get("topics", {})) != set(TOPICS):
        raise ValueError("Unexpected topic roles")
    for role, (name, kind) in TOPICS.items():
        if profile["topics"][role] != {"name": name, "type": kind}:
            raise ValueError("Unreviewed subscription: " + role)
    if profile.get("current_map_service") != {"name": CURRENT_MAP[0], "type": CURRENT_MAP[1]}:
        raise ValueError("Only the reviewed GetCurrentMap query is permitted")
    interfaces = profile.get("inspect_interfaces")
    if not isinstance(interfaces, list) or len(interfaces) > 12:
        raise ValueError("Bound interface inspection to at most twelve definitions")
    allowed = {
        *[kind for _, kind in TOPICS.values()], CURRENT_MAP[1],
        "aimdk_msgs/msg/MapBuildState", "aimdk_msgs/srv/GetMapData",
        "aimdk_msgs/srv/MapCommand", "aimdk_msgs/srv/LoadNaviMap",
        "aimdk_msgs/srv/MMStartLocalization", "aimdk_msgs/srv/SetNaviTask",
        "aimdk_msgs/msg/JointStateArray",
    }
    if any(kind not in allowed for kind in interfaces):
        raise ValueError("Unreviewed interface inspection")


def match_type(name, expected, graph):
    """Require a unique exact graph type; do not import a guessed alternative."""
    return graph.get(name) == [expected]


def stamp(value):
    sec, nano = value["sec"], value["nanosec"]
    if type(sec) is not int or type(nano) is not int or not 0 <= nano < 1_000_000_000:
        raise ValueError("Invalid ROS timestamp")
    return sec + nano / 1e9


def yaw(rotation):
    q = [rotation[k] for k in ("x", "y", "z", "w")]
    if not all(type(v) in (int, float) and math.isfinite(v) for v in q):
        raise ValueError("Invalid quaternion")
    norm = sum(v * v for v in q)
    if not math.isfinite(norm) or abs(norm - 1) > 0.01:
        raise ValueError("Quaternion is not normalized")
    x, y, z, w = (v / math.sqrt(norm) for v in q)
    return math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))


def map_response(value):
    """Response shape comes from the archived manual mapping implementation."""
    header = value["header"]
    if header["header"]["code"] != 0 or header["status"]["value"] not in (0, 1):
        raise ValueError("Current map query was not accepted")
    result = value["map_id"]
    if not isinstance(result, str) or not result:
        raise ValueError("Current map response contains no map ID")
    return result


def make_record(expected, received, transform, map_query, ros_now, wall_now, capture_issues=None):
    """Missing or mismatched data stays missing; it is never filled from expected."""
    issues = list(capture_issues or [])
    result = {
        "schema_version": 1, "ros_now_sec": ros_now, "wall_now_sec": wall_now,
        "expected_map": copy.deepcopy(expected), "loaded_map_id": None,
        "grid": None, "slam": None, "tf_pose": None, "localization_pose": None,
        "capture_issues": issues, "navigation_execution_verified": False, "motion_authorized": False,
    }
    try:
        if not isinstance(map_query, dict) or not 0 <= wall_now - map_query["received_wall_sec"] <= 5:
            raise ValueError("No recent map response")
        result["loaded_map_id"] = map_response(map_query["message"])
    except (KeyError, TypeError, ValueError):
        issues.append("current_map_query_unverified")
    try:
        event = received["slam"]
        state = event["message"]["state_msg"]
        if not isinstance(state, str):
            raise ValueError("Unknown SlamState shape")
        result["slam"] = {"state": state, "received_wall_sec": event["received_wall_sec"]}
    except (KeyError, TypeError, ValueError):
        issues.append("slam_record_unavailable_or_incompatible")
    try:
        value = received["grid"]["message"]
        info = value["info"]
        result["grid"] = {"frame_id": value["header"]["frame_id"], "width": info["width"],
                          "height": info["height"], "resolution": info["resolution"],
                          "origin": {"x": info["origin"]["position"]["x"], "y": info["origin"]["position"]["y"],
                                     "yaw": yaw(info["origin"]["orientation"])},
                          "data": list(value["data"]),
                          "source_stamp_ros_sec": stamp(value["header"]["stamp"])}
    except (KeyError, TypeError, ValueError):
        issues.append("grid_record_unavailable_or_incompatible")
    try:
        value = received["localization"]["message"]
        if value["child_frame_id"] != "base_link":
            raise ValueError("Body frame unverified")
        # Do not relabel or transform an unfamiliar source frame using latest TF.
        if value["header"]["frame_id"] != "map":
            raise ValueError("Localization needs a reviewed time-specific frame conversion")
        pose = value["pose"]["pose"]
        result["localization_pose"] = {"frame_id": value["header"]["frame_id"],
            "stamp_ros_sec": stamp(value["header"]["stamp"]), "x": pose["position"]["x"],
            "y": pose["position"]["y"], "yaw": yaw(pose["orientation"])}
    except (KeyError, TypeError, ValueError):
        issues.append("localization_record_unavailable_or_frame_unverified")
    try:
        if transform["header"]["frame_id"] != "map" or transform["child_frame_id"] != "base_link":
            raise ValueError("Wrong transform frames")
        value = transform["transform"]
        result["tf_pose"] = {"frame_id": "map", "stamp_ros_sec": stamp(transform["header"]["stamp"]),
                             "x": value["translation"]["x"], "y": value["translation"]["y"], "yaw": yaw(value["rotation"])}
    except (KeyError, TypeError, ValueError):
        issues.append("tf_record_unavailable_or_incompatible")
        result["tf_error"] = "No verified map->base_link transform"
    result["observation_timing"] = {
        role: {key: event[key] for key in ("received_wall_sec", "received_ros_sec") if key in event}
        for role, event in received.items()
    }
    return result


def canonical_hash(value):
    return hashlib.sha256(json.dumps(value, sort_keys=True, separators=(",", ":"), allow_nan=False).encode()).hexdigest()
