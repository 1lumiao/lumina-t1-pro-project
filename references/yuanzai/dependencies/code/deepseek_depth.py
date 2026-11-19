import math
import json
import os
import struct
import time


def summarize_depth(message, region=None):
    formats = {"16UC1": ("H", 2, 0.001), "32FC1": ("f", 4, 1.0)}
    encoding = message.encoding.upper()
    if encoding not in formats:
        return {"available": False, "reason": "unsupported_encoding", "encoding": encoding}
    code, size, scale = formats[encoding]
    region = region or [0, 0, 1, 1]
    if len(region) != 4 or any(type(value) not in (int, float) or not math.isfinite(value) for value in region) or not 0 <= region[0] < region[2] <= 1 or not 0 <= region[1] < region[3] <= 1:
        raise ValueError("深度区域应为归一化[left,top,right,bottom]")
    left, top = int(region[0] * message.width), int(region[1] * message.height)
    right, bottom = math.ceil(region[2] * message.width), math.ceil(region[3] * message.height)
    values = []
    cells = [[] for _ in range(15)]
    for row in range(top, bottom, max(1, (bottom - top) // 40)):
        for column in range(left, right, max(1, (right - left) // 60)):
            offset = row * message.step + column * size
            if offset + size <= len(message.data):
                value = struct.unpack_from((">" if message.is_bigendian else "<") + code, message.data, offset)[0] * scale
                if math.isfinite(value) and value > 0:
                    values.append(value)
                    cell = min(2, row * 3 // message.height) * 5 + min(4, column * 5 // message.width)
                    cells[cell].append(value)
    values.sort()
    return {"available": bool(values), "frame_id": message.header.frame_id,
            "region_normalized": region, "image_width": message.width, "image_height": message.height,
            "stamp_sec": message.header.stamp.sec, "encoding": encoding,
            "valid_samples": len(values), "minimum_depth_m": values[0] if values else None,
            "median_depth_m": values[len(values) // 2] if values else None,
            "grid_rows": 3, "grid_columns": 5,
            "grid": [{"row": index // 5, "column": index % 5,
                      "valid_samples": len(cell), "minimum_depth_m": min(cell) if cell else None,
                      "median_depth_m": sorted(cell)[len(cell) // 2] if cell else None}
                     for index, cell in enumerate(cells)],
            "depth_definition": "optical_axis_depth_not_euclidean_range",
            "unit_assumption": "16UC1 millimeters; 32FC1 meters; sensor calibration not verified",
            "object_association_verified": False, "collision_free_verified": False}


def summarize_cloud(message):
    fields = {field.name: field for field in message.fields}
    result = {"available": False, "frame_id": message.header.frame_id,
              "stamp_sec": message.header.stamp.sec, "geometry_decoded": False,
              "coordinate_convention_verified": False, "collision_free_verified": False}
    formats = {7: ("f", 4), 8: ("d", 8)}
    if message.point_step <= 0 or any(axis not in fields for axis in ("x", "y", "z")):
        return {**result, "reason": "missing_xyz_or_invalid_stride"}
    for axis in ("x", "y", "z"):
        field = fields[axis]
        if field.datatype not in formats or field.count != 1 or field.offset < 0 or field.offset + formats[field.datatype][1] > message.point_step:
            return {**result, "reason": "unsupported_xyz_layout"}
    sectors = [[] for _ in range(12)]
    bounds = [[math.inf, -math.inf] for _ in range(3)]
    count = 0
    nearest = None
    ranges = []
    semantic = {}
    class_field = fields.get("cls")
    confidence = fields.get("confidence")
    labels = {11: "adult", 12: "robot_body", 15: "ceiling", 16: "hardwall",
              17: "glass", 24: "obstacle", 26: "floor", 27: "bed", 28: "appliance",
              29: "table", 30: "door"}
    total = message.width * message.height
    for index in range(0, total, max(1, (total + 4095) // 4096)):
        row, column = divmod(index, message.width)
        start = row * message.row_step + column * message.point_step
        if start + message.point_step > len(message.data):
            continue
        if confidence is not None and confidence.datatype == 7 and confidence.count == 1 and 0 <= confidence.offset <= message.point_step - 4:
            quality = struct.unpack_from((">" if message.is_bigendian else "<") + "f", message.data, start + confidence.offset)[0]
            if not math.isfinite(quality) or quality <= 0:
                continue
        point = [struct.unpack_from((">" if message.is_bigendian else "<") + formats[fields[axis].datatype][0],
                                    message.data, start + fields[axis].offset)[0] for axis in ("x", "y", "z")]
        if not all(math.isfinite(value) for value in point):
            continue
        distance = math.sqrt(sum(value * value for value in point))
        if distance <= 0:
            continue
        count += 1
        ranges.append(distance)
        if class_field is not None and class_field.datatype == 2 and class_field.count == 1 and 0 <= class_field.offset < message.point_step:
            identifier = message.data[start + class_field.offset]
            semantic.setdefault(identifier, []).append(distance)
        if nearest is None or distance < nearest["range_m"]:
            nearest = {"xyz_m": point, "range_m": distance}
        for axis, value in enumerate(point):
            bounds[axis][0] = min(bounds[axis][0], value)
            bounds[axis][1] = max(bounds[axis][1], value)
        sector = min(11, int((math.atan2(point[1], point[0]) + math.pi) / (2 * math.pi) * 12))
        sectors[sector].append(distance)
    result.update(available=count > 0, geometry_decoded=True, sampled_points=count,
                  range_statistics=distance_statistics(ranges),
                  semantic_distances=[{"class_id": identifier, "label": labels.get(identifier, "class_" + str(identifier)),
                                       **distance_statistics(values)} for identifier, values in sorted(semantic.items())],
                  nearest_sample=nearest,
                  total_points=total, xyz_bounds=bounds if count else None,
                  unit_assumption="standard PointCloud2 XYZ meters; source not calibrated",
                  sectors=[{"azimuth_min_deg": -180 + index * 30,
                            "azimuth_max_deg": -150 + index * 30,
                            "valid_samples": len(values),
                            "minimum_range_m": min(values) if values else None}
                           for index, values in enumerate(sectors)])
    return result


def distance_statistics(values):
    ordered = sorted(values)
    return {"sample_count": len(ordered),
            "minimum_m": ordered[0] if ordered else None,
            "percentile_10_m": ordered[int((len(ordered) - 1) * .1)] if ordered else None,
            "median_m": ordered[len(ordered) // 2] if ordered else None,
            "percentile_90_m": ordered[int((len(ordered) - 1) * .9)] if ordered else None}


def summarize_odometry(message, origin=None):
    pose = message.pose.pose
    position = [pose.position.x, pose.position.y, pose.position.z]
    quaternion = [pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w]
    if not all(math.isfinite(value) for value in position + quaternion) or abs(sum(value * value for value in quaternion) - 1) > 0.05 or not message.header.frame_id:
        return {"available": False, "reason": "invalid_odometry_pose"}
    rotation_x, rotation_y, rotation_z, rotation_w = quaternion
    yaw = math.atan2(2 * (rotation_w * rotation_z + rotation_x * rotation_y),
                     1 - 2 * (rotation_y * rotation_y + rotation_z * rotation_z))
    result = {"available": True, "frame_id": message.header.frame_id,
              "child_frame_id": message.child_frame_id, "stamp_sec": message.header.stamp.sec,
              "position_xyz_m": position, "orientation_xyzw": quaternion, "yaw_rad": yaw,
              "covariance_diagonal": [value if math.isfinite(value) else None for value in message.pose.covariance[::7]],
              "accuracy_verified": False, "map_localization_verified": False}
    if origin and origin["frame_id"] == result["frame_id"] and origin["child_frame_id"] == result["child_frame_id"]:
        delta = [current - initial for current, initial in zip(position, origin["position_xyz_m"])]
        initial_yaw = origin["yaw_rad"]
        result["relative_to_session_origin"] = {
            "forward_m": math.cos(initial_yaw) * delta[0] + math.sin(initial_yaw) * delta[1],
            "left_m": -math.sin(initial_yaw) * delta[0] + math.cos(initial_yaw) * delta[1],
            "height_change_m": delta[2], "displacement_m": math.sqrt(sum(value * value for value in delta)),
            "yaw_change_rad": math.atan2(math.sin(yaw - initial_yaw), math.cos(yaw - initial_yaw)),
            "origin_stamp_sec": origin["stamp_sec"]}
    return result


class DepthObservations:
    def __init__(self, node):
        from sensor_msgs.msg import Image, PointCloud2
        from nav_msgs.msg import Odometry
        from nav_msgs.msg import OccupancyGrid
        from rclpy.qos import qos_profile_sensor_data
        self.samples = {}
        self.origin = None
        from deepseek_local_path import load_path_config
        self.local_path_config = load_path_config()
        self.rgb_cloud_sample = None
        self.virtual_reference = None
        self.projection_calibration = None
        if os.environ.get("T1_RGB_CLOUD_CALIBRATION"):
            with open(os.environ["T1_RGB_CLOUD_CALIBRATION"]) as stream:
                self.projection_calibration = json.load(stream)
        self.subscriptions = [
            node.create_subscription(Image, "/metoak/camera/depth/left",
                                     lambda message: self.receive("depth", message), qos_profile_sensor_data),
            node.create_subscription(PointCloud2, "/general_recover/ray_scan",
                                     lambda message: self.receive("cloud", message), qos_profile_sensor_data),
            node.create_subscription(Odometry, "/odom",
                                     lambda message: self.receive("odometry", message), qos_profile_sensor_data)]
        for topic in ("/percep/tof/front/point_cloud", "/percep/tof/combined/point_cloud",
                      "/percep/tof/rear/point_cloud", "/percep/tof/main/point_cloud",
                      "/perception/percep_fusion/point_cloud", "/percep/cloud"):
            self.subscriptions.append(node.create_subscription(
                PointCloud2, topic, lambda message, topic=topic: self.receive(topic, message), qos_profile_sensor_data))
        self.subscriptions.append(node.create_subscription(
            OccupancyGrid, self.local_path_config["map_topic"] if self.local_path_config else "/follow/viz/semantic_planning_map",
            lambda message: self.receive("planning_map", message), qos_profile_sensor_data))

    def receive(self, kind, message):
        self.samples[kind] = (message, time.monotonic())
        if kind == "odometry":
            pose = summarize_odometry(message)
            if pose["available"] and (self.origin is None or self.origin["frame_id"] != pose["frame_id"] or self.origin["child_frame_id"] != pose["child_frame_id"]):
                self.origin = pose

    def measure_region(self, region):
        sample = self.samples.get("depth")
        if sample is None:
            return {"available": False, "reason": "no_depth_sample"}
        message, received = sample
        age = time.monotonic() - received
        if age > 3:
            return {"available": False, "reason": "stale", "age_sec": age}
        return {**summarize_depth(message, region), "age_sec": age,
                "region_frame": "depth_image", "rgb_registration_verified": False}

    def capture_rgb_reference(self):
        self.rgb_cloud_sample = self.samples.get(self.projection_calibration["cloud_topic"]) if self.projection_calibration else None
        self.virtual_reference = None

    def capture_depth_view(self):
        from deepseek_projection import depth_view
        sample = self.samples.get('/percep/cloud')
        if sample is None:
            raise ValueError("未收到厂家双目点云")
        cloud, received = sample
        encoded, geometry, calibration = depth_view(cloud)
        self.virtual_reference = (cloud, geometry, calibration)
        return encoded, geometry, time.monotonic() - received

    def measure_rgb_region(self, region, image):
        from deepseek_projection import measure_target
        if self.virtual_reference is not None:
            cloud, geometry, calibration = self.virtual_reference
            result = measure_target(cloud, calibration, region, geometry)
            result['view_type'] = 'virtual_depth_view_not_rgb'
            return result
        if self.projection_calibration is None:
            return {"available": False, "reason": "rgb_cloud_calibration_not_configured"}
        sample = self.rgb_cloud_sample
        if sample is None:
            return {"available": False, "reason": "calibrated_cloud_not_received"}
        if image is None:
            return {"available": False, "reason": "capture_rgb_image_with_look_first"}
        message, received = sample
        return {**measure_target(message, self.projection_calibration, region, image),
                "cloud_age_sec": time.monotonic() - received}

    def snapshot(self):
        result = {"depth": {"available": False}, "cloud": {"available": False},
                  "stereo_depth": {"available": False},
                  "odometry": {"available": False},
                  "point_cloud_sources": {}, "planning_map": {"available": False},
                  "camera_registration_verified": False, "navigation_verified": False}
        for kind, (message, received) in self.samples.items():
            age = time.monotonic() - received
            if age > 3:
                if kind.startswith('/'):
                    result["point_cloud_sources"][kind] = {"available": False, "age_sec": age, "reason": "stale"}
                else:
                    result[kind] = {"available": False, "age_sec": age, "reason": "stale"}
                continue
            if kind.startswith('/'):
                result["point_cloud_sources"][kind] = {**summarize_cloud(message), "age_sec": age, "topic": kind}
                continue
            if kind == "depth":
                result[kind] = summarize_depth(message)
            elif kind == "cloud":
                result[kind] = summarize_cloud(message)
            elif kind == "planning_map":
                info = message.info
                result[kind] = {"available": bool(message.data), "frame_id": message.header.frame_id,
                                "stamp_sec": message.header.stamp.sec, "width": info.width,
                                "height": info.height, "resolution_m": info.resolution,
                                "origin_xyz_m": [info.origin.position.x, info.origin.position.y, info.origin.position.z],
                                "free_cells": sum(value == 0 for value in message.data),
                                "occupied_cells": sum(value >= 50 for value in message.data),
                                "unknown_cells": sum(value < 0 for value in message.data),
                                "semantic_cost_interpretation_verified": False}
            else:
                result[kind] = summarize_odometry(message, self.origin)
            result[kind]["age_sec"] = age
        sources = [source for source in result["point_cloud_sources"].values() if source["available"]]
        result["stereo_depth"] = result["point_cloud_sources"].get("/percep/cloud", {"available": False})
        if sources:
            preferred = next((source for source in sources if source["topic"] == "/percep/tof/rear/point_cloud"),
                             min(sources, key=lambda source: source["age_sec"]))
            result["cloud"] = preferred
        result["sensor_direction_note"] = "Factory T1 combiner configuration: rear_tof_sensor is physically front; front_tof_sensor is physically rear."
        result["navigation_readiness"] = {
            "local_position_received": result["odometry"]["available"],
            "range_received": result["depth"]["available"] or result["cloud"]["available"],
            "ready": False,
            "missing": ["RGB/depth registration and sensor-to-body transforms",
                        "target position in navigation frame", "verified navigation executor and obstacle map"],
        }
        return result
