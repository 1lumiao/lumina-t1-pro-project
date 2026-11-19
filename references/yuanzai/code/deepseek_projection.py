"""Project a calibrated point cloud into the captured RGB image."""

import math
import struct


def depth_view(cloud):
    import cv2
    import numpy as np
    width, height = 640, 480
    focal = 240.0
    zbuffer = np.full((height, width), np.inf, dtype=np.float32)
    semantic = np.full((height, width), -1, dtype=np.int16)
    fields = {field.name: field for field in cloud.fields}
    class_field = fields.get('cls')
    formats = {7: ("f", 4), 8: ("d", 8)}
    for axis in ("x", "y", "z"):
        field = fields.get(axis)
        if field is None or field.datatype not in formats or field.count != 1 or field.offset < 0 or field.offset + formats[field.datatype][1] > cloud.point_step:
            raise ValueError("点云缺少可解码XYZ")
    for row in range(cloud.height):
        for column in range(cloud.width):
            offset = row * cloud.row_step + column * cloud.point_step
            if offset + cloud.point_step > len(cloud.data):
                continue
            point = [struct.unpack_from((">" if cloud.is_bigendian else "<") + formats[fields[axis].datatype][0], cloud.data, offset + fields[axis].offset)[0] for axis in ("x", "y", "z")]
            if not all(math.isfinite(value) for value in point) or point[2] <= 0:
                continue
            pixel_x = math.floor(focal * point[0] / point[2] + width / 2)
            pixel_y = math.floor(focal * point[1] / point[2] + height / 2)
            if 0 <= pixel_x < width and 0 <= pixel_y < height:
                if point[2] < zbuffer[pixel_y, pixel_x]:
                    zbuffer[pixel_y, pixel_x] = point[2]
                    if class_field is not None and class_field.datatype == 2 and class_field.count == 1 and 0 <= class_field.offset < cloud.point_step:
                        semantic[pixel_y, pixel_x] = cloud.data[offset + class_field.offset]
    valid = np.isfinite(zbuffer)
    scaled = np.zeros((height, width), dtype=np.uint8)
    scaled[valid] = (np.clip(zbuffer[valid], 0, 5) / 5 * 255).astype(np.uint8)
    image = cv2.applyColorMap(scaled, cv2.COLORMAP_TURBO)
    image[~valid] = 0
    contours, _ = cv2.findContours((valid * 255).astype(np.uint8), cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    cv2.drawContours(image, contours, -1, (180, 180, 180), 1)
    labels = {11: 'person', 12: 'robot body', 16: 'wall', 24: 'obstacle', 26: 'floor', 29: 'table'}
    for identifier, label in labels.items():
        mask = (semantic == identifier).astype(np.uint8)
        count, _, stats, centers = cv2.connectedComponentsWithStats(mask, 8)
        for component in range(1, count):
            if stats[component, cv2.CC_STAT_AREA] < 80:
                continue
            center_x, center_y = (int(value) for value in centers[component])
            cv2.putText(image, label, (max(0, center_x - 20), center_y), cv2.FONT_HERSHEY_SIMPLEX, .4, (255, 255, 255), 1)
    for column in range(1, 5):
        cv2.line(image, (column * width // 5, 0), (column * width // 5, height - 1), (60, 60, 60), 1)
    for row in range(1, 4):
        cv2.line(image, (0, row * height // 4), (width - 1, row * height // 4), (60, 60, 60), 1)
    cv2.putText(image, 'DEPTH VIEW | black: no points | colors: 0-5m | labels: factory classes',
                (5, 15), cv2.FONT_HERSHEY_SIMPLEX, .35, (255, 255, 255), 1)
    geometry_coverage = float(np.count_nonzero(valid)) / (width * height)
    success, encoded = cv2.imencode('.jpg', image)
    if not success:
        raise ValueError("深度视图编码失败")
    stamp = cloud.header.stamp.sec + cloud.header.stamp.nanosec * 1e-9
    geometry = {"camera_id": "virtual_pointcloud_view", "width": width, "height": height, "stamp_sec": stamp,
                "point_coverage_fraction": geometry_coverage,
                "annotation_note": "grid and text are overlays, not measured surfaces; labels are factory semantic classes, not object identities"}
    calibration = {"camera_id": geometry["camera_id"], "cloud_frame": cloud.header.frame_id,
                   "image_width": width, "image_height": height, "model": "pinhole",
                   "fx": focal, "fy": focal, "cx": width / 2, "cy": height / 2,
                   "cloud_to_camera_rotation": [1, 0, 0, 0, 1, 0, 0, 0, 1],
                   "cloud_to_camera_translation_m": [0, 0, 0], "source": "same_pointcloud_virtual_projection"}
    return bytes(encoded), geometry, calibration


def measure_target(cloud, calibration, region, image):
    if calibration.get("camera_id") != image["camera_id"] or calibration.get("cloud_frame") != cloud.header.frame_id:
        return {"available": False, "reason": "calibration_source_mismatch"}
    if calibration.get("image_width") != image["width"] or calibration.get("image_height") != image["height"]:
        return {"available": False, "reason": "calibration_image_size_mismatch"}
    stamp = cloud.header.stamp.sec + cloud.header.stamp.nanosec * 1e-9
    skew = abs(stamp - image["stamp_sec"])
    if skew > calibration.get("max_time_skew_sec", 0.2):
        return {"available": False, "reason": "image_cloud_time_mismatch", "time_skew_sec": skew}
    if not isinstance(region, list) or len(region) != 4 or any(type(value) not in (int, float) or not math.isfinite(value) for value in region) or not 0 <= region[0] < region[2] <= 1 or not 0 <= region[1] < region[3] <= 1:
        raise ValueError("目标区域必须为RGB归一化[left,top,right,bottom]")
    model = calibration.get("model")
    if model not in ("pinhole", "equidistant", "measured_projection"):
        return {"available": False, "reason": "unsupported_projection_model"}
    projection = calibration.get("projection_matrix") if model == "measured_projection" else None
    if model == "measured_projection" and (not projection or len(projection) != 3 or any(len(row) != 4 or any(not math.isfinite(value) for value in row) for row in projection)):
        raise ValueError("测量投影矩阵必须是有限的3x4矩阵")
    rotation = calibration.get("cloud_to_camera_rotation", [1, 0, 0, 0, 1, 0, 0, 0, 1])
    translation = calibration.get("cloud_to_camera_translation_m", [0, 0, 0])
    if len(rotation) != 9 or len(translation) != 3:
        raise ValueError("标定变换维度无效")
    intrinsic = [calibration.get(key, default) for key, default in zip(("fx", "fy", "cx", "cy"), (1, 1, 0, 0))]
    coefficients = calibration.get("distortion", [])
    if any(not math.isfinite(value) for value in rotation + translation + intrinsic + coefficients) or intrinsic[0] <= 0 or intrinsic[1] <= 0:
        raise ValueError("标定参数无效")
    if model == "equidistant" and len(coefficients) != 4:
        raise ValueError("鱼眼模型需要四个畸变系数")
    if model == "pinhole" and coefficients:
        return {"available": False, "reason": "pinhole_requires_rectified_image"}
    fields = {field.name: field for field in cloud.fields}
    formats = {7: ("f", 4), 8: ("d", 8)}
    for axis in ("x", "y", "z"):
        field = fields.get(axis)
        if field is None or field.datatype not in formats or field.count != 1 or field.offset < 0 or field.offset + formats[field.datatype][1] > cloud.point_step:
            return {"available": False, "reason": "unsupported_xyz_layout"}
    visible = {}
    for row in range(cloud.height):
        for column in range(cloud.width):
            start = row * cloud.row_step + column * cloud.point_step
            if start + cloud.point_step > len(cloud.data):
                continue
            point = [struct.unpack_from((">" if cloud.is_bigendian else "<") + formats[fields[axis].datatype][0], cloud.data, start + fields[axis].offset)[0] for axis in ("x", "y", "z")]
            if not all(math.isfinite(value) for value in point) or sum(value * value for value in point) == 0:
                continue
            camera_point = [sum(rotation[index * 3 + axis] * point[axis] for axis in range(3)) + translation[index] for index in range(3)]
            homogeneous = [sum(projection[index][axis] * point[axis] for axis in range(3)) + projection[index][3]
                           for index in range(3)] if projection else None
            if (homogeneous[2] if homogeneous else camera_point[2]) <= 0:
                continue
            horizontal, vertical = (0, 0) if homogeneous else (camera_point[0] / camera_point[2], camera_point[1] / camera_point[2])
            if model == "equidistant":
                radius = math.hypot(horizontal, vertical)
                theta = math.atan(radius)
                distorted = theta * (1 + sum(value * theta ** (2 * (index + 1)) for index, value in enumerate(coefficients)))
                scale = distorted / radius if radius else 1
                horizontal *= scale
                vertical *= scale
            pixel_x = intrinsic[0] * horizontal + intrinsic[2]
            pixel_y = intrinsic[1] * vertical + intrinsic[3]
            if homogeneous:
                pixel_x, pixel_y = homogeneous[0] / homogeneous[2], homogeneous[1] / homogeneous[2]
            column_index, row_index = math.floor(pixel_x), math.floor(pixel_y)
            if not 0 <= column_index < image["width"] or not 0 <= row_index < image["height"]:
                continue
            pixel = (column_index, row_index)
            previous = visible.get(pixel)
            if previous is None or camera_point[2] < previous[2]:
                visible[pixel] = camera_point
    points = [point for (column, row), point in visible.items()
              if region[0] * image["width"] <= column < region[2] * image["width"]
              and region[1] * image["height"] <= row < region[3] * image["height"]]
    depths = [point[2] for point in points]
    distances = [math.sqrt(sum(value * value for value in point)) for point in points]
    depths.sort()
    distances.sort()
    return {"available": bool(depths), "reason": None if depths else "no_projected_points_in_region",
            "region_normalized": region, "projected_points": len(depths),
            "median_optical_depth_m": depths[len(depths) // 2] if depths and not projection else None,
            "median_range_from_camera_m": distances[len(distances) // 2] if distances and not projection else None,
            "minimum_range_from_camera_m": distances[0] if distances and not projection else None,
            "median_range_from_cloud_origin_m": distances[len(distances) // 2] if distances else None,
            "distance_reference": cloud.header.frame_id if projection else "calibrated_camera_origin",
            "percentile_10_range_m": distances[int((len(distances) - 1) * .1)] if distances else None,
            "percentile_90_range_m": distances[int((len(distances) - 1) * .9)] if distances else None,
            "median_xyz_from_camera_m": [sorted(point[axis] for point in points)[len(points) // 2]
                                         for axis in range(3)] if points and not projection else None,
            "median_xyz_from_cloud_origin_m": [sorted(point[axis] for point in points)[len(points) // 2]
                                               for axis in range(3)] if points and projection else None,
            "camera_id": image["camera_id"], "cloud_frame": cloud.header.frame_id,
            "time_skew_sec": skew, "calibration_source": calibration.get("source"),
            "measurement_scope": "visible_front_surface_pixels_inside_rectangle_not_object_segmentation"}
