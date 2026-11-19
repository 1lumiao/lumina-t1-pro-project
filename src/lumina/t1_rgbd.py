"""Project an archived factory point cloud onto its rectified RGB frame."""

import numpy as np

from .observation import validate_intrinsics, validate_times, validate_transform


def decode_image(raw, image, channel_order=None):
    height, width, step = (image[key] for key in ("height", "width", "step"))
    order = {"rgb8": "rgb", "bgr8": "bgr", "8UC3": channel_order}.get(image["encoding"])
    if order not in ("rgb", "bgr"):
        raise ValueError("an explicit channel order is required for 8UC3")
    if min(height, width) < 32 or step < width * 3 or len(raw) != height * step:
        raise ValueError("invalid image dimensions, stride or payload size")
    packed = np.frombuffer(raw, dtype=np.uint8).reshape(height, step)[:, :width * 3]
    rgb = packed.reshape(height, width, 3)
    return np.ascontiguousarray(rgb if order == "rgb" else rgb[..., ::-1])


def decode_xyz(raw, cloud):
    height, width, row_step, point_step = (cloud[key] for key in ("height", "width", "row_step", "point_step"))
    if min(height, width, point_step) < 1 or row_step < point_step * width or len(raw) != row_step * height:
        raise ValueError("invalid point cloud dimensions, stride or payload size")
    byte_order = ">" if cloud["is_bigendian"] else "<"
    fields = {field["name"]: field for field in cloud["fields"]}
    if len(fields) != len(cloud["fields"]):
        raise ValueError("duplicate point cloud fields")
    axes = []
    for name in ("x", "y", "z"):
        field = fields[name]
        scalar = {7: "f4", 8: "f8"}.get(field["datatype"])
        if scalar is None or field["count"] != 1:
            raise ValueError("XYZ fields must be scalar floating point")
        dtype = np.dtype(byte_order + scalar)
        offset = field["offset"]
        if offset < 0 or offset + dtype.itemsize > point_step:
            raise ValueError("XYZ field lies outside the point record")
        axes.append(np.ndarray((height, width), dtype=dtype, buffer=raw, offset=offset,
                               strides=(row_step, point_step)).ravel())
    return np.stack(axes, axis=1)


def projected_optical_samples(points, intrinsics, height, width):
    validate_intrinsics(intrinsics)
    rows = np.flatnonzero(np.isfinite(points).all(axis=1) & (points[:, 2] > 0) &
                          (points[:, 2] <= np.finfo(np.float32).max))
    x, y, z = points[rows].T
    with np.errstate(over="ignore", divide="ignore", invalid="ignore"):
        u = intrinsics[0, 0] * (x / z) + intrinsics[0, 2]
        v = intrinsics[1, 1] * (y / z) + intrinsics[1, 2]
    inside = (0 <= u) & (u < width) & (0 <= v) & (v < height)
    if not inside.any():
        raise ValueError("no forward cloud points project inside the rectified RGB")
    index = np.floor(v[inside]).astype(np.intp) * width + np.floor(u[inside]).astype(np.intp)
    return index, rows[inside]


def project_optical_depth(points, intrinsics, height, width):
    index, rows = projected_optical_samples(points, intrinsics, height, width)
    depth = np.full(height * width, np.inf, dtype=np.float32)
    np.minimum.at(depth, index, points[rows, 2])
    depth[~np.isfinite(depth)] = np.nan
    return depth.reshape(height, width)


def optical_point_at_pixel(points, intrinsics, height, width, x, y):
    if not (0 <= x < width and 0 <= y < height):
        raise ValueError("native pixel is outside the rectified image")
    pixels, rows = projected_optical_samples(points, intrinsics, height, width)
    matches = rows[pixels == y * width + x]
    if matches.size != 1:
        raise ValueError(f"selected pixel has {matches.size} projected cloud points; exactly one is required")
    row = int(matches[0])
    return points[row], row


def freeze_factory_rgbd(source, capture):
    rgb_frame = capture["rgb_optical_frame"]
    cloud_frame = capture["cloud_frame"]
    base_frame = capture["base_frame"]
    for field in ("rgb_optical_frame", "cloud_frame", "base_frame", "clock_domain", "calibration_source"):
        if not isinstance(capture[field], str) or not capture[field].strip():
            raise ValueError(f"missing {field}")
    if capture["image_processing"] != "factory_rectified":
        raise ValueError("factory rectified RGB and its matching pinhole calibration are required")
    if (capture["cloud_transform_source_frame"], capture["cloud_transform_target_frame"]) != (cloud_frame, rgb_frame):
        raise ValueError("cloud-to-optical transform frames do not match the cloud and RGB")
    if (capture["transform_source_frame"], capture["transform_target_frame"]) != (rgb_frame, base_frame):
        raise ValueError("optical-to-base transform frames do not match the RGB and base")
    stamps = [capture[key] for key in ("rgb_ns", "cloud_ns", "cloud_transform_ns", "transform_ns")]
    validate_times(stamps, capture["max_skew_ns"], "RGB, cloud and transforms")
    if min(stamps) == 0:
        raise ValueError("capture and effective transform timestamps must be positive")
    with np.load(source, allow_pickle=False) as bundle:
        rgb, xyz, intrinsics, optical_from_cloud, base_from_optical = (
            bundle[key] for key in ("rgb", "cloud_xyz_m", "intrinsics", "optical_from_cloud", "base_from_optical")
        )
    if rgb.dtype != np.uint8 or rgb.ndim != 3 or rgb.shape[2] != 3 or min(rgb.shape[:2]) < 32:
        raise ValueError("expected uint8 rectified RGB")
    height, width = rgb.shape[:2]
    if [width, height] != capture["calibration_image_wh"]:
        raise ValueError("RGB resolution does not match its calibration")
    if xyz.ndim != 2 or xyz.shape[1] != 3 or xyz.dtype.kind != "f":
        raise ValueError("cloud_xyz_m must be an N by 3 floating-point array in meters")
    validate_transform(optical_from_cloud, "cloud-to-optical")
    validate_transform(base_from_optical, "optical-to-base")
    valid = np.isfinite(xyz).all(axis=1) & np.any(xyz != 0, axis=1)
    points = xyz[valid].astype(np.float64) @ optical_from_cloud[:3, :3].T + optical_from_cloud[:3, 3]
    depth = project_optical_depth(points, intrinsics, height, width)
    return {"rgb": rgb, "depth_m": depth, "intrinsics": intrinsics,
            "base_from_optical": base_from_optical}
