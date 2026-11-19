"""Frozen registered RGB-D observations for the offline decision path."""
from dataclasses import dataclass

import numpy as np


def validate_intrinsics(intrinsics):
    if intrinsics.shape != (3, 3) or intrinsics.dtype.kind not in "fiu" or not np.isfinite(intrinsics).all():
        raise ValueError("invalid pinhole camera matrix")
    if (not np.allclose(intrinsics[2], [0, 0, 1]) or
            not np.allclose([intrinsics[0, 1], intrinsics[1, 0]], 0) or
            min(intrinsics[0, 0], intrinsics[1, 1]) <= 0):
        raise ValueError("intrinsics must describe a rectified pinhole camera")


def validate_transform(transform, name):
    if transform.shape != (4, 4) or transform.dtype.kind not in "fiu" or not np.isfinite(transform).all():
        raise ValueError(f"invalid {name} transform")
    rotation = transform[:3, :3]
    if (not np.allclose(transform[3], [0, 0, 0, 1]) or
            not np.allclose(rotation.T @ rotation, np.eye(3), atol=1e-5) or
            not np.isclose(np.linalg.det(rotation), 1, atol=1e-5)):
        raise ValueError(f"{name} transform must be rigid and right-handed")


def validate_times(stamps, max_skew_ns, source):
    if type(max_skew_ns) is not int or max_skew_ns < 0:
        raise ValueError("max_skew_ns must be a nonnegative integer")
    if any(type(stamp) is not int or stamp < 0 for stamp in stamps):
        raise ValueError("observation timestamps must be nonnegative integer nanoseconds")
    if max(stamps) - min(stamps) > max_skew_ns:
        raise ValueError(f"{source} exceed the replay skew limit")


@dataclass(frozen=True)
class Observation:
    rgb: np.ndarray
    depth_m: np.ndarray
    instances: np.ndarray
    intrinsics: np.ndarray
    base_from_optical: np.ndarray
    boxes: tuple
    distances: dict
    segmentation: str

    @classmethod
    def load(cls, source, metadata, max_skew_ns, button_mask=None, *, segment=None):
        stamps = [metadata[key] for key in ("rgb_ns", "depth_ns", "transform_ns")]
        validate_times(stamps, max_skew_ns, "RGB, depth and transform")
        if metadata["rgb_optical_frame"] != metadata["depth_optical_frame"]:
            raise ValueError("depth must be registered to the RGB optical frame")
        if metadata["transform_source_frame"] != metadata["rgb_optical_frame"]:
            raise ValueError("transform source does not match the image optical frame")
        if metadata["transform_target_frame"] != metadata["base_frame"]:
            raise ValueError("transform target does not match the declared base frame")
        if any(not isinstance(metadata[key], str) or not metadata[key].strip()
               for key in ("rgb_optical_frame", "base_frame", "clock_domain")):
            raise ValueError("frame names and shared clock domain are required")
        if metadata["segmentation"] not in ("scene", "buttons"):
            raise ValueError("segmentation must declare scene or buttons")
        with np.load(source, allow_pickle=False) as arrays:
            rgb, depth, intrinsics, transform = (
                arrays[key] for key in ("rgb", "depth_m", "intrinsics", "base_from_optical")
            )
            mask = arrays["instances"] if segment is None else None
        if rgb.dtype != np.uint8 or rgb.ndim != 3 or rgb.shape[2] != 3 or min(rgb.shape[:2]) < 32:
            raise ValueError("rgb must be an RGB uint8 image of at least 32 by 32 pixels")
        if depth.shape != rgb.shape[:2] or depth.dtype.kind != "f":
            raise ValueError("depth must be floating-point optical Z in meters on the RGB pixel grid")
        validate_intrinsics(intrinsics)
        validate_transform(transform, "optical-to-base")
        if segment is not None:
            mask = segment(rgb)
        if mask.shape != depth.shape or mask.dtype.kind not in "iu" or (mask < 0).any():
            raise ValueError("instances must be nonnegative integer labels on the RGB grid")
        is_button_panel = metadata["segmentation"] == "buttons"
        if is_button_panel:
            if button_mask is None or mask.max() > 255:
                raise ValueError("button segmentation needs the upstream filter and instance IDs within uint8")
            mask = button_mask(rgb, mask.astype(np.uint8))
        labels = [int(label) for label in np.unique(mask) if label != 0]
        if len(labels) > 26:
            raise ValueError("the upstream SoM alphabet supports at most 26 instances")
        boxes = []
        distances = {}
        for label in labels:
            y, x = np.where(mask == label)
            x1, y1, x2, y2 = map(int, (x.min(), y.min(), x.max(), y.max()))
            boxes.append((label, x1, y1, x2, y2))
            cx, cy = (x1 + x2) // 2, (y1 + y2) // 2
            distance = None
            if mask[cy, cx] == label and np.isfinite(depth[cy, cx]) and depth[cy, cx] > 0:
                point = cls._backproject(cx, cy, depth[cy, cx], intrinsics, transform)
                measured = np.linalg.norm(point[:2])
                if np.isfinite(measured):
                    distance = float(measured)
            distances[label] = distance
        if is_button_panel:
            boxes.sort(key=lambda box: box[2])
        else:
            boxes.sort(key=lambda box: (box[1], box[2]))
        for array in (rgb, depth, mask, intrinsics, transform):
            array.setflags(write=False)
        return cls(rgb, depth, mask, intrinsics, transform, tuple(boxes), distances, metadata["segmentation"])

    @staticmethod
    def _backproject(x, y, depth, intrinsics, transform):
        xyz = np.stack(((x - intrinsics[0, 2]) * depth / intrinsics[0, 0],
                        (y - intrinsics[1, 2]) * depth / intrinsics[1, 1], depth), axis=-1)
        return xyz @ transform[:3, :3].T + transform[:3, 3]

    def instance_points(self, label):
        valid = (self.instances == label) & np.isfinite(self.depth_m) & (self.depth_m > 0)
        y, x = np.where(valid)
        return self._backproject(x, y, self.depth_m[y, x], self.intrinsics, self.base_from_optical)
