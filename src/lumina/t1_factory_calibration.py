"""Compose factory raw-camera extrinsics with the archived rectification rotation."""

import numpy as np

from .observation import validate_transform


def rectified_right_to_base(extrinsic, rectified_from_raw):
    """Factory convention is p_source = T @ p_target, translation in metres.

    R2 maps raw optical coordinates into rectified optical coordinates.
    This computes the matrix only; physical frame applicability is external.
    """
    if (extrinsic["source"], extrinsic["target"]) != ("base_link", "stereo_right"):
        raise ValueError("expected factory base_link from stereo_right entry")
    raw = np.eye(4)
    raw[:3, :3] = np.asarray(extrinsic["rotation"], dtype=float).reshape(3, 3)
    raw[:3, 3] = np.asarray(extrinsic["translation"], dtype=float)
    validate_transform(raw, "factory base from raw right")
    rectification = np.eye(4)
    rectification[:3, :3] = np.asarray(rectified_from_raw, dtype=float)
    validate_transform(rectification, "rectified right from raw right")
    raw_from_rectified = np.eye(4)
    raw_from_rectified[:3, :3] = rectification[:3, :3].T
    candidate = raw @ raw_from_rectified
    validate_transform(candidate, "factory base from rectified right")
    return candidate
