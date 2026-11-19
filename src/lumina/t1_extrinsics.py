"""Check right-optical to base calibration against independent 3D measurements."""

import numpy as np

from .observation import validate_transform


def required_text(value, field):
    if not isinstance(value, str) or not value.strip():
        raise ValueError(f"{field} must be a nonempty string")
    return value.strip()


def meters(value, field, *, minimum=0):
    if type(value) not in (int, float) or not np.isfinite(value) or value < minimum:
        raise ValueError(f"{field} must be finite and at least {minimum} m")
    return value


def read_points(rows, name, min_spread_m):
    if not isinstance(rows, list) or len(rows) < 4:
        raise ValueError(f"{name} requires at least four target positions")
    for row in rows:
        for field in ("id", "capture_ref", "measurement_ref"):
            required_text(row[field], field)
    optical, base = (np.asarray([row[field] for row in rows], dtype=float)
                     for field in ("optical_xyz_m", "base_xyz_m"))
    uncertainty = np.array([meters(row["uncertainty_m"], "uncertainty_m") for row in rows])
    for frame, points in (("optical", optical), ("base", base)):
        if points.shape != (len(rows), 3) or not np.isfinite(points).all():
            raise ValueError(f"{name} {frame} coordinates must be finite XYZ triples")
        spread = np.linalg.svd(points - points.mean(axis=0), compute_uv=False) / np.sqrt(len(rows))
        if spread[-1] < min_spread_m:
            raise ValueError(f"{name} {frame} points lack spatial spread")
    if np.any(optical[:, 2] <= 0):
        raise ValueError(f"{name} points must be in front of the optical frame")
    return optical, base, uncertainty


def fit_rigid(optical, base):
    optical_center = optical.mean(axis=0)
    base_center = base.mean(axis=0)
    cross_covariance = (base - base_center).T @ (optical - optical_center)
    u, _, vt = np.linalg.svd(cross_covariance)
    # Enforce a proper rotation even if the unconstrained fit is a reflection.
    correction = np.eye(3)
    correction[2, 2] = np.linalg.det(u @ vt)
    rotation = u @ correction @ vt
    transform = np.eye(4)
    transform[:3, :3] = rotation
    transform[:3, 3] = base_center - rotation @ optical_center
    return transform


def residuals(rows, points, transform):
    optical, base, uncertainty = points
    delta = optical @ transform[:3, :3].T + transform[:3, 3] - base
    error = np.linalg.norm(delta, axis=1)
    upper = error + uncertainty
    return {
        "rms_m": float(np.sqrt(np.mean(error ** 2))),
        "max_error_with_uncertainty_m": float(upper.max()),
        "points": [
            {"id": row["id"], "delta_in_base_m": vector.tolist(), "error_m": float(distance),
             "error_with_uncertainty_m": float(bound)}
            for row, vector, distance, bound in zip(rows, delta, error, upper)
        ],
    }


def check_extrinsics(data):
    if type(data["schema_version"]) is not int or data["schema_version"] != 1:
        raise ValueError("unsupported measurement schema")
    if (data["source_frame"], data["target_frame"], data["units"]) != (
            "head_stereo_right", "base_link", "m"):
        raise ValueError("expected head_stereo_right to base_link in meters")
    if data["sample_kind"] not in ("synthetic", "measured"):
        raise ValueError("sample_kind must be synthetic or measured")
    for field in ("setup_id", "base_reference", "threshold_basis"):
        required_text(data[field], field)
    limit = meters(data["max_error_with_uncertainty_m"], "error limit", minimum=1e-9)
    min_spread = meters(data["min_spread_m"], "minimum spread", minimum=1e-9)

    fit = read_points(data["fit"], "fit", min_spread)
    holdout = read_points(data["holdout"], "holdout", min_spread)
    rows = data["fit"] + data["holdout"]
    for field in ("id", "capture_ref", "measurement_ref"):
        if len({row[field].strip() for row in rows}) != len(rows):
            raise ValueError(f"fit and holdout require distinct {field} values")
    for fit_points, holdout_points in zip(fit[:2], holdout[:2]):
        positions = np.vstack((fit_points, holdout_points))
        if len(np.unique(positions, axis=0)) != len(rows):
            raise ValueError("fit and holdout require distinct target positions")

    if "factory_candidate" in data:
        candidate = data["factory_candidate"]
        required_text(candidate["source_ref"], "factory source_ref")
        transform = np.asarray(candidate["base_from_optical"], dtype=float)
        method = "factory_candidate"
    else:
        transform = fit_rigid(*fit[:2])
        method = "independent_point_fit"
    validate_transform(transform, "base_from_optical")

    result = {
        "sample_kind": data["sample_kind"],
        "method": method,
        "source_frame": data["source_frame"],
        "target_frame": data["target_frame"],
        "setup_id": data["setup_id"],
        "max_error_with_uncertainty_m": limit,
        "calibration_accepted": False,
        "fit": residuals(data["fit"], fit, transform),
        "holdout": residuals(data["holdout"], holdout, transform),
    }
    within_limit = all(result[name]["max_error_with_uncertainty_m"] <= limit
                       for name in ("fit", "holdout"))
    result["status"] = "within_declared_limits" if within_limit else "outside_declared_limits"
    if within_limit:
        result["candidate_base_from_optical"] = transform.tolist()
    return result
