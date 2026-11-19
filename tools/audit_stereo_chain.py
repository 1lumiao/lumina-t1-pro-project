"""Compare two independent right-camera-to-base paths; never export calibration."""
import argparse
import json
from pathlib import Path

import numpy as np


def rigid(value):
    matrix = np.asarray(value, dtype=float)
    if (matrix.shape != (4, 4) or not np.isfinite(matrix).all()
            or not np.allclose(matrix[3], [0, 0, 0, 1])
            or not np.allclose(matrix[:3, :3].T @ matrix[:3, :3], np.eye(3), atol=2e-5)
            or not np.isclose(np.linalg.det(matrix[:3, :3]), 1, atol=2e-5)):
        raise ValueError("finite right-handed rigid 4x4 matrix required")
    return matrix


def compare(base_from_left, base_from_right, left_from_right):
    left, right, stereo = map(rigid, (base_from_left, base_from_right, left_from_right))
    predicted = left @ stereo
    # Project rounded rotation matrices to SO(3) only for the angle diagnostic.
    u, _, vt = np.linalg.svd(right[:3, :3].T @ predicted[:3, :3])
    rotation = u @ vt
    angle = np.degrees(np.arccos(np.clip((np.trace(rotation) - 1) / 2, -1, 1)))
    delta = predicted[:3, 3] - right[:3, 3]
    return {
        "diagnostic_only": True,
        "calibration_accepted": False,
        "comparison": "base_from_left @ left_from_right versus base_from_right",
        "translation_disagreement_m": float(np.linalg.norm(delta)),
        "translation_delta_in_base_m": delta.tolist(),
        "rotation_disagreement_deg": float(angle),
        "body_extrinsics_baseline_m": float(np.linalg.norm(right[:3, 3] - left[:3, 3])),
        "stereo_baseline_m": float(np.linalg.norm(stereo[:3, 3])),
        "note": "Closure agreement alone cannot prove physical calibration or image registration.",
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("input", type=Path, help="JSON with named 4x4 transforms, translations in meters")
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    data = json.loads(args.input.read_text(encoding="utf-8"))
    result = compare(*(data[key] for key in ("base_from_left", "base_from_right", "left_from_right")))
    result["source_metadata"] = data.get("source_metadata", {})
    args.output.write_text(json.dumps(result, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")


if __name__ == "__main__":
    main()
