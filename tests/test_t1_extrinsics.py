import copy
import sys
import unittest
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))
from lumina.t1_extrinsics import check_extrinsics


def synthetic_measurements():
    optical = np.array([
        [0, 0, 0.5], [0.3, 0, 0.5], [0, 0.25, 0.5], [0, 0, 0.9],
        [-0.15, -0.1, 0.6], [0.2, -0.1, 0.6], [-0.15, 0.2, 0.6], [-0.15, -0.1, 1.0],
    ])
    transform = np.array([[0, 0, 1, 0.12], [-1, 0, 0, 0.03],
                          [0, -1, 0, 0.81], [0, 0, 0, 1]])
    base = optical @ transform[:3, :3].T + transform[:3, 3]
    rows = [
        {"id": f"p{i}", "capture_ref": f"synthetic-capture-{i}",
         "measurement_ref": f"synthetic-base-{i}", "optical_xyz_m": point.tolist(),
         "base_xyz_m": base[i].tolist(), "uncertainty_m": 0.002}
        for i, point in enumerate(optical)
    ]
    return {
        "schema_version": 1, "source_frame": "head_stereo_right", "target_frame": "base_link",
        "units": "m", "sample_kind": "synthetic", "setup_id": "known-rigid-transform",
        "base_reference": "synthetic fixture axes", "threshold_basis": "software test only",
        "max_error_with_uncertainty_m": 0.008, "min_spread_m": 0.025,
        "fit": rows[:4], "holdout": rows[4:],
    }, transform


class T1ExtrinsicsTests(unittest.TestCase):
    def test_recovers_camera_to_base_direction(self):
        data, transform = synthetic_measurements()
        result = check_extrinsics(data)
        self.assertEqual(result["status"], "within_declared_limits")
        self.assertFalse(result["calibration_accepted"])
        np.testing.assert_allclose(result["candidate_base_from_optical"], transform, atol=1e-12)

    def test_rejects_holdout_even_with_perfect_fit(self):
        data, _ = synthetic_measurements()
        data["holdout"][0]["base_xyz_m"][0] += 0.020
        result = check_extrinsics(data)
        self.assertLess(result["fit"]["rms_m"], 1e-12)
        self.assertAlmostEqual(result["holdout"]["max_error_with_uncertainty_m"], 0.022)
        self.assertEqual(result["status"], "outside_declared_limits")
        self.assertNotIn("candidate_base_from_optical", result)

    def test_uncertainty_can_exceed_limit(self):
        data, _ = synthetic_measurements()
        data["holdout"][0]["uncertainty_m"] = 0.009
        result = check_extrinsics(data)
        self.assertLess(result["holdout"]["rms_m"], 1e-12)
        self.assertEqual(result["status"], "outside_declared_limits")

    def test_factory_candidate_is_checked_without_refitting(self):
        data, transform = synthetic_measurements()
        data["factory_candidate"] = {"source_ref": "synthetic factory receipt",
                                     "base_from_optical": transform.tolist()}
        result = check_extrinsics(data)
        self.assertEqual(result["method"], "factory_candidate")
        self.assertEqual(result["status"], "within_declared_limits")
        data["factory_candidate"]["base_from_optical"] = np.linalg.inv(transform).tolist()
        self.assertEqual(check_extrinsics(data)["status"], "outside_declared_limits")

    def test_rejects_leakage_degenerate_geometry_and_wrong_frame(self):
        data, _ = synthetic_measurements()
        duplicate = copy.deepcopy(data)
        duplicate["holdout"][0]["base_xyz_m"] = duplicate["fit"][0]["base_xyz_m"]
        planar = copy.deepcopy(data)
        for row in planar["fit"]:
            row["optical_xyz_m"][2] = 0.5
        wrong_frame = {**data, "source_frame": "stereo_right"}
        for case, message in ((duplicate, "distinct target positions"), (planar, "spatial spread"),
                              (wrong_frame, "expected head_stereo_right")):
            with self.subTest(message=message), self.assertRaisesRegex(ValueError, message):
                check_extrinsics(case)
