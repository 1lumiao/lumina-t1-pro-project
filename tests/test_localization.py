"""Synthetic record tests. None of these fixtures are robot observations."""
import copy
import math
import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))
from lumina.platform.localization import check_localization


def record():
    geometry = {"frame_id": "map", "width": 4, "height": 3, "resolution": 1.0,
                "origin": {"x": 0.0, "y": 0.0, "yaw": 0.0}}
    pose = {"frame_id": "map", "stamp_ros_sec": 99.8, "x": 1.5, "y": 1.5, "yaw": 0.0}
    return {"schema_version": 1, "ros_now_sec": 100.0, "wall_now_sec": 500.0,
            "loaded_map_id": "synthetic-map", "expected_map": {**copy.deepcopy(geometry), "map_id": "synthetic-map"},
            "grid": {**copy.deepcopy(geometry), "data": [0] * 12},
            "slam": {"state": "kLoc:kTracking", "received_wall_sec": 499.9},
            "tf_pose": copy.deepcopy(pose), "localization_pose": copy.deepcopy(pose)}


class LocalizationEvidenceTests(unittest.TestCase):
    def test_consistent_record_never_authorizes_motion(self):
        result = check_localization(record())
        self.assertTrue(result["localization_consistency_passed"])
        self.assertEqual(result["map_coverage"], "known_free")
        for flag in ("motion_authorized", "navigation_execution_verified", "footprint_clearance_verified"):
            self.assertFalse(result[flag])

    def test_recovering_rejected_even_with_fresh_tf(self):
        value = record(); value["slam"]["state"] = "kLoc:kRecovering"
        self.assertIn("factory_not_tracking", check_localization(value)["issues"])

    def test_identical_geometry_does_not_prove_map_identity(self):
        value = record(); value["loaded_map_id"] = "different-map"
        self.assertIn("wrong_loaded_map", check_localization(value)["issues"])

    def test_stale_future_and_missing_times(self):
        for stamp in (90.0, 101.0, None):
            with self.subTest(stamp=stamp):
                value = record(); value["tf_pose"]["stamp_ros_sec"] = stamp
                self.assertIn("tf_timestamp_invalid", check_localization(value)["issues"])

    def test_nonfinite_pose_rejected(self):
        for x in (float("nan"), float("inf"), True):
            value = record(); value["tf_pose"]["x"] = x
            self.assertIn("tf_pose_invalid", check_localization(value)["issues"])

    def test_unknown_or_occupied_cell_rejected(self):
        for occupancy, coverage in ((-1, "unknown_cell"), (100, "occupied_cell")):
            value = record(); value["grid"]["data"][5] = occupancy
            result = check_localization(value)
            self.assertIn("pose_not_in_known_free_cell", result["issues"])
            self.assertEqual(result["map_coverage"], coverage)

    def test_outside_grid_requires_a_trusted_pose(self):
        value = record()
        for key in ("tf_pose", "localization_pose"):
            value[key]["x"] = 5.
        self.assertEqual(check_localization(value)["map_coverage"], "outside_grid")
        value["slam"]["state"] = "kLoc:kRecovering"
        self.assertEqual(check_localization(value)["map_coverage"], "position_unverified")

    def test_position_matches_but_heading_disagrees(self):
        value = record(); value["localization_pose"]["yaw"] = math.pi
        self.assertIn("tf_localization_heading_disagreement", check_localization(value)["issues"])

    def test_heading_wraparound_is_equivalent(self):
        value = record(); value["tf_pose"]["yaw"] = math.pi; value["localization_pose"]["yaw"] = -math.pi
        self.assertTrue(check_localization(value)["localization_consistency_passed"])

    def test_rotated_grid_uses_grid_axes(self):
        value = record()
        for key in ("expected_map", "grid"): value[key]["origin"]["yaw"] = math.pi / 2
        for key in ("tf_pose", "localization_pose"): value[key].update(x=-1.5, y=1.5)
        self.assertTrue(check_localization(value)["localization_consistency_passed"])
        value["grid"]["data"][5] = 100
        self.assertIn("pose_not_in_known_free_cell", check_localization(value)["issues"])

    def test_bad_map_and_partial_records_rejected(self):
        for value in ({}, {"schema_version": 1}, [], None):
            self.assertFalse(check_localization(value)["localization_consistency_passed"])
        value = record(); value["grid"]["data"] = []
        self.assertIn("grid_data_invalid", check_localization(value)["issues"])
        value = record(); value["grid"]["resolution"] = 0
        self.assertIn("grid_geometry_invalid", check_localization(value)["issues"])


if __name__ == "__main__":
    unittest.main()
