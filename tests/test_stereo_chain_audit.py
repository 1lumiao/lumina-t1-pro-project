import sys
import unittest
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tools"))
from audit_stereo_chain import compare


class StereoChainAuditTests(unittest.TestCase):
    def test_consistent_chain_is_not_physical_acceptance(self):
        left = np.eye(4)
        stereo = np.eye(4); stereo[0, 3] = .06
        result = compare(left, left @ stereo, stereo)
        self.assertAlmostEqual(result["translation_disagreement_m"], 0)
        self.assertAlmostEqual(result["rotation_disagreement_deg"], 0)
        self.assertFalse(result["calibration_accepted"])

    def test_wrong_direction_and_units_are_visible(self):
        stereo = np.eye(4); stereo[0, 3] = .06
        result = compare(np.eye(4), stereo, np.linalg.inv(stereo))
        self.assertAlmostEqual(result["translation_disagreement_m"], .12)
        wrong_units = stereo.copy(); wrong_units[0, 3] = 60
        self.assertAlmostEqual(compare(np.eye(4), stereo, wrong_units)["translation_disagreement_m"], 59.94)

    def test_rotation_error_and_invalid_matrix(self):
        right = np.eye(4); right[:2, :2] = [[0, -1], [1, 0]]
        self.assertAlmostEqual(compare(np.eye(4), right, np.eye(4))["rotation_disagreement_deg"], 90)
        for bad in (np.full((4, 4), np.nan), np.diag([-1, 1, 1, 1])):
            with self.assertRaises(ValueError):
                compare(np.eye(4), bad, np.eye(4))


if __name__ == "__main__":
    unittest.main()
