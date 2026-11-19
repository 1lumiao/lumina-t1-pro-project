import unittest

import numpy as np

from lumina.t1_factory_calibration import rectified_right_to_base


class FactoryCalibrationTests(unittest.TestCase):
    def entry(self):
        return {"source": "base_link", "target": "stereo_right",
                "rotation": [1, 0, 0, 0, 1, 0, 0, 0, 1], "translation": [.1, -.2, .3]}

    def test_rectification_inverse_and_metres(self):
        # 90-degree rectification: raw +X becomes rectified +Y.
        r2 = np.array([[0, -1, 0], [1, 0, 0], [0, 0, 1]])
        result = rectified_right_to_base(self.entry(), r2)
        np.testing.assert_allclose(result @ [0, 1, 0, 1], [1.1, -.2, .3, 1])

    def test_reject_wrong_eye_or_direction(self):
        for source, target in (("base_link", "stereo_left"), ("stereo_right", "base_link")):
            entry = self.entry()
            entry.update(source=source, target=target)
            with self.assertRaises(ValueError):
                rectified_right_to_base(entry, np.eye(3))

    def test_reject_nonrigid_or_nonfinite(self):
        for rotation in (np.diag([1, 1, -1]), np.diag([1, 1, 2]), np.full((3, 3), np.nan)):
            with self.assertRaises(ValueError):
                rectified_right_to_base(self.entry(), rotation)


if __name__ == "__main__":
    unittest.main()
