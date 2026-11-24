import unittest

from tools.momuse_replay import window_steps


class MoMuSEWindowsTest(unittest.TestCase):
    def test_initialization_hop_and_fractional_visual_window_alignment(self):
        steps = list(window_steps(90))

        self.assertEqual(steps[0], (0, 16000, 0, 25))
        self.assertEqual(steps[1], (0, 19200, 0, 30))
        self.assertEqual(steps[-1], (14400, 57600, 23, 90))

    def test_partial_last_hop_stays_on_a_frame_boundary(self):
        steps = list(window_steps(28))

        self.assertEqual(steps, [(0, 16000, 0, 25), (0, 17920, 0, 28)])


if __name__ == "__main__":
    unittest.main()
