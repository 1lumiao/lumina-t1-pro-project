import unittest

import numpy as np


class TrackSeparatorTest(unittest.TestCase):
    def setUp(self):
        try:
            import torch
        except (ImportError, OSError) as error:
            self.skipTest(f"MoMuSE needs a working PyTorch installation ({error})")

        from tools.active_listening_stream import TrackSeparator

        class Model(torch.nn.Module):
            def __init__(self):
                super().__init__()
                self.device_marker = torch.nn.Parameter(torch.empty(0))
                self.calls = []
                self.fail_on_call = None

            def forward(self, audio, visual, memory):
                self.calls.append((audio.shape[1], visual.shape[1], len(memory)))
                memory.append(None)
                if len(self.calls) == self.fail_on_call:
                    raise RuntimeError("failed model hop")
                return None, audio * len(memory), memory, []

        self.model = Model()
        self.separator = TrackSeparator(self.model, torch)

    def push(self, start, frames, extra_samples=0):
        return self.separator.push(
            np.ones(frames * 640 + extra_samples, dtype=np.float32),
            np.ones((frames, 112, 112), dtype=np.float32),
            start_frame=start,
        )

    def test_overlapping_snapshots_advance_only_new_full_hops(self):
        initial = self.push(12, 26, extra_samples=12)
        self.assertEqual(initial.shape, (16652,))
        np.testing.assert_array_equal(initial[:16000], 0.5)
        np.testing.assert_array_equal(initial[16000:], 0)

        repeated = self.push(14, 24)
        np.testing.assert_array_equal(repeated, initial[1280:16640])
        self.assertEqual(self.model.calls, [(16000, 25, 0)])

        later = self.push(17, 64)
        self.assertEqual(len(self.model.calls), 9)
        self.assertEqual(self.model.calls[-1], (41600, 65, 8))
        np.testing.assert_allclose(later[:38400], 0.5)
        np.testing.assert_array_equal(later[38400:], 0)

        contiguous = self.push(77, 6)
        self.assertEqual(self.model.calls[-1], (43200, 67, 9))
        np.testing.assert_allclose(contiguous[:3200], 0.5)
        np.testing.assert_array_equal(contiguous[3200:], 0)

    def test_gap_restarts_modelling_at_the_new_absolute_frame(self):
        self.push(0, 30)
        short = self.push(31, 24)
        np.testing.assert_array_equal(short, 0)
        self.assertEqual(len(self.model.calls), 2)

        after_gap = self.push(31, 28)
        self.assertEqual(self.model.calls[-1], (16000, 25, 0))
        np.testing.assert_array_equal(after_gap[:16000], 0.5)
        np.testing.assert_array_equal(after_gap[16000:], 0)

    def test_failed_hop_does_not_advance_the_saved_anchor(self):
        self.push(0, 30)
        self.model.fail_on_call = 4
        with self.assertRaisesRegex(RuntimeError, "failed model hop"):
            self.push(0, 40)

        self.model.fail_on_call = None
        self.push(0, 40)
        self.assertEqual([call[2] for call in self.model.calls], [0, 1, 2, 3, 2, 3])
