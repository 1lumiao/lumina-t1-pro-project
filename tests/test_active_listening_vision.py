import importlib.util
import unittest


@unittest.skipUnless(importlib.util.find_spec("numpy"), "NumPy is required for visual tracking")
class VisualAttentionTest(unittest.TestCase):
    @staticmethod
    def face(appearance, center_x):
        import numpy as np

        from tools.active_listening_vision import Face

        box = [center_x - 25, 50, 50, 50]
        landmarks = [center_x - 10, 62, center_x + 10, 62,
                     center_x, 73, center_x - 6, 81, center_x + 6, 81]
        row = np.array(box + landmarks + [0.95], dtype=np.float32)
        return Face(row, np.eye(2, dtype=np.float32)[appearance])

    def run_frames(self, frames, target_x=0.5, *, include_switch_context=False, calls=None):
        import numpy as np

        from tools.active_listening_vision import _track_frames

        def detections(frame):
            return (self.face(appearance, center_x) for appearance, center_x in frame[1])

        def aperture(frame, face):
            value = 0.25 if face.embedding[0] else 0.75
            if calls is not None:
                calls.append((frame[0], value))
                value = frame[0] / 100
            return np.full((112, 112), value, dtype=np.float32)

        return _track_frames(enumerate(frames), detections, aperture, 200, 150, target_x,
                             include_switch_context=include_switch_context)

    def test_mouth_crop_is_smoothed_with_separate_history_for_each_identity(self):
        import numpy as np

        from tools.active_listening_vision import FaceTracks

        tracks = FaceTracks()
        tracks.update(0, [self.face(0, 100), self.face(1, 40)], None)
        observed = tracks.update(1, [self.face(1, 20), self.face(0, 120)], 1)

        np.testing.assert_allclose(observed[1].crop_xyh, [102, 81, 50])
        np.testing.assert_allclose(observed[2].crop_xyh, [38, 81, 50])

    def test_lock_retains_candidate_opening_and_reacquires_identity_after_occlusion(self):
        import numpy as np

        faces, segments, diagnostics = self.run_frames(
            [[(0, 100), (1, 40)]] * 30
            + [[(1, 100)]] * 10
            + [[(1, 100), (0, 40)]] * 30
        )

        self.assertEqual(faces.shape, (70, 112, 112))
        self.assertEqual(faces.dtype, np.float32)
        self.assertEqual(segments, [{"start_frame": 0, "end_frame": 70, "track_id": 1}])
        np.testing.assert_array_equal(faces[:, 0, 0], [0.25] * 30 + [0] * 10 + [0.25] * 30)
        self.assertEqual([(event["type"], event["frame"]) for event in diagnostics["events"]],
                         [("lock", 4), ("loss", 30), ("reacquire", 40)])

    def test_switch_requires_sustained_challenger_and_does_not_overlap(self):
        import numpy as np

        faces, segments, diagnostics = self.run_frames(
            [[(0, 100), (1, 50)]] * 30
            + [[(1, 50)]] * 20 + [[]] + [[(1, 50)]] * 30,
            include_switch_context=True,
        )

        self.assertEqual(segments, [
            {"start_frame": 0, "end_frame": 75, "track_id": 1},
            {"start_frame": 75, "end_frame": 81, "track_id": 2},
        ])
        np.testing.assert_array_equal(faces[:, 0, 0], [0.25] * 30 + [0] * 45 + [0.75] * 6)
        self.assertEqual(diagnostics["events"][-1]["type"], "switch")

    def test_switch_includes_exact_observed_preceding_frames_once(self):
        import numpy as np

        calls = []
        faces, segments, diagnostics = self.run_frames(
            [[(0, 100), (1, 50)]] * 30 + [[(1, 50)]] * 26,
            include_switch_context=True, calls=calls,
        )

        self.assertEqual(segments[0], {"start_frame": 0, "end_frame": 54, "track_id": 1})
        context = segments[1].pop("context_faces")
        self.assertEqual(segments[1], {"start_frame": 54, "end_frame": 56, "track_id": 2,
                                       "context_start_frame": 29})
        self.assertEqual(context.shape, (25, 112, 112))
        self.assertEqual(context.dtype, np.float32)
        np.testing.assert_allclose(context[:, 0, 0], np.arange(29, 54) / 100)
        np.testing.assert_allclose(faces[54:, 0, 0], [0.54, 0.55])
        self.assertEqual(diagnostics["events"][-1]["context_start_frame"], 29)
        self.assertEqual(len(calls), len(set(calls)))

    def test_no_confirmed_target_produces_no_segment(self):
        import numpy as np

        faces, segments, diagnostics = self.run_frames([[(1, 100)]] * 4 + [[]] * 5)

        self.assertEqual(segments, [])
        self.assertEqual(diagnostics["events"], [])
        self.assertEqual(np.count_nonzero(faces), 0)
