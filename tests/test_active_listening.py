import unittest

from tools.active_listening import bounded_spans


class ActiveListeningSpansTest(unittest.TestCase):
    def test_keep_gaps_and_clip_to_available_audio_at_end(self):
        selected = [
            {"start_frame": 5, "end_frame": 35, "track_id": 2},
            {"start_frame": 50, "end_frame": 108, "track_id": 4},
        ]
        self.assertEqual(bounded_spans(selected, 90), [
            {"start_frame": 5, "end_frame": 35, "track_id": 2, "eligible": True},
            {"start_frame": 50, "end_frame": 90, "track_id": 4, "eligible": True},
        ])

    def test_short_target_span_does_not_meet_paper_initialization(self):
        selected = [{"start_frame": 7, "end_frame": 31, "track_id": 2}]
        self.assertEqual(bounded_spans(selected, 31), [
            {"start_frame": 7, "end_frame": 31, "track_id": 2, "eligible": False},
        ])

    def test_switch_context_can_initialize_a_short_span_without_advancing_emission(self):
        selected = [
            {"start_frame": 0, "end_frame": 60, "track_id": 1},
            {"start_frame": 60, "end_frame": 69, "track_id": 2, "context_start_frame": 35},
        ]
        self.assertEqual(bounded_spans(selected, 69)[1], {
            "start_frame": 60,
            "end_frame": 69,
            "track_id": 2,
            "context_start_frame": 35,
            "eligible": True,
        })

    def test_overlapping_selection_is_rejected(self):
        selected = [
            {"start_frame": 5, "end_frame": 35, "track_id": 2},
            {"start_frame": 34, "end_frame": 70, "track_id": 4},
        ]
        with self.assertRaisesRegex(ValueError, "overlap"):
            bounded_spans(selected, 70)
