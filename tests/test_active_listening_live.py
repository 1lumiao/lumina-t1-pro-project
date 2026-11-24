import unittest

import numpy as np

from tools.active_listening_live import CommandHistory, LiveBuffer


class LiveBufferTest(unittest.TestCase):
    def test_snapshot_uses_one_audio_video_frame_clock(self):
        buffer = LiveBuffer()
        buffer.append_audio(0.0, np.arange(25_600, dtype=np.float32))
        image = np.ones((112, 112), dtype=np.float32)
        for index in range(50):
            buffer.append_faces(index, {4: image} if 10 <= index < 36 else {})

        snapshot = buffer.snapshot()

        self.assertEqual((snapshot.start_frame, snapshot.end_frame), (0, 40))
        np.testing.assert_array_equal(snapshot.audio, np.arange(25_600, dtype=np.float32))
        self.assertEqual(snapshot.targets[4].start_frame, 10)
        self.assertEqual(snapshot.targets[4].faces.shape, (30, 112, 112))
        self.assertFalse(snapshot.targets[4].faces[-1].any())

    def test_snapshot_waits_for_first_paper_window(self):
        buffer = LiveBuffer()
        buffer.append_audio(0, np.ones(15_360, dtype=np.float32))
        image = np.ones((112, 112), dtype=np.float32)
        for index in range(24):
            buffer.append_faces(index, {1: image})
        self.assertIsNone(buffer.snapshot())


class CommandHistoryTest(unittest.TestCase):
    @staticmethod
    def command(track, start, end, text):
        return {"track_id": track, "cue": "元仔", "start_s": start, "end_s": end, "text": text,
                "transcript": "元仔，" + text}

    def test_replayed_old_command_does_not_take_focus_from_next_speaker(self):
        history = CommandHistory()
        history.add(self.command(1, 1.0, 2.4, "取外卖"))
        history.add(self.command(2, 3.0, 4.0, "回工位"))
        self.assertIsNone(history.add(self.command(1, 1.18, 2.65, "请取外卖")))
        self.assertEqual([event["track_id"] for event in history.events], [1, 2])
        self.assertEqual(history.events[-1]["text"], "回工位")

    def test_repeating_a_cue_in_an_overlapping_window_updates_one_command(self):
        history = CommandHistory()
        history.add(self.command(1, 1.0, 2.2, "取"))
        self.assertEqual(history.add(self.command(1, 1.08, 2.7, "取外卖"))["text"], "取外卖")
        self.assertEqual(len(history.events), 1)
