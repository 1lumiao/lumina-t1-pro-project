from concurrent.futures import ThreadPoolExecutor
import importlib.util
from pathlib import Path
import shutil
import subprocess
import tempfile
import threading
import unittest


@unittest.skipUnless(
    shutil.which("ffmpeg") and importlib.util.find_spec("av"),
    "the live capture environment needs FFmpeg and PyAV",
)
class ActiveListeningCaptureTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.directory = tempfile.TemporaryDirectory()
        cls.addClassCleanup(cls.directory.cleanup)
        cls.recording = Path(cls.directory.name) / "同期回放.mkv"
        subprocess.run(
            ["ffmpeg", "-nostdin", "-v", "error", "-f", "lavfi", "-i",
             "color=c=red:size=64x48:rate=30:duration=1.2", "-itsoffset", "0.2",
             "-f", "lavfi", "-i", "sine=f=800:sample_rate=48000:duration=1",
             "-c:v", "ffv1", "-c:a", "pcm_s16le", str(cls.recording)],
            check=True, capture_output=True,
        )

    def test_replay_preserves_audio_offset_and_normalizes_payloads(self):
        from tools.active_listening_capture import open_replay

        packets = list(open_replay(self.recording, realtime=False))
        self.assertTrue(all((p.video is None) != (p.audio is None) for p in packets))
        video = [p for p in packets if p.video is not None]
        audio = [p for p in packets if p.audio is not None]
        self.assertEqual(len(video), 30)
        self.assertEqual(str(video[0].video.dtype), "uint8")
        self.assertEqual(video[0].video.shape, (48, 64, 3))
        self.assertGreater(video[0].video[0, 0, 2], 230)
        self.assertEqual(video[0].pts, 0.0)
        self.assertAlmostEqual(video[1].pts, 0.04, places=5)
        self.assertAlmostEqual(video[-1].pts, 1.16, places=5)
        self.assertEqual(str(audio[0].audio.dtype), "float32")
        self.assertEqual(audio[0].audio.ndim, 1)
        self.assertGreater(float(audio[0].audio.max()), 0.1)
        self.assertAlmostEqual(audio[0].pts, 0.2, delta=0.002)
        self.assertAlmostEqual(audio[-1].pts + len(audio[-1].audio) / 16000, 1.2, delta=0.002)
        self.assertEqual(sum(len(p.audio) for p in audio), 16000)

    def test_replay_does_not_start_with_half_a_second_of_audio_only(self):
        from tools.active_listening_capture import open_replay

        recording = Path(self.directory.name) / "mpeg4.mp4"
        subprocess.run(
            ["ffmpeg", "-nostdin", "-v", "error", "-f", "lavfi", "-i",
             "color=c=red:size=1080x480:rate=25:duration=1.2", "-f", "lavfi", "-i",
             "sine=f=800:sample_rate=44100:duration=1.2", "-c:v", "mpeg4", "-c:a", "aac",
             str(recording)],
            check=True, capture_output=True,
        )
        latest_audio_pts = 0.0
        packets = iter(open_replay(recording, realtime=False))
        try:
            for packet in packets:
                if packet.video is not None:
                    self.assertAlmostEqual(packet.pts, 0.0)
                    self.assertLess(latest_audio_pts - packet.pts, 0.12)
                    break
                latest_audio_pts = packet.pts
            else:
                self.fail("Replay did not deliver a video frame")
        finally:
            packets.close()

    def test_close_interrupts_realtime_replay_from_another_thread(self):
        from tools.active_listening_capture import open_replay

        source = open_replay(self.recording)
        started = threading.Event()

        def capture():
            count = 0
            for _ in source:
                count += 1
                started.set()
            return count

        with ThreadPoolExecutor(max_workers=1) as worker:
            result = worker.submit(capture)
            self.assertTrue(started.wait(timeout=5))
            source.close()
            source.close()
            self.assertLess(result.result(timeout=3), 30)

    def test_close_before_iteration_prevents_capture(self):
        from tools.active_listening_capture import open_replay

        source = open_replay(Path("not-a-media-file.mp4"))
        source.close()
        self.assertEqual(list(source), [])

    def test_invalid_replay_reports_ffmpeg_error(self):
        from tools.active_listening_capture import open_replay

        source = open_replay(Path(self.directory.name) / "missing.mp4", realtime=False)
        with self.assertRaisesRegex(RuntimeError, "missing.mp4"):
            list(source)
