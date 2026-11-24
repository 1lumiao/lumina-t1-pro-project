import json
import sys
import tempfile
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch

from tools.active_listening_asr import transcribe


class ActiveListeningAsrTest(unittest.TestCase):
    def test_receipt_contains_timed_segments_from_lazy_decoder(self):
        class Decoder:
            def __init__(self, *args, **kwargs):
                pass

            def transcribe(self, *args, **kwargs):
                def segments():
                    yield SimpleNamespace(start=1.52, end=2.34, text=" Hello.")
                    yield SimpleNamespace(start=4.1, end=5.6, text=" Welcome back.")

                return segments(), SimpleNamespace(language="en")

        with tempfile.TemporaryDirectory() as folder:
            model_dir = Path(folder)
            (model_dir / "tokenizer.json").touch()
            wav_path = model_dir / "target.wav"
            wav_path.touch()
            with patch.dict(sys.modules, {"faster_whisper": SimpleNamespace(WhisperModel=Decoder)}):
                result = json.loads(json.dumps(transcribe(wav_path, model=model_dir)))

        self.assertEqual(result["language"], "en")
        self.assertEqual(result["text"], "Hello. Welcome back.")
        self.assertEqual(result["segments"], [
            {"start_s": 1.52, "end_s": 2.34, "text": "Hello."},
            {"start_s": 4.1, "end_s": 5.6, "text": "Welcome back."},
        ])
        self.assertGreaterEqual(result["inference_seconds"], 0)

    def test_missing_wave_fails_before_model_initialization(self):
        with tempfile.TemporaryDirectory() as folder:
            with self.assertRaises(FileNotFoundError):
                transcribe(Path(folder) / "missing.wav")

    def test_each_identity_is_transcribed_and_aligned_with_one_model(self):
        import numpy as np

        from tools.active_listening_asr import transcribe_ranges

        model_loads = 0

        class Decoder:
            def __init__(self, *args, **kwargs):
                nonlocal model_loads
                model_loads += 1

            def transcribe(self, audio, **kwargs):
                text = " First." if audio[0] == 0.25 else " Second."
                return iter([SimpleNamespace(start=-0.1, end=0.7, text=text)]), SimpleNamespace(language="en")

        audio = np.zeros(40_000, dtype=np.float32)
        audio[8000:16000] = 0.25
        audio[32000:40000] = 0.75
        with tempfile.TemporaryDirectory() as folder:
            model_dir = Path(folder)
            (model_dir / "tokenizer.json").touch()
            with patch.dict(sys.modules, {"faster_whisper": SimpleNamespace(WhisperModel=Decoder)}):
                result = transcribe_ranges(audio, ranges=[(8000, 16000, 4), (32000, 40000, 7)], model=model_dir)

        self.assertEqual(model_loads, 1)
        self.assertEqual(result["language"], "en")
        self.assertEqual(result["text"], "First.\nSecond.")
        self.assertEqual(result["segments"], [
            {"start_s": 0.5, "end_s": 1.0, "text": "First.", "track_id": 4},
            {"start_s": 2.0, "end_s": 2.5, "text": "Second.", "track_id": 7},
        ])
