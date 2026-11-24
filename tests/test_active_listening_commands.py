import json
import unittest
from types import SimpleNamespace
from unittest.mock import patch

import numpy as np

from tools.active_listening_commands import CommandRecognizer


def segment(text, start, end, words=()):
    return SimpleNamespace(
        text=text, start=start, end=end,
        words=[SimpleNamespace(word=word, start=a, end=b) for word, a, b in words],
    )


class CommandRecognizerTest(unittest.TestCase):
    def setUp(self):
        self.audio = np.full(96_000, 0.1, dtype=np.float32)
        self.other_audio = np.full(96_000, 0.2, dtype=np.float32)
        self.outputs = {}

        def transcribe(audio, **options):
            self.assertTrue(options["word_timestamps"])
            self.assertTrue(options["vad_filter"])
            self.assertFalse(options["condition_on_previous_text"])
            return iter(self.outputs[round(float(audio[0]), 2)]), SimpleNamespace(language="zh")

        decoder_patch = patch(
            "tools.active_listening_commands._load_decoder",
            return_value=(SimpleNamespace(transcribe=transcribe), "small"),
        )
        self.loader = decoder_patch.start()
        self.addCleanup(decoder_patch.stop)

    def test_accepts_chinese_prefix_with_word_times_and_reuses_model(self):
        self.outputs[0.1] = [segment("早上好。 元 仔，去门口。", 0, 4, [
            ("早上好。", 0.3, 0.8), (" 元", 1.2, 1.3), (" 仔，", 1.3, 1.5),
            ("去门口。", 1.6, 2.1),
        ])]
        self.outputs[0.2] = [segment("我刚才听到元仔，去门口。", 0, 2)]
        recognizer = CommandRecognizer()
        tracks = {5: self.audio, 9: self.other_audio}
        result = json.loads(json.dumps(recognizer.recognize(tracks, start_s=10.0)))
        self.assertEqual(result["status"], "accepted")
        self.assertEqual(result["command"], {
            "track_id": 5, "text": "去门口。", "transcript": "元 仔，去门口。",
            "start_s": 11.2, "end_s": 12.1, "cue": "元仔",
        })
        self.assertEqual(result["commands"], [result["command"]])
        self.assertEqual(result["tracks"][1]["transcript"], "我刚才听到元仔，去门口。")
        recognizer.recognize(tracks, start_s=11.0)
        self.loader.assert_called_once_with(None)

    def test_latin_prefix_match_uses_word_boundaries_and_unicode_punctuation(self):
        recognizer = CommandRecognizer(cues=("what I'm doing", "Robot"), language="en")
        self.outputs[0.1] = [segment("What I’m doing, check the window.", 1, 3)]
        self.outputs[0.2] = [segment("Robotics helps. ‘Robot, come here’ is what he said.", 1, 5)]
        result = recognizer.recognize({7: self.audio, 1: self.other_audio}, start_s=2.0)
        self.assertEqual(result["status"], "accepted")
        self.assertEqual(result["command"]["text"], "check the window.")
        self.assertEqual(result["command"]["track_id"], 7)
        self.assertEqual(result["command"]["start_s"], 3.0)
        self.assertEqual(result["command"]["end_s"], 5.0)

    def test_requires_body_and_rejects_cue_in_continuing_casual_speech(self):
        self.outputs[0.1] = [segment("我刚刚叫过", 0, 1), segment("元仔，去窗边。", 1, 3)]
        self.outputs[0.2] = [segment("元仔！", 1, 2)]
        result = CommandRecognizer().recognize({1: self.audio, 2: self.other_audio}, start_s=0)
        self.assertEqual(result["status"], "no_command")
        self.assertIsNone(result["command"])

    def test_accepts_replay_cue_at_clause_start_after_conjunction(self):
        self.outputs[0.1] = [segment(
            "It's super meaningful, but what I'm doing, religion and global politics, it's intense.",
            1, 4, [
                ("It's", 1, 1.1), (" super", 1.1, 1.3), (" meaningful,", 1.3, 1.5),
                (" but", 1.6, 1.7), (" what", 1.7, 1.8), (" I'm", 1.8, 1.9),
                (" doing,", 1.9, 2.1), (" religion", 2.3, 2.6), (" and", 2.6, 2.7),
                (" global", 2.7, 2.9), (" politics,", 2.9, 3.2), (" it's", 3.4, 3.6),
                (" intense.", 3.6, 3.9),
            ],
        )]
        recognizer = CommandRecognizer(cues=("what I'm doing",), language="en")
        result = recognizer.recognize({5: self.audio}, start_s=10)
        self.assertEqual(result["command"], {
            "track_id": 5, "text": "religion and global politics, it's intense.",
            "transcript": "what I'm doing, religion and global politics, it's intense.",
            "start_s": 11.7, "end_s": 13.9, "cue": "what I'm doing",
        })

    def test_chinese_aliases_require_an_address_pause_or_separator(self):
        self.outputs[0.1] = [segment("原载,帮我去门口。", 0, 2)]
        self.outputs[0.2] = [segment("原子是构成物质的基本微粒。", 0, 2)]
        recognizer = CommandRecognizer()
        result = recognizer.recognize({1: self.audio, 2: self.other_audio}, start_s=0)
        self.assertEqual(result["command"]["cue"], "元仔")
        self.assertEqual(result["command"]["transcript"], "原载,帮我去门口。")
        self.assertEqual(result["command"]["track_id"], 1)

        self.outputs[0.1] = [segment("原子 帮我去门口", 0, 2, [
            ("原", 0.02, 0.26), ("子", 0.26, 0.48), (" 帮我去门口", 0.76, 1.72),
        ])]
        result = recognizer.recognize({1: self.audio, 2: self.other_audio}, start_s=0)
        self.assertEqual(result["command"]["cue"], "元仔")
        self.assertEqual(result["command"]["start_s"], 0.02)

    def test_retains_sequential_commands_and_rejects_overlapping_cues(self):
        self.outputs[0.1] = [segment("元仔，去门口。", 0.4, 2.7, [
            ("元仔，", 0.4, 0.8), ("去门口。", 0.9, 2.7),
        ])]
        self.outputs[0.2] = [segment("元仔，回来。", 2.2, 3.2, [
            ("元仔，", 2.2, 2.5), ("回来。", 2.7, 3.2),
        ])]
        recognizer = CommandRecognizer()
        tracks = {4: self.audio, 2: self.other_audio}
        result = recognizer.recognize(tracks, start_s=5.0)
        self.assertEqual(result["status"], "accepted")
        self.assertEqual([item["track_id"] for item in result["commands"]], [4, 2])
        self.assertEqual(result["command"]["track_id"], 2)

        self.outputs[0.2] = [segment("元仔，回来。", 0.52, 3.2, [
            ("元仔，", 0.52, 0.85), ("回来。", 1.0, 3.2),
        ])]
        result = recognizer.recognize(tracks, start_s=5.0)
        self.assertEqual(result["status"], "ambiguous")
        self.assertIsNone(result["command"])
        self.assertEqual(result["commands"], [])
        self.assertEqual(len(result["ambiguous"]), 2)

    def test_empty_or_digital_silence_needs_no_decoder(self):
        recognizer = CommandRecognizer()
        self.assertEqual(recognizer.recognize({}, start_s=0)["status"], "no_command")
        self.assertEqual(recognizer.recognize({6: np.zeros(16_000, dtype=np.float32)}, start_s=0)["status"], "no_command")
        self.loader.assert_not_called()

    def test_requested_decoder_device_is_reused(self):
        self.outputs[0.1] = [segment("元仔，去门口。", 0, 2)]
        recognizer = CommandRecognizer(device="cuda")
        self.assertEqual(recognizer.recognize({1: self.audio}, start_s=0)["command"]["track_id"], 1)
        recognizer.recognize({1: self.audio}, start_s=1)
        self.loader.assert_called_once_with(None, device="cuda")
