"""Keep taught button goals separate from motion and execution results."""
import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))
from lumina.teaching_target import validate_press_button_target


def record():
    return {
        "schema_version": 1,
        "skill": "press_button",
        "target": {"panel_hint": "电梯门右侧呼梯面板", "button_kind": "direction", "button_value": "down"},
        "success": {"kind": "target_button_lit", "cue": "下行箭头亮起"},
        "evidence": {"run_id": "format_test", "stream_id": "front_rgb", "start_ns": 100,
                     "end_ns": 200, "outcome": "observed"},
    }


class TeachingTargetTests(unittest.TestCase):
    def test_direction_and_floor_labels(self):
        data = record()
        validate_press_button_target(data)
        data["target"].update(button_kind="floor", button_value="B1")
        data["success"]["cue"] = "B1 键亮起"
        validate_press_button_target(data)

    def test_cannot_embed_joint_replay_or_a_frozen_point(self):
        for field, value in (("joint_angles", [0.2]), ("contact_point", [0.4, 0.0, 1.0])):
            with self.subTest(field=field):
                data = record()
                data["target"][field] = value
                with self.assertRaisesRegex(ValueError, "target must contain exactly"):
                    validate_press_button_target(data)

    def test_controller_acknowledgement_is_not_button_feedback(self):
        data = record()
        data["success"]["kind"] = "motion_finished"
        with self.assertRaisesRegex(ValueError, "target button light or panel response"):
            validate_press_button_target(data)

    def test_ambiguous_result_is_distinct_from_a_missing_time_interval(self):
        data = record()
        data["evidence"]["outcome"] = "unclear"
        validate_press_button_target(data)
        data["evidence"]["end_ns"] = data["evidence"]["start_ns"]
        with self.assertRaisesRegex(ValueError, "ordered interval"):
            validate_press_button_target(data)
