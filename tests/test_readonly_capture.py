"""Synthetic factory payloads validate conversions and read-only boundaries."""
import ast
import copy
import contextlib
import io
import json
import math
import runpy
import sys
import unittest
from pathlib import Path
from unittest.mock import patch

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))
from lumina.platform.capture import CURRENT_MAP, make_record, match_type, validate_profile
from lumina.platform.localization import check_localization


def payloads():
    rotation = {"x": 0., "y": 0., "z": 0., "w": 1.}
    header = {"frame_id": "map", "stamp": {"sec": 99, "nanosec": 800_000_000}}
    pose = {"position": {"x": 1.5, "y": 1.5, "z": 0.}, "orientation": rotation}
    expected = {"map_id": "SYNTHETIC", "frame_id": "map", "width": 4, "height": 3,
                "resolution": 1., "origin": {"x": 0., "y": 0., "yaw": 0.}}
    def event(message):
        return {"message": message, "received_wall_sec": 499.9, "received_ros_sec": 99.9}
    received = {
        "slam": event({"state_msg": "kLoc:kTracking"}),
        "grid": event({"header": header, "info": {"width": 4, "height": 3, "resolution": 1.,
                         "origin": {"position": {"x": 0., "y": 0.}, "orientation": rotation}}, "data": [0] * 12}),
        "localization": event({"header": header, "child_frame_id": "base_link", "pose": {"pose": pose}}),
    }
    transform = {"header": header, "child_frame_id": "base_link", "transform": {
        "translation": {"x": 1.5, "y": 1.5, "z": 0.}, "rotation": rotation}}
    response = event({"header": {"header": {"code": 0}, "status": {"value": 1}}, "map_id": "SYNTHETIC"})
    return copy.deepcopy((expected, received, transform, response))


def convert(parts, **kwargs):
    return make_record(*parts, ros_now=100., wall_now=500., **kwargs)


class ReadonlyCaptureTests(unittest.TestCase):
    def test_profile_does_not_allow_control_service_substitution(self):
        profile = json.loads((ROOT / "configs/readonly_capture.json").read_text(encoding="utf-8"))
        validate_profile(profile)
        profile["current_map_service"] = {"name": "/navi/command", "type": "aimdk_msgs/srv/SetNaviTask"}
        with self.assertRaises(ValueError): validate_profile(profile)

    def test_profile_does_not_allow_command_topic_substitution(self):
        profile = json.loads((ROOT / "configs/readonly_capture.json").read_text(encoding="utf-8"))
        profile["topics"]["grid"] = {"name": "/aima/mc/locomotion/velocity", "type": "aimdk_msgs/msg/McLocomotionVelocity"}
        with self.assertRaises(ValueError): validate_profile(profile)

    def test_missing_ambiguous_or_different_type_rejected(self):
        name, kind = CURRENT_MAP
        self.assertTrue(match_type(name, kind, {name: [kind]}))
        for graph in ({}, {name: [kind, "other/srv/Type"]}, {name: ["other/srv/Type"]}):
            self.assertFalse(match_type(name, kind, graph))

    def test_complete_record_preserves_source_time_and_never_authorizes_motion(self):
        value = convert(payloads())
        self.assertEqual(value["tf_pose"]["stamp_ros_sec"], 99.8)
        self.assertEqual(value["grid"]["source_stamp_ros_sec"], 99.8)
        self.assertFalse(value["motion_authorized"])
        self.assertTrue(check_localization(value)["localization_consistency_passed"])

    def test_expected_map_does_not_fill_missing_observation(self):
        expected, _, _, _ = payloads()
        value = convert((expected, {}, None, None))
        self.assertIsNone(value["loaded_map_id"])
        self.assertIsNone(value["grid"])
        self.assertFalse(check_localization(value)["localization_consistency_passed"])

    def test_failed_or_stale_current_map_response_rejected(self):
        for variant in ("failed", "stale"):
            parts = payloads(); response = parts[3]
            if variant == "failed": response["message"]["header"]["header"]["code"] = -1
            else: response["received_wall_sec"] = 400.
            value = convert(parts)
            self.assertIsNone(value["loaded_map_id"])

    def test_unknown_body_or_source_frame_not_relabelled(self):
        for field, name in (("child_frame_id", "camera"), ("header", {"frame_id": "odom"})):
            parts = payloads(); parts[1]["localization"]["message"][field] = name
            value = convert(parts)
            self.assertIsNone(value["localization_pose"])
            self.assertFalse(check_localization(value)["localization_consistency_passed"])

    def test_invalid_quaternion_and_timestamp_do_not_become_pose(self):
        for variant in ("quaternion", "timestamp"):
            parts = payloads()
            if variant == "quaternion": parts[2]["transform"]["rotation"]["w"] = 0.
            else: parts[2]["header"]["stamp"]["nanosec"] = 2_000_000_000
            self.assertIsNone(convert(parts)["tf_pose"])

    def test_collector_contract_error_blocks_positive_check(self):
        value = convert(payloads(), capture_issues=["navigation_type_not_uniquely_confirmed"])
        self.assertIn("capture_contract_or_conversion_error", check_localization(value)["issues"])

    def test_collector_has_no_control_publish_or_action_client(self):
        source = (ROOT / "src/lumina/platform/ros_capture.py").read_text(encoding="utf-8")
        tree = ast.parse(source)
        calls = [n for n in ast.walk(tree) if isinstance(n, ast.Call)]
        forbidden = {"create_publisher", "publish", "send_goal_async", "send_goal", "create_service"}
        self.assertFalse(any(isinstance(n.func, ast.Attribute) and n.func.attr in forbidden for n in calls))
        clients = [n for n in calls if isinstance(n.func, ast.Attribute) and n.func.attr == "create_client"]
        self.assertEqual(len(clients), 1)
        self.assertEqual(ast.unparse(clients[0].args[1]), "CURRENT_MAP[0]")
        processes = [n for n in calls if isinstance(n.func, ast.Attribute) and ast.unparse(n.func) == "subprocess.run"]
        self.assertEqual(len(processes), 1)
        self.assertEqual(ast.unparse(processes[0].args[0]), "[ros2, 'interface', 'show', kind]")

    def test_help_works_without_ros_and_without_output_side_effect(self):
        text = io.StringIO()
        with patch.object(sys, "argv", ["collect_platform_readonly.py", "--help"]), contextlib.redirect_stdout(text):
            with self.assertRaises(SystemExit) as stopped:
                runpy.run_path(str(ROOT / "tools/collect_platform_readonly.py"), run_name="__main__")
        self.assertEqual(stopped.exception.code, 0)
        self.assertIn("inventory", text.getvalue())
        self.assertNotIn("rclpy", sys.modules)


if __name__ == "__main__":
    unittest.main()
