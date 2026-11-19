import base64
import hashlib
import io
import json
import math
import subprocess
import sys
import unittest
from pathlib import Path
from unittest.mock import patch
from urllib.error import HTTPError
from uuid import uuid4

import cv2
import numpy as np

from tools import replay_bumble
from lumina.ace_responses import AceResponses
from lumina.gsam import verify_assets


ROOT = Path(__file__).resolve().parents[1]


def write_fixtures(directory):
    directory.mkdir(parents=True)
    rgb = np.full((120, 160, 3), 35, dtype=np.uint8)
    mask = np.zeros(rgb.shape[:2], dtype=np.uint8)
    mask[50:80, 25:55] = 12
    mask[45:79, 100:134] = 3
    rgb[mask == 12] = (40, 220, 60)
    rgb[mask == 3] = (210, 60, 50)
    depth = np.full(mask.shape, np.nan, dtype=np.float32)
    depth[mask == 12] = 0.8
    depth[mask == 3] = 1.2
    intrinsics = np.array([[100., 0., 80.], [0., 100., 60.], [0., 0., 1.]])
    transform = np.array([[0., 0., 1., -0.25], [-1., 0., 0., 0.],
                          [0., -1., 0., 0.9], [0., 0., 0., 1.]])

    def save_obs(name, image, instances, depth_m):
        np.savez_compressed(directory / name, rgb=image, depth_m=depth_m, instances=instances,
                            intrinsics=intrinsics, base_from_optical=transform)

    save_obs("scene.npz", rgb, mask, depth)
    invalid_depth = depth.copy()
    invalid_depth[64, 39] = np.nan
    save_obs("invalid-depth.npz", rgb, mask, invalid_depth)
    occluded_center = mask.copy()
    occluded_center[64, 39] = 0
    save_obs("background-center.npz", rgb, occluded_center, depth)
    panel = np.zeros_like(mask)
    panel[64:80, 20:36] = 7
    panel[20:36, 100:116] = 4
    panel[52, 4] = 4
    panel[40:50, 60:70] = 1
    panel[85:93, 100:108] = 8
    panel[10:12, 10:12] = 9
    save_obs("buttons.npz", np.where(panel[..., None] > 0, 210, rgb).astype(np.uint8),
             panel, np.full(mask.shape, 0.8, dtype=np.float32))
    collage = np.full_like(rgb, 50)
    cv2.putText(collage, "A      B", (12, 55), cv2.FONT_HERSHEY_SIMPLEX, 1, (240, 240, 240), 2)
    if not cv2.imwrite(str(directory / "landmarks.png"), collage):
        raise OSError("could not save synthetic landmarks")
    obs = {"file": "scene.npz", "rgb_ns": 1_000_000_000, "depth_ns": 1_001_000_000,
           "transform_ns": 1_002_000_000, "rgb_optical_frame": "camera_optical",
           "depth_optical_frame": "camera_optical", "transform_source_frame": "camera_optical",
           "transform_target_frame": "base_link", "base_frame": "base_link",
           "clock_domain": "synthetic", "segmentation": "scene"}

    def make_case(name, skill, task, reply=None, push_direction=None, observation=None, **context):
        replies = {"selection": json.dumps({"subtask": task, "skill_name": skill})}
        if reply is not None:
            replies["parameters"] = "Scene analysis.\n```json\n" + json.dumps(reply) + "\n```"
        if push_direction is not None:
            replies["push_direction"] = json.dumps({"direction_to_push": push_direction})
        case = {"schema_version": 1, "sample_origin": "synthetic", "max_skew_ns": 3_000_000,
                "task": task, "floor": 1, "step": 0, "observation": observation or obs,
                "replies": replies, **context}
        (directory / f"{name}.json").write_text(json.dumps(case, indent=2), encoding="utf-8")

    make_case("pickup", "pick_up_object", "Pick up the green can.", {"object_id": "A"})
    make_case("move", "move", "Take a short step to the left.", {"direction_to_move": "left"})
    make_case("landmark", "goto_landmark", "Go to the study.", {"landmark_id": "B", "error": ""},
              landmarks={"floor": 1, "ids": ["A", "B"], "image": "landmarks.png",
                         "summary": "A is the hall. B is the study."})
    make_case("door", "open_door", "Open the door.", {"place_to_push": "R"})
    elevator = {"parameter_observation": dict(obs, file="buttons.npz", segmentation="buttons"),
                "destination_floor": 2}
    make_case("call", "call_elevator", "Call the elevator to go up.", {"button_id": "A"}, **elevator)
    make_case("ride", "use_elevator", "Go to floor 2.", {"button_id": "B", "target_floor_num": "2"}, **elevator)
    make_case("push", "push_object_on_ground", "Push the red box forward.", {"object_id": "B"}, "F")
    make_case("near", "navigate_to_point_on_ground", "Approach the red box.", {"object_id": "B"})
    make_case("missing-depth", "pick_up_object", "Pick up the green can.", {"object_id": "A"},
              observation=dict(obs, file="invalid-depth.npz"))
    make_case("background-depth", "pick_up_object", "Pick up the green can.", {"object_id": "A"},
              observation=dict(obs, file="background-center.npz"))
    make_case("skew", "move", "Move left.", {"direction_to_move": "left"},
              observation=dict(obs, transform_ns=1_010_000_000))
    make_case("wrong-frame", "move", "Move left.", {"direction_to_move": "left"},
              observation=dict(obs, transform_source_frame="right_camera_optical"))
    make_case("bad-id", "navigate_to_point_on_ground", "Approach the red box.", {"object_id": "Z"})
    make_case("bad-skill", "invented_skill", "Approach the red box.")
    make_case("bad-floor", "use_elevator", "Go to floor 2.", {"button_id": "B", "target_floor_num": 3},
              **elevator)
    make_case("bad-direction", "push_object_on_ground", "Push the red box.", {"object_id": "B"}, "backward")
    make_case("awaiting-push", "push_object_on_ground", "Push the red box.", {"object_id": "B"})


EXPECTED = {
    "pickup": {"object_id": "A", "instance_id": 12},
    "move": {"direction": "left"},
    "landmark": {"landmark_id": "B", "error": ""},
    "door": {"door_side": "right"},
    "call": {"button_id": "A", "instance_id": 4, "current_floor": 1, "destination_floor": 2},
    "ride": {"button_id": "B", "instance_id": 1, "current_floor": 1, "destination_floor": 2},
    "push": {"object_id": "B", "instance_id": 3, "direction": "forward"},
    "near": {"object_id": "B", "instance_id": 3},
}
REJECTIONS = {
    "missing-depth": ("parameters", "invalid center depth"),
    "background-depth": ("parameters", "invalid center depth"),
    "skew": ("selection", "exceed the replay skew limit"),
    "wrong-frame": ("selection", "transform source"),
    "bad-id": ("parameters", "unknown SoM ID"),
    "bad-skill": ("selection", "unknown skill"),
    "bad-floor": ("parameters", "destination conflicts"),
    "bad-direction": ("push_direction", "invalid direction_to_push"),
}


def run_case(directory, name):
    output = directory / "results" / name
    process = subprocess.run([sys.executable, str(ROOT / "tools/replay_bumble.py"),
                              str(directory / "fixtures" / f"{name}.json"), "--output", str(output)],
                             cwd=ROOT, capture_output=True, text=True, timeout=30)
    return process, output


class BumbleReplayTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.directory = ROOT / "runs" / "test_bumble_replay" / uuid4().hex
        write_fixtures(cls.directory / "fixtures")

    def run_replay(self, name, exit_code):
        process, output = run_case(self.directory, name)
        result_file = output / "result.json"
        self.assertTrue(result_file.is_file(), process.stdout + process.stderr)
        result = json.loads(result_file.read_bytes())
        self.assertEqual(process.returncode, exit_code, result.get("error", process.stdout + process.stderr))
        self.assertEqual(result["model_invocations"], 0)
        self.assertFalse(result["motion_commands_sent"])
        self.assertEqual(result["case_sha256"], hashlib.sha256((output / "input.json").read_bytes()).hexdigest())
        return result, output

    def test_all_eight_skill_paths(self):
        for name, parameters in EXPECTED.items():
            with self.subTest(name=name):
                result, output = self.run_replay(name, 0)
                self.assertEqual(result["status"], "validated_replay")
                self.assertEqual(result["parameters"], parameters)
                self.assertEqual(result["prompts"], ["selection.json", "parameters.json"] +
                                 (["push_direction.json"] if name == "push" else []))
                for prompt_file in result["prompts"]:
                    prompt = json.loads((output / prompt_file).read_bytes())
                    self.assertEqual(prompt["image_sha256"],
                                     hashlib.sha256((output / prompt["image"]).read_bytes()).hexdigest())
                selector = json.loads((output / "selection.json").read_bytes())
                self.assertAlmostEqual(selector["marks"]["A"]["distance_m"], math.hypot(0.55, 0.328), places=6)
                self.assertEqual(selector["marks"]["A"]["instance_id"], 12)
                self.assertEqual(selector["marks"]["B"]["instance_id"], 3)
                if name == "push":
                    push = json.loads((output / "push_direction.json").read_bytes())
                    self.assertEqual(push["marks"]["A"]["previous_mark"], "B")
                    self.assertEqual(push["marks"]["A"]["instance_id"], 3)
                    self.assertNotEqual((output / "parameters.png").read_bytes(), (output / "push_direction.png").read_bytes())
                if name in ("call", "ride"):
                    panel = json.loads((output / "parameters.json").read_bytes())["marks"]
                    self.assertEqual([mark["instance_id"] for mark in panel.values()], [4, 1, 7, 8])
                    self.assertEqual(panel["A"]["bbox_xyxy"], [100, 20, 115, 35])

    def test_rejects_invalid_observations_and_model_replies(self):
        for name, (stage, error) in REJECTIONS.items():
            with self.subTest(name=name):
                result, output = self.run_replay(name, 1)
                self.assertEqual(result["failed_stage"], stage)
                self.assertIn(error, result["error"])
                self.assertNotIn("parameters", result)
                if name in ("missing-depth", "background-depth"):
                    selector = json.loads((output / "selection.json").read_bytes())
                    self.assertIsNone(selector["marks"]["A"]["distance_m"])
                    self.assertIn("Distance unavailable for object IDs A", selector["instructions"])

    def test_incomplete_reply_is_awaiting(self):
        result, _ = self.run_replay("awaiting-push", 0)
        self.assertEqual(result["status"], "awaiting_push_direction_reply")
        self.assertIn("push_direction.json", result["prompts"])
        self.assertNotIn("parameters", result)

    def run_agent(self, name, first_feedback, expected_exit):
        fixtures = self.directory / "fixtures"
        task = "Bring a drink from floor 2 <example>."
        for index, (template, floor) in enumerate((("call", 1), ("ride", 1))):
            case = json.loads((fixtures / f"{template}.json").read_bytes())
            case.update(task=task, floor=floor, step=index)
            (fixtures / f"agent-{index}.json").write_text(json.dumps(case), encoding="utf-8")
        steps = [{"case": "agent-0.json", "feedback": first_feedback},
                 {"case": "agent-1.json", "feedback": {
                     "skill": "use_elevator", "outcome": "succeeded", "floor_after": 2, "detail": "Arrived."}}]
        episode = fixtures / f"{name}.json"
        episode.write_text(json.dumps({"schema_version": 1, "sample_origin": "synthetic", "task": task,
                                       "initial_floor": 1, "steps": steps}), encoding="utf-8")
        output = self.directory / "results" / name
        process = subprocess.run([sys.executable, str(ROOT / "tools/replay_t1_agent.py"), str(episode),
                                  "--output", str(output)], cwd=ROOT, capture_output=True, text=True, timeout=30)
        self.assertEqual(process.returncode, expected_exit, process.stdout + process.stderr)
        return json.loads((output / "result.json").read_bytes()), output

    def test_agent_passes_failed_skill_feedback_into_next_selection(self):
        result, output = self.run_agent("agent-history", {
            "skill": "call_elevator", "outcome": "failed", "floor_after": 1, "detail": "Lamp stayed off."}, 0)
        self.assertEqual(result["status"], "replay_complete")
        self.assertEqual(result["steps"][0]["feedback"]["outcome"], "failed")
        self.assertEqual(result["steps"][1]["feedback"]["floor_after"], 2)
        prompt = json.loads((output / "step_002/selection.json").read_bytes())
        self.assertIn("FEEDBACK: Lamp stayed off.", prompt["instructions"])
        self.assertIn("SKILL SUCCESS: False", prompt["instructions"])
        report = (output / "index.html").read_text(encoding="utf-8")
        self.assertIn("&lt;example&gt;", report)
        self.assertIn('src="step_002/parameters.png"', report)

    def test_agent_stops_for_missing_feedback_or_inconsistent_floor(self):
        for name, feedback, status in (
            ("agent-no-feedback", None, "awaiting_feedback"),
            ("agent-bad-floor", {"skill": "call_elevator", "outcome": "succeeded", "floor_after": 2,
                                 "detail": "Incorrect floor change."}, "rejected"),
        ):
            with self.subTest(name=name):
                result, output = self.run_agent(name, feedback, 1)
                self.assertEqual(result["status"], status)
                self.assertEqual(len(result["steps"]), 1)
                self.assertNotIn("feedback", result["steps"][0])
                self.assertFalse((output / "step_002").exists())


class GsamReplayTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.directory = ROOT / "runs" / "test_gsam_replay" / uuid4().hex
        cls.fixtures = cls.directory / "fixtures"
        write_fixtures(cls.fixtures)
        cls.masks = {}
        for kind in ("scene", "buttons"):
            with np.load(cls.fixtures / f"{kind}.npz", allow_pickle=False) as source:
                cls.masks[kind] = source["instances"]
                np.savez_compressed(cls.fixtures / f"{kind}-rgbd.npz",
                                    **{key: source[key] for key in source.files if key != "instances"})

    def test_generated_masks_and_elevator_prompt_use_same_replay_entry(self):
        case = json.loads((self.fixtures / "ride.json").read_bytes())
        case["observation"]["file"] = "scene-rgbd.npz"
        case["parameter_observation"]["file"] = "buttons-rgbd.npz"
        path = self.fixtures / "gsam-ride.json"
        path.write_text(json.dumps(case), encoding="utf-8")
        output = self.directory / "gsam-ride"
        output.mkdir()

        def fake_gsam(_root, evidence, _device, *, sam_device):
            self.assertEqual(sam_device, "cpu")
            evidence["queries"] = []
            return backend

        def predict(rgb, query):
            if query == "all objects":
                return np.zeros(rgb.shape[:2], dtype=np.uint8)
            return self.masks["scene" if query == "all objects and floor" else "buttons"]

        with patch.object(replay_bumble, "BumbleGsam", side_effect=fake_gsam) as factory:
            backend = factory.return_value
            backend.segment.side_effect = predict
            result = replay_bumble.replay(path, output, gsam_device="cpu", sam_device="cpu")

        self.assertEqual(result["status"], "validated_replay", result)
        self.assertEqual(result["parameters"], EXPECTED["ride"])
        self.assertEqual(result["model_invocations"], 0)
        self.assertFalse(result["motion_commands_sent"])
        factory.assert_called_once()
        selection, parameters = result["gsam"]["queries"]
        self.assertEqual(selection["queries"], [{"query": "all objects", "instance_count": 0},
                                                 {"query": "all objects and floor", "instance_count": 2}])
        self.assertEqual(parameters["queries"], [{"query": "buttons", "instance_count": 5}])
        self.assertEqual(parameters["mask_sha256"], hashlib.sha256((output / parameters["mask"]).read_bytes()).hexdigest())

    def test_bad_timing_fails_before_loading_gsam(self):
        output = self.directory / "skew"
        output.mkdir()
        with patch.object(replay_bumble, "BumbleGsam") as factory:
            result = replay_bumble.replay(self.fixtures / "skew.json", output, gsam_device="cpu")
        self.assertEqual(result["failed_stage"], "selection")
        self.assertIn("skew limit", result["error"])
        factory.assert_not_called()

    def test_modified_checkpoint_is_rejected_by_hash(self):
        weights = self.directory / "weights"
        weights.mkdir()
        (weights / "test.pth").write_bytes(b"modified")
        config = {"asset_directory": "weights", "assets": {"test.pth": {"sha256": hashlib.sha256(b"original").hexdigest()}}}
        _, evidence, failures = verify_assets(self.directory, config)
        self.assertEqual(failures, ["SHA256 mismatch for test.pth"])
        self.assertEqual(evidence["test.pth"], hashlib.sha256(b"modified").hexdigest())


class AceReplayTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.directory = ROOT / "runs" / "test_ace_replay" / uuid4().hex
        write_fixtures(cls.directory / "fixtures")

    def run_model(self, case, output_name, *responses, format_hint=False):
        output = self.directory / output_name
        output.mkdir()
        model = AceResponses("fixture-secret-token", "ACE-BRAIN-6", selection_format_hint=format_hint)
        with patch("lumina.ace_responses.urlopen", side_effect=responses) as transport:
            result = replay_bumble.replay(self.directory / "fixtures" / f"{case}.json", output, model=model)
        return output, result, transport

    @staticmethod
    def response(text, response_id):
        return io.BytesIO(json.dumps({"model": "ACE-BRAIN-6", "id": response_id, "status": "completed",
                                      "output": [{"type": "message", "content": [
                                          {"type": "output_text", "text": text}]}]}).encode())

    def test_live_replies_choose_skill_and_target_and_archive_actual_inputs(self):
        selector = '{"subtask": "Pick up the red can", "skill_name": "pick_up_object"}'
        parameters = 'The red target is B.\n```json\n{"object_id": "B"}\n```'
        output, result, transport = self.run_model(
            "pickup", "live", self.response(selector, "one"), self.response(parameters, "two"), format_hint=True)
        self.assertEqual(result["status"], "validated_live", result)
        self.assertEqual(result["parameters"], {"object_id": "B", "instance_id": 3})
        self.assertEqual(result["model_invocations"], 2)
        self.assertFalse(result["motion_commands_sent"])
        self.assertEqual([call["response_id"] for call in result["model_calls"]], ["one", "two"])
        self.assertTrue((output / result["instance_masks"][0]["file"]).is_file())
        self.assertEqual((output / "parameters.ace-reply.txt").read_text(encoding="utf-8"), parameters)
        for stage, call in zip(("selection", "parameters"), transport.call_args_list):
            request = call.args[0]
            body = json.loads(request.data)
            parts = body["input"][1]["content"]
            archived = json.loads((output / f"{stage}.ace-request.json").read_bytes())
            self.assertEqual(parts[0]["text"], archived["task"])
            self.assertEqual(archived["selection_format_hint"], stage == "selection")
            self.assertEqual(base64.b64decode(parts[1]["image_url"].split(",", 1)[1]),
                             (output / f"{stage}.png").read_bytes())
            self.assertNotIn("fixture-secret-token", json.dumps(archived))
        self.assertIn("Pick up the red can", json.loads((output / "parameters.json").read_bytes())["task"])

    def test_bad_selection_retains_reply_and_stops_before_parameters(self):
        output, result, transport = self.run_model("pickup", "bad-selection", self.response("Use pickup", "one"))
        self.assertEqual((result["status"], result["failed_stage"]), ("rejected", "selection"))
        self.assertIn("expected a JSON object", result["error"])
        self.assertTrue((output / "selection.ace-response.json").is_file())
        self.assertFalse((output / "parameters.json").exists())
        self.assertEqual(transport.call_count, 1)

    def test_invalid_depth_rejects_live_target_after_both_replies(self):
        _, result, _ = self.run_model(
            "missing-depth", "invalid-depth",
            self.response('{"subtask":"Pick up the green can","skill_name":"pick_up_object"}', "one"),
            self.response('{"object_id":"A"}', "two"))
        self.assertEqual((result["status"], result["failed_stage"]), ("rejected", "parameters"))
        self.assertEqual(result["model_invocations"], 2)
        self.assertIn("invalid center depth for SoM ID A", result["error"])

    def test_http_failure_preserves_body_without_bearer(self):
        error = HTTPError("https://example.invalid", 429, "rate limited", {},
                          io.BytesIO(b"rate limited: fixture-secret-token"))
        output, result, transport = self.run_model("pickup", "http-error", error)
        self.assertEqual(result["status"], "rejected")
        self.assertEqual(result["model_calls"][0]["http_status"], 429)
        self.assertEqual((output / "selection.ace-error.txt").read_bytes(), b"rate limited: [REDACTED]")
        self.assertEqual(transport.call_count, 1)


if __name__ == "__main__":
    unittest.main()
