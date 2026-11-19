import json
from dataclasses import replace

import pytest

from lumina.t1_decision_loop import Observation, run_loop


@pytest.fixture
def frames(tmp_path):
    images = {name: tmp_path / f"{name}.png" for name in ("rgb", "depth")}
    for path in images.values():
        path.touch()
    archive = {"id": "a" * 32, "metadata": {"map_id": "3", "native_files": {"map.png": "b" * 64},
        "map_info": {"width": 30, "height": 30, "resolution": .1, "origin": {"x": 0, "y": 0, "yaw": 0}}}}
    goals = {"door": {"action": "navigate_map", "parameters": {"x_m": 1.5, "y_m": 2., "yaw_rad": .6}}}

    def frame(index, timestamp):
        return Observation({"observation_id": f"frame-{index}", "capture_ns": timestamp, "boot_id": "boot-a",
            "robot_state": {"moving": False, "fallen": False}, "navigation_origin": {"frame": "map"},
            "pose_at_image": {"x_m": .5, "y_m": 1., "yaw_rad": .2},
            "reference_pose": {"stamp_ns": timestamp, "x": .5, "y": 1., "yaw": .2,
                               "odom_x": .5, "odom_y": 1., "odom_yaw": .2}}, images, goals, archive)

    return frame(1, 100), frame(2, 151), frame(3, 201)


class FakeWorld:
    def __init__(self, frames, receipt_overrides=None):
        self.frames, self.overrides = iter(frames), receipt_overrides or {}
        self.commands, self.boundaries = [], []

    def observe(self, after_ns):
        self.boundaries.append(after_ns)
        return next(self.frames)

    def execute(self, command):
        self.commands.append(command)
        return {**{k: command[k] for k in ("command_id", "observation_id", "identity")},
            "status": "arrived", "start_attempted": True, "settled_ns": 150,
            "stop_confirmed": True, **self.overrides}


def move(frame):
    return {"observation_id": frame.data["observation_id"], "action": "navigate_map",
            "target_id": "door", "reason": "前往已知门口停靠点"}


def test_map_loop_uses_bound_site_navigation_payload_and_waits_for_visual_confirmation(frames, tmp_path):
    world = FakeWorld(frames[:2])

    def decide(task, frame, receipt, history):
        if not history:
            return move(frame)
        assert receipt == history[-1]["receipt"]
        assert receipt["settled_ns"] < frame.data["capture_ns"]
        return {"observation_id": frame.data["observation_id"], "action": "complete", "target_id": None,
                "reason": "新画面可见约定的玻璃门标志"}

    result = run_loop("到门前看标志", world, decide, tmp_path)
    assert result["status"] == "complete" and world.boundaries == [0, 150]
    command, = world.commands
    assert command["payload"] == {"frame": "map", "boot_id": "boot-a", "map_id": "3", "version": "a" * 32,
        "native_files": {"map.png": "b" * 64}, "reference_pose": frames[0].data["reference_pose"],
        "goal": frames[0].targets["door"]["parameters"]}
    events = [json.loads(row)["event"] for row in (tmp_path / "events.jsonl").read_text(encoding="utf-8").splitlines()]
    assert events == ["observation", "decision", "command", "receipt", "observation", "decision", "terminal"]


@pytest.mark.parametrize(("failure", "expected"), [
    ("old_frame", "停稳后的新观察"), ("changed_map", "地图版本"), ("wrong_id", "回执"),
    ("unknown", "结果仍未确认"), ("not_settled", "停稳证据"),
])
def test_loop_does_not_decide_again_with_unbound_or_unsettled_evidence(frames, tmp_path, failure, expected):
    first, second, _ = frames
    override = {}
    if failure == "old_frame":
        second = replace(second, data={**second.data, "capture_ns": 150})
    elif failure == "changed_map":
        second = replace(second, map_row={**second.map_row, "id": "c" * 32})
    elif failure == "wrong_id":
        override["command_id"] = "other-run"
    elif failure == "unknown":
        override["status"] = "running_or_outcome_unknown"
    else:
        override["stop_confirmed"] = False
    world = FakeWorld([first, second], override)

    def decide(task, frame, receipt, history):
        assert not history
        return move(frame)

    result = run_loop("到门前", world, decide, tmp_path)
    assert result["status"] == "blocked" and expected in result["error"]
    assert len(world.commands) == len(result["turns"]) == 1


def test_rejected_preflight_is_returned_to_codex_with_new_observation(frames, tmp_path):
    world = FakeWorld(frames[:2], {"status": "blocked", "start_attempted": False, "stop_confirmed": False,
                                  "feedback": {"error": "目标格已占用"}})

    def decide(task, frame, receipt, history):
        if not history:
            return move(frame)
        assert receipt["feedback"]["error"] == "目标格已占用"
        return {"observation_id": frame.data["observation_id"], "action": "stop", "target_id": None,
                "reason": "新观察无可通过目标"}

    result = run_loop("到门前", world, decide, tmp_path)
    assert result["status"] == "stopped" and len(world.commands) == 1 and world.boundaries == [0, 100]


def test_out_of_map_and_old_model_observation_never_dispatch(frames, tmp_path):
    first = frames[0]
    original = first.targets["door"]
    first.targets["door"] = {**original, "parameters": {**original["parameters"], "x_m": 4.}}
    world = FakeWorld([first])
    result = run_loop("门口", world, lambda *args: move(first), tmp_path)
    assert result["status"] == "blocked" and "超出" in result["error"]
    assert not world.commands
    other = tmp_path / "old"
    other.mkdir()
    world = FakeWorld([first])
    result = run_loop("门口", world, lambda *args: move(frames[1]), other)
    assert result["status"] == "blocked" and not world.commands
