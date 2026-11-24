"""Control-state regressions that the historical map receipts cannot exercise."""
from types import SimpleNamespace

import pytest

from t1_chat_task import ChatTask, active_tasks, operate


def pose(stamp, x=0.):
    return {"stamp_ns": stamp, "x": x, "y": 0., "yaw": 0.,
            "odom_x": 0., "odom_y": 0., "odom_yaw": 0.}


class Robot:
    replay = False

    def __init__(self):
        self.samples = iter([pose(10), pose(19), pose(21, 1.), pose(22, 1.), pose(23, 1.)])
        self.calls = []
        self.receipt = {}

    def pose(self, identity, attempt):
        sample = next(self.samples)
        return {"status": "tracking", "boot_id": "boot", "map_id": "3",
                "pose": sample, "now_ns": sample["stamp_ns"]}

    def run_id(self, index):
        return f"native-{index}"

    def navigation(self, action, attempt, **data):
        self.calls.append((action, attempt["run_id"], data))
        if action == "start":
            return {"status": "launched"}
        if action == "stop":
            return {"status": "cancel_requested"}
        return self.receipt


@pytest.fixture
def running_task(tmp_path):
    row = {"id": "rev", "metadata": {"map_id": "3", "native_files": {}}, "visual": {"landmarks": []}}
    goal = {"x_m": 1., "y_m": 1., "yaw_rad": 0.}
    state = {"task": "door", "version": "rev", "mode": "live", "status": "ready", "goal": goal, "notes": []}
    robot = Robot()
    task = ChatTask(state, row, robot, tmp_path)
    task.dispatch()
    robot.receipt = {"goal": goal, "run_id": "native-0", "map_id": "3", "boot_id": "boot", "version": "rev",
                     "frame": "map", "start_attempted": True, "status": "blocked",
                     "localization_fault": {"detail": "jump"}}
    return task, robot


def test_localization_recovery_uses_new_paired_poses_and_latest_heading(running_task, monkeypatch):
    task, robot = running_task
    monkeypatch.setattr("t1_chat_task.time.sleep", lambda _: None)
    robot.receipt.update(status="running", phase="localization_fault")
    task.poll()
    assert task.state["status"] == "localization_stopping"
    assert task.summary()["stop_confirmed"] is False
    robot.receipt.update(status="blocked", feedback={"stop_confirmed": True, "stopped_ns": 20})
    task.poll()
    assert task.summary()["message"] == "定位异常 · 已停稳 · 等待恢复"
    resume = SimpleNamespace(action="resume", confirmed_localization=False)
    with pytest.raises(ValueError, match="核对"):
        operate(task, resume)
    task.state["goal"] = {**task.state["goal"], "yaw_rad": 1.2}
    resume.confirmed_localization = True
    operate(task, resume)
    assert task.state["attempt"]["run_id"] == "native-1"
    payload = robot.calls[-1][2]["goal"]
    assert payload["reference_pose"] == pose(23, 1.)
    assert payload["goal"] == {"x_m": 1., "y_m": 1., "yaw_rad": 1.2}


def test_map_goal_waits_for_fresh_pose_after_a_slow_first_packet(running_task, monkeypatch):
    task, robot = running_task
    task.state.pop("attempt")
    task.state["status"] = "ready"
    robot.calls.clear()
    now = [0.]
    calls = []
    monkeypatch.setattr("t1_chat_task.time.monotonic", lambda: now[0])
    monkeypatch.setattr("t1_chat_task.time.sleep", lambda seconds: now.__setitem__(0, now[0] + seconds))

    def receive(identity, attempt):
        calls.append((identity["map_id"], attempt))
        if len(calls) == 1:
            now[0] += 12
            return {"status": "waiting", "map_id": "3", "boot_id": "boot",
                    "detail": "原厂地图到机身的 TF 已过期 · 1006 ms"}
        if len(calls) == 2:
            return {"status": "unchanged"}
        assert not robot.calls
        return {"status": "tracking", "map_id": "3", "boot_id": "boot",
                "pose": pose(20), "now_ns": 20}

    monkeypatch.setattr(robot, "pose", receive)
    task.dispatch()
    assert calls == [("3", 0)] * 3
    action, run, request = robot.calls[0]
    assert (action, run) == ("start", "native-0")
    assert request["goal"]["reference_pose"] == pose(20)
    assert request["goal"]["goal"] == task.state["goal"]


def test_map_goal_times_out_on_unchanged_stale_frames_without_dispatch(running_task, monkeypatch):
    task, robot = running_task
    robot.calls.clear()
    samples = iter([{"status": "waiting", "detail": "原厂地图到机身的 TF 已过期 · 1034 ms"}])
    now = [0.]
    monkeypatch.setattr("t1_chat_task.time.monotonic", lambda: now[0])
    monkeypatch.setattr("t1_chat_task.time.sleep", lambda seconds: now.__setitem__(0, now[0] + seconds))
    monkeypatch.setattr(robot, "pose", lambda *_: next(samples, {"status": "unchanged"}))
    with pytest.raises(RuntimeError, match="1034 ms"):
        task.dispatch()
    assert not robot.calls

def test_interrupted_submission_never_replaces_without_owned_stop(running_task):
    task, robot = running_task
    task.request_stop("replace")
    robot.receipt.update(phase="submitting", start_attempted=False, error="板端进程已退出，未写出终态")
    task.poll()
    assert task.state["status"] == "stop_unconfirmed"
    assert [name for name, _, _ in robot.calls] == ["start", "stop", "status"]
    with pytest.raises(ValueError, match="未处于"):
        operate(task, SimpleNamespace(action="resume", confirmed_localization=True))


def test_stop_supersedes_pending_replacement(running_task):
    task, robot = running_task
    task.request_stop("replace")
    task.request_stop("takeover")
    robot.receipt.pop("localization_fault")
    robot.receipt.update(status="cancelled", feedback={"stop_confirmed": True, "stopped_ns": 20})
    task.poll()
    assert task.state["status"] == "taken_over" and task.state["stop_confirmed"]
    assert [name for name, _, _ in robot.calls] == ["start", "stop", "stop", "status"]


def test_later_dispatch_cannot_be_stopped_by_older_timestamp(running_task):
    task, robot = running_task
    task.request_stop("takeover")
    robot.receipt.pop("localization_fault")
    robot.receipt.update(status="blocked", phase="submitting", start_attempted=True,
                         feedback={"stop_confirmed": False, "stopped_ns": 20})
    task.poll()
    assert task.state["status"] == "stop_unconfirmed"
    assert task.state["stop_confirmed"] is False and task.state["intent"] == "takeover"


def test_operator_stop_summary_reports_arrival_when_factory_refused_cancel(running_task):
    task, robot = running_task
    task.request_stop("stop")
    robot.receipt.pop("localization_fault")
    robot.receipt.update(status="arrived", feedback={
        "factory_state": "arrived", "verified": True, "stop_confirmed": True, "stopped_ns": 20,
        "controller_result": {"cancel_requested": True, "cancel_accepted": False, "action_status": 4},
    })
    task.poll()
    summary = task.summary()
    assert summary["receipt"]["status"] == "arrived" and summary["receipt"]["operator_intent"] == "stop"
    assert summary["message"] == "已到位并停稳 · 已请求取消，原厂拒绝取消"


def test_changed_goal_can_resume_same_task_after_safe_navigation_failure(running_task):
    task, robot = running_task
    task.row["metadata"]["map_info"] = {"width": 20, "height": 20, "resolution": .1,
                                         "origin": {"x": 0., "y": 0., "yaw": 0.}}
    robot.receipt.pop("localization_fault")
    robot.receipt.update(status="blocked", phase="planning", start_attempted=False,
                         error="原厂未找到路径")
    task.poll()
    assert task.state["status"] == "blocked"

    goal = (.7, .8, .6)
    operate(task, SimpleNamespace(action="modify", goal=goal, landmark=None, yaw_rad=None, note=None))
    assert task.state["status"] == "paused"
    assert [name for name, _, _ in robot.calls] == ["start", "status"]

    operate(task, SimpleNamespace(action="resume", confirmed_localization=False))
    assert task.state["status"] == "running"
    action, run_id, request = robot.calls[-1]
    assert (action, run_id) == ("start", "native-1")
    assert request["goal"]["goal"] == {"x_m": .7, "y_m": .8, "yaw_rad": .6}


def test_recover_active_chat_task_without_mixing_live_and_replay(tmp_path):
    import json

    identifiers = ["20261118_153000_teaching_01234567", "20261118_153001_teaching_01234567",
                   "20261118_153002_teaching_01234567"]
    for task_id, mode, status in zip(identifiers, ("live", "replay", "live"),
                                     ("paused", "running", "arrived")):
        folder = tmp_path / f"chat-task_{task_id}"
        folder.mkdir()
        state = {"mode": mode, "status": status, "task": "door", "goal": {}, "version": "v", "notes": [],
                 "attempt": {"run_id": "native-1"}}
        (folder / "task.json").write_text(json.dumps(state), encoding="utf-8")
    live = active_tasks(tmp_path, "live")
    replay = active_tasks(tmp_path, "replay")
    assert [(task["task_id"], task["run_id"]) for task in live] == [(identifiers[0], "native-1")]
    assert [task["task_id"] for task in replay] == [identifiers[1]]
