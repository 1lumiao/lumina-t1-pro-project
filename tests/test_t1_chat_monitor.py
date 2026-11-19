from types import SimpleNamespace
import json

import pytest

from t1_chat_monitor import ChatMonitor, NavigationReplay
from t1_map_workbench import MapConnection


def test_monitor_uses_board_attempt_and_cannot_issue_replacement(tmp_path):
    folder = tmp_path / "chat-task_20261118_153300_teaching_01234567"
    folder.mkdir()
    path = folder / "task.json"
    dispatched = {"x_m": 1., "y_m": 2., "yaw_rad": 0.}
    incoming = {"x_m": 2., "y_m": 2., "yaw_rad": 1.}
    state = {"mode": "live", "task": "door", "status": "stopping", "version": "v", "notes": [],
             "boot_id": "boot", "goal": incoming, "intent": "replace",
             "attempt": {"run_id": "native", "goal": dispatched, "reference_pose": {"stamp_ns": 10}}}
    path.write_text(json.dumps(state), encoding="utf-8")
    requests = []
    replies = iter([
        {"status": "running", "phase": "executing"},
        {"status": "cancelled", "run_id": "native", "map_id": "3", "version": "v",
         "boot_id": "boot", "frame": "map", "goal": dispatched, "feedback": {"stopped_ns": 20}},
    ])

    def read_status(session):
        requests.append(session)
        return next(replies)

    db = SimpleNamespace(read=lambda version: {"id": version, "metadata": {"map_id": "3"}})
    monitor = ChatMonitor(tmp_path, db, read_status)
    assert monitor.sample(None)["source"] == "本机记录" and not requests
    assert monitor.sample("other")["detail"] == "任务来自另一开机记录" and not requests
    assert monitor.sample("boot")["status"] == "stopping"
    result = monitor.sample("boot")
    assert result["stop_confirmed"] and result["status"] == "waiting_replacement"
    assert (result["goal"].x, result["goal"].y) == (1., 2.)
    assert monitor.sample("boot")["status"] == result["status"]
    assert requests == ["native", "native"]
    assert json.loads(path.read_bytes()) == state
    assert list(folder.iterdir()) == [path]


def test_monitor_query_never_fences_missing_native_run():
    args = []

    def board_call(command, **kwargs):
        args.append(command)
        return {"status": "not_found"}

    conn = MapConnection()
    conn.connection = SimpleNamespace(brain=SimpleNamespace(run=board_call))
    assert conn.navigation_snapshot("native")["status"] == "not_found"
    assert args == [["run-status", "native"]]


@pytest.mark.parametrize("fault", [False, True])
def test_replay_distinguishes_verified_arrival_from_missing_fault_position(tmp_path, fault):
    path = tmp_path / "navigation-result.json"
    goal = {"x_m": 1., "y_m": 2., "yaw_rad": 0.}
    result = {"version": "v", "map_id": "3", "frame": "map", "goal": goal,
              "start_pose": {"stamp_ns": 1_000_000_000, "x": 0., "y": 0., "yaw": 0.},
              "status": "arrived", "feedback": {"stop_confirmed": True, "verified": True,
                  "arrival_pose_map": goal, "arrival_stamp_ns": 2_000_000_000}}
    if fault:
        result.update(status="blocked", error="定位解与开始时不一致", feedback={"stop_confirmed": True})
    path.write_text(json.dumps(result, ensure_ascii=False), encoding="utf-8")
    replay = NavigationReplay(path)
    first = replay.frame(0)
    assert first["pose"] and first["goal"] and first["source"] == "历史回放"
    last = replay.frame(replay.duration_s)
    if fault:
        assert last["message"] == "定位异常 · 已停稳 · 等待恢复" and last["pose"] is None
    else:
        assert last["message"] == "已到位并停稳" and last["pose"] == last["goal"]
