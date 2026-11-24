"""Guard actual receipt display and per-click chat delivery without a robot."""
import json
from pathlib import Path
from types import SimpleNamespace

import pytest

from lumina.t1_dialogue_model import write_packet
from t1_codex_trigger import DeliveryUnknown, acknowledge, resolve_thread, submit_current, trigger
from t1_workbench_status import operator_handoff_reply, record_progress, view


RUN = "20261118_203000_teaching_a1b2c3d4"


def test_workbench_handoff_uses_only_current_live_hold_and_saved_route(tmp_path):
    context = {'stage_context': {'operator_handoff_confirmation': True}, 'next_saved_route': 2,
               'last_tool_feedback': {'tool': 'upper_pose', 'holding': True, 'verified': False},
               'current_robot_state': {'moving': False, 'fallen': False, 'upper_control': {'holding': True}}}
    reply = operator_handoff_reply(context)
    assert [row['action'] for row in reply['actions']] == ['confirm_step', 'confirm_step', 'follow_saved_route']
    row = {'status': 'decision_required', 'request': {'stage': 'decision', 'request_id': 'a' * 32,
                                                     'task': json.dumps(context)}}
    write_packet(tmp_path / 'request.json', {'run_id': RUN, 'execute': False})
    record_progress(tmp_path, row, {'action': 'next'})
    assert view(tmp_path)['handoff_confirmation_request_id'] is None
    write_packet(tmp_path / 'request.json', {'run_id': RUN, 'execute': True})
    assert view(tmp_path)['handoff_confirmation_request_id'] == 'a' * 32
    context['current_robot_state']['upper_control']['fault'] = 'feedback stale'
    row['request']['task'] = json.dumps(context)
    record_progress(tmp_path, row, {'action': 'next'})
    assert view(tmp_path)['handoff_confirmation_request_id'] is None


def test_button_targets_this_click_and_preserves_early_chat_acknowledgement(tmp_path):
    target = {"title": "新打开的元仔对话", "window": 1, "composer_id": [12]}
    observed = []

    def sender(captured, text, ticket):
        observed.append((captured, text))
        acknowledge(tmp_path, RUN, ticket, "real-new-thread")
        return {"status": "submitted"}

    result = trigger(tmp_path, RUN, "finish", target, sender=sender)
    assert result["status"] == "received" and result["received_thread_id"] == "real-new-thread"
    assert observed[0][0] == target and RUN in observed[0][1]
    assert "不要重新发起" in observed[0][1]
    assert f"dialogue next {RUN} --ticket" in observed[0][1]
    assert "无需重读请求文件" in observed[0][1] and "--response-json" in observed[0][1]
    # Repeated button callbacks never create another prompt or execution.
    assert trigger(tmp_path, RUN, "finish", target, sender=sender) == result
    assert len(observed) == 1


def test_unknown_delivery_never_automatically_sends_another_message(tmp_path):
    calls = []
    def sender(*args):
        calls.append(True)
        raise DeliveryUnknown("submit may have reached the app")
    first = trigger(tmp_path, RUN, "run", {"title": "current"}, sender=sender)
    assert first["status"] == "delivery_unknown"
    assert trigger(tmp_path, RUN, "run", {"title": "another"}, sender=sender) == first
    assert len(calls) == 1
    assert not view(tmp_path)["retry_allowed"]


def test_chat_receipt_rejects_wrong_ticket_and_other_thread(tmp_path):
    result = trigger(tmp_path, RUN, "trigger", {"title": "current"}, verification=True,
                     sender=lambda *args: {"status": "submitted"})
    with pytest.raises(ValueError):
        acknowledge(tmp_path, RUN, "wrong", "thread-a")
    with pytest.raises(ValueError):
        acknowledge(tmp_path, RUN, result["ticket_id"], None)
    acknowledge(tmp_path, RUN, result["ticket_id"], "thread-a")
    with pytest.raises(ValueError):
        acknowledge(tmp_path, RUN, result["ticket_id"], "thread-b")
    terminal = json.loads((tmp_path / "terminal.json").read_bytes())
    assert terminal["status"] == "trigger_verified" and terminal["motion_commands_sent"] is False


def test_visible_chat_name_resolves_without_using_old_chat_or_recency(tmp_path):
    import sqlite3
    with sqlite3.connect(tmp_path / "state_5.sqlite") as db:
        db.execute('create table threads(id text, name text, title text, archived integer)')
        db.executemany('insert into threads values(?,?,?,?)', [
            ('old-chat', '旧元仔', 'long old prompt', 0),
            ('current-chat', '当前元仔', 'long prompt', 0),
            ('archived-chat', '当前元仔', 'old prompt', 1)])
    assert resolve_thread('当前元仔', tmp_path) == 'current-chat'
    with pytest.raises(RuntimeError):
        resolve_thread('未建立的新对话', tmp_path)
    with sqlite3.connect(tmp_path / "state_5.sqlite") as db:
        db.execute('insert into threads values(?,?,?,?)', ('duplicate', '当前元仔', '', 0))
    with pytest.raises(RuntimeError):
        resolve_thread('当前元仔', tmp_path)


@pytest.mark.parametrize(('buttons', 'composer', 'allowed'), [
    (['GPT-6.2 Sol'], '和 Codex 一起工作', True),
    ([], 'Work with Codex', True),
    (['当前模式：Codex'], '输入消息', True),
    (['当前模式：ChatGPT'], '和 Codex 一起工作', False),
    ([], '问问 ChatGPT', False),
])
def test_current_target_recognizes_the_codex_composer_when_mode_button_is_absent(
        monkeypatch, buttons, composer, allowed):
    import t1_codex_trigger as bridge

    document = SimpleNamespace(CurrentAutomationId='RootWebArea', CurrentName='元仔任务', GetRuntimeId=lambda: [2])
    editor = SimpleNamespace(CurrentName=composer, CurrentIsEnabled=True, CurrentIsOffscreen=False,
                             GetRuntimeId=lambda: [3])
    uia = SimpleNamespace(UIA_DocumentControlTypeId=1, UIA_ButtonControlTypeId=2, UIA_EditControlTypeId=3)
    controls = {1: [document], 2: [SimpleNamespace(CurrentName=name) for name in buttons], 3: [editor]}
    monkeypatch.setattr(bridge, 'codex_window', lambda: (1, Path('ChatGPT.exe')))
    monkeypatch.setattr(bridge, 'elements', lambda api, scope, kind, types: controls[kind])
    checked = []
    monkeypatch.setattr(bridge, 'resolve_thread', lambda title: checked.append(title) or 'saved-codex-thread')
    api = SimpleNamespace(ElementFromHandle=lambda _: object())
    if not allowed:
        with pytest.raises(RuntimeError, match='Codex'):
            bridge.current_target(api, uia)
        assert not checked
        return
    assert bridge.current_target(api, uia)[2]['thread_id'] == 'saved-codex-thread'
    assert checked == ['元仔任务']


def test_official_queue_targets_frozen_thread_and_awaits_separate_ack(monkeypatch):
    import t1_codex_trigger as bridge
    thread = '01a1ed83-eccc-7003-b106-f0ee35db4ec1'
    target = {'thread_id': thread, 'title': 'current', 'window': 1}
    monkeypatch.setattr(bridge, 'capture_target', lambda: target)
    monkeypatch.setattr(bridge.shutil, 'which', lambda name: 'codex.exe')
    calls = []
    def run(argv, **kwargs):
        calls.append(argv)
        return SimpleNamespace(returncode=0, stdout=f'Queued message aaaaaaaa-aaaa-aaaa-aaaa-aaaaaaaaaaaa for thread {thread}.',
                               stderr='Warning: could not resume; current desktop turn is already busy')
    monkeypatch.setattr(bridge.subprocess, 'run', run)
    result = submit_current(target, 'automatic workbench message', 'nonce')
    assert result['status'] == 'submitted' and result['target_thread_id'] == thread
    assert calls[0][1:4] == ['queue', '--thread', thread]
    assert 'received_thread_id' not in result
    monkeypatch.setattr(bridge, 'capture_target', lambda: {**target, 'thread_id': 'another'})
    with pytest.raises(RuntimeError):
        submit_current(target, 'do not send elsewhere', 'nonce')
    assert len(calls) == 1


def test_dashboard_keeps_selected_actual_versions_and_receipt_states_separate(tmp_path):
    write_packet(tmp_path / "request.json", {"run_id": RUN, "cue": "进里屋", "execute": True})
    record_progress(tmp_path, {"status": "decision_required", "request": {
        "request_id": "a"*32, "stage": "map-navigation", "task": json.dumps({"step_number": 2})},
        "events": [{"event": "task_selected", "session_id": "new-task", "version": 3}]}, {"action": "next"})
    record_progress(tmp_path, {"status": "submitted"}, {"action": "reply", "response": {"action": "proceed"}})
    model = view(tmp_path, {"task": {"title": "进里屋"}, "version": 1})
    assert model["selected_version"] == "版本 1" and model["actual_version"] == "版本 3 · new-task"
    assert model["mode"] == "真机执行" and model["stage"].startswith("第 2 步")
    assert model["stop"] == "未取得停稳回执"
    write_packet(tmp_path / "terminal.json", {"status": "cancelled", "stop_confirmed": False,
                                              "localization_fault": {"reason": "map pose changed"}})
    model = view(tmp_path)
    assert model["cancel"] == "已取消（回执确认）" and model["stop"] == "停稳未确认"
    assert "定位异常" in model["localization"]
    write_packet(tmp_path / "terminal.json", {"status": "cancelled", "stop_confirmed": True})
    assert view(tmp_path)["stop"] == "已停稳（回执确认）"

    write_packet(tmp_path / "terminal.json", {"status": "completed_by_decision_confirmation",
                 "upper_stop": {"stop_confirmed": True},
                 "upper_release": {"released": True, "mode": "BIPED_LOCOMOTION_WBC"}})
    model = view(tmp_path)
    assert model["status"] == "任务完成"
    assert model["stop"] == "运控板已确认停稳 · 上肢约束已解除"

    (tmp_path / "terminal.json").unlink()
    record_progress(tmp_path, {"status": "running", "events": [
        {"event": "navigation_progress", "step": 2, "path_wait": "等待原厂代价图变化"},
    ]}, {"action": "next"})
    assert view(tmp_path)["stage"] == "第 2 步 · 等待原厂代价图变化"


def test_workbench_button_freezes_target_before_board_launch(tmp_path, monkeypatch):
    import queue
    import teach_t1_board as ui
    import t1_codex_trigger as bridge
    session_folder = tmp_path / "runs" / ("dialogue_" + RUN)
    session_folder.mkdir(parents=True)
    last = tmp_path / "last.json"
    monkeypatch.setattr(ui, "ROOT", tmp_path)
    monkeypatch.setattr(ui, "LAST_VIEW", last)
    order = []
    monkeypatch.setattr(bridge, "capture_target", lambda: order.append("capture") or {"title": "current"})
    def send(folder, run, job, target, **kwargs):
        order.append("send")
        assert target == {"title": "current"} and run == RUN
        return {"status": "submitted"}
    monkeypatch.setattr(bridge, "trigger", send)
    controller = SimpleNamespace(job=None, refresh=lambda: None, events=queue.Queue())
    def board():
        order.append("board")
        return {"status": "awaiting_codex", "run_id": RUN}
    ui.BoardWorkbench.launch(controller, "run", board, notify_codex=True)
    kind, job, result = controller.events.get(timeout=3)
    assert kind == "done" and result["codex_trigger"]["status"] == "submitted"
    assert order == ["capture", "board", "send"]


def test_workbench_keeps_fast_terminal_after_worker_reports_awaiting(tmp_path, monkeypatch):
    import queue
    import teach_t1_board as ui

    monkeypatch.setattr(ui, "ROOT", tmp_path)
    monkeypatch.setattr(ui, "ACTIVE", tmp_path / "active-board.json")
    monkeypatch.setattr(ui, "ACTIVE_RUN", tmp_path / "active-run.json")
    marker = tmp_path / "pending-codex.json"
    folder = tmp_path / "runs" / ("dialogue_" + RUN)
    folder.mkdir(parents=True)
    write_packet(marker, {"run_id": RUN, "operation": "execution"})
    write_packet(folder / "terminal.json", {"status": "complete", "windows_run": str(folder)})
    from lumina.t1_mapped_route import MapRouteProgress

    goal = {"id": "S1W1", "x_m": .375, "y_m": 3.125, "yaw_rad": .468}
    mapped = MapRouteProgress({"stages": [{"step": 1, "goals": [goal]}]})
    decision = mapped.decision(1, {"target": "门外交接点", "success_condition": "到点停稳"}, RUN, 3)
    write_packet(folder / "dialogue-progress.json", {"status": "running", "updated_ns": 1,
                 "events": [{"event": "decision", **decision},
                            {"event": "decision", "action_candidate": "upper_pose", "reason": "到点后伸臂"}]})
    statuses = []
    logs = []
    workbench = ui.BoardWorkbench.__new__(ui.BoardWorkbench)
    workbench.job = "run"
    workbench.run_id = RUN
    workbench.events = queue.Queue()
    workbench.status = SimpleNamespace(set=statuses.append)
    workbench.root = SimpleNamespace(after=lambda *_: None)
    workbench.next_details_refresh = float("inf")
    workbench.log = logs.append
    workbench.refresh = lambda: None

    workbench.poll()
    workbench.events.put(("done", "run", {"status": "awaiting_codex", "run_id": RUN,
                                          "windows_run": str(folder)}))
    workbench.poll()
    workbench.poll()

    assert not marker.exists()
    assert workbench.run_id is None
    assert workbench.last_run == str(folder)
    assert statuses[-1].startswith("板端运行已结束")
    assert any("地图目标位姿" in row and "3.12 m" in row for row in logs)

    workbench.events.put(("done", "stop", {"status": "complete"}))
    workbench.poll()
    assert statuses[-1].startswith("板端运行已结束")


def test_idle_workbench_displays_newly_selected_local_revision(tmp_path, monkeypatch):
    import queue
    import teach_t1_board as ui

    old = "20261120_195002_teaching_70a38465"
    new = "20261120_202300_teaching_74febeab"
    original = "20261120_171406_teaching_8e713dce"
    restore = tmp_path / "workbench-restore.json"
    package = tmp_path / "runs" / f"board_{new}"
    package.mkdir(parents=True)
    write_packet(restore, {"task_session": new})
    write_packet(package / "result.json", {"source_session_id": original, "version": 2, "task": {"title": "新版"}})
    write_packet(package / "learning-source.json", {"cue": "取外卖"})
    monkeypatch.setattr(ui, "ROOT", tmp_path)
    monkeypatch.setattr(ui, "RESTORE", restore)
    monkeypatch.setattr(ui, "ACTIVE", tmp_path / "active-board.json")
    shown = []
    workbench = ui.BoardWorkbench.__new__(ui.BoardWorkbench)
    workbench.restored = {"task_session": old}
    workbench.view_run_id = old
    workbench.job = workbench.run_id = None
    workbench.events = queue.Queue()
    workbench.root = SimpleNamespace(after=lambda *_: None)
    workbench.cue = SimpleNamespace(get=lambda: "取外卖")
    workbench.status = SimpleNamespace(set=lambda *_: None)
    workbench.next_details_refresh = 0
    workbench.update_task_details = workbench.update_control = workbench.refresh = lambda: None
    workbench.show_task = lambda task, version: shown.append((task["title"], version))

    workbench.poll()

    assert workbench.restored["task_session"] == new
    assert workbench.view_run_id == new
    assert shown == [("新版", 2)]


def test_show_task_replaces_old_summary_and_preserves_run_log():
    import tkinter as tk
    import teach_t1_board as ui

    try:
        root = tk.Tk()
    except tk.TclError as error:
        pytest.skip(f"Tk display unavailable: {error}")
    root.withdraw()
    try:
        workbench = ui.BoardWorkbench.__new__(ui.BoardWorkbench)
        workbench.root = root
        workbench.output = tk.Text(root, state="disabled")
        old = {"title": "旧接袋说明", "goal": "寻找浅褐色上衣", "steps": [], "uncertainties": []}
        new = {"title": "取外卖", "goal": "根据递袋动作确认交接", "steps": [], "uncertainties": []}

        workbench.show_task(old, 1)
        workbench.log("第一次运行回执")
        workbench.show_task(new, 2)
        workbench.log("第二次运行回执")
        workbench.show_task(new, 2)

        current = workbench.output.get("1.0", "end")
        assert "已学版本 1" not in current and "浅褐色上衣" not in current
        assert current.count("已学版本 2") == 1
        assert "第一次运行回执\n第二次运行回执" in current
    finally:
        root.destroy()


def test_running_a_saved_task_can_discard_an_open_recording_from_the_same_dialog(tmp_path, monkeypatch):
    import teach_t1_board as ui
    active = tmp_path / 'active-board.json'
    write_packet(active, {'session': RUN})
    monkeypatch.setattr(ui, 'ACTIVE', active)
    monkeypatch.setattr(ui, 'new_session_id', lambda: '20261120_222200_teaching_01234567')
    monkeypatch.setattr(ui.messagebox, 'askyesnocancel', lambda *_: True)
    monkeypatch.setattr(ui.messagebox, 'askokcancel', lambda *_: pytest.fail('duplicate start confirmation'))
    calls = []
    monkeypatch.setattr(ui, 'close_teaching', lambda **kw: calls.append(('close', kw)))
    monkeypatch.setattr(ui, 'run_teaching', lambda cue, run, **kw: calls.append(('run', cue, kw['execute'])))
    workbench = ui.BoardWorkbench.__new__(ui.BoardWorkbench)
    workbench.restored = None
    workbench.sync_restore = lambda: None
    workbench.need_cue = lambda: '取外卖'
    workbench.listen = SimpleNamespace(get=lambda: False)
    workbench.status = SimpleNamespace(set=lambda *_: None)
    workbench.launch = lambda job, action, **_: action()

    workbench.run(True)

    assert calls == [('close', {'discard': True, 'expected_session': RUN}), ('run', '取外卖', True)]


def test_stop_of_finished_run_uses_local_receipt_without_restarting_relay(tmp_path, monkeypatch):
    import queue
    import teach_t1_board as ui
    import t1_dialogue_relay as relay

    folder = tmp_path / 'runs' / f'dialogue_{RUN}'
    folder.mkdir(parents=True)
    receipt = {'status': 'blocked', 'stop_confirmed': True}
    write_packet(folder / 'terminal.json', receipt)
    monkeypatch.setattr(ui, 'ROOT', tmp_path)
    monkeypatch.setattr(relay, 'ensure_worker', lambda *_: pytest.fail('started a worker for a terminal run'))

    workbench = ui.BoardWorkbench.__new__(ui.BoardWorkbench)
    workbench.run_id = RUN
    workbench.events = queue.Queue()
    workbench.launch = lambda *_args, **_kwargs: pytest.fail('started a stop request for a terminal run')

    workbench.stop()

    assert workbench.events.get_nowait() == ('done', 'stop', {**receipt, 'run_id': RUN})
    assert relay.relay_request(folder, RUN, {'action': 'stop'}, tmp_path / 'relay.py') == receipt


def test_workbench_resumes_pending_learning_with_its_result_folder(tmp_path, monkeypatch):
    import queue
    import teach_t1_board as ui
    import t1_agent_remote as remote

    active = tmp_path / "active-board.json"
    folder = tmp_path / "runs" / ("dialogue_" + RUN)
    folder.mkdir(parents=True)
    write_packet(active.with_name("pending-codex.json"), {"run_id": RUN, "operation": "learning"})
    monkeypatch.setattr(ui, "ACTIVE", active)
    monkeypatch.setattr(remote, "ACTIVE", active)
    monkeypatch.setattr(remote, "ROOT", tmp_path)
    statuses = []
    workbench = ui.BoardWorkbench.__new__(ui.BoardWorkbench)
    workbench.job = workbench.run_id = None
    workbench.events = queue.Queue()
    workbench.status = SimpleNamespace(set=statuses.append)
    workbench.root = SimpleNamespace(after=lambda *_: None)
    workbench.next_details_refresh = float("inf")
    workbench.log = lambda *_: None
    workbench.refresh = lambda: None
    workbench.launch = lambda job, fn: workbench.events.put(("done", job, fn()))

    workbench.resume()
    workbench.poll()

    assert workbench.run_id == RUN
    assert workbench.last_run == str(folder)
    assert statuses[-1].startswith("正在续看示教学习")


def test_workbench_teaching_and_map_wait_for_direct_control_terminal(tmp_path, monkeypatch):
    import teach_t1_board as ui

    monkeypatch.setattr(ui, "ACTIVE", tmp_path / "active-board.json")
    monkeypatch.setattr(ui, "ACTIVE_RUN", tmp_path / "active-run.json")
    monkeypatch.setattr(ui, "folder_for", lambda _: tmp_path)
    control = {"mode": "live", "status": "feedback_lost"}
    monkeypatch.setattr(ui, "run_status", lambda _: control)
    workbench = ui.BoardWorkbench.__new__(ui.BoardWorkbench)
    workbench.job = workbench.run_id = workbench.restored = workbench.last_run = None
    workbench.control_run = RUN
    workbench.control_active = workbench.control_busy = workbench.control_stopping = False
    workbench.control_error = ""
    workbench.control_labels = {}
    workbench.control_buttons = {key: SimpleNamespace(configure=lambda **_: None)
                                 for key in ("start", "stop", "modify", "retry")}
    button_state = {}
    workbench.buttons = {key: SimpleNamespace(configure=lambda key=key, **fields:
                         button_state.setdefault(key, {}).update(fields))
                         for key in ("start", "finish", "preview", "execute", "relearn")}
    workbench.update_task_details = lambda: None

    workbench.update_control()
    workbench.refresh()
    assert not workbench.can_start_navigation()
    assert all(value["state"] == "disabled" for value in button_state.values())

    control["status"] = "awaiting_codex"
    delivery = tmp_path / "codex-trigger.json"
    for status, blocked in (("delivery_failed", False), ("delivery_unknown", True), ("submitted", True)):
        write_packet(delivery, {"status": status})
        workbench.update_control()
        assert workbench.can_start_navigation() is not blocked
    write_packet(delivery, {"status": "delivery_failed"})
    write_packet(tmp_path / "control-claimed.json", {"claimed": True})
    workbench.update_control()
    assert not workbench.can_start_navigation()

    control["status"] = "interrupted"
    workbench.update_control()
    assert workbench.can_start_navigation()
    assert all(button_state[key]["state"] == "normal" for key in ("start", "preview", "execute", "relearn"))


def test_failed_first_learning_remembers_original_attempt_and_uses_fresh_ticket(tmp_path, monkeypatch):
    import queue
    import teach_t1_board as ui
    import t1_agent_remote as remote

    next_id = "20261119_120010_teaching_01234567"
    marker = tmp_path / "pending-codex.json"
    folder = tmp_path / "runs" / ("dialogue_" + RUN)
    folder.mkdir(parents=True)
    retry_record = tmp_path / "retry-learning.json"
    monkeypatch.setattr(ui, "ROOT", tmp_path)
    monkeypatch.setattr(ui, "ACTIVE", tmp_path / "active-board.json")
    monkeypatch.setattr(ui, "LEARNING_RETRY", retry_record)
    monkeypatch.setattr(ui, "new_session_id", lambda: next_id)
    write_packet(marker, {"run_id": RUN, "operation": "learning"})
    write_packet(folder / "request.json", {"run_id": RUN, "operation": "learn-session", "cue": "门口"})
    write_packet(folder / "terminal.json", {"status": "blocked", "error": "学到一半断开"})
    statuses = []
    workbench = ui.BoardWorkbench.__new__(ui.BoardWorkbench)
    workbench.job = None
    workbench.run_id = RUN
    workbench.events = queue.Queue()
    workbench.status = SimpleNamespace(set=statuses.append)
    workbench.root = SimpleNamespace(after=lambda *_: None)
    workbench.next_details_refresh = float("inf")
    workbench.log = lambda *_: None
    workbench.refresh = lambda: None

    workbench.poll()
    assert not marker.exists() and ui.BoardWorkbench.failed_learning_run() == RUN
    assert "重试上次学习" in statuses[-1]

    requests = []
    monkeypatch.setattr(remote, "retry_teaching", lambda *ids: requests.append(ids), raising=False)
    workbench.launch = lambda job, fn, notify_codex: fn() if job == "finish" and notify_codex else None
    workbench.finish()
    assert requests == [(RUN, next_id)]


def test_workbench_play_fetches_missing_replay_once_on_demand(tmp_path, monkeypatch):
    import queue
    import teach_t1_board as ui
    import t1_agent_remote as remote

    monkeypatch.setattr(ui, "ACTIVE", tmp_path / "active-board.json")
    video = tmp_path / "teaching-replay.mp4"
    fetches, opens, statuses = [], [], []
    monkeypatch.setattr(ui.os, "startfile", opens.append, raising=False)

    def fetch(session):
        fetches.append(session)
        if len(fetches) == 1:
            raise OSError("mock interruption")
        video.touch()
        return {"status": "ready", "video": str(video)}

    monkeypatch.setattr(remote, "fetch_teaching_replay", fetch, raising=False)
    workbench = ui.BoardWorkbench.__new__(ui.BoardWorkbench)
    workbench.job = None
    workbench.replay_source = None
    workbench.restored = {"result": {"source_session_id": RUN}, "video": video}
    workbench.events = queue.Queue()
    workbench.status = SimpleNamespace(set=statuses.append)
    workbench.root = SimpleNamespace(after=lambda *_: None)
    workbench.next_details_refresh = float("inf")
    workbench.refresh = lambda: None

    def process_fetch():
        event = workbench.events.get(timeout=3)
        workbench.events.put(event)
        workbench.poll()

    workbench.play_demo()
    workbench.play_demo()
    process_fetch()
    assert fetches == [RUN] and not opens and workbench.replay_source is None
    assert "mock interruption" in statuses[-1]

    workbench.play_demo()
    process_fetch()
    assert fetches == [RUN, RUN] and opens == [str(video)]

    workbench.play_demo()
    assert fetches == [RUN, RUN] and opens == [str(video), str(video)]


def test_desktop_can_submit_with_bundled_cli_when_path_has_no_codex(tmp_path, monkeypatch):
    import t1_codex_trigger as bridge

    app = tmp_path / "app"
    cli = app / "resources" / "codex.exe"
    cli.parent.mkdir(parents=True)
    cli.touch()
    thread = '01a1ed83-eccc-7003-b106-f0ee35db4ec1'
    target = {'thread_id': thread, 'title': 'current', 'window': 1,
              'desktop_executable': str(app / 'ChatGPT.exe')}
    monkeypatch.setattr(bridge, 'capture_target', lambda: target)
    monkeypatch.setattr(bridge.shutil, 'which', lambda name: None)
    calls = []

    def run(argv, **kwargs):
        calls.append(argv)
        return SimpleNamespace(returncode=0, stdout=f'Queued message aaaaaaaa-aaaa-aaaa-aaaa-aaaaaaaaaaaa for thread {thread}.',
                               stderr='')

    monkeypatch.setattr(bridge.subprocess, 'run', run)
    assert submit_current(target, 'software delivery check', 'nonce')["status"] == "submitted"
    assert calls[0][:4] == [str(cli), "queue", "--thread", thread]


def test_control_ticket_has_current_instruction_and_minimal_decision_contract(tmp_path):
    prompts = []
    write_packet(tmp_path / "request.json", {
        "run_id": RUN, "operation": "control", "cue": "说你好", "mode": "live", "execute": True,
    })

    def sender(target, prompt, ticket):
        prompts.append(prompt)
        return {"status": "submitted"}

    trigger(tmp_path, RUN, "control", {"thread_id": "current"}, sender=sender)
    prompt = prompts[0]
    assert '指令快照 "说你好"' in prompt
    assert "control accept" in prompt and "仅以 accept 返回的运行和修订为准" in prompt
    assert "tools 参数契约" in prompt and "省去查源码、SDK、历史日志" in prompt
    assert all(f'"{field}"' in prompt for field in ("action", "revision", "id", "tool", "parameters", "reason"))
    assert "需要观测才采集" in prompt and "固件或关节映射有冲突" in prompt
    assert "只更新工作台" in prompt



def test_cancel_entry_reuses_terminal_after_launch_metadata_is_unavailable(tmp_path, monkeypatch):
    import t1_agent_remote as remote

    folder = tmp_path / "runs" / f"dialogue_{RUN}"
    folder.mkdir(parents=True)
    result = {"status": "cancelled", "stop_confirmed": True, "motion_commands_sent": False}
    write_packet(folder / "terminal.json", result)
    monkeypatch.setattr(remote, "ROOT", tmp_path)
    monkeypatch.setattr(remote, "TeachingConnection", lambda **_: pytest.fail("opened SSH after terminal"))
    assert remote.cancel_teaching(RUN) == result



def test_saved_terminal_reuses_receipt_only_for_same_launch(tmp_path, monkeypatch):
    import t1_dialogue_relay as relay

    launch = {"run_id": RUN, "cue": "original"}
    result = {"status": "cancelled", "stop_confirmed": True}
    write_packet(tmp_path / "request.json", launch)
    write_packet(tmp_path / "terminal.json", result)
    monkeypatch.setattr(relay, "ensure_worker", lambda *_: pytest.fail("terminal cannot start the relay"))
    cmd = {"action": "start", "launch": launch}
    assert relay.relay_request(tmp_path, RUN, cmd, tmp_path / "entry.py") == result
    with pytest.raises(ValueError, match="绑定"):
        relay.relay_request(tmp_path, RUN, {**cmd, "launch": {**launch, "cue": "changed"}},
                            tmp_path / "entry.py")



def test_run_button_reaches_board_with_motion_peer_enabled(tmp_path, monkeypatch):
    import teach_t1_board as ui
    import t1_agent_remote as agent
    import t1_dialogue_relay as relay
    from t1_dialogue_remote import LiveRunBridge

    (tmp_path / "runs").mkdir()
    active = tmp_path / "active-board.json"
    monkeypatch.setattr(ui, "ACTIVE", active)
    monkeypatch.setattr(agent, "ACTIVE", active)
    monkeypatch.setattr(agent, "ROOT", tmp_path)
    monkeypatch.setattr(ui, "new_session_id", lambda: RUN)
    monkeypatch.setattr(ui.messagebox, "askokcancel", lambda *_: True)

    issued = []
    fake_brain = SimpleNamespace(release="/board/releases/test",
                                 run=lambda cmd, **_: issued.append(cmd) or {"status": "launched"})

    def forward(folder, run_id, command, entry):
        return LiveRunBridge(folder, run_id)._start(SimpleNamespace(brain=fake_brain), command["launch"])

    monkeypatch.setattr(relay, "relay_request", forward)
    launch_result = []
    workbench = ui.BoardWorkbench.__new__(ui.BoardWorkbench)
    workbench.restored = None
    workbench.need_cue = lambda: "takeout"
    workbench.listen = SimpleNamespace(get=lambda: False)
    workbench.status = SimpleNamespace(set=lambda _: None)
    workbench.launch = lambda job, fn, **kwargs: launch_result.append(fn())

    workbench.run(execute=True)

    assert workbench.run_id == RUN and launch_result[0]["status"] == "awaiting_codex"
    assert len(issued) == 1 and issued[0][:2] == ["run", "takeout"]
    assert {"--execute", "--upper-peer", "--native-waypoints", "--dialogue-model"}.issubset(issued[0])
    assert "--motion-relay" not in issued[0]
