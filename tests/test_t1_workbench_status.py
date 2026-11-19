"""Guard actual receipt display and per-click chat delivery without a robot."""
import json
from pathlib import Path
from types import SimpleNamespace

import pytest

from lumina.t1_dialogue_model import write_packet
from t1_codex_trigger import DeliveryUnknown, acknowledge, resolve_thread, submit_current, trigger
from t1_workbench_status import record_progress, view


RUN = "20261118_203000_teaching_a1b2c3d4"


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
