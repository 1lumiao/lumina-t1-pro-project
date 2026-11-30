"""Guard actual receipt display and per-click chat delivery without a robot."""
import json
from pathlib import Path
from types import SimpleNamespace

import pytest

from lumina.t1_dialogue_model import write_packet
from t1_codex_trigger import DeliveryUnknown, acknowledge, resolve_thread, submit_current, trigger
from t1_workbench_status import operator_handoff_reply, record_progress, view
from windows_tk import create_root


RUN = "20261118_203000_teaching_a1b2c3d4"


def test_program_handoff_wait_stays_in_running_step_without_confirmation(tmp_path):
    write_packet(tmp_path / 'request.json', {'run_id': RUN, 'execute': True})
    command = {'action': 'status'}
    record_progress(tmp_path, {'status': 'running', 'events': [
        {'event': 'program_handoff_wait', 'step': 3, 'detail': '原地持位，等待返程通道让开'},
    ]}, command)
    waiting = view(tmp_path)
    assert waiting['stage'] == '第 3 步 · 原地持位，等待返程通道让开'
    assert waiting['handoff_confirmation_request_id'] is None
    assert waiting['operator_confirmation'] is None
    record_progress(tmp_path, {'status': 'running', 'events': [
        {'event': 'step_completed', 'step': 3},
    ]}, command)
    assert '等待返程通道让开' not in view(tmp_path)['stage']


def test_stop_reaches_command_channel_while_data_requests_are_busy(tmp_path, monkeypatch):
    from t1_dialogue_remote import LiveRunBridge

    bridge = LiveRunBridge(tmp_path, RUN)
    calls = []
    monkeypatch.setattr(bridge, '_board', lambda: SimpleNamespace(cancel=lambda: (
        calls.append(RUN) or {'status': 'cancel_requested'})))
    monkeypatch.setattr(bridge, 'watch_stop', lambda: None)
    with bridge.data_lock:
        assert bridge.run({'action': 'stop'})['status'] == 'cancel_requested'
    assert calls == [RUN]


def test_inferred_process_exit_keeps_original_stop_action(tmp_path, monkeypatch):
    from t1_dialogue_remote import LiveRunBridge

    write_packet(tmp_path / 'request.json', {'run_id': RUN, 'execute': True})
    write_packet(tmp_path / 'terminal.json', {
        'status': 'blocked', 'error': '板端进程已退出，未写出终态'})
    calls = []
    bridge = LiveRunBridge(tmp_path, RUN)
    monkeypatch.setattr(bridge, '_board', lambda: SimpleNamespace(cancel=lambda: (
        calls.append(RUN) or {'status': 'cancel_requested'})))
    monkeypatch.setattr(bridge, 'watch_stop', lambda: None)
    assert bridge.run({'action': 'stop'})['status'] == 'cancel_requested'
    assert calls == [RUN] and not bridge.finished


def test_stop_pending_displays_current_upper_receipt_before_prior_navigation_stop(tmp_path):
    write_packet(tmp_path / 'dialogue-progress.json', {'status': 'running', 'receipt': {'stop_confirmed': True}})
    write_packet(tmp_path / 'terminal.json', {'status': 'upper_stop_unconfirmed', 'brain_stop_confirmed': True,
        'upper_stop': {'stop_confirmed': False}, 'upper_release': {'released': True}})
    assert view(tmp_path)['stop'] == '停稳未确认 · 上肢约束已解除'


def test_event_cursor_is_reused_after_pending_read_fails(tmp_path, monkeypatch):
    import t1_dialogue_remote as dialogue

    event = {'event': 'motion_feedback', 'tool': 'navigate_to_stop',
             'waypoint_id': 'via', 'action_id': 'A0001'}
    offsets = []

    def events(_sftp, _path, offset, emit):
        offsets.append(offset)
        if not offset:
            emit(event)
        return 1

    source = dialogue.BoardRun(SimpleNamespace(base='/board', sftp=None), RUN)
    monkeypatch.setattr(source, 'status', lambda: {'status': 'running'})
    monkeypatch.setattr(dialogue, 'read_run_events', events)
    bridge = dialogue.LiveRunBridge(tmp_path, RUN)
    monkeypatch.setattr(bridge, '_board', lambda: source)
    reads = iter((OSError('待处理请求短时断线'), FileNotFoundError()))

    def get(*_args):
        raise next(reads)

    monkeypatch.setattr(source, 'get', get)
    with pytest.raises(OSError, match='短时断线'):
        bridge.run({'action': 'next', 'wait': 0, 'after_id': None})
    bridge.run({'action': 'next', 'wait': 0, 'after_id': None})
    assert offsets == [0, 0]
    assert json.loads((tmp_path / 'waypoint-receipts.json').read_bytes()) == [event]
    assert json.loads((tmp_path / 'event-cursor.json').read_bytes()) == {'offset': 1}


def test_missing_launch_recovers_the_prepared_run_without_changing_identity(tmp_path, monkeypatch):
    from t1_dialogue_remote import LiveRunBridge

    launch = {'run_id': RUN, 'cue': '取外卖', 'task_session': None, 'execute': True, 'program_watch': True}
    write_packet(tmp_path / 'request.json', launch)
    calls = []
    statuses = iter(({'status': 'not_found'}, {'status': 'running'}))

    def run(command, **_options):
        calls.append(command)
        return {'status': 'launched'}

    def get(*_args):
        raise FileNotFoundError()

    source = SimpleNamespace(brain=SimpleNamespace(release='/release', run=run),
                             status=lambda: next(statuses), get=get)
    bridge = LiveRunBridge(tmp_path, RUN)
    monkeypatch.setattr(bridge, '_board', lambda: source)
    command = {'action': 'next', 'wait': 0., 'after_id': None}
    assert bridge.run(command)['status'] == 'launched'
    assert bridge.run(command)['status'] == 'running'
    assert len(calls) == 1 and calls[0][calls[0].index('--run-id') + 1] == RUN


def test_watcher_continues_after_bad_packet_and_reads_new_request_after_lost_ack(tmp_path, monkeypatch):
    from t1_dialogue_remote import LiveRunBridge

    bridge = LiveRunBridge(tmp_path, RUN)
    observed = []
    first, second = 'a' * 32, 'b' * 32
    monkeypatch.setattr(bridge.program_changed, 'wait', lambda _seconds: None)

    def request(command):
        observed.append(command)
        if len(observed) == 1:
            raise ValueError('单条状态包格式错误')
        if len(observed) == 2:
            return {'status': 'decision_required', 'request': {'request_id': first}}
        bridge.finished = True
        return {'status': 'operator_confirmation_required', 'request': {'request_id': second}}

    monkeypatch.setattr(bridge, 'run', request)
    bridge._follow_program()
    assert [row['action'] for row in observed] == ['next', 'next', 'next']
    assert [row['after_id'] for row in observed] == [None, None, first]
    assert observed[-1]['wait'] == 0.


def test_definitive_codex_failure_is_forwarded_to_current_perception_request(tmp_path, monkeypatch):
    from t1_dialogue_remote import LiveRunBridge, LocalRun

    request_id = 'a' * 32
    peer = tmp_path / 'peer'
    folder = peer / 'dialogue' / request_id
    folder.mkdir(parents=True)
    (tmp_path / request_id).mkdir()
    write_packet(folder.parent / 'pending.json', {'request_id': request_id})
    write_packet(tmp_path / request_id / 'request.json', {'stage': 'perception-exception'})
    bridge = LiveRunBridge(tmp_path, RUN)
    monkeypatch.setattr(bridge, '_board', lambda: LocalRun(peer))
    command = {'action': 'exception_unavailable', 'request_id': request_id, 'error': '未取得已绑定的对话'}
    assert bridge.run(command)['status'] == 'exception_provider_unavailable'
    assert json.loads((folder / 'codex-unavailable.json').read_bytes()) == {
        'request_id': request_id, 'error': command['error']}
    assert bridge.run({**command, 'request_id': 'b' * 32})['status'] == 'request_changed'


def test_prepared_codex_ticket_can_continue_in_same_reopened_conversation(tmp_path, monkeypatch):
    import t1_codex_trigger as delivery

    request_id = 'a' * 32
    thread_id = '01a1ed83-eccc-7003-b106-f0ee35db4ec1'
    target = {'thread_id': thread_id, 'title': '原对话', 'window': 1}
    write_packet(tmp_path / 'codex-trigger.json', {'request_id': request_id, 'status': 'prepared', 'target': target})
    assert view(tmp_path)['retry_allowed']
    observed = {**target, 'title': '原对话重开', 'window': 2}
    monkeypatch.setattr(delivery, 'capture_target', lambda: observed)
    monkeypatch.setattr(delivery, 'find_codex_cli', lambda _target: 'codex.exe')
    monkeypatch.setattr(delivery.subprocess, 'run', lambda *_args, **_kwargs: SimpleNamespace(returncode=0,
        stdout=f'Queued message aaaaaaaa-aaaa-aaaa-aaaa-aaaaaaaaaaaa for thread {thread_id}.', stderr=''))
    result = trigger(tmp_path, RUN, 'run', target, request_id=request_id, retry=True)
    assert result['status'] == 'submitted' and result['target_thread_id'] == thread_id
    assert result['request_id'] == request_id


def test_grounding_list_reply_keeps_workbench_status_readable(tmp_path):
    response = [{'label': '外卖袋', 'box_2d': [20, 25, 60, 75]}]
    record_progress(tmp_path, {'status': 'submitted'}, {'action': 'reply', 'response': response})
    values = view(tmp_path)
    assert values['decision'] == '目标列表（1 项）'
    assert values['status'] == '决策已提交，等待新回执'


def test_execution_with_lost_launch_ack_keeps_original_run(tmp_path, monkeypatch):
    import t1_agent_remote as agent
    import t1_dialogue_relay as relay

    active = tmp_path / 'active.json'
    (tmp_path / 'runs').mkdir()
    monkeypatch.setattr(agent, 'ROOT', tmp_path)
    monkeypatch.setattr(agent, 'ACTIVE', active)

    def lost_response(folder, run_id, command, _entry):
        assert run_id == RUN
        if command['action'] == 'status':
            return {'status': 'running'}
        write_packet(folder / 'request.json', command['launch'])
        raise RuntimeError('启动回执断开')

    monkeypatch.setattr(relay, 'relay_request', lost_response)
    uncertain = agent.run_teaching('取外卖', RUN, execute=True, program_watch=True)
    assert uncertain['status'] == 'program_start_unknown' and uncertain['run_id'] == RUN
    saved = json.loads(active.with_name('pending-codex.json').read_bytes())
    assert saved['run_id'] == RUN and saved['program_watch'] is True
    resumed = agent.resume_teaching_run()
    assert resumed['run_id'] == RUN and resumed['status'] == 'program_started'


def test_learning_with_lost_launch_ack_preserves_the_original_request(tmp_path, monkeypatch):
    import t1_agent_remote as agent
    import t1_dialogue_relay as relay

    active = tmp_path / 'active.json'
    (tmp_path / 'runs').mkdir()
    monkeypatch.setattr(agent, 'ROOT', tmp_path)
    monkeypatch.setattr(agent, 'ACTIVE', active)

    def lost_response(folder, run_id, command, _entry):
        assert run_id == RUN and command['launch']['operation'] == 'relearn'
        write_packet(folder / 'request.json', command['launch'])
        raise RuntimeError('启动回执断开')

    monkeypatch.setattr(relay, 'relay_request', lost_response)
    result = agent.relearn_teaching('取外卖', RUN)
    assert result['status'] == 'awaiting_codex' and result['start_unconfirmed'] is True
    assert agent.resume_teaching_run()['run_id'] == RUN
    assert json.loads(active.with_name('pending-codex.json').read_bytes())['operation'] == 'learning'


def test_board_start_with_lost_ack_starts_same_run_watch(tmp_path, monkeypatch):
    from t1_dialogue_remote import LiveRunBridge

    def lost_response(*_args, **_kwargs):
        raise RuntimeError('无法读回板端的启动结果')

    bridge = LiveRunBridge(tmp_path, RUN)
    monkeypatch.setattr(bridge, '_board', lambda: SimpleNamespace(
        brain=SimpleNamespace(release='/release', run=lost_response)))
    watched = []
    monkeypatch.setattr(bridge, 'watch_program', lambda: watched.append(RUN))
    launch = {'run_id': RUN, 'cue': '取外卖', 'task_session': None, 'execute': True, 'program_watch': True}
    result = bridge.run({'action': 'start', 'launch': launch})
    assert result['status'] == 'start_unconfirmed'
    assert watched == [RUN] and json.loads((tmp_path / 'request.json').read_bytes()) == launch


def test_program_watch_next_before_start_does_not_open_legacy_ssh_upper_session(tmp_path, monkeypatch):
    import zipfile
    import t1_dialogue_remote as remote

    task_session = '20261127_002100_teaching_e347a11f'
    package_dir = tmp_path / 'runs' / f'board_{task_session}'
    package_dir.mkdir(parents=True)
    with zipfile.ZipFile(package_dir / 'task.zip', 'w') as archive:
        archive.writestr('task.json', json.dumps({'task': {'steps': [{'action_block': [{'action': 'upper_pose'}]}]}}))
    folder = tmp_path / 'runs' / f'dialogue_{RUN}'
    folder.mkdir(parents=True)
    launch = {'run_id': RUN, 'cue': '取外卖', 'task_session': task_session, 'execute': True, 'program_watch': True}
    (folder / 'request.json').write_text(json.dumps(launch, ensure_ascii=False), encoding='utf-8')
    monkeypatch.setattr(remote, 'ROOT', tmp_path)

    bridge = remote.LiveRunBridge(folder, RUN)
    bridge.teaching_connection = object()
    upper_calls = []
    started = []
    monkeypatch.setattr(bridge, '_service_upper', lambda *args: upper_calls.append(args))
    monkeypatch.setattr(bridge, '_board', lambda: SimpleNamespace(brain=SimpleNamespace(release='/release')))
    monkeypatch.setattr(remote, 'next_step', lambda *args, **kwargs: {'status': 'not_found'})
    monkeypatch.setattr(bridge, '_start', lambda source, req: started.append(req) or {'status': 'launched'})

    result = bridge.run({'action': 'next', 'wait': 0., 'after_id': None})
    assert result['status'] == 'launched'
    assert bridge.board_upper_peer is True
    assert upper_calls == []
    assert started == [launch]


def test_stop_ack_timeout_recovers_same_run_without_relaunching(tmp_path, monkeypatch):
    import threading
    from t1_dialogue_remote import LiveRunBridge

    calls = []
    finished = threading.Event()
    bridge = LiveRunBridge(tmp_path, RUN)
    bridge.board_upper_peer = True

    def request(action, _command):
        calls.append(action)
        if calls == ['stop']:
            raise RuntimeError('首次停止回执丢失')
        if action == 'stop':
            return {'status': 'cancel_requested'}
        if 'stop' == calls[-2] and calls.count('stop') == 2:
            bridge.finished = True
            finished.set()
            return {'status': 'cancelled', 'stop_confirmed': True}
        return {'status': 'running'}

    monkeypatch.setattr(bridge, '_request', request)
    result = bridge.run({'action': 'stop'})
    assert result['status'] == 'stop_feedback_lost'
    assert finished.wait(2)
    assert calls == ['stop', 'status', 'stop', 'status']
    assert json.loads((tmp_path / 'stop-intent.json').read_bytes())['board_acknowledged'] is True


def test_cancelled_before_start_has_no_motion_terminal(tmp_path, monkeypatch):
    import t1_agent
    from lumina.t1_teaching_capture import cancellation_file

    run = tmp_path / RUN
    cancellation_file(run).touch()
    monkeypatch.setattr(t1_agent.subprocess, 'Popen', lambda *_a, **_kw: pytest.fail('取消后不能启动任务'))
    ready = t1_agent.detached_status(run)
    assert ready['status'] == 'cancelled' and ready['stop_confirmed'] and not ready['motion_commands_sent']
    assert t1_agent.launch_detached(run, None)['status'] == 'cancelled'


@pytest.mark.parametrize("confirmation", ["pickup", "delivery"])
def test_program_confirmation_is_shown_as_operator_work(tmp_path, confirmation):
    request_id = "a" * 32
    write_packet(tmp_path / 'request.json', {'run_id': RUN, 'execute': True})
    request = {'request_id': request_id, 'stage': 'operator-confirmation',
               'task': json.dumps({'confirmation': confirmation, 'step_number': 3,
                                   'prompt': '现场确认', 'target': '本次地点'})}
    record_progress(tmp_path, {'status': 'operator_confirmation_required', 'request': request}, {'action': 'next'})
    values = view(tmp_path)
    assert values['handoff_confirmation_request_id'] == request_id
    assert values['operator_confirmation'] == confirmation
    assert values['operator_prompt'] == '现场确认'


def test_result_folder_preserves_route_and_each_waypoint_readback(tmp_path):
    route = {'map': {'map_id': '3'}, 'stages': [{'step': 1, 'goals': [{'id': 'via'}, {'id': 'end'}]}]}
    first = {'event': 'motion_feedback', 'tool': 'navigate_to_stop', 'action_id': 'A000001',
             'waypoint_id': 'via', 'stop_confirmed': True}
    second = {**first, 'action_id': 'A000002', 'waypoint_id': 'end'}
    record_progress(tmp_path, {'status': 'running', 'events': [{'event': 'route_plan', 'route': route}, first]},
                    {'action': 'next'})
    record_progress(tmp_path, {'status': 'completed_by_stage_confirmation', 'events': [first, second]},
                    {'action': 'next'})
    assert json.loads((tmp_path / 'route-plan.json').read_bytes()) == route
    assert json.loads((tmp_path / 'waypoint-receipts.json').read_bytes()) == [first, second]


@pytest.mark.parametrize('action', ['next', 'status'])
def test_terminal_reads_remaining_waypoint_events(tmp_path, monkeypatch, action):
    import t1_dialogue_remote as dialogue

    source = dialogue.BoardRun(SimpleNamespace(base='/board', sftp=None), RUN)
    monkeypatch.setattr(source, 'status', lambda: {'status': 'cancelled', 'stop_confirmed': True})
    events = [{'event': 'motion_feedback', 'tool': 'navigate_to_stop', 'waypoint_id': goal, 'action_id': f'A{i}'}
              for i, goal in enumerate(('via', 'end'))]

    def read_batch(_sftp, _path, offset, emit):
        if offset < len(events):
            emit(events[offset])
            return offset + 1
        return offset

    monkeypatch.setattr(dialogue, 'read_run_events', read_batch)
    bridge = dialogue.LiveRunBridge(tmp_path, RUN)
    monkeypatch.setattr(bridge, '_board', lambda: source)
    result = bridge.run({'action': action, 'wait': 0., 'after_id': None})
    assert result['status'] == 'cancelled'
    assert json.loads((tmp_path / 'waypoint-receipts.json').read_bytes()) == events


@pytest.mark.parametrize('action', ['next', 'status'])
def test_terminal_receipt_survives_event_channel_failure(tmp_path, monkeypatch, action):
    import t1_dialogue_remote as dialogue

    source = dialogue.BoardRun(SimpleNamespace(base='/board', sftp=None), RUN)
    monkeypatch.setattr(source, 'status', lambda: {'status': 'cancelled', 'stop_confirmed': True})

    def unavailable(*_args, **_options):
        raise TimeoutError('暂时读不到日志')

    monkeypatch.setattr(source, 'events', unavailable)
    bridge = dialogue.LiveRunBridge(tmp_path, RUN)
    monkeypatch.setattr(bridge, '_board', lambda: source)
    result = bridge.run({'action': action, 'wait': 0., 'after_id': None})
    assert result['status'] == 'cancelled' and result['stop_confirmed'] is True
    assert result['event_read_error'] == '暂时读不到日志'
    assert json.loads((tmp_path / 'terminal.json').read_bytes())['stop_confirmed']


def test_cancel_during_upload_prevents_publication_of_new_operator_reply(tmp_path, monkeypatch):
    import t1_dialogue_remote as dialogue

    request_id = 'a' * 32
    folder = tmp_path / request_id
    folder.mkdir()
    peer_run = tmp_path / 'peer'
    reply_dir = peer_run / 'dialogue' / request_id
    reply_dir.mkdir(parents=True)
    pending = {'request_id': request_id}
    write_packet(reply_dir.parent / 'pending.json', pending)
    write_packet(tmp_path / 'request.json', {'run_id': RUN, 'execute': True})
    request = {**pending, 'stage': 'operator-confirmation',
               'task': json.dumps({'confirmation': 'pickup', 'prompt': '请确认', 'step_number': 3})}
    write_packet(folder / 'request.json', request)
    record_progress(tmp_path, {'status': 'operator_confirmation_required', 'request': request}, {'action': 'next'})
    source = dialogue.LocalRun(peer_run)
    bridge = dialogue.LiveRunBridge(tmp_path, RUN)
    monkeypatch.setattr(bridge, '_board', lambda: source)
    original = source.store

    def upload(name, response, **options):
        bridge.upper_cancelled.set()
        original(name, response, **options)

    monkeypatch.setattr(source, 'store', upload)
    with pytest.raises(ValueError, match='已请求取消'):
        bridge.run({'action': 'confirm_handoff', 'request_id': request_id})
    assert not (reply_dir / 'reply.json').exists()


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


def test_late_ticket_delivery_cannot_overwrite_the_current_ticket(tmp_path):
    from concurrent.futures import ThreadPoolExecutor
    from threading import Event

    started, release = Event(), Event()
    target = {'thread_id': 'active-thread'}

    def slow(*_args):
        started.set()
        assert release.wait(2)
        return {'status': 'submitted'}

    with ThreadPoolExecutor() as pool:
        first = pool.submit(trigger, tmp_path, RUN, 'run', target, request_id='old', sender=slow)
        try:
            assert started.wait(2)
            current = trigger(tmp_path, RUN, 'run', target, request_id='current',
                              sender=lambda *_: {'status': 'submitted'})
            accepted = acknowledge(tmp_path, RUN, current['ticket_id'], target['thread_id'])
        finally:
            release.set()
        assert first.result() == accepted
    assert acknowledge(tmp_path, RUN, current['ticket_id'], target['thread_id']) == accepted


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


@pytest.mark.parametrize(('buttons', 'editor_names', 'allowed'), [
    (['GPT-6.2 Sol'], ['和 Codex 一起工作'], True),
    ([], ['Work with Codex'], True),
    (['当前模式：Codex'], ['输入消息'], True),
    (['当前模式：ChatGPT'], ['和 Codex 一起工作'], False),
    ([], ['问问 ChatGPT'], False),
    (['当前模式：Codex'], ['筛选文件', '和 Codex 一起工作'], True),
    (['当前模式：Codex'], ['和 Codex 一起工作', '和 Codex 一起工作'], False),
    (['当前模式：Codex'], ['输入消息', '筛选文件'], False),
])
def test_current_target_requires_a_unique_codex_composer(monkeypatch, buttons, editor_names, allowed):
    import t1_codex_trigger as bridge

    document = SimpleNamespace(CurrentAutomationId='RootWebArea', CurrentName='元仔任务', GetRuntimeId=lambda: [2])
    editors = [SimpleNamespace(CurrentName=name, CurrentIsEnabled=True, CurrentIsOffscreen=False,
                               GetRuntimeId=lambda index=index: [index])
               for index, name in enumerate(editor_names, 3)]
    uia = SimpleNamespace(UIA_DocumentControlTypeId=1, UIA_ButtonControlTypeId=2, UIA_EditControlTypeId=3)
    controls = {1: [document], 2: [SimpleNamespace(CurrentName=name) for name in buttons], 3: editors}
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
    _, editor, target = bridge.current_target(api, uia)
    assert target['thread_id'] == 'saved-codex-thread'
    assert editor is editors[-1]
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
        root = create_root()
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


@pytest.mark.parametrize('saved_draft', [False, True])
def test_failed_first_learning_remembers_original_attempt_and_uses_fresh_ticket(tmp_path, monkeypatch, saved_draft):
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
    terminal = {"status": "blocked", "error": "学到一半断开"}
    if saved_draft:
        terminal.update(error="请现在挂袋并确认", proposal_preserved=True,
                        learning_gaps=[{"step": 3, "action": "请现在挂袋并确认", "reason": "缺少人员净空检测"}])
    write_packet(folder / "terminal.json", terminal)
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
    if saved_draft:
        assert '第 3 步' in statuses[-1] and '草案已保存' in statuses[-1]
        assert '请现在挂袋' not in statuses[-1]
        assert '缺少人员净空检测' in view(folder)['error'] and '请现在挂袋' not in view(folder)['error']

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

    assert workbench.run_id == RUN and launch_result[0]["status"] == "program_started"
    assert len(issued) == 1 and issued[0][:2] == ["run", "takeout"]
    assert {"--execute", "--upper-peer", "--native-waypoints", "--dialogue-model"}.issubset(issued[0])
    assert "--motion-relay" not in issued[0]


def test_cancelled_with_stop_receipt_keeps_same_run_release_retry():
    from t1_workbench_status import stop_receipt_pending

    result = {'status': 'cancelled', 'motion_commands_sent': True, 'stop_confirmed': True,
              'upper_release': {'released': False, 'error': '等待 WBC 回执'}}
    assert stop_receipt_pending(result)
    assert not stop_receipt_pending({**result, 'upper_release': {'released': True}})
