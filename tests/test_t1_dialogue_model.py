"""Guard the one-response-per-observation dialogue contract."""
from types import SimpleNamespace

import pytest

from lumina.t1_dialogue_model import DialogueModel
from t1_dialogue_remote import LocalRun, offer_reply, next_step, pending


def test_perception_reply_error_keeps_the_same_request_for_correction(tmp_path):
    import json
    from lumina.t1_dialogue_model import write_packet

    model = DialogueModel(tmp_path)
    received = []

    def reply(_):
        packet = json.loads((model.root / 'pending.json').read_bytes())
        request = packet['request_id']
        received.append(request)
        folder = model.root / request
        if len(received) == 1:
            offer_reply(LocalRun(tmp_path), request, {'action': 'retry'})
        else:
            assert packet['reply_error'] == '感知异常处理回执无效'
            assert not (folder / 'accepted.json').is_file()
            offer_reply(LocalRun(tmp_path), request, {'action': 'observe_again', 'reason': '再读取现场证据'})

    model.idle = reply
    result = model.resolve_perception_exception({}, None, tmp_path)
    assert len(received) == 2 and received[0] == received[1]
    assert result['action'] == 'observe_again'
    assert (model.root / received[0] / 'accepted.json').is_file()


@pytest.mark.parametrize('resolved', [False, True])
def test_perception_uses_local_agent_before_asking_a_person(tmp_path, monkeypatch, resolved):
    from lumina import t1_program_perception
    from lumina.t1_dialogue_model import write_packet

    run = tmp_path / 'runs' / 'task'
    run.mkdir(parents=True)
    settings = tmp_path / 'data' / 'perception-agent.json'
    settings.parent.mkdir()
    write_packet(settings, {'port': 35115, 'timeout_s': 3})
    model = DialogueModel(run)
    called = []

    def known_unavailable(_):
        request_id = pending(LocalRun(run))
        write_packet(model.root / request_id / 'codex-unavailable.json',
                     {'request_id': request_id, 'error': '本次对话未打开'})

    def local(port, packet, timeout, **kwargs):
        called.append((port, packet, timeout, kwargs))
        if not resolved:
            raise ConnectionRefusedError('本机 Agent 服务未运行')
        return {'request_id': packet['request_id'],
                'reply': {'action': 'observe_again', 'reason': '用现有模型重取观测'}}

    model.idle = known_unavailable
    monkeypatch.setattr(t1_program_perception, 'local_model_call', local)
    result = model.resolve_perception_exception({'step_number': 3}, None, run)
    assert called[0][3]['path'] == '/resolve-perception'
    assert called[0][1]['context']['step_number'] == 3
    assert result['resolved_by'] == ('local_agent' if resolved else 'human')
    assert result['action'] == ('observe_again' if resolved else 'ask_human')


def test_cancelled_dialogue_never_accepts_prepared_command(tmp_path):
    source = LocalRun(tmp_path)
    model = DialogueModel(tmp_path)
    replies = []

    def cancel_then_reply(_):
        request_id = pending(source)
        source.cancel()
        replies.append(offer_reply(source, request_id, {"action": "move_base"}))

    model.idle = cancel_then_reply
    prompt = SimpleNamespace(instructions="test", task="{}")
    with pytest.raises(InterruptedError):
        model("decision", prompt, [], tmp_path, {})
    assert replies[0]["status"] == "submitted"
    assert pending(source) is None
    assert not list((tmp_path / "dialogue").glob("*/accepted.json"))


@pytest.mark.parametrize('blocked', [False, True])
def test_teaching_upper_tool_uses_internal_relay_and_only_dispatches_once(tmp_path, blocked):
    from t1_dialogue_remote import TaskUpperSession

    source = LocalRun(tmp_path)
    model = DialogueModel(tmp_path, motion_relay=True)
    commands = []

    def board_request(command):
        commands.append(command)
        dispatch = next((row for row in commands if row['action'] == 'dispatch'), None)
        if not dispatch:
            return {'status': 'awaiting_decision', 'feedback': {'upper_ready': True, 'motion_frames': 0}}
        if command is dispatch:
            return {'status': 'executing', 'active': {'id': dispatch['id']},
                    'last_action': {'id': 'e' * 32, 'status': 'verified'}, 'feedback': {}}
        if blocked:
            return {'status': 'failed', 'last_action': {'id': dispatch['id'], 'status': 'failed',
                    'error': '运控状态未就绪', 'detail': {'form': 1, 'moving': False}, 'stop_confirmed': True},
                    'feedback': {'motion_frames': 0}}
        return {'status': 'awaiting_decision', 'last_action': {'id': dispatch['id'], 'status': 'verified',
                'result': {'verified': True, 'final_positions_rad': {'FL_HIP_PITCH_Joint': .4}}},
                'feedback': {'motion_frames': 10}}

    session = TaskUpperSession(SimpleNamespace(request=board_request, close=lambda: None))

    def relay(_):
        status = next_step(source, tmp_path, 0, None, upper_io=session.exchange)
        assert status['status'] == 'running'

    model.idle = relay
    try:
        assert model.upper_io('observe')['upper_ready']
        result = model.upper_io('dispatch', tool='upper_pose', parameters={
            'targets': {'FL_HIP_PITCH_Joint': {'position_rad': .4}}, 'max_velocity_rad_s': .2, 'hold_s': 0})
        if blocked:
            assert result['motion_frames'] == 0 and result['stop_confirmed']
            assert result['detail'] == {'form': 1, 'moving': False}
        else:
            assert result['verified'] and result['motion_frames'] == 10
        assert [row['action'] for row in commands] == ['status', 'dispatch', 'status']
        assert result['control_request_id'] == commands[1]['id']
    finally:
        session.close()


def test_cancelled_teaching_run_can_still_collect_upper_stop_receipt(tmp_path):
    source = LocalRun(tmp_path)
    model = DialogueModel(tmp_path, motion_relay=True)
    source.cancel()

    def stop_upper(request_id, packet):
        assert packet == {'operation': 'stop'}
        return {'status': 'cancelled', 'stop_confirmed': True, 'motion_frames': 8}

    model.idle = lambda _: next_step(source, tmp_path, 0, None, upper_io=stop_upper)
    with pytest.raises(InterruptedError):
        model.upper_io('observe')
    assert model.upper_io('stop') == {'status': 'cancelled', 'stop_confirmed': True, 'motion_frames': 8}


def test_upper_terminal_keeps_hold_fault_alongside_stop_confirmation():
    from t1_dialogue_remote import TaskUpperSession

    hold = {'holding': False, 'fault': '上肢发帧间隔达到原厂超时', 'max_publish_gap_s': .204}
    state = {'status': 'cancelled', 'last_action': {'stop_confirmed': True, 'stopped_ns': 12},
             'feedback': {'motion_frames': 8, 'upper_hold': hold}}
    commands = []

    def request(command):
        commands.append(command['action'])
        return state

    session = TaskUpperSession(SimpleNamespace(request=request, close=lambda: None))
    try:
        assert session.exchange('1' * 32, {'operation': 'observe'}) == state['feedback']
        assert session.exchange('2' * 32, {'operation': 'dispatch', 'tool': 'upper_pose',
                                           'parameters': {}})['upper_execution_failed']
        result = session.stop()
    finally:
        session.close()
    assert commands == ['status']
    assert result['stop_confirmed'] is True
    assert result['upper_hold'] == hold
    assert result['error'] is None


@pytest.mark.parametrize('stream_progress', [False, True])
def test_live_next_delivers_progress_and_reaches_next_decision(tmp_path, monkeypatch, stream_progress):
    import json
    import t1_dialogue_remote as remote
    from lumina.t1_dialogue_model import write_packet

    relay = tmp_path / 'relay'
    relay.mkdir()
    source = LocalRun(tmp_path)
    progress = {'event': 'motion_feedback', 'step': 2}
    event_batches = iter([[progress]])
    first, second = '1' * 32, '2' * 32

    def request(request_id, stage, task):
        folder = tmp_path / 'dialogue' / request_id
        folder.mkdir(parents=True)
        write_packet(folder / 'request.json', {'request_id': request_id, 'stage': stage,
                                                'task': task, 'attachments': []})
        write_packet(folder.parent / 'pending.json', {'request_id': request_id})

    upper_task = {'operation': 'dispatch', 'tool': 'upper_pose', 'parameters': {}}
    request(first, 'upper-io', upper_task)
    brain = remote.BoardRun(SimpleNamespace(base='/tmp'), 'run')
    brain.events = lambda _, **_options: next(event_batches, [])
    brain.status = source.status
    brain.store = source.store
    reads = []

    def get(name, limit):
        reads.append(name)
        return source.get(name, limit)

    brain.get = get
    calls = []

    def upper(request_id, task):
        calls.append((request_id, task))
        return {'upper_ready': True} if len(calls) == 2 else None

    clock = SimpleNamespace(now=0.)

    def idle(duration):
        clock.now += duration
        if stream_progress and clock.now == .25:
            current = json.loads((relay / 'dialogue-progress.json').read_bytes())
            assert current['events'] == [progress]
        reply = tmp_path / 'dialogue' / first / 'reply.json'
        if reply.is_file() and not (tmp_path / 'dialogue' / second).exists():
            assert json.loads(reply.read_bytes())['reply'] == {'upper_ready': True}
            request(second, 'decision', '{}')

    monkeypatch.setattr(remote, 'time', SimpleNamespace(monotonic=lambda: clock.now, sleep=idle))
    if stream_progress:
        bridge = remote.LiveRunBridge(relay, 'run')
        monkeypatch.setattr(bridge, '_board', lambda: brain)
        monkeypatch.setattr(bridge, '_service_upper', upper)
        # Use the relay's normal live entry. Remote polling uses the simulated clock.
        result = bridge.run({'action': 'next', 'wait': 1., 'after_id': None})
    else:
        first_result = next_step(brain, relay, 1., None, upper_io=upper)
        assert first_result == {'status': 'running', 'events': [progress]}
        assert clock.now == 0.
        result = next_step(brain, relay, 1., None, upper_io=upper)
    assert result['request']['request_id'] == second
    assert result['events'] == []
    assert calls == [(first, upper_task)] * 2
    assert reads.count(f'dialogue/{first}/request.json') == (1 if stream_progress else 2)


@pytest.mark.parametrize('choice', ['C02', 'outside_the_list'])
def test_map_stop_dialogue_only_offers_program_candidates(tmp_path, choice):
    import json

    source = LocalRun(tmp_path)
    model = DialogueModel(tmp_path)
    candidates = [{'candidate_id': 'C01', 'x_m': .5, 'y_m': 3.1, 'yaw_rad': .43},
                  {'candidate_id': 'C02', 'x_m': .8, 'y_m': 3.4, 'yaw_rad': .39}]
    task_context = {'user_requirements': '站稳后再伸左臂',
                    'next_step': {'action': '将左前臂伸到能挂袋的位置'}}
    requested = []

    def answer(_):
        request = next_step(source, tmp_path, 0, None)['request']
        assert request['stage'] == 'map-navigation'
        packet = json.loads(request['task'])
        assert packet['execute'] is True and packet['station_candidates'] == candidates
        assert packet['current_map_pose']['map_id'] == '3'
        assert packet['stage']['task_context'] == task_context
        request_id = request['request_id']
        requested.append(request_id)
        candidate = choice if len(requested) == 1 else 'C02'
        if len(requested) == 2:
            folder = model.root / request_id
            assert not (folder / 'accepted.json').is_file()
            assert '候选编号' in json.loads((folder / 'reply-error.json').read_bytes())['error']
        offer_reply(source, request_id, {'candidate_id': candidate, 'reason': 'Keep the handoff direction'})

    model.idle = answer
    args = ({'map_id': '3', 'map_pose': {'x': -3., 'y': -1.}}, {'target': '接袋', 'task_context': task_context},
            {'x_m': .614, 'y_m': 3.355}, candidates, tmp_path)
    assert model.choose_map_stop(*args)['candidate_id'] == 'C02'
    assert len(requested) == (1 if choice == 'C02' else 2) and len(set(requested)) == 1


def test_dialogue_replies_validate_identity_and_are_idempotent(tmp_path):
    source = LocalRun(tmp_path)
    model = DialogueModel(tmp_path)
    replies = []

    def deliver(_):
        waiting = next_step(source, tmp_path / "windows", 0., None)
        request_id = waiting["request"]["request_id"]
        assert waiting["status"] == "decision_required"
        with pytest.raises(ValueError, match="过期"):
            offer_reply(source, "0" * 32, {"action": "wrong request"})
        assert offer_reply(source, request_id, {"action": "wait"})["status"] == "submitted"
        assert offer_reply(source, request_id, {"action": "wait"})["status"] == "already_submitted"
        with pytest.raises(ValueError, match="不能覆盖"):
            offer_reply(source, request_id, {"action": "move_base"})
        assert next_step(source, tmp_path / "windows", 0., None)["status"] == "running"
        replies.append(request_id)

    model.idle = deliver
    record = {}
    prompt = SimpleNamespace(instructions="test", task="{}")
    assert model("decision", prompt, [], tmp_path, record) == '{"action": "wait"}'
    assert record["request_id"] == replies[0] and record["board_model_calls"] == 0
    assert (tmp_path / "dialogue" / replies[0] / "accepted.json").is_file()


def test_reply_with_inline_json_waits_for_the_next_observation_without_resending(tmp_path, monkeypatch, capsys):
    import json
    import t1_dialogue_relay
    import t1_dialogue_remote

    monkeypatch.setattr(t1_dialogue_remote, "ROOT", tmp_path)
    (tmp_path / "runs").mkdir()
    run = "20261119_124158_teaching_7326233e"
    request_id = "a" * 32
    following = {"status": "decision_required", "request": {"request_id": "b" * 32}}
    commands = []

    def relay(folder, run_id, command, entry):
        assert run_id == run
        commands.append(command)
        if command["action"] == "reply":
            return {"status": "submitted", "request_id": request_id}
        return following

    monkeypatch.setattr(t1_dialogue_relay, "relay_request", relay)
    assert t1_dialogue_remote.main(["reply", run, "--request-id", request_id, "--response-json",
                                    '{"action":"confirm_step","reason":"现场已确认"}', "--wait", "24"]) == 0
    assert commands == [
        {"action": "reply", "request_id": request_id, "response": {"action": "confirm_step", "reason": "现场已确认"}},
        {"action": "next", "after_id": request_id, "wait": 24.},
    ]
    result = json.loads(capsys.readouterr().out)
    assert result["status"] == "decision_required" and result["request"] == following["request"]
    assert result["submitted_reply"] == {"status": "submitted", "request_id": request_id}


def test_next_receives_workbench_ticket_before_reading_the_authorized_run(tmp_path, monkeypatch, capsys):
    import json
    import t1_dialogue_relay
    import t1_dialogue_remote
    from t1_codex_trigger import trigger
    from lumina.t1_dialogue_model import write_packet

    run = "20261119_124158_teaching_7326233e"
    folder = tmp_path / "runs" / f"dialogue_{run}"
    monkeypatch.setattr(t1_dialogue_remote, "ROOT", tmp_path)
    monkeypatch.setenv("CODEX_THREAD_ID", "target-chat")
    ticket = trigger(folder, run, "run", {"thread_id": "target-chat"},
                     sender=lambda *_: {"status": "submitted"})
    write_packet(folder / "request.json", {"execute": True})

    def relay(*args):
        receipt = json.loads((folder / "codex-trigger.json").read_bytes())
        assert receipt["received_thread_id"] == "target-chat"
        return {"status": "decision_required", "request": {"request_id": "b" * 32}}

    monkeypatch.setattr(t1_dialogue_relay, "relay_request", relay)
    assert t1_dialogue_remote.main(["next", run, "--ticket", ticket["ticket_id"]]) == 0
    result = json.loads(capsys.readouterr().out)
    assert result["execute"] is True and result["request"]["request_id"] == "b" * 32


def test_deployment_recovers_a_matching_partial_upload_and_rejects_other_contents():
    from io import BytesIO
    from stat import S_IFREG
    from t1_agent_remote import install_release_file

    class Sftp:
        def __init__(self):
            self.files = {"runtime.py": b"known prefix"}

        def lstat(self, name):
            if name not in self.files:
                raise FileNotFoundError(name)
            return SimpleNamespace(st_mode=S_IFREG, st_size=len(self.files[name]))

        def open(self, name, mode):
            return BytesIO(self.files[name])

        def putfo(self, source, name, *, file_size, confirm):
            assert file_size > 0 and confirm
            self.files[name] = source.read()

        def posix_rename(self, source, target):
            self.files[target] = self.files.pop(source)

        def remove(self, name):
            if name not in self.files:
                raise FileNotFoundError(name)
            del self.files[name]

    sftp = Sftp()
    expected = b"known prefix plus remaining bytes"
    install_release_file(sftp, "runtime.py", expected)
    assert sftp.files == {"runtime.py": expected}
    with pytest.raises(ValueError, match="内容不一致"):
        install_release_file(sftp, "runtime.py", b"different content")
    assert sftp.files == {"runtime.py": expected}


def test_optional_target_localization_uses_chat_for_visibility_and_box_list(tmp_path):
    from PIL import Image
    from lumina.grounding import GroundingAssistant

    image = tmp_path / "current-rgb.png"
    Image.new("RGB", (80, 60), "white").save(image)
    model = DialogueModel(tmp_path)
    stages = []

    def answer(_):
        packet = next_step(LocalRun(tmp_path), tmp_path, 0., None)["request"]
        stages.append(packet["stage"])
        objects = [{"label": "door", "found": True, "bbox_2d": [100, 100, 800, 900]}]
        reply = {"objects": objects} if packet["stage"] == "grounding-visibility" else [
            {"label": "door", "bbox_2d": [110, 120, 790, 890]}]
        offer_reply(LocalRun(tmp_path), packet["request_id"], reply)

    model.idle = answer
    result = GroundingAssistant(model, model)({}, image, tmp_path, targets=["door"])
    assert result["status"] == "ok" and stages == ["grounding-visibility", "grounding-boxes"]
    assert result["objects"][0]["source"] == "codex_dialogue"
    assert result["objects"][0]["bbox_2d"] == [110, 120, 790, 890]
    assert all(row["board_model_calls"] == 0 for row in result["model_calls"].values())


def test_workbench_finish_and_relearn_need_no_model_credentials(tmp_path, monkeypatch):
    from contextlib import nullcontext
    import json
    import t1_agent_remote as remote
    import t1_dialogue_relay as relay

    (tmp_path / "runs").mkdir()
    active = tmp_path / "data/teaching/active-board.json"
    active.parent.mkdir(parents=True)
    first = "20261118_190000_teaching_01234567"
    second = "20261118_190100_teaching_89abcdef"
    active.write_text(json.dumps({"session": first, "joint_sidecar": False}), encoding="utf-8")
    monkeypatch.setattr(remote, "ROOT", tmp_path)
    monkeypatch.setattr(remote, "ACTIVE", active)
    monkeypatch.setattr(remote, "secret", lambda: pytest.fail("workbench requested API credentials"))
    calls = []
    def board_call(argv, **kwargs):
        calls.append(argv)
        return {"status": "finalizing", "stopped_ns": 1}
    monkeypatch.setattr(remote, "TeachingConnection", lambda: nullcontext(SimpleNamespace(
        brain=SimpleNamespace(run=board_call))))
    launches = []
    def launch(folder, run_id, command, script):
        launches.append(command["launch"])
        return {"status": "launched"}
    monkeypatch.setattr(relay, "relay_request", launch)
    assert remote.finish_teaching("窗边", "录制说明", "")["status"] == "awaiting_codex"
    assert calls == [["capture-stop", first, "--background"]] and not active.exists()
    assert launches[0]["operation"] == "learn-session"
    assert remote.relearn_teaching("窗边", second)["status"] == "awaiting_codex"
    assert launches[1]["operation"] == "relearn"
    assert json.loads(active.with_name("pending-codex.json").read_bytes())["run_id"] == second

@pytest.mark.parametrize(("learning", "reference_name"), [
    (True, "001-F01.png"),
    (False, "001-reference-F01.png"),
    (False, "001-history-anchor-20.png"),
])
def test_unchanged_reference_images_reuse_one_verified_local_copy(tmp_path, learning, reference_name):
    import hashlib
    from t1_dialogue_remote import request_packet
    from lumina.t1_dialogue_model import json_bytes

    items = [b"teaching image", b"fresh frame", b"changed reference with same name"]
    requested = []

    def build(request_id, reference):
        prefix = f"dialogue/{request_id}/"
        names = [(reference_name, reference)]
        if not learning:
            names.append(("002-current-rgb.png", items[1]))
        files[prefix + "request.json"] = json_bytes({
            "request_id": request_id,
            "stage": "learning" if learning else "decision",
            "attachments": [{"name": name, "label": name[4:], "bytes": len(body),
                             "sha256": hashlib.sha256(body).hexdigest()} for name, body in names]})
        files.update({prefix + name: body for name, body in names})

    def get(path, limit):
        requested.append(path)
        return files[path]

    files = {}
    source = SimpleNamespace(get=get)
    first, second, third = ("a" * 32, "b" * 32, "c" * 32)
    build(first, items[0])
    build(second, items[0])
    build(third, items[2])
    frames = [request_packet(source, tmp_path, key) for key in (first, second, third)]
    assert frames[0]["attachments"][0]["path"] == frames[1]["attachments"][0]["path"]
    assert frames[1]["transfer"] == {"board_bytes_read": 0 if learning else len(items[1]), "reference_cache_hits": 1,
                                      "reference_bytes_saved": len(items[0])}
    assert f"dialogue/{second}/{reference_name}" not in requested
    assert frames[2]["attachments"][0]["path"] != frames[1]["attachments"][0]["path"]
    assert f"dialogue/{third}/{reference_name}" in requested
    assert sum(path.endswith("current-rgb.png") for path in requested) == (0 if learning else 3)


def test_loopback_relay_reuses_ssh_across_start_next_reply_and_stop(tmp_path, monkeypatch):
    from contextlib import contextmanager
    import json
    import threading
    import time

    import t1_dialogue_remote as remote
    from t1_dialogue_relay import call, serve

    made, used, closed, status_reads = [], [], [], []
    run_id = "20261118_170000_teaching_01234567"
    active = SimpleNamespace(value=True)
    transport = SimpleNamespace(is_active=lambda: active.value)
    client = SimpleNamespace(get_transport=lambda: transport)

    def board_call(argv, **kwargs):
        used.append((transport, argv[0]))
        return {"status": "launched"}

    @contextmanager
    def connect():
        made.append(True)
        active.value = True
        yield SimpleNamespace(client=client, base="/run", release="/release", run=board_call)
        closed.append(True)

    fake = LocalRun(tmp_path / "board")
    fake.path.mkdir()
    monkeypatch.setattr(remote.BoardRun, "get", lambda self, *args: fake.get(*args))
    monkeypatch.setattr(remote.BoardRun, "store", lambda self, *args, **options: fake.store(*args, **options))
    def status(source):
        status_reads.append(source.run_id)
        return fake.status()

    monkeypatch.setattr(remote.BoardRun, "status", status)
    monkeypatch.setattr(remote.BoardRun, "events", lambda self, folder, **options: [])
    monkeypatch.setattr(remote.BoardRun, "cancel", lambda self: fake.cancel())

    bridge = remote.LiveRunBridge(tmp_path, run_id, connect)
    thread = threading.Thread(target=serve, args=(tmp_path, bridge), kwargs={"watch_terminal": True}, daemon=True)
    thread.start()
    endpoint_path = tmp_path / ".relay.json"
    until = time.monotonic() + 3
    while not endpoint_path.is_file() and time.monotonic() < until:
        time.sleep(.01)
    endpoint = json.loads(endpoint_path.read_bytes())

    request_id = "a" * 32
    mailbox = fake.path / "dialogue"
    packet = mailbox / request_id
    packet.mkdir(parents=True)
    (mailbox / "pending.json").write_text(json.dumps({"request_id": request_id}), encoding="utf-8")
    (packet / "request.json").write_text(json.dumps({"request_id": request_id, "attachments": []}), encoding="utf-8")

    def client_call(action, **params):
        return call(endpoint, {"action": action, **params}, 3)

    launch = {"cue": "demo", "task_session": None, "execute": False, "run_id": run_id}
    assert client_call("start", launch=launch)["ssh_sessions_opened"] == 1
    assert client_call("next", wait=0, after_id=None)["status"] == "decision_required"
    assert status_reads == [run_id]
    assert client_call("reply", request_id=request_id, response={"action": "wait"})["ssh_sessions_opened"] == 1
    assert client_call("stop")["status"] == "cancel_requested"
    assert len(made) == 1 and used == [(transport, "run")]

    # Simulate a transport failure. Follow the same run without launching it twice.
    active.value = False
    (fake.path / "result.json").write_text('{"status":"cancelled","stop_confirmed":true}', encoding="utf-8")
    terminal = tmp_path / "terminal.json"
    until = time.monotonic() + 3
    while not terminal.is_file() and time.monotonic() < until:
        time.sleep(.01)
    result = json.loads(terminal.read_bytes())
    assert result["stop_confirmed"] and result["ssh_sessions_opened"] == 2
    assert used == [(transport, "run")]
    thread.join(3.)
    assert not thread.is_alive() and len(closed) == 2


def test_brain_transfer_error_preserves_the_same_motion_session(tmp_path, monkeypatch):
    from contextlib import contextmanager
    from types import SimpleNamespace
    from t1_dialogue_remote import LiveRunBridge

    opened, closed, upper_closed = [], [], []

    @contextmanager
    def connect():
        connection_id = len(opened)
        opened.append(connection_id)
        transport = SimpleNamespace(is_active=lambda: True)
        client = SimpleNamespace(get_transport=lambda: transport)
        yield SimpleNamespace(client=client, base='/agent')
        closed.append(connection_id)

    bridge = LiveRunBridge(tmp_path, '20261122_181213_teaching_03693147', connect)
    first = bridge._board()
    upper = SimpleNamespace(close=lambda: upper_closed.append(True))
    bridge.upper = upper

    def transfer(*_):
        raise EOFError('brain SFTP closed')

    monkeypatch.setattr(bridge, '_perform', transfer)
    try:
        with pytest.raises(RuntimeError, match='可用同一运行编号续接'):
            bridge.run({'action': 'next', 'wait': 0})
        assert bridge.upper is upper and not upper_closed and not closed
        recovered = bridge._board()
        assert recovered.run_id == first.run_id and recovered is not first
        assert bridge.upper is upper and opened == [0, 1]
    finally:
        bridge.close()
    assert sorted(closed) == [0, 1] and upper_closed == [True]


@pytest.mark.parametrize("selected_source_matches", [True, False])
def test_cli_relearn_terminal_updates_only_the_replaced_workbench_selection(tmp_path, monkeypatch, selected_source_matches):
    import t1_dialogue_remote as remote
    from lumina.t1_dialogue_model import write_packet
    from t1_workbench_status import read

    old = "20261120_195002_teaching_70a38465"
    run = "20261120_202300_teaching_74febeab"
    original = "20261120_171406_teaching_8e713dce"
    old_source = original if selected_source_matches else "20261120_180000_teaching_01234567"
    restore = tmp_path / "data" / "teaching" / "workbench-restore.json"
    last_view = restore.with_name("workbench-last-run.json")
    old_folder = tmp_path / "runs" / f"board_{old}"
    dialogue = tmp_path / "runs" / f"dialogue_{run}"
    fake_board = tmp_path / "board"
    for folder in (restore.parent, old_folder, dialogue, fake_board):
        folder.mkdir(parents=True)
    write_packet(restore, {"task_session": old, "listen": False})
    write_packet(last_view, {"run_id": old, "operation": "finish"})
    write_packet(old_folder / "result.json", {"version": 1, "source_session_id": old_source})
    write_packet(old_folder / "learning-source.json", {"cue": "取外卖"})
    write_packet(dialogue / "request.json", {"run_id": run, "operation": "relearn", "cue": "取外卖",
                                             "source_session_id": original, "discard_version": 1})
    write_packet(fake_board / "result.json", {"status": "learned", "version": 2, "discarded_version": 1,
                                                "source_session_id": original})
    (fake_board / "task.zip").write_bytes(b"board package")
    monkeypatch.setattr(remote, "ROOT", tmp_path)
    bridge = remote.LiveRunBridge(dialogue, run)
    monkeypatch.setattr(bridge, "_board", lambda: LocalRun(fake_board))

    result = bridge.run({"action": "next", "wait": 0, "after_id": None})

    assert result["status"] == "learned"
    assert read(dialogue / "terminal.json")["version"] == 2
    assert (tmp_path / "runs" / f"board_{run}" / "task.zip").read_bytes() == b"board package"
    assert read(restore)["task_session"] == (run if selected_source_matches else old)
    assert read(restore)["listen"] is False
    assert read(last_view)["run_id"] == (run if selected_source_matches else old)



def test_motion_board_stop_does_not_replace_unconfirmed_brain_stop(tmp_path):
    from t1_dialogue_remote import LiveRunBridge

    bridge = LiveRunBridge(tmp_path, "20261120_224714_teaching_d28e1571")
    receipt = {"status": "cancelled", "stop_confirmed": False}
    bridge._board = lambda: SimpleNamespace(status=lambda: receipt.copy())
    bridge.upper = SimpleNamespace(stop=lambda: {"status": "cancelled", "stop_confirmed": True, "stopped_ns": 22})
    final = bridge.run({"action": "status"})
    assert final["status"] == "cancelled" and not final["stop_confirmed"]
    assert final["upper_stop"]["stop_confirmed"] and final["upper_stop"]["stopped_ns"] == 22


def test_closed_upper_channel_reads_the_saved_stop_without_resending(tmp_path):
    from t1_dialogue_remote import LiveRunBridge, TaskUpperSession

    rid = '20261120_224714_teaching_d28e1571'
    state = {'run_id': rid, 'status': 'cancelled', 'feedback': {'upper_hold': {'holding': False}},
             'last_action': {'stop_confirmed': True, 'stopped_ns': 22,
                             'upper_release': {'released': True, 'mode': 'BIPED_LOCOMOTION_WBC'}}}
    commands = []

    def broken(command):
        commands.append(command['action'])
        raise OSError('Socket is closed')

    bridge = LiveRunBridge(tmp_path, rid)
    bridge._board = lambda: SimpleNamespace(status=lambda: {'status': 'cancelled', 'stop_confirmed': False,
                                                          'brain_stop_confirmed': True})
    bridge.upper = TaskUpperSession(SimpleNamespace(request=broken, terminal_snapshot=lambda: state, close=lambda: None))
    final = bridge.run({'action': 'status'})
    assert final['stop_confirmed'] and final['upper_release']['released']
    assert commands == ['status']
