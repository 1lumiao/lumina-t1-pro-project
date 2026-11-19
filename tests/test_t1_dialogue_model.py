"""Guard the one-response-per-observation dialogue contract."""
from types import SimpleNamespace

import pytest

from lumina.t1_dialogue_model import DialogueModel
from t1_dialogue_remote import LocalRun, offer_reply, next_step, pending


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
        return {"status": "captured"}
    monkeypatch.setattr(remote, "TeachingConnection", lambda: nullcontext(SimpleNamespace(
        brain=SimpleNamespace(run=board_call))))
    launches = []
    def launch(folder, run_id, command, script):
        launches.append(command["launch"])
        return {"status": "launched"}
    monkeypatch.setattr(relay, "relay_request", launch)
    assert remote.finish_teaching("窗边", "录制说明", "")["status"] == "awaiting_codex"
    assert calls == [["capture-stop", first]] and not active.exists()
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
    monkeypatch.setattr(remote.BoardRun, "store", lambda self, *args: fake.store(*args))
    def status(source):
        status_reads.append(source.run_id)
        return fake.status()

    monkeypatch.setattr(remote.BoardRun, "status", status)
    monkeypatch.setattr(remote.BoardRun, "events", lambda self, folder: [])
    monkeypatch.setattr(remote.BoardRun, "cancel", lambda self: fake.cancel())

    bridge = remote.LiveRunBridge(tmp_path, run_id, connect)
    thread = threading.Thread(target=serve, args=(tmp_path, bridge), daemon=True)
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
    result = client_call("next", wait=0, after_id=request_id)
    assert result["stop_confirmed"] and result["ssh_sessions_opened"] == 2
    assert used == [(transport, "run")]
    thread.join(3.)
    assert not thread.is_alive() and len(closed) == 2
