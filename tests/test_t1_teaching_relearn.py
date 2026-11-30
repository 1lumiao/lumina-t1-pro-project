"""An explicitly selected demonstration takes priority over the latest same-cue recording."""
import json
import sys
import threading
import time
from types import SimpleNamespace

import pytest
from learning_fixtures import learning_response as covered_reply

from lumina import t1_dialogue_model
from lumina.t1_teaching_evidence import extract_recording
from lumina.teaching_memory import recall_memory, save_memory
from lumina.teaching_session import new_run, write_json
from test_t1_teaching_workflow import record_fixture
import t1_agent
import t1_agent_remote
import teach_t1_board
from t1_dialogue_remote import LiveRunBridge


def learning_response(plan, prompt):
    for step in plan['steps']:
        step['evidence'] = ['F01', 'F02']
        step['evidence_checks'] = [{
            'model': 'visual-reference', 'facts': {'fixture_result_visible': True},
            'settings': {'region': [.1, .1, .9, .9], 'positive': ['F02'], 'negative': ['F01']},
        }]
    plan['pyrua_program'] = {'schema_version': 1, 'cells': [
        'robo.verify_evidence()' for _ in plan['steps']]}
    return covered_reply(plan, prompt)


def test_discard_removes_only_the_unlearned_capture_after_stopping(tmp_path, monkeypatch):
    from lumina import t1_teaching_capture as capture

    recording = capture.session_path(tmp_path, '20261120_215152_teaching_247cf68f')
    recording.mkdir(parents=True)
    (recording / 'timeline.jsonl').write_bytes(b'sample')
    another = capture.session_path(tmp_path, '20261120_215200_teaching_247cf68f')
    another.mkdir()
    (another / 'task.zip').write_bytes(b'saved task')
    monkeypatch.setitem(sys.modules, 'fcntl', SimpleNamespace(LOCK_EX=1, LOCK_NB=2, flock=lambda *_: None))

    def stop(path, **_):
        assert path == recording and (path / 'discard').is_file()
        return {'status': 'discarded'}

    monkeypatch.setattr(capture, 'stop_capture', stop)
    assert capture.discard_capture(recording)['status'] == 'discarded'
    assert not recording.exists()
    with pytest.raises(ValueError, match='已学习'):
        capture.discard_capture(another)
    assert (another / 'task.zip').read_bytes() == b'saved task'


def test_failed_connection_before_start_leaves_no_active_capture_marker(tmp_path, monkeypatch):
    class Offline:
        def __enter__(self):
            raise OSError('connection refused')

        def __exit__(self, *_):
            pass

    active = tmp_path / 'data' / 'active-board.json'
    monkeypatch.setattr(t1_agent_remote, 'ACTIVE', active)
    monkeypatch.setattr(t1_agent_remote, 'TeachingConnection', Offline)
    with pytest.raises(OSError, match='connection refused'):
        t1_agent_remote.start_teaching('20261120_215152_teaching_247cf68f')
    assert not active.exists()


def test_workbench_relearn_carries_the_original_source_to_board(tmp_path, monkeypatch):
    source = "20261119_190000_teaching_12345678"
    run_id = "20261119_190100_teaching_12345679"
    active = tmp_path / "active-board.json"
    (tmp_path / "runs").mkdir()
    monkeypatch.setattr(t1_agent_remote, "ROOT", tmp_path)
    monkeypatch.setattr(t1_agent_remote, "ACTIVE", active)
    board_commands = []

    def send(argv, **kwargs):
        board_commands.append(argv)
        return {"status": "launched"}

    def relay(folder, run, command, script):
        bridge = LiveRunBridge(folder, run)
        return bridge._start(SimpleNamespace(brain=SimpleNamespace(run=send)), command["launch"])

    monkeypatch.setattr("t1_dialogue_relay.relay_request", relay)
    receipt = t1_agent_remote.relearn_teaching("inspect", run_id, source_session_id=source,
                                               notes="Choose by task role", discard_version=1)
    assert receipt["status"] == "awaiting_codex"
    assert board_commands == [["relearn", "inspect", "--run-id", run_id, "--detach",
                               "--source-session-id", source, "--notes", "Choose by task role",
                               "--discard-version", "1"]]


def test_workbench_relearn_can_open_the_unsaved_original_recording(tmp_path, monkeypatch):
    source = "20261119_190000_teaching_12345678"
    run_id = "20261119_190100_teaching_12345679"
    active = tmp_path / "active-board.json"
    monkeypatch.setattr(t1_agent_remote, 'ROOT', tmp_path)
    monkeypatch.setattr(t1_agent_remote, 'ACTIVE', active)
    monkeypatch.setattr(teach_t1_board, 'ROOT', tmp_path)
    monkeypatch.setattr(teach_t1_board, 'LEARNING_RETRY', active.with_name('workbench-learning-retry.json'))
    monkeypatch.setattr(teach_t1_board, 'new_session_id', lambda: run_id)
    write_json(teach_t1_board.LEARNING_RETRY, {'run_id': source, 'source_session_id': source})
    folder = tmp_path / 'runs' / f'dialogue_{source}'
    folder.mkdir(parents=True)
    write_json(folder / 'request.json', {'run_id': source, 'operation': 'learn-session', 'cue': 'inspect',
                                        'notes': '原提示', 'external': '录像.mp4'})
    write_json(folder / 'terminal.json', {'status': 'blocked', 'proposal_preserved': True})
    commands = []
    monkeypatch.setattr(t1_agent_remote, '_start_learning_dialogue', commands.append)
    workbench = teach_t1_board.BoardWorkbench.__new__(teach_t1_board.BoardWorkbench)
    workbench.restored = None
    workbench.status = SimpleNamespace(set=lambda _: None)
    workbench.need_cue = lambda: 'inspect'
    workbench.cue = SimpleNamespace(get=lambda: 'inspect', set=lambda _: None)
    workbench.notes = SimpleNamespace(get=lambda: '补充同一次示教的说明')
    workbench.launch = lambda _job, callback, **_: callback()
    workbench.relearn()

    assert commands == [{'operation': 'learn-session', 'cue': 'inspect', 'run_id': run_id,
                         'source_session_id': source, 'notes': '补充同一次示教的说明',
                         'external': '录像.mp4', 'retry_of': source}]


def test_board_relearn_uses_selected_capture_and_rejects_unrelated_cue(tmp_path, monkeypatch, capsys):
    sources = [new_run(tmp_path / "runs"), new_run(tmp_path / "runs")]
    memory = tmp_path / "data" / "teaching" / "memory.sqlite3"
    for index, source in enumerate(sources):
        record_fixture(source)
        capture = source / "capture-status.json"
        write_json(capture, {**json.loads(capture.read_bytes()), "status": "captured"})
        write_json(source / "teaching-cue.json", {"cue": "inspect"})
        extract_recording(source, f"notes for source {index}")
        draft = {"session_id": source.name, "task": {"goal": f"goal for source {index}"}}
        write_json(source / "proposal.json", draft)
        save_memory(memory, "inspect", draft)

    monkeypatch.setitem(sys.modules, "fcntl", SimpleNamespace(LOCK_EX=1, LOCK_NB=2, flock=lambda *_: None))
    prompts = []

    def reply(stage, prompt, images, run, record):
        prompts.append(json.loads(prompt.task))
        return learning_response({"title": "Inspect selected", "goal": "Inspect", "uncertainties": [],
                           "steps": [{"kind": "interaction", "action": "Inspect", "target": "Scene",
                                      "success_condition": "Visible", "vln_instruction": "", "evidence": ["F01"],
                                      "arrival_heading": None, "capability_id": None,
                                      "stage": {"entry_condition": "Start", "entry_evidence": ["F01"],
                                                "exit_evidence": ["F01"], "execution_instruction": "Observe"}}]}, prompt)

    monkeypatch.setattr(t1_dialogue_model, "DialogueModel", lambda _: reply)
    base = ["t1_agent.py", "--workdir", str(tmp_path), "relearn"]
    blocked = "20261119_190200_teaching_12345678"
    monkeypatch.setattr(sys, "argv", [*base, "other", "--run-id", blocked,
                                     "--source-session-id", sources[0].name])
    assert t1_agent.main() == 1
    assert json.loads(capsys.readouterr().out)["status"] == "blocked"
    assert prompts == []

    selected = "20261119_190300_teaching_12345678"
    monkeypatch.setattr(sys, "argv", [*base, "INSPECT", "--run-id", selected,
                                     "--source-session-id", sources[0].name])
    assert t1_agent.main() == 0
    result = json.loads(capsys.readouterr().out)
    assert result["source_session_id"] == sources[0].name
    assert result["version"] == 3
    assert prompts[0]["cue"] == "INSPECT"
    assert '维持' in prompts[0]['project_learning_lessons']['observation_recovery']
    assert prompts[0]["notes"] == "notes for source 0"
    assert prompts[0]["reference_goal"] == "goal for source 0"
    assert recall_memory(memory, "inspect")[1]["source_session_id"] == sources[0].name


def test_retry_uses_saved_first_learning_inputs_and_preserves_terminal(tmp_path, monkeypatch):
    failed = "20261119_190000_teaching_12345678"
    retry = "20261119_190100_teaching_12345679"
    old = tmp_path / "runs" / f"dialogue_{failed}"
    old.mkdir(parents=True)
    request = {"run_id": failed, "operation": "learn-session", "cue": "inspect", "notes": "keep notes",
               "external": "/board/incoming/keep.video"}
    write_json(old / "request.json", request)
    write_json(old / "terminal.json", {"status": "learned"})
    active = tmp_path / "active-board.json"
    monkeypatch.setattr(t1_agent_remote, "ROOT", tmp_path)
    monkeypatch.setattr(t1_agent_remote, "ACTIVE", active)
    board_commands = []

    def send(argv, **kwargs):
        board_commands.append(argv)
        return {"status": "launched"}

    def relay(folder, run, command, script):
        bridge = LiveRunBridge(folder, run)
        return bridge._start(SimpleNamespace(brain=SimpleNamespace(run=send)), command["launch"])

    monkeypatch.setattr("t1_dialogue_relay.relay_request", relay)
    with pytest.raises(ValueError):
        t1_agent_remote.retry_teaching(failed, retry)
    assert not board_commands
    write_json(old / "terminal.json", {"status": "blocked", "error": "model failed"})
    original = {path.name: path.read_bytes() for path in old.iterdir()}
    receipt = t1_agent_remote.retry_teaching(failed, retry)
    assert receipt["status"] == "awaiting_codex" and receipt["run_id"] == retry
    assert board_commands == [["learn-session", failed, "--cue", "inspect", "--notes", "keep notes", "--detach",
                               "--run-id", retry, "--external", "/board/incoming/keep.video"]]
    assert {path.name: path.read_bytes() for path in old.iterdir()} == original
    assert json.loads(active.with_name("pending-codex.json").read_bytes())["run_id"] == retry


@pytest.mark.parametrize("capture_receipt", (
    {"status": "captured"}, {"status": "finalizing", "replay_status": "encoding"},
    {"status": "blocked", "replay_status": "failed", "error": "encoding failed"},
))
def test_board_retry_learns_into_new_folder_and_can_relearn_again(tmp_path, monkeypatch, capsys, capture_receipt):
    source = new_run(tmp_path / "runs")
    record_fixture(source)
    capture = source / "capture-status.json"
    write_json(capture, {**json.loads(capture.read_bytes()), **capture_receipt, "updated_ns": time.time_ns()})
    write_json(source / "result.json", {"status": "blocked", "error": "extraction failed"})
    original = {path.name: path.read_bytes() for path in source.iterdir() if path.is_file()}
    monkeypatch.setitem(sys.modules, "fcntl", SimpleNamespace(LOCK_EX=1, LOCK_NB=2, flock=lambda *_: None))
    prompts = []

    def reply(stage, prompt, images, run, record):
        prompts.append(json.loads(prompt.task))
        return learning_response({"title": "Inspect", "goal": "Verified goal", "uncertainties": [],
                           "steps": [{"kind": "interaction", "action": "Inspect", "target": "Scene",
                                      "success_condition": "Visible", "vln_instruction": "", "evidence": ["F01"],
                                      "arrival_heading": None, "capability_id": None,
                                      "stage": {"entry_condition": "Start", "entry_evidence": ["F01"],
                                                "exit_evidence": ["F01"], "execution_instruction": "Observe"}}]}, prompt)

    monkeypatch.setattr(t1_dialogue_model, "DialogueModel", lambda _: reply)
    base = ["t1_agent.py", "--workdir", str(tmp_path)]
    retry = "20261119_190100_teaching_12345678"
    monkeypatch.setattr(sys, "argv", [*base, "learn-session", source.name, "--cue", "inspect",
                                     "--notes", "saved notes", "--run-id", retry])
    assert t1_agent.main() == 0
    result = json.loads(capsys.readouterr().out)
    assert result["status"] == "learned" and result["source_session_id"] == source.name
    assert result["version"] == 1
    assert prompts[0]["cue"] == "inspect"
    assert prompts[0]["notes"] == "saved notes"
    assert {path.name: path.read_bytes() for path in source.iterdir() if path.is_file()} == original
    assert (tmp_path / "runs" / retry / "task.zip").is_file()

    relearn = "20261119_190200_teaching_12345678"
    monkeypatch.setattr(sys, "argv", [*base, "relearn", "inspect", "--run-id", relearn,
                                     "--source-session-id", source.name])
    assert t1_agent.main() == 0
    result = json.loads(capsys.readouterr().out)
    assert result["status"] == "learned" and result["source_session_id"] == source.name
    assert result["version"] == 2
    assert prompts[1]["reference_goal"] == "Verified goal" and prompts[1]["notes"] == "saved notes"
    assert {path.name: path.read_bytes() for path in source.iterdir() if path.is_file()} == original


def test_clean_relearn_removes_only_selected_version_before_model_and_keeps_recording(tmp_path, monkeypatch, capsys):
    source = new_run(tmp_path / "runs")
    record_fixture(source)
    capture = source / "capture-status.json"
    write_json(capture, {**json.loads(capture.read_bytes()), "status": "captured"})
    original = {path.name: path.read_bytes() for path in source.iterdir() if path.is_file()}
    memory = tmp_path / "data" / "teaching" / "memory.sqlite3"
    old_run = "20261119_190200_teaching_12345678"
    new_run_id = "20261119_190300_teaching_12345678"
    old_folder = tmp_path / "runs" / old_run
    base = ["t1_agent.py", "--workdir", str(tmp_path)]

    def reply(stage, prompt, images, run, record):
        task = json.loads(prompt.task)
        if run.name == new_run_id:
            assert task["cue"] == "取外卖"
            assert task["notes"] == "Look for the person offering the bag"
            assert "reference_goal" not in task
            with pytest.raises(ValueError):
                recall_memory(memory, "取外卖")
            with pytest.raises(ValueError):
                t1_agent.select_run_task(tmp_path, memory, "取外卖", old_run)
        return learning_response({"title": "Pickup", "goal": "Confirm the handoff", "uncertainties": [],
                           "steps": [{"kind": "interaction", "action": "Observe", "target": "Handoff",
                                      "success_condition": "Bag is handed over", "vln_instruction": "",
                                      "evidence": ["F01"], "arrival_heading": None, "capability_id": None,
                                      "stage": {"entry_condition": "Wait", "entry_evidence": ["F01"],
                                                "exit_evidence": ["F01"], "execution_instruction": "Observe"}}]}, prompt)

    monkeypatch.setitem(sys.modules, "fcntl", SimpleNamespace(LOCK_EX=1, LOCK_NB=2, flock=lambda *_: None))
    monkeypatch.setattr(t1_dialogue_model, "DialogueModel", lambda _: reply)
    monkeypatch.setattr(sys, "argv", [*base, "learn-session", source.name, "--cue", "取外卖",
                                     "--notes", "Old intent", "--run-id", old_run])
    assert t1_agent.main() == 0
    assert json.loads(capsys.readouterr().out)["version"] == 1
    assert (old_folder / "task.zip").is_file()
    save_memory(memory, "other", {"session_id": source.name, "task": {}})

    monkeypatch.setattr(sys, "argv", [*base, "relearn", "取外卖", "--run-id", new_run_id,
                                     "--source-session-id", source.name, "--discard-version", "1",
                                     "--notes", "Look for the person offering the bag"])
    assert t1_agent.main() == 0
    result = json.loads(capsys.readouterr().out)
    assert result["discarded_version"] == 1
    assert result["version"] == 2 and result["source_session_id"] == source.name
    assert recall_memory(memory, "取外卖")[1]["session_id"] == new_run_id
    assert recall_memory(memory, "other")[0] == 1
    assert t1_agent.select_run_task(tmp_path, memory, "取外卖", old_run)[0].parent.name == new_run_id
    assert {path.name: path.read_bytes() for path in source.iterdir() if path.is_file()} == original


def test_discard_rejection_leaves_the_motion_board_recording_untouched():
    brain = SimpleNamespace(run=lambda *args, **kw: {"status": "blocked", "error": "learning in progress"})
    connection = SimpleNamespace(brain=brain, motion_board=lambda: pytest.fail("do not discard joint capture"))
    receipt = {"session": "20261120_215152_teaching_247cf68f", "joint_sidecar": True}
    result, motion, joint = t1_agent_remote.stop_teaching_boards(connection, receipt, discard=True)
    assert result["status"] == "blocked"
    assert motion is joint is None


def test_sidecar_stop_waits_for_brain_marker_but_not_for_brain_finalizing():
    connected, sidecar_stopped = threading.Event(), threading.Event()
    calls = []

    def brain_call(command, *, on_event, **kwargs):
        assert connected.wait(2)
        assert not calls
        calls.append("brain_marker")
        on_event({"event": "capture_stop_requested", "stopped_ns": 100})
        assert sidecar_stopped.wait(2)
        calls.append("brain_finalizing")
        return {"status": "finalizing", "stopped_ns": 100}

    def motion_call(command, **kwargs):
        calls.append("sidecar_stop")
        sidecar_stopped.set()
        return {"status": "captured"}

    def motion_connect():
        connected.set()
        return SimpleNamespace(run=motion_call)

    connection = SimpleNamespace(brain=SimpleNamespace(run=brain_call), motion_board=motion_connect)
    result, _, joint = t1_agent_remote.stop_teaching_boards(
        connection, {"session": "20261120_215152_teaching_247cf68f", "joint_sidecar": True})
    assert result["status"] == "finalizing" and joint["status"] == "captured"
    assert calls == ["brain_marker", "sidecar_stop", "brain_finalizing"]
