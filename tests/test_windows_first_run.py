"""Exercise maintained Windows entry points without retained runs or credentials."""
import json
from types import SimpleNamespace

import pytest

import t1_agent_remote
import t1_codex_trigger
import t1_control
import t1_dialogue_relay
import teach_t1_board


RUN = '20261127_012300_teaching_abcd1234'


@pytest.mark.parametrize('entry', ['validate-button', 'control', 'learn', 'run', 'stop'])
def test_first_request_creates_run_directory(tmp_path, monkeypatch, entry):
    root = tmp_path / '新设备 Lumina'
    root.mkdir()
    assert not (root / 'runs').exists()
    folder = root / 'runs' / f'dialogue_{RUN}'
    monkeypatch.setattr(teach_t1_board, 'ROOT', root)
    monkeypatch.setattr(teach_t1_board, 'new_session_id', lambda: RUN)
    monkeypatch.setattr(t1_control, 'ROOT', root)
    monkeypatch.setattr(t1_control, 'new_session_id', lambda: RUN)
    monkeypatch.setattr(t1_agent_remote, 'ROOT', root)
    monkeypatch.setattr(t1_agent_remote, 'ACTIVE', root / 'data/teaching/active.json')
    calls = []

    def relay(destination, run_id, packet, _entry):
        assert destination == folder and run_id == RUN and folder.is_dir()
        calls.append(packet['action'])
        return {'status': 'launched' if packet['action'] == 'start' else 'cancel_requested'}

    monkeypatch.setattr(t1_dialogue_relay, 'relay_request', relay)
    if entry == 'validate-button':
        panel = SimpleNamespace(launch=lambda *_args, **_kwargs: calls.append('verify'))
        teach_t1_board.BoardWorkbench.verify_trigger(panel)
        assert json.loads((folder / 'request.json').read_bytes())['execute'] is False
    elif entry == 'control':
        assert t1_control.prepare('本机回执', 'simulation')['run_id'] == RUN
        assert json.loads((folder / 'request.json').read_bytes())['mode'] == 'simulation'
        calls.append('prepare')
    elif entry == 'learn':
        assert t1_agent_remote.relearn_teaching('复测', RUN)['status'] == 'awaiting_codex'
    elif entry == 'run':
        assert t1_agent_remote.run_teaching('复测', RUN)['status'] == 'awaiting_codex'
    else:
        assert t1_agent_remote.cancel_teaching(RUN)['status'] == 'cancel_requested'
    assert len(calls) == 1


def test_ticket_points_to_the_copy_and_python_that_opened_the_workbench(tmp_path, monkeypatch):
    project = tmp_path / "学弟的项目 O'Neil"
    executable = tmp_path / 'Python 环境/Scripts/python.exe'
    monkeypatch.setattr(t1_codex_trigger, 'ROOT', project)
    monkeypatch.setattr(t1_codex_trigger.sys, 'executable', str(executable))
    prompt = []
    result = t1_codex_trigger.trigger(
        tmp_path / 'ticket', RUN, 'trigger', {'thread_id': 'current'}, verification=True,
        sender=lambda _, text, __: (prompt.append(text) or {'status': 'submitted'}),
    )
    assert result['status'] == 'submitted'
    assert executable.as_posix() in prompt[0]
    assert project.as_posix().replace("'", "''") + '/tools/t1_codex_trigger.py' in prompt[0]
    assert '& ' in prompt[0]


def test_readonly_plan_can_report_first_setup_without_a_historical_zip(tmp_path, monkeypatch, capsys):
    import ssh_readonly
    from build_readonly_bundle import FILES

    for name in FILES:
        source = tmp_path / name
        source.parent.mkdir(parents=True, exist_ok=True)
        source.write_bytes((ssh_readonly.ROOT / name).read_bytes())
    delivery = tmp_path / 'configs/readonly_delivery.json'
    delivery.write_text(json.dumps({'package': 'runs/missing-fixture.zip', 'sha256': '0' * 64}))
    monkeypatch.setattr(ssh_readonly, 'ROOT', tmp_path)
    monkeypatch.setattr(ssh_readonly, 'DEFAULT_DELIVERY', delivery)
    monkeypatch.setattr(ssh_readonly, 'DEFAULT_STORE', tmp_path / 'absent.json')
    monkeypatch.setattr(ssh_readonly, 'connect_target', lambda *a: pytest.fail('plan attempted an SSH connection'))
    monkeypatch.setattr(ssh_readonly.sys, 'argv', ['ssh_readonly.py', 'plan', '--board', 'brain'])
    assert ssh_readonly.main() == 0
    result = json.loads(capsys.readouterr().out)
    assert not result['connected'] and not result['ready_to_connect']
    assert result['source_files'] == 9 and result['bundle_source'] == 'workspace_sources'
    assert 'local_ssh_configuration_missing' in result['target']['blockers']
