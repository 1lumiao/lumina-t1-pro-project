import json
from pathlib import Path
from tempfile import TemporaryDirectory

import pytest

from lumina.t1_chat_control import restore_origin, run_chat_command


def test_origin_preserves_actual_pose_and_rejects_reboot_or_missing_tf():
    observation = {'boot_id': 'boot-a', 'navigation_origin': {'frame': 'map',
        'translation': {'x': 1., 'y': 2., 'z': 0.}, 'rotation': {'x': 0., 'y': 0., 'z': 0., 'w': 1.}}}
    origin = restore_origin(observation, 'boot-a')
    assert origin.translation.x == 1. and origin.rotation.w == 1.
    with pytest.raises(ValueError, match='上次启动'):
        restore_origin(observation, 'boot-b')
    observation['navigation_origin'] = None
    with pytest.raises(ValueError, match='原厂导航位姿'):
        restore_origin(observation, 'boot-a')


def test_retry_returns_existing_receipt_and_never_dispatches_or_imports_ros():
    with TemporaryDirectory(prefix='lumina-chat-') as directory:
        workspace = Path(directory)
        ident = '20261112_150000_teaching_abcdef12'
        run = workspace / 'runs' / ident
        run.mkdir(parents=True)
        request = {'source_id': '20261112_145900_teaching_abcdef11',
            'parameters': {'forward_m': 0., 'left_m': 0., 'yaw_rad': -.5},
            'reason': 'Turn toward passage', 'decision_source': 'codex_chat', 'model_calls': 0}
        (run / 'chat-request.json').write_text(json.dumps(request), encoding='utf-8')
        result = run_chat_command(workspace, ident, None, source_id=request['source_id'],
                                  parameters=request['parameters'], reason=request['reason'])
        assert result['motion_not_resent'] and result['status'] == 'running_or_outcome_unknown'
        (run / 'result.json').write_text('{"status":"controller_finished","model_calls":0}', encoding='utf-8')
        assert run_chat_command(workspace, ident, None, source_id=request['source_id'],
            parameters=request['parameters'], reason=request['reason'])['status'] == 'controller_finished'
        with pytest.raises(ValueError, match='不能覆盖'):
            run_chat_command(workspace, ident, None, source_id=request['source_id'],
                             parameters={**request['parameters'], 'forward_m': 1.}, reason=request['reason'])


def test_nonfinite_movement_rejected_before_workspace_or_ros():
    with TemporaryDirectory(prefix='lumina-chat-') as directory:
        workspace = Path(directory)
        with pytest.raises(ValueError, match='有限'):
            run_chat_command(workspace, '20261112_150000_teaching_abcdef12', None,
                source_id='20261112_145900_teaching_abcdef11', reason='Bad input',
                parameters={'forward_m': float('nan'), 'left_m': 0., 'yaw_rad': 0.})
        assert not (workspace / 'runs').exists()


@pytest.mark.parametrize(('connection_error', 'expected_status'), [
    (ConnectionRefusedError, 'interrupted'),
    (TimeoutError, 'feedback_lost'),
])
def test_stop_preserves_intent_when_startup_relay_is_unreachable(tmp_path, monkeypatch, connection_error,
                                                                 expected_status):
    import time

    import t1_control as control

    (tmp_path / 'runs').mkdir()
    monkeypatch.setattr(control, 'ROOT', tmp_path)
    run_id = control.prepare_live('播报测试')['run_id']
    folder = control.folder_for(run_id)
    control.write_packet(folder / 'control-claimed.json', {'board': 'brain'})
    control.write_packet(folder / 'control-progress.json', {
        'run_id': run_id, 'status': 'connecting', 'received_ns': time.time_ns() - 61_000_000_000,
    })
    control.write_packet(folder / '.relay.json', {'port': 1, 'token': 'fixture'})

    calls = []

    def unreachable(endpoint, command, timeout):
        calls.append(command)
        raise connection_error('local relay did not respond')

    monkeypatch.setattr(control, 'call', unreachable)
    monkeypatch.setattr(control, 'relay_request', lambda *_: pytest.fail('relaunched the claimed session'))
    stop = {'action': 'stop', 'id': 'a' * 32}
    receipt = control.control_request(run_id, stop)

    assert receipt['status'] == expected_status
    assert receipt['cancel_requested'] is True
    assert receipt['last_action']['stop_confirmed'] is False
    assert control.read(folder / 'control-startup-stop.json') == stop
    if expected_status == 'interrupted':
        assert control.run_status(folder) == receipt
        assert control.control_request(run_id, stop) == receipt
    else:
        assert not (folder / 'terminal.json').exists()
        assert control.run_status(folder)['cancel_requested'] is True
    assert calls == [stop]
