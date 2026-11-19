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
