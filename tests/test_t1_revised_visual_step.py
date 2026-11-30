import json

import pytest

from lumina import t1_visual_runtime
from test_t1_teaching_program_replay import RUN, test_archived_task_through_normal_workbench_entry as replay


@pytest.mark.parametrize(('scenario', 'step', 'status'), [
    ('inspection_video_unknown_then_present', 2, 'completed_by_stage_confirmation'),
    ('inspection_video_board_missing', 2, 'completed_by_stage_confirmation'),
    ('inspection_video_board_required_missing', 2, 'blocked'),
    ('generated_unregistered_pickup', 3, 'blocked'),
    ('generated_board_providers_departure_cancelled', 3, 'cancelled'),
])
def test_revised_visual_step_preserves_run_controls(tmp_path, monkeypatch, scenario, step, status):
    execute_task = t1_visual_runtime.execute_task

    def execute_revision(*args, **kwargs):
        kwargs['step_improvements'] = {str(step): {'id': 'revision-test', 'policy': 'reobserve_until_verified'}}
        return execute_task(*args, **kwargs)

    monkeypatch.setattr(t1_visual_runtime, 'execute_task', execute_revision)
    replay(tmp_path, monkeypatch, scenario)
    result = json.loads((tmp_path / 'runs' / RUN / 'result.json').read_bytes())
    assert result['status'] == status
    revised, = result['step_improvement_receipts']
    assert (revised['id'], revised['step']) == ('revision-test', step)
    if scenario == 'inspection_video_unknown_then_present':
        assert revised['exit_confirmed'] and revised['reobservations'] == 3
        initial_ids = set(revised['initial_observation']['request_ids'])
        observed, = revised['evidence']['receipts']
        assert initial_ids and observed['request_id'] not in initial_ids
        assert observed['request_id'] not in revised['last_reobservation_request_ids']
        assert observed['facts'] == {'blue_box_present': True}
    elif scenario == 'inspection_video_board_missing':
        assert revised['exit_confirmed'] and revised['reobservations'] == 0
        assert revised['source'] == 'board_perception_branch'
        assert revised['evidence']['facts'] == {'blue_box_present': False}
    else:
        assert not revised['exit_confirmed'] and revised['reobservations'] == 0
        assert result['stop_confirmed']
