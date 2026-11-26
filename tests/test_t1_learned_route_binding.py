import json
from pathlib import Path
from zipfile import ZipFile

import pytest
from lumina.t1_mapped_route import MapRouteProgress, bind_learned_route, recover_recorded_waypoints


ROOT = Path(__file__).resolve().parents[1]
SESSION = '20261122_171418_teaching_75f11e3d'


@pytest.fixture
def task_data():
    package = ROOT / 'runs' / f'board_{SESSION}' / 'task.zip'
    if not package.is_file():
        pytest.skip(f'缺少本机归档任务包：{package.relative_to(ROOT)}')
    with ZipFile(package) as archive:
        return json.loads(archive.read('task.json'))


def test_run_binding_preserves_pickup_and_original_task(task_data):
    via = {'landmark_id': 'door', 'name': '实验室门口', 'x_m': 1., 'y_m': 3., 'yaw_rad': 0.}
    destination = {'landmark_id': 'room', 'name': '会议室', 'x_m': 2., 'y_m': 3., 'yaw_rad': .5}
    saved = task_data['mapped_route']
    identity = {key: saved['map'][key] for key in ('map_id', 'version')}
    binding = {'map': identity, 'stages': {'1': {'via': [via]}, '4': {'via': [via], 'destination': destination}}}
    route, steps = bind_learned_route(saved, task_data['task']['steps'], binding)
    pickup, delivery = route['stages']
    assert pickup['goals'][-1] == saved['stages'][0]['goals'][-1]
    assert pickup['goals'][0]['required_passage'] is True
    assert delivery['goals'][0]['required_passage'] is True
    assert delivery['goals'][-1]['landmark_id'] == 'room'
    assert delivery['goals'][-1]['yaw_rad'] == .5
    assert route['map'] == saved['map']
    assert steps[1:3] == task_data['task']['steps'][1:3]
    assert steps[4]['target'] == '会议室'
    assert len(saved['stages'][0]['goals']) == 1
    assert task_data['task']['steps'][4]['target'] != '会议室'
    with pytest.raises(ValueError, match='地图'):
        bind_learned_route(saved, steps, {**binding, 'map': {**identity, 'version': 'other'}})


def test_each_ordered_point_needs_its_own_stopped_arrival_receipt(task_data):
    route = recover_recorded_waypoints(task_data['mapped_route'], task_data['demonstration_telemetry'],
                                      {'S1W1': ['F05', 'F06', 'F07']})
    progress = MapRouteProgress(route)
    first, second, third, endpoint = progress.goals(1)
    assert [p['reference_frame'] for p in (first, second, third, endpoint)] == ['F05', 'F06', 'F07', 'F08']

    def receipt(goal, **override):
        return {'verified': True, 'factory_state': 'arrived', 'stop_confirmed': True, 'map_id': '3',
                'waypoint_id': goal['id'], 'goal_map': {key: goal[key] for key in ('x_m', 'y_m', 'yaw_rad')},
                **override}

    assert not progress.accept(1, second, receipt(second))
    assert not progress.accept(1, first, receipt(first, stop_confirmed=False))
    assert not progress.accept(1, first, receipt(first, factory_state='failed'))
    assert not progress.accept(1, first, receipt(first, map_id='2'))
    assert progress.next(1) == first
    assert progress.accept(1, first, receipt(first))
    assert not progress.accept(1, first, receipt(first))
    assert progress.next(1) == second
    assert not progress.complete(1)


def test_clicked_goal_is_exact_and_preserves_preceding_required_anchors(task_data):
    saved = task_data['mapped_route']
    stage = saved['stages'][-1]
    mandatory = {**stage['goals'][-1], 'required_passage': True}
    stages = [saved['stages'][0], {**stage, 'goals': [mandatory]}]
    clicked = {'map_point_id': 'clicked', 'name': '地图点', 'x_m': 1.23, 'y_m': -1.1, 'yaw_rad': -.6}
    binding = {'map': {key: saved['map'][key] for key in ('map_id', 'version')},
               'stages': {'4': {'destination': clicked}}}
    route, _ = bind_learned_route({**saved, 'stages': stages}, task_data['task']['steps'], binding)
    previously_required, final = route['stages'][-1]['goals']
    assert previously_required == mandatory
    assert final['required_passage'] is True and final['map_point_id'] == 'clicked'
    assert tuple(final[key] for key in ('x_m', 'y_m', 'yaw_rad')) == (1.23, -1.1, -.6)


def test_run_route_override_keeps_the_selected_revision_if_newer_exists(task_data, tmp_path, monkeypatch):
    import t1_agent

    new_id = '20261124_180105_teaching_87654321'
    for session, version in ((task_data['session_id'], 4), (new_id, 5)):
        folder = tmp_path / 'runs' / session
        folder.mkdir(parents=True)
        with ZipFile(folder / 'task.zip', 'w') as archive:
            archive.writestr('task.json', json.dumps({**task_data, 'session_id': session, 'version': version}))
    monkeypatch.setattr(t1_agent, 'recall_memory', lambda *_args, **_options: (
        5, {**task_data, 'session_id': new_id}))
    memory = tmp_path / 'memory.sqlite3'
    original = (tmp_path, memory, task_data['cue'], task_data['session_id'])
    assert t1_agent.select_run_task(*original)[1] == 5
    package, version = t1_agent.select_run_task(*original, pinned=True)
    assert package.parent.name == task_data['session_id'] and version == 4


def test_restored_demonstration_recalls_its_latest_version_among_same_cues(tmp_path):
    import t1_agent
    from lumina.teaching_memory import save_memory

    memory = tmp_path / 'memory.sqlite3'
    first = '20261124_080000_teaching_11111111'
    updated = '20261124_080001_teaching_22222222'
    other = '20261124_080002_teaching_33333333'
    for session, source in ((first, first), (updated, first), (other, other)):
        folder = tmp_path / 'runs' / session
        folder.mkdir(parents=True)
        draft = {'session_id': session, 'source_session_id': source, 'task': {}}
        version = save_memory(memory, '取外卖', draft)
        with ZipFile(folder / 'task.zip', 'w') as archive:
            archive.writestr('task.json', json.dumps({**draft, 'cue': '取外卖', 'version': version}))

    selected, version = t1_agent.select_run_task(tmp_path, memory, '取外卖', first)
    assert selected.parent.name == updated and version == 2
    assert t1_agent.select_run_task(tmp_path, memory, '取外卖', None)[1] == 3
