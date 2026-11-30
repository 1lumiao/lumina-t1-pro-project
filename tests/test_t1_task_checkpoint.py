"""Offline execution of checkpoint and recovery paths with simulated board receipts."""

import json
import sys
import time
from types import SimpleNamespace
from zipfile import ZipFile

import pytest

from lumina import t1_camera_health, t1_map_navigation, t1_visual_runtime
from lumina.t1_task_checkpoint import load_resumable_checkpoint, write_checkpoint


def seed_checkpoint(run, **changes):
    run.mkdir()
    payload = dict(boot_id='board-boot', cue='Ｓample', task_session_id='recovery-board', task_version=1,
                   step=2, completed_steps=[1], map_indexes={}, mapped=False, carrying=False, block_arrival=None)
    write_checkpoint(run, {**payload, **changes})


def load_checkpoint(run, **changes):
    identity = dict(boot_id='board-boot', cue=' sample ', task_session_id='recovery-board', task_version=1)
    return load_resumable_checkpoint(run, **{**identity, **changes})


@pytest.mark.parametrize('changes', [dict(boot_id='another-boot'), dict(cue='different'),
                                     dict(task_session_id='unrelated'), dict(task_version=2)])
def test_checkpoint_checks_current_boot_and_task(tmp_path, changes):
    run = tmp_path / 'old'
    seed_checkpoint(run)
    with pytest.raises(ValueError):
        load_checkpoint(run, **changes)


@pytest.mark.parametrize('status', ['completed', 'completed_by_stage_confirmation', 'cancelled'])
def test_checkpoint_rejects_prior_terminal(tmp_path, status):
    run = tmp_path / 'old'
    seed_checkpoint(run)
    (run / 'result.json').write_text(json.dumps({'status': status}), encoding="utf-8")
    with pytest.raises(ValueError, match=status):
        load_checkpoint(run)


def test_checkpoint_honors_terminal_recovered_from_run_event(tmp_path):
    run = tmp_path / 'old'
    seed_checkpoint(run)
    event = {'event': 'run_terminal', 'result': {'status': 'cancelled'}}
    (run / 'run-events.jsonl').write_text(json.dumps(event) + '\n', encoding='utf-8')
    with pytest.raises(ValueError, match='cancelled'):
        load_checkpoint(run)


@pytest.mark.parametrize('physical,live', [
    ({'carrying': True}, {'current_holding': None}), ({'carrying': True}, {'current_holding': False}),
    ({'mapped': True}, {'localized': None}), ({'mapped': True}, {'localized': False}),
])
def test_checkpoint_requires_current_physical_receipts(tmp_path, physical, live):
    run = tmp_path / 'old'
    seed_checkpoint(run, **physical)
    with pytest.raises(ValueError):
        load_checkpoint(run, **live)


def test_checkpoint_origin_age_and_progress(tmp_path, monkeypatch):
    old = tmp_path / 'old'
    clock = time.time_ns()
    monkeypatch.setattr(time, 'time_ns', lambda: clock)
    seed_checkpoint(old, carrying=True, mapped=True, map_indexes={1: 2}, block_arrival='A000002')
    live = dict(current_holding=True, localized=True)
    (old / 'result.json').write_text('{"status":"failed"}', encoding="utf-8")
    clock += 1800 * 10**9
    record = load_checkpoint(old, **live)
    assert (record['step'], record['completed_steps'], record['map_indexes'], record['block_arrival']) == (
        2, [1], {'1': 2}, 'A000002')
    clock += 1
    with pytest.raises(ValueError, match='过期'):
        load_checkpoint(old, **live)
    new = tmp_path / 'new'
    new.mkdir()
    with pytest.raises(ValueError, match='checkpoint.json'):
        load_checkpoint(new, **live)
    (new / 'checkpoint.json').write_bytes((old / 'checkpoint.json').read_bytes())
    with pytest.raises(ValueError, match='来源'):
        load_checkpoint(new, **live)


@pytest.fixture
def recovery_board(tmp_path, monkeypatch):
    trace = []
    state = SimpleNamespace(ns=1_000_000_000, moving=False, x=0., yaw=0., map_id='lab', cancelled=False, holding=True)
    clock = SimpleNamespace(now=lambda: SimpleNamespace(nanoseconds=state.ns))
    node = SimpleNamespace(get_clock=lambda: clock, destroy_node=lambda: None,
                           get_service_names_and_types=lambda: [], get_topic_names_and_types=lambda: [])
    monkeypatch.setitem(sys.modules, 'rclpy', SimpleNamespace(init=lambda: None, shutdown=lambda: None,
                                                             create_node=lambda *a, **k: node))
    monkeypatch.setitem(sys.modules, 'rclpy.qos', SimpleNamespace(qos_profile_sensor_data=None))
    monkeypatch.setattr(t1_camera_health, 'ensure_camera', lambda *a, **k: None)
    monkeypatch.setattr(t1_map_navigation, 'factory_boot_id', lambda: 'board-boot')
    robot = SimpleNamespace(motion_frames=0, spin=lambda seconds: None, subscribe=lambda *a, **k: None,
                            cancelled=lambda: state.cancelled, fresh=lambda *_: SimpleNamespace(
                                is_moving=state.moving, is_fallen=False),
                            wait_until_still=lambda **k: ((0., 0., 0.), state.ns))
    monkeypatch.setattr(t1_visual_runtime, 'Robot', lambda *args: robot)

    def pose(*, after_ns=0):
        return dict(x=state.x, y=0., yaw=state.yaw, stamp_ns=max(after_ns + 1, state.ns))

    def navigate(goal, origin, **options):
        trace.append(('navigate', goal['id']))
        state.x = goal['x_m']
        return dict(verified=True, stop_confirmed=True, factory_state='arrived', map_id='lab',
                    waypoint_id=goal['id'], goal_map={k: goal[k] for k in ('x_m', 'y_m', 'yaw_rad')},
                    stopped_ns=state.ns, position_error_m=0., heading_error_rad=0.)

    mapped = SimpleNamespace(prepare=lambda: {}, wait_localized_pose=pose, localized_pose=pose,
                             current_map=lambda: state.map_id, navigate=navigate)
    monkeypatch.setattr(t1_visual_runtime, 'FactoryNavigation', lambda *a, **k: None)
    monkeypatch.setattr(t1_map_navigation, 'MapNavigation', lambda *a, **k: mapped)

    def upper(operation, **params):
        trace.append((operation, state.ns))
        if operation == 'stop':
            return dict(stop_confirmed=True, stopped_ns=state.ns, upper_release={'released': True})
        if operation == 'observe':
            return {'upper_hold': {'holding': state.holding, 'fault': getattr(state, 'hold_fault', None),
                                   'target_positions_rad': getattr(state, 'held_target', None)}}
        if hasattr(state, 'arm_feedback'):
            state.held_target = state.arm_feedback.get('target_positions_rad')
            return dict(state.arm_feedback)
        return dict(verified=True, holding=True, motion_frames=1)

    def execute(steps, cells, observations, on_observe=None, *, run_id='fixture', resume_from=None):
        run = tmp_path / 'runs' / run_id
        run.mkdir(parents=True)
        data = dict(session_id='recovery-board', version=1, cue='sample', task={'steps': steps},
                    execution_policy='board_receipts', pyrua_program={'schema_version': 1, 'cells': cells})
        mode = 'scene'
        if steps[0]['kind'] == 'navigation':
            mode = 'mapped'
            identity = {'map_id': 'lab', 'version': 'v1'}
            goal = dict(id='station', x_m=2., y_m=0., yaw_rad=0., reference_frame='F01')
            data.update(teaching_map={'map': identity},
                        mapped_route={'map': identity, 'stages': [{'step': 1, 'goals': [goal]}]})
        source = tmp_path / 'fixture.zip'
        with ZipFile(source, 'w') as archive:
            archive.writestr('task.json', json.dumps(data))
        samples = iter(observations)

        def check(checks, *, step, after_ns, **other):
            value = next(samples)
            state.ns = max(state.ns + 1_000_000_000, after_ns + 1)
            trace.append(('evidence', step, value, state.ns, after_ns))
            if on_observe:
                on_observe(value)
            facts = {key: value for check in checks for key in check['facts']}
            return dict(status={True: 'verified', False: 'mismatch', None: 'unknown'}[value],
                        verified=value is True, facts=facts,
                        receipts=[{'model': checks[0]['model'], 'capture_ns': state.ns}])

        monkeypatch.setattr(t1_visual_runtime, 'ProgramPerception', lambda _: SimpleNamespace(check=check))
        intrinsics = t1_visual_runtime.TASK_EXECUTION_CONFIG.with_name('t1_agent_rgbd.json')
        return t1_visual_runtime.execute_task(source, intrinsics, run, SimpleNamespace(upper_io=upper),
                                              True, 3, navigation_mode=mode, resume_from=resume_from)

    return execute, trace, state


@pytest.mark.parametrize('provider,outcome', [
    ('pickup', 'ready'), ('fixture_camera', 'ready'), ('pickup', 'cancel'),
    ('pickup', 'lost_hold'), ('fixture_camera', 'fault'), ('pickup', 'replaced'),
    ('fixture_camera', 'taught_retry'),
])
def test_held_action_recovers_from_tool_miss(recovery_board, tmp_path, capsys, provider, outcome):
    execute, trace, state = recovery_board
    state.arm_feedback = dict(verified=False, tool='upper_pose', target_reached=False,
                              hold_verified=False, holding=True, finish='hold', control_status='unverified',
                              target_positions_rad={'FR_HIP_PITCH_Joint': 2.63593},
                              observed_positions_rad={'FR_HIP_PITCH_Joint': 2.554145097732544})
    pose = dict(action='upper_pose', reason='present', parameters={
        'targets': {'left_shoulder_pitch': {'position_rad': 2.63593}}, 'max_velocity_rad_s': .7})
    action = dict(kind='operation', action='present', target='support', success_condition='usable',
                  action_block={'trigger': 'stationary', 'actions': [pose]})
    steps, cells = [action], ['robo.learned_action()']
    if provider == 'pickup':
        action['action_completion'] = 'tool_receipt'
        steps.append(dict(kind='interaction', action='take', target='item', success_condition='supported',
                          handoff_kind='pickup', evidence_checks=[
                              dict(model='efficienttam-s-handoff', facts={'giver_released': True, 'bag_supported': True}),
                              dict(model='grid', facts={'departure_clear': True})]))
        cells.append('robo.verify_evidence()')
    else:
        action['after_action'] = {'evidence_checks': [dict(model=provider, facts={'tray_accessible': True})]}
        if outcome == 'taught_retry':
            action['after_action']['max_retries'] = 1

    def change(value):
        if value is not True:
            return
        if outcome == 'cancel':
            state.cancelled = True
        if outcome == 'fault':
            state.hold_fault = 'joint feedback lost'
        if outcome == 'lost_hold':
            state.holding = False
        if outcome == 'replaced':
            state.held_target = {'FR_HIP_PITCH_Joint': 1.0}

    result = execute(steps, cells, [None, False, True, True], change)
    events = [json.loads(line) for line in capsys.readouterr().out.splitlines()]
    completed = [e for e in events if e['event'] == 'step_completed']
    assert [r[2] for r in trace if r[:2] == ('evidence', 1)] == [None, False, True]
    dispatches = 2 if outcome == 'taught_retry' else 1
    assert [r[0] for r in trace if r[0] in ('dispatch', 'stop')] == ['dispatch'] * dispatches + ['stop']
    if outcome in ('ready', 'taught_retry'):
        assert result['status'] == 'completed_by_stage_confirmation'
        assert completed[0]['source'] == 'board_operation_evidence'
        assert completed[0]['receipt_action_id'] == f'A{dispatches:06d}'
        assert completed[0]['evidence']['verified'] and completed[0]['recovering_hold']
    else:
        assert result['status'] in ('cancelled', 'blocked') and not completed


def test_explicit_resume_continues_from_k_and_new_run_starts_at_one(recovery_board, tmp_path, monkeypatch, capsys):
    execute, trace, _ = recovery_board
    steps = [dict(kind='speech', action=text, target='person', success_condition='spoken')
             for text in ('one', 'two', 'three')]
    cells = [f"robo.speak('{row['action']}')" for row in steps]
    fail_second = True

    def speak(self, text, *, wait_for_completion):
        trace.append(('speech', text))
        return {'verified': not (fail_second and text == 'two')}

    monkeypatch.setattr(t1_visual_runtime.FactoryTools, 'speak', speak)
    original = execute(steps, cells, [], run_id='original')
    old = tmp_path / 'runs' / 'original'
    assert original['status'] == 'blocked'
    assert load_checkpoint(old)['step'] == 2
    (old / 'result.json').write_text(json.dumps(original), encoding="utf-8")
    fail_second = False
    trace.clear()
    resumed = execute(steps, cells, [], run_id='resumed', resume_from=old)
    assert resumed['status'].startswith('completed') and resumed['resumed_from'] == old.name
    assert [row['step'] for row in resumed['confirmed_steps']] == [1, 2, 3]
    assert [value for kind, value in trace if kind == 'speech'] == ['two', 'three']
    events = [json.loads(line) for line in capsys.readouterr().out.splitlines()]
    assert {'event': 'resumed_from', 'resumed_from': old.name, 'step': 2} in events
    persisted = tmp_path / 'runs' / 'resumed' / 'run-events.jsonl'
    assert json.loads(persisted.read_text(encoding='utf-8')) in events
    assert load_checkpoint(old)['step'] == 2

    def unexpected_read(*args, **kwargs):
        pytest.fail('全新运行读取了旧断点')

    monkeypatch.setattr(t1_visual_runtime, 'load_resumable_checkpoint', unexpected_read)
    trace.clear()
    fresh = execute(steps, cells, [], run_id='fresh')
    assert fresh['status'].startswith('completed') and 'resumed_from' not in fresh
    assert trace == [('speech', 'one'), ('speech', 'two'), ('speech', 'three')]


def test_resume_recovers_selected_map_stop_and_checks_pose_at_action(recovery_board, tmp_path, monkeypatch):
    execute, trace, state = recovery_board
    navigation = dict(kind='navigation', action='approach', target='door', success_condition='at station')
    speech = dict(kind='speech', action='announce', target='door', success_condition='spoken')
    operation = dict(kind='operation', action='open', target='door', success_condition='door open',
                     after_action={'evidence_checks': [dict(model='camera', facts={'door_open': True})]},
                     action_block={'trigger': 'verified_map_stop', 'actions': [
                         dict(action='upper_pose', reason='open door', parameters={
                             'targets': {'left_elbow': {'position_rad': .3}}, 'max_velocity_rad_s': .3})]})
    steps = [navigation, speech, operation]
    cells = ['robo.navigate()', 'robo.speak("到站")', 'robo.learned_action()']
    old = tmp_path / 'runs' / 'first'
    monkeypatch.setattr(t1_visual_runtime.FactoryTools, 'speak', lambda *a, **k: {'verified': False})
    assert execute(steps, cells, [], run_id=old.name)['status'] == 'blocked'
    checkpoint = load_checkpoint(old, localized=True)
    assert (checkpoint['step'], checkpoint['map_indexes'], checkpoint['block_arrival']) == (2, {'1': 1}, 'A000001')
    monkeypatch.setattr(t1_visual_runtime.FactoryTools, 'speak', lambda *a, **k: {'verified': True})
    trace.clear()
    state.x = 8.
    moved = execute(steps, cells, [], run_id='moved', resume_from=old)
    assert moved['status'] == 'blocked' and '原站位' in moved['error']
    assert not any(row[0] in ('navigate', 'dispatch') for row in trace)
    # Resume a second time, from the speech checkpoint in the newer run.
    state.x = 2.
    carried = tmp_path / 'runs' / 'moved'
    result = execute(steps, cells, [True], run_id='recovered', resume_from=carried)
    assert result['status'].startswith('completed') and result['resumed_from'] == carried.name
    assert [row['step'] for row in result['confirmed_steps']] == [1, 2, 3]
    assert [row[0] for row in trace if row[0] in ('navigate', 'dispatch')] == ['dispatch']


@pytest.mark.parametrize('holding', [False, True])
def test_carrying_resume_reads_live_hold_before_dispatch(recovery_board, tmp_path, monkeypatch, holding):
    execute, trace, state = recovery_board
    previous = tmp_path / 'old'
    seed_checkpoint(previous, carrying=True)
    state.holding = holding
    steps = [dict(kind='speech', action='announce', target='person', success_condition='spoken')] * 2

    def speak(self, text, **options):
        trace.append(('speech', text))
        return {'verified': True}

    monkeypatch.setattr(t1_visual_runtime.FactoryTools, 'speak', speak)
    result = execute(steps, ['robo.speak("first")', 'robo.speak("next")'], [], resume_from=previous)
    assert trace[0][0] == 'observe'
    if holding:
        assert result['status'].startswith('completed')
        assert ('speech', 'next') in trace and trace[-1][0] == 'stop'
        saved = tmp_path / 'runs' / 'fixture' / 'checkpoint.json'
        assert json.loads(saved.read_text(encoding='utf-8'))['carrying'] is True
    else:
        assert result['status'] == 'blocked' and '持位' in result['error']
        assert [row[0] for row in trace] == ['observe']


def test_run_cli_resumes_only_named_run(recovery_board, tmp_path, monkeypatch):
    import t1_agent

    _, trace, _ = recovery_board
    runs = tmp_path / 'runs'
    source = runs / '20261128_100000_teaching_00000001'
    source.mkdir(parents=True)
    old = runs / '20261128_100000_teaching_00000002'
    new = runs / '20261128_100000_teaching_00000003'
    seed_checkpoint(old, task_session_id=source.name)
    steps = [dict(kind='speech', action=text, target='person', success_condition='spoken') for text in ('one', 'two')]
    task = dict(session_id=source.name, version=1, cue='sample', task={'steps': steps}, execution_policy='board_receipts',
                pyrua_program={'schema_version': 1, 'cells': ['robo.speak("one")', 'robo.speak("two")']})
    with ZipFile(source / 'task.zip', 'w') as archive:
        archive.writestr('task.json', json.dumps(task))
    monkeypatch.setitem(sys.modules, 'fcntl', SimpleNamespace(LOCK_EX=2, LOCK_NB=4, flock=lambda *a: None))
    intrinsics = t1_agent.ROOT / 'configs' / 't1_agent_rgbd.json'
    monkeypatch.setattr(sys, 'argv', ['t1_agent', '--workdir', str(tmp_path), 'run', 'sample',
                        '--task-session', source.name, '--intrinsics', str(intrinsics),
                        '--execute', '--run-id', new.name, '--resume-run', old.name])

    def speak(self, text, **options):
        trace.append(text)
        return {'verified': True}

    monkeypatch.setattr(t1_visual_runtime.FactoryTools, 'speak', speak)
    assert t1_agent.main() == 0
    result = json.loads((new / 'result.json').read_text(encoding='utf-8'))
    assert result['resumed_from'] == old.name and result['status'].startswith('completed')
    assert trace == ['two']


def test_handoff_guidance_delayed_limited_per_step_and_hold_preserved(recovery_board, monkeypatch, capsys):
    execute, trace, state = recovery_board
    monkeypatch.setattr(t1_visual_runtime, 'HANDOFF_GUIDANCE_INTERVAL_S', 2., raising=False)

    def speak(self, text, *, wait_for_completion):
        assert not wait_for_completion
        trace.append(('speak', text, state.ns))
        raise ConnectionError('speaker unavailable')

    monkeypatch.setattr(t1_visual_runtime.FactoryTools, 'speak', speak)
    hold = {'action': 'upper_pose', 'reason': '接袋', 'parameters': {
        'targets': {'left_elbow': {'position_rad': .3}}, 'max_velocity_rad_s': .3}}
    steps = [dict(kind='operation', action='hold', target='forearm', success_condition='holding',
                  action_block={'trigger': 'stationary', 'actions': [hold]}, action_completion='tool_receipt'),
             dict(kind='interaction', action='pickup', target='pickup', success_condition='loaded',
                  handoff_kind='pickup', recovery_prompt='请扶稳再松手',
                  evidence_checks=[dict(model='camera', facts={k: True for k in (
                      'bag_supported', 'giver_released', 'departure_clear')})]),
             dict(kind='interaction', action='delivery', target='delivery', success_condition='transferred',
                  handoff_kind='delivery', evidence_checks=[dict(model='camera', facts={'bag_transferred': True})])]
    cells = ['robo.learned_action()', 'robo.verify_evidence()', 'robo.verify_evidence()']
    result = execute(steps, cells, [None] * 9 + [True] + [False] * 5 + [True])
    assert result['status'] == 'completed_by_stage_confirmation'
    prompts = [row for row in trace if row[0] == 'speak']
    assert [row[1] for row in prompts[:3]] == ['请扶稳再松手'] * 3
    assert len(prompts) == 5 and all('取' in row[1] for row in prompts[3:])
    assert prompts[0][2] >= 3_000_000_000
    assert all(b[2] - a[2] >= 2_000_000_000 for a, b in zip(prompts, prompts[1:]))
    events = [json.loads(line) for line in capsys.readouterr().out.splitlines()]
    assert [e['step'] for e in events if e['event'] == 'program_handoff_guidance'] == [2, 2, 2, 3, 3]
    assert [row[0] for row in trace if row[0] in ('dispatch', 'stop')] == ['dispatch', 'stop']
    assert trace[-1][0] == 'stop' and [row for row in trace if row[0] == 'evidence'][-1][2] is True


@pytest.mark.parametrize('samples,limit,change,status,dispatches', [
    ([False, True], 1, None, 'completed_by_stage_confirmation', 2),
    ([False, False], 1, None, 'failed', 2),
    ([False], None, None, 'failed', 1),
    ([False], 1, 'moved', 'failed', 1),
    ([False], 1, 'turned', 'failed', 1),
    ([False], 1, 'moving', 'failed', 1),
    ([False], 1, 'map_changed', 'failed', 1),
    ([False], 1, 'cancelled', 'cancelled', 1),
    ([None, True], 1, None, 'completed_by_stage_confirmation', 1),
])
def test_operation_retry_requires_mismatch_quota_and_original_stop(
        recovery_board, capsys, samples, limit, change, status, dispatches):
    execute, trace, state = recovery_board

    def after_observation(_):
        if change == 'moved':
            state.x += 1.
        elif change == 'turned':
            state.yaw = .5
        elif change == 'moving':
            state.moving = True
        elif change == 'map_changed':
            state.map_id = 'other'
        elif change == 'cancelled':
            state.cancelled = True

    after = {'evidence_checks': [{'model': 'camera', 'facts': {'door_open': True}}]}
    if limit is not None:
        after['max_retries'] = limit
    steps = [dict(kind='navigation', action='approach', target='door', success_condition='at station'),
             dict(kind='operation', action='open', target='door', success_condition='open',
                  after_action=after, action_block={'trigger': 'verified_map_stop', 'actions': [
                      {'action': 'upper_pose', 'reason': 'open door', 'parameters': {
                          'targets': {'left_elbow': {'position_rad': .3}}, 'max_velocity_rad_s': .3}}]})]
    result = execute(steps, ['robo.navigate()', 'robo.learned_action()'], samples, after_observation)
    assert result['status'] == status, result.get('error')
    events = [json.loads(line) for line in capsys.readouterr().out.splitlines()]
    assert sum(e['event'] == 'operation_retry' for e in events) == dispatches - 1
    assert sum(row[0] == 'dispatch' for row in trace) == dispatches
    if dispatches == 2:
        assert [row[0] for row in trace if row[0] != 'stop'] == [
            'navigate', 'dispatch', 'evidence', 'dispatch', 'evidence']
        observed = [row for row in trace if row[0] == 'evidence']
        assert observed[1][-1] > observed[0][-2]


def test_incomplete_stop_receipt_cannot_authorize_repeating_an_action():
    from lumina.t1_mapped_route import MapRouteProgress

    goal = dict(id='station', x_m=2., y_m=0., yaw_rad=0.)
    progress = MapRouteProgress({'map': {'map_id': 'lab'}, 'stages': [{'step': 1, 'goals': [goal]}]})
    progress.index[1] = 1
    progress.receipts[1] = [dict(action_id='A1', map_id='lab', verified=True, stop_confirmed=True)]
    assert not progress.at_verified_stop(None, 'A1', after_ns=0)
