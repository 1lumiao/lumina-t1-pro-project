"""Regressions for false task completion and semantic parking constraints."""
from copy import deepcopy
import io
import json
import math
from pathlib import Path
from tempfile import TemporaryDirectory
from zipfile import ZipFile

from PIL import Image
import pytest

from lumina import t1_stage_execution
from lumina.t1_execution_evidence import ExecutionEvidence, navigation_binding, parking_result, resolve_stop_heading, semantic_goal_check
from lumina.t1_stage_execution import RouteBelief, StageExecution


@pytest.fixture
def tmp_path():
    # Match the project's Windows fixture; shared pytest temp roots can belong
    # to a different token in this desktop session.
    with TemporaryDirectory(prefix='lumina-evidence-') as directory:
        yield Path(directory)


def step(kind='navigation', route=False):
    return {'kind': kind, 'action': 'Reach corridor' if kind == 'navigation' else 'Raise arms',
            'target': 'corridor' if kind == 'navigation' else 'both arms',
            'success_condition': 'Required effect is visible', 'evidence': ['F01'],
            'vln_instruction': 'Go through door and turn right', 'arrival_heading': 'face corridor',
            'factory_binding': {'id': 'preset_motion'} if kind == 'operation' else None,
            'route': [{'direction': '右转', 'instruction': '穿门后右转', 'landmark': 'door', 'evidence': ['F01']}] if route else []}


def optimistic(request, ids=None, mutate=None):
    if ids is None:
        ids = [r['id'] for r in request['execution_evidence']['executed']]
    def check():
        return {'status': 'satisfied', 'observation_id': request['observation_id'],
                'execution_ids': list(ids), 'evidence': 'Simulated current observation supports this condition'}
    value = {'entry_met': True, 'exit_met': True, 'current_description': 'Current doorway scene',
        'reason': 'Optimistic fake model for evidence-gate tests', 'matched_reference': 'F01',
        'visible_evidence': ['Scene after the claimed action'], 'conflicts': [],
        'completed_route_items': len(request['task']['route']),
        'checks': {'entry': check(), 'exit': check(),
                   'route': [{'index': i + 1, **check()} for i in range(len(request['task']['route']))],
                   'criteria': [{'name': n, **check()} for n in ('target', 'success', 'heading', 'next_skill')]}}
    if mutate:
        mutate(value)
    return json.dumps(value)


@pytest.fixture
def scene(tmp_path, monkeypatch):
    monkeypatch.setattr(t1_stage_execution, 'visual_matches', lambda *args: {'status': 'unavailable', 'ranking': []})
    counter = 0
    def build(steps):
        nonlocal counter
        counter += 1
        run = tmp_path / str(counter)
        run.mkdir()
        package = run / 'task.zip'
        png = io.BytesIO()
        Image.new('RGB', (80, 60)).save(png, format='PNG')
        with ZipFile(package, 'w') as archive:
            archive.writestr('task.json', json.dumps({'task': {'steps': steps}, 'frames': [{'id': 'F01'}]}))
            archive.writestr('frames/F01.png', png.getvalue())
        stage = StageExecution(package, run)
        def assess(capture, context=None, number=1, ids=None, mutate=None, state=None):
            output = run / f'observation-{capture}-{number}'
            output.mkdir(exist_ok=True)
            return stage.assess(number, stage.references['F01'],
                {'moving': False, 'fallen': False} if state is None else state, None,
                lambda _, prompt, *args: optimistic(json.loads(prompt.task), ids, mutate),
                output, capture, execution_context=context)
        return stage, assess
    return build


def ledger(action='move_base', yaw=-1.3, purpose='execute', started=11, ended=15, number=1, ident='A000001', feedback=None):
    if feedback is None:
        feedback = {'verified': True, 'actual_motion_since_observation': {'forward_m': 1., 'left_m': 0., 'yaw_rad': yaw}}
    return {'planned': [{'id': ident, 'step': number, 'stage_purpose': purpose,
                         'navigation_binding': {'role': 'final_stop', 'status': 'ready'}}],
            'executed': [{'id': ident, 'step': number, 'action': action, 'parameters': {},
                          'started_ns': started, 'ended_ns': ended, 'status': 'receipt_received', 'feedback': feedback}]}


def test_plan_and_repeated_arrived_cannot_confirm_turn(scene):
    stage, assess = scene([step(route=True)])
    assert not assess(10)['exit_confirmed']
    context = ledger(action='navigate_to_stop', feedback={'verified': True, 'factory_state': 'arrived'})
    for capture in (20, 30, 40):
        result = assess(capture, context)
        assert not result['exit_confirmed'] and result['completed_route_items'] == 0
    # Even an execution-shaped plan without a receipt proves nothing.
    context['executed'] = []
    assert not assess(50, context)['exit_confirmed']


@pytest.mark.parametrize('status,entered', [('satisfied', True), ('unknown', False), ('not_satisfied', False)])
def test_entry_uses_own_condition_despite_unfinished_exit(scene, status, entered):
    _, assess = scene([step(route=True)])
    def mutate(value):
        value['checks']['entry']['status'] = status
        value['conflicts'] = ['The corridor exit and next stage have not yet been reached']
    result = assess(10, mutate=mutate)
    assert result['entry_confirmed'] is entered
    assert not result['exit_confirmed']
    assert result['completed_route_items'] == 0


def scoped_checks():
    rows = {key: {'supported': True, 'evidence': ['Current scene supports this condition'], 'conflicts': []}
            for key in ('target_matches_task', 'landmark_supported', 'pose_supported', 'next_skill_supported')}
    rows['next_skill_supported'] = {'supported': False, 'evidence': ['Still at the starting doorway'],
                                     'conflicts': ['Next stage corridor has not yet been reached']}
    return {'checks': rows}


@pytest.mark.parametrize('role,skill,expected', [
    ('route_progress', None, 'ready'), ('observe', None, 'ready'), ('recovery', None, 'ready'),
    ('final_stop', None, 'ready'), ('final_stop', 'press_button', 'needs_revision')])
def test_semantic_conditions_are_scoped_to_action(role, skill, expected):
    result, status = semantic_goal_check(scoped_checks(), {'role': role, 'skill_ready_for': skill})
    assert status == expected
    assert result['checks']['next_skill_supported']['conflicts']
    assert bool(result['conflicts']) == (expected == 'needs_revision')


@pytest.mark.parametrize('key', ['target_matches_task', 'landmark_supported', 'pose_supported'])
@pytest.mark.parametrize('field,value', [('supported', False), ('evidence', []), ('conflicts', ['Actual contradiction'])])
def test_current_action_objections_still_block(key, field, value):
    check = scoped_checks()
    check['checks'][key][field] = value
    assert semantic_goal_check(check, {'role': 'route_progress'})[1] == 'needs_revision'


@pytest.mark.parametrize('kind', ['global_conflicts', 'missing_check', 'invalid_boolean', 'invalid_evidence'])
def test_malformed_scoped_semantics_rejected(kind):
    check = scoped_checks()
    if kind == 'global_conflicts':
        check['conflicts'] = ['Unscoped objection']
    elif kind == 'missing_check':
        del check['checks']['pose_supported']
    elif kind == 'invalid_boolean':
        check['checks']['pose_supported']['supported'] = 'true'
    else:
        check['checks']['pose_supported']['evidence'] = ['']
    with pytest.raises(ValueError):
        semantic_goal_check(check, {'role': 'route_progress'})


def test_legacy_global_conflicts_remain_strict():
    check = {key: row['supported'] for key, row in scoped_checks()['checks'].items()}
    check.update(evidence=['Current scene'], conflicts=['Unscoped objection'])
    assert semantic_goal_check(check, {'role': 'route_progress'})[1] == 'needs_revision'


@pytest.mark.parametrize('yaw,confirmed', [(0., False), (1.3, False), (-1.3, True)])
def test_turn_requires_matching_measured_yaw_and_new_scene(scene, yaw, confirmed):
    _, assess = scene([step(route=True)])
    assess(10)
    value = assess(20, ledger(yaw=yaw))
    assert value['exit_confirmed'] is confirmed
    assert value['completed_route_items'] == int(confirmed)


@pytest.mark.parametrize('change', [
    {'purpose': 'prepare'}, {'started': 5}, {'ended': 21},
    {'feedback': {'verified': True, 'actual_motion_since_observation': {'forward_m': 1., 'left_m': 0., 'yaw_rad': float('nan')}}},
])
def test_preparation_stale_future_or_invalid_motion_not_completion(scene, change):
    _, assess = scene([step()])
    assess(10)
    assert not assess(20, ledger(**change))['exit_confirmed']


@pytest.mark.parametrize('action,verified,purpose,complete', [
    ('navigate_to_stop', True, 'execute', False), ('speak', True, 'execute', False),
    ('upper_joint', True, 'execute', False), ('preset_motion', False, 'execute', False),
    ('preset_motion', True, 'prepare', False), ('preset_motion', True, 'execute', True),
])
def test_only_matching_executed_skill_can_complete_operation(scene, action, verified, purpose, complete):
    _, assess = scene([step('operation')])
    assess(10)
    value = assess(20, ledger(action=action, purpose=purpose, feedback={'verified': verified}))
    assert value['exit_confirmed'] is complete


@pytest.mark.parametrize('kind', ['foreign_step', 'missing', 'old_image', 'duplicate'])
def test_invalid_evidence_references_rejected(scene, kind):
    _, assess = scene([step()])
    assess(10)
    context = ledger(number=2 if kind == 'foreign_step' else 1)
    ids = ['absent'] if kind == 'missing' else ['A000001', 'A000001'] if kind == 'duplicate' else ['A000001']
    def mutate(value):
        if kind == 'old_image':
            value['checks']['exit']['observation_id'] = 'O10'
    with pytest.raises(ValueError):
        assess(20, context, ids=ids, mutate=mutate)


def test_cannot_reuse_old_parking_after_failed_latest_attempt(scene):
    _, assess = scene([step()])
    assess(10)
    first = ledger(action='navigate_to_stop')
    first['executed'][0]['feedback']['parking_check'] = {'status': 'satisfied'}
    assert assess(20, first)['exit_confirmed']
    second = ledger(action='navigate_to_stop', ident='A000002', started=21, ended=25,
                    feedback={'verified': False, 'parking_check': {'status': 'not_satisfied'}})
    context = {k: first[k] + second[k] for k in ('planned', 'executed')}
    assert not assess(30, context, ids=['A000001'])['exit_confirmed']


def test_required_scene_criteria_and_known_stability(scene):
    _, assess = scene([step(), step('operation')])
    assess(10)
    def mutate(value):
        value['checks']['criteria'][-1]['status'] = 'unknown'
    assert not assess(20, ledger(), mutate=mutate)['exit_confirmed']
    assert not assess(30, ledger(), state={})['exit_confirmed']
    assert assess(40, ledger())['exit_confirmed']


def test_route_prefix_retained_when_not_visible_but_revoked_on_contradiction(scene):
    _, assess = scene([step(route=True)])
    assess(10)
    assert assess(20, ledger())['completed_route_items'] == 1
    def unknown(value):
        value['checks']['route'][0]['status'] = 'unknown'
    assert assess(30, ledger(), mutate=unknown)['completed_route_items'] == 1
    def contradicted(value):
        value['checks']['route'][0]['status'] = 'not_satisfied'
    assert assess(40, ledger(), mutate=contradicted)['completed_route_items'] == 0


def test_short_term_memory_keeps_plans_receipts_and_confirmations_distinct(tmp_path):
    memory = ExecutionEvidence(tmp_path)
    steps = [step(), step('operation')]
    decision = {'action_candidate': 'move_base', 'parameters': {}, 'reason': 'Approach doorway', 'stage_purpose': 'execute'}
    first = memory.plan(1, decision, 10)
    memory.observe(1, 10, {'moving': False}, tmp_path / 'current.png')
    assert memory.working_memory(steps, 1)['executed'] == []
    memory.start(first, 11)
    assert memory.working_memory(steps, 1)['executed'][0]['status'] == 'started_outcome_unknown'
    memory.finish(first, {'verified': True, 'factory_state': 'arrived'}, 15)
    snapshot = memory.working_memory(steps, 1)
    assert snapshot['completed_steps'] == [] and len(snapshot['pending_steps']) == 2
    snapshot['executed'][0]['feedback']['verified'] = False
    assert memory.executions[0]['feedback']['verified'] is True
    memory.confirm(1, {'exit_confirmed': True, 'completed_route_items': 1})
    memory.observe(2, 20, {'moving': False}, tmp_path / 'next.png')
    second = memory.plan(2, decision, 20)
    memory.not_dispatched(second, 'goal_needs_revision', {'dispatched': False, 'reason': 'wrong target'})
    snapshot = memory.working_memory(steps, 2)
    assert snapshot['completed_steps'] == [{'step': 1, 'action': steps[0]['action']}]
    assert snapshot['pending_steps'][0]['step'] == 2
    assert snapshot['planned'][-1]['feedback']['reason'] == 'wrong target'
    assert len(snapshot['executed']) == 1
    assert json.loads((tmp_path / 'working-memory.json').read_bytes()) == snapshot
    assert len(json.loads((tmp_path / 'execution-evidence.json').read_bytes())['planned']) == 2


def goal():
    return {'role': 'final_stop', 'landmark': 'button panel', 'reference_frames': ['F01'],
            'observed_evidence': 'Panel seen on wall; simulated stand-off tolerance',
            'position_tolerance_m': .1, 'heading_tolerance_rad': .15,
            'look_at_body': {'forward_m': 2., 'left_m': 1.}, 'distance_range_m': [.8, 1.2],
            'next_skill_condition': 'Face panel within operating distance'}


def test_semantic_goal_links_standoff_heading_and_next_skill():
    parameters = {'forward_m': 2., 'left_m': 0., 'yaw_rad': math.pi / 2}
    binding = navigation_binding(goal(), parameters, step(), step('operation'), {'F01'})
    assert binding['status'] == 'geometry_checked'
    assert binding['geometry']['landmark_distance_m'] == 1.
    assert parameters['yaw_rad'] == math.pi / 2  # Preserve the requested independent orientation.
    assert navigation_binding(goal(), {**parameters, 'yaw_rad': 0.}, step(), step('operation'), {'F01'})['status'] == 'needs_revision'
    assert navigation_binding(goal(), {**parameters, 'left_m': .9}, step(), step('operation'), {'F01'})['status'] == 'needs_revision'
    missing = {**goal(), 'look_at_body': None, 'distance_range_m': None}
    assert navigation_binding(missing, parameters, step(), step('operation'), {'F01'})['status'] == 'needs_revision'
    assert navigation_binding(missing, parameters, step('operation'), None, {'F01'})['status'] == 'needs_revision'
    with pytest.raises(ValueError):
        navigation_binding(goal(), parameters, step(), None, {'F02'})


def test_arrived_requires_measured_pose_and_distance_check():
    binding = goal()
    assert parking_result(binding, {'verified': True, 'factory_state': 'arrived'})['status'] == 'unknown'
    feedback = {'verified': True, 'factory_state': 'arrived', 'position_error_m': .02, 'heading_error_rad': .01,
                'actual_motion_since_observation': {'forward_m': 2., 'left_m': 0., 'yaw_rad': math.pi / 2}}
    assert parking_result(binding, feedback)['status'] == 'satisfied'
    assert parking_result(binding, {**feedback, 'heading_error_rad': .4})['status'] == 'not_satisfied'
    bad = deepcopy(feedback)
    bad['actual_motion_since_observation']['left_m'] = .8
    assert parking_result(binding, bad)['status'] == 'not_satisfied'
    bad['actual_motion_since_observation']['left_m'] = 'missing'
    assert parking_result(binding, bad)['status'] == 'unknown'


@pytest.mark.parametrize('left,expected', [(1., math.pi / 2), (-1., -math.pi / 2)])
def test_terminal_heading_uses_landmark_relative_to_stop_not_current_robot(left, expected):
    target = {**goal(), 'look_at_body': {'forward_m': 2., 'left_m': left}}
    parameters = {'forward_m': 2., 'left_m': 0., 'yaw_rad': 0.}
    resolved, audit = resolve_stop_heading(target, parameters)
    assert resolved == {**parameters, 'yaw_rad': expected}
    assert parameters['yaw_rad'] == 0. and audit['requested_pose_body'] == parameters
    assert audit['heading_source'] == 'computed_from_stop_to_landmark'
    binding = navigation_binding(target, resolved, step(), step('operation'), {'F01'})
    assert binding['status'] == 'geometry_checked'
    assert binding['geometry']['landmark_distance_m'] == 1.


def test_heading_resolution_preserves_position_and_does_not_relax_distance_or_invent_anchor():
    parameters = {'forward_m': 2., 'left_m': .9, 'yaw_rad': 0.}
    resolved, _ = resolve_stop_heading(goal(), parameters)
    assert resolved['forward_m'] == 2. and resolved['left_m'] == .9
    assert navigation_binding(goal(), resolved, step(), None, {'F01'})['status'] == 'needs_revision'
    unchanged, audit = resolve_stop_heading({'look_at_body': None}, parameters)
    assert unchanged == parameters and audit['heading_source'] == 'model_explicit'
    coincident = {**goal(), 'look_at_body': {'forward_m': 2., 'left_m': .9}}
    resolved, audit = resolve_stop_heading(coincident, parameters)
    assert audit['heading_source'] == 'undefined_at_landmark'
    assert navigation_binding(coincident, resolved, step(), None, {'F01'})['status'] == 'needs_revision'


def test_corridor_direction_is_preserved_with_side_landmark_used_only_for_distance():
    target = {**goal(), 'heading_mode': 'explicit', 'heading_reference': '沿走廊朝向电梯一端'}
    parameters = {'forward_m': 2., 'left_m': 0., 'yaw_rad': 0.}
    resolved, audit = resolve_stop_heading(target, parameters)
    assert resolved == parameters and audit['heading_source'] == 'model_explicit'
    binding = navigation_binding(target, resolved, step(), step('operation'), {'F01'})
    assert binding['status'] == 'geometry_checked'
    assert binding['geometry'] == {'landmark_distance_m': 1.}
    feedback = {'position_error_m': .01, 'heading_error_rad': 0.,
                'actual_motion_since_observation': {'forward_m': 2., 'left_m': 0., 'yaw_rad': 0.}}
    assert parking_result(binding, feedback)['status'] == 'satisfied'
    # The side landmark still constrains distance; explicit direction does not remove it.
    feedback['actual_motion_since_observation']['left_m'] = .8
    assert parking_result(binding, feedback)['status'] == 'not_satisfied'
    feedback['actual_motion_since_observation']['left_m'] = 0.
    feedback['heading_error_rad'] = .5
    assert parking_result(binding, feedback)['status'] == 'not_satisfied'


def test_direction_mode_requires_an_unambiguous_contract():
    parameters = {'forward_m': 1., 'left_m': 0., 'yaw_rad': -.4}
    explicit = {'heading_mode': 'explicit', 'heading_reference': '沿走廊朝向出口', 'look_at_body': None}
    assert resolve_stop_heading(explicit, parameters)[0] == parameters
    with pytest.raises(ValueError): resolve_stop_heading({**explicit, 'heading_reference': ''}, parameters)
    with pytest.raises(ValueError): resolve_stop_heading({**explicit, 'heading_mode': 'automatic'}, parameters)
    with pytest.raises(ValueError): resolve_stop_heading({**explicit, 'heading_mode': 'face_landmark'}, parameters)


def test_route_belief_is_advisory_can_relocalize_backward():
    belief = RouteBelief({'F01': None, 'F02': None, 'F03': None})
    evidence = lambda frame: {'status': 'available', 'ranking': [{'frame': frame, 'geometric_inliers': 100}]}
    assert belief.update(evidence('F03'), 10)['ranking'][0]['frame'] == 'F03'
    # A fresh strong observation can recover backwards; progress is not a forced arrow.
    assert belief.update(evidence('F01'), 20)['ranking'][0]['frame'] == 'F01'
