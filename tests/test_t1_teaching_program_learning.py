import json
import subprocess
import sys
from pathlib import Path
from shutil import which
import pytest
from PIL import Image

from learning_fixtures import with_learning_coverage


ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT / 'src'), str(ROOT / 'tools')]

from lumina.t1_dialogue_model import DialogueModel, response_payload, write_packet
from lumina.t1_teaching_program import cell_action, validate_program
from lumina.teaching_session import learn_evidence, write_json
from t1_agent import remember


@pytest.mark.parametrize('valid_attempt', [2, 3, None])
def test_dialogue_learning_requires_program_before_persisting(tmp_path, valid_attempt):
    run = tmp_path / 'runs' / '20261124_203000_teaching_0123abcd'
    run.mkdir(parents=True)
    session = {'session_id': run.name, 'duration_ms': 100, 'notes': '播报巡检结束',
               'frames': [{'id': 'F01', 'offset_ms': 0, 'file': 'F01.png'}]}
    write_json(run / 'session.json', session)
    Image.new('RGB', (8, 8)).save(run / 'evidence.png')
    Image.new('RGB', (8, 8)).save(run / 'F01.png')
    expected_program = {'schema_version': 1, 'cells': ["robo.speak('巡检结束')"]}
    model = DialogueModel(run)
    requests = []

    def answer(_):
        request_id = json.loads((model.root / 'pending.json').read_bytes())['request_id']
        folder = model.root / request_id
        input_packet = json.loads((folder / 'request.json').read_bytes())
        evidence = json.loads(input_packet['task'])
        assert '维持' in evidence['project_learning_lessons']['observation_recovery']
        requests.append(evidence)
        response = with_learning_coverage({'title': '巡检播报', 'goal': '播报巡检结束', 'uncertainties': [],
            'steps': [{'kind': 'speech', 'action': '播报', 'target': '巡检结束', 'success_condition': '播报完成',
                       'vln_instruction': '', 'capability_id': None, 'evidence': ['F01']}]}, evidence)
        if len(requests) == valid_attempt:
            response['pyrua_program'] = expected_program
        elif len(requests) == 2 and valid_attempt == 3:
            response['pyrua_program'] = {'schema_version': 1, 'cells': ['robo.speak()']}
        write_packet(folder / 'reply.json', response_payload(request_id, response))

    model.idle = answer
    if valid_attempt is None:
        with pytest.raises(ValueError, match='pyrua_program'):
            learn_evidence(session, run, '', 'codex_dialogue', model_call=model, require_program=True)
        assert not (run / 'proposal.json').exists()
        assert len(requests) == 3
        return

    draft = learn_evidence(session, run, '', 'codex_dialogue', model_call=model, require_program=True)
    assert len(requests) == valid_attempt
    assert 'pyrua_program' in requests[1]['correction']
    if valid_attempt == 3:
        assert 'robo.speak' in requests[2]['correction']
        assert 'robo.speak()' in requests[2]['previous_response']
    assert draft['pyrua_program'] == expected_program
    assert json.loads((run / 'proposal.json').read_bytes())['pyrua_program'] == expected_program
    database = tmp_path / 'memory.sqlite3'
    assert remember(database, run, '巡检播报', draft)['pyrua_program'] == expected_program
    (run / 'task.zip').unlink()
    assert remember(database, run, '巡检播报', draft)['version'] == 1
    assert (run / 'task.zip').is_file()
    edited_program = {'schema_version': 1, 'cells': ["robo.speak('临时改词')"]}
    with pytest.raises(ValueError, match='已保存.*版本'):
        remember(database, run, '巡检播报', {**draft, 'pyrua_program': edited_program})

    probe = '''
import json, sys
from pathlib import Path
from zipfile import ZipFile
sys.path[:0] = sys.argv[1:3]
from lumina.teaching_memory import recall_memory
from t1_agent import select_run_task
root, memory = map(Path, sys.argv[3:5])
version, draft = recall_memory(memory, '巡检播报')
package, selected = select_run_task(root, memory, '巡检播报', None)
with ZipFile(package) as archive:
    task = json.loads(archive.read('task.json'))
assert version == selected == task['version'] == 1
assert task['session_id'] == draft['session_id']
assert task['pyrua_program'] == draft['pyrua_program']
print(json.dumps(task['pyrua_program'], ensure_ascii=True))
'''
    child = subprocess.run([sys.executable, '-X', 'utf8', '-c', probe, str(ROOT / 'src'), str(ROOT / 'tools'),
                            str(tmp_path), str(database)], capture_output=True, check=True, timeout=10)
    assert json.loads(child.stdout) == expected_program


def test_unavailable_receipt_branch_cannot_hide_unsupported_tool():
    program = {'schema_version': 1, 'cells': ["receipt = robo.observe()\n"
        "if receipt.vision_status == 'verified':\n    robo.navigate()\n"
        "else:\n    robo.pause('原示教缺少同图导航')"]}
    with pytest.raises(ValueError, match='navigate|同图导航'):
        validate_program(program, [{'kind': 'navigation'}], mapped=False)


def test_boolean_receipt_condition_validates_and_selects_the_saved_branch():
    source = ("r = robo.observe()\nif r.stopped and (r.holding or r.vision_status == 'verified'):\n"
              "    robo.speak('已就绪')\nelse:\n    robo.pause('等待就绪')")
    program = {'schema_version': 1, 'cells': [source]}
    assert validate_program(program, [{'kind': 'speech'}], mapped=False) == program
    assert cell_action(source, {'stopped': False}) == ('pause', ('等待就绪',))
    assert cell_action(source, {'stopped': True, 'holding': True}) == ('speak', ('已就绪',))
    assert cell_action(source, {'stopped': True, 'holding': False, 'vision_status': 'verified'}) == (
        'speak', ('已就绪',))


@pytest.mark.parametrize(('kind', 'cell', 'extra', 'missing'), [
    ('navigation', "robo.pause('缺少本次同图定位')", {}, '同图定位'),
    ('operation', "robo.ask_codex('请到现场再生成动作')", {}, '现场再生成动作'),
    ('interaction', "robo.ask_user('pickup', '请确认挂稳')", {'handoff_kind': 'pickup'}, '交接'),
    ('interaction', "robo.pause('仍缺独立承载和人员净空')", {'handoff_kind': 'pickup', 'partial_check': True},
     'bag_supported、departure_clear'),
    ('interaction', 'robo.verify_evidence()', {'handoff_kind': 'pickup', 'partial_check': True},
     'bag_supported、departure_clear'),
    ('interaction', 'robo.verify_evidence()', {'handoff_kind': 'pickup', 'single_frame_support': True},
     '独立持续承载'),
])
def test_incomplete_learning_preserves_proposal_without_replacing_the_recalled_task(
        tmp_path, kind, cell, extra, missing):
    from lumina.teaching_memory import recall_memory, save_memory

    run = tmp_path / 'runs' / '20261125_220000_teaching_0123abcd'
    run.mkdir(parents=True)
    memory = tmp_path / 'data' / 'teaching' / 'memory.sqlite3'
    prior = {'session_id': 'saved-previous', 'task': {'title': '之前已学的任务'}}
    save_memory(memory, '示教样本', prior)
    session = {'session_id': run.name, 'duration_ms': 100, 'notes': '',
               'frames': [{'id': 'F01', 'offset_ms': 0, 'file': 'F01.png'}]}
    extra = extra.copy()
    single_frame_support = extra.pop('single_frame_support', False)
    if extra.pop('partial_check', False) or single_frame_support:
        session['frames'].append({'id': 'F02', 'offset_ms': 100, 'file': 'F02.png'})
        Image.new('RGB', (8, 8), 'white').save(run / 'F02.png')
        fact = 'bag_supported' if single_frame_support else 'giver_released'
        extra['evidence_checks'] = [{'model': 'visual-reference', 'facts': {fact: True},
                                    'settings': {'region': [.1, .1, .9, .9], 'positive': ['F02'], 'negative': ['F01']}}]
        if single_frame_support:
            registry = memory.parent.parent / 'perception-models.json'
            write_json(registry, {'handoff-fixture': {'port': 9000, 'timeout_s': 1,
                'facts': {'giver_released': '释手', 'departure_clear': '净空'}}})
            extra['evidence_checks'].append({'model': 'handoff-fixture',
                                             'facts': {'giver_released': True, 'departure_clear': True}})
    write_json(run / 'session.json', session)
    Image.new('RGB', (8, 8)).save(run / 'evidence.png')
    Image.new('RGB', (8, 8)).save(run / 'F01.png')
    plan = {'title': '示教样本', 'goal': '完成本次示教', 'uncertainties': [],
            'steps': [{'kind': kind, 'action': '请现场人员现在确认', 'target': '本段示教目标',
                       'success_condition': '现场结果得到回执', 'evidence': ['F01'],
                       'vln_instruction': '沿地标行走' if kind == 'navigation' else '',
                       'capability_id': None, **extra}],
            'pyrua_program': {'schema_version': 1, 'cells': [cell]}}
    requests = []

    def answer(_stage, prompt, *_args):
        requests.append(prompt.task)
        return json.dumps(with_learning_coverage(plan, json.loads(prompt.task)), ensure_ascii=False)

    draft = learn_evidence(session, run, '', 'codex_dialogue', model_call=answer,
                           cue='示教样本', require_program=True)
    result = remember(memory, run, '示教样本', draft, require_program=True)
    assert result['status'] == 'blocked'
    assert result['proposal_preserved']
    assert result['learning_gaps'][0]['step'] == 1 and missing in result['learning_gaps'][0]['reason']
    assert '请现场人员现在确认' not in result['error']
    assert json.loads((run / 'proposal.json').read_bytes())['learning_gaps'] == result['learning_gaps']
    assert len(requests) == 1
    assert not {'ask_user', 'ask_codex'} & json.loads(requests[0])['pyrua_tools'].keys()
    assert not (run / 'task.zip').exists()
    assert recall_memory(memory, '示教样本') == (1, prior)
    if 'evidence_checks' in extra:
        step = draft['task']['steps'][0]
        assert step['evidence_checks'] == extra['evidence_checks']
        if not single_frame_support:
            with pytest.raises(ValueError, match='bag_supported'):
                validate_program(draft['pyrua_program'], [step], mapped=False)


@pytest.mark.skipif(not which('ffmpeg') or not which('ffprobe'), reason='requires video decoding tools')
def test_video_import_does_not_load_examples_from_existing_memory(tmp_path, monkeypatch):
    import t1_agent
    from lumina import t1_dialogue_model
    from lumina.teaching_memory import save_memory

    memory = tmp_path / 'data' / 'teaching' / 'memory.sqlite3'
    save_memory(memory, '另一个历史任务', {'session_id': 'previous', 'task': {
        'goal': '历史目标', 'steps': [{'kind': 'operation', 'action': '历史动作', 'target': '历史对象',
            'success_condition': '历史回执', 'action_block': {
                'trigger': 'verified_map_stop', 'evidence': ['F01'], 'actions': []}}]}})
    video = ROOT / 'runs' / 'board_20261120_171406_teaching_8e713dce' / 'teaching-replay.mp4'
    if not video.is_file():
        pytest.skip(f'缺少本机归档录像：{video.relative_to(ROOT)}')
    inputs = []

    def reply(stage, prompt, images, _output, _audit):
        context = json.loads(prompt.task)
        inputs.append(context)
        assert stage == 'learning' and len(images) == len(context['frames']) + 1
        assert not context['same_map_navigation_available'] and not context['reusable_skill_examples']
        assert not {'reference_goal', 'telemetry', 'site_map'}.intersection(context)
        return with_learning_coverage({'title': '录像样本', 'goal': '尝试学习场景路线',
            'uncertainties': [], 'steps': [{'kind': 'navigation', 'action': '到示教点', 'target': '原片场景',
                'success_condition': '到点', 'vln_instruction': '沿画面路线行走',
                'capability_id': None, 'evidence': [context['frames'][-1]['id']]}],
            'pyrua_program': {'schema_version': 1, 'cells': ["robo.pause('缺少同图定位')"]}}, context)

    run_id = '20261124_203000_teaching_0123abcd'
    monkeypatch.setattr(t1_dialogue_model, 'DialogueModel',
                        lambda _: lambda *args: json.dumps(reply(*args), ensure_ascii=False))
    monkeypatch.setattr(sys, 'argv', ['t1_agent.py', '--workdir', str(tmp_path), 'learn', str(video),
                                    '--cue', '新录像', '--run-id', run_id])
    assert t1_agent.main() == 1
    run = tmp_path / 'runs' / run_id
    result = json.loads((run / 'result.json').read_bytes())
    assert len(inputs) == 1 and result['status'] == 'blocked' and result['proposal_preserved']
    assert not (run / 'task.zip').exists()


@pytest.mark.parametrize('selected', ['door-v1', 'visual-reference', 'local-passage-grid', 'new-board-model',
                                     'description-only-model', 'missing-action-outcome',
                                     'placeholder-action-outcome', 'extra-navigation-gate', 'missing-joints',
                                     'missing-station-policy', 'extra-navigation-stop', 'adaptive-task-region'])
def test_workbench_learning_saves_action_and_post_action_verifier_together(tmp_path, selected):
    from zipfile import ZipFile
    from lumina.teaching_memory import recall_memory, reusable_action_blocks

    run = tmp_path / 'runs' / '20261125_210000_teaching_0123abcd'
    run.mkdir(parents=True)
    frames = [{'id': f'F{index:02}', 'offset_ms': offset, 'file': f'F{index:02}.png'}
              for index, offset in enumerate((0, 500, 1000, 1500), 1)]
    for name in ('evidence.png', *(row['file'] for row in frames)):
        Image.new('RGB', (8, 8)).save(run / name)
    session = {'session_id': run.name, 'duration_ms': 1500, 'notes': '操作后核对现场，再走到目标',
               'frames': frames, 'recording_start_ns': 10**9, 'teaching_map': {
                   'source': 'selected_site_map', 'map': {'map_id': 'demo', 'version': 'v1', 'frame': 'map'}}}
    if selected != 'missing-joints':
        session['telemetry'] = {'time_alignment': {'basis': 'same_board_clock'}, 'frames': [
            {'id': 'F03', 'mc': {'moving': False, 'fallen': False, 'form': 2}, 'joint_change': {
                'ordered_joint_samples': {'FR_KNEE_Joint': [[850, .1, None, None], [1000, .42, None, None]]}}}
        ]}
    write_json(run / 'demonstration-map-poses.json', [
        {'source_ns': 10**9 + row['offset_ms'] * 10**6, 'segment': 0,
         'pose': {'x': (index if index < 2 else index - 1) * .8, 'y': 0., 'yaw': 0.}}
        for index, row in enumerate(frames)])
    registry = tmp_path / 'data' / 'perception-models.json'
    registry.parent.mkdir()
    write_json(registry, {'door-v1': {'port': 9021, 'timeout_s': 2, 'facts': {'door_open': '识别目标门是否已打开'}},
                          'description-only-model': {'facts': {'fixture_ready': '仅有候选描述'}}})
    fact = {'door-v1': 'door_open', 'visual-reference': 'fixture_ready',
            'local-passage-grid': 'passage_clear', 'new-board-model': 'fixture_ready',
            'description-only-model': 'fixture_ready'}.get(selected, 'door_open')
    model = 'door-v1' if selected in ('missing-action-outcome', 'placeholder-action-outcome',
                                     'extra-navigation-gate', 'missing-joints', 'missing-station-policy',
                                     'extra-navigation-stop', 'adaptive-task-region') else selected
    check = {'model': model, 'facts': {fact: True}}
    if selected == 'visual-reference':
        check['settings'] = {'region': [.2, .3, .7, .8], 'positive': ['F03'], 'negative': ['F01']}
    if selected == 'local-passage-grid':
        check['settings'] = {'from_frame': 'F02', 'to_frame': 'F04'}
    after = {'evidence_checks': [check],
             'cell': f"ready = robo.fact('{fact}')\n"
                     "if ready == False:\n    robo.pause('现场条件未满足')\n"
                     "else:\n    robo.verify_evidence()"}
    program = {'schema_version': 1, 'cells': ['robo.navigate()', 'robo.learned_action()', 'robo.navigate()']}
    plan = {'title': '到点操作后前往目标', 'goal': '现场条件确认后到目标', 'uncertainties': [], 'pyrua_program': program,
            'steps': [{'kind': 'navigation', 'action': '到操作点', 'target': '原示教操作站位',
                       'success_condition': '已停稳', 'vln_instruction': '沿走廊到操作站位',
                       'arrival_heading': '面向操作工装', 'evidence': ['F02'], 'capability_id': None,
                       'station_policy': {'mode': 'fixed', 'basis': 'task_alignment',
                                          'reason': '对准原工装上的操作位置'}},
                      {'kind': 'operation', 'action': '执行已示教操作', 'target': '当前操作对象',
                       'success_condition': '观察到本步骤的目标状态', 'vln_instruction': '',
                       'arrival_heading': None, 'evidence': ['F02', 'F03'], 'capability_id': None,
                       'action_block': {'trigger': 'verified_map_stop', 'evidence': ['F02', 'F03'], 'actions': [
                           {'action': 'upper_pose', 'reason': '测试样本中的动作参数',
                            'parameters': {'targets': {'left_elbow': {'position_rad': .42}},
                                           'max_velocity_rad_s': .31}}]}, 'after_action': after},
                      {'kind': 'navigation', 'action': '到任务终点', 'target': '示教目标位置',
                       'success_condition': '目标位置停稳', 'vln_instruction': '沿当前走廊到示教目标',
                       'arrival_heading': '面向终点', 'evidence': ['F04'], 'capability_id': None}]}
    if selected == 'door-v1':
        after.pop('cell')
        after['max_retries'] = 2
        plan['steps'][1]['recovery_prompt'] = '请让开门前的观察区域。'
    if selected == 'missing-action-outcome':
        plan['steps'][1].pop('after_action')
    if selected == 'placeholder-action-outcome':
        after['cell'] = "robo.pause('动作后要另外确认现场')"
    if selected == 'extra-navigation-gate':
        program['cells'][0] = ("receipt = robo.observe()\nif receipt.vision_status == 'verified':\n    robo.navigate()\n"
                               "else:\n    robo.pause('普通导航等待视觉得出判断')")
    if selected == 'missing-station-policy':
        plan['steps'][0].pop('station_policy')
    if selected == 'adaptive-task-region':
        plan['steps'][0]['station_policy'] = {'mode': 'adaptive', 'reason': '人员把物品递到承接位置即可'}
    if selected == 'extra-navigation-stop':
        plan['steps'].insert(0, {**plan['steps'][0], 'target': '普通转角', 'evidence': ['F01']})
        program['cells'].insert(0, 'robo.navigate()')

    requests = []

    def answer(stage, prompt, images, output, audit):
        request = json.loads(prompt.task)
        requests.append(request)
        assert stage == 'learning' and 'after_action' in prompt.instructions
        assert request['board_perception_models']['door-v1']['door_open']
        assert {'door-v1', 'visual-reference', 'local-passage-grid'} <= request['board_perception_models'].keys()
        assert 'description-only-model' not in request['board_perception_models']
        assert any(image.name == 'F03.png' for image in images)
        if selected == 'new-board-model':
            assert selected not in request['board_perception_models']
            installed = json.loads(registry.read_bytes())
            installed[selected] = {'port': 9021, 'timeout_s': 2, 'facts': {fact: '本次学习新增的现场核验'}}
            write_json(registry, installed)
        return json.dumps(with_learning_coverage(plan, request), ensure_ascii=False)

    draft = learn_evidence(session, run, '', 'codex_dialogue', model_call=answer, require_heading=True,
                           require_program=True)
    assert len(requests) == 1
    memory = registry.parent / 'teaching' / 'memory.sqlite3'
    result = remember(memory, run, '到点操作', draft, require_program=True)
    if selected in ('description-only-model', 'missing-action-outcome',
                    'placeholder-action-outcome', 'extra-navigation-gate', 'missing-joints',
                    'missing-station-policy', 'extra-navigation-stop'):
        first_step = ('extra-navigation-gate', 'missing-station-policy', 'extra-navigation-stop')
        assert result['learning_gaps'][0]['step'] == (1 if selected in first_step else 2)
        if selected == 'missing-joints':
            assert 'FR_KNEE_Joint' in result['learning_gaps'][0]['reason']
        if selected in first_step:
            assert result['status'] == 'blocked' and not (run / 'task.zip').exists()
        else:
            from t1_agent import select_run_task

            assert result['status'] == 'testable' and result['testable_until_step'] == 1
            assert select_run_task(tmp_path, memory, '到点操作', run.name) == (run / 'task.zip', 1)
            with ZipFile(run / 'task.zip') as archive:
                prefix = json.loads(archive.read('task.json'))
            assert len(prefix['task']['steps']) == 1
            assert prefix['pyrua_program']['cells'] == ['robo.navigate()']
            assert [stage['step'] for stage in prefix['mapped_route']['stages']] == [1]
            assert len(json.loads((run / 'proposal.json').read_bytes())['task']['steps']) == 3
            with pytest.raises(ValueError, match='没有找到'):
                recall_memory(memory, '到点操作')
        return
    assert result['version'] == 1
    with ZipFile(run / 'task.zip') as archive:
        saved = json.loads(archive.read('task.json'))
        if selected == 'visual-reference':
            assert 'frames/F01.png' in archive.namelist()
    assert saved['task']['steps'][0]['success_condition'] == '按原厂有序回执确认同图到达、朝向和停稳'
    assert saved['mapped_route']['stages'][0]['goals'][-1]['reference_frame'] == 'F02'
    if selected == 'adaptive-task-region':
        assert not saved['mapped_route']['stages'][0]['goals'][0].get('exact_station')
    if selected == 'local-passage-grid':
        assert set(saved['mapped_route']['evidence_points']) == {'F02', 'F04'}
    recalled = recall_memory(memory, '到点操作')[1]['task']['steps'][1]
    assert recalled['after_action'] == after
    assert saved['task']['steps'][1]['after_action'] == after and saved['pyrua_program'] == program
    assert reusable_action_blocks(memory, '另一项示教')[0]['after_action'] == after
    if selected == 'door-v1':
        assert recalled['recovery_prompt'] == '请让开门前的观察区域。'
        assert saved['task']['steps'][1]['recovery_prompt'] == '请让开门前的观察区域。'


@pytest.mark.parametrize(('limit', 'accepted'), [
    (0, True), (1, True), (3, True), (-1, False), (4, False),
    (True, False), (False, False), (2.0, False), ('1', False), (None, False)])
def test_post_action_retry_limit_in_saved_program(limit, accepted):
    after = {'evidence_checks': [{'model': 'door-v1', 'facts': {'door_open': True}}], 'max_retries': limit}
    step = {'kind': 'operation', 'action_block': {'trigger': 'stationary'}, 'after_action': after}
    program = {'schema_version': 1, 'cells': ['robo.learned_action()']}
    if accepted:
        assert validate_program(program, [step], mapped=False) == program
    else:
        with pytest.raises(ValueError, match='max_retries'):
            validate_program(program, [step], mapped=False)


@pytest.mark.parametrize('prompt', [None, ' \t', 12])
def test_recovery_prompt_requires_text_in_saved_program(prompt):
    step = {'kind': 'interaction', 'recovery_prompt': prompt, 'evidence_checks': [
        {'model': 'door-v1', 'facts': {'door_open': True}}]}
    program = {'schema_version': 1, 'cells': ['robo.verify_evidence()']}
    with pytest.raises(ValueError, match='recovery_prompt'):
        validate_program(program, [step], mapped=False)


def test_single_demonstrated_pose_does_not_qualify_as_a_fixed_task_constraint():
    from lumina.teaching_session import parse_proposal

    plan = {'title': '接递来的袋子', 'goal': '接袋', 'uncertainties': [], 'steps': [
        {'kind': 'navigation', 'action': '前往交接区', 'target': '交接区', 'success_condition': '到达',
         'vln_instruction': '前往交接区', 'evidence': ['F01'], 'capability_id': None,
         'station_policy': {'mode': 'fixed', 'reason': '只拍到了这一个站位'}}]}
    with pytest.raises(ValueError, match='任务约束'):
        parse_proposal(json.dumps(plan), {'notes': '', 'frames': [{'id': 'F01'}], 'teaching_map': {'map': {}}}, {})


def test_unsupported_navigation_can_save_explicit_pause():
    program = {'schema_version': 1, 'cells': ["robo.pause('原示教缺少所选地图定位。')"]}
    assert validate_program(program, [{'kind': 'navigation'}], mapped=False) == program


def test_pickup_cannot_use_a_delivery_receipt():
    program = {'schema_version': 1, 'cells': ["robo.ask_user('delivery', '请取走袋子')"]}
    with pytest.raises(ValueError, match='pickup'):
        validate_program(program, [{'kind': 'interaction', 'handoff_kind': 'pickup'}], mapped=True)


@pytest.mark.parametrize('case', ['no_program', 'sqlite_lock'])
def test_normal_learning_preserves_the_cached_proposal_on_save_failure(tmp_path, monkeypatch, case):
    import sqlite3
    from types import SimpleNamespace
    import t1_agent

    run = tmp_path / 'runs' / '20261124_203000_teaching_0123abcd'
    run.mkdir(parents=True)
    write_json(run / 'capture-status.json', {'status': 'captured'})
    write_json(run / 'session.json', {'session_id': run.name, 'frames': []})
    draft = {'session_id': run.name, 'task': {'steps': [{'kind': 'speech'}]}}
    if case == 'sqlite_lock':
        draft['pyrua_program'] = {'schema_version': 1, 'cells': ["robo.speak('巡检结束')"]}

        def locked(*_args, **_kwargs):
            raise sqlite3.OperationalError('database is locked')

        monkeypatch.setattr(t1_agent, 'save_memory', locked)
    write_json(run / 'proposal.json', draft)
    monkeypatch.setitem(sys.modules, 'fcntl', SimpleNamespace(LOCK_EX=1, LOCK_NB=2, flock=lambda *_: None))
    monkeypatch.setattr(sys, 'argv', ['t1_agent.py', '--workdir', str(tmp_path), 'learn-session',
                                     run.name, '--cue', '巡检'])
    assert t1_agent.main() == 1
    outcome = json.loads((run / 'result.json').read_bytes())
    assert outcome['status'] == 'blocked'
    assert json.loads((run / 'proposal.json').read_bytes()) == draft
    if case == 'sqlite_lock':
        assert outcome['proposal_preserved'] is True and 'database is locked' in outcome['error']
    else:
        assert 'pyrua_program' in outcome['error']


def test_unavailable_receipt_branch_cannot_hide_invalid_tool_arguments():
    program = {'schema_version': 1, 'cells': ["receipt = robo.observe()\n"
        "if receipt.vision_status == 'verified':\n    robo.speak('巡检', '完成')\n"
        "else:\n    robo.speak('巡检完成')"]}
    with pytest.raises(ValueError, match='speak'):
        validate_program(program, [{'kind': 'speech'}], mapped=False)
