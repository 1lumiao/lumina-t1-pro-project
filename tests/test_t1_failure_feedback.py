import json
import subprocess
import sys
from types import SimpleNamespace
from zipfile import ZipFile

import pytest
from PIL import Image

import t1_agent
from learning_fixtures import with_learning_coverage
from lumina import t1_dialogue_model
from lumina.t1_failure_feedback import extract_failure_feedback
from lumina.teaching_session import new_run, write_json
from test_t1_teaching_workflow import record_fixture


def read_json(path):
    return json.loads(path.read_text(encoding='utf-8'))


def failed_execution(failed, learning_id):
    failed.mkdir(parents=True)
    write_json(failed / 'result.json', {'status': 'blocked', 'step': 2, 'error': 'verification unavailable',
                                        'upper_control_fault': 'hold feedback lost'})
    write_json(failed / 'task-source.json', {'session_id': learning_id, 'version': 1})
    for index, marker, step in ((9, 'decision', 2), (1000, 'pyrua-selection', 2), (1001, 'decision', 1)):
        folder = failed / f'decision-{index:03d}'
        folder.mkdir()
        write_json(folder / f'{marker}.json', {'step': step, 'iteration': index})
    folder = failed / 'decision-1000'
    for name in ('motion-feedback', 'map-stop-selection', 'stage-check', 'navigation-progress', 'delivery-camera-ready'):
        write_json(folder / f'{name}.json', {'fixture': name})
    write_json(folder / 'perception-evidence.json', {'status': 'unknown', 'facts': {'visible': None}})
    for name in ('current-rgb.png', 'verification-rgb.png', 'current-handoff-left.jpg'):
        Image.new('RGB', (8, 8)).save(folder / name)
    return folder


def test_extracts_last_matching_decision_in_execution_order_and_copies_images(tmp_path):
    run = tmp_path / 'failure'
    folder = failed_execution(run, 'learned-version')
    output = tmp_path / 'new-learning'
    before = extract_failure_feedback(run)
    assert not (run / 'failure-feedback.json').exists()
    feedback = extract_failure_feedback(run, output)
    assert feedback == read_json(output / 'failure-feedback.json')
    assert feedback['schema_version'] == 1 and feedback['source'] == 'execution_failure_feedback'
    assert (feedback['failed_run_id'], feedback['status'], feedback['failed_step']) == (run.name, 'blocked', 2)
    assert feedback['error'] == 'verification unavailable' and feedback['upper_control_fault'] == 'hold feedback lost'
    assert feedback['task_source'] == {'session_id': 'learned-version', 'version': 1}
    assert feedback['perception'] == read_json(folder / 'perception-evidence.json')
    assert feedback['decision_evidence'] == {path.name: read_json(path) for path in folder.glob('*.json')}
    assert {path.name for path in folder.iterdir() if path.suffix in ('.jpg', '.png')} == {
        'current-rgb.png', 'verification-rgb.png', 'current-handoff-left.jpg'}
    assert len(feedback['images']) == len(before['images']) == 3
    for original, copied in zip(before['images'], feedback['images']):
        name = (run / original).name
        assert copied == f'failure-feedback/failure-{run.name}-{name}'
        assert (output / copied).read_bytes() == (run / original).read_bytes()


@pytest.mark.parametrize('raw', [None, 'bad json', '[]', '{}', '{"status":null}',
                                 '{"status":"failed","step":"one"}', '{"status":"failed","perception":"bad"}',
                                 '{"status":"completed"}', '{"status":"completed_by_stage_confirmation"}'])
def test_rejects_missing_invalid_or_completed_result_without_writing(tmp_path, raw):
    if raw is not None:
        (tmp_path / 'result.json').write_text(raw, encoding='utf-8')
    with pytest.raises(ValueError):
        extract_failure_feedback(tmp_path, tmp_path / 'out')
    assert not (tmp_path / 'out').exists()


def test_extraction_of_completed_status_requires_explicit_override(tmp_path):
    write_json(tmp_path / 'result.json', {'status': 'completed_by_stage_confirmation', 'step': 2})
    assert extract_failure_feedback(tmp_path, allow_completed=True)['status'] == 'completed_by_stage_confirmation'


def test_matches_perception_only_and_does_not_attribute_an_unrelated_step(tmp_path):
    folder = tmp_path / 'decision-002'
    folder.mkdir()
    write_json(folder / 'perception-evidence.json', {'step': 2, 'status': 'unknown'})
    terminal = {'status': 'failed', 'step': 2, 'perception': {'status': 'failed'}}
    write_json(tmp_path / 'result.json', terminal)
    feedback = extract_failure_feedback(tmp_path)
    assert feedback['decision_evidence']['perception-evidence.json']['step'] == 2
    assert feedback['perception'] == terminal['perception']
    write_json(tmp_path / 'result.json', {**terminal, 'step': 3})
    assert extract_failure_feedback(tmp_path)['decision_evidence'] == {}


def test_legacy_receipts_link_to_terminal_observation_by_request_id(tmp_path):
    folder = tmp_path / 'decision-002'
    folder.mkdir()
    observation = {'status': 'unknown', 'receipts': [{'request_id': 'current-observation'}]}
    write_json(folder / 'perception-evidence.json', observation)
    write_json(tmp_path / 'delivery-camera-ready.json', observation)
    write_json(tmp_path / 'result.json', {'status': 'failed', 'step': 3,
                                          'operation_verification': {'exit_confirmed': False, 'evidence': observation}})
    result = extract_failure_feedback(tmp_path)
    assert result['failed_step'] == 3
    assert result['perception'] == observation
    assert result['decision_evidence'] == {'perception-evidence.json': observation,
                                           'delivery-camera-ready.json': observation}
    other = {'status': 'unknown', 'receipts': [{'request_id': 'previous-observation'}]}
    write_json(tmp_path / 'delivery-camera-ready.json', other)
    assert 'delivery-camera-ready.json' not in extract_failure_feedback(tmp_path)['decision_evidence']


@pytest.mark.parametrize('mode', ['same-run', 'missing-run', 'different-demonstration'])
def test_relearn_rejects_unusable_feedback_without_touching_former_run(tmp_path, monkeypatch, capsys, mode):
    source = new_run(tmp_path / 'runs')
    write_json(source / 'capture-status.json', {'status': 'captured'})
    failed = new_run(tmp_path / 'runs')
    selected = new_run(tmp_path / 'runs')
    write_json(selected / 'learning-source.json', {'session_id': selected.name})
    write_json(failed / 'task-source.json', {'session_id': selected.name})
    terminal = {'status': 'failed', 'step': 1}
    write_json(failed / 'result.json', terminal)
    new_id = '20261119_190200_teaching_00000003'
    args = [t1_agent.__file__, '--workdir', str(tmp_path), 'relearn', 'inspect',
            '--run-id', failed.name if mode == 'same-run' else new_id, '--source-session-id', source.name,
            '--failure-run', '20261119_190100_teaching_00000009' if mode == 'missing-run' else failed.name]
    monkeypatch.setattr(sys, 'argv', args)
    monkeypatch.setitem(sys.modules, 'fcntl', SimpleNamespace(LOCK_EX=1, LOCK_NB=2, flock=lambda *_: None))
    assert t1_agent.main() == 1
    receipt = json.loads(capsys.readouterr().out.splitlines()[-1])
    assert receipt['status'] == 'blocked'
    assert ('不一致' if mode == 'different-demonstration' else '运行编号') in receipt['error']
    assert read_json(failed / 'result.json') == terminal
    assert not (tmp_path / 'runs' / new_id / 'failure-feedback.json').exists()


def plan(revise):
    steps = [
        {'kind': 'speech', 'action': 'Announce inspection', 'target': 'Start', 'success_condition': 'Spoken',
         'evidence': ['F01'], 'capability_id': None, 'arrival_heading': None, 'vln_instruction': ''},
        {'kind': 'operation', 'action': 'Inspect raised arms', 'target': 'Arms', 'success_condition': 'Visible',
         'evidence': ['F01', 'F02'], 'capability_id': None, 'arrival_heading': None, 'vln_instruction': '',
         'action_block': {'trigger': 'stationary', 'evidence': ['F02'], 'actions': [
             {'action': 'preset_motion', 'parameters': {'motion_id': 2015}, 'reason': 'Measured demonstration'}]},
         'after_action': {'evidence_checks': [{'model': 'visual-reference', 'facts': {'visible': True},
             'settings': {'region': [.1, .1, .9, .9], 'positive': ['F02'], 'negative': ['F01']}}]}},
    ]
    if revise:
        steps[1]['after_action']['max_retries'] = 1
        steps[1]['recovery_prompt'] = '请移开挡住手臂的物体'
    return {'title': 'Inspect', 'goal': 'Inspect arms', 'steps': steps, 'uncertainties': [],
            'pyrua_program': {'schema_version': 1, 'cells': ["robo.speak('Start')", 'robo.learned_action()']}}


def test_relearn_cli_attaches_failed_images_and_recalls_revised_program_in_new_process(tmp_path, monkeypatch, capsys):
    source = new_run(tmp_path / 'runs')
    record_fixture(source)
    capture = source / 'capture-status.json'
    write_json(capture, {**read_json(capture), 'status': 'captured'})
    monkeypatch.setitem(sys.modules, 'fcntl', SimpleNamespace(LOCK_EX=1, LOCK_NB=2, flock=lambda *_: None))
    original = '20261119_190000_teaching_00000001'
    failed = tmp_path / 'runs' / '20261119_190100_teaching_00000002'
    revised = '20261119_190200_teaching_00000003'
    failed_execution(failed, original)
    packets = []
    dialogue_model = t1_dialogue_model.DialogueModel

    def respond(run):
        model = dialogue_model(run)

        def answer(_wait):
            pending = read_json(model.root / 'pending.json')['request_id']
            folder = model.root / pending
            packet = read_json(folder / 'request.json')
            task = json.loads(packet['task'])
            packets.append((packet, task))
            proposal = with_learning_coverage(plan('execution_failure_feedback' in task), task)
            t1_dialogue_model.write_packet(folder / 'reply.json', t1_dialogue_model.response_payload(pending, proposal))

        model.idle = answer
        return model

    monkeypatch.setattr(t1_dialogue_model, 'DialogueModel', respond)
    argv = [t1_agent.__file__, '--workdir', str(tmp_path)]
    for cmd in (['learn-session', source.name, '--cue', 'inspect', '--run-id', original],
                ['relearn', 'inspect', '--run-id', revised, '--failure-run', failed.name]):
        monkeypatch.setattr(sys, 'argv', [*argv, *cmd])
        code = t1_agent.main()
        result = json.loads(capsys.readouterr().out.splitlines()[-1])
        assert code == 0 and result['status'] == 'learned', result
    assert len(packets) == 2
    packet, task = packets[-1]
    feedback = task['execution_failure_feedback']
    assert task['evidence_requirements']['channels']['visual'] == [row['id'] for row in task['frames']]
    assert {attachment['label'] for attachment in packet['attachments'] if attachment['label'].startswith('failure-')} == {
        path.split('/')[-1] for path in feedback['images']}
    assert 'Fxx' in packet['instructions'] and 'recovery_prompt' in packet['instructions']
    run = tmp_path / 'runs' / revised
    assert read_json(run / 'failure-feedback.json') == feedback
    for filename in ('learning-source.json', 'proposal.json', 'result.json'):
        assert read_json(run / filename)['failure_feedback_run_id'] == failed.name
    recalled = subprocess.run([sys.executable, *argv, 'recall', 'inspect'], capture_output=True,
                              encoding='utf-8', check=True)
    revision = json.loads(recalled.stdout)
    assert revision['version'] == 2
    draft = revision['draft']
    assert draft['failure_feedback_run_id'] == failed.name
    with ZipFile(run / 'task.zip') as package:
        assert json.loads(package.read('task.json'))['task'] == draft['task']
    steps = draft['task']['steps']
    assert steps[0] == read_json(tmp_path / 'runs' / original / 'proposal.json')['task']['steps'][0]
    assert steps[1]['recovery_prompt'] == '请移开挡住手臂的物体' and steps[1]['after_action']['max_retries'] == 1
