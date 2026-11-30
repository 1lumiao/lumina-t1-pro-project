from concurrent.futures import ThreadPoolExecutor
import json
from pathlib import Path
from zipfile import ZipFile

import pytest

from lumina.t1_failure_feedback import extract_failure_feedback
from lumina.t1_step_improvement import (improvement_sources, load_step_improvements, package_identity, recall_step_experience,
                                        record_failure, verify_step_improvements)


def save(path, data):
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(data), encoding='utf-8')


@pytest.fixture
def task(tmp_path):
    package = tmp_path / 'inspection.zip'
    check = {'model': 'label-detector', 'facts': {'visible': True}}
    step = {'kind': 'interaction', 'success_condition': 'Label visible', 'evidence_checks': [check]}
    with ZipFile(package, 'w') as archive:
        archive.writestr('task.json', json.dumps({
            'session_id': 'saved-1', 'source_session_id': 'demo', 'version': 2, 'cue': 'Inspect',
            'execution_policy': 'board_receipts', 'task': {'steps': [step, step]},
            'pyrua_program': {'cells': ['robo.verify_evidence()'] * 2}}))
    return package, tmp_path / 'memory'


def observation(request, visible):
    row = {'model': 'label-detector', 'request_id': request, 'capture_ns': 120, 'valid_from_ns': 110,
           'valid_through_ns': 130, 'verified': visible is True, 'facts': {'visible': visible}}
    return {'verified': visible is True, 'facts': {'visible': visible}, 'receipts': [row],
            'evidence_ns': 130, 'coherent': True,
            'status': 'unknown' if visible is None else 'verified' if visible else 'mismatch'}


def failure(package, run):
    save(run / 'task-source.json', package_identity(package))
    result = {'status': 'blocked', 'step': 2, 'session_id': 'saved-1', 'task_version': 2, 'run': str(run),
              'perception': observation('old-frame', None), 'error': '现场证据未确认：Label visible'}
    save(run / 'result.json', result)
    return result


def passed(package, run, revision, *, count=1, request='new-frame'):
    save(run / 'task-source.json', package_identity(package))
    check = {'id': revision['id'], 'policy': revision['policy'], 'step': 2,
             'last_reobservation_request_ids': ['unknown-frame'], 'reobservations': count, 'exit_confirmed': True,
             'source': 'board_perception', 'evidence': observation(request, True)}
    return {'session_id': 'saved-1', 'task_version': 2, 'run': str(run), 'status': 'completed',
            'receipt_scope': 'offline_replay', 'step_improvement_receipts': [check]}


def test_concurrent_record_verify_and_recall(task, tmp_path):
    package, memory = task
    assert load_step_improvements(memory, package) == {} and not memory.exists()
    run = tmp_path / 'first'
    failure(package, run)
    with ThreadPoolExecutor(max_workers=4) as pool:
        revisions = list(pool.map(lambda _: record_failure(memory, package, run), range(8)))
    assert all(rev == revisions[0] for rev in revisions)
    revision = revisions[0]
    assert revision['step'] == 2 and revision['failed_run_id'] == 'first'
    assert load_step_improvements(memory, package) == {'2': revision}
    assert not recall_step_experience(memory)
    second = tmp_path / 'second'
    result = passed(package, second, revision)
    with ThreadPoolExecutor(max_workers=4) as pool:
        checked = list(pool.map(lambda _: verify_step_improvements(memory, package, second, result), range(8)))
    assert all(rows == checked[0] for rows in checked) and checked[0][0]['status'] == 'verified'
    experience, = recall_step_experience(memory, evidence_kinds=['visible'])
    assert (experience['receipt_scope'], experience['failed_run_id'], experience['verification_run_id']) == (
        'offline_replay', 'first', 'second')
    assert not recall_step_experience(memory, evidence_kinds=['bag_supported'])
    duplicate = tmp_path / 'another-run'
    assert verify_step_improvements(memory, package, duplicate, passed(package, duplicate, revision))[0][
        'status'] == 'unresolved'
    with ZipFile(package, 'a') as archive:
        archive.writestr('changed.txt', 'other teaching evidence')
    assert not load_step_improvements(memory, package)
    with pytest.raises(ValueError, match='摘要不一致'):
        record_failure(memory, package, run)


@pytest.mark.parametrize('case', ['same_run', 'unexercised', 'reused', 'incomplete', 'old_frame',
                                  'other_model', 'operator', 'other_step', 'no_exit', 'no_reobservation_ids',
                                  'malformed_request_ids', 'unapplied_revision'])
def test_invalid_independent_receipt_cannot_promote(task, tmp_path, case):
    package, memory = task
    run = tmp_path / 'first'
    failure(package, run)
    revision = record_failure(memory, package, run)
    other = run if case == 'same_run' else tmp_path / 'other'
    result = passed(package, other, revision, count=0 if case == 'unexercised' else 1,
                    request={'reused': 'old-frame', 'old_frame': 'unknown-frame'}.get(case, 'new'))
    row = result['step_improvement_receipts'][0]
    if case == 'incomplete':
        row['evidence']['receipts'][0]['facts']['visible'] = False
    if case == 'other_model':
        row['evidence']['receipts'][0]['model'] = 'other-model'
    if case == 'operator':
        row['source'] = 'operator_confirmation'
    if case == 'other_step':
        row['step'] = 1
    if case == 'no_exit':
        row['exit_confirmed'] = False
    if case == 'no_reobservation_ids':
        del row['last_reobservation_request_ids']
    if case == 'malformed_request_ids':
        row['last_reobservation_request_ids'] = 'not a list'
    if case == 'unapplied_revision':
        save(other / 'task-source.json', {**package_identity(package), 'step_improvements': {}})
    rows = verify_step_improvements(memory, package, other, result)
    assert not any(r['status'] == 'verified' for r in rows) and not recall_step_experience(memory)


@pytest.mark.parametrize('case', ['cancelled', 'control_fault', 'registry_error', 'hardware', 'bad_protocol',
                                  'unknown_fact', 'unsafe_stop', 'other_session', 'wrong_run', 'real_negative'])
def test_no_policy_for_unrelated_failure(task, tmp_path, case):
    package, memory = task
    run = tmp_path / 'first'
    result = failure(package, run)
    if case == 'cancelled':
        result['status'] = 'cancelled'
    if case == 'control_fault':
        result['upper_control_fault'] = 'lost hold'
    if case == 'registry_error':
        result['perception']['registry_error'] = 'missing model'
    if case == 'hardware':
        result['error'] = 'joint disconnected'
    if case == 'bad_protocol':
        row = result['perception']['receipts'][0]
        row.pop('capture_ns')
        row.update(retryable=False, error='板载模型回执格式无效')
    if case == 'unknown_fact':
        result['perception']['facts'] = {'other': None}
    if case == 'unsafe_stop':
        result['stop_confirmed'] = False
    if case == 'real_negative':
        result['perception'] = observation('definite-negative', False)
    if case in ('other_session', 'wrong_run'):
        result['session_id' if case == 'other_session' else 'run'] = 'unrelated'
        with pytest.raises(ValueError):
            record_failure(memory, package, run, result=result)
    else:
        assert record_failure(memory, package, run, result=result) is None
    assert not memory.exists()


def test_real_v5_windows_terminal_and_board_result(tmp_path):
    runs = Path(__file__).resolve().parents[1] / 'runs'
    origin = runs / 'dialogue_20261129_220658_teaching_f01b61f7'
    package = runs / 'board_20261127_002100_teaching_e347a11f' / 'task.zip'
    if not package.is_file() or not (origin / 'terminal.json').is_file():
        pytest.skip('archived hardware receipts unavailable')
    feedback = extract_failure_feedback(origin / 'terminal.json')
    assert feedback['failed_step'] == 3 and feedback['images'] == []
    assert feedback['decision_evidence']['pyrua-selection.json']['step'] == 3
    digest = '9975fd0886da3099c7bf757f9b3125429f894c9fc2bcfcde5e2b5d9744d6e7d5'
    first = record_failure(tmp_path, package, origin / 'terminal.json', legacy_package_sha256=digest)
    second = record_failure(tmp_path, package, origin / 'board-readback' / 'result.json')
    assert first == second
    assert list(load_step_improvements(tmp_path, package)) == ['3']
    assert first['failed_run_id'] == origin.name.removeprefix('dialogue_') and first['version'] == 5
    with pytest.raises(ValueError, match='摘要不一致'):
        record_failure(tmp_path, package, origin, legacy_package_sha256='bad')
    current_result = json.loads((origin / 'terminal.json').read_bytes())
    assert record_failure(tmp_path, package, origin, result=current_result) is None
    other_producer = tmp_path / origin.name
    save(other_producer / 'terminal.json', current_result)
    save(other_producer / 'board-release.json', {'release': 'current-model-service'})
    assert record_failure(tmp_path, package, other_producer) is None


def test_board_restores_only_from_matching_terminal_once(task, tmp_path):
    package, local_memory = task
    board = tmp_path / 'board'
    board_memory = board / 'data' / 'teaching'
    run_id = '20261130_210012_teaching_1234abcd'
    local_run = tmp_path / run_id
    failure(package, local_run)
    revision = record_failure(local_memory, package, local_run)
    ref, = improvement_sources(local_memory, 'saved-1')
    assert ref == {'step': 2, 'failed_run_id': run_id, 'package_sha256': revision['package_sha256']}
    assert not improvement_sources(local_memory, 'other')
    assert improvement_sources(local_memory, None, ' INSPECT ') == [ref]
    assert not improvement_sources(local_memory, None, 'another task')
    assert load_step_improvements(board_memory, package, sources=[{**ref, 'package_sha256': 'other'}]) == {}
    assert not board_memory.exists()
    with pytest.raises(ValueError, match=run_id):
        load_step_improvements(board_memory, package, sources=[ref])
    board_run = board / 'runs' / run_id
    failure(package, board_run)
    with pytest.raises(ValueError, match='步骤与原始终态不一致'):
        load_step_improvements(board_memory, package, sources=[{**ref, 'step': 1}])
    with pytest.raises(ValueError, match='无效的示教会话编号'):
        load_step_improvements(board_memory, package, sources=[{**ref, 'failed_run_id': '../other'}])
    assert not board_memory.exists()
    assert load_step_improvements(board_memory, package, sources=[ref]) == {'2': revision}
    (board_run / 'result.json').unlink()
    assert load_step_improvements(board_memory, package, sources=[ref]) == {'2': revision}
