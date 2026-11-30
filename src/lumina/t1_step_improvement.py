"""Persist evidence recovery for one step of an immutable, selected teaching package."""

from contextlib import closing
import ast
import hashlib
import json
from pathlib import Path
import sqlite3
from zipfile import ZipFile

from .board_agent import _read_member
from .t1_failure_feedback import (_optional_receipt, _request_ids, extract_failure_feedback,
                                  failure_terminal)
from .t1_task_checkpoint import last_run_event
from .teaching_memory import normalize_cue


POLICY = 'reobserve_until_verified'
DATABASE = 'step-improvements.sqlite3'
# This archived producer collapsed expired camera windows and malformed replies
# into one error. Its history can justify trying fresh evidence, never a passed step.
LEGACY_HANDOFF_PRODUCERS = {'f9c4a1121bc859a0'}


def _package_data(package):
    with ZipFile(package) as archive:
        return json.loads(_read_member(archive, 'task.json', 2 * 1024 * 1024))


def package_identity(package):
    with Path(package).open('rb') as stream:
        digest = hashlib.sha256()
        for chunk in iter(lambda: stream.read(1024 * 1024), b''):
            digest.update(chunk)
        data = _package_data(stream)
    session = data['session_id']
    return {'session_id': session, 'source_session_id': data.get('source_session_id', session),
            'version': data['version'], 'package_sha256': digest.hexdigest()}


def _open(memory):
    path = Path(memory) / DATABASE
    path.parent.mkdir(parents=True, exist_ok=True)
    conn = sqlite3.connect(path)
    conn.executescript('''
        CREATE TABLE IF NOT EXISTS improvements (
            id TEXT PRIMARY KEY, package_sha256 TEXT NOT NULL, step INTEGER NOT NULL,
            body TEXT NOT NULL, UNIQUE(package_sha256, step));
        CREATE TABLE IF NOT EXISTS failures (
            id TEXT NOT NULL, run_id TEXT NOT NULL, body TEXT NOT NULL, PRIMARY KEY(id, run_id));
        CREATE TABLE IF NOT EXISTS verifications (
            id TEXT NOT NULL, run_id TEXT NOT NULL, status TEXT NOT NULL, body TEXT NOT NULL,
            PRIMARY KEY(id, run_id));
        CREATE TABLE IF NOT EXISTS verification_requests (
            id TEXT NOT NULL, request_id TEXT NOT NULL, run_id TEXT NOT NULL, PRIMARY KEY(id, request_id));
    ''')
    return conn


def _dump(data):
    return json.dumps(data, ensure_ascii=False, sort_keys=True, separators=(',', ':'))


def _read_rows(path, query, parameters=()):
    with closing(sqlite3.connect(path.resolve().as_uri() + '?mode=ro', uri=True)) as conn:
        try:
            return conn.execute(query, parameters).fetchall()
        except sqlite3.OperationalError as exc:
            # A simultaneous first writer has created the file but not committed its tables.
            if str(exc).startswith('no such table: '):
                return []
            raise


def _run_id(run, result):
    name = run.name.removeprefix('dialogue_')
    for key in ('run', 'run_id'):
        if key in result and str(result[key]).replace('\\', '/').rstrip('/').split('/')[-1] != name:
            raise ValueError('运行目录与终态记录的运行编号不一致')
    return name


def _bind(identity, run, board, result, *, task_source, checkpoint=None, legacy_digest=None, receipt=None):
    run_id = _run_id(run, result)
    sources = [source for source in (result.get('task_source'), task_source) if source]
    if board != run:
        if source := _optional_receipt(run / 'task-source.json'):
            sources.append(source)
        # The relay may add Windows metadata but must describe the same board run.
        other = run / 'terminal.json' if receipt == board / 'result.json' else board / 'result.json'
        if original := _optional_receipt(other):
            _run_id(run, original)
            for field in ('session_id', 'task_version', 'step', 'status', 'perception', 'package_sha256'):
                if field in original and field in result and original[field] != result[field]:
                    raise ValueError('工作台终态与板端回执不一致')
            if original.get('task_source'):
                sources.append(original['task_source'])
    alias = {'session_id': 'session_id', 'task_version': 'version', 'source_session_id': 'source_session_id',
             'package_sha256': 'package_sha256'}
    terminal = {key: result[field] for field, key in alias.items() if field in result}
    for source in [terminal, *sources]:
        if not isinstance(source, dict) or any(source[k] != identity[k] or type(source[k]) != type(identity[k])
                                                for k in identity if k in source):
            raise ValueError('运行回执与所选任务版本、原示教或包摘要不一致')
    if not any('session_id' in row and 'version' in row for row in [terminal, *sources]):
        raise ValueError('运行回执缺少任务版本标识')
    if legacy_digest is not None and legacy_digest != identity['package_sha256']:
        raise ValueError('历史回执所绑定的任务包摘要不一致')
    if any(row.get('package_sha256') for row in [terminal, *sources]):
        return 'execution_digest'
    if checkpoint:
        if (checkpoint.get('run_id') != run_id or checkpoint.get('task_session_id') != identity['session_id']
                or checkpoint.get('task_version') != identity['version']):
            raise ValueError('历史运行断点与所选任务不一致')
    else:
        selected = last_run_event(board, 'task_selected') or {}
        if selected.get('session_id') != identity['session_id'] or selected.get('version') != identity['version']:
            raise ValueError('历史回执缺少可独立核对的任务选择或断点')
    return 'archived_package_digest' if legacy_digest else 'corroborated_session_version'


def _failure_checks(data, number, result):
    steps = data['task']['steps']
    program = data.get('pyrua_program') or {}
    cells = program.get('cells', [])
    if (data.get('execution_policy') != 'board_receipts' or type(number) is not int
            or not 1 <= number <= min(len(steps), len(cells))):
        return None
    step = steps[number - 1]
    failed_effect = (result.get('operation_verification') or {}).get('exit_confirmed') is False
    definition = step.get('after_action', {}) if failed_effect else step
    checks = definition.get('evidence_checks')
    if not checks:
        return None
    calls = (node.func for node in ast.walk(ast.parse(cells[number - 1])) if isinstance(node, ast.Call))
    if not failed_effect and not any(isinstance(func, ast.Attribute) and isinstance(func.value, ast.Name)
                                     and func.value.id == 'robo' and func.attr in ('verify_evidence', 'fact')
                                     for func in calls):
        return None
    return step, [{'model': row['model'], 'facts': row['facts']} for row in checks]


def _failure_classification(result, feedback, checks, *, legacy_producer):
    obs = feedback['perception']
    rows = obs.get('receipts')
    if (obs.get('status') != 'unknown' or obs.get('verified') is not False
            or not isinstance(rows, list) or not rows or not _request_ids(obs) or obs.get('registry_error')):
        return False
    models = {c['model'] for c in checks}
    expected = {key: c['model'] for c in checks for key in c['facts']}
    if (not isinstance(obs.get('facts'), dict) or set(obs['facts']) != set(expected)
            or any(not isinstance(row, dict) or row.get('model') not in models
                   or not isinstance(row.get('request_id'), str) or not row['request_id'] for row in rows)):
        return False
    if {row['model'] for row in rows} != models:
        return None
    ambiguous = False
    for row in rows:
        if type(row.get('capture_ns')) is int and isinstance(row.get('facts'), dict):
            if (not row['facts'] or row.get('error') or row['capture_ns'] < 1
                    or any(expected.get(k) != row['model'] or v != obs['facts'].get(k) for k, v in row['facts'].items())):
                return None
            continue
        if (row.get('status') in ('no_fresh_frame', 'unmatched_observation', 'outside_observation_window')
                or row.get('retryable') is True):
            continue
        if (row['model'] == 'local-passage-grid' and row.get('departure_after_ns') is None
                and row.get('error') == '未共同确认挂稳和递袋者松手，未开始核验返程净空'):
            continue
        details = row.get('details') or {}
        if (legacy_producer in LEGACY_HANDOFF_PRODUCERS and row['model'] == 'efficienttam-s-handoff'
                and row.get('retryable') is False and row.get('error') == '板载模型回执与本次观测不一致'
                and details.get('handle_visible') is False and details.get('support_frames') == 0
                and type(details.get('grounding_capture_ns')) is int and obs['facts'].get('bag_supported') is None):
            ambiguous = True
            continue
        return None
    error = result.get('error') or ''
    if ambiguous and error == 'efficienttam-s-handoff：板载模型回执与本次观测不一致':
        return 'ambiguous_historical_observation_no_original_image'
    verification = result.get('operation_verification') or {}
    if (error.startswith('现场证据未确认') or
            (result.get('status') == 'failed' and verification.get('exit_confirmed') is False
             and verification.get('evidence') == obs and error.startswith('现场观测未达到操作完成条件'))):
        return 'insufficient_step_evidence'
    return None


def record_failure(memory, package, run, *, result=None, identity=None, legacy_package_sha256=None, expected_step=None):
    """Bind the failed predicate and a single recovery policy; never rewrite the teaching archive."""
    path = run
    archived = result is None
    run, board, receipt, result = failure_terminal(path, result)
    if not isinstance(result, dict):
        raise ValueError('失败运行缺少终态记录')
    if (result.get('status') not in ('blocked', 'failed') or result.get('upper_control_fault')
            or result.get('stop_confirmed') is False or result.get('cleanup_errors')
            or result.get('decision_source') not in (None, 'learned_program')):
        return None
    if not (result.get('perception') or (result.get('operation_verification') or {}).get('exit_confirmed') is False):
        return None
    feedback = extract_failure_feedback(path, result=result)
    number = feedback['failed_step']
    if expected_step is not None and number != expected_step:
        raise ValueError('改进来源指定的步骤与原始终态不一致')
    task_data = _package_data(package)
    match = _failure_checks(task_data, number, result)
    if not match:
        return None
    step, checks = match
    legacy_producer = None
    if archived and not (feedback['task_source'].get('package_sha256') or result.get('package_sha256')):
        release = (_optional_receipt(run / 'board-release.json') or {}).get('release') or feedback['task_source'].get('release')
        if isinstance(release, str):
            legacy_producer = release.replace('\\', '/').rstrip('/').split('/')[-1]
    classification = _failure_classification(result, feedback, checks, legacy_producer=legacy_producer)
    if not classification:
        return None
    if decision_obs := feedback['decision_evidence'].get('perception-evidence.json'):
        if (_request_ids(decision_obs) != _request_ids(feedback['perception'])
                or decision_obs.get('step', number) != number):
            raise ValueError('失败步骤的决策与终态引用了不同观测')
    identity = identity or package_identity(package)
    checkpoint = _optional_receipt(board / 'checkpoint.json')
    binding = _bind(identity, run, board, result, task_source=feedback['task_source'], checkpoint=checkpoint,
                    legacy_digest=legacy_package_sha256, receipt=receipt)
    run_id = feedback['failed_run_id']
    if checkpoint and number in checkpoint.get('completed_steps', []):
        raise ValueError('终态失败步骤与断点已通过步骤矛盾')
    digest = identity['package_sha256']
    revision_id = hashlib.sha256(f'{digest}/{number}/{POLICY}'.encode()).hexdigest()
    revision = {**identity, 'id': revision_id, 'step': number, 'policy': POLICY, 'failed_run_id': run_id,
                'checks': checks, 'success_condition': step['success_condition'], 'kind': step['kind'],
                'handoff_kind': step.get('handoff_kind')}
    if cue := task_data.get('cue'):
        revision['cue'] = normalize_cue(cue)
    source = {'run_id': run_id, 'terminal_receipt': feedback['terminal_receipt'],
              'status': feedback['status'], 'error': feedback['error'], 'binding': binding, 'classification': classification,
              'perception': feedback['perception'], 'images': feedback['images']}
    with closing(_open(memory)) as conn, conn:
        conn.execute('BEGIN IMMEDIATE')
        conn.execute('INSERT OR IGNORE INTO improvements VALUES (?, ?, ?, ?)',
                     (revision_id, digest, number, _dump(revision)))
        previous = conn.execute('SELECT body FROM failures WHERE id=? AND run_id=?', (revision_id, run_id)).fetchone()
        if previous:
            saved = json.loads(previous[0])
            if any(saved[field] != source[field] for field in ('status', 'perception', 'error')):
                raise ValueError('同一失败运行的已保存回执与本次导入不一致')
            # Allow older receipts to acquire provenance that the board has since read back.
            if 'classification' not in saved:
                conn.execute('UPDATE failures SET body=? WHERE id=? AND run_id=?',
                             (_dump({**saved, 'classification': classification}), revision_id, run_id))
        else:
            conn.execute('INSERT INTO failures VALUES (?, ?, ?)', (revision_id, run_id, _dump(source)))
        row = conn.execute('SELECT body FROM improvements WHERE id=?', (revision_id,)).fetchone()
    return json.loads(row[0])


def improvement_sources(memory, session_id, cue=None):
    """Send only references; the board must validate its own original terminal receipt."""
    path = Path(memory) / DATABASE
    if not path.is_file() or not (session_id or cue):
        return []
    field, value = ('$.session_id', session_id) if session_id else ('$.cue', normalize_cue(cue))
    rows = _read_rows(path, """SELECT step, package_sha256, json_extract(body, '$.failed_run_id')
                               FROM improvements WHERE json_extract(body, ?)=? ORDER BY step""", (field, value))
    return [{'step': step, 'package_sha256': digest, 'failed_run_id': origin} for step, digest, origin in rows]


def load_step_improvements(memory, package, *, identity=None, sources=()):
    from .t1_teaching_capture import session_path

    path = Path(memory) / DATABASE
    exists = path.is_file()
    if not exists and not sources:
        return {}
    identity = identity or package_identity(package)
    revisions = {}
    if exists:
        rows = _read_rows(path, 'SELECT step, body FROM improvements WHERE package_sha256=? ORDER BY step',
                          (identity['package_sha256'],))
        revisions = {str(step): json.loads(body) for step, body in rows}
    for ref in sources or ():
        if not isinstance(ref, dict) or not isinstance(ref.get('package_sha256'), str):
            raise ValueError('无效的改进来源')
        if ref['package_sha256'] != identity['package_sha256']:
            continue
        step = ref.get('step')
        if type(step) is not int or step < 1 or not isinstance(ref.get('failed_run_id'), str):
            raise ValueError('改进来源缺少步骤或运行编号')
        failed = session_path(Path(memory).parent.parent, ref['failed_run_id'])
        if str(step) in revisions:
            continue
        try:
            change = record_failure(memory, package, failed, identity=identity, expected_step=step,
                                    legacy_package_sha256=ref['package_sha256'])
            if not change:
                raise ValueError('原始终态没有该步骤可恢复的感知失败')
        except ValueError as exc:
            raise ValueError(f'无法从板端原始运行 {failed.name} 恢复第 {step} 步改进：{exc}') from exc
        revisions[str(step)] = change
    return revisions


def _verified_evidence(revision, row):
    from .t1_program_perception import _observation

    evidence = row.get('evidence')
    if (not isinstance(evidence, dict) or row.get('exit_confirmed') is not True or row.get('source') not in
            ('board_operation_evidence', 'board_perception_branch', 'board_perception')
            or evidence.get('verified') is not True or evidence.get('status') != 'verified'):
        return False
    expected = {key: val for check in revision['checks'] for key, val in check['facts'].items()}
    models = {key: check['model'] for check in revision['checks'] for key in check['facts']}
    receipts = evidence.get('receipts')
    if not isinstance(receipts, list) or not receipts or len(_request_ids(evidence)) != len(receipts):
        return False
    measured = {}
    for receipt in receipts:
        facts = receipt.get('facts')
        capture = receipt.get('capture_ns')
        start, end = receipt.get('valid_from_ns'), receipt.get('valid_through_ns')
        if (not isinstance(facts, dict) or not facts or receipt.get('verified') is not True
                or any(type(v) is not int for v in (start, capture, end)) or not 0 < start <= capture <= end
                or any(key in measured or key not in models or models[key] != receipt.get('model')
                       or type(val) != type(expected[key]) or val != expected[key] for key, val in facts.items())):
            return False
        measured.update(facts)
    if measured != expected or evidence.get('facts') != expected:
        return False
    if revision.get('handoff_kind') == 'pickup' and not any('departure_after_ns' in r for r in receipts):
        return False
    # Recheck the program's original time windows, including staged pickup clearance.
    return _observation(receipts, expected, coherent=bool(revision.get('handoff_kind')))['verified']


def verify_step_improvements(memory, package, run, result, *, identity=None):
    """Record the later run's own step result. A plain pass cannot validate a recovery."""
    receipts = result.get('step_improvement_receipts')
    if not isinstance(receipts, list) or not receipts or not (Path(memory) / DATABASE).is_file():
        return []
    identity = identity or package_identity(package)
    run, board, _, _ = failure_terminal(run, result)
    source = _optional_receipt(board / 'task-source.json') or result.get('task_source') or {}
    _bind(identity, run, board, result, task_source=source)
    run_id = _run_id(run, result)
    reports = []
    with closing(_open(memory)) as conn, conn:
        conn.execute('BEGIN IMMEDIATE')
        for row in receipts:
            if (not isinstance(row, dict) or type(row.get('step')) is not int
                    or row.get('policy') != POLICY or not isinstance(row.get('id'), str)):
                continue
            key = row.get('id')
            if ('step_improvements' in source and
                    source['step_improvements'].get(str(row['step']), {}).get('id') != key):
                continue
            revision = conn.execute('SELECT body FROM improvements WHERE id=? AND step=? AND package_sha256=?',
                                    (key, row['step'], identity['package_sha256'])).fetchone()
            if not revision:
                continue
            revision = json.loads(revision[0])
            previous = conn.execute('SELECT body FROM verifications WHERE id=? AND run_id=?',
                                    (key, run_id)).fetchone()
            if previous:
                reports.append(json.loads(previous[0]))
                continue
            failures = list(conn.execute('SELECT run_id, body FROM failures WHERE id=?', (key,)))
            if any(origin == run_id for origin, _ in failures):
                continue
            count = row.get('reobservations')
            status = 'unresolved'
            if _verified_evidence(revision, row) and type(count) is int:
                ids = _request_ids(row['evidence'])
                retries = row.get('last_reobservation_request_ids')
                if count == 0:
                    status = 'passed_without_reobservation'
                elif count > 0 and isinstance(retries, list) and retries and all(isinstance(r, str) and r for r in retries):
                    rejected = set(retries)
                    for _, failure in failures:
                        rejected.update(_request_ids(json.loads(failure)['perception']))
                    if (not ids.intersection(rejected)
                            and not any(conn.execute('SELECT 1 FROM verification_requests WHERE id=? AND request_id=?',
                                                     (key, request)).fetchone() for request in ids)):
                        status = 'verified'
                        conn.executemany('INSERT INTO verification_requests VALUES (?, ?, ?)',
                                         [(key, request, run_id) for request in ids])
            report = {'id': key, 'step': row['step'], 'policy': POLICY, 'status': status,
                      'failed_run_id': revision['failed_run_id'], 'verification_run_id': run_id,
                      'package_sha256': identity['package_sha256'], 'step_receipt': row,
                      'receipt_scope': result.get('receipt_scope', 'board_execution')}
            conn.execute('INSERT INTO verifications VALUES (?, ?, ?, ?)', (key, run_id, status, _dump(report)))
            reports.append(report)
    return reports


def recall_step_experience(memory, *, evidence_kinds=None):
    path = Path(memory) / DATABASE
    if not path.is_file():
        return []
    requested = set(evidence_kinds) if evidence_kinds is not None else None
    lessons = []
    rows = _read_rows(path, """SELECT i.body, v.body FROM improvements i JOIN verifications v ON i.id=v.id
                               WHERE v.rowid IN (
                                   SELECT MIN(rowid) FROM verifications WHERE status='verified'
                                   GROUP BY id, json_extract(body, '$.receipt_scope')) ORDER BY i.id, v.rowid""")
    for stored, checked in rows:
        revision, report = json.loads(stored), json.loads(checked)
        models = sorted({check['model'] for check in revision['checks']})
        facts = sorted(name for check in revision['checks'] for name in check['facts'])
        if requested is not None and not requested.intersection(models + facts):
            continue
        lessons.append({k: report[k] for k in ('id', 'step', 'policy', 'receipt_scope',
                        'failed_run_id', 'verification_run_id', 'package_sha256')})
        lessons[-1].update(applicable_models=models, applicable_facts=facts,
                           lesson='本步证据不足时维持当前步骤，取得新观测并按原条件复验；取消和实际故障仍按原流程处理。')
    return lessons
