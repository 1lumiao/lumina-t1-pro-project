"""Collect same-step receipts from board runs and their Windows readbacks."""
import json
from pathlib import Path
from shutil import copyfile


STEP_RECEIPTS = ('decision.json', 'pyrua-selection.json', 'perception-evidence.json')
OTHER_RECEIPTS = ('motion-feedback.json', 'map-stop-selection.json', 'stage-check.json',
                  'navigation-progress.json', 'delivery-camera-ready.json')
IMAGE_NAMES = ('current-rgb.png', 'verification-rgb.png', 'current-handoff-left.jpg')


def _optional_receipt(path):
    try:
        record = json.loads(path.read_text(encoding='utf-8'))
    except (OSError, ValueError):
        return None
    return record if isinstance(record, dict) else None


def _request_ids(perception):
    rows = perception.get('receipts')
    if not isinstance(rows, list):
        return set()
    return {row['request_id'] for row in rows if isinstance(row, dict)
            and isinstance(row.get('request_id'), str) and row['request_id']}


def _matches_step(receipt, step, request_ids):
    number = receipt.get('step', receipt.get('step_number'))
    if number is not None:
        return type(number) is int and number == step
    return bool(request_ids and request_ids.intersection(_request_ids(receipt)))


def _last_decision(run, step, request_ids):
    if type(step) is not int or step < 1:
        return None, {}
    folders = [(int(suffix), path) for path in run.glob('decision-*')
               if (suffix := path.name.removeprefix('decision-')).isascii() and suffix.isdigit() and path.is_dir()]
    for _, folder in sorted(folders, reverse=True):
        records = {}
        for name in STEP_RECEIPTS:
            if (receipt := _optional_receipt(folder / name)) is not None:
                records[name] = receipt
        if any(_matches_step(record, step, request_ids) for record in records.values()):
            for name in OTHER_RECEIPTS:
                if (receipt := _optional_receipt(folder / name)) is not None:
                    records[name] = receipt
            return folder, records
    return None, {}


def failure_terminal(failed_run, result=None):
    path = Path(failed_run)
    explicit = path.name in ('terminal.json', 'result.json')
    run = path.parent if explicit else path
    if run.name == 'board-readback':
        run = run.parent
    board = run / 'board-readback' if (run / 'board-readback').is_dir() else run
    receipt = path if explicit else run / ('terminal.json' if (run / 'terminal.json').is_file() else 'result.json')
    if not explicit and not receipt.is_file() and board != run:
        receipt = board / 'result.json'
    return run, board, receipt, result if result is not None else _optional_receipt(receipt)


def extract_failure_feedback(failed_run, output_dir=None, *, allow_completed=False, recording=None, result=None):
    """Return image paths relative to the failed run or the supplied learning output."""
    run, board, receipt, result = failure_terminal(failed_run, result)
    if not isinstance(result, dict) or not isinstance(status := result.get('status'), str) or not status.strip():
        raise ValueError('失败运行缺少有效的 result.json 终态记录')
    if status.startswith('completed') and allow_completed is not True:
        raise ValueError('已完成的运行不能用作执行失败反馈')
    step = result.get('step', result.get('failed_step'))
    if step is not None and (type(step) is not int or step < 1):
        raise ValueError('失败运行 result.json 中的步骤编号无效')
    perception = result.get('perception') or {}
    verification = result.get('operation_verification') or {}
    if not perception and isinstance(verification, dict) and verification.get('exit_confirmed') is False:
        perception = verification.get('evidence') or {}
    if not isinstance(perception, dict):
        raise ValueError('失败运行 result.json 中的感知回执无效')
    request_ids = _request_ids(perception)
    folder, receipts = _last_decision(board, step, request_ids)
    if 'delivery-camera-ready.json' not in receipts:
        camera = _optional_receipt(board / 'delivery-camera-ready.json')
        identifiers = request_ids | _request_ids(receipts.get('perception-evidence.json', {}))
        if camera is not None and _matches_step(camera, step, identifiers):
            receipts['delivery-camera-ready.json'] = camera
    images = [image.relative_to(run).as_posix() for name in IMAGE_NAMES
              if folder is not None and (image := folder / name).is_file()]
    feedback = {'schema_version': 1, 'source': 'execution_failure_feedback',
                'failed_run_id': run.name.removeprefix('dialogue_'), 'terminal_receipt': receipt.relative_to(run).as_posix(),
                'status': status, 'failed_step': step, 'error': result.get('error') or result.get('reason'),
                'task_source': _optional_receipt(board / 'task-source.json') or result.get('task_source') or {},
                'upper_control_fault': result.get('upper_control_fault'),
                'perception': perception or receipts.get('perception-evidence.json', {}),
                'decision_evidence': receipts, 'images': images}
    if recording is not None:
        _check_failure_source(feedback['task_source'], recording)
    if output_dir is not None:
        return _save_failure_feedback(feedback, run, Path(output_dir))
    return feedback


def _save_failure_feedback(feedback, run, output):
    from .teaching_session import write_json

    output.mkdir(parents=True, exist_ok=True)
    copied = []
    if feedback['images']:
        images = output / 'failure-feedback'
        images.mkdir(exist_ok=True)
        for name in feedback['images']:
            source = run / name
            target = images / f'failure-{run.name}-{source.name}'
            copyfile(source, target)
            copied.append(target.relative_to(output).as_posix())
    packet = {**feedback, 'images': copied}
    write_json(output / 'failure-feedback.json', packet)
    return packet


def _check_failure_source(task_source, recording):
    """Verify the original demonstration when the failed execution identifies it."""
    if not isinstance(task_source, dict):
        return
    source = task_source.get('source_session_id')
    if not source and (selected := task_source.get('session_id')) and selected != recording.name:
        from .t1_teaching_capture import SESSION_ID, session_path

        if not isinstance(selected, str) or not SESSION_ID.fullmatch(selected):
            return
        version = session_path(recording.parent.parent, selected)
        link = _optional_receipt(version / 'learning-source.json') or {}
        source = link.get('session_id')
        if not source:
            proposal = _optional_receipt(version / 'proposal.json') or {}
            source = proposal.get('source_session_id') or proposal.get('session_id')
        if not source and (version / 'capture-status.json').is_file():
            source = selected
    if source and source != recording.name:
        raise ValueError('执行失败反馈与所选原示教不一致')


def feedback_for_relearning(failed_run, output, recording, bound_id):
    if bound_id == failed_run.name:
        bound = _optional_receipt(output / 'failure-feedback.json')
        if (bound and bound.get('failed_run_id') == bound_id
                and all((output / name).is_file() for name in bound['images'])):
            return bound
    return extract_failure_feedback(failed_run, output_dir=output, recording=recording)
