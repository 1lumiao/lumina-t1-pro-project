"""Step-boundary persistence for an explicitly selected T1 execution."""
import json
import os
from pathlib import Path
import sys
import time

from .t1_dialogue_model import write_packet
from .teaching_memory import normalize_cue


def write_checkpoint(run, payload):
    """Publish the next step only after all state changes for the completed step."""
    run = Path(run)
    record = {**payload, 'schema_version': 1, 'run_id': run.name,
              'cue': normalize_cue(payload['cue']), 'updated_ns': time.time_ns()}
    write_packet(run / 'checkpoint.json', record)


def last_run_event(run, name):
    try:
        with (run / "run-events.jsonl").open("rb") as stream:
            marker = f'"event": "{name}"'.encode()
            position = stream.seek(0, os.SEEK_END)
            head = b""
            while position:
                size = min(position, 65536)
                position -= size
                stream.seek(position)
                lines = (stream.read(size) + head).split(b"\n")
                head = lines.pop(0) if position else b""
                for line in reversed(lines):
                    if marker in line:
                        try:
                            packet = json.loads(line)
                        except ValueError:
                            continue
                        if isinstance(packet, dict) and packet.get("event") == name:
                            return packet
    except OSError:
        pass
    return None


def record_resume(run, previous_id, step):
    line = json.dumps({'event': 'resumed_from', 'resumed_from': previous_id, 'step': step}, ensure_ascii=False)
    path = run / 'run-events.jsonl'
    # Detached workers already send stdout directly to this file.
    try:
        redirected = os.path.samestat(os.fstat(sys.stdout.fileno()), path.stat())
    except (OSError, ValueError):
        redirected = False
    if not redirected:
        with path.open('a', encoding="utf-8") as stream:
            stream.write(line + '\n')
    print(line, flush=True)


def _read_record(path):
    try:
        record = json.loads(path.read_text(encoding="utf-8"))
    except (OSError, ValueError) as error:
        raise ValueError(f'无法读取 {path.name}：{error}') from error
    if not isinstance(record, dict):
        raise ValueError(f'{path.name} 缺少有效记录')
    return record


def load_resumable_checkpoint(previous_run, *, boot_id, cue, task_session_id, task_version,
                              max_age_s=1800, current_holding=None, localized=None):
    """Load only the named run, fail closed on unknown identity, progress or prerequisites."""
    previous_run = Path(previous_run)
    record = _read_record(previous_run / 'checkpoint.json')
    if (type(record.get('schema_version')) is not int or record['schema_version'] != 1
            or record.get('run_id') != previous_run.name):
        raise ValueError('断点格式或来源运行编号不匹配')
    if not isinstance(boot_id, str) or not boot_id.strip() or record.get('boot_id') != boot_id:
        raise ValueError('断点 boot_id 与本次开机不匹配')
    if (not isinstance(record.get('cue'), str) or not isinstance(cue, str)
            or normalize_cue(record['cue']) != normalize_cue(cue)
            or not isinstance(task_session_id, str) or not task_session_id.strip()
            or record.get('task_session_id') != task_session_id
            or type(task_version) is not int or type(record.get('task_version')) is not int
            or record['task_version'] != task_version):
        raise ValueError('断点召回词、任务会话或版本不匹配')
    terminal = previous_run / 'result.json'
    if terminal.exists():
        result = _read_record(terminal)
    else:
        # The board uses this existing fallback when publishing result.json failed.
        event = last_run_event(previous_run, 'run_terminal')
        result = event.get('result', {}) if event else None
    if result is not None:
        status = result.get('status') if isinstance(result, dict) else None
        if not isinstance(status, str) or not status:
            raise ValueError('无法确认原运行终态')
        if status.startswith('completed') or status == 'cancelled':
            raise ValueError(f'原运行已结束，无法续跑：{status}')
    updated = record.get('updated_ns')
    if type(updated) is not int or not 0 <= time.time_ns() - updated <= max_age_s * 1_000_000_000:
        raise ValueError('断点已过期或时间戳无效')
    if type(record.get('carrying')) is not bool or type(record.get('mapped')) is not bool:
        raise ValueError('断点缺少持位或定位状态')
    if record['carrying'] and current_holding is not True:
        raise ValueError('断点要求带载，当前持位未确认')
    if record['mapped'] and localized is not True:
        raise ValueError('地图断点要求当前同图定位已确认')
    step = record.get('step')
    completed = record.get('completed_steps')
    if (type(step) is not int or step < 1 or not isinstance(completed, list)
            or len(completed) != step - 1
            or any(type(number) is not int or number != i for i, number in enumerate(completed, 1))):
        raise ValueError('断点下一步骤与已完成步骤不一致')
    indexes = record.get('map_indexes')
    if (not isinstance(indexes, dict) or (indexes and not record['mapped'])
            or any(not key.isascii() or not key.isdigit() or not 0 < int(key) < step
                   or type(index) is not int or index < 0 for key, index in indexes.items())
            or 'block_arrival' not in record
            or (record['block_arrival'] is not None and
                (not record['mapped'] or not isinstance(record['block_arrival'], str) or not record['block_arrival']))):
        raise ValueError('断点路线进度或到站回执无效')
    return record


def restore_progress(record, previous_run, run, steps, map_progress, memory, route_binding):
    """Restore confirmed history for the same route, excluding any later partial stage."""
    if record['step'] > len(steps):
        raise ValueError('断点没有待执行的步骤')
    if record['mapped'] != (map_progress is not None):
        raise ValueError('断点导航模式与当前任务不匹配')
    old_binding = previous_run / 'route-binding.json'
    if (_read_record(old_binding) if old_binding.exists() else None) != route_binding:
        raise ValueError('断点的本次路线绑定已改变')
    if map_progress is not None:
        indexes = {int(key): index for key, index in record['map_indexes'].items()}
        if any(index > len(map_progress.goals(step)) for step, index in indexes.items()):
            raise ValueError('断点路点超出当前地图路线')
        progress_file = previous_run / 'map-route-progress.json'
        if progress_file.is_file():
            progress = _read_record(progress_file)
            if progress.get('map_id') != map_progress.route['map']['map_id']:
                raise ValueError('断点到站回执属于不同的地图')
            receipts = progress.get('receipts')
            if not isinstance(receipts, dict):
                raise ValueError('断点地图回执列表无效')
            for step, index in indexes.items():
                stage = receipts.get(str(step), [])
                if (not isinstance(stage, list) or len(stage) < index
                        or any(not isinstance(row, dict) for row in stage[:index])):
                    raise ValueError('断点地图回执与已完成路点数不一致')
                map_progress.receipts[step] = stage[:index]
        map_progress.index = indexes
        write_packet(run / 'map-route-progress.json', {'map_id': map_progress.route['map']['map_id'],
                     'indexes': indexes, 'receipts': map_progress.receipts})
    memory.confirmations.extend({'step': step, 'exit_confirmed': True, 'source': 'checkpoint',
                                 'resumed_from': previous_run.name} for step in record['completed_steps'])
    memory.save()
