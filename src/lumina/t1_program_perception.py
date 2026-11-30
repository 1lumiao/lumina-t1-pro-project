"""Ask installed board-local model services for step-specific evidence."""

from http.client import HTTPConnection, HTTPException, HTTPResponse
from io import BufferedReader, RawIOBase
import json
import math
import re
from socket import create_connection
from time import monotonic
from uuid import uuid4


HANDOFF_FACTS = {
    'pickup': {'bag_supported', 'giver_released', 'departure_clear'},
    'delivery': {'bag_transferred'},
}
IDENTIFIER = re.compile(r'[A-Za-z0-9][A-Za-z0-9_.-]*')
VISUAL_REFERENCE = 'visual-reference'
LOCAL_PASSAGE_GRID = 'local-passage-grid'


def observation_key(check):
    settings = check.get('settings')
    return check['model'], json.dumps(settings, sort_keys=True, separators=(',', ':')) if settings is not None else None


def step_evidence_checks(step):
    return (*step.get('evidence_checks', ()), *step.get('after_action', {}).get('evidence_checks', ()))


def held_pose_effect(definition, following, parameters):
    """Use the taught effect, or the exposed forearm needed by a following pickup."""
    if parameters.get('hold_s'):
        return None  # An image cannot verify a prescribed joint dwell.
    if 'after_action' in definition:
        return definition['after_action']
    if (not following or following.get('handoff_kind') != 'pickup'
            or definition.get('action_completion') != 'tool_receipt'
            or len(definition['action_block']['actions']) != 1):
        return None
    from .t1_factory_tools import UPPER_JOINT_NAMES
    from .t1_handoff_observation import MODEL

    if not any(c['model'] == MODEL and c['facts'].get('bag_supported') is True
               for c in following.get('evidence_checks', ())):
        return None
    joints = parameters['targets'] if 'targets' in parameters else [parameters['joint']]
    sides = {UPPER_JOINT_NAMES[name].split('_')[0] for name in joints}
    if len(sides) == 1:
        side = 'left' if sides == {'FR'} else 'right'
        return {'evidence_checks': [{'model': MODEL, 'facts': {f'{side}_forearm_receive_ready': True}}]}
    return None


def mapped_passage_points(settings, route):
    points = []
    for reference in (settings['from_frame'], settings['to_frame']):
        if point := route.get('evidence_points', {}).get(reference):
            points.append((point['x_m'], point['y_m']))
            continue
        matches = {(goal['x_m'], goal['y_m']) for stage in route['stages'] for goal in stage['goals']
                   if goal.get('reference_frame') == reference}
        if len(matches) != 1:
            raise ValueError(f'无法以同图路线定位通道证据帧 {reference}')
        points.append(matches.pop())
    if points[0] == points[1]:
        raise ValueError('通道两端没有分别绑定到实际位置')
    return points


def evidence_reference_frames(check):
    settings = check.get('settings')
    if check['model'] == VISUAL_REFERENCE:
        from .t1_visual_reference import reference_frames

        return reference_frames(settings)
    if check['model'] == LOCAL_PASSAGE_GRID:
        if (not isinstance(settings, dict) or settings.keys() != {'from_frame', 'to_frame'}
                or any(not isinstance(ref, str) or not ref for ref in settings.values())
                or settings['from_frame'] == settings['to_frame']):
            raise ValueError('局部净空核验需要两端的不同同图示教帧')
        return set(settings.values())
    return set()


def validate_evidence_checks(step, *, missing_handoff_facts=None):
    checks = step.get('evidence_checks')
    if step['kind'] not in ('interaction', 'operation') or not isinstance(checks, list) or not checks:
        raise ValueError('verify_evidence 需要声明当前交互或操作步骤的 evidence_checks')
    handoff = step.get('handoff_kind') or ('pickup' if step.get('operator_handoff_confirmation') else None)
    grid_facts = {'passage_clear', 'departure_clear'} if handoff == 'pickup' else {'passage_clear'}
    seen = {}
    for check in checks:
        if (not isinstance(check, dict) or not {'model', 'facts'} <= check.keys() <= {'model', 'facts', 'settings'}
                or not isinstance(check['model'], str) or not IDENTIFIER.fullmatch(check['model'])
                or not isinstance(check['facts'], dict) or not check['facts']
                or ('settings' in check and not isinstance(check['settings'], dict))):
            raise ValueError('evidence_checks 需要已登记的模型和该步要确认的事实')
        evidence_reference_frames(check)
        if check['model'] == VISUAL_REFERENCE and (
                len(check['facts']) != 1 or any(type(value) is not bool for value in check['facts'].values())):
            raise ValueError('同一个视觉参考区域须对应一个布尔事实')
        if check['model'] == LOCAL_PASSAGE_GRID and (len(check['facts']) != 1 or
                any(name not in grid_facts or type(value) is not bool for name, value in check['facts'].items())):
            raise ValueError('局部代价图提供 passage_clear 布尔事实，departure_clear 只用于接袋')
        for name, value in check['facts'].items():
            if (not isinstance(name, str) or not IDENTIFIER.fullmatch(name) or name in seen
                    or not (type(value) is bool or isinstance(value, str) and value.strip())):
                raise ValueError('事实名须唯一，预期值须为布尔值或非空文本')
            seen[name] = value
    missing = sorted(fact for fact in HANDOFF_FACTS.get(handoff, ()) if seen.get(fact) is not True)
    if missing_handoff_facts is not None:
        missing_handoff_facts.extend(missing)
    elif missing:
        raise ValueError(f'该交接需要当前证据确认 {missing[0]}')
    prompt = step.get('evidence_prompt')
    if prompt is not None and (not isinstance(prompt, str) or not prompt.strip()):
        raise ValueError('现场播报提示须为非空文本')
    return checks


def _remaining(deadline, cancelled):
    if cancelled and cancelled():
        raise InterruptedError('运行已取消')
    remaining = deadline - monotonic()
    if remaining <= 0:
        raise TimeoutError('板载模型观测已超过登记的响应时间')
    return remaining


class ObservationStream(RawIOBase):
    """Apply the request deadline to each underlying read, including headers."""

    def __init__(self, transport, deadline, cancelled=None):
        super().__init__()
        self.transport = transport
        self.deadline = deadline
        self.cancelled = cancelled
        # Keep the socket readable when HTTPConnection sees "Connection: close".
        self.reader = transport.makefile('rb', buffering=0)

    def makefile(self, mode):
        return BufferedReader(self)

    def readable(self):
        return True

    def close(self):
        self.reader.close()
        super().close()

    def readinto(self, buffer):
        while True:
            remaining = _remaining(self.deadline, self.cancelled)
            self.transport.settimeout(min(remaining, .05) if self.cancelled else remaining)
            try:
                return self.transport.recv_into(buffer)
            except TimeoutError:
                continue


def local_model_call(port, packet, timeout, *, cancelled=lambda: False, path='/observe'):
    deadline = monotonic() + timeout
    address = ('127.0.0.1', port)
    data = json.dumps(packet).encode('utf-8')
    with create_connection(address, timeout=_remaining(deadline, cancelled)) as transport:
        transport.settimeout(_remaining(deadline, cancelled))
        connection = HTTPConnection(*address)
        connection.sock = transport
        connection.request('POST', path, data,
                           headers={'Content-Type': 'application/json', 'Connection': 'close'})
        with HTTPResponse(ObservationStream(transport, deadline, cancelled)) as response:
            response.begin()
            if not 200 <= response.status < 300:
                error = f'板载模型返回 HTTP {response.status}'
                if response.status >= 500 or response.status in (408, 429):
                    raise OSError(error)
                raise ValueError(error)
            result = json.loads(response.read())
    _remaining(deadline, cancelled)
    return result


def model_address(device):
    port, timeout = device.get('port'), device.get('timeout_s')
    if type(port) is not int or not 0 < port <= 65535 or type(timeout) not in (int, float):
        raise ValueError('板载模型的本机地址或响应时间无效')
    try:
        timeout = float(timeout)
    except OverflowError as error:
        raise ValueError('板载模型的响应时间超出有效数值范围') from error
    if not math.isfinite(timeout) or timeout <= 0:
        raise ValueError('板载模型的本机地址或响应时间无效')
    return port, timeout


def permanent_observation_error(observation):
    if error := observation.get('registry_error'):
        return f'板载模型登记无效：{error}'
    for row in observation['receipts']:
        if (row['model'] != LOCAL_PASSAGE_GRID and row.get('retryable') is False
                and 'capture_ns' not in row and row.get('error')):
            return f"{row['model']}：{row['error']}"
    return None


def _observation(receipts, expected, coherent):
    facts = dict.fromkeys(expected)
    windows = []
    for row in receipts:
        values = row.get('facts')
        if values is not None:
            facts.update(values)
            windows.append((row['valid_from_ns'], row['valid_through_ns']))
    earliest = max((start for start, _ in windows), default=None)
    latest = min((end for _, end in windows), default=None)
    shared = earliest is not None and len(windows) == len(receipts) and earliest <= latest
    gates = [row for row in receipts if 'departure_after_ns' in row]
    handoff_ns = departure_handoff_time([row for row in receipts if 'departure_after_ns' not in row]) if gates else None
    staged = (handoff_ns is not None and len(gates) == 1 and not gates[0].get('error')
              and gates[0]['departure_after_ns'] == handoff_ns
              and gates[0].get('capture_ns', 0) > handoff_ns)
    mismatch = any(value is not None and value != expected[name] for name, value in facts.items())
    verified = bool(facts) and not mismatch and all(value is not None for value in facts.values())
    verified = verified and (staged if gates else not coherent or shared)
    result = {'verified': verified,
              'status': 'verified' if verified else 'mismatch' if mismatch else 'unknown',
              'facts': facts, 'receipts': receipts, 'coherent': shared,
              'evidence_ns': gates[0]['capture_ns'] if staged else latest if shared else None}
    if (result['status'] == 'unknown' and not any(row.get('retryable') is False for row in receipts)
            and any(row.get('status') in ('no_fresh_frame', 'outside_observation_window', 'unmatched_observation')
                    or row.get('retryable') or None in row.get('facts', {}).values() for row in receipts)):
        result['awaiting_observation'] = True
    if gates:
        if gates[0]['departure_after_ns'] is not None:
            result['evidence_mode'] = 'staged_departure'
        if gates[0].get('error'):
            result['error'] = gates[0]['error']
    elif coherent and windows and len(windows) == len(receipts) and not shared:
        result['error'] = '决定本次交接的观测没有相交的证据时段'
    return result


def departure_handoff_time(receipts):
    """Latch verified support and release from a single pickup observation interval."""
    if not receipts or not all(row.get('verified') for row in receipts):
        return None
    facts = {name for row in receipts for name, value in row['facts'].items() if value is True}
    if not {'bag_supported', 'giver_released'} <= facts:
        return None
    if max(row['valid_from_ns'] for row in receipts) > min(row['valid_through_ns'] for row in receipts):
        return None
    return max(row['capture_ns'] for row in receipts)


def departure_grid_observation(snapshots, handoff_ns, *, now_ns):
    """Check the latest actual grid after the stationary robot received the bag."""
    details = {'source': 'factory_local_costmap'}
    sample = snapshots[-1] if snapshots else None
    if sample is not None:
        details.update(sample['details'])
        capture = sample['capture_ns']
        if capture is not None and capture > handoff_ns and 0 <= now_ns - capture <= 1_000_000_000:
            clear = sample['passage_clear']
            return {'capture_ns': capture, 'facts': {'departure_clear': clear, 'passage_clear': clear},
                    'departure_after_ns': handoff_ns, 'details': details}
    return {'departure_after_ns': handoff_ns, 'details': details}


class ProgramPerception:
    def __init__(self, workspace, *, endpoint=None):
        self.installed = workspace / 'data' / 'perception-models.json'
        self.endpoint = endpoint

    def configured_models(self):
        try:
            registry = json.loads(self.installed.read_bytes())
        except (OSError, ValueError, RecursionError):
            return set()
        return set(registry) if isinstance(registry, dict) else set()

    def _observe(self, device, request, expected, now_ns, cancelled):
        if cancelled():
            raise InterruptedError('运行已取消')
        row = {'model': request['model'], 'request_id': request['request_id']}
        if not isinstance(device, dict):
            return {**row, 'error': '未登记板载模型', 'retryable': False}
        try:
            port, timeout = model_address(device)
        except ValueError as error:
            return {**row, 'error': str(error), 'retryable': False}
        try:
            result = (self.endpoint(port, request, timeout) if self.endpoint is not None else
                      local_model_call(port, request, timeout, cancelled=cancelled))
        except (HTTPException, OSError, RuntimeError, ValueError, OverflowError) as error:
            if cancelled():
                raise InterruptedError('运行已取消') from error
            return {**row, 'error': str(error), 'retryable': isinstance(error, (HTTPException, OSError))}
        if cancelled():
            raise InterruptedError('运行已取消')
        return self._receipt(result, row, request, expected, now_ns)

    @staticmethod
    def _receipt(result, row, request, expected, now_ns):
        if (not isinstance(result, dict) or not isinstance(result.get('request_id'), str)
                or not isinstance(result.get('model'), str)):
            return {**row, 'error': '板载模型回执格式无效', 'retryable': False}
        if isinstance(result.get('details'), dict):
            row['details'] = result['details']
        capture = result.get('capture_ns')
        start = result.get('valid_from_ns', capture)
        end = result.get('valid_through_ns', capture)
        if result.get('request_id') != request['request_id'] or result.get('model') != request['model']:
            return {**row, 'status': 'unmatched_observation', 'error': '模型回执不属于本次观测'}
        # The camera returns an explicit empty window when its last processed frame expired.
        # A new observation needs a new request id; a transport retry would replay the cached reply.
        if ('capture_ns' in result and capture is None and start is None and end is None
                and result.get('facts') == dict.fromkeys(expected)):
            return {**row, 'status': 'no_fresh_frame'}
        if (any(type(stamp) is not int for stamp in (start, capture, end)) or not start <= capture <= end
                or not isinstance(result.get('facts'), dict)):
            return {**row, 'error': '板载模型回执与本次观测不一致', 'retryable': False}
        if end > now_ns() or capture < request['after_ns']:
            return {**row, 'status': 'outside_observation_window', 'error': '模型画面时间不在本次观测范围'}
        facts = {}
        for key, value in expected.items():
            observed = result['facts'].get(key)
            facts[key] = observed if type(observed) is type(value) and (
                isinstance(observed, bool) or observed.strip()) else None
        return {**row, 'capture_ns': capture, 'valid_from_ns': max(start, request['after_ns']),
                'valid_through_ns': end, 'facts': facts, 'verified': facts == expected}

    def _local_receipt(self, observed, request, expected, now_ns):
        row = {'model': request['model'], 'request_id': request['request_id']}
        if request['model'] == LOCAL_PASSAGE_GRID and 'departure_clear' in expected:
            row['departure_after_ns'] = observed.get('departure_after_ns')
            if observed.get('error'):
                row['error'] = observed['error']
        if observed.get('status') == 'no_fresh_frame':
            return {**row, 'status': 'no_fresh_frame', 'error': observed['error']}
        if observed.get('capture_ns') is None:
            return {**row, 'error': observed.get('error', '本机观测缺少有效采样时间'),
                    'details': observed.get('details', {}), 'retryable': False}
        return self._receipt({**row, **observed}, row, request, expected, now_ns)

    def check(self, checks, *, run_id, step, target, after_ns, now_ns, cancelled,
              coherent=False, retry_transient=False, local_observations=None):
        """Observe one step using board-clock receipts, optionally requiring a shared evidence instant."""
        grouped = {}
        for check in checks:
            key = observation_key(check)
            if key not in grouped:
                grouped[key] = ({}, check.get('settings'))
            grouped[key][0].update(check['facts'])
        expected = {key: value for facts, _ in grouped.values() for key, value in facts.items()}
        registry_error = None
        try:
            registry = json.loads(self.installed.read_bytes())
        except FileNotFoundError:
            registry = {}
        except (OSError, ValueError, RecursionError) as error:
            registry_error = str(error)
            registry = {}
        if not isinstance(registry, dict):
            registry_error = '板载模型登记无效'
            registry = {}
        local_observations = local_observations or {}
        receipts = []
        retries = []
        deferred = []
        for key, (facts, settings) in grouped.items():
            if cancelled():
                raise InterruptedError('运行已取消')
            model = key[0]
            request = dict(request_id=uuid4().hex, run_id=run_id, step=step, target=target,
                           model=model, after_ns=after_ns, facts=list(facts))
            if settings is not None:
                request['settings'] = settings
            if key in local_observations:
                observed = local_observations[key]
                if callable(observed):
                    deferred.append((len(receipts), request, facts, observed))
                    receipts.append(None)
                    continue
                row = self._local_receipt(observed, request, facts, now_ns)
            else:
                row = self._observe(registry.get(model), request, facts, now_ns, cancelled)
            if retry_transient and row.get('retryable'):
                retries.append((len(receipts), request, facts))
            receipts.append(row)
        for index, request, facts in retries:
            row = self._observe(registry[request['model']], request, facts, now_ns, cancelled)
            receipts[index] = {**row, 'previous_error': receipts[index]}
        for index, request, facts, observe_local in deferred:
            if cancelled():
                raise InterruptedError('运行已取消')
            observed = observe_local([row for row in receipts if row is not None])
            receipts[index] = self._local_receipt(observed, request, facts, now_ns)
        result = _observation(receipts, expected, coherent)
        if registry_error:
            result['registry_error'] = registry_error
        return result
