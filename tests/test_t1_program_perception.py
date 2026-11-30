import json
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
import sys
from threading import Event, Thread
from time import monotonic, sleep

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'src'))

from lumina.t1_program_perception import ProgramPerception, permanent_observation_error
from lumina.t1_teaching_program import cell_action, validate_program


PROGRAM = {'schema_version': 1, 'cells': ['robo.verify_evidence()']}
PICKUP = {'kind': 'interaction', 'handoff_kind': 'pickup', 'evidence_checks': [
    {'model': 'handoff-s-v1', 'facts': {'bag_supported': True, 'giver_released': True}},
    {'model': 'departure-region-v1', 'facts': {'departure_clear': True}},
]}


def test_saved_program_can_select_local_evidence_completion():
    assert validate_program(PROGRAM, [PICKUP], mapped=True) == PROGRAM
    assert cell_action(PROGRAM['cells'][0], {}) == ('verify_evidence', ())


def test_pickup_cannot_replace_a_missing_fact_with_arm_holding():
    incomplete = {**PICKUP, 'evidence_checks': [
        {'model': 'arm', 'facts': {'holding': True, 'departure_clear': True}},
    ]}
    with pytest.raises(ValueError, match='bag_supported'):
        validate_program(PROGRAM, [incomplete], mapped=True)


def test_departure_clear_is_a_pickup_specific_fact_from_the_local_grid():
    check = {'model': 'local-passage-grid', 'facts': {'departure_clear': True},
             'settings': {'from_frame': 'F14', 'to_frame': 'F15'}}
    pickup = {**PICKUP, 'evidence_checks': [PICKUP['evidence_checks'][0], check]}
    assert validate_program(PROGRAM, [pickup], mapped=True) == PROGRAM
    from lumina.t1_program_perception import validate_evidence_checks

    with pytest.raises(ValueError, match='departure_clear'):
        validate_evidence_checks({'kind': 'operation', 'evidence_checks': [check]})


def test_board_evidence_step_cannot_prompt_for_confirmation_first():
    direct = {'schema_version': 1, 'cells': ["robo.ask_user('pickup', '确认挂稳')"]}
    with pytest.raises(ValueError, match='先使用 verify_evidence'):
        validate_program(direct, [PICKUP], mapped=True)


@pytest.mark.parametrize('fault', ['none', 'missing', 'stale', 'wrong_request', 'unknown', 'negative'])
def test_board_evidence_requires_all_fresh_matching_facts(tmp_path, fault):
    path = tmp_path / 'data' / 'perception-models.json'
    path.parent.mkdir()
    path.write_text(json.dumps({'handoff-s-v1': {'port': 18201, 'timeout_s': 2},
                                'departure-region-v1': {'port': 18202, 'timeout_s': 2}}))
    calls = []

    def endpoint(port, packet, timeout):
        assert timeout == 2
        calls.append(port)
        values = dict.fromkeys(packet['facts'], True)
        result = {'request_id': packet['request_id'], 'model': packet['model'], 'capture_ns': 150,
                  'facts': values}
        if port == 18202:
            if fault == 'missing':
                raise ConnectionRefusedError('服务未启动')
            if fault == 'stale':
                result['capture_ns'] = 99
            if fault == 'wrong_request':
                result['request_id'] = 'older-request'
            if fault == 'unknown':
                values['departure_clear'] = None
            if fault == 'negative':
                values['departure_clear'] = False
        return result

    result = ProgramPerception(tmp_path, endpoint=endpoint).check(
        PICKUP['evidence_checks'], run_id='same-run', step=3, target='接袋点',
        after_ns=100, now_ns=lambda: 200, cancelled=lambda: False)
    assert calls == [18201, 18202]
    assert result['verified'] is (fault == 'none')
    assert result['receipts'][0]['model'] == 'handoff-s-v1'
    if fault == 'negative':
        assert result['status'] == 'mismatch'
        assert result['facts']['departure_clear'] is False


def write_registry(path, models):
    destination = path / 'data' / 'perception-models.json'
    destination.parent.mkdir()
    destination.write_text(json.dumps(models), encoding='utf-8')


@pytest.mark.parametrize(('change', 'state'), [
    ({'capture_ns': None, 'facts': {'bag_supported': None}}, 'no_fresh_frame'),
    ({'capture_ns': 99}, 'outside_observation_window'),
    ({'request_id': 'previous'}, 'unmatched_observation'),
    ({'capture_ns': None, 'facts': {'bag_supported': True}}, None),
])
def test_reobserve_only_discards_unusable_evidence(tmp_path, change, state):
    write_registry(tmp_path, {'handoff': {'port': 18201, 'timeout_s': 1}})
    calls = []

    def endpoint(port, request, timeout):
        calls.append(request['request_id'])
        return {**request, 'capture_ns': 150, 'facts': {'bag_supported': True}, **change}

    result = observed(ProgramPerception(tmp_path, endpoint=endpoint),
                      [{'model': 'handoff', 'facts': {'bag_supported': True}}], retry_transient=True)
    assert len(calls) == 1
    assert result['status'] == 'unknown' and result['evidence_ns'] is None
    assert result['receipts'][0].get('status') == state
    assert bool(permanent_observation_error(result)) == (state is None)


def observed(perception, checks, **options):
    return perception.check(checks, run_id='same-run', step=3, target='接袋点',
                            after_ns=100, now_ns=lambda: 300, **{'cancelled': lambda: False, **options})


def test_distinct_settings_for_same_local_provider_keep_independent_evidence(tmp_path):
    from lumina.t1_program_perception import observation_key

    checks = [
        {'model': 'visual-reference', 'facts': {'fixture_ready': True},
         'settings': {'region': [.1, .2, .4, .6], 'positive': ['F01'], 'negative': ['F02']}},
        {'model': 'visual-reference', 'facts': {'indicator_lit': True},
         'settings': {'region': [.6, .1, .9, .4], 'positive': ['F01'], 'negative': ['F02']}},
    ]
    samples = {
        observation_key(checks[0]): {'capture_ns': 150, 'facts': {'fixture_ready': True}},
        observation_key(checks[1]): {'capture_ns': 99, 'facts': {'indicator_lit': True}},
    }
    result = observed(ProgramPerception(tmp_path), checks, local_observations=samples)
    assert result['facts'] == {'fixture_ready': True, 'indicator_lit': None}
    assert result['status'] == 'unknown'
    assert len({row['request_id'] for row in result['receipts']}) == 2


@pytest.mark.parametrize('fault', ['truncated', 'bad_status', 'drip', 'bad_timeout', '404', 'cancel'])
def test_one_http_failure_does_not_kill_the_run_or_delay_another_model(tmp_path, fault):
    waiting = Event()
    stopped = Event()
    cancelled = Event()
    calls = []

    class LocalModel(BaseHTTPRequestHandler):
        def do_POST(self):
            packet = json.loads(self.rfile.read(int(self.headers['Content-Length'])))
            calls.append(packet['model'])
            if packet['model'] == 'healthy':
                data = json.dumps(dict(request_id=packet['request_id'], model='healthy', capture_ns=160,
                                       facts={'departure_clear': True})).encode()
                self.send_response(200)
                self.send_header('Content-Length', str(len(data)))
                self.end_headers()
                self.wfile.write(data)
                return
            if fault == 'bad_status':
                self.wfile.write(b'not an HTTP status\r\n')
                return
            if fault == '404':
                self.send_error(404)
                return
            self.send_response(200)
            self.send_header('Content-Length', '80')
            self.end_headers()
            if fault == 'truncated':
                self.wfile.write(b'{')
                return
            waiting.set()
            try:
                for _ in range(25):
                    self.wfile.write(b' ')
                    sleep(.04)
            except OSError:
                stopped.set()

        def log_message(self, *_args):
            pass

    with ThreadingHTTPServer(('127.0.0.1', 0), LocalModel) as server:
        serving = Thread(target=server.serve_forever, daemon=True)
        serving.start()
        try:
            timeout = {'bad_timeout': 10**400, 'cancel': 2}.get(fault, .16)
            write_registry(tmp_path, {'faulty': {'port': server.server_port, 'timeout_s': timeout},
                                      'healthy': {'port': server.server_port, 'timeout_s': 1}})
            checks = [{'model': 'faulty', 'facts': {'bag_supported': True}},
                      {'model': 'healthy', 'facts': {'departure_clear': True}}]
            perception = ProgramPerception(tmp_path)
            started = monotonic()
            if fault == 'cancel':
                def cancel_when_reading():
                    if waiting.wait(1):
                        cancelled.set()

                Thread(target=cancel_when_reading, daemon=True).start()
                with pytest.raises(InterruptedError):
                    observed(perception, checks, cancelled=cancelled.is_set)
                assert monotonic() - started < .8
                assert stopped.wait(.8)
                assert calls == ['faulty']
                return
            result = observed(perception, checks)
            assert monotonic() - started < .8
            assert result['verified'] is False
            assert result['facts'] == {'bag_supported': None, 'departure_clear': True}
            permanent = fault in ('bad_timeout', '404')
            assert result['receipts'][0]['retryable'] is not permanent
            error = permanent_observation_error(result)
            if permanent:
                assert 'faulty' in error and result['receipts'][0]['error'] in error
            else:
                assert error is None
            assert calls == (['healthy'] if fault == 'bad_timeout' else ['faulty', 'healthy'])
            if fault == 'drip':
                assert stopped.wait(.8)
        finally:
            server.shutdown()
            serving.join()


def test_step_groups_models_and_retries_only_the_failed_transport(tmp_path):
    write_registry(tmp_path, {'handoff': {'port': 18201, 'timeout_s': 1},
                              'person': {'port': 18202, 'timeout_s': 1}})
    calls = []

    def endpoint(_port, packet, _timeout):
        calls.append((packet['model'], packet['facts'], packet['run_id'], packet['step']))
        if len(calls) == 1:
            raise ConnectionResetError('once')
        return dict(request_id=packet['request_id'], model=packet['model'], capture_ns=160,
                    facts=dict.fromkeys(packet['facts'], True))

    checks = [{'model': 'handoff', 'facts': {'bag_supported': True}},
              {'model': 'handoff', 'facts': {'giver_released': True}},
              {'model': 'person', 'facts': {'departure_clear': True}}]
    result = observed(ProgramPerception(tmp_path, endpoint=endpoint), checks,
                      retry_transient=True, coherent=True)
    assert result['verified'] and result['status'] == 'verified'
    assert calls == [('handoff', ['bag_supported', 'giver_released'], 'same-run', 3),
                     ('person', ['departure_clear'], 'same-run', 3),
                     ('handoff', ['bag_supported', 'giver_released'], 'same-run', 3)]
    assert result['receipts'][0]['previous_error']['error'] == 'once'


@pytest.mark.parametrize('end, expected', [(160, False), (220, True)])
def test_individually_fresh_observations_need_a_joint_handoff_time(tmp_path, end, expected):
    write_registry(tmp_path, {'handoff-s-v1': {'port': 18201, 'timeout_s': 1},
                              'departure-region-v1': {'port': 18202, 'timeout_s': 1}})

    def endpoint(port, packet, _timeout):
        return dict(request_id=packet['request_id'], model=packet['model'],
                    capture_ns=160 if port == 18201 else 220,
                    valid_through_ns=end if port == 18201 else 230,
                    facts=dict.fromkeys(packet['facts'], True))

    result = observed(ProgramPerception(tmp_path, endpoint=endpoint), PICKUP['evidence_checks'], coherent=True)
    assert result['coherent'] is expected
    assert result['verified'] is expected
    assert result['evidence_ns'] == (220 if expected else None)


@pytest.mark.parametrize(('stamps', 'timed_out', 'verified', 'evidence_ns'), [
    ([(170, True), (192, True)], True, False, None),
    ([(205, False), (225, True)], False, True, 225),
    ([(221, False), (225, False)], True, False, None),
    ([(210, True), (225, False)], True, False, None),
    ([(225, True)], True, False, None),
])
def test_departure_grid_needs_latest_clear_update_after_verified_handoff(
        tmp_path, stamps, timed_out, verified, evidence_ns):
    from lumina.t1_program_perception import departure_grid_observation, departure_handoff_time, observation_key

    write_registry(tmp_path, {'handoff-s-v1': {'port': 18201, 'timeout_s': 1}})
    grid = {'model': 'local-passage-grid', 'facts': {'departure_clear': True},
            'settings': {'from_frame': 'F14', 'to_frame': 'F15'}}
    checks = [grid, PICKUP['evidence_checks'][0]]

    def endpoint(_port, packet, _timeout):
        return dict(request_id=packet['request_id'], model=packet['model'], capture_ns=200,
                    valid_from_ns=180, valid_through_ns=200, facts=dict.fromkeys(packet['facts'], True))

    def gather(receipts):
        snapshots = [{'capture_ns': stamp, 'passage_clear': clear, 'details': {}} for stamp, clear in stamps]
        after_ns = departure_handoff_time(receipts)
        observation = departure_grid_observation(snapshots, after_ns, now_ns=225)
        return {**observation, 'error': 'still blocked'} if timed_out else observation

    result = observed(ProgramPerception(tmp_path, endpoint=endpoint), checks, coherent=True,
                      local_observations={observation_key(grid): gather})
    assert result['verified'] is verified and not result['coherent']
    assert permanent_observation_error(result) is None
    assert result['evidence_mode'] == 'staged_departure'
    assert result['evidence_ns'] == evidence_ns
    if verified:
        assert result['receipts'][0]['capture_ns'] == 225
        assert result['receipts'][0]['departure_after_ns'] == 200


def test_known_reverse_fact_can_select_the_saved_branch_without_codex(tmp_path):
    write_registry(tmp_path, {'door': {'port': 18201, 'timeout_s': 1}})
    source = """door = robo.fact('door_state')
if door == 'closed':
    robo.advance('门已关闭，继续带袋返程')
else:
    robo.verify_evidence()
"""
    checks = [{'model': 'door', 'facts': {'door_state': 'open'}}]
    program = {'schema_version': 1, 'cells': [source]}
    assert validate_program(program, [{'kind': 'operation', 'evidence_checks': checks}], mapped=True) == program

    def endpoint(_port, packet, _timeout):
        return dict(request_id=packet['request_id'], model=packet['model'], capture_ns=160,
                    facts={'door_state': 'closed'})

    result = observed(ProgramPerception(tmp_path, endpoint=endpoint), checks)
    assert result['status'] == 'mismatch'
    assert cell_action(source, {}, facts=result['facts']) == ('advance', ('门已关闭，继续带袋返程',))
    assert cell_action(source, {}, facts={'door_state': None}) == ('verify_evidence', ())


def test_unknown_or_handoff_evidence_cannot_bypass_its_own_verification():
    checks = [{'model': 'door', 'facts': {'open': True}}]
    program = {'schema_version': 1, 'cells': [
        "door = robo.fact('open')\nif door:\n    robo.verify_evidence()\nelse:\n    robo.advance('门已关')"]}
    with pytest.raises(ValueError, match='未知'):
        validate_program(program, [{'kind': 'operation', 'evidence_checks': checks}], mapped=True)
    handoff = {'schema_version': 1, 'cells': [
        "bag = robo.fact('bag_supported')\nif bag == False:\n    robo.advance('未挂稳')\nelse:\n    robo.verify_evidence()"]}
    with pytest.raises(ValueError, match='交接'):
        validate_program(handoff, [PICKUP], mapped=True)
