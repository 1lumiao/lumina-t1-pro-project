"""Protocol failures must not turn into executable robot decisions."""
import json
from pathlib import Path
from tempfile import TemporaryDirectory
from types import SimpleNamespace

import pytest
from PIL import Image
from lumina import openai_responses
from lumina.board_agent import VisionModel


@pytest.fixture
def workspace():
    with TemporaryDirectory(prefix='lumina-responses-') as folder:
        yield Path(folder)


def prepare(monkeypatch, workspace, *, status='completed', text='{"ok":true}', http_status=200):
    calls = []
    data = {'model': 'gpt-6-astra', 'status': status, 'usage': {'output_tokens': 23},
            'output': [{'type': 'reasoning', 'summary': []}, {'type': 'message',
                       'content': [{'type': 'output_text', 'text': text}]}]}
    class Connection:
        def __init__(self, *args, **kwargs): pass
        def request(self, method, endpoint, body, headers):
            calls.append((endpoint, json.loads(body), headers))
        def getresponse(self):
            return SimpleNamespace(status=http_status, read=lambda limit: json.dumps(data).encode())
        def close(self): pass
    monkeypatch.setattr(openai_responses, 'HTTPSConnection', Connection)
    paths = [workspace / 'current.png', workspace / 'reference.jpg']
    for path in paths: Image.new('RGB', (8, 8), 'red').save(path)
    model = VisionModel('gpt-6-astra', provider='openai', key='private-test-key',
                        base_url='https://ifeasyai.online/v1')
    return model, paths, calls


def test_ordered_images_json_response_and_no_storage(monkeypatch, workspace):
    model, paths, calls = prepare(monkeypatch, workspace)
    record = {}
    assert json.loads(model('decision', SimpleNamespace(instructions='Return JSON', task='Inspect'),
                            paths, workspace, record)) == {'ok': True}
    endpoint, payload, headers = calls[0]
    assert endpoint == '/v1/responses'
    assert payload['store'] is False and payload['reasoning'] == {'effort': 'low'}
    assert payload['text']['verbosity'] == 'low'
    assert not {'temperature', 'max_tokens', 'thinking', 'messages'} & payload.keys()
    content = payload['input'][0]['content']
    assert [p['text'] for p in content if p['type'] == 'input_text'] == ['Inspect', 'current.png', 'reference.jpg']
    assert content[2]['image_url'].startswith('data:image/png;')
    assert content[4]['image_url'].startswith('data:image/jpeg;')
    assert record['model_returned'] == 'gpt-6-astra' and record['usage']['output_tokens'] == 23
    assert headers['Authorization'] == 'Bearer private-test-key'
    assert all('private-test-key' not in p.read_text() for p in workspace.glob('*.json'))
    model('learning', SimpleNamespace(instructions='JSON', task='Learn'), paths, workspace, {})
    assert calls[1][1]['reasoning'] == {'effort': 'high'}
    assert calls[1][1]['max_output_tokens'] == 65536
    assert 'verbosity' not in calls[1][1]['text']


@pytest.mark.parametrize('status,text,http_status,match', [
    ('incomplete', '{"partial":true}', 200, '未完整完成'),
    ('failed', '{"ok":true}', 200, '未完整完成'),
    ('completed', '', 200, '空文本'),
    ('completed', '{"error":"private-test-key"}', 401, 'HTTP 401'),
])
def test_incomplete_empty_and_http_errors_are_rejected(monkeypatch, workspace, status, text, http_status, match):
    model, paths, _ = prepare(monkeypatch, workspace, status=status, text=text, http_status=http_status)
    with pytest.raises(ValueError, match=match):
        model('decision', SimpleNamespace(instructions='JSON', task='Inspect'), paths, workspace, {})
    assert 'private-test-key' not in (workspace / 'decision.openai-response.json').read_text()


def test_credential_provider_is_not_silently_reused():
    import sys
    sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'tools'))
    from t1_agent import model_credentials
    envelope = model_credentials('{"openai":"new-key","ace":"ace-key"}', 'openai')
    assert envelope == {'openai': 'new-key', 'ace': 'ace-key'}
    assert 'deepseek' not in model_credentials('new-key', 'openai')
    with pytest.raises(ValueError): model_credentials('{"openai":"bad\\nkey"}', 'openai')


def test_runtime_envelope_uses_selected_provider_and_preserves_ace(monkeypatch, workspace):
    import t1_agent_remote as remote
    (workspace / 'configs').mkdir()
    (workspace / 'configs/t1_model_runtime.json').write_text(
        json.dumps({'provider': 'openai', 'ace_grounding_enabled': True}))
    monkeypatch.setattr(remote, 'ROOT', workspace)
    monkeypatch.setenv('LUMINA_OPENAI_API_KEY', 'openai-test')
    monkeypatch.setenv('DEEPSEEK_API_KEY', 'old-ds-key')
    monkeypatch.setenv('LUMINA_ACE_API_KEY', 'ace-test')
    line, use_ace = remote.runtime_secret()
    assert use_ace and json.loads(line) == {'openai': 'openai-test', 'ace': 'ace-test'}


def test_missing_openai_key_never_falls_back_to_deepseek(monkeypatch, workspace):
    import t1_agent_remote as remote
    monkeypatch.setattr(remote, 'ROOT', workspace)
    monkeypatch.delenv('LUMINA_OPENAI_API_KEY', raising=False)
    monkeypatch.setenv('DEEPSEEK_API_KEY', 'old-ds-key')
    with pytest.raises(ValueError, match='openai'):
        remote.secret('openai')


def test_official_endpoint_uses_separate_credential_without_legacy_fallback(monkeypatch, workspace):
    import t1_agent_remote as remote
    (workspace / 'configs').mkdir()
    config = workspace / 'configs/t1_model_runtime.json'
    config.write_text(json.dumps({'provider': 'openai', 'base_url': 'https://api.openai.com/v1',
                                  'ace_grounding_enabled': False}))
    monkeypatch.setattr(remote, 'ROOT', workspace)
    monkeypatch.setenv('LUMINA_OPENAI_API_KEY', 'third-party-test')
    monkeypatch.setenv('LUMINA_OPENAI_OFFICIAL_API_KEY', 'official-test')
    line, use_ace = remote.runtime_secret()
    assert not use_ace and json.loads(line) == {'openai': 'official-test'}
    monkeypatch.delenv('LUMINA_OPENAI_OFFICIAL_API_KEY')
    with pytest.raises(ValueError, match='openai'):
        remote.secret('openai')
    monkeypatch.setenv('LUMINA_OPENAI_OFFICIAL_API_KEY', 'official-test')
    config.write_text(json.dumps({'provider': 'openai', 'base_url': 'https://ifeasyai.online/v1'}))
    assert remote.secret('openai').strip() == 'third-party-test'


@pytest.mark.parametrize('stage,expected_timeout', [('learning', 600), ('decision', 90)])
def test_request_timeout_is_reported_without_changing_decision_budget(monkeypatch, workspace, stage, expected_timeout):
    timeouts = []
    class Connection:
        def __init__(self, *args, timeout): timeouts.append(timeout)
        def request(self, *args): pass
        def getresponse(self): raise TimeoutError('The read operation timed out')
        def close(self): pass
    monkeypatch.setattr(openai_responses, 'HTTPSConnection', Connection)
    record = {}
    transport = openai_responses.OpenAIResponses('gpt-6-astra', 'secret', 'https://example.test/v1')
    with pytest.raises(TimeoutError, match=f'{expected_timeout} 秒'):
        transport(stage, SimpleNamespace(instructions='JSON', task='Learn'), [], workspace, record)
    assert timeouts == [expected_timeout]
    assert record['transport_error'] == 'timeout' and record['timeout_seconds'] == expected_timeout
    assert not (workspace / f'{stage}.openai-response.json').exists()


def test_remote_learning_budget_covers_turn_revision_and_export(monkeypatch, workspace):
    import t1_agent_remote as remote
    (workspace / 'configs').mkdir()
    config = workspace / 'configs/t1_model_runtime.json'
    monkeypatch.setattr(remote, 'ROOT', workspace)
    for timeout in (90, 900):
        config.write_text(json.dumps({'timeout_seconds': timeout}))
        assert remote.learning_operation_timeout() >= 2 * max(timeout, 600) + 300
    config.write_text(json.dumps({'timeout_seconds': None}))
    assert remote.learning_operation_timeout() is None


@pytest.mark.parametrize('stage', ['learning', 'decision'])
def test_unlimited_official_request_connects_directly_without_proxy(monkeypatch, workspace, stage):
    calls = {}
    class Connection:
        def __init__(self, host, port, timeout): calls.update(host=host, port=port, timeout=timeout)
        def request(self, method, endpoint, body, headers): calls['payload'] = json.loads(body)
        def getresponse(self):
            return SimpleNamespace(status=200, read=lambda limit: json.dumps({
                'status': 'completed', 'model': 'gpt-6-astra', 'service_tier': 'ultrafast',
                'output': [{'type': 'message', 'content': [{'type': 'output_text', 'text': '{"ok":true}'}]}]
            }).encode())
        def close(self): pass
    monkeypatch.setattr(openai_responses, 'HTTPSConnection', Connection)
    monkeypatch.setenv('LUMINA_OPENAI_HTTPS_PROXY', 'http://127.0.0.1:12345')
    model = VisionModel('gpt-6-astra', provider='openai', key='test',
                        base_url='https://api.openai.com/v1', timeout=None, service_tier='ultrafast')
    record = {}
    assert json.loads(model(stage, SimpleNamespace(instructions='JSON', task='Inspect'), [], workspace, record))['ok']
    assert calls['timeout'] is None and calls['host'] == 'api.openai.com'
    assert calls['payload']['input'][0]['content'][0]['text'] == 'Inspect\n\nReturn a JSON object.'
    assert record['network_route'] == 'direct'
    assert record['timeout_seconds'] is None and record['endpoint_host'] == 'api.openai.com'
    assert record['service_tier_returned'] == 'ultrafast'


def test_only_missing_outer_closers_are_added_without_changing_values():
    raw = '{"checks":{"pose_supported":{"supported":false,"evidence":[],"conflicts":["blocked"]}}'
    fixed, suffix = openai_responses.close_completed_json(raw)
    assert suffix == '}' and fixed == raw + '}'
    assert json.loads(fixed)['checks']['pose_supported']['supported'] is False
    for broken in ('{"action":"move', '{"speed":1', '{"speed":}', '{"a":{},}', '{"a":{} "b":{}}'):
        with pytest.raises(json.JSONDecodeError):
            openai_responses.close_completed_json(broken)


def test_completed_json_normalization_keeps_original_reply(monkeypatch, workspace):
    raw = '{"checks":{"supported":false}'
    model, paths, _ = prepare(monkeypatch, workspace, text=raw)
    record = {}
    answer = model('goal-check', SimpleNamespace(instructions='JSON', task='Inspect'), paths, workspace, record)
    assert json.loads(answer)['checks']['supported'] is False
    assert (workspace / 'goal-check.openai-reply.txt').read_text() == raw
    assert record['json_outer_closers_added'] == '}'


def test_ultrafast_is_requested_only_for_runtime_and_never_assumed_from_success(monkeypatch, workspace):
    model, paths, calls = prepare(monkeypatch, workspace)
    model.responses.service_tier = 'ultrafast'
    record = {}
    model('decision', SimpleNamespace(instructions='JSON', task='Inspect'), paths, workspace, record)
    assert calls[-1][1]['service_tier'] == 'ultrafast'
    assert record['service_tier_requested'] == 'ultrafast'
    assert record['service_tier_returned'] is None
    model('learning', SimpleNamespace(instructions='JSON', task='Learn'), paths, workspace, {})
    assert 'service_tier' not in calls[-1][1]


def test_grounding_failure_keeps_openai_provenance(workspace):
    from lumina.grounding import GroundingAssistant
    def primary(*args):
        return '{"objects":[{"label":"door","found":true,"bbox_2d":[10,20,30,40]}]}'
    primary.provider = 'openai'
    def ace(*args): raise OSError('unavailable')
    image = workspace / 'scene.png'
    Image.new('RGB', (32, 32)).save(image)
    result = GroundingAssistant(primary, ace)({}, image, workspace, targets=['door'])
    assert result['fallback'] == 'openai_confirmed_boxes'
    assert result['objects'][0]['source'] == 'openai'
