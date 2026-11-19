"""Learning needs room for both reasoning and the complete task JSON."""
import json
from pathlib import Path
from tempfile import TemporaryDirectory
from types import SimpleNamespace
import pytest
from PIL import Image
from lumina import board_agent


@pytest.fixture
def workspace():
    with TemporaryDirectory(prefix='lumina-model-') as folder:
        yield Path(folder)


def setup_model(monkeypatch, workspace, finish='stop', content='{"steps": []}'):
    calls = []
    response = {'model': 'deepseek-flash', 'choices': [{'finish_reason': finish, 'message': {'content': content}}],
                'usage': {'completion_tokens': 20000, 'completion_tokens_details': {'reasoning_tokens': 14000}}}
    class Connection:
        def __init__(self, *args, **kwargs): pass
        def request(self, method, endpoint, body, headers): calls.append(json.loads(body))
        def getresponse(self): return SimpleNamespace(status=200, read=lambda limit: json.dumps(response).encode())
        def close(self): pass
    monkeypatch.setattr(board_agent, 'HTTPSConnection', Connection)
    image = workspace / 'current.png'
    Image.new('RGB', (4, 4)).save(image)
    return board_agent.VisionModel('deepseek-flash', provider='deepseek', key='test-credential'), image, calls


def test_learning_budget_keeps_reasoning_and_does_not_increase_live_decisions(monkeypatch, workspace):
    model, image, calls = setup_model(monkeypatch, workspace)
    prompt = SimpleNamespace(instructions='Return JSON', task='Learn the recorded task')
    record = {}
    assert model('learning', prompt, image, workspace, record) == '{"steps": []}'
    assert calls[0]['max_tokens'] == 65536 and calls[0]['thinking']['type'] == 'enabled'
    assert calls[0]['reasoning_effort'] == 'high'
    assert record['usage']['completion_tokens'] == 20000 and record['finish_reason'] == 'stop'
    model('decision', prompt, image, workspace, {})
    assert calls[1]['max_tokens'] == 2048 and calls[1]['thinking']['type'] == 'disabled'


def test_truncation_retains_partial_reply_and_usage_but_never_accepts_task(monkeypatch, workspace):
    model, image, _ = setup_model(monkeypatch, workspace, 'length', '{"steps": [')
    record = {}
    with pytest.raises(ValueError, match='学习回复达到输出上限'):
        model('learning', SimpleNamespace(instructions='', task=''), image, workspace, record)
    assert record['finish_reason'] == 'length' and record['max_tokens'] == 65536
    assert record['usage']['completion_tokens_details']['reasoning_tokens'] == 14000
    assert (workspace / 'learning.deepseek-reply.txt').read_text() == '{"steps": ['


def test_empty_response_is_distinguished_from_length_limit(monkeypatch, workspace):
    model, image, _ = setup_model(monkeypatch, workspace, 'stop', '')
    with pytest.raises(ValueError, match='空文本响应'):
        model('learning', SimpleNamespace(instructions='', task=''), image, workspace, {})
