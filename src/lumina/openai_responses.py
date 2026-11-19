"""Stateless Responses transport used by the T1 vision decision model."""
import base64
import json
import mimetypes
import time
from http.client import HTTPSConnection
from pathlib import Path
from urllib.parse import urlsplit

from .teaching_session import write_json


def close_completed_json(reply):
    """Accept only missing outer closers after otherwise complete JSON values."""
    try:
        json.loads(reply)
        return reply, ''
    except json.JSONDecodeError as original:
        text = reply.rstrip()
        if original.pos != len(text) or not text or text[-1] not in '}]':
            raise
        stack, quoted, escaped = [], False, False
        for char in text:
            if quoted:
                if escaped:
                    escaped = False
                elif char == '\\':
                    escaped = True
                elif char == '"':
                    quoted = False
            elif char == '"':
                quoted = True
            elif char in '{[':
                stack.append('}' if char == '{' else ']')
            elif char in '}]':
                if not stack or stack.pop() != char:
                    raise original
        if quoted or not stack:
            raise original
        suffix = ''.join(reversed(stack))
        fixed = text + suffix
        json.loads(fixed)
        return fixed, suffix


class OpenAIResponses:
    def __init__(self, model, key, base_url, timeout=90, service_tier=None, proxy_url=None):
        address = urlsplit(base_url)
        if (address.scheme != 'https' or not address.hostname or address.username
                or address.password or address.query or address.fragment):
            raise ValueError('Responses 接口需要有效的 HTTPS base_url')
        self.model, self.key, self.timeout = model, key, timeout
        if service_tier not in (None, 'auto', 'default', 'priority', 'fast', 'ultrafast'):
            raise ValueError('未知模型服务档位')
        self.service_tier = service_tier
        self.host, self.port = address.hostname, address.port
        self.endpoint = address.path.rstrip('/') + '/responses'
        self.proxy = None
        if proxy_url is not None:
            proxy = urlsplit(proxy_url)
            if (proxy.scheme != 'http' or proxy.hostname != '127.0.0.1' or not proxy.port
                    or proxy.username is not None or proxy.password is not None
                    or proxy.path not in ('', '/') or proxy.query or proxy.fragment):
                raise ValueError('板端模型代理需要本机 HTTP 地址和端口')
            self.proxy = proxy.hostname, proxy.port

    def __call__(self, stage, prompt, image, output, record):
        images = [image] if isinstance(image, Path) else image
        task_text = prompt.task
        if self.host == 'api.openai.com':
            # The official API requires the JSON instruction in input, even if instructions also says it.
            task_text += '\n\nReturn a JSON object.'
        content = [{'type': 'input_text', 'text': task_text}]
        for path in images:
            mime = mimetypes.guess_type(path.name)[0] or 'image/png'
            content.extend([
                {'type': 'input_text', 'text': path.name},
                {'type': 'input_image', 'image_url': 'data:' + mime + ';base64,' +
                 base64.b64encode(path.read_bytes()).decode('ascii'), 'detail': 'high'},
            ])
        learning = stage == 'learning'
        payload = {
            'model': self.model, 'stream': False, 'store': False,
            'instructions': prompt.instructions,
            'input': [{'role': 'user', 'content': content}],
            'reasoning': {'effort': 'high' if learning else 'low'},
            'max_output_tokens': 65536 if learning else 8192,
            'text': {'format': {'type': 'json_object'}},
        }
        if not learning:
            payload['text']['verbosity'] = 'low'
            if self.service_tier is not None:
                payload['service_tier'] = self.service_tier
        output = Path(output)
        write_json(output / f'{stage}.openai-request.json', {
            **{k: v for k, v in payload.items() if k != 'input'},
            'provider': 'openai', 'host': self.host, 'endpoint': self.endpoint, 'task': prompt.task,
            'images': [path.name for path in images],
        })
        request_timeout = max(self.timeout, 600) if learning and self.timeout is not None else self.timeout
        record.update(model_requested=self.model, provider='openai', endpoint_host=self.host, wire_api='responses',
                      reasoning_effort=payload['reasoning']['effort'],
                      max_tokens=payload['max_output_tokens'], timeout_seconds=request_timeout,
                      output_verbosity=payload['text'].get('verbosity', 'default'))
        record['service_tier_requested'] = payload.get('service_tier')
        started = time.monotonic()
        if self.proxy:
            connection = HTTPSConnection(*self.proxy, timeout=request_timeout)
            connection.set_tunnel(self.host, self.port or 443)
            record['network_route'] = 'board_http_proxy'
        else:
            connection = HTTPSConnection(self.host, self.port, timeout=request_timeout)
            record['network_route'] = 'direct'
        phase = 'connect_and_upload'
        try:
            body = json.dumps(payload, ensure_ascii=False, separators=(',', ':')).encode('utf-8')
            record['payload_bytes'] = len(body)
            connection.request('POST', self.endpoint, body,
                               {'Content-Type': 'application/json', 'Authorization': f'Bearer {self.key}'})
            uploaded = time.monotonic()
            record['connect_upload_ms'] = round((uploaded - started) * 1000)
            phase = 'awaiting_response_headers'
            response = connection.getresponse()
            received = time.monotonic()
            record['response_headers_wait_ms'] = round((received - uploaded) * 1000)
            record['http_status'] = response.status
            phase = 'reading_response_body'
            raw = response.read(1024 * 1024 + 1)
            record['response_body_read_ms'] = round((time.monotonic() - received) * 1000)
            if len(raw) > 1024 * 1024:
                raise ValueError('板端模型返回内容过大')
            safe_raw = raw.replace(self.key.encode(), b'[REDACTED]') if self.key else raw
            (output / f'{stage}.openai-response.json').write_bytes(safe_raw)
            if response.status != 200:
                raise ValueError(f'openai 模型返回 HTTP {response.status}，原始错误已留档')
        except TimeoutError as error:
            record['transport_error'] = 'timeout'
            record['timeout_phase'] = phase
            retained = '原始示教记录已保留，可重试学习' if learning else '请求记录已保留，本次未获得动作决策'
            detail = f'模型请求等待超过 {request_timeout:g} 秒' if request_timeout is not None else '网络连接返回超时错误'
            raise TimeoutError(f'{detail}，{retained}') from error
        finally:
            connection.close()
            record['latency_ms'] = round((time.monotonic() - started) * 1000)
        try:
            data = json.loads(safe_raw)
            record.update(finish_reason=data.get('status'), usage=data.get('usage'),
                          model_returned=data.get('model'), incomplete_details=data.get('incomplete_details'),
                          service_tier_returned=data.get('service_tier'))
            reply = ''.join(part['text'] for item in data.get('output', [])
                            if item.get('type') == 'message' for part in item.get('content', [])
                            if part.get('type') == 'output_text')
            (output / f'{stage}.openai-reply.txt').write_text(reply, encoding='utf-8')
            if data.get('status') != 'completed' or data.get('error'):
                raise ValueError('Responses 响应未完整完成，未生成可执行建议；原始回复已留档')
            if not reply.strip():
                raise ValueError('板端模型返回了空文本响应或拒绝响应')
        except (KeyError, TypeError, AttributeError, json.JSONDecodeError) as error:
            raise ValueError('板端模型没有返回 Responses 格式的文本') from error
        try:
            normalized, suffix = close_completed_json(reply)
        except json.JSONDecodeError as error:
            raise ValueError('模型回复 JSON 格式无效，原始回复已留档') from error
        if suffix:
            record['json_outer_closers_added'] = suffix
            (output / f'{stage}.openai-normalized.json').write_text(normalized, encoding='utf-8')
        return normalized
