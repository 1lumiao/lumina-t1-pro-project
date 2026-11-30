"""Compare frozen, labelled archived RGB images; never imports robot execution."""
import argparse
import base64
from concurrent.futures import ThreadPoolExecutor, as_completed
import hashlib
import json
from pathlib import Path
import sys
import time
from urllib.error import HTTPError
from urllib.request import Request, urlopen

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / 'src'))
from lumina.platform.credentials import decrypt_secure_string

SYSTEM = ('Locate each requested object in the CURRENT image. Return only one JSON object: '
          '{"objects":[{"label":"exact requested label","found":true,"bbox_2d":[xmin,ymin,xmax,ymax],'
          '"point_2d":[x,y]}]}. Coordinates are normalized to 0..1000 relative to the original image, '
          'origin top-left, x right, y down. Use a tight bounding rectangle of the visible object and '
          'a point inside it. For a requested object that is absent or cannot be confidently identified, '
          'return found:false, bbox_2d:null, point_2d:null. Include exactly one entry for every requested '
          'label. Do not invent objects. Do not give navigation or motion commands.')
PROVIDERS = {
    'ace': ('https://acehub.acerobotics.com/v1/chat/completions', 'ACE-BRAIN-6', 'ace-key.dpapi'),
    'deepseek': ('https://api.deepseek.com/chat/completions', 'deepseek-flash', 'deepseek-key.dpapi'),
}
BOX_SYSTEM = ('根据当前图片完成目标定位。只返回 JSON 数组，每项为 '
              '{"label":"请求中的原始名称","bbox_2d":[xmin,ymin,xmax,ymax]}。'
              '坐标原点为图像左上角，x向右、y向下，均归一化至0–1000。'
              '框住目标可见部分，框尽量紧。只返回确实存在且能够辨认的目标，'
              '不存在或无法确认的目标不要返回；全部不存在时返回[]。不生成动作或解释。')


def save(path, value):
    path.write_text(json.dumps(value, ensure_ascii=False, indent=2), encoding='utf-8')


def call(provider, sample, run, key, boxes_only=False):
    url, model, _ = PROVIDERS[provider]
    image = run / sample['image']
    raw_image = image.read_bytes()
    if hashlib.sha256(raw_image).hexdigest() != sample['sha256']:
        raise ValueError('Frozen image changed')
    prompt = ('请分别用边界框定位这些对象：' if boxes_only else 'Requested objects: ') + json.dumps([t['label'] for t in sample['targets']], ensure_ascii=False)
    messages = [
        {'role': 'system', 'content': BOX_SYSTEM if boxes_only else SYSTEM},
        {'role': 'user', 'content': [
            {'type': 'image_url', 'image_url': {'url': 'data:image/png;base64,' + base64.b64encode(raw_image).decode()}},
            {'type': 'text', 'text': prompt},
        ]},
    ]
    payload = {'model': model, 'messages': messages, 'temperature': 0, 'max_tokens': 1400, 'stream': False}
    if provider == 'ace':
        payload['chat_template_kwargs'] = {'enable_thinking': False}
    else:
        payload['thinking'] = {'type': 'disabled'}
    out = run / 'calls' / sample['id'] / provider
    out.mkdir(parents=True, exist_ok=False)
    # Full text and settings; image bytes are saved once with their immutable hash.
    saved_payload = json.loads(json.dumps(payload))
    saved_payload['messages'][1]['content'][0]['image_url']['url'] = {
        'file': sample['image'], 'sha256': sample['sha256'], 'encoding': 'base64 data:image/png'}
    save(out / 'request.json', {'url': url, 'payload': saved_payload})
    result = {'sample': sample['id'], 'provider': provider, 'model_requested': model}
    start = time.monotonic()
    try:
        req = Request(url, data=json.dumps(payload).encode(), headers={
            'Content-Type': 'application/json', 'Authorization': 'Bearer ' + key})
        with urlopen(req, timeout=55) as response:
            result['http_status'] = response.status
            raw = response.read()
        (out / 'response.json').write_bytes(raw.replace(key.encode(), b'[REDACTED]'))
        body = json.loads(raw)
        result.update(model_returned=body.get('model'), usage=body.get('usage'), response_id=body.get('id'))
        choice = body['choices'][0]
        result['finish_reason'] = choice.get('finish_reason')
        reply = choice['message'].get('content')
        result['reply'] = reply
        if choice.get('finish_reason') != 'stop':
            raise ValueError('Response did not finish normally')
        parsed = json.loads(reply)
        if not boxes_only and (not isinstance(parsed, dict) or not isinstance(parsed.get('objects'), list)):
            raise ValueError('Invalid objects schema')
        if boxes_only and not isinstance(parsed, list):
            raise ValueError('Invalid box list schema')
        result.update(status='ok', parsed=parsed)
    except HTTPError as exc:
        result.update(status='error', http_status=exc.code, error=exc.read().decode(errors='replace').replace(key,'[REDACTED]'))
    except Exception as exc:
        result.update(status='error', error=str(exc).replace(key,'[REDACTED]'))
    result['latency_s'] = round(time.monotonic() - start, 3)
    save(out / 'result.json', result)
    print(json.dumps({k:result.get(k) for k in ['sample','provider','status','latency_s','reply','error']}, ensure_ascii=False), flush=True)
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('run', type=Path)
    parser.add_argument('--boxes-only', action='store_true')
    args = parser.parse_args()
    manifest = json.loads((args.run / 'manifest.json').read_text(encoding='utf-8'))
    save(args.run / 'protocol.json', {
        'system': BOX_SYSTEM if args.boxes_only else SYSTEM, 'providers': {p:{'url':v[0],'model':v[1]} for p,v in PROVIDERS.items()},
        'temperature': 0, 'max_tokens': 1400, 'thinking': 'disabled via provider-specific fields',
        'image_processing': 'identical original PNG bytes; no client resizing/cropping',
        'ground_truth_sent_to_models': False, 'motion_commands_sent': False,
        'manifest_sha256': hashlib.sha256((args.run / 'manifest.json').read_bytes()).hexdigest(),
        'selection_rule': manifest['selection_rule'],
    })
    keys = {p:decrypt_secure_string((ROOT / '.private' / v[2]).read_text(encoding='utf-8-sig').strip()) for p,v in PROVIDERS.items()}
    results = []
    # Each pair uses the same image/text. Only two network requests at a time.
    for sample in manifest['samples']:
        with ThreadPoolExecutor(max_workers=2) as executor:
            jobs = [executor.submit(call,p,sample,args.run,keys[p],args.boxes_only) for p in PROVIDERS]
            for job in as_completed(jobs):
                results.append(job.result())
        save(args.run / 'results.json', results)


if __name__ == '__main__':
    main()
