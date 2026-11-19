"""The primary vision model confirms targets; ACE refines boxes on the same RGB."""
import hashlib
from http.client import HTTPException
import json
import math
import re
from types import SimpleNamespace
from PIL import Image
from .teaching_session import write_json

VISIBILITY = (
    'Locate each requested object in the CURRENT image. Return only one JSON object: '
    '{"objects":[{"label":"exact requested label","found":true,"bbox_2d":[xmin,ymin,xmax,ymax],'
    '"point_2d":[x,y]}]}. Coordinates are normalized to 0..1000 relative to the original image, '
    'origin top-left, x right, y down. Use a tight bounding rectangle of the visible object and '
    'a point inside it. For a requested object that is absent or cannot be confidently identified, '
    'return found:false, bbox_2d:null, point_2d:null. Include exactly one entry for every requested '
    'label. Do not invent objects. Do not give navigation or motion commands.')
BOXES = ('根据当前图片完成目标定位。只返回 JSON 数组，每项为 '
    '{"label":"请求中的原始名称","bbox_2d":[xmin,ymin,xmax,ymax]}。'
    '坐标原点为图像左上角，x向右、y向下，均归一化至0–1000。'
    '框住目标可见部分，框尽量紧。只返回确实存在且能够辨认的目标，'
    '不存在或无法确认的目标不要返回；全部不存在时返回[]。不生成动作或解释。')


def learned_grounding_keywords(task):
    """Reuse learned landmark phrases once at startup; do not add an LLM call."""
    entries = []
    for number, step in enumerate(task['steps'], 1):
        phrases = [item['landmark'] for item in step.get('route', [])]
        if not phrases:
            phrases = [step['target']]
        keywords = list(dict.fromkeys(part.strip() for phrase in phrases
                                     for part in re.split(r'[、，,；;]', phrase) if part.strip()))
        entries.append({'step': number, 'keywords': keywords, 'source_phrases': phrases})
    return {'source': 'learned_task_landmark_and_target_text', 'steps': entries,
            'all_keywords': list(dict.fromkeys(word for row in entries for word in row['keywords']))}


def parse_json(text):
    text = text.strip()
    fence = re.fullmatch(r'```(?:json)?\s*(.*?)\s*```', text, re.S)
    return json.loads(fence[1] if fence else text)


def valid_box(box):
    return (isinstance(box, list) and len(box) == 4 and
            all(type(v) in (int, float) and math.isfinite(v) and 0 <= v <= 1000 for v in box) and
            box[0] < box[2] and box[1] < box[3])


def confirmed_objects(reply):
    data = parse_json(reply)
    if not isinstance(data, dict) or not isinstance(data.get('objects'), list):
        raise ValueError('可见目标确认没有返回 objects 列表')
    objects, labels = [], set()
    for obj in data['objects']:
        if not isinstance(obj, dict) or type(obj.get('found')) is not bool:
            raise ValueError('可见目标缺少明确的 found 布尔值')
        label = obj.get('label')
        if not isinstance(label, str) or not label.strip() or label in labels:
            raise ValueError('目标标签为空或重复')
        labels.add(label)
        if obj['found'] and not valid_box(obj.get('bbox_2d')):
            raise ValueError('已确认目标缺少有效图像边界框')
        objects.append({'label': label, 'found': obj['found'],
                        'bbox_2d': obj['bbox_2d'] if obj['found'] else None})
    return objects


def merge_boxes(confirmed, raw_reply, source='deepseek', box_source='ace'):
    predictions = parse_json(raw_reply)
    if not isinstance(predictions, list):
        raise ValueError('ACE 定位没有返回边界框列表')
    boxes = {}
    for item in predictions:
        if not isinstance(item, dict) or not isinstance(item.get('label'), str):
            raise ValueError('ACE 定位项缺少标签')
        if item['label'] in boxes:
            raise ValueError('ACE 重复返回同一目标')
        if valid_box(item.get('bbox_2d')):
            boxes[item['label']] = item['bbox_2d']
    merged = []
    for item in confirmed:
        box = boxes.get(item['label']) if item['found'] else None
        merged.append({**item, 'bbox_2d': box or item['bbox_2d'],
                       'source': box_source if box else source,
                       'refinement': 'accepted' if box else 'not_returned_or_not_visible'})
    return merged


class GroundingAssistant:
    def __init__(self, visibility_model, box_model):
        self.visibility_model, self.box_model = visibility_model, box_model
        self.source = getattr(visibility_model, 'provider', 'deepseek')

    def __call__(self, context, image, output, *, targets=None, seed=None, direct=False):
        original_hash = hashlib.sha256(image.read_bytes()).hexdigest()
        with Image.open(image) as im:
            width, height = im.size
        result = {'status': 'pending', 'image': image.name, 'image_sha256': original_hash,
                  'image_wh': [width, height], 'coordinate_system': 'image_xy_normalized_0_1000',
                  'scope': '2D target evidence only; not depth, free space, robot pose or task completion',
                  'model_calls': {}, 'objects': []}
        instruction = VISIBILITY
        if targets is None:
            instruction += (' The input describes the current robot task. Select concrete visible objects useful '
                'for identifying its current target or route landmark. Use unambiguous descriptive labels. '
                'Do not localize abstract goals or walking destinations; if none can be identified, return {"objects":[]}.')
            task = json.dumps(context, ensure_ascii=False)
        else:
            task = 'Requested objects: ' + json.dumps(targets, ensure_ascii=False)
        try:
            if direct:
                # With no stage check, do not silently replace it with another
                # primary-model visibility call. ACE localizes; the action
                # model receives its provenance and verifies the current view.
                audit = result['model_calls']['boxes'] = {}
                raw = self.box_model('grounding-boxes', SimpleNamespace(
                    instructions=BOXES + '输入关键词来自已学任务原文，优先定位当前步骤关键词。'
                        '一个短语包含多个物体时分别框选，用原文中对应的具体名称作为label。'
                        '保留左右、颜色、最近等身份限定；不要把抽象目的地或空地框成物体。',
                    task=json.dumps({'keywords': targets, 'learned_context': context}, ensure_ascii=False)),
                    [image], output, audit)
                predictions = parse_json(raw)
                if not isinstance(predictions, list):
                    raise ValueError('ACE 定位没有返回边界框列表')
                confirmed = confirmed_objects(json.dumps({'objects': [
                    {'label': item['label'], 'found': True, 'bbox_2d': item['bbox_2d']} for item in predictions]}))
                result['visibility_source'] = getattr(self.box_model, 'provider', 'ace') + '_direct_current_image'
                result['requested_keywords'] = targets
            elif seed is not None:
                if seed.get('image_sha256') != original_hash or seed.get('status') != 'ok':
                    raise ValueError('阶段地标确认缺失或不属于当前图像')
                confirmed = confirmed_objects(json.dumps({'objects': seed.get('objects')}))
                result['visibility_source'] = 'same_frame_stage_check'
                result['capture_ns'] = seed.get('capture_ns')
            else:
                audit = result['model_calls']['visibility'] = {}
                raw = self.visibility_model('grounding-visibility', SimpleNamespace(instructions=instruction, task=task),
                                            [image], output, audit)
                confirmed = confirmed_objects(raw)
                result['visibility_source'] = 'separate_visibility_call'
            if not direct and targets is not None and {o['label'] for o in confirmed} != set(targets):
                raise ValueError('可见性确认未覆盖请求中的目标')
            result['objects'] = [{**o, 'source':getattr(self.box_model, 'provider', 'ace') if direct else self.source,
                                  'refinement':'direct' if direct else 'not_requested'} for o in confirmed]
            labels = [] if direct else [o['label'] for o in confirmed if o['found']]
            if labels:
                if hashlib.sha256(image.read_bytes()).hexdigest() != original_hash:
                    raise ValueError('定位期间输入图像已改变')
                audit = result['model_calls']['boxes'] = {}
                try:
                    raw = self.box_model('grounding-boxes', SimpleNamespace(instructions=BOXES,
                        task='请分别用边界框定位这些对象：' + json.dumps(labels, ensure_ascii=False)), [image], output, audit)
                    result['objects'] = merge_boxes(confirmed, raw, self.source,
                                                   getattr(self.box_model, 'provider', 'ace'))
                except (ValueError, TypeError, KeyError, OSError, HTTPException) as error:
                    result.update(status='degraded', error=str(error), fallback=self.source + '_confirmed_boxes')
            if hashlib.sha256(image.read_bytes()).hexdigest() != original_hash:
                raise ValueError('定位期间输入图像已改变')
            for item in result['objects']:
                if item['found']:
                    x1,y1,x2,y2 = item['bbox_2d']
                    item['bbox_xyxy_px'] = [x1*width/1000,y1*height/1000,x2*width/1000,y2*height/1000]
            if result['status']=='pending':
                result['status']='ok'
        except (ValueError, TypeError, KeyError, OSError, HTTPException) as error:
            result.update(status='unavailable', error=str(error), objects=[])
        write_json(output/'grounding.json', result)
        return result
