"""Score archived grounding replies, allowing a single Markdown JSON fence for BOTH models."""
import argparse
import json
import math
from pathlib import Path
import re
import statistics
from PIL import Image, ImageDraw


def parse(reply):
    text = (reply or '').strip()
    fence = re.fullmatch(r'```(?:json)?\s*(.*?)\s*```', text, re.S)
    if fence:
        text = fence[1]
    data = json.loads(text)
    objects = data['objects'] if isinstance(data, dict) else data
    if not isinstance(objects, list):
        raise ValueError('objects must be a list')
    return objects


def valid_coords(value, count):
    return (isinstance(value, list) and len(value) == count and
            all(type(v) in (int, float) and math.isfinite(v) and 0 <= v <= 1000 for v in value))


def iou(a, b):
    intersection = max(0,min(a[2],b[2])-max(a[0],b[0])) * max(0,min(a[3],b[3])-max(a[1],b[1]))
    union = (a[2]-a[0])*(a[3]-a[1])+(b[2]-b[0])*(b[3]-b[1])-intersection
    return intersection/union if union > 0 else 0


def score(run):
    manifest = json.loads((run/'manifest.json').read_text(encoding='utf-8'))
    results = json.loads((run/'results.json').read_text(encoding='utf-8'))
    by_key = {(r['sample'],r['provider']):r for r in results}
    all_rows, summary = [], {}
    challenger = 'hybrid' if any(r['provider']=='hybrid' for r in results) else 'ace'
    for provider in [challenger,'deepseek']:
        latencies, parse_ok, strict_ok = [], 0, 0
        for sample in manifest['samples']:
            result = by_key[(sample['id'],provider)]; latencies.append(result['latency_s'])
            strict_ok += result['status']=='ok'
            parsed_success = False
            try:
                objects = parse(result['reply']); parse_ok += 1; parsed_success = True
            except (ValueError,TypeError,KeyError):
                objects = []
            predictions = {o.get('label'):o for o in objects if isinstance(o,dict)}
            # A literal translation in one ACE response is matched transparently for absence scoring.
            if 'yellow trash can' in predictions and '黄色垃圾桶' not in predictions:
                predictions['黄色垃圾桶'] = predictions['yellow trash can']
            w,h = sample['image_wh']
            for target in sample['targets']:
                label,truth = target['label'],target['bbox_xyxy_px']
                pred = predictions.get(label)
                found = pred is not None and pred.get('found',True) is True
                row = {'sample':sample['id'],'provider':provider,'label':label,'present':truth is not None,
                       'predicted_present':found,'ground_truth_bbox_px':truth,'parse_ok':parsed_success}
                if truth is None:
                    row['absence_correct'] = not found and parsed_success
                else:
                    box,point = (pred.get('bbox_2d'),pred.get('point_2d')) if found else (None,None)
                    pbox = [box[0]*w/1000,box[1]*h/1000,box[2]*w/1000,box[3]*h/1000] if valid_coords(box,4) else None
                    pp = [point[0]*w/1000,point[1]*h/1000] if valid_coords(point,2) else None
                    if pp is None and pbox is not None:
                        pp = [(pbox[0]+pbox[2])/2,(pbox[1]+pbox[3])/2]
                    row.update(bbox_px=pbox,point_px=pp,iou=iou(truth,pbox) if pbox else 0,
                               point_inside=bool(pp and truth[0]<=pp[0]<=truth[2] and truth[1]<=pp[1]<=truth[3]))
                all_rows.append(row)
        rows = [r for r in all_rows if r['provider']==provider]
        positives = [r for r in rows if r['present']]; negatives=[r for r in rows if not r['present']]
        summary[provider]={'images':len(latencies),'parseable_replies_after_fence_removal':parse_ok,'strict_schema_replies':strict_ok,
                           'present_targets':len(positives),'point_inside_count':sum(r['point_inside'] for r in positives),
                           'mean_iou':statistics.mean(r['iou'] for r in positives),
                           'iou_at_least_0_5':sum(r['iou']>=0.5 for r in positives),
                           'absent_targets':len(negatives),'correct_absence':sum(r['absence_correct'] for r in negatives),
                           'median_latency_s':statistics.median(latencies)}
    a,d=summary[challenger],summary['deepseek']
    rule=manifest['selection_rule']
    decision_key = 'localization_helper_pass' if challenger == 'hybrid' else 'direct_replacement_pass'
    summary[decision_key]=(a['mean_iou']>=d['mean_iou']+rule['ace_mean_iou_advantage_min'] and
        a['iou_at_least_0_5']>=d['iou_at_least_0_5'] and a['correct_absence']>=d['correct_absence'] and
        a['parseable_replies_after_fence_removal']>=d['parseable_replies_after_fence_removal'])
    (run/'scores.json').write_text(json.dumps({'summary':summary,'rows':all_rows},ensure_ascii=False,indent=2),encoding='utf-8')
    # Reference and predictions, at ORIGINAL pixel scale, separate panels per model.
    for sample in manifest['samples']:
        source=Image.open(run/sample['image']).convert('RGB'); w,h=source.size
        canvas=Image.new('RGB',(w*2,h+28),'white'); draw=ImageDraw.Draw(canvas)
        for col,provider in enumerate(['deepseek',challenger]):
            canvas.paste(source,(col*w,28)); draw.text((col*w+5,6),provider+' | green=reference red=prediction',fill='black')
            for row in all_rows:
                if row['sample']!=sample['id'] or row['provider']!=provider or not row['present']: continue
                x1,y1,x2,y2=row['ground_truth_bbox_px']; draw.rectangle((x1+col*w,y1+28,x2+col*w,y2+28),outline='lime',width=2)
                if row.get('bbox_px'):
                    x1,y1,x2,y2=row['bbox_px']; draw.rectangle((x1+col*w,y1+28,x2+col*w,y2+28),outline='red',width=2)
                if row.get('point_px'):
                    x,y=row['point_px']; x+=col*w; y+=28; draw.ellipse((x-3,y-3,x+3,y+3),fill='red')
        (run/'overlays').mkdir(exist_ok=True); canvas.save(run/'overlays'/f"{sample['id']}.png")
    print(json.dumps(summary,ensure_ascii=False,indent=2))


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__); p.add_argument('run',type=Path); score(p.parse_args().run)
