"""Score matched localization backends; reference boxes used only here."""
import json,statistics,sys
from pathlib import Path
from PIL import Image,ImageDraw,ImageFont
from score_som_benchmark import iou

run=Path(sys.argv[1]); data=json.loads((run/'results.json').read_bytes())
manifest=json.loads((run/'evaluation-manifest.json').read_bytes()); samples={s['id']:s for s in manifest['samples']}
assert len(data)==66,'Run incomplete'
rows=[]
for r in data:
    s=samples[r['sample']]; target=next(t for t in s['targets'] if t['label']==r['label']); w,h=s['image_wh']
    b=r['bbox_2d']; pixel=[b[0]*w/1000,b[1]*h/1000,b[2]*w/1000,b[3]*h/1000] if b else None
    truth=target['bbox_xyxy_px']; rows.append({**r,'pixel':pixel,'reference':truth,'present':truth is not None,
        'iou':iou(truth,pixel) if truth else None,'correct_rejection':not r['found'] and r['status']=='ok' if truth is None else None})
summary={}
for backend in ['ace','gsam']:
    part=[r for r in rows if r['backend']==backend]; pos=[r for r in part if r['present']]; neg=[r for r in part if not r['present']]
    timing=[]
    for repeat in range(3):
        for sample in samples:
            group=[r for r in part if r['repeat']==repeat and r['sample']==sample]
            local=sum(r['latency_s'] for r in group)
            timing.append({'repeat':repeat,'sample':sample,'localization_s':local,'total_s':local+group[0]['shared_ds_s']})
    summary[backend]={'hits_each_repeat':[sum(r['iou']>=.5 for r in pos if r['repeat']==i) for i in range(3)],
        'present_per_repeat':7,'mean_iou':statistics.mean(r['iou'] for r in pos),
        'correct_rejections':sum(r['correct_rejection'] for r in neg),'absent_observations':len(neg),
        'errors':sum(r['status']!='ok' for r in part),'median_total_s':statistics.median(t['total_s'] for t in timing),
        'median_localization_s':statistics.median(t['localization_s'] for t in timing),'timing':timing}
    summary[backend]['median_per_target_s']=statistics.median(r['latency_s'] for r in pos)
    summary[backend]['valid_timing_comparison']=all(r['status']=='ok' for r in part)
(run/'scores.json').write_text(json.dumps({'summary':summary,'rows':rows},ensure_ascii=False,indent=2),encoding='utf-8')
out=run/'comparisons'; out.mkdir(exist_ok=True); font=ImageFont.truetype('C:/Windows/Fonts/arial.ttf',15)
for s in samples.values():
    src=Image.open(run/s['image']).convert('RGB'); w,h=src.size; canvas=Image.new('RGB',(w*2,h+40),'white'); draw=ImageDraw.Draw(canvas)
    for col,backend in enumerate(['ace','gsam']):
        x=col*w; canvas.paste(src,(x,40)); draw.text((x+5,2),'Shared DS + '+backend.upper(),fill='black',font=font)
        draw.text((x+5,20),'green: reference | red: prediction',fill='black',font=font)
        for r in rows:
            if r['sample']!=s['id'] or r['backend']!=backend or r['repeat']!=0 or not r['present']:continue
            for box,color in [(r['reference'],'lime'),(r['pixel'],'red')]:
                if box: draw.rectangle((x+box[0],40+box[1],x+box[2],40+box[3]),outline=color,width=2)
    canvas.save(out/(s['id']+'.png'))
print(json.dumps({k:{a:b for a,b in v.items() if a!='timing'} for k,v in summary.items()},indent=2))
