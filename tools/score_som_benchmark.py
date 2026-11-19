"""Score frozen SoM predictions; annotations are read only after inference."""
import argparse
import json
from pathlib import Path
import statistics
from PIL import Image,ImageDraw,ImageFont


def iou(a,b):
    if b is None: return 0.
    inter=max(0,min(a[2],b[2])-max(a[0],b[0]))*max(0,min(a[3],b[3])-max(a[1],b[1]))
    return inter/((a[2]-a[0])*(a[3]-a[1])+(b[2]-b[0])*(b[3]-b[1])-inter)


def main():
    p=argparse.ArgumentParser(); p.add_argument('run',type=Path); args=p.parse_args(); run=args.run
    manifest=json.loads((run/'evaluation-manifest.json').read_bytes()); samples={s['id']:s for s in manifest['samples']}
    results=json.loads((run/'baseline-results.json').read_bytes())+json.loads((run/'som-results.json').read_bytes())
    local=json.loads((run/'local-results.json').read_bytes()); lookup={}
    for row in local:
        for variant,values in row['variants'].items(): lookup[(row['sample'],f"som_{row['query_mode']}_{variant}")]=values
    rows=[]; methods=sorted({r['method'] for r in results})
    for result in results:
        sample=samples[result['sample']]; w,h=sample['image_wh']; objects={o['label']:o for o in result['objects']}
        for target in sample['targets']:
            obj=objects.get(target['label'],{}); b=obj.get('bbox_2d'); found=obj.get('found') is True
            pixel=[b[0]*w/1000,b[1]*h/1000,b[2]*w/1000,b[3]*h/1000] if found and b else None
            truth=target['bbox_xyxy_px']; row={'sample':sample['id'],'method':result['method'],'label':target['label'],
                'present':truth is not None,'found':found,'predicted_box':pixel,'reference_box':truth,'status':result['status']}
            if truth is not None:
                row['iou']=iou(truth,pixel); row['hit']=row['iou']>=.5
                candidates=lookup.get((sample['id'],result['method']))
                if candidates is not None:
                    row['best_candidate_iou']=max([iou(truth,c['bbox_xyxy_px']) for c in candidates['candidates']],default=0.)
                    row['failure_stage']=('none' if row['hit'] else 'proposal_missing_or_inaccurate' if row['best_candidate_iou']<.5 else 'selection')
            else:
                row['correct_rejection']=not found and result['status']=='ok'
            rows.append(row)
    summary={}
    for method in methods:
        selected=[r for r in rows if r['method']==method]; positive=[r for r in selected if r['present']]; negative=[r for r in selected if not r['present']]
        calls=[r for r in results if r['method']==method]
        summary[method]={'present':len(positive),'hits':sum(r['hit'] for r in positive),'mean_iou':statistics.mean(r['iou'] for r in positive),
            'absent':len(negative),'correct_rejections':sum(r['correct_rejection'] for r in negative),
            'median_total_s':statistics.median(r['total_s'] for r in calls),'calls_ok':sum(r['status']=='ok' for r in calls)}
        if 'best_candidate_iou' in positive[0]:
            summary[method].update(candidate_oracle_hits=sum(r['best_candidate_iou']>=.5 for r in positive),
                proposal_failures=sum(r['failure_stage']=='proposal_missing_or_inaccurate' for r in positive),
                selection_failures=sum(r['failure_stage']=='selection' for r in positive),
                median_local_s=statistics.median(r['local_s'] for r in calls),median_api_s=statistics.median(r['api_s'] for r in calls))
    (run/'scores.json').write_text(json.dumps({'summary':summary,'rows':rows},ensure_ascii=False,indent=2),encoding='utf-8')
    out=run/'comparisons'; out.mkdir(exist_ok=True)
    som_method='som_preselected_small_objects' if 'som_preselected_small_objects' in methods else 'som_task_small_objects'
    display=[('deepseek','DS direct'),('hybrid','DS + ACE'),(som_method,'GSAM + SoM + DS')]
    for sample in manifest['samples']:
        source=Image.open(run/sample['image']).convert('RGB'); w,h=source.size
        image=Image.new('RGB',(w*3,h+45),'white'); draw=ImageDraw.Draw(image); font=ImageFont.truetype('C:/Windows/Fonts/arial.ttf',15)
        for col,(method,label) in enumerate(display):
            x=col*w; image.paste(source,(x,45)); draw.text((x+6,3),label,font=font,fill='black')
            draw.text((x+6,23),'green: reference | red: predicted',font=font,fill='black')
            for row in rows:
                if row['sample']!=sample['id'] or row['method']!=method or not row['present']: continue
                for name,color in [('reference_box','lime'),('predicted_box','red')]:
                    box=row[name]
                    if box:
                        x1,y1,x2,y2=box; draw.rectangle((x+x1,y1+45,x+x2,y2+45),outline=color,width=2)
        image.save(out/(sample['id']+'.png'))
    print(json.dumps(summary,ensure_ascii=False,indent=2))


if __name__=='__main__': main()
