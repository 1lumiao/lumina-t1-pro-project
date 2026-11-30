"""Live API baseline and SoM selection on frozen candidate outputs."""
import argparse
import hashlib
import json
from pathlib import Path
import sys
import time
from types import SimpleNamespace

ROOT=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(ROOT/'src'))
from lumina.t1_dialogue_model import DialogueModel
from lumina.grounding import GroundingAssistant,confirmed_objects,parse_json

INSTRUCTIONS=('Match each requested target to a numbered candidate in the CURRENT scene. '
    'You receive the original RGB image and the SAME image with candidate boxes and number labels. '
    'A candidate region comes from a local segmentation model; it may be incomplete, duplicated, '
    'wrong, or missing. Select only a candidate that identifies the requested object and covers '
    'its visible extent reasonably. Do not select a wall, whole image or unrelated object to '
    'compensate for a missing target. Use the exact requested label. Return ONLY JSON: '
    '{"objects":[{"label":"exact requested label","candidate_id":1,"visible":true}]}. '
    'candidate_id is an existing integer ID, or null if no suitable candidate exists. '
    'visible is true when the target itself is visibly present, false when absent, or null when '
    'uncertain. If the target is visible but has no suitable candidate, use candidate_id:null '
    'and visible:true. Include exactly one item for every requested target. '
    'Do not create or alter coordinates. Do not issue navigation or motion commands.')


def write(path,value):
    path.write_text(json.dumps(value,ensure_ascii=False,indent=2),encoding='utf-8')


def chat(stage, prompt, images, folder, audit):
    return DialogueModel(folder)(stage, prompt, images, folder, audit)
chat.provider = 'codex_dialogue'


def main():
    p=argparse.ArgumentParser(description=__doc__); p.add_argument('run',type=Path)
    p.add_argument('--phase',choices=['baselines','som','preselect'],required=True); args=p.parse_args(); run=args.run.resolve()
    manifest=json.loads((run/'inference-manifest.json').read_bytes()); results=[]
    ds=chat
    if args.phase=='preselect':
        instructions=('Inspect the current RGB image for each requested target. Prepare a query for an open-vocabulary '
            'object detector, GroundingDINO, followed by SAM segmentation. Return JSON only: '
            '{"objects":[{"label":"exact requested label","found":true,"query":"short English object category"}]}. '
            'Use found:false and query:null for absent or uncertain targets. For present targets choose a visually '
            'appropriate general object category, not coordinates or an instance description. You may include up to '
            'three equivalent category noun phrases separated by periods if helpful, e.g. "button . control panel". '
            'Include every requested label exactly once. Do not invent image regions or issue robot commands.')
        for sample in manifest['samples']:
            folder=run/'preselection'/sample['id']; folder.mkdir(parents=True,exist_ok=False); audit={}
            start=time.perf_counter()
            raw=ds('target-preselection',SimpleNamespace(instructions=instructions,
                task='Requested targets: '+json.dumps(sample['labels'],ensure_ascii=False)),[run/sample['image']],folder,audit)
            data=parse_json(raw); objects=data['objects']
            if len(objects)!=len(sample['labels']) or {o['label'] for o in objects}!=set(sample['labels']):
                raise ValueError('Invalid preselection labels')
            for obj in objects:
                if type(obj['found']) is not bool: raise ValueError('Invalid preselection found')
                if obj['found'] and (not isinstance(obj['query'],str) or not obj['query'].strip()):
                    raise ValueError('Missing detector query')
            results.append({'sample':sample['id'],'objects':objects,'total_s':time.perf_counter()-start,'model':audit})
            write(run/'prefilter-results.json',results)
            print(json.dumps(results[-1],ensure_ascii=False),flush=True)
        return
    if args.phase=='baselines':
        ace=chat
        helper=GroundingAssistant(ds,ace)
        for sample in manifest['samples']:
            folder=run/'baselines'/sample['id']; folder.mkdir(parents=True,exist_ok=False)
            image=run/sample['image']; assert hashlib.sha256(image.read_bytes()).hexdigest()==sample['sha256']
            start=time.perf_counter(); combined=helper({},image,folder,targets=sample['labels']); elapsed=time.perf_counter()-start
            results.append({'sample':sample['id'],'method':'codex_dialogue','status':combined['status'],
                            'objects':combined['objects'],'total_s':elapsed})
            write(run/'baseline-results.json',results)
            print(json.dumps({'sample':sample['id'],'status':combined['status'],'hybrid_s':elapsed}),flush=True)
        return
    samples={sample['id']:sample for sample in manifest['samples']}
    local=json.loads((run/'local-results.json').read_bytes())
    for row in local:
        sample=samples[row['sample']]; w,h=sample['image_wh']; original=run/sample['image']
        for variant,data in row['variants'].items():
            method=f"som_{row['query_mode']}_{variant}"
            folder=run/'som-calls'/sample['id']/method; folder.mkdir(parents=True,exist_ok=False)
            record={'sample':sample['id'],'method':method,'status':'pending','objects':[],
                    'local_s':data['local_ready_s'],'api':{},'candidate_count':len(data['candidates'])}
            start=time.perf_counter()
            try:
                ids={item['id']:item for item in data['candidates']}
                task=json.dumps({'requested_targets':sample['labels'],'valid_candidate_ids':list(ids),
                                 'image_size':[w,h]},ensure_ascii=False)
                raw=ds('som-selection',SimpleNamespace(instructions=INSTRUCTIONS,task=task),
                       [original,run/data['som_image']],folder,record['api'])
                parsed=parse_json(raw)
                if not isinstance(parsed,dict) or not isinstance(parsed.get('objects'),list):
                    raise ValueError('Missing objects')
                labels=set()
                for item in parsed['objects']:
                    label=item['label']; ident=item['candidate_id']; visible=item['visible']
                    if label in labels or label not in sample['labels']: raise ValueError('Unexpected or repeated label')
                    labels.add(label)
                    if visible is not None and type(visible) is not bool: raise ValueError('Invalid visible field')
                    if ident is not None and (type(ident) is not int or ident not in ids or visible is not True):
                        raise ValueError('Invalid candidate ID or visibility')
                    box=ids[ident]['bbox_xyxy_px'] if ident is not None else None
                    record['objects'].append({'label':label,'found':ident is not None,'visible':visible,
                        'candidate_id':ident,'bbox_2d':([box[0]*1000/w,box[1]*1000/h,box[2]*1000/w,box[3]*1000/h] if box else None)})
                if labels!=set(sample['labels']): raise ValueError('Missing label')
                record['status']='ok'
            except (ValueError,OSError,KeyError,TypeError) as error:
                record.update(status='error',error=str(error),objects=[])
            record['preselect_s']=row.get('preselect_s',0)
            record['api_s']=time.perf_counter()-start; record['total_s']=record['preselect_s']+record['local_s']+record['api_s']
            write(folder/'result.json',record); results.append(record); write(run/'som-results.json',results)
            print(json.dumps({'sample':sample['id'],'method':method,'status':record['status'],
                'candidates':record['candidate_count'],'selected':sum(o['found'] for o in record['objects']),
                'api_s':record['api_s'],'total_s':record['total_s']}),flush=True)


if __name__=='__main__': main()
