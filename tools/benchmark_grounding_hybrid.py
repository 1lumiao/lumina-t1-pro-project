"""Evaluate the actual DS-confirmation/ACE-box pipeline on frozen unseen images."""
import argparse
import json
import sys
from pathlib import Path
import time

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'src'))
from lumina.t1_dialogue_model import DialogueModel
from lumina.grounding import GroundingAssistant, confirmed_objects


def main():
    p=argparse.ArgumentParser(description=__doc__); p.add_argument('run',type=Path); run=p.parse_args().run
    manifest=json.loads((run/'manifest.json').read_bytes())
    results=[]
    for sample in manifest['samples']:
        out=run/'calls'/sample['id']; out.mkdir(parents=True,exist_ok=False)
        model=DialogueModel(out); helper=GroundingAssistant(model,model)
        start=time.monotonic()
        combined=helper({},run/sample['image'],out,targets=[t['label'] for t in sample['targets']])
        elapsed=round(time.monotonic()-start,3)
        results.append({'sample':sample['id'],'provider':'codex_dialogue','status':combined['status'],
            'reply':json.dumps({'objects':combined['objects']},ensure_ascii=False),'latency_s':elapsed})
        (run/'results.json').write_text(json.dumps(results,ensure_ascii=False,indent=2),encoding='utf-8')
        print(json.dumps({'id':sample['id'],'pipeline':combined,'latency_s':elapsed},ensure_ascii=False),flush=True)


if __name__=='__main__': main()
