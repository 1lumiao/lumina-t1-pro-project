"""Matched target/image/query comparison; shared DS preselection, no second DS call."""
import hashlib,json,sys,time,ssl
import certifi
from pathlib import Path
from types import SimpleNamespace
import cv2
import numpy as np
from PIL import Image
ROOT=Path(__file__).resolve().parents[2]; sys.path.insert(0,str(ROOT/'src'))
from lumina.gsam import BumbleGsam
from lumina.t1_dialogue_model import DialogueModel
from lumina.grounding import BOXES,parse_json,valid_box

def write(p,d): p.write_text(json.dumps(d,ensure_ascii=False,indent=2),encoding='utf-8')

def main():
    # This environment's Windows certificate-store parser fails on a local certificate.
    # Keep TLS verification enabled, using the installed Mozilla CA bundle.
    ssl._create_default_https_context=lambda:ssl.create_default_context(cafile=certifi.where())
    run=Path(sys.argv[1]).resolve(); inputs=json.loads((run/'inference-manifest.json').read_bytes())
    shared={r['sample']:r for r in json.loads((run/'prefilter-results.json').read_bytes())}
    evidence={}; start=time.perf_counter(); model=BumbleGsam(ROOT,evidence,'cpu',sam_device='cuda'); torch=model.torch
    from groundingdino.models.GroundingDINO import ms_deform_attn
    def apply(value,shapes,starts,locations,weights,step):
        return ms_deform_attn.multi_scale_deformable_attn_pytorch(value,shapes,locations,weights)
    ms_deform_attn.MultiScaleDeformableAttnFunction=type('TorchCudaAttention',(),{'apply':staticmethod(apply)})
    model.dino.to('cuda').eval(); torch.cuda.synchronize()
    evidence.update(load_s=time.perf_counter()-start,effective_dino_device='cuda',gpu=torch.cuda.get_device_name(0))
    results=[]
    def local(rgb,query,folder):
        start=time.perf_counter(); source,image=model.preprocess.transform(rgb)
        boxes,scores,phrases=model.predict(model.dino,image,caption=query+'.',box_threshold=.3,text_threshold=.25,device='cuda')
        torch.cuda.synchronize(); source=np.asarray(source); h,w=source.shape[:2]
        boxes=model.box_ops.box_cxcywh_to_xyxy(boxes)*boxes.new_tensor([w,h,w,h])
        selected=None; mask=np.zeros((h,w),dtype=np.uint8); component_rows=[]
        if len(boxes):
            # A fixed algorithmic choice, no annotation or semantic re-selection.
            selected=int(scores.argmax().item()); model.sam.set_image(source)
            transformed=model.sam.transform.apply_boxes_torch(boxes[selected:selected+1],(h,w)).to('cuda')
            masks,_,_=model.sam.predict_torch(point_coords=None,point_labels=None,boxes=transformed,multimask_output=False)
            torch.cuda.synchronize(); raw=masks[0,0].detach().cpu().numpy().astype(np.uint8)
            count,components,stats,_=cv2.connectedComponentsWithStats(raw,8)
            for i in range(1,count):
                x,y,bw,bh,area=map(int,stats[i]); component_rows.append({'component':i,'box':[x,y,x+bw,y+bh],'area':area})
            kept=[c for c in component_rows if c['area']>=16]
            chosen=max(kept,key=lambda c:c['area']) if kept else None
            if chosen: mask[components==chosen['component']]=1
        else: chosen=None
        pixel=chosen['box'] if chosen else None
        result={'found':pixel is not None,'bbox_2d':([pixel[0]*1000/w,pixel[1]*1000/h,pixel[2]*1000/w,pixel[3]*1000/h] if pixel else None),
            'latency_s':time.perf_counter()-start,'detections':boxes.cpu().tolist(),'scores':scores.cpu().tolist(),
            'phrases':phrases,'selected_detection':selected,'components':component_rows}
        np.save(folder/'mask.npy',mask,allow_pickle=False); write(folder/'result.json',result); return result
    # Measure and retain CUDA warmup separately; same public input, no scoring leakage.
    first=inputs['samples'][0]; warm=run/'warmup'; warm.mkdir()
    q=next(o['query'] for o in shared[first['id']]['objects'] if o['found'])
    evidence['warmup']=local(np.asarray(Image.open(run/first['image']).convert('RGB')),q,warm)['latency_s']
    write(run/'runtime.json',evidence)
    for repeat in range(3):
        for sample in inputs['samples']:
            path=run/sample['image']; assert hashlib.sha256(path.read_bytes()).hexdigest()==sample['sha256']
            rgb=np.asarray(Image.open(path).convert('RGB'))
            for index,obj in enumerate(shared[sample['id']]['objects']):
                order=['codex_dialogue','gsam'] if (repeat+index)%2==0 else ['gsam','codex_dialogue']
                for backend in order:
                    folder=run/'calls'/str(repeat)/sample['id']/str(index)/backend; folder.mkdir(parents=True)
                    result={'sample':sample['id'],'repeat':repeat,'backend':backend,'label':obj['label'],'query':obj['query'],
                        'image_sha256':sample['sha256'],'found':False,'bbox_2d':None,'latency_s':0.,'status':'ok',
                        'shared_ds_s':shared[sample['id']]['total_s']}
                    if obj['found']:
                        start=time.perf_counter()
                        try:
                            if backend=='gsam': result.update(local(rgb,obj['query'],folder))
                            else:
                                audit={}; raw=DialogueModel(folder)('grounding',SimpleNamespace(instructions=BOXES,
                                    task='Locate this single target: '+json.dumps([obj['query']],ensure_ascii=False)),[path],folder,audit)
                                predictions=parse_json(raw)
                                if not isinstance(predictions,list) or len(predictions)>1: raise ValueError('Expected zero or one target box')
                                if predictions:
                                    box=predictions[0].get('bbox_2d')
                                    if not valid_box(box): raise ValueError('Invalid box')
                                    result.update(found=True,bbox_2d=box)
                                result.update(latency_s=time.perf_counter()-start,model=audit)
                        except Exception as error:
                            result.update(status='error',error=str(error),latency_s=time.perf_counter()-start,found=False,bbox_2d=None)
                    else: result['skipped_by_shared_ds']=True
                    write(folder/'result.json',result); results.append(result); write(run/'results.json',results)
            print(json.dumps({'repeat':repeat,'sample':sample['id'],'completed':True}),flush=True)
    evidence['peak_gpu_allocated_gb']=torch.cuda.max_memory_allocated()/1024**3; write(run/'runtime.json',evidence)

if __name__=='__main__': main()
