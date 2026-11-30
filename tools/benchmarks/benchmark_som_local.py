"""Frozen GSAM candidate benchmark; no annotation coordinates enter inference."""
import argparse
import hashlib
import json
import os
from pathlib import Path
import sys
import time

ROOT=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(ROOT/'src'))
import cv2
import numpy as np
from PIL import Image,ImageDraw,ImageFont
from lumina.gsam import BumbleGsam,NoMasks


def write(path,data):
    path.write_text(json.dumps(data,ensure_ascii=False,indent=2),encoding='utf-8')


def candidates(mask):
    result=[]
    for label in np.unique(mask):
        if not label: continue
        yy,xx=np.where(mask==label)
        result.append({'id':int(label),'bbox_xyxy_px':[int(xx.min()),int(yy.min()),int(xx.max())+1,int(yy.max())+1],
                       'area_px':int(len(xx))})
    return result


def draw_som(rgb,items,path):
    image=Image.fromarray(rgb); draw=ImageDraw.Draw(image)
    font=ImageFont.truetype('C:/Windows/Fonts/arialbd.ttf',13)
    for obj in items:
        x1,y1,x2,y2=obj['bbox_xyxy_px']; label=str(obj['id'])
        draw.rectangle((x1,y1,x2-1,y2-1),outline=(0,210,255),width=1)
        # Label above the region when possible, preserving tiny buttons themselves.
        bounds=draw.textbbox((0,0),label,font=font); w=bounds[2]+6; h=17
        x=min(max(0,(x1+x2-w)//2),image.width-w); y=y1-h if y1>=h else y2
        y=min(max(0,y),image.height-h)
        draw.rectangle((x,y,x+w,y+h),fill='white',outline='black')
        draw.text((x+3,y),label,font=font,fill='black')
    image.save(path)


def main():
    p=argparse.ArgumentParser(description=__doc__); p.add_argument('run',type=Path)
    p.add_argument('--dino-device',choices=['cpu','cuda-torch'],default='cpu')
    p.add_argument('--queries',choices=['fixed','preselected'],default='fixed')
    args=p.parse_args(); run=args.run.resolve(); manifest=json.loads((run/'inference-manifest.json').read_bytes())
    load_begin=time.perf_counter(); evidence={}
    model=BumbleGsam(ROOT,evidence,'cpu',sam_device='cuda')
    dino_device='cpu'
    if args.dino_device=='cuda-torch':
        # Evaluation-only backend: use the upstream PyTorch implementation on CUDA.
        # The pinned extension is absent; no upstream source or weights are changed.
        from groundingdino.models.GroundingDINO import ms_deform_attn
        def torch_apply(value,shapes,starts,locations,weights,step):
            return ms_deform_attn.multi_scale_deformable_attn_pytorch(value,shapes,locations,weights)
        ms_deform_attn.MultiScaleDeformableAttnFunction=type('TorchCudaAttention',(),{'apply':staticmethod(torch_apply)})
        model.dino.to('cuda').eval(); dino_device='cuda'
    torch=model.torch; torch.cuda.synchronize()
    evidence.update(load_s=time.perf_counter()-load_begin,cpu_threads=torch.get_num_threads(),
        gpu=torch.cuda.get_device_name(0),mode=args.dino_device+' GroundingDINO + CUDA HQ-SAM',
        effective_dino_device=dino_device,attention_backend='upstream PyTorch function' if dino_device=='cuda' else 'original CPU path')
    write(run/'runtime.json',evidence)
    print(json.dumps({'loaded_s':evidence['load_s'],'cpu_threads':evidence['cpu_threads'],'gpu':evidence['gpu']}),flush=True)
    results=[]
    selected={r['sample']:r for r in json.loads((run/'prefilter-results.json').read_bytes())} if args.queries=='preselected' else {}
    for sample in manifest['samples']:
        image_path=run/sample['image']; assert hashlib.sha256(image_path.read_bytes()).hexdigest()==sample['sha256']
        rgb=np.asarray(Image.open(image_path).convert('RGB'))
        queries=([(f'preselected-{i}',obj['query']) for i,obj in enumerate(selected[sample['id']]['objects']) if obj['found']]
                 if selected else [('generic','all objects'),('task',sample['query'])])
        for mode,query in queries:
            folder=run/'local'/sample['id']/mode; folder.mkdir(parents=True,exist_ok=False)
            start=time.perf_counter(); source,image=model.preprocess.transform(rgb)
            boxes,scores,phrases=model.predict(model.dino,image,caption=query+'.',box_threshold=.3,text_threshold=.25,device=dino_device)
            torch.cuda.synchronize()
            dino_end=time.perf_counter(); source=np.asarray(source); h,w=source.shape[:2]
            pixels=model.box_ops.box_cxcywh_to_xyxy(boxes)*boxes.new_tensor([w,h,w,h])
            if len(boxes):
                model.sam.set_image(source)
                transformed=model.sam.transform.apply_boxes_torch(pixels,(h,w)).to('cuda')
                masks,_,_=model.sam.predict_torch(point_coords=None,point_labels=None,boxes=transformed,multimask_output=False)
                torch.cuda.synchronize(); raw_masks=masks[:,0].detach().cpu().numpy().copy()
            else:
                masks=None; raw_masks=np.zeros((0,h,w),dtype=bool)
            sam_end=time.perf_counter()
            np.savez_compressed(folder/'predictions.npz',masks=raw_masks,boxes=pixels.cpu().numpy(),scores=scores.cpu().numpy())
            details={'sample':sample['id'],'query_mode':mode,'query':query,'dino_s':dino_end-start,'sam_s':sam_end-dino_end,
                     'inference_s':sam_end-start,'raw_detections':len(boxes),'phrases':phrases,
                     'boxes_xyxy_px':pixels.cpu().tolist(),'scores':scores.cpu().tolist(),'variants':{}}
            for variant in ['stock','small_objects']:
                post=time.perf_counter()
                if masks is None:
                    items=[]; final=np.zeros((h,w),dtype=np.uint16)
                elif variant=='stock':
                    try: combined=model.preprocess.combine_masks(masks.clone())
                    except NoMasks: combined=np.zeros((h,w),dtype=np.uint8)
                    final=np.zeros((h,w),dtype=np.uint16); kept=0
                    for label,area in enumerate(np.bincount(combined.ravel())[1:],start=1):
                        if area>=200:
                            kept+=1; final[combined==label]=kept
                    items=candidates(final)
                else:
                    # Development adaptation: preserve small instance components, no opening.
                    # No annotation, hand box or target-specific threshold is used.
                    final=np.zeros((h,w),dtype=np.uint16); items=[]; kept=0
                    for detection,raw in enumerate(raw_masks):
                        count,components,stats,_=cv2.connectedComponentsWithStats(raw.astype(np.uint8),8)
                        for label in range(1,count):
                            x,y,bw,bh,area=map(int,stats[label])
                            if area<16: continue
                            kept+=1; final[components==label]=kept
                            items.append({'id':kept,'bbox_xyxy_px':[x,y,x+bw,y+bh],
                                          'area_px':area,'detection_index':detection})
                post_s=time.perf_counter()-post
                render_start=time.perf_counter(); draw_som(rgb,items,folder/f'{variant}-som.png')
                render_s=time.perf_counter()-render_start
                np.save(folder/f'{variant}-instances.npy',final,allow_pickle=False)
                details['variants'][variant]={'candidates':items,'postprocess_s':post_s,'render_s':render_s,
                    'local_ready_s':sam_end-start+post_s+render_s,'som_image':str((folder/f'{variant}-som.png').relative_to(run))}
            write(folder/'result.json',details); results.append(details); write(run/'local-results.json',results)
            print(json.dumps({'sample':sample['id'],'mode':mode,'inference_s':details['inference_s'],
                              'candidates':{k:len(v['candidates']) for k,v in details['variants'].items()} }),flush=True)
    if selected:
        write(run/'per-query-results.json',results)
        consolidated=[]
        for sample in manifest['samples']:
            rgb=np.asarray(Image.open(run/sample['image']).convert('RGB'))
            folder=run/'local'/sample['id']/'preselected'; folder.mkdir(parents=True,exist_ok=False)
            parts=[r for r in results if r['sample']==sample['id']]
            row={'sample':sample['id'],'query_mode':'preselected','preselect_s':selected[sample['id']]['total_s'],'variants':{}}
            for variant in ['stock','small_objects']:
                items=[]
                for part in parts:
                    for obj in part['variants'][variant]['candidates']:
                        items.append({**obj,'id':len(items)+1,'query':part['query']})
                start=time.perf_counter(); path=folder/f'{variant}-som.png'; draw_som(rgb,items,path)
                render_s=time.perf_counter()-start
                local_s=sum(r['inference_s']+r['variants'][variant]['postprocess_s'] for r in parts)+render_s
                row['variants'][variant]={'candidates':items,'local_ready_s':local_s,'render_s':render_s,
                    'som_image':str(path.relative_to(run))}
            consolidated.append(row)
        write(run/'local-results.json',consolidated)
    evidence['peak_gpu_allocated_gb']=torch.cuda.max_memory_allocated()/1024**3
    write(run/'runtime.json',evidence)


if __name__=='__main__': main()
