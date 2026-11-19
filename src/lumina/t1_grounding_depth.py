"""Attach same-observation measured depth to 2D landmarks without inventing body coordinates."""
import hashlib
import math
from pathlib import Path
import numpy as np
from PIL import Image
from .grounding import valid_box
from .observation import validate_intrinsics
from .teaching_session import write_json


def attach_depth(grounding, observation, image, output):
    result={**grounding, 'objects':[dict(o) for o in grounding.get('objects',[])]}
    result['geometry_scope']='measured optical Z inside a predicted box; not object centroid, free space or base_link coordinates'
    result['base_coordinates_available']=False
    try:
        if hashlib.sha256(image.read_bytes()).hexdigest()!=grounding.get('image_sha256'):
            raise ValueError('地标图像已改变')
        with np.load(observation,allow_pickle=False) as data:
            rgb,depth=data['rgb'],data['depth_m']
            capture=int(data['capture_ns']) if 'capture_ns' in data else None
            intrinsics=data['intrinsics'] if 'intrinsics' in data else None
            frame=str(data['optical_frame'].item()) if 'optical_frame' in data else None
        preview=Image.fromarray(rgb); preview.thumbnail((640,480))
        with Image.open(image) as shown:
            if not np.array_equal(np.asarray(preview),np.asarray(shown.convert('RGB'))):
                raise ValueError('深度所配对的 RGB 与地标图像不一致')
        if depth.shape!=rgb.shape[:2] or depth.dtype.kind not in 'fi':
            raise ValueError('深度未配准至原始 RGB')
        if grounding.get('capture_ns') is not None and grounding['capture_ns']!=capture:
            raise ValueError('地标与深度的采集时刻不同')
        if intrinsics is not None: validate_intrinsics(intrinsics)
        result.update(depth_status='available',capture_ns=capture,optical_frame=frame,
                      observation_sha256=hashlib.sha256(Path(observation).read_bytes()).hexdigest())
        h,w=depth.shape
        for index,obj in enumerate(result['objects'],1):
            obj['grounding_id']=f'G{index}'
            if not obj.get('found') or not valid_box(obj.get('bbox_2d')): continue
            b=obj['bbox_2d']; x1,y1=math.floor(b[0]*w/1000),math.floor(b[1]*h/1000)
            x2,y2=min(w,math.ceil(b[2]*w/1000)),min(h,math.ceil(b[3]*h/1000))
            tile=depth[y1:y2,x1:x2]; valid=np.isfinite(tile)&(tile>0); values=tile[valid]
            measured={'status':'no_valid_depth','raw_rgb_wh':[w,h],'roi_xyxy_px':[x1,y1,x2,y2],
                      'valid_samples':int(values.size),'roi_pixels':int(tile.size),
                      'meaning':'surface samples may include foreground/background; a doorway box is not navigable floor'}
            if values.size:
                p10,p50,p90=map(float,np.percentile(values,[10,50,90]))
                measured.update(status='measured',optical_z_m={'p10':p10,'median':p50,'p90':p90},
                    depth_spread_m=p90-p10,valid_fraction=float(values.size/tile.size))
            if intrinsics is not None:
                # Camera rays only; not a commanded body yaw or a measured object centre.
                cx=(x1+x2-1)/2; cy=(y1+y2-1)/2
                measured['center_ray_optical']=[float((cx-intrinsics[0,2])/intrinsics[0,0]),
                                                float((cy-intrinsics[1,2])/intrinsics[1,1]),1.]
                measured['optical_axes']='x right, y down, z forward; not robot body axes'
            obj['depth_evidence']=measured
    except (ValueError,KeyError,TypeError,OSError) as error:
        result.update(depth_status='unavailable',depth_error=str(error))
    write_json(output/'grounding-depth.json',result)
    return result


def bind_landmark(goal, grounding):
    """Associate a goal with a current measured landmark, without changing its commanded pose."""
    ident=goal.get('grounding_id') if isinstance(goal,dict) else None
    association='explicit_id'
    if ident is None:
        # Models sometimes preserve the complete label but omit its ID. Only an
        # exact, unique full-label match is safe; never match a vague noun or history.
        matches=[o for o in (grounding or {}).get('objects', [])
                 if o.get('found') and o.get('grounding_id') and isinstance(goal,dict)
                 and o.get('label') == goal.get('landmark')]
        if len(matches)!=1: return None
        ident=matches[0]['grounding_id']
        association='exact_full_label'
    if not isinstance(ident,str) or not grounding or grounding.get('depth_status')!='available':
        raise ValueError('停靠引用了不可用的当前地标测量')
    obj=next((o for o in grounding['objects'] if o.get('grounding_id')==ident and o.get('found')),None)
    if obj is None: raise ValueError('停靠引用了不存在的当前地标编号')
    return {'grounding_id':ident,'association':association,'label':obj['label'],'source':obj.get('source'),
            'image_sha256':grounding['image_sha256'],'capture_ns':grounding.get('capture_ns'),
            'bbox_2d':obj['bbox_2d'],'depth_evidence':obj.get('depth_evidence'),
            'base_coordinates_available':False}
