import hashlib
import json
from pathlib import Path
import numpy as np
from PIL import Image
import pytest
from lumina.grounding import GroundingAssistant
from lumina.t1_grounding_depth import attach_depth, bind_landmark


def fixture(tmp_path):
    rgb=np.full((48,64,3),70,dtype=np.uint8); image=tmp_path/'current-rgb.png'; Image.fromarray(rgb).save(image)
    depth=np.full((48,64),np.nan,dtype=np.float32); depth[12:36:2,16:48:2]=2.
    observation=tmp_path/'rgbd.npz'
    np.savez(observation,rgb=rgb,depth_m=depth,capture_ns=123,
             intrinsics=np.array([[50.,0,32],[0,50,24],[0,0,1]]),optical_frame='camera_optical')
    grounding={'image_sha256':hashlib.sha256(image.read_bytes()).hexdigest(),'capture_ns':123,
               'objects':[{'label':'左侧完整红色门帘','found':True,'bbox_2d':[250,250,750,750],'source':'ace'}]}
    return rgb,observation,image,grounding


def test_same_frame_sparse_depth_stays_optical_not_body(tmp_path):
    _,observation,image,g=fixture(tmp_path); out=attach_depth(g,observation,image,tmp_path)
    d=out['objects'][0]['depth_evidence']
    assert d['valid_samples']==192 and d['optical_z_m']['median']==2.
    assert out['capture_ns']==123 and not out['base_coordinates_available']
    assert 'forward_m' not in json.dumps(out)
    bound=bind_landmark({'grounding_id':'G1'},out)
    assert bound['label']=='左侧完整红色门帘' and bound['capture_ns']==123
    assert bind_landmark({'landmark':'左侧完整红色门帘'},out)['association']=='exact_full_label'
    assert bind_landmark({'landmark':'门帘'},out) is None
    with pytest.raises(ValueError): bind_landmark({'grounding_id':'G9'},out)


def test_no_depth_does_not_invent_center_or_distance(tmp_path):
    rgb,observation,image,g=fixture(tmp_path)
    np.savez(observation,rgb=rgb,depth_m=np.full((48,64),np.nan),capture_ns=123)
    out=attach_depth(g,observation,image,tmp_path)
    assert out['objects'][0]['depth_evidence']['status']=='no_valid_depth'
    assert 'optical_z_m' not in out['objects'][0]['depth_evidence']


def test_wrong_frame_or_time_rejects_depth_association(tmp_path):
    rgb,observation,image,g=fixture(tmp_path)
    g['capture_ns']=122
    assert attach_depth(g,observation,image,tmp_path)['depth_status']=='unavailable'
    g['capture_ns']=123
    Image.fromarray(rgb+1).save(image)
    g['image_sha256']=hashlib.sha256(image.read_bytes()).hexdigest()
    assert attach_depth(g,observation,image,tmp_path)['depth_status']=='unavailable'


def test_stage_visibility_reused_without_second_ds_and_preserves_identity(tmp_path):
    _,observation,image,g=fixture(tmp_path)
    seed={**g,'status':'ok'}; calls=[]
    def ds(*args): pytest.fail('Must reuse the existing stage DS call')
    def ace(stage,prompt,images,out,record):
        calls.append(prompt.task)
        return json.dumps([{'label':'左侧完整红色门帘','bbox_2d':[250,250,750,750]}],ensure_ascii=False)
    result=GroundingAssistant(ds,ace)({},image,tmp_path,seed=seed)
    assert result['status']=='ok' and result['visibility_source']=='same_frame_stage_check'
    assert len(calls)==1 and '左侧完整红色门帘' in calls[0]
    assert result['model_calls'].keys()=={'boxes'}
    result=attach_depth(result,observation,image,tmp_path)
    assert result['objects'][0]['depth_evidence']['optical_z_m']['median']==2


def test_invalid_stage_seed_cannot_be_reused(tmp_path):
    _,_,image,g=fixture(tmp_path)
    def fail(*args): pytest.fail('Invalid seed must not cause another network call')
    result=GroundingAssistant(fail,fail)({},image,tmp_path,seed={'status':'ok','image_sha256':'stale','objects':g['objects']})
    assert result['status']=='unavailable' and not result['objects']
