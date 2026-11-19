"""The no-stage-check path must still execute, observe and advance learned steps."""
import io
import json
import sys
import time
from pathlib import Path
from types import SimpleNamespace
from zipfile import ZipFile

import numpy as np
import pytest
from PIL import Image

from lumina import t1_camera_health, t1_visual_runtime
from lumina.grounding import GroundingAssistant


@pytest.mark.parametrize('navigation_action', ['move_base', 'navigate_to_stop'])
@pytest.mark.parametrize('use_grounder', [False, True])
def test_action_decision_advances_steps_without_hidden_model_checks(tmp_path, monkeypatch, navigation_action, use_grounder):
    package=tmp_path/'task.zip'
    steps=[]
    for kind,ref in (('navigation','F01'),('operation','F02')):
        steps.append({'kind':kind,'action':kind,'target':'door','success_condition':'observed result',
                      'vln_instruction':'approach door' if kind=='navigation' else '',
                      'evidence':[ref], 'factory_binding':None,
                      'stage':{'entry_condition':'visible door','entry_evidence':[ref],
                               'exit_evidence':[ref],'execution_instruction':'follow observed task'}})
    picture=io.BytesIO();Image.new('RGB',(80,60)).save(picture,format='PNG')
    telemetry=[{'id':ref,'offset_ms':i*1000,'joint_change':{'ordered_joint_samples':{
        'FL_HIP_PITCH_Joint':[[i*1000,.1+i,.2,.3]]}}} for i,ref in enumerate(('F01','F02'))]
    with ZipFile(package,'w') as z:
        z.writestr('task.json',json.dumps({'schema_version':1,'version':1,
            'session_id':'20261112_204014_teaching_c3dd0a66',
            'task':{'goal':'approach and move arm','steps':steps},
            'frames':[{'id':ref} for ref in ('F01','F02')], 'demonstration_telemetry':telemetry}))
        for ref in ('F01','F02'):z.writestr('frames/'+ref+'.png',picture.getvalue())
    monkeypatch.setitem(sys.modules,'rclpy',SimpleNamespace(init=lambda:None,shutdown=lambda:None,
        create_node=lambda *a,**k:SimpleNamespace(destroy_node=lambda:None,
            get_service_names_and_types=lambda:[],get_topic_names_and_types=lambda:[],
            get_clock=lambda:SimpleNamespace(now=lambda:SimpleNamespace(nanoseconds=time.time_ns())))))
    monkeypatch.setattr(t1_camera_health,'ensure_camera',lambda *a,**k:None)
    class Robot:
        def __init__(self,node,profile,execute,cancelled):
            self.cancelled=cancelled;self.motion_frames=0
        def spin(self,*a):pass
        def pose(self):return 0.,0.,0.
        def fresh(self,topic,*a):
            if topic!=t1_visual_runtime.STATE:raise RuntimeError('no joint topic in mock')
            return SimpleNamespace(form_state=SimpleNamespace(current_form=2),
                action_info=SimpleNamespace(action_desc='BIPED_LOCOMOTION_WBC'),is_moving=False,is_fallen=False)
        def observe(self,path,after_ns=0):
            np.savez(path,rgb=np.zeros((60,80,3),np.uint8),depth_m=np.ones((60,80),np.float32),
                     capture_ns=max(after_ns+1,time.time_ns()))
    class Skills:
        def __init__(self,robot):self.robot=robot
        def upper_status(self,**kwargs):return {'active':False}
        def close(self):pass
        def dispatch(self,action,parameters):
            self.robot.motion_frames+=1
            return {'tool':action,'verified':True}
    monkeypatch.setattr(t1_visual_runtime,'Robot',Robot)
    monkeypatch.setattr(t1_visual_runtime,'FactoryTools',Skills)
    class Navigation:
        def __init__(self,robot):self.robot=robot
        def capture_origin(self,*args,**kwargs):return None
        def decision_grid(self,*args):return None
        def decision_radius(self):return .21
        def navigate(self,parameters,capture_ns,origin):
            self.robot.motion_frames+=1
            return {'tool':'navigate_to_stop','verified':True,'stopped_ns':time.time_ns()}
    monkeypatch.setattr(t1_visual_runtime,'FactoryNavigation',Navigation)
    actions=iter((navigation_action,'confirm_step','upper_pose','confirm_step'));calls=[]
    def model(stage,prompt,images,output,record):
        calls.append(stage);assert stage=='decision'
        context=json.loads(prompt.task)
        assert context['stage_context']['assessment_mode']=='decision'
        assert context['stage_context']['grounding_keywords']==['door']
        assert 'confirm_step 仅能在独立核对' not in prompt.instructions
        assert 'FL_HIP_PITCH_Joint' in json.dumps(context['demonstration_state_evidence'])
        if use_grounder:
            assert context['current_image_grounding']['visibility_source']=='ace_direct_current_image'
        else:
            assert 'current_image_grounding' not in context
        if context['step_number']==2:
            assert context['completed_steps']==[{'step':1,'action':'navigation'}]
        action=next(actions)
        if action=='confirm_step':
            rows=context['working_memory']['executed'];assert rows
            assert context['stage_context']['capture_ns']>rows[-1]['ended_ns']
            assert context['scene_memory']['anchor_label']=='door'
        parameters={'move_base':{'forward_m_s':.2,'lateral_m_s':0,'yaw_rad_s':0,'distance_m':.2,'reobserve_after_s':.5},
                    'navigate_to_stop':{'forward_m':.2,'left_m':0,'yaw_rad':0},
                    'upper_pose':{'targets':{'FL_HIP_PITCH_Joint':{'delta_rad':.1}},
                                  'max_velocity_rad_s':.2,'hold_s':0}}.get(action,{})
        extra = {'navigation_goal':{'role':'route_progress','landmark':'door','grounding_id':'G1',
                 'reference_frames':['F01'],'observed_evidence':'door and space are visible',
                 'heading_mode':'explicit','heading_reference':'continue forward',
                 'position_tolerance_m':.1,'heading_tolerance_rad':.1,
                 'look_at_body':None,'distance_range_m':None,'next_skill_condition':''}} if action=='navigate_to_stop' else {}
        if extra and not use_grounder:
            del extra['navigation_goal']['grounding_id']
        return json.dumps({'action':action,'reason':'current image and receipt support this decision',
            **extra,'parameters':parameters,'scene_observation':{'current_description':'door in current image',
                'anchor_label':'door','association':'same' if context['scene_memory']['anchor_label'] else 'first_seen'}})
    ace_calls=[]
    def ace(stage,prompt,*args):
        ace_calls.append(stage)
        assert json.loads(prompt.task)['keywords']==['door']
        return '[{"label":"door","bbox_2d":[100,100,900,900]}]'
    if use_grounder:
        model.grounder=GroundingAssistant(model,ace)
    run=tmp_path/'run';run.mkdir()
    root=Path(__file__).resolve().parents[1]
    result=t1_visual_runtime.execute_task(package,root/'configs/t1_agent_rgbd.json',run,model,True,4,
                                         stage_check_enabled=False,goal_check_enabled=False,native_waypoints=True)
    assert result['status']=='completed_by_decision_confirmation',result
    assert calls==['decision']*4 and ace_calls==(['grounding-boxes']*4 if use_grounder else [])
    assert result['confirmed_steps']==[{'step':1,'action':'navigation'},{'step':2,'action':'operation'}]
    journal=json.loads((run/'execution-evidence.json').read_bytes())
    assert len(journal['executed'])==2 and all(r['source']=='action_decision' for r in journal['scene_confirmed'])
    assert not list(run.glob('decision-*/stage-check*'))
    assert not list(run.glob('decision-*/goal-check*'))
    if navigation_action=='navigate_to_stop':
        binding=journal['planned'][0]['navigation_binding']
        assert binding['status']=='ready' and binding['semantic_check']['separate_call'] is False
