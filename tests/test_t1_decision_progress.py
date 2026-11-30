"""The no-stage-check path must still execute, observe and advance learned steps."""
import io
import json
import sys
import time
from contextlib import contextmanager
from pathlib import Path
from types import SimpleNamespace
from zipfile import ZipFile

import numpy as np
import pytest
from PIL import Image

from lumina import t1_camera_health, t1_visual_runtime
from lumina.grounding import GroundingAssistant


def test_action_block_cannot_plan_handoff_confirmation_from_future_arm_motion():
    from lumina.board_agent import _action_block

    reply = {'actions': [{'action': 'upper_pose', 'reason': '伸臂'},
                         {'action': 'confirm_step', 'reason': '准备姿势'},
                         {'action': 'confirm_step', 'reason': '交接'},
                         {'action': 'follow_saved_route', 'reason': '返程'}]}
    with pytest.raises(ValueError, match='当前现场'):
        _action_block(reply, {'upper_pose', 'confirm_step'}, 'operation', 'interaction', 2)


@pytest.mark.parametrize('navigation_action', ['move_base', 'navigate_to_stop'])
@pytest.mark.parametrize('use_grounder', [False, True])
@pytest.mark.parametrize('remote_release,board_peer',
                         [(None, False), (True, False), (False, False), (True, True), (False, True)])
def test_action_decision_advances_steps_without_hidden_model_checks(tmp_path, monkeypatch, navigation_action,
                                                                  use_grounder, remote_release, board_peer):
    remote_upper = remote_release is not None
    block = not use_grounder and navigation_action == 'move_base'
    package=tmp_path/'task.zip'
    steps=[]
    stage_refs = [('navigation', 'F01'), ('operation', 'F02')]
    if remote_upper:
        stage_refs.append(('interaction', 'F03'))
    for kind,ref in stage_refs:
        steps.append({'kind':kind,'action':kind,'target':'door','success_condition':'observed result',
                      'vln_instruction':'approach door' if kind=='navigation' else '',
                      'evidence':[ref], 'factory_binding':None,
                      'stage':{'entry_condition':'visible door','entry_evidence':[ref],
                               'exit_evidence':[ref],'execution_instruction':'follow observed task'}})
    picture=io.BytesIO();Image.new('RGB',(80,60)).save(picture,format='PNG')
    telemetry=[{'id':ref,'offset_ms':i*1000,'joint_change':{'ordered_joint_samples':{
        'FL_HIP_PITCH_Joint':[[i*1000,.1+i,.2,.3]]}}} for i,ref in enumerate(('F01','F02'))]
    with ZipFile(package,'w') as z:
        z.writestr('task.json',json.dumps({'schema_version':1,'version':1,'cue':'door',
            'session_id':'20261112_204014_teaching_c3dd0a66',
            'task':{'goal':'approach and move arm','steps':steps},
            'frames':[{'id':ref} for _, ref in stage_refs], 'demonstration_telemetry':telemetry}))
        for _, ref in stage_refs:z.writestr('frames/'+ref+'.png',picture.getvalue())
    monkeypatch.setattr('lumina.t1_map_navigation.factory_boot_id', lambda: 'decision-replay-boot')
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
            if remote_upper and len(calls) in (2, 3, 4):
                raise RuntimeError('one board has no body sample while motion board has joint feedback')
            return SimpleNamespace(form_state=SimpleNamespace(current_form=2),
                action_info=SimpleNamespace(action_desc='BIPED_LOCOMOTION_WBC'),is_moving=False,is_fallen=False)
        def observe(self,path,after_ns=0,timeout=10.):
            np.savez(path,rgb=np.zeros((60,80,3),np.uint8),depth_m=np.ones((60,80),np.float32),
                     capture_ns=max(after_ns+1,time.time_ns()))
    class Skills:
        def __init__(self,robot):self.robot=robot
        def upper_status(self,**kwargs):return {'active':False}
        def finish_upper_control(self):return None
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
    actions = [navigation_action, 'confirm_step', 'upper_pose', 'confirm_step']
    if remote_upper:
        actions.insert(3, 'wait')
        actions.append('confirm_step')
    elif block:
        actions.pop()
    choices = iter(actions)
    calls=[]
    upper_calls = []
    relay_commands = []

    def model(stage,prompt,images,output,record):
        calls.append(stage);assert stage=='decision'
        context=json.loads(prompt.task)
        assert context['stage_context']['assessment_mode']=='decision'
        assert context['stage_context']['grounding_keywords']==['door']
        assert 'confirm_step 仅能在独立核对' not in prompt.instructions
        if context['step_number'] != 3:
            assert 'FL_HIP_PITCH_Joint' in json.dumps(context['demonstration_state_evidence'])
        if use_grounder:
            assert context['current_image_grounding']['visibility_source']=='ace_direct_current_image'
        else:
            assert 'current_image_grounding' not in context
        if context['step_number']==2:
            assert context['completed_steps']==[{'step':1,'action':'navigation'}]
            if remote_upper:
                assert context['current_robot_state']['upper_joint_rad'] == {'FL_HIP_PITCH_Joint': .4}
                assert context['current_robot_state']['joint_feedback']['FL_HIP_PITCH_Joint']['position'] == .4
        if context['step_number'] == 3:
            assert context['current_robot_state']['upper_control']['holding']
            assert context['completed_steps'][-1] == {'step': 2, 'action': 'operation'}
        action=next(choices)
        if action=='confirm_step':
            rows=context['working_memory']['executed'];assert rows
            assert context['stage_context']['capture_ns']>rows[-1]['ended_ns']
            if remote_upper and context['step_number'] == 2:
                assert context['last_tool_feedback']['control_status'] == 'unverified'
                assert context['last_tool_feedback']['holding']
            if context['step_number'] != 3:
                assert context['scene_memory']['anchor_label']=='door'
        parameters={'move_base':{'forward_m_s':.2,'lateral_m_s':0,'yaw_rad_s':0,'distance_m':.2,'reobserve_after_s':.5},
                    'navigate_to_stop':{'forward_m':.2,'left_m':0,'yaw_rad':0},
                    'upper_pose':{'targets':{'FL_HIP_PITCH_Joint':{'delta_rad':.1}},
                                  'max_velocity_rad_s':.2}}.get(action,{})
        extra = {'navigation_goal':{'role':'route_progress','landmark':'door','grounding_id':'G1',
                 'reference_frames':['F01'],'observed_evidence':'door and space are visible',
                 'heading_mode':'explicit','heading_reference':'continue forward',
                 'position_tolerance_m':.1,'heading_tolerance_rad':.1,
                 'look_at_body':None,'distance_range_m':None,'next_skill_condition':''}} if action=='navigate_to_stop' else {}
        if extra and not use_grounder:
            del extra['navigation_goal']['grounding_id']
        decision = {'action':action,'reason':'current image and receipt support this decision',
            **extra,'parameters':parameters,'scene_observation':{'current_description':'door in current image',
                'anchor_label':'door','association':'same' if context['scene_memory']['anchor_label'] else 'first_seen'}}
        if block and action == 'upper_pose':
            remaining = [{'action': 'speak', 'reason': 'Prompt after positioning', 'parameters': {'text': '请递袋'}}]
            if not remote_upper:
                remaining.append({'action': 'confirm_step', 'reason': 'This placement step uses the joint receipt'})
            return json.dumps({'actions': [decision, *remaining]})
        return json.dumps(decision)
    ace_calls=[]
    def ace(stage,prompt,*args):
        ace_calls.append(stage)
        assert json.loads(prompt.task)['keywords']==['door']
        return '[{"label":"door","bbox_2d":[100,100,900,900]}]'
    if use_grounder:
        model.grounder=GroundingAssistant(model,ace)
    run = tmp_path / '20261122_184935_teaching_c918725a'
    run.mkdir()
    if remote_upper:
        from lumina.t1_action_session import ActionSession
        from lumina.t1_dialogue_model import DialogueModel
        from t1_dialogue_remote import LocalRun, TaskUpperSession, next_step

        class MotionBoard:
            moving_frames = 0
            holding = False

            def feedback(self):
                return {'upper_ready': True, 'motion_frames': self.moving_frames,
                        'upper_hold': {'holding': self.holding},
                        'joint_feedback': {'source': 'iceoryx', 'positions_rad': {'FL_HIP_PITCH_Joint': .4},
                                           'joints': {'FL_HIP_PITCH_Joint': {'position': .4}}}}

            def dispatch(self, tool, parameters):
                assert tool == 'upper_pose'
                self.moving_frames += 10
                self.holding = True
                return {'verified': False, 'target_reached': False, 'hold_verified': False, 'holding': True,
                        'target_positions_rad': {'FL_HIP_PITCH_Joint': .48},
                        'observed_positions_rad': {'FL_HIP_PITCH_Joint': .4}, 'source': 'motion_control'}

            def confirm_stop(self, tool):
                return {'stopped_ns': time.time_ns()}

            def finish_upper_control(self):
                assert self.holding
                self.holding = False
                if not remote_release:
                    return {'released': False, 'error': '原厂尚未确认可退出自定义上肢模式'}
                return {'released': True, 'mode': 'BIPED_LOCOMOTION_WBC'}

            def close(self):
                assert not self.holding

        if board_peer:
            from lumina.t1_upper_peer import MotionPeer, UpperPeer

            @contextmanager
            def motion_session(folder, cue):
                folder.mkdir(parents=True)
                owned = ActionSession(folder.name, 'live', cue, lambda _: MotionBoard())
                try:
                    yield owned
                finally:
                    owned.close()

            motion = MotionPeer(tmp_path / 'motion', motion_session)

            def direct(packet, cancelled):
                relay_commands.append(packet['command']['action'])
                return motion.request(packet)

            model.upper_peer = UpperPeer(run, 'test', SimpleNamespace(request=direct, close=lambda: None))

            def upper_io(operation, **parameters):
                upper_calls.append(operation)
                return model.upper_peer.exchange(operation, **parameters)

            model.upper_io = upper_io
        else:
            action_session = ActionSession(run.name, 'live', 'test', lambda _: MotionBoard())

            def request(command):
                relay_commands.append(command['action'])
                return action_session.request(command)

            session = TaskUpperSession(SimpleNamespace(request=request, close=action_session.close))
            worker = DialogueModel(run, motion_relay=True)
            peer = LocalRun(run)
            observed_packets = set()

            def exchange(request_id, packet):
                if request_id not in observed_packets:
                    upper_calls.append(packet['operation'])
                    observed_packets.add(request_id)
                if packet['operation'] == 'stop':
                    return session.stop()
                return session.exchange(request_id, packet)

            worker.idle = lambda _: (next_step(peer, tmp_path / 'relay', 0, None, upper_io=exchange), time.sleep(.001))
            model.upper_io = worker.upper_io
    root=Path(__file__).resolve().parents[1]
    try:
        result=t1_visual_runtime.execute_task(package,root/'configs/t1_agent_rgbd.json',run,model,True,len(actions),
                                             goal_check_enabled=False,native_waypoints=True)
    finally:
        if remote_upper and not board_peer:
            session.close()
    assert result['status'] == ('upper_release_unconfirmed' if remote_release is False
                                else 'completed_by_decision_confirmation'), result.get('error', result)
    assert calls==['decision']*len(actions) and ace_calls==(['grounding-boxes']*len(actions) if use_grounder else [])
    assert result['confirmed_steps'] == [{'step': i, 'action': kind} for i, (kind, _) in enumerate(stage_refs, 1)]
    journal=json.loads((run/'execution-evidence.json').read_bytes())
    assert [r['action'] for r in journal['executed']] == [navigation_action, 'upper_pose',
                                                        *(['speak'] if block and not remote_upper else [])]
    assert all(r['source']=='action_decision' for r in journal['scene_confirmed'])
    if remote_upper:
        assert upper_calls == ['observe', 'dispatch', 'observe', 'observe', 'observe', 'stop']
        assert journal['executed'][1]['feedback']['source'] == 'motion_control'
        feedback = journal['executed'][1]['feedback']
        assert not feedback['verified'] and feedback['holding']
        assert feedback['control_status'] == 'unverified'
        assert relay_commands.count('dispatch') == relay_commands.count('stop') == 1
        assert result['upper_stop']['stop_confirmed'] and result['upper_stop']['motion_frames'] == 10
        assert result['upper_release']['released'] is remote_release
        if remote_release:
            assert result['upper_release']['mode'] == 'BIPED_LOCOMOTION_WBC'
        else:
            assert result['error'] == result['upper_release']['error']
    assert not list(run.glob('decision-*/stage-check*'))
    assert not (run / 'stage-assessment-mode.json').exists()
    assert not list(run.glob('decision-*/goal-check*'))
    if navigation_action=='navigate_to_stop':
        binding=journal['planned'][0]['navigation_binding']
        assert binding['status']=='ready' and binding['semantic_check']['separate_call'] is False
