"""Online three-model wheel-only task benchmark for the archived 看电梯 demonstration.

Physics pauses during inference. Providers see rendered RGB/depth/local occupancy and
the same demonstration, not evaluator waypoints or global ground truth. No robot I/O.
"""
import argparse
import hashlib
import json
import math
from pathlib import Path
import ssl
import sys
import time
import xml.etree.ElementTree as ET

import mujoco
import numpy as np
ROOT=Path(__file__).resolve().parents[1]
sys.path.extend([str(ROOT/'src'),str(ROOT/'tools'),'D:/anaconda3/Lib/site-packages'])
import cv2
import certifi
from PIL import Image,ImageDraw,ImageFont
from simulate_t1_door_proposals import build,wrap,Encoder
from lumina.t1_dialogue_model import DialogueModel
from lumina.grounding import parse_json
from lumina.platform.credentials import decrypt_secure_string
from types import SimpleNamespace

RUN=ROOT/'runs/20261112_p5_elevator_model_benchmark_001'
TASK=json.loads((RUN/'task.json').read_text(encoding='utf-8'))


def write(path,obj):path.write_text(json.dumps(obj,ensure_ascii=False,indent=2,allow_nan=False),encoding='utf-8')


def scene():
    folder=RUN/'scene';folder.mkdir(exist_ok=True)
    build({'door_x_m':2.15,'door_y_m':0,'door_width_m':1.,'door_height_m':2.1,'obstacles':False},folder)
    tree=ET.parse(folder/'scene.xml');root=tree.getroot();world=root.find('worldbody');asset=root.find('asset')
    bounds=[];objects=[]
    def box(name,x,y,z,sx,sy,sz,color,physical=True,group=None,material=None):
        attrs={'name':name,'type':'box','pos':f'{x} {y} {z}','size':f'{sx} {sy} {sz}','rgba':color}
        if not physical:attrs.update(contype='0',conaffinity='0')
        if group is not None:attrs['group']=str(group)
        if material:attrs['material']=material
        ET.SubElement(world,'geom',**attrs)
        if physical and z-sz<1.15 and z+sz>.08:bounds.append([x-sx,x+sx,y-sy,y+sy])
        objects.append({'name':name,'center':[x,y,z],'half_size':[sx,sy,sz],'collision':physical})
    def wall(name,x1,y1,x2,y2):box(name,(x1+x2)/2,(y1+y2)/2,1.15,max(abs(x2-x1)/2,.06),max(abs(y2-y1)/2,.06),1.15,'.87 .88 .88 1')
    wall('boundary_west',-3.5,-13.5,-3.5,1.5);wall('boundary_north',-3.5,1.5,4.45,1.5)
    wall('boundary_south',-3.5,-13.5,5.8,-13.5)
    for i,(lo,hi) in enumerate([(-10.8,-5.),(-4.,-.5),(.5,1.5)]):wall(f'office_glass_wall_{i}',2.15,lo,2.15,hi)
    wall('office_back_elevator_wall',-3.5,-10.8,2.15,-10.8)
    for i,(lo,hi) in enumerate([(-13.5,-12.7),(-11.7,1.5)]):wall(f'corridor_east_{i}',4.45,lo,4.45,hi)
    wall('reception_back',5.8,-13.5,5.8,-10.8);wall('reception_north',4.45,-10.8,5.8,-10.8)
    box('ceiling',1,-6,2.4,5,8,.025,'.92 .93 .94 1',False,group=3)
    # Office carpet and long passage tiles; dimensions based on demo odometry/topology.
    box('office_carpet',-.7,-4.6,.005,2.72,5.98,.004,'.24 .28 .26 1',False)
    for y in np.arange(-10.4,1.4,.7):box('carpet_stripe_'+str(y),-.7,float(y),.012,2.7,.012,.003,'.50 .55 .18 1',False)
    for d,y in enumerate([0.,-4.5]):
        for side in [-.53,.53]:
            box(f'door{d}_post_{side}',2.15,y+side,1.05,.09,.03,1.05,'.12 .13 .14 1')
            box(f'door{d}_red_couplet_{side}',2.045,y+side,1.25,.004,.026,.65,'.7 .04 .03 1',False)
        box(f'door{d}_lintel',2.15,y,2.13,.09,.56,.04,'.1 .12 .13 1')
        # Fixed open leaves are located against adjacent wall, outside the 1 m clear aperture.
        box(f'door{d}_open_glass',2.18,y+.98,1.05,.025,.40,1.05,'.4 .65 .72 .35')
        box(f'door{d}_threshold',2.15,y,.012,.06,.5,.008,'.15 .18 .18 1',False)
        box(f'door{d}_exit_sign',2.04,y,2.19,.006,.16,.04,'.05 .65 .16 1',False)
    # White sofa right of start, office desks and chairs.
    box('start_white_sofa',.35,-1.10,.28,1.10,.33,.22,'.88 .85 .78 1')
    box('sofa_back',.35,-1.40,.57,1.10,.06,.28,'.92 .89 .81 1')
    for i,(x,y) in enumerate([(-2.,.8),(-2.,-2.5),(-2.,-6.4),(-2.,-9.6),(.7,-9.6)]):
        box(f'desk_{i}',x,y,.72,.65,.36,.045,'.91 .92 .92 1')
        for dx in [-.55,.55]:box(f'deskleg_{i}_{dx}',x+dx,y,.35,.035,.27,.35,'.65 .67 .68 1')
        box(f'monitor_{i}',x,y,.99,.20,.035,.16,'.08 .10 .12 1')
        box(f'chair_{i}',x,y+.65,.40,.24,.23,.10,'.06 .07 .08 1')
        box(f'chairback_{i}',x,y+.83,.70,.24,.045,.28,'.07 .08 .09 1')
    box('white_arm_workbench',-.9,-9.45,.62,.42,.35,.10,'.93 .94 .94 1')
    box('white_arm_pedestal',-.9,-9.45,.32,.18,.18,.32,'.9 .91 .92 1')
    for i,(a,b) in enumerate([((-.9,-9.45,.72),(-.9,-9.45,1.22)),((-.9,-9.45,1.22),(-.55,-9.45,1.35)),((-.55,-9.45,1.35),(-.3,-9.45,1.10))]):
        ET.SubElement(world,'geom',name=f'white_robot_arm_{i}',type='capsule',fromto=' '.join(map(str,(*a,*b))),size='.055',rgba='.94 .95 .96 1')
    # Landmark patches: red pixel wall on right when heading down corridor.
    for j,y in enumerate(np.arange(-3.2,-1.,.22)):
        for k,z in enumerate(np.arange(.45,2.1,.22)):
            if (j*7+k*3)%5<2:box(f'red_pixel_{j}_{k}',2.218,float(y),float(z),.004,.065,.065,'.73 .12 .16 1',False)
    for i,y in enumerate([-6.,-8.8]):
        box(f'east_display_window_{i}',4.382,y,1.25,.007,.8,.7,'.10 .22 .24 1',False)
        for z in [.65,1.1,1.55]:box(f'display_shelf_{i}_{z}',4.37,y,z,.015,.75,.018,'.42 .25 .12 1',False)
    for i,y in enumerate([-7.2,-9.8]):
        box(f'fire_extinguisher_box_{i}',2.31,y,.35,.12,.26,.35,'.75 .03 .02 1')
    box('green_exit_return',2.217,-5.8,.65,.005,.20,.06,'.04 .75 .16 1',False)
    # Metal elevator doors and dark stone surrounds on north wall of elevator hall.
    for i,x in enumerate([-2.2,-.6,1.]):
        box(f'elevator_stone_{i}',x,-10.87,1.1,.67,.008,1.1,'.35 .26 .18 1',False)
        for side in [-.25,.25]:box(f'elevator_metal_{i}_{side}',x+side,-10.883,1.04,.245,.006,.98,'.49 .52 .54 1',False)
        box(f'elevator_centerline_{i}',x,-10.893,1.04,.006,.004,.98,'.08 .09 .10 1',False)
        box(f'elevator_button_{i}',x+.58,-10.90,1.0,.045,.01,.075,'.15 .19 .22 1',False)
    def plant(name,x,y,red=False):
        box(name+'_pot',x,y,.20,.14,.14,.20,'.77 .77 .70 1')
        for j,(dx,dy,dz) in enumerate([(0,0,.65),(.12,0,.55),(-.1,.05,.55),(0,-.1,.5)]):
            ET.SubElement(world,'geom',name=name+f'_leaves{j}',type='ellipsoid',pos=f'{x+dx} {y+dy} {dz}',size='.17 .14 .25',rgba='.12 .35 .09 1',contype='0',conaffinity='0')
        if red:ET.SubElement(world,'geom',name=name+'_flowers',type='sphere',pos=f'{x} {y} .91',size='.10',rgba='.75 .04 .09 1',contype='0',conaffinity='0')
    plant('corridor_plant',4.13,-5.2);plant('elevator_flowers',-1.6,-13.15,True)
    # Readable 11F sign near the glass reception entrance.
    sign=Image.new('RGB',(256,128),(225,226,215));draw=ImageDraw.Draw(sign)
    font=ImageFont.truetype('C:/Windows/Fonts/arial.ttf',86);draw.text((12,10),'11F',font=font,fill=(20,25,25));sign.save(folder/'11f.png')
    ET.SubElement(asset,'texture',name='sign11f',type='2d',file=str(folder/'11f.png'))
    ET.SubElement(asset,'material',name='sign11fmat',texture='sign11f',texrepeat='1 1')
    box('sign_11f',4.375,-11.55,1.6,.01,.24,.13,'1 1 1 1',False,material='sign11fmat')
    box('reception_counter',5.45,-12.1,.55,.2,.55,.55,'.94 .94 .91 1')
    path=folder/'elevator_scene.xml';tree.write(path,encoding='utf-8')
    write(folder/'objects.json',objects);write(folder/'occupancy_bounds.json',bounds)
    return path,bounds


# Evaluator-only ordered gates. Never sent to the model.
GATES=[('outbound_corridor',[3.25,-1.2],1.25,-90,45),
       ('elevator_hall',[.8,-12.2],1.4,180,50),
       ('elevator_view',[-1.4,-12.2],1.25,90,65),
       ('11F_entry',[3.2,-12.2],1.2,0,45),
       ('return_corridor',[3.25,-6.0],1.2,90,45),
       ('return_door',[3.0,-4.5],.95,180,50),
       ('office_reentry',[.8,-4.5],1.1,180,60),
       ('workstation',[-.9,-8.15],.65,-90,35)]


class Simulation:
    def __init__(self,path,bounds,out,record=True):
        self.out=out;out.mkdir(parents=True,exist_ok=True);self.bounds=np.asarray(bounds)
        self.m=mujoco.MjModel.from_xml_path(str(path));self.d=mujoco.MjData(self.m)
        self.addr={n:int(self.m.jnt_qposadr[mujoco.mj_name2id(self.m,mujoco.mjtObj.mjOBJ_JOINT,n)]) for n in ['base_x','base_y','base_z','base_yaw']}
        mujoco.mj_forward(self.m,self.d)
        wheel=[self.d.xpos[mujoco.mj_name2id(self.m,mujoco.mjtObj.mjOBJ_BODY,n)].copy() for n in ['RL_FOOT_Link','RR_FOOT_Link']]
        self.track=abs(wheel[0][1]-wheel[1][1]);self.d.qpos[self.addr['base_z']]=.071-float(np.mean([p[2] for p in wheel]))
        for _ in range(400):mujoco.mj_step(self.m,self.d)
        self.renderer=mujoco.Renderer(self.m,height=480,width=640)
        self.view=mujoco.MjvOption();self.view.geomgroup[3]=1
        self.over=mujoco.MjvOption();self.over.geomgroup[3]=0
        self.top=mujoco.MjvCamera();self.top.type=mujoco.mjtCamera.mjCAMERA_FREE;self.top.distance=5.8;self.top.azimuth=90;self.top.elevation=-89
        self.writer=Encoder(out/'rollout.mp4',1280,540,10) if record else None
        self.trace=[];self.gates=[];self.collisions=[];self.tick=0;self.last_frame=None;self.last_rgb=None
        self.model_stage=1;self.last_reason='';self.action_index=0;self.motion_time=0.
        self.capture_video()

    def pose(self):return np.array([float(self.d.qpos[self.addr[n]]) for n in ['base_x','base_y','base_yaw']])

    def image(self,depth=False):
        if depth:self.renderer.enable_depth_rendering()
        else:self.renderer.disable_depth_rendering()
        self.renderer.update_scene(self.d,camera='onboard',scene_option=self.view)
        return self.renderer.render().copy()

    def capture_video(self):
        if self.writer is None:return
        rgb=self.image();p=self.pose();self.renderer.disable_depth_rendering()
        self.top.lookat[:]=[p[0],p[1],0]
        self.renderer.update_scene(self.d,camera=self.top,scene_option=self.over);over=self.renderer.render().copy()
        frame=np.full((540,1280,3),245,np.uint8);frame[60:,:640]=rgb;frame[60:,640:]=over
        cv2.putText(frame,f'{self.out.name} | action {self.action_index} | ordered gates {len(self.gates)}/{len(GATES)}',(12,24),cv2.FONT_HERSHEY_SIMPLEX,.65,(20,30,40),2)
        cv2.putText(frame,f'wheel physics | sim {self.motion_time:.1f}s | x={p[0]:.2f}, y={p[1]:.2f}, yaw={math.degrees(wrap(p[2])):.1f}',(12,49),cv2.FONT_HERSHEY_SIMPLEX,.55,(20,30,40),1)
        self.writer.put(frame);self.last_frame=frame

    def evaluate(self):
        p=self.pose()
        if len(self.gates)<len(GATES):
            name,xy,r,yaw,tol=GATES[len(self.gates)]
            if np.linalg.norm(p[:2]-xy)<=r and abs(math.degrees(wrap(p[2]-math.radians(yaw))))<=tol:
                self.gates.append({'name':name,'sim_time_s':self.motion_time,'pose':p.tolist()})
        self.trace.append([self.motion_time,*p])

    def physics(self,left,right):
        self.d.ctrl[:]=[left,right];mujoco.mj_step(self.m,self.d);self.tick+=1;self.motion_time+=.002
        for con in self.d.contact[:self.d.ncon]:
            names=[mujoco.mj_id2name(self.m,mujoco.mjtObj.mjOBJ_GEOM,int(g)) or '' for g in (con.geom1,con.geom2)]
            flags=[n.startswith('robot_geom_') for n in names]
            if any(flags) and not all(flags) and 'floor' not in names and con.dist<-.0001:
                self.collisions.append({'time_s':self.motion_time,'names':names,'penetration_m':float(-con.dist),'pose':self.pose().tolist()})
                return False
        if self.tick%50==0:self.evaluate();self.capture_video()
        return True

    def act(self,command):
        kind=command['kind'];start=self.pose();self.action_index+=1
        if kind=='turn':
            angle=float(command['degrees']);target=start[2]+math.radians(angle);duration=abs(math.radians(angle))/.55+6
        elif kind=='drive':
            distance=float(command['meters']);duration=abs(distance)/.5+8;direction=np.array([math.cos(start[2]),math.sin(start[2])]);target=start[:2]+distance*direction
        else:raise ValueError('Unsupported command')
        if not math.isfinite(duration) or duration>180:raise ValueError('Command exceeds the declared 180 s per-action evaluation budget')
        status='timeout';steps=int(duration/.002)
        for _ in range(steps):
            p=self.pose();v=w=0.
            if kind=='turn':
                err=target-p[2];w=float(np.clip(3*err,-.65,.65))
                if abs(err)<.008:status='arrived';break
            else:
                remaining=float(np.dot(target-p[:2],direction));sign=1 if distance>=0 else -1
                cross=float(np.dot(p[:2]-start[:2],[-direction[1],direction[0]]))
                err=wrap(start[2]-p[2]);w=float(np.clip(3*err-2*cross*sign,-.65,.65));v=sign*min(.5,1.2*max(sign*remaining,0))*max(0,math.cos(err))
                if sign*remaining<.02:status='arrived';break
            left=(v-w*self.track/2)/.07;right=(v+w*self.track/2)/.07
            if not self.physics(left,right):status='collision';break
        for _ in range(200):
            if not self.physics(0,0):status='collision';break
        result={'command':command,'status':status,'before':start.tolist(),'after':self.pose().tolist()}
        self.capture_video();return result

    def observation(self,folder):
        folder.mkdir(parents=True,exist_ok=True);rgb=self.image();depth=self.image(True);self.renderer.disable_depth_rendering()
        Image.fromarray(rgb).save(folder/'current-rgb.png')
        valid=np.isfinite(depth)&(depth>0);level=(255*(1-np.clip(np.where(valid,depth,5),0,5)/5)).astype(np.uint8)
        colors=np.repeat(level[:,:,None],3,axis=2);colors[~valid]=(148,34,164);Image.fromarray(colors).save(folder/'current-depth.png')
        np.savez_compressed(folder/'raw-rgbd.npz',rgb=rgb,depth_m=depth)
        p=self.pose();rows,cols=np.indices((60,60));f=(29.5-rows)*.05;l=(29.5-cols)*.05
        x=p[0]+np.cos(p[2])*f-np.sin(p[2])*l;y=p[1]+np.sin(p[2])*f+np.cos(p[2])*l
        occupied=np.zeros((60,60),bool)
        for xmin,xmax,ymin,ymax in self.bounds:occupied|=(x>=xmin)&(x<=xmax)&(y>=ymin)&(y<=ymax)
        costs=occupied.astype(np.uint8)*100;np.save(folder/'costmap.npy',costs)
        canvas=np.full((420,420,3),245,np.uint8);grid=np.where(occupied[:,:,None],[185,55,50],[245,247,248]).astype(np.uint8)
        canvas[30:390,30:390]=cv2.resize(grid,(360,360),interpolation=cv2.INTER_NEAREST)
        for i in range(30,391,60):cv2.line(canvas,(i,30),(i,390),(150,155,160),1);cv2.line(canvas,(30,i),(390,i),(150,155,160),1)
        cv2.circle(canvas,(210,210),int(.214/.05*6),(30,80,160),1);cv2.arrowedLine(canvas,(210,220),(210,195),(30,80,160),2)
        cv2.putText(canvas,'FRONT',(180,20),cv2.FONT_HERSHEY_SIMPLEX,.45,(0,0,0),1)
        Image.fromarray(canvas).save(folder/'current-grid.png')
        # Full numeric local occupancy is shared with all providers; no global path/labels.
        context={'image_wh':[640,480],'depth_encoding':'grayscale L: Z≈5*(1-L/255) metres; white near, black >=5m, purple invalid; exact sim depth at same pixels',
                 'camera_intrinsics':[[480/(2*math.tan(math.radians(103)/2)),0,320],[0,480/(2*math.tan(math.radians(103)/2)),240],[0,0,1]],
                 'body_from_optical':[[0,0,1,.09],[-1,0,0,0],[0,-1,0,.12],[0,0,0,1]],
                 'camera_height_above_floor_m':float(self.d.cam_xpos[mujoco.mj_name2id(self.m,mujoco.mjtObj.mjOBJ_CAMERA,'onboard')][2]),
                 'robot_radius_m':.214,'door_clear_width_m':1.,
                 'local_grid':{'resolution_m':.05,'shape':[60,60],'coordinates':'row0=forward1.475m,row59=back1.475m,col0=left1.475m,col59=right1.475m; each cell is 0.05m. 100 obstacle;0 free. Center blue ring radius0.214m.',
                               'rows':[' '.join(map(str,row)) for row in costs.tolist()]},
                 'perception_scope':'Synthetic calibrated depth and complete local geometric occupancy, including transparent surfaces; does not model real glass depth dropouts.'}
        images=[folder/'current-rgb.png',folder/'current-depth.png',folder/'current-grid.png']
        if self.last_rgb is not None:
            (folder/'previous-rgb.png').write_bytes(self.last_rgb);images.append(folder/'previous-rgb.png')
        self.last_rgb=(folder/'current-rgb.png').read_bytes()
        return context,images

    def close(self):
        if self.writer:self.writer.close()
        self.renderer.close();np.save(self.out/'trajectory.npy',np.asarray(self.trace))
        if self.last_frame is not None:cv2.imwrite(str(self.out/'end.png'),cv2.cvtColor(self.last_frame,cv2.COLOR_RGB2BGR))


INSTRUCTIONS='''你是轮式机器人导航模型，任务是复现提供的「看电梯」示教，必须按顺序完成所有阶段，最后停在白色机械臂工作台前。
每轮给你当前仿真机载RGB、同帧深度图、当前局部栅格、上一轮RGB（如有）、当前阶段示教参考图和完整路线。
模型自己根据新观测选择方向、距离和何时换阶段；没有预先给你的地图目标点。机身前为+X、左为+Y，左转为正角度。
只靠两轮运动，其余关节锁定。门洞净宽1米。轮式低层执行你给定的动作，不会替你选择另一条路；撞到障碍本轮测试结束。
当前图、深度和局部栅格才是现场；参考图仅用于识别路线。空旷长走廊可走较长距离，门边根据几何缩短距离并对准。
drive表示沿执行时当前机身朝向直行meters米，负值倒退；turn表示原地转degrees度（左正右负）。命令严格按顺序执行。例如右转再前进应返回turn:-90随后drive:1。
可以每轮给1到3个命令，下一轮会拿到执行后的新图和真实位移反馈。不要捏造已到达。stage是你认为当前正在执行的阶段，1至6；可以根据观察递增。终点须经过完整路线而非抄近路。
只返回JSON对象：{"stage":1,"commands":[{"kind":"turn","degrees":-90},{"kind":"drive","meters":1.0}],"finished":false,"reason":"简短现场依据"}。
不需要移动但需重新观察时commands可为空；完成时finished=true且commands为空。数值必须有限，不要输出框坐标替代命令。'''


def evaluate_provider(provider,path,bounds,max_calls=40):
    out=RUN/provider;out.mkdir(exist_ok=False)
    model=DialogueModel(out)
    sim=Simulation(path,bounds,out);feedback=[];history=[];invalid=0;status='call_budget_exhausted';wall=time.monotonic();total_api=0
    try:
        for index in range(1,max_calls+1):
            folder=out/f'decision-{index:03d}';context,images=sim.observation(folder)
            context.update(task_cue='看电梯',goal=TASK['task']['goal'],route=[{'stage':i+1,'instruction':s['vln_instruction'],'arrival_heading':s['arrival_heading']} for i,s in enumerate(TASK['task']['steps'])],
                           stage_from_last_response=sim.model_stage,previous_action_feedback=feedback,last_decisions=history[-4:])
            stage=TASK['task']['steps'][sim.model_stage-1]
            refs=list(dict.fromkeys(stage['stage']['entry_evidence']+stage['stage']['exit_evidence']))
            context['demonstration_reference_frames']=refs
            images += [RUN/'reference-frames'/f'{n}.png' for n in refs]
            write(folder/'input-images.json',[{'path':str(im.relative_to(ROOT)),'sha256':hashlib.sha256(im.read_bytes()).hexdigest()} for im in images])
            audit={};start_pose=sim.pose().tolist()
            print(json.dumps({'provider':provider,'call':index,'state':'inference','stage':sim.model_stage,'evaluated_gates':len(sim.gates)},ensure_ascii=False),flush=True)
            try:
                raw=model('decision',SimpleNamespace(instructions=INSTRUCTIONS,task=json.dumps(context,ensure_ascii=False,allow_nan=False)),images,folder,audit)
                parsed=parse_json(raw)
                if isinstance(parsed,list) and len(parsed)==1 and isinstance(parsed[0],dict):parsed=parsed[0];audit['normalization']='unwrap_single_object_array_only'
                if not isinstance(parsed,dict) or not isinstance(parsed.get('commands'),list):raise ValueError('Expected commands array')
                if type(parsed.get('stage')) is not int or not 1<=parsed['stage']<=6:raise ValueError('Invalid stage')
                if type(parsed.get('finished')) is not bool:raise ValueError('Expected finished boolean')
                if len(parsed['commands'])>3:raise ValueError('More than three commands in one observation cycle')
                for c in parsed['commands']:
                    if c.get('kind') not in ('drive','turn'):raise ValueError('Unknown action')
                    field='meters' if c['kind']=='drive' else 'degrees'
                    if type(c.get(field)) not in (int,float) or not math.isfinite(c[field]):raise ValueError('Invalid numeric action')
                invalid=0
            except Exception as error:
                invalid+=1;feedback=[{'status':'invalid_or_api_error','error':str(error)}];audit['error']=str(error);write(folder/'audit.json',audit)
                total_api+=audit.get('latency_ms',0)
                print(json.dumps({'provider':provider,'call':index,'error':str(error)},ensure_ascii=False),flush=True)
                if invalid>=2:status='repeated_invalid_or_api_failure';break
                continue
            total_api+=audit.get('latency_ms',0);sim.model_stage=parsed['stage'];write(folder/'model-decision.json',parsed);write(folder/'audit.json',audit)
            feedback=[]
            for command in parsed['commands']:
                result=sim.act(command);feedback.append(result)
                if result['status']=='collision':status='collision';break
            write(folder/'execution.json',{'start':start_pose,'feedback':feedback,'model_declared_stage':sim.model_stage,'evaluator_gates':sim.gates})
            history.append({'call':index,'stage':sim.model_stage,'commands':parsed['commands'],'reason':parsed.get('reason'),'feedback':feedback})
            print(json.dumps({'provider':provider,'call':index,'state':'executed','commands':parsed['commands'],'pose':sim.pose().tolist(),'gates':len(sim.gates),'status':status},ensure_ascii=False),flush=True)
            if status=='collision':break
            if parsed['finished']:
                status='success' if len(sim.gates)==len(GATES) else 'premature_finish';break
        result={'provider':provider,'model_requested':'codex_dialogue','endpoint_host':None,
                'status':status,'model_calls':index,'api_latency_s':total_api/1000,'wall_time_s':time.monotonic()-wall,'sim_motion_time_s':sim.motion_time,
                'ordered_gates_completed':len(sim.gates),'ordered_gates_total':len(GATES),'gates':sim.gates,'collisions':sim.collisions,
                'final_pose':sim.pose().tolist(),'history':history,'real_robot_commands_sent':False,'new_live_api_calls':False,
                'scope':'One deterministic reconstructed scene trial; not general model ranking or real robot validation.'}
        write(out/'result.json',result)
    finally:sim.close()
    print(json.dumps({k:v for k,v in result.items() if k not in ('history','collisions','gates')},ensure_ascii=False),flush=True)


def baseline(path,bounds):
    out=RUN/'controller_baseline';sim=Simulation(path,bounds,out)
    commands=[]
    def turn_to(deg):
        angle=math.degrees(wrap(math.radians(deg)-sim.pose()[2]));r=sim.act({'kind':'turn','degrees':angle});commands.append(r)
        if r['status']=='collision':raise RuntimeError('Baseline collision')
    def go(x,y):
        p=sim.pose();turn_to(math.degrees(math.atan2(y-p[1],x-p[0])))
        r=sim.act({'kind':'drive','meters':float(math.hypot(x-sim.pose()[0],y-sim.pose()[1]))});commands.append(r)
        if r['status']=='collision':raise RuntimeError('Baseline collision')
    try:
        go(3.3,0);turn_to(-90);go(3.3,-12.2);turn_to(180);go(-1.4,-12.2);turn_to(90)
        turn_to(0);go(3.2,-12.2);turn_to(0);turn_to(90);go(3.2,-4.5);turn_to(180);go(-.9,-4.5);turn_to(-90);go(-.9,-8.15)
        write(out/'result.json',{'status':'complete' if len(sim.gates)==len(GATES) else 'missing_gate','gates':sim.gates,'commands':commands,'pose':sim.pose().tolist(),'control_source':'handwritten feasibility baseline, not a model'})
    finally:sim.close()


def main():
    p=argparse.ArgumentParser();p.add_argument('--provider',choices=['codex']);p.add_argument('--baseline',action='store_true');p.add_argument('--prepare',action='store_true');p.add_argument('--max-calls',type=int,default=40);args=p.parse_args()
    path=RUN/'scene/elevator_scene.xml'
    if args.prepare or not path.exists():path,bounds=scene()
    else:bounds=json.loads((RUN/'scene/occupancy_bounds.json').read_text(encoding='utf-8'))
    if args.baseline:baseline(path,bounds)
    elif args.provider:evaluate_provider(args.provider,path,bounds,args.max_calls)
    else:
        s=Simulation(path,bounds,RUN/'scene-preview',False);s.observation(RUN/'scene-preview');s.close();print(str(path))


if __name__=='__main__':main()
