"""Wheel-driven MuJoCo replay of two archived ACE proposals, with fixed upper joints.

No robot/API calls. Planar support suppresses chassis roll/pitch, not XY/yaw motion.
The only actuators are the two factory wheel joints. Environment geometry is assumed.
"""
import argparse
import copy
import hashlib
import json
import math
from pathlib import Path
import subprocess
import sys
import xml.etree.ElementTree as ET

import mujoco
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
# Reuse installed media packages without installing into the other project's venv.
if Path('D:/anaconda3/Lib/site-packages').exists():
    sys.path.append('D:/anaconda3/Lib/site-packages')
import cv2
import imageio_ffmpeg

SOURCE = ROOT / 'references/primebot-t1-model/xml/T1-V2.xml'
RUN = ROOT / 'runs/20261112_p5_door_wheel_sim_001'
WHEEL_JOINTS = ('RL_FOOT_Joint', 'RR_FOOT_Joint')


def write(path, obj):
    path.write_text(json.dumps(obj, ensure_ascii=False, indent=2, allow_nan=False), encoding='utf-8')


def quat_y(angle):
    return f'{math.cos(angle/2)} 0 {math.sin(angle/2)} 0'


def build(scene, folder):
    root = ET.parse(SOURCE).getroot()
    root.find('compiler').set('meshdir', str(SOURCE.parent.parent / 'meshes'))
    root.find('compiler').set('autolimits', 'true')
    for tag in ('actuator', 'sensor', 'keyframe', 'contact'):
        for e in root.findall(tag):
            root.remove(e)
    ET.SubElement(root, 'option', timestep='0.002', gravity='0 0 -9.81', integrator='implicitfast', iterations='80')
    visual = ET.SubElement(root, 'visual')
    ET.SubElement(visual, 'global', offwidth='1280', offheight='720')
    ET.SubElement(visual, 'headlight', ambient='.45 .45 .45', diffuse='.65 .65 .65')
    world = root.find('worldbody')
    robot = world.find('body')
    world.remove(robot)
    carrier = ET.SubElement(world, 'body', name='planar_support', pos='0 0 .7')
    for name, axis in [('base_x', '1 0 0'), ('base_y', '0 1 0'), ('base_z', '0 0 1')]:
        ET.SubElement(carrier, 'joint', name=name, type='slide', axis=axis, damping='.15', limited='false')
    ET.SubElement(carrier, 'joint', name='base_yaw', type='hinge', axis='0 0 1', damping='.2', limited='false')
    robot.set('quat', quat_y(-math.pi/2))
    robot.set('pos', '0 0 0')
    carrier.append(robot)
    locked = {}
    for body in robot.iter('body'):
        for free in body.findall('freejoint'):
            body.remove(free)
        for joint in list(body.findall('joint')):
            name = joint.get('name')
            if name in WHEEL_JOINTS:
                joint.set('limited', 'false')
                joint.attrib.pop('range', None)
                joint.set('damping', '.03')
                continue
            angle = math.pi/2 if 'HIP_PITCH' in name else (-.3 if 'KNEE' in name and name[:2] in ('RL','RR') else 0.)
            locked[name] = angle
            if angle:
                body.set('quat', quat_y(angle))
            body.remove(joint)
    # Preserve original collision geometry and use one nonduplicated visual mesh.
    for i, geom in enumerate(robot.iter('geom')):
        geom.set('name', f'robot_geom_{i}')
        if geom.get('contype') != '0':
            geom.set('friction', '1.0 .003 .0001')
            geom.set('solref', '.01 1')
    for wheel in ('RL_FOOT_Link', 'RR_FOOT_Link'):
        body = next(b for b in robot.iter('body') if b.get('name') == wheel)
        # Small colored mark attached to the rotating wheel makes rotation visible.
        ET.SubElement(body, 'geom', name=wheel+'_rotation_mark', type='capsule',
                      fromto='0 0 0 .052 0 0', size='.006', rgba='1 .3 .05 1', contype='0', conaffinity='0', mass='0')
    asset = root.find('asset')
    ET.SubElement(asset, 'texture', name='tiles', type='2d', builtin='checker', width='512', height='512', rgb1='.83 .84 .85', rgb2='.72 .74 .76')
    ET.SubElement(asset, 'material', name='tile_mat', texture='tiles', texrepeat='8 8', reflectance='.1')
    ET.SubElement(world, 'geom', name='floor', type='plane', size='6 6 .05', material='tile_mat', friction='1 .003 .0001')
    ET.SubElement(world, 'light', pos='1 -1 4', dir='0 0 -1', diffuse='.8 .8 .8')
    x, center_y, width = scene['door_x_m'], scene['door_y_m'], scene['door_width_m']
    angle=math.radians(scene.get('door_normal_yaw_deg',0))
    normal=np.array([math.cos(angle),math.sin(angle)])
    tangent=np.array([-math.sin(angle),math.cos(angle)])
    center=np.array([x,center_y])
    orientation=f'{math.cos(angle/2)} 0 0 {math.sin(angle/2)}'
    height = scene['door_height_m']
    if scene.get('obstacles', True):
        low, high = -width/2, width/2
        for name, start, stop in [('wall_right', -2., low), ('wall_left', high, 2.8)]:
            xy=center+tangent*(start+stop)/2
            ET.SubElement(world, 'geom', name=name, type='box', pos=f'{xy[0]} {xy[1]} {height/2}', quat=orientation,
                          size=f'.055 {(stop-start)/2} {height/2}', rgba='.60 .72 .77 .7')
        ET.SubElement(world, 'geom', name='lintel', type='box', pos=f'{x} {center_y} {height+.05}', quat=orientation, size=f'.07 {width/2+.07} .05', rgba='.12 .14 .16 1')
        for side in (low-.025, high+.025):
            xy=center+tangent*side-normal*.06
            ET.SubElement(world, 'geom', name='frame_'+str(side), type='box', pos=f'{xy[0]} {xy[1]} {height/2}', quat=orientation, size=f'.02 .025 {height/2}', rgba='.55 .06 .05 1')
        ET.SubElement(world,'geom',name='threshold_marker',type='box',pos=f'{x} {center_y} .004',quat=orientation,size=f'.015 {width/2} .004',rgba='.1 .65 .3 1',contype='0',conaffinity='0')
    # Camera fixed to chassis, optically looking forward; explicitly assumed extrinsics.
    ET.SubElement(carrier, 'camera', name='onboard', pos='.09 0 .12', xyaxes='0 -1 0 0 0 1', fovy='103')
    actuator = ET.SubElement(root, 'actuator')
    for i, joint in enumerate(WHEEL_JOINTS):
        ET.SubElement(actuator, 'velocity', name=f'wheel_motor_{i}', joint=joint, kv='5', forcelimited='true', forcerange='-15 15')
    path = folder/'scene.xml'
    ET.ElementTree(root).write(path, encoding='utf-8')
    model = mujoco.MjModel.from_xml_path(str(path)); data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)
    wheel_centers=[]
    for bodyname in ('RL_FOOT_Link','RR_FOOT_Link'):
        bid = mujoco.mj_name2id(model,mujoco.mjtObj.mjOBJ_BODY,bodyname)
        wheel_centers.append(data.xpos[bid].copy())
    # Initial placement only: align factory wheel radius with the floor.
    zaddr=model.jnt_qposadr[mujoco.mj_name2id(model,mujoco.mjtObj.mjOBJ_JOINT,'base_z')]
    data.qpos[zaddr]=.071-float(np.mean([p[2] for p in wheel_centers]))
    mujoco.mj_forward(model,data)
    track=abs(wheel_centers[0][1]-wheel_centers[1][1])
    write(folder/'model-adaptation.json', {'source':str(SOURCE.relative_to(ROOT)),
          'source_sha256':hashlib.sha256(SOURCE.read_bytes()).hexdigest(),'locked_joint_angles_rad':locked,
          'planar_support':'roll and pitch constrained; x/y/z/yaw dynamic; no base actuation',
          'actuators':list(WHEEL_JOINTS),'track_m':track,'wheel_radius_m':.07,
          'model_joint_count':model.njnt,'model_actuator_count':model.nu,
          'pose_source':'assumed upright configuration, not recovered live robot joint state'})
    return model,data,track


def wrap(x):return math.atan2(math.sin(x),math.cos(x))


class Encoder:
    def __init__(self,path,width,height,fps):
        self.proc=subprocess.Popen([imageio_ffmpeg.get_ffmpeg_exe(),'-hide_banner','-loglevel','error','-y',
             '-f','rawvideo','-pix_fmt','rgb24','-s',f'{width}x{height}','-r',str(fps),'-i','-',
             '-an','-c:v','libx264','-preset','fast','-crf','20','-pix_fmt','yuv420p','-movflags','+faststart',str(path)],stdin=subprocess.PIPE)
    def put(self,rgb):self.proc.stdin.write(rgb.tobytes())
    def close(self):
        self.proc.stdin.close()
        if self.proc.wait()!=0:raise RuntimeError('video encoder failed')


def run_trial(scene,proposal,name,render=True):
    folder=RUN/name;folder.mkdir(parents=True,exist_ok=True)
    model,data,track=build(scene,folder)
    addr={n:int(model.jnt_qposadr[mujoco.mj_name2id(model,mujoco.mjtObj.mjOBJ_JOINT,n)]) for n in ('base_x','base_y','base_z','base_yaw')}
    wheel_addr=[model.jnt_qposadr[mujoco.mj_name2id(model,mujoco.mjtObj.mjOBJ_JOINT,n)] for n in WHEEL_JOINTS]
    for _ in range(400):mujoco.mj_step(model,data)
    start=data.qpos[[addr['base_x'],addr['base_y'],addr['base_yaw']]].copy()
    # Targets stay in the settled initial body frame; no values are modified after collision.
    if proposal=='simple':
        theta=math.radians(10.5)
        target=np.array([1.5*math.cos(theta),1.5*math.sin(theta),theta])
        initial_turn=theta
    elif proposal=='structured':
        target=np.array([3.35,.0078125,-.015625]);initial_turn=math.atan2(target[1],target[0])
    else:
        target=np.array([.6,0,0]);initial_turn=0
    target[:2]+=start[:2];target[2]+=start[2];initial_turn+=start[2]
    state='turn';done=False;collision=None;trace=[];controls=[]
    renderer=mujoco.Renderer(model,height=400,width=640) if render else None
    ext=mujoco.MjvCamera();ext.type=mujoco.mjtCamera.mjCAMERA_FREE
    ext.lookat[:]=[1.25,.25,.6];ext.distance=3.8;ext.azimuth=135;ext.elevation=-28
    top=mujoco.MjvCamera();top.type=mujoco.mjtCamera.mjCAMERA_FREE
    top.lookat[:]=[1.35,.15,0];top.distance=4.2;top.azimuth=90;top.elevation=-89
    encoder=Encoder(folder/'replay.mp4',1280,460,20) if render else None
    status='running';end_time=None;start_t=float(data.time)
    maxsteps=int(20/.002)
    for tick in range(maxsteps):
        x,y,yaw=[float(data.qpos[addr[n]]) for n in ('base_x','base_y','base_yaw')]
        distance=math.hypot(target[0]-x,target[1]-y)
        v=w=0.
        if status=='running':
            if state=='turn':
                e=wrap(initial_turn-yaw);w=float(np.clip(3*e,-.55,.55))
                if abs(e)<.006:state='drive'
            elif state=='drive':
                # Track a fixed straight segment, avoiding point-chasing singularity at its endpoint.
                direction=np.array([math.cos(initial_turn),math.sin(initial_turn)])
                remaining=float(np.dot(target[:2]-[x,y],direction))
                cross=float(np.dot(np.array([x,y])-start[:2],[-direction[1],direction[0]]))
                e=wrap(initial_turn-yaw)
                w=float(np.clip(3*e-2*cross,-.55,.55));v=min(.3,1.1*max(remaining,0))*max(0,math.cos(e))
                if remaining<.015:state='final_heading'
            else:
                e=wrap(target[2]-yaw);w=float(np.clip(3*e,-.55,.55))
                if abs(e)<.006:
                    status='target_reached';end_time=float(data.time)
        # Conventional differential drive. Wheel axes in the official model are +Y.
        wheel_speeds=np.array([(v-w*track/2)/.07,(v+w*track/2)/.07])
        data.ctrl[:]=wheel_speeds
        mujoco.mj_step(model,data)
        for contact in data.contact[:data.ncon]:
            names=[mujoco.mj_id2name(model,mujoco.mjtObj.mjOBJ_GEOM,int(g)) or '' for g in (contact.geom1,contact.geom2)]
            if any(n.startswith(('wall_','frame_','lintel')) for n in names) and any(n.startswith('robot_geom_') for n in names):
                if collision is None:
                    collision={'time_s':float(data.time-start_t),'geoms':names,'penetration_m':float(-contact.dist),'position':[x,y,yaw]}
                    status='collision';end_time=float(data.time)
        if tick%25==0:
            trace.append([float(data.time-start_t),x,y,yaw,float(data.qpos[addr['base_z']]),*[float(data.qpos[a]) for a in wheel_addr]])
            controls.append([float(data.time-start_t),float(data.ctrl[0]),float(data.ctrl[1])])
            if render:
                renderer.update_scene(data,camera=ext);a=renderer.render().copy()
                renderer.update_scene(data,camera=top);b=renderer.render().copy()
                frame=np.full((460,1280,3),245,dtype=np.uint8);frame[60:,:640]=a;frame[60:,640:]=b
                title=('A: left 10.5 deg, then 1.5 m' if proposal=='simple' else 'Wheel-control check: straight 0.6 m' if proposal=='check' else 'B: x=3.35 m, y=0.0078 m, yaw=-0.895 deg')
                cv2.putText(frame,title,(15,25),cv2.FONT_HERSHEY_SIMPLEX,.65,(15,20,25),2)
                label=f'{status} | t={data.time-start_t:.1f}s | x={x-start[0]:.2f} y={y-start[1]:.2f} yaw={math.degrees(wrap(yaw-start[2])):.1f} deg'
                cv2.putText(frame,label,(15,50),cv2.FONT_HERSHEY_SIMPLEX,.55,(160,30,30) if collision else (25,90,40),1)
                encoder.put(frame)
                if tick==0:cv2.imwrite(str(folder/'start.png'),cv2.cvtColor(frame,cv2.COLOR_RGB2BGR))
                if collision and not (folder/'collision.png').exists():cv2.imwrite(str(folder/'collision.png'),cv2.cvtColor(frame,cv2.COLOR_RGB2BGR))
        if end_time is not None and data.time-end_time>.8:break
    if encoder:encoder.close();renderer.close();cv2.imwrite(str(folder/'end.png'),cv2.cvtColor(frame,cv2.COLOR_RGB2BGR))
    final=[float(data.qpos[addr[n]]) for n in ('base_x','base_y','base_yaw')]
    if status=='running':status='timeout'
    plane_yaw=math.radians(scene.get('door_normal_yaw_deg',0))
    normal=np.array([math.cos(plane_yaw),math.sin(plane_yaw)])
    signed_distance=float(np.dot(np.array(final[:2])-[scene['door_x_m'],scene['door_y_m']],normal))
    result={'status':status,'proposal':proposal,'scene':scene,'initial_pose':start.tolist(),'target_pose':target.tolist(),
            'final_pose':final,'position_error_m':math.hypot(final[0]-target[0],final[1]-target[1]),
            'heading_error_deg':math.degrees(wrap(final[2]-target[2])),'collision':collision,
            'center_past_door_plane':signed_distance>0,
            'signed_distance_to_door_plane_m':signed_distance,
            'radius_0_214_clear_of_plane':signed_distance>.214+.055,
            'duration_s':float(data.time-start_t),'wheel_joint_change_rad':[float(data.qpos[a]) for a in wheel_addr],
            'physics':'MuJoCo contacts, wheel-only velocity motors, no base force or pose writes during rollout',
            'limits':'assumed doorway, constrained chassis roll/pitch, frozen nonwheel joint posture; not factory balance/navigation controller'}
    write(folder/'result.json',result);np.savez_compressed(folder/'trajectory.npz',trace=np.asarray(trace),wheel_controls=np.asarray(controls))
    print(json.dumps({'trial':name,**result},ensure_ascii=False),flush=True)
    return result


def main():
    p=argparse.ArgumentParser();p.add_argument('--check',action='store_true');p.add_argument('--no-render',action='store_true');args=p.parse_args()
    RUN.mkdir(parents=True,exist_ok=True)
    estimate=json.loads((RUN/'door-geometry-estimate.json').read_text(encoding='utf-8'))
    scene={'door_x_m':estimate['median_center_forward_left_m'][0],
           'door_y_m':estimate['median_center_forward_left_m'][1],
           'door_width_m':estimate['median_width_m'],
           'door_normal_yaw_deg':estimate['median_normal_yaw_deg'],
           'door_height_m':1.9,'camera_yaw_assumption_deg':0,
           'provenance':'Approximate reconstruction from stored depth-visualization edge strips; camera/body alignment, height and static posture are assumptions. Not surveyed real geometry.'}
    if args.check:
        scene['obstacles']=False;run_trial(scene,'check','wheel_control_check',not args.no_render);return
    results=[run_trial(scene,k,'nominal_'+k,not args.no_render) for k in ('simple','structured')]
    write(RUN/'results.json',results)


if __name__=='__main__':main()
