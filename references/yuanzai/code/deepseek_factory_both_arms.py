"""Native T1 BOTH_HANDS_RAISE/RESET and walking while native hold is active.

SDK 2.1.1.1/3/4 and SetMcPresetMotion. The factory CSV supplies the posture;
this adapter never synthesizes shoulder/elbow angles or plays HAL commands.
"""
import csv
import hashlib
import math
import threading
from pathlib import Path
import time
from upper_trajectory import LIMITS,validate_pose

FACTORY_RAISE=2015
FACTORY_RESET=100
FACTORY_RESOURCE='/robot/software/mc/bin/cfg/robot/qd1_t2d0/res/biped_upper_motion/Double_hand_raise_holding.csv'


def read_factory_posture(path):
    path=Path(path);data=path.read_bytes()
    with path.open(encoding='utf-8-sig',newline='') as stream:rows=list(csv.DictReader(stream))
    required={'timeCNT'}|{'command_pos::'+n for n in LIMITS}
    if not rows or set(rows[0])!=required:raise ValueError('原厂双臂轨迹列与T1六关节不一致')
    def pose(row):
        p={n:float(row['command_pos::'+n]) for n in LIMITS};validate_pose(p);return p
    start,end=pose(rows[0]),pose(rows[-1])
    # Both upper arms and both elbows must actually be present in this resource.
    for n in ('FL_HIP_PITCH_Joint','FR_HIP_PITCH_Joint','FL_KNEE_Joint','FR_KNEE_Joint'):
        if abs(end[n]-start[n])<.15:raise ValueError('资源不是双肩双肘抬起轨迹')
    return {'start':start,'end':end,'source':str(path),'sha256':hashlib.sha256(data).hexdigest(),
            'duration_sec':(float(rows[-1]['timeCNT'])-float(rows[0]['timeCNT']))/1000}


class FactoryBothArms:
    def __init__(self,node,arm,velocity,resource=FACTORY_RESOURCE):
        from aimdk_msgs.srv import SetMcPresetMotion
        self.node,self.arm,self.velocity=node,arm,velocity
        self.client=node.create_client(SetMcPresetMotion,'/aimdk_5Fmsgs/srv/SetMcPresetMotion')
        self.posture=read_factory_posture(resource)
        self.holding=False;self.pending=False;self.last_result=None
        self.return_pose=None
        self.measured_hold_pose=None;self.last_pose_report=None
        self.hold_sample=None
        self.push_arm_telemetry=[]
        self.pushing=False;self.push_stop=threading.Event();self.push_before=None;self.push_result=None

    def require_wbc(self):
        if not self.arm.mode or self.arm.mode[:2]!=(300,100) or time.monotonic()-self.arm.mode[2]>.5:
            raise ValueError('原厂双臂动作需要稳定WBC/300，不自动起身')
        if self.arm.target is not None:raise ValueError('自定义上肢仍在持位，请先完成回撤')
        if not self.arm.battery or time.monotonic()-self.arm.battery[1]>2:raise ValueError('当前电源反馈未就绪')
        b=self.arm.battery[0]
        if b.current>0 or b.status&1 or b.status&(1<<25):raise ValueError('充电中不执行双臂动作')

    def joints(self):
        self.require_wbc();joints=self.arm.joints()
        validate_pose({n:j['position'] for n,j in joints.items()})
        if any(abs(j['effort'])>10 or max(j['motor_temp'],j['coil_temp'])>60 for j in joints.values()):
            raise ValueError('当前上肢负载或温度不适合继续动作')
        return joints

    def call_preset(self,motion_id,interrupt):
        from aimdk_msgs.srv import SetMcPresetMotion
        self.require_wbc()
        if motion_id not in (FACTORY_RAISE,FACTORY_RESET):raise ValueError('仅使用已核对的原厂双臂动作')
        if not self.client.service_is_ready():raise ValueError('原厂预设上肢服务未就绪')
        q=SetMcPresetMotion.Request();q.header.stamp=self.node.get_clock().now().to_msg()
        q.source='sdk_rpc';q.motion.value=motion_id;q.interrupt=interrupt
        future=self.client.call_async(q);end=time.monotonic()+4
        while not future.done() and time.monotonic()<end:time.sleep(.01)
        if not future.done():raise TimeoutError('原厂双臂动作响应未确认，不重发')
        answer=future.result()
        if answer is None or answer.response.header.code!=0:raise ValueError('原厂双臂动作被拒绝，未改用自定义轨迹')
        return {'motion_id':motion_id,'service_accepted':True,'factory_task_id':str(answer.response.task_id)}

    def wait_pose(self,goal,cancelled,timeout=14,alternatives=()):
        end=time.monotonic()+timeout;stable_since=None
        while time.monotonic()<end:
            if cancelled():raise InterruptedError('双臂动作已取消')
            actual={n:j['position'] for n,j in self.joints().items()}
            error=min(max(abs(actual[n]-candidate[n]) for n in candidate) for candidate in (goal,*alternatives))
            self.last_pose_report={'actual':actual,'goal':goal,'maximum_error_rad':error}
            if error<=.12:
                if stable_since is None:stable_since=time.monotonic()
                if time.monotonic()-stable_since>=.25:return actual
            else:stable_since=None
            time.sleep(.04)
        raise ValueError('原厂双臂未到达预设保持姿态')

    def wait_raised(self,before,cancelled,timeout=14):
        started=time.monotonic();end=started+timeout;stable_since=None;stable_pose=None
        names=('FL_HIP_PITCH_Joint','FR_HIP_PITCH_Joint','FL_KNEE_Joint','FR_KNEE_Joint')
        while time.monotonic()<end:
            if cancelled():raise InterruptedError('双臂动作已取消')
            actual={n:j['position'] for n,j in self.joints().items()}
            ratios={n:(actual[n]-before[n])/(self.posture['end'][n]-self.posture['start'][n]) for n in names}
            self.last_pose_report={'actual':actual,'before':before,'shoulder_elbow_progress_ratio':ratios,
                'factory_endpoint_error_rad':max(abs(actual[n]-self.posture['end'][n]) for n in actual)}
            # Verify the requested functional motion in all four joints. The
            # native player's WBC-dependent rest offset need not equal CSV row 1.
            symmetry=max(abs((actual[a]-actual[b])-(self.posture['end'][a]-self.posture['end'][b]))
                for a,b in (('FL_HIP_PITCH_Joint','FR_HIP_PITCH_Joint'),('FL_KNEE_Joint','FR_KNEE_Joint')))
            self.last_pose_report['bilateral_error_rad']=symmetry
            self.last_pose_report['factory_animation_duration_sec']=self.posture.get('duration_sec',4.)
            moved=all(r>=.7 for r in ratios.values()) and symmetry<=.08 and time.monotonic()-started>=self.posture.get('duration_sec',4.)
            stable=stable_pose is not None and max(abs(actual[n]-stable_pose[n]) for n in actual)<=.04
            if moved and stable:
                if stable_since is None:stable_since=time.monotonic()
                if time.monotonic()-stable_since>=.4:return actual
            else:stable_since=None;stable_pose=actual
            time.sleep(.04)
        raise ValueError('双肩双肘抬起并稳定保持未得到编码器确认')

    def raise_arms(self,cancelled=lambda:False):
        self.require_wbc()
        if self.holding and self.hold_ready():return {'phase':'succeeded',**self.status(),'encoder_pose_verified':True,'already_holding':True}
        if self.velocity.registered:raise ValueError('底座输入源尚未释放')
        before=self.arm.positions();self.joints()
        self.return_pose=dict(before)
        receipt=self.call_preset(FACTORY_RAISE,False)
        self.pending=True
        actual=self.wait_raised(before,cancelled)
        self.measured_hold_pose=dict(actual)
        self.holding=True;self.pending=False
        result={**receipt,'phase':'succeeded','holding_both_arms':True,'actual':actual,
                'joint_deltas_rad':{n:actual[n]-before[n] for n in actual},
                'posture_source':self.posture['source'],'encoder_pose_verified':True,'contact_tested':False,
                'verification_method':'both_shoulders_and_elbows_moved_and_measured_hold_stable',
                'pose_report':self.last_pose_report,
                'meaning':'factory both-shoulder and both-elbow raise/hold; chair contact not verified'}
        self.last_result=result;return result

    def lower_arms(self,cancelled=lambda:False):
        self.require_wbc()
        if self.velocity.registered:raise ValueError('底座输入源释放尚未确认，未收臂')
        # Native RESET restores the live WBC entry posture, which is not
        # necessarily the first row of the raise animation's resource CSV.
        return_pose=self.return_pose if self.return_pose is not None else self.arm.positions()
        receipt=self.call_preset(FACTORY_RESET,True)
        actual=self.wait_pose(return_pose,cancelled,alternatives=(self.posture['start'],))
        self.holding=False;self.pending=False
        self.measured_hold_pose=None
        result={**receipt,'phase':'succeeded','holding_both_arms':False,'actual':actual,'encoder_pose_verified':True,
                'return_pose_source':'measured_WBC_entry_or_factory_animation_start','return_pose':dict(return_pose)}
        self.last_result=result;return result

    def hold_ready(self):
        try:
            actual={n:j['position'] for n,j in self.joints().items()}
            goal=self.measured_hold_pose or self.posture['end']
            return self.holding and max(abs(actual[n]-goal[n]) for n in actual)<=.15
        except ValueError:return False

    def step(self,duration,cancelled=lambda:False,idle_navigation=False):
        if type(duration) not in (int,float) or not .2<=duration<=.5:raise ValueError('双臂保持短步为0.2至0.5秒')
        if not self.hold_ready():raise ValueError('原厂双肩双肘尚未抬起保持')
        self.velocity.context_guard=self.hold_ready
        result={}
        try:
            self.velocity.begin(cancelled,idle_navigation=idle_navigation);before=self.velocity.pose()
            self.velocity.start_step(.25,duration);end=time.monotonic()+duration
            while time.monotonic()<end:
                if cancelled():raise InterruptedError('双臂保持前进已取消')
                self.velocity.check();self.joints();time.sleep(.02)
        finally:
            try:result.update(self.velocity.stop_and_release())
            finally:self.velocity.context_guard=None
        after=self.velocity.pose()
        if before['frame_id']!=after['frame_id']:raise ValueError('短步前后定位坐标发生变化')
        distance=math.hypot(after['x']-before['x'],after['y']-before['y'])
        result.update(phase='succeeded',holding_both_arms=self.holding,before=before,after=after,
                      odometry_displacement_m=distance,chair_motion_verified=False,seating_ready_verified=False)
        return result

    def continuous_push(self,duration,cancelled=lambda:False,update=lambda state:None,idle_navigation=False):
        if type(duration) not in (int,float) or not math.isfinite(duration) or not 1<=duration<=15:
            raise ValueError('持续推行最长时长须为1至15秒')
        if not self.hold_ready():raise ValueError('原厂双肩双肘尚未抬起保持')
        self.refresh_hold_sample()
        self.velocity.context_guard=self.cached_hold_ready
        self.push_before=None;self.push_result=None;self.pushing=True
        self.push_arm_telemetry=[];last_arm_record=0.
        result={};before=None
        try:
            self.velocity.begin(cancelled,idle_navigation=idle_navigation);before=self.velocity.pose();self.push_before=before
            self.refresh_hold_sample()
            from deepseek_push_heading import PushHeading
            self.velocity.heading_hold=PushHeading(before)
            self.velocity.start_continuous(.25,duration);end=time.monotonic()+duration
            update({'phase':'running','continuous_push_active':True,'max_duration_sec':duration,'before':before})
            while time.monotonic()<end and not self.push_stop.is_set():
                if cancelled():raise InterruptedError('持续推行已取消')
                self.velocity.check();joints=self.refresh_hold_sample()
                if time.monotonic()-last_arm_record>=.1:
                    last_arm_record=time.monotonic()
                    self.push_arm_telemetry.append({'at':time.time(),'joints':joints})
                time.sleep(.02)
            result['stopped_by']='DS_stop_tool' if self.push_stop.is_set() else 'DS_selected_duration_expired'
        finally:
            try:result.update(self.velocity.stop_and_release())
            finally:self.velocity.context_guard=None;self.pushing=False
        after=self.velocity.pose()
        if before['frame_id']!=after['frame_id']:raise ValueError('持续推行前后里程计坐标系改变')
        result.update(phase='succeeded',continuous_push_active=False,holding_both_arms=self.holding,
            before=before,after=after,odometry_displacement_m=math.hypot(after['x']-before['x'],after['y']-before['y']),
            chair_motion_verified=False,seating_ready_verified=False)
        self.push_result=result
        return result

    def refresh_hold_sample(self):
        joints=self.joints();actual={n:j['position'] for n,j in joints.items()}
        goal=self.measured_hold_pose or self.posture['end']
        valid=self.holding and max(abs(actual[n]-goal[n]) for n in actual)<=.15
        self.hold_sample=(time.monotonic(),valid)
        if not valid:raise ValueError('推行中双臂保持姿态发生变化')
        return joints

    def cached_hold_ready(self):
        try:self.require_wbc()
        except ValueError:return False
        return bool(self.hold_sample and self.hold_sample[1] and time.monotonic()-self.hold_sample[0]<=.25)

    def status(self):
        result={'available':True,'holding_both_arms':self.holding,'factory_raise_motion':FACTORY_RAISE,
                'native_motion_pending':self.pending,
                'factory_lower_motion':FACTORY_RESET,'posture_source':self.posture['source']}
        result['continuous_push_active']=self.pushing
        result['pose_report']=self.last_pose_report
        if self.push_before is not None:
            try:
                pose=self.velocity.pose()
                if pose['frame_id']==self.push_before['frame_id']:
                    result['base_odometry_displacement_m']=math.hypot(pose['x']-self.push_before['x'],pose['y']-self.push_before['y'])
            except ValueError:pass
        if self.push_result is not None:result['last_continuous_push']=self.push_result
        try:result['actual']=self.arm.positions();result['hold_pose_verified']=self.hold_ready()
        except ValueError as error:result['feedback_error']=str(error);result['hold_pose_verified']=False
        return result
