"""Factory velocity/input-source adapter inside the existing ROS session.

SDK sections 2.1.1.3/4. Does not switch modes, plan gait, or drive HAL joints.
Construction only creates publishers/subscribers; no registration or commands.
"""
import math
import threading
import time
import uuid


class FactoryVelocitySession:
    def __init__(self,node,arm):
        from aimdk_msgs.msg import McLocomotionVelocity
        from aimdk_msgs.srv import SetMcInputSource,GetCurrentInputSource
        from nav_msgs.msg import Odometry
        from rclpy.qos import qos_profile_sensor_data
        self.node,self.arm=node,arm
        self.source='deeptouch_upper_'+uuid.uuid4().hex[:12]
        self.publisher=node.create_publisher(McLocomotionVelocity,'/aima/mc/locomotion/velocity',10)
        self.writer=node.create_client(SetMcInputSource,'/aimdk_5Fmsgs/srv/SetMcInputSource')
        self.reader=node.create_client(GetCurrentInputSource,'/aimdk_5Fmsgs/srv/GetCurrentInputSource')
        self.odometry_subscription=node.create_subscription(Odometry,'/odom',self.receive_odometry,qos_profile_sensor_data)
        self.owner_timer=node.create_timer(.1,self.read_owner)
        self.owner=None;self.pending=None;self.odometry=None
        self.lock=threading.Lock();self.enabled=False;self.registered=False
        self.forward=0.;self.deadline=0.;self.acquiring_until=0.;self.error=None;self.stream=None;self.sequence=0
        self.nonzero_frames=0;self.zero_frames=0;self.maximum_gap_sec=0.;self.last_publish=None
        self.context_guard=None
        self.idle_navigation_confirmed=False;self.owner_priority=None
        self.heading_hold=None;self.telemetry=[];self.last_telemetry=0.

    def receive_odometry(self,message):
        p=message.pose.pose.position;q=message.pose.pose.orientation
        stamp=message.header.stamp.sec+message.header.stamp.nanosec*1e-9
        self.odometry={'x':p.x,'y':p.y,'yaw':math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z)),
                       'frame_id':message.header.frame_id,'stamp_sec':stamp,'received':time.monotonic()}

    def pose(self):
        value=dict(self.odometry or {})
        if not value or time.monotonic()-value['received']>.5 or abs(time.time()-value['stamp_sec'])>.5:
            raise ValueError('当前里程计未更新，未开始联动短步')
        if not value['frame_id'] or not all(math.isfinite(value[k]) for k in ('x','y','yaw')):
            raise ValueError('里程计坐标无效')
        return {k:v for k,v in value.items() if k!='received'}

    def read_owner(self):
        if not self.registered or not self.reader.service_is_ready():return
        if self.pending is not None and not self.pending.done():return
        from aimdk_msgs.srv import GetCurrentInputSource
        request=GetCurrentInputSource.Request();request.request.header.stamp=self.node.get_clock().now().to_msg()
        self.pending=self.reader.call_async(request)
        def done(future):
            try:
                value=future.result()
                if value and value.response.header.code==0:
                    self.owner=(value.input_source.name,time.monotonic())
                    self.owner_priority=getattr(value.input_source,'priority',None)
            except Exception as error:self.error=str(error)
        self.pending.add_done_callback(done)

    def call_input(self,action):
        from aimdk_msgs.srv import SetMcInputSource
        if not self.writer.service_is_ready():raise ValueError('原厂输入源服务未就绪')
        request=SetMcInputSource.Request();request.request.header.stamp=self.node.get_clock().now().to_msg()
        request.action.value=action;request.input_source.name=self.source
        if action==1001:request.input_source.priority=80;request.input_source.timeout=1000
        future=self.writer.call_async(request);end=time.monotonic()+3
        while not future.done() and time.monotonic()<end:time.sleep(.01)
        if not future.done():raise TimeoutError('原厂输入源响应未确认，不重复请求')
        result=future.result()
        if result is None or result.response.header.code!=0:raise ValueError('原厂输入源操作未确认')

    def healthy(self):
        now=time.monotonic();mode=self.arm.mode
        owner_ok=bool(self.owner and now-self.owner[1]<.5 and
                      (self.owner[0]==self.source or (self.can_acquire_from(self.owner[0]) and now<getattr(self,'acquiring_until',0.))))
        context=getattr(self,'context_guard',None)
        arm_ok=(context() if context is not None else bool(mode and mode[:2]==(1014,100) and now-mode[2]<.5
                 and self.arm.target is not None and not self.arm.error))
        return bool(arm_ok and owner_ok)

    def can_acquire_from(self,name):
        return name=='' or (name=='pnc' and getattr(self,'idle_navigation_confirmed',False)
                            and getattr(self,'owner_priority',None)==80)

    def publish(self):
        from aimdk_msgs.msg import McLocomotionVelocity
        with self.lock:
            if not self.enabled:return
            requested=self.forward if time.monotonic()<self.deadline else 0.
        forward=requested if self.healthy() else 0.
        if requested and not forward:self.error='上肢模式、持位或输入源改变，速度已置零'
        angular=0.
        heading=getattr(self,'heading_hold',None)
        if forward and heading is not None:
            try:angular=heading.update(self.pose())
            except ValueError as error:self.error=str(error);forward=0.;angular=0.
        message=McLocomotionVelocity();message.header.stamp=self.node.get_clock().now().to_msg()
        message.header.sequence=self.sequence;self.sequence=(self.sequence+1)&0xffffffff
        message.source=self.source;message.forward_velocity=forward
        message.lateral_velocity=0.;message.angular_velocity=angular
        message.pitch_velocity=0.;message.level=0.
        self.publisher.publish(message)
        now=time.monotonic()
        if now-getattr(self,'last_telemetry',0.)>=.05:
            self.last_telemetry=now
            if not hasattr(self,'telemetry'):self.telemetry=[]
            self.telemetry.append({'at':time.time(),'forward_command_mps':forward,'angular_command_rad_s':angular,
                'odometry':{k:v for k,v in (getattr(self,'odometry',None) or {}).items() if k!='received'},
                'owner':self.owner[0] if self.owner else None,'heading':heading.receipt() if heading else None})
            del self.telemetry[:-1000]
        if self.last_publish is not None:self.maximum_gap_sec=max(self.maximum_gap_sec,now-self.last_publish)
        self.last_publish=now
        if forward:self.nonzero_frames+=1
        else:self.zero_frames+=1

    def begin(self,cancelled=lambda:False,idle_navigation=False):
        from deepseek_command_stream import CommandStream
        if self.registered:raise ValueError('联动输入源尚未释放')
        self.pose()
        if not self.publisher.get_subscription_count():raise ValueError('原厂速度订阅未就绪')
        self.error=None;self.owner=None;self.forward=0.;self.deadline=0.
        self.idle_navigation_confirmed=idle_navigation is True
        self.nonzero_frames=0;self.zero_frames=0;self.last_publish=None;self.maximum_gap_sec=0.
        self.telemetry=[];self.last_telemetry=0.;self.heading_hold=None
        # An uncertain ADD still needs one DELETE attempt during cleanup.
        self.registered=True
        self.call_input(1001)
        self.enabled=True
        self.stream=CommandStream(self.publish,lambda e:setattr(self,'error',str(e)),period=.02)
        self.stream.start();end=time.monotonic()+2
        while time.monotonic()<end:
            if cancelled():raise InterruptedError('联动已取消')
            if self.owner and time.monotonic()-self.owner[1]<.5:
                # Official example acquires by sending nonzero velocity, then
                # queries ownership. Empty owner is not an ownership failure.
                if self.owner[0]==self.source or self.can_acquire_from(self.owner[0]):return
                raise ValueError('原厂当前由其他输入源控制，未发送非零速度')
            if self.error:raise ValueError(self.error)
            time.sleep(.01)
        raise ValueError('原厂输入源查询未更新，未发送非零速度')

    def start_step(self,speed,duration):
        if type(speed) not in (int,float) or not .2<speed<=.3 or type(duration) not in (int,float) or not .2<=duration<=.5:
            raise ValueError('空载联动限前进0.2–0.3m/s、0.2–0.5秒')
        self.start_motion(speed,duration)

    def start_continuous(self,speed,duration):
        if type(speed) not in (int,float) or not .2<speed<=.3 or type(duration) not in (int,float) or not 1<=duration<=15:
            raise ValueError('持续持臂前进限0.2–0.3m/s、最长1至15秒；由DS提前停止')
        self.start_motion(speed,duration)

    def start_motion(self,speed,duration):
        now=time.monotonic()
        if not self.owner or now-self.owner[1]>=.5 or not (self.owner[0]==self.source or self.can_acquire_from(self.owner[0])):raise ValueError('原厂输入源不可用')
        self.acquiring_until=now+.2
        if not self.healthy() or self.error:self.acquiring_until=0.;raise ValueError('原厂联动状态未就绪')
        with self.lock:self.forward=speed;self.deadline=now+duration

    def check(self):
        if self.error:raise ValueError(self.error)
        if not self.healthy():raise ValueError('联动模式或输入源已改变')

    def stop_and_release(self):
        if not self.registered:return self.receipt()
        with self.lock:self.forward=0.;self.deadline=0.
        start=self.zero_frames;end=time.monotonic()+1;zero_error=None
        try:
            while self.enabled and self.zero_frames-start<10 and time.monotonic()<end:
                if self.stream and self.stream.stop_event.is_set():break
                time.sleep(.01)
            if self.enabled and self.zero_frames-start<10:zero_error='零速度帧发送未确认'
            self.call_input(1003);self.registered=False
        finally:
            self.enabled=False
            if self.stream:self.stream.close();self.stream=None
        if zero_error:raise ValueError(zero_error)
        return self.receipt()

    def receipt(self):
        return {'source':self.source,'nonzero_frames':self.nonzero_frames,'zero_frames':self.zero_frames,
                'observed_owner':self.owner[0] if self.owner else None,
                'maximum_gap_sec':self.maximum_gap_sec,'input_source_released':not self.registered,
                'error':self.error,'physical_motion_verified':False,
                'heading_hold':self.heading_hold.receipt() if getattr(self,'heading_hold',None) else None,
                'telemetry_samples':len(getattr(self,'telemetry',[]))}

    def close(self):
        # Normal active cancellation is handled while the ROS executor runs.
        # Teardown never leaves a scheduled nonzero command in this object.
        with self.lock:self.forward=0.;self.deadline=0.
        if self.enabled:
            try:self.publish()
            finally:self.enabled=False
        if self.stream:self.stream.close();self.stream=None
