"""Factory manual SLAM lifecycle and DS-selected frontier viewpoints."""
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import threading
import time
import uuid


class MappingNavigationProcess:
    def __init__(self):
        self.root=Path(__file__).resolve().parent/'.mapping';self.root.mkdir(exist_ok=True)
        self.file=self.root/'session.json'
    def read(self):
        return json.loads(self.file.read_text()) if self.file.exists() else {}
    def write(self,state):
        temporary=self.file.with_suffix('.tmp')
        temporary.write_text(json.dumps(state,ensure_ascii=False,indent=2),encoding='utf-8');temporary.replace(self.file)
    def alive(self):
        state=self.read();pid=state.get('navigation_pid')
        if not pid:return False
        try:
            command=Path('/proc',str(pid),'cmdline').read_bytes().decode().replace('\x00',' ')
            return str(self.root/'launch') in command or str(self.root/'start.sh') in command
        except OSError:return False
    @staticmethod
    def app_running(app):
        root=Path('/robot/software/map_manager/bin' if app=='map_manager' else '/robot/software/aimrt_slam/bin')
        binary='map_manager' if app=='map_manager' else 'aimrt_main'
        for entry in Path('/proc').iterdir():
            if not entry.name.isdecimal():continue
            try:
                command=(entry/'cmdline').read_bytes().split(b'\0')
                if command and Path(command[0].decode()).name==binary and (entry/'cwd').resolve()==root:return True
            except (OSError,UnicodeError):pass
        return False
    def start(self):
        self.stopped_original=False
        from deepseek_mapping_launch import prepare_mapping_launch
        launch=prepare_mapping_launch('/robot/software/algorithm/nav2_bringup/share/nav2_bringup/launch',self.root/'launch')
        for app in ('map_manager','slam'):
            if not self.app_running(app):subprocess.run(['yamo','em','start-app',app],check=True,capture_output=True,timeout=15)
        subprocess.run(['yamo','em','stop-app','navigation'],check=True,capture_output=True,timeout=15)
        self.stopped_original=True
        deadline=time.monotonic()+12
        while time.monotonic()<deadline:
            remaining=[]
            for entry in Path('/proc').iterdir():
                if not entry.name.isdecimal():continue
                try:
                    command=(entry/'cmdline').read_bytes().replace(b'\0',b' ').decode()
                    if 'ros2 launch nav2_bringup start_real_navigation.launch.py' in command:remaining.append(int(entry.name))
                except (OSError,UnicodeError):pass
            if not remaining:break
            for pid in remaining:
                try:os.kill(pid,signal.SIGINT)
                except ProcessLookupError:pass
            time.sleep(.3)
        else:raise ValueError('原静态导航尚未退出，未叠加启动建图导航')
        script=self.root/'start.sh'
        script.write_text('#!/bin/bash\nset -e\nsource /opt/ros/humble/setup.bash\nsource /robot/software/interface/setup.bash\nsource /robot/software/algorithm/setup.bash\nexec ros2 launch '+str(launch)+'\n')
        log=(self.root/'navigation.log').open('ab')
        try:p=subprocess.Popen(['bash',str(script)],cwd=str(Path(__file__).resolve().parent),stdin=subprocess.DEVNULL,stdout=log,stderr=log,start_new_session=True)
        finally:log.close()
        state={**self.read(),'navigation_pid':p.pid,'task_id':None,'map_name':None,'mode':'factory_manual_slam'};self.write(state)
        return state
    def restore(self):
        state=self.read()
        if self.alive():os.killpg(state['navigation_pid'],signal.SIGINT)
        # ROS launch first asks nodes to exit, then escalates after its own timers.
        deadline=time.monotonic()+25
        while self.alive() and time.monotonic()<deadline:time.sleep(.1)
        if self.alive():raise ValueError('建图导航进程尚未退出，未叠加启动静态导航')
        from deepseek_mapping_slam import FactorySlamOverlay
        FactorySlamOverlay(self).restore()
        subprocess.run(['yamo','em','start-app','navigation'],check=True,capture_output=True,timeout=20)
        self.write({})


class RosFactoryMapping:
    def __init__(self,node):
        from aimdk_msgs.srv import MapCommand
        from aimdk_msgs.msg import MapBuildState,SlamState
        from nav_msgs.msg import OccupancyGrid
        from rclpy.qos import QoSProfile,DurabilityPolicy,ReliabilityPolicy
        import rclpy
        from rclpy.executors import SingleThreadedExecutor
        self.node=node;self.kind=MapCommand;self.client=node.create_client(MapCommand,'/aimdk_5Fmsgs/srv/MapCommand')
        self.process=MappingNavigationProcess();self.state={};self.grid=None;self.grid_at=0.;self.candidates={};self.rejected=[]
        self.slam_state='';self.slam_at=0.
        self.state_node=rclpy.create_node('deeptouch_mapping_state')
        self.subscriptions=[self.state_node.create_subscription(MapBuildState,'/aima/map/build_state',self.on_state,10),
            self.state_node.create_subscription(OccupancyGrid,'/grid_map_origin',self.on_grid,
                QoSProfile(depth=1,reliability=ReliabilityPolicy.RELIABLE,durability=DurabilityPolicy.TRANSIENT_LOCAL)),
            self.state_node.create_subscription(SlamState,'/slam_state',self.on_slam,10)]
        self.state_executor=SingleThreadedExecutor();self.state_executor.add_node(self.state_node)
        self.state_thread=threading.Thread(target=self.state_executor.spin,daemon=True);self.state_thread.start()
    def close(self):
        self.state_executor.shutdown();self.state_thread.join();self.state_node.destroy_node()
    def on_slam(self,message):
        self.slam_state=message.state_msg;self.slam_at=time.monotonic()
    def on_state(self,message):
        self.latest_factory_task_id=message.task_id
        owned=self.process.read().get('task_id')
        if owned and message.task_id==owned:
            self.state={'task_id':message.task_id,'stage':message.stage,'state':message.state,'mapping_type':message.mapping_type}
    def on_grid(self,message):
        # This robot's Humble executor calls subscriptions with a single message.
        # Accept data only after static navigation is gone and SLAM is the sole source.
        publishers=self.node.get_publishers_info_by_topic('/grid_map_origin')
        if not publishers or any(p.node_name!='aimrt_vslam' for p in publishers):return
        i=message.info;q=i.origin.orientation
        if i.width<=0 or i.height<=0 or i.resolution<=0:return
        stamp=message.header.stamp.sec+message.header.stamp.nanosec*1e-9
        if stamp<self.process.read().get('map_epoch_sec',0):return
        self.grid={'frame_id':message.header.frame_id,'stamp_sec':stamp,
            'info':{'width':i.width,'height':i.height,'resolution':i.resolution,'origin':{'x':i.origin.position.x,'y':i.origin.position.y,
            'yaw':math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))}},'data':list(message.data)}
        self.grid_at=time.monotonic()
    def status(self):
        owned=self.process.read();live=self.process.alive()
        publishers=[p.node_name for p in self.node.get_publishers_info_by_topic('/grid_map_origin')]
        receipt=owned.get('accepted_start',{})
        confirmed_manual=(receipt.get('task_id')==owned.get('task_id') and receipt.get('requested_mapping_type')==1
            and receipt.get('code')==0 and receipt.get('status') in (0,1))
        reported_type=self.state.get('mapping_type')
        manual=reported_type==1 or (reported_type==0 and confirmed_manual)
        slam_age=time.monotonic()-getattr(self,'slam_at',0.)
        slam_live=getattr(self,'slam_state','')=='kMap:kMapping' and slam_age<5
        slam_inactive=(getattr(self,'slam_state','')=='kDefault' and slam_age<5 and bool(receipt)
            and time.time()-receipt.get('accepted_at',0)>15)
        ended=self.state.get('stage')==3 or self.state.get('state')==3 or slam_inactive
        checks={'session_running':bool(live and owned.get('task_id') and not ended),
            'owned_build_running':self.state.get('task_id')==owned.get('task_id') and getattr(self,'latest_factory_task_id',self.state.get('task_id'))==owned.get('task_id') and self.state.get('stage')==1 and self.state.get('state')==1,
            'manual_mode_confirmed':manual,'slam_heartbeat':slam_live,'map_received':self.grid is not None,
            'exclusive_slam_map_source':bool(publishers) and all(p=='aimrt_vslam' for p in publishers)}
        ready=all(checks.values());waiting=[k for k,v in checks.items() if not v]
        return {'mode':'factory_manual_slam','active':bool(live and owned.get('task_id') and not ended),'ready':bool(ready),
            'ended_by_factory':ended,'slam_inactive':slam_inactive,
            'message':('原厂已取消或终止建图；先cancel恢复原导航，确认机器人姿态和里程计后重新开始' if ended else '等待建图就绪：'+', '.join(waiting) if not ready else '原厂实时建图已就绪'),
            'checks':checks,'wait_reasons':waiting,'slam_state':getattr(self,'slam_state',''),
            'slam_age_sec':slam_age if getattr(self,'slam_at',0.) else None,
            'manual_mode_source':'factory_build_state' if reported_type==1 else 'accepted_manual_request_with_matching_task' if manual else None,
            'session':owned,'build_state':self.state,'map_publishers':publishers,
            'map':({k:v for k,v in self.grid.items() if k!='data'} if self.grid else None),
            'map_age_sec':time.monotonic()-self.grid_at if self.grid else None,
            'motion_sent':False,'static_navigation_replaced':live}
    def finish_cancelled_slam(self):
        # This firmware can report cancellation while leaving SLAM in kMap.
        # Only finish the session whose final state still matches our task.
        task_id=self.process.read().get('task_id')
        if not task_id or getattr(self,'latest_factory_task_id',self.state.get('task_id'))!=task_id:
            raise ValueError('原厂当前会话归属已变化，未取消SLAM')
        import rclpy
        from aimdk_msgs.srv import CancelMapping
        client=self.node.create_client(CancelMapping,'/slam/mapping/cancel')
        try:
            if not client.wait_for_service(timeout_sec=6):raise ValueError('原厂SLAM退出服务未就绪')
            request=CancelMapping.Request();request.header.header.stamp=self.node.get_clock().now().to_msg()
            future=client.call_async(request);rclpy.spin_until_future_complete(self.node,future,timeout_sec=10)
            if not future.done() or future.result().rlt_code!=1:raise ValueError('原厂SLAM尚未确认退出建图，未恢复静态定位')
        finally:self.node.destroy_client(client)
    def command(self,action,map_name=''):
        if action=='status':return self.status()
        if action not in ('start','save','cancel'):raise ValueError('未知建图操作')
        if not isinstance(map_name,str) or len(map_name)>80 or '/' in map_name or '\\' in map_name:raise ValueError('地图名称无效')
        owned=self.process.read()
        reuse_navigation=False
        if action=='start' and self.process.alive():
            current=self.status()
            if not current['slam_inactive']:return current
            reuse_navigation=True
        if action!='start' and (not owned.get('task_id') or not self.process.alive()):raise ValueError('没有本代理拥有的运行中建图任务，不操作其他建图会话')
        if action=='cancel' and self.status()['slam_inactive']:
            self.process.restore()
            return {**self.status(),'command':'cancel','target_anchors_reset_required':True,
                'message':'原厂SLAM已退出本次建图，已恢复原导航'}
        if action=='cancel' and (self.state.get('stage')==3 or self.state.get('state')==3):
            self.finish_cancelled_slam()
            self.process.restore()
            return {**self.status(),'command':'cancel','target_anchors_reset_required':True,
                    'message':'原厂已结束本次建图，已恢复原静态导航；未重复取消其他会话'}
        import rclpy
        request=self.kind.Request();request.header.header.stamp=self.node.get_clock().now().to_msg()
        request.command={'start':request.COMMAND_START,'save':request.COMMAND_SAVE,'cancel':request.COMMAND_CANCEL}[action]
        request.mapping_type=request.MAPPING_TYPE_MANUAL
        request.task_id=uuid.uuid4().hex if action=='start' else owned['task_id']
        request.map_name=map_name or owned.get('map_name') or 'deeptouch_'+time.strftime('%Y%m%d_%H%M%S')
        submitted=False;started=False
        try:
            if action=='start':
                from deepseek_mapping_slam import FactorySlamOverlay
                self.process.changed_slam=False
                FactorySlamOverlay(self.process).start()
                owned=self.process.read() if reuse_navigation else self.process.start();started=True
                owned.pop('accepted_start',None)
                owned.update(task_id=request.task_id,map_name=request.map_name,map_epoch_sec=time.time())
                self.process.write(owned)
                subscriber=getattr(self,'state_node',self.node)
                subscriber.destroy_subscription(self.subscriptions[1])
                from nav_msgs.msg import OccupancyGrid
                from rclpy.qos import QoSProfile,DurabilityPolicy,ReliabilityPolicy
                self.subscriptions[1]=subscriber.create_subscription(OccupancyGrid,'/grid_map_origin',self.on_grid,
                    QoSProfile(depth=1,reliability=ReliabilityPolicy.RELIABLE,durability=DurabilityPolicy.TRANSIENT_LOCAL))
                self.grid=None;self.grid_at=0.;self.state={};self.candidates={};self.rejected=[];self.slam_state='';self.slam_at=0.
            if not self.client.wait_for_service(timeout_sec=6):raise ValueError('原厂地图管理命令服务未就绪')
            future=self.client.call_async(request);submitted=True
            rclpy.spin_until_future_complete(self.node,future,timeout_sec=10)
            if not future.done():raise TimeoutError('原厂建图命令回执超时，不重复提交')
            response=future.result()
            receipt={'code':response.header.header.code,'status':response.header.status.value,'message':response.header.message,
                     'task_id':response.task_id,'map_name':response.map_name,'save_time':response.save_time}
            if receipt['code']!=0 or receipt['status'] not in (0,1):raise ValueError('原厂建图命令未接受：'+receipt['message'])
            owned.update(task_id=response.task_id or request.task_id,map_name=response.map_name or request.map_name)
            if action=='start':owned['accepted_start']={**receipt,'task_id':owned['task_id'],'requested_mapping_type':request.mapping_type,'accepted_at':time.time()}
            self.process.write(owned)
            if hasattr(self.node,'native_navigation'):
                self.node.native_navigation.close();del self.node.native_navigation
            if action=='cancel':self.process.restore()
            return {**self.status(),'command':action,'command_receipt':receipt,'target_anchors_reset_required':True,
                    'message':'原厂已接收建图命令，地图就绪以后才能选择探索目标'}
        except Exception:
            if action=='start':
                try:
                    if submitted:
                        # Only cancel the exact task created by this start attempt.
                        cancel=self.kind.Request();cancel.header.header.stamp=self.node.get_clock().now().to_msg()
                        cancel.command=cancel.COMMAND_CANCEL;cancel.mapping_type=cancel.MAPPING_TYPE_MANUAL
                        cancel.task_id=request.task_id;cancel.map_name=request.map_name
                        pending=self.client.call_async(cancel)
                        rclpy.spin_until_future_complete(self.node,pending,timeout_sec=10)
                finally:
                    if started or getattr(self.process,'stopped_original',False) or getattr(self.process,'changed_slam',False):self.process.restore()
            raise
    def frontiers(self,pose):
        from deepseek_frontiers import frontier_viewpoints
        status=self.status()
        if not status['ready']:
            self.candidates={}
            return {**status,'frontiers':[],'waiting':True}
        result=frontier_viewpoints(self.grid,pose)
        result['frontiers']=[v for v in result['frontiers'] if not any(math.hypot(v['x']-p[0],v['y']-p[1])<.5 for p in self.rejected)]
        self.candidates={v['id']:v for v in result['frontiers']}
        return {**status,**result}
    def observe_frontiers(self,pose_reader):
        if not self.status()['ready']:return self.frontiers(None)
        try:
            pose=pose_reader()
            if pose.get('frame_id')!=self.grid['frame_id'] or not 0<=pose.get('pose_age_sec',float('inf'))<=1:
                raise ValueError('地图定位坐标系尚未连通或位姿尚未更新')
        except Exception as error:
            from deepseek_task_journal import failure_reason
            self.candidates={}
            return {**self.status(),'ready':False,'frontiers':[],'waiting':True,'motion_sent':False,
                'wait_reasons':['localization_or_navigation_not_ready'],'error_type':type(error).__name__,
                'detail':failure_reason(error),'message':'等待原厂定位与导航启动完成：'+failure_reason(error)}
        return {**self.frontiers(pose),'robot_pose':pose,'waiting':False}
    def target(self,identifier,pose):
        old=self.candidates.get(identifier)
        self.frontiers(pose)
        target=self.candidates.get(identifier)
        if target is None and old and self.candidates:
            nearest=min(self.candidates.values(),key=lambda p:math.hypot(p['x']-old['x'],p['y']-old['y']))
            if math.hypot(nearest['x']-old['x'],nearest['y']-old['y'])<=.5:target=nearest
        if target is None:raise ValueError('探索视点已变化或不可达，请重新读取边界候选点')
        return dict(target)
