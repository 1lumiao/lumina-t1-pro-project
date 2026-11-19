"""Human-driven factory MANUAL mapping. No Nav2 replacement or motion publisher.

Firmware contracts: artifacts/deployment-20261102/manual-mapping-preparation-contract.txt
and MAPPING_EXPLORATION.md. Public SDK does not include these firmware services.
"""
import argparse
import copy
import json
import math
from pathlib import Path
import re
import struct
import threading
import time
import urllib.request
import uuid
import zlib
from http.server import BaseHTTPRequestHandler,ThreadingHTTPServer

VERSION='2026.11.02-manual-map-3'
PNG=b'\x89PNG\r\n\x1a\n'
TERMINAL=('idle','saved','cancelled','ended','failed')


def grid_png(grid):
    width,height=grid['width'],grid['height'];cells=grid['data']
    stride=max(1,(max(width,height)+1023)//1024)
    xs=range(0,width,stride);ys=range(height-1,-1,-stride)
    raw=b''.join(b'\0'+bytes(160 if cells[y*width+x]<0 else
        round(255*(1-min(100,cells[y*width+x])/100)) for x in xs) for y in ys)
    def chunk(kind,data):return struct.pack('!I',len(data))+kind+data+struct.pack('!I',zlib.crc32(kind+data)&0xffffffff)
    return PNG+chunk(b'IHDR',struct.pack('!2I5B',len(xs),len(ys),8,0,0,0,0))+chunk(b'IDAT',zlib.compress(raw))+chunk(b'IEND',b'')


class ManualMapping:
    def __init__(self,backend,root):
        self.backend=backend;self.root=Path(root);self.root.mkdir(parents=True,exist_ok=True)
        self.file=self.root/'session.json';self.lock=threading.RLock()
        self.session=json.loads(self.file.read_text(encoding='utf-8')) if self.file.exists() else {'phase':'idle'}

    def write(self):
        temporary=self.file.with_suffix('.tmp')
        temporary.write_text(json.dumps(self.session,ensure_ascii=False,indent=2),encoding='utf-8');temporary.replace(self.file)

    def snapshot(self):
        with self.lock:
            observed=self.backend.observations();owned=self.session.get('task_id');state=observed.get('build',{})
            if owned and state.get('task_id')==owned:
                phase=self.session['phase'];stage=state.get('stage');value=state.get('state')
                if stage==1 and value==1 and phase in ('start_requested','start_unknown','building'):
                    self.session['phase']='building'
                elif stage==2 and value==2 and phase in ('save_requested','save_unknown'):
                    self.session['factory_save_success']=True
                elif stage==3 or value==3:
                    if phase not in ('saved','cancelled'):
                        self.session['phase']='cancelled' if phase=='cancel_requested' and value==2 else 'ended'
                        self.session['message']='原厂建图已结束；检查App连接、姿态及原厂日志'
            slam=observed.get('slam',{})
            if (owned and self.session.get('phase') in ('start_requested','building')
                and self.session.get('accepted_start') and self.backend.now()-self.session.get('epoch_sec',0)>15
                and slam.get('state')=='kDefault' and 0<=time.time()-slam.get('received_at',0)<5):
                self.session.update(phase='ended',message='原厂SLAM已退出建图；检查App是否持续连接，不自动重启建图')
            grid=self.current_grid(observed)
            saved=self.saved_preview()
            active=self.session.get('phase') not in TERMINAL
            if owned:self.write()
            return {'version':VERSION,'session':copy.deepcopy(self.session),'active':active,
                'factory_state':state,'slam_state':observed.get('slam'),
                'odom_age_sec':observed.get('odom_age_sec'),'services':observed.get('services',{}),
                'map':({k:v for k,v in grid.items() if k!='data'} if grid else None),
                'map_preview_available':grid is not None or saved is not None,
                'saved_map':saved[0] if saved else None,'motion_commands_sent':False,
                'navigation_map_selected':False,'automatic_exploration':False,
                'app_connection_required':True,'note':'原厂App需持续连接；移动由你通过App遥控，本页面不控制行走'}

    def current_grid(self,observed=None):
        observed=observed or self.backend.observations();grid=observed.get('grid')
        if not self.session.get('task_id') or not grid or grid['stamp_sec']<self.session.get('epoch_sec',float('inf')):return None
        return grid

    def preview(self):
        with self.lock:
            grid=self.current_grid()
            if grid:return grid_png(grid)
            saved=self.saved_preview()
            return saved[1] if saved else None

    def saved_preview(self):
        task=self.session.get('task_id','')
        if not self.session.get('saved_verified') or not re.fullmatch('[0-9a-f]{32}',task):return None
        folder=self.root/'saved'/task
        try:
            metadata=json.loads((folder/'metadata.json').read_text(encoding='utf-8'));png=(folder/'factory-map.png').read_bytes()
        except FileNotFoundError:return None
        if not png.startswith(PNG):return None
        return {**metadata.get('map_info',{}),'map_id':metadata['map_id'],'map_name':metadata['map_name'],
                'source':'verified_factory_saved_map','live_mapping_preview':False},png

    def command(self,action,name=''):
        with self.lock:
            state=self.snapshot();phase=self.session.get('phase')
            if action=='start':
                if state['active']:raise ValueError('已有本页面建图会话，先保存或结束，不重复开始')
                status=self.backend.robot_status()
                if status.get('charging') is not False:raise ValueError('请先充好电并拔掉充电线，本次未开始建图')
                if status.get('motion_name') in ('PASSIVE_DEFAULT','QUADRUPED_GET_DOWN_DEFAULT'):
                    raise ValueError('请用原厂App让机器人站立，本次不自动起身')
                if status.get('task_phase') not in ('idle','finished','failed','cancelled','stopped','preview'):
                    raise ValueError('先结束DS任务，再开始手动建图')
                if status.get('ds_voice_enabled') is not False:raise ValueError('请先关闭DS语音监听，保留原厂App遥控')
                if status.get('ds_motion_enabled') is True:self.backend.disable_task_tools()
                age=state.get('odom_age_sec')
                if age is None or not 0<=age<=2:raise ValueError('尚未收到新里程计，请站立后重试；未启动建图')
                foreign=state['factory_state']
                if foreign.get('stage')==1 and foreign.get('state')==1:
                    raise ValueError('原厂有其他建图会话，请先在原厂App确认，未接管')
                if not isinstance(name,str) or len(name)>40 or re.search(r'[/\\\x00-\x1f]',name):raise ValueError('地图名称无效')
                self.backend.ensure_modules()
                baseline=self.backend.maps()
                map_name=(name.strip() or '小屋')+'_'+time.strftime('%Y%m%d_%H%M%S')+'_'+uuid.uuid4().hex[:4]
                self.session={'phase':'start_requested','task_id':uuid.uuid4().hex,'map_name':map_name,
                    'epoch_sec':self.backend.now(),'baseline_map_ids':[m['map_id'] for m in baseline],
                    'created_at':time.time(),'mapping_type':1,'saved_verified':False}
            elif action=='save':
                if phase not in ('building','save_requested','save_unknown'):raise ValueError('本页面没有正在建图的会话')
                build=state['factory_state']
                if build.get('task_id')!=self.session['task_id']:raise ValueError('建图归属已变化，不保存其他会话')
                if self.current_grid() is None:raise ValueError('尚未收到本次新地图，不能将旧静态图保存为新建图')
                if phase in ('save_requested','save_unknown'):
                    return self.verify_saved()
                self.session['phase']='save_requested'
            elif action=='cancel':
                if not state['active']:return state
                build=state['factory_state']
                if build.get('task_id')!=self.session['task_id']:raise ValueError('当前原厂会话归属尚未确认，不取消其他任务')
                self.session['phase']='cancel_requested'
            elif action=='verify':return self.verify_saved()
            else:raise ValueError('只支持start、save、verify、cancel')
            self.write()
            try:
                receipt=self.backend.command(action,self.session['task_id'],self.session['map_name'])
            except Exception:
                self.session['phase']=action+'_unknown';self.session['message']='命令回执未确认，不自动重发；请查看原厂状态'
                self.write();raise
            self.session[action+'_receipt']=receipt
            if receipt.get('code')!=0 or receipt.get('status') not in (0,1):
                self.session['phase']='failed';self.write();raise ValueError('原厂拒绝建图命令：'+receipt.get('message',''))
            if receipt.get('task_id') and receipt['task_id']!=self.session['task_id']:
                self.session['phase']='failed';self.write();raise ValueError('原厂回执任务编号不一致，未接管')
            self.session['accepted_'+action]=True;self.write()
            return self.snapshot()

    def verify_saved(self):
        if not self.session.get('accepted_save') and self.session.get('phase')!='save_unknown':
            raise ValueError('本页面尚未请求保存地图')
        maps=self.backend.maps();self.session['last_map_list']=maps
        candidates=[m for m in maps if m['map_name']==self.session['map_name'] and m['map_id'] not in self.session['baseline_map_ids']]
        if not candidates:
            self.session['message']='保存命令已发出，原厂地图列表尚未出现本次新地图';self.write();return self.snapshot()
        metadata,png=self.backend.map_data(candidates[-1]['map_id'])
        if metadata.get('map_id')!=candidates[-1]['map_id'] or metadata.get('map_name')!=self.session['map_name'] or not png.startswith(PNG):
            raise ValueError('原厂新地图数据尚未通过编号、名称和PNG复核')
        folder=self.root/'saved'/self.session['task_id'];folder.mkdir(parents=True,exist_ok=True)
        (folder/'factory-map.png').write_bytes(png)
        (folder/'metadata.json').write_text(json.dumps(metadata,ensure_ascii=False,indent=2),encoding='utf-8')
        grid=self.current_grid()
        if grid:(folder/'observed-grid.json').write_text(json.dumps(grid,ensure_ascii=False),encoding='utf-8')
        self.session.update(phase='saved',saved_verified=True,map_id=metadata['map_id'],backup_directory=str(folder),
            message='原厂列表与新地图PNG已核对并备份；尚未切换导航地图或验证重新定位')
        self.write();return self.snapshot()


class RosMappingBackend:
    def __init__(self):
        import rclpy
        from rclpy.executors import SingleThreadedExecutor
        from rclpy.qos import QoSProfile,DurabilityPolicy,ReliabilityPolicy,qos_profile_sensor_data
        from aimdk_msgs.msg import MapBuildState,SlamState,NaviState
        from aimdk_msgs.srv import MapCommand,GetMapList,GetMapData,GetCurrentMap,LoadNaviMap,MMStartLocalization,SetNaviTask
        from nav_msgs.msg import OccupancyGrid,Odometry
        rclpy.init();self.node=rclpy.create_node('deeptouch_human_manual_mapping');self.lock=threading.Lock()
        self.build={};self.slam={};self.grid=None;self.odom_at=None
        self.navigation=None;self.nav_maps={};self.loc_pose=None;self.loaded_map_id=None
        self.types={'command':MapCommand,'maps':GetMapList,'data':GetMapData,'current':GetCurrentMap,
            'load':LoadNaviMap,'localize':MMStartLocalization,'nav':SetNaviTask}
        self.clients={k:self.node.create_client(kind,'/aimdk_5Fmsgs/srv/'+kind.__name__) for k,kind in self.types.items()}
        self.node.destroy_client(self.clients['load']);self.node.destroy_client(self.clients['nav'])
        self.clients['load']=self.node.create_client(LoadNaviMap,'/navi/loadmap')
        self.clients['nav']=self.node.create_client(SetNaviTask,'/navi/command')
        self.subscriptions=[self.node.create_subscription(MapBuildState,'/aima/map/build_state',self.on_build,10),
            self.node.create_subscription(SlamState,'/slam_state',self.on_slam,10),
            self.node.create_subscription(Odometry,'/odom',self.on_odom,qos_profile_sensor_data),
            self.node.create_subscription(Odometry,'/loc_pose',self.on_loc,qos_profile_sensor_data),
            self.node.create_subscription(NaviState,'/aima/algo/navi/state',self.on_navigation,qos_profile_sensor_data),
            self.node.create_subscription(OccupancyGrid,'/grid_map',self.on_grid,
                QoSProfile(depth=1,reliability=ReliabilityPolicy.RELIABLE,durability=DurabilityPolicy.TRANSIENT_LOCAL))]
        for topic in ('/grid_map_origin','/global_costmap/costmap'):
            self.subscriptions.append(self.node.create_subscription(OccupancyGrid,topic,lambda msg,t=topic:self.on_navigation_map(t,msg),
                QoSProfile(depth=1,reliability=ReliabilityPolicy.RELIABLE,durability=DurabilityPolicy.TRANSIENT_LOCAL)))
        from tf2_ros import Buffer,TransformListener
        self.tf_buffer=Buffer();self.tf_listener=TransformListener(self.tf_buffer,self.node)
        self.executor=SingleThreadedExecutor();self.executor.add_node(self.node)
        self.thread=threading.Thread(target=self.executor.spin,daemon=True);self.thread.start()

    def now(self):return self.node.get_clock().now().nanoseconds/1e9

    def on_build(self,msg):
        with self.lock:self.build={k:getattr(msg,k) for k in ('task_id','stage','state','mapping_type')}

    def on_slam(self,msg):
        with self.lock:self.slam={'state':msg.state_msg,'received_at':time.time()}

    def on_odom(self,msg):
        stamp=msg.header.stamp.sec+msg.header.stamp.nanosec/1e9
        with self.lock:self.odom_at=stamp

    def on_loc(self,msg):
        with self.lock:self.loc_pose={'stamp_sec':msg.header.stamp.sec+msg.header.stamp.nanosec/1e9,
            'frame_id':msg.header.frame_id,'x':msg.pose.pose.position.x,'y':msg.pose.pose.position.y,'z':msg.pose.pose.position.z}

    def on_navigation(self,msg):
        with self.lock:self.navigation={'state':int(msg.state),'description':msg.description}

    def on_navigation_map(self,topic,msg):
        i=msg.info
        q=i.origin.orientation;yaw=math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
        with self.lock:self.nav_maps[topic]={'width':i.width,'height':i.height,'resolution':i.resolution,
            'origin':{'x':i.origin.position.x,'y':i.origin.position.y,'yaw':yaw},'frame_id':msg.header.frame_id,
            'data':list(msg.data),'stamp_sec':msg.header.stamp.sec+msg.header.stamp.nanosec/1e9}

    def on_grid(self,msg):
        sources=self.node.get_publishers_info_by_topic('/grid_map')
        if not sources or any(p.node_name!='aimrt_vslam' for p in sources):return
        info=msg.info;cells=list(msg.data)
        if not info.width or not info.height or len(cells)!=info.width*info.height:return
        grid={'width':info.width,'height':info.height,'resolution':info.resolution,
            'frame_id':msg.header.frame_id,'stamp_sec':msg.header.stamp.sec+msg.header.stamp.nanosec/1e9,
            'origin':{'x':info.origin.position.x,'y':info.origin.position.y,
                'orientation':{k:getattr(info.origin.orientation,k) for k in ('x','y','z','w')}},
            'known_cells':sum(v>=0 for v in cells),'free_cells':cells.count(0),'data':cells,
            'source':'factory_aimrt_vslam_/grid_map'}
        with self.lock:self.grid=grid

    def observations(self):
        with self.lock:
            return {'build':dict(self.build),'slam':dict(self.slam),'grid':copy.deepcopy(self.grid),
                'odom_age_sec':self.now()-self.odom_at if self.odom_at is not None else None,
                'services':{k:v.service_is_ready() for k,v in self.clients.items()}}

    def robot_status(self):
        def get(path):
            with urllib.request.urlopen('http://127.0.0.1:18766'+path,timeout=3) as response:return json.load(response)
        metrics=get('/api/telemetry')['metrics'];config=get('/api/config');task=get('/api/task/status')['task']
        battery=metrics.get('battery',{});motion=metrics.get('motion',{})
        if not battery.get('available') or battery.get('stale') or not motion.get('available') or motion.get('stale'):
            raise ValueError('电量/身体模式反馈未更新，请等待实时指标')
        return {'charging':battery['value']['charging'],'motion_name':motion['value']['name'],
            'ds_motion_enabled':config['motion_enabled'],'ds_voice_enabled':config['voice_enabled'],'task_phase':task['phase']}

    def ensure_modules(self):
        import subprocess
        # Original EM applications, unchanged configuration. Only on explicit Start.
        from deepseek_factory_mapping import MappingNavigationProcess
        for app in ('slam','map_manager'):
            if not MappingNavigationProcess.app_running(app):
                subprocess.run(['yamo','em','start-app',app],check=True,capture_output=True,timeout=15)
        if not self.clients['maps'].wait_for_service(timeout_sec=8):raise ValueError('原厂地图管理服务仍未就绪')

    def request(self,key,request):
        client=self.clients[key]
        if not client.wait_for_service(timeout_sec=3):raise ValueError('厂家服务未就绪：'+key)
        request.header.header.stamp=self.node.get_clock().now().to_msg()
        future=client.call_async(request);finished=threading.Event();future.add_done_callback(lambda f:finished.set())
        if not finished.wait(10):raise TimeoutError('厂家命令回执超时，不自动重发')
        return future.result()

    @staticmethod
    def check_response(response):
        header=response.header
        if header.header.code!=0 or header.status.value not in (0,1):raise ValueError('厂家服务拒绝：'+header.message)

    def command(self,action,task_id,name):
        request=self.types['command'].Request();request.command={'start':request.COMMAND_START,'save':request.COMMAND_SAVE,'cancel':request.COMMAND_CANCEL}[action]
        request.mapping_type=request.MAPPING_TYPE_MANUAL;request.task_id=task_id;request.map_name=name
        response=self.request('command',request)
        return {'code':response.header.header.code,'status':response.header.status.value,'message':response.header.message,
            'task_id':response.task_id,'map_name':response.map_name,'save_time':response.save_time}

    def maps(self):
        response=self.request('maps',self.types['maps'].Request());self.check_response(response)
        return [{k:getattr(m,k) for k in ('map_id','map_name','create_utc_time')} for m in response.map_meta_infos]

    def map_data(self,map_id):
        request=self.types['data'].Request();request.map_id=map_id
        response=self.request('data',request);self.check_response(response)
        meta={k:getattr(response.map_meta_info,k) for k in ('map_id','map_name','create_utc_time')}
        def fields(message):
            if hasattr(message,'get_fields_and_field_types'):
                return {k:fields(getattr(message,k)) for k in message.get_fields_and_field_types()}
            return message
        meta['map_info']=fields(response.map_info)
        return meta,bytes(response.png_data)

    def resolve_map(self,map_id):
        if not re.fullmatch(r'[A-Za-z0-9_-]{1,80}',map_id):raise ValueError('原厂地图ID格式无效')
        base=Path('/robot/data/keyinfo/MapManagerModule');root=base/map_id
        metadata=json.loads((root/'metadata.json').read_text(encoding='utf-8'))
        if metadata['map_id']!=map_id or Path(metadata['map_path']).resolve()!=root.resolve():raise ValueError('厂家地图目录与ID不一致')
        import yaml
        info=yaml.safe_load((root/'grid_map_origin.yaml').read_text(encoding='utf-8'))
        return {'map_id':map_id,'map_path':metadata['map_path'],'width':int(metadata['width']),
            'height':int(metadata['height']),'resolution':float(info['resolution']),
            'origin':dict(zip(('x','y','yaw'),info['origin'])),'frame_id':'map'}

    def prepare_navigation(self):
        deadline=time.monotonic()+12
        while self.navigation is None and time.monotonic()<deadline:time.sleep(.1)
        state=copy.deepcopy(self.navigation)
        if state is None:raise ValueError('没有原厂导航状态，未请求恢复')
        if state['state']==7:
            request=self.types['nav'].Request();request.action=5;request.description='deeptouch prepare map without movement'
            response=self.request('nav',request).response
            if response.header.code!=0 or response.status.value not in (0,1):raise ValueError('原厂导航恢复失败：'+response.message)
        elif state['state'] not in (0,1):raise ValueError('原厂导航当前非空闲：'+state['description'])
        while time.monotonic()<deadline:
            state=copy.deepcopy(self.navigation)
            if state and state['state']==0:return
            time.sleep(.1)
        raise TimeoutError('等待原厂导航初始化；没有提交导航目标')

    def navigation_maps_match(self,expected):
        from deepseek_mapping_finish import map_geometry_matches
        with self.lock:maps=copy.deepcopy(self.nav_maps)
        return all(map_geometry_matches(maps.get(topic),expected) for topic in ('/grid_map_origin','/global_costmap/costmap'))

    def load_navigation_map(self,expected):
        if self.loaded_map_id==expected['map_id'] and self.navigation_maps_match(expected):
            return {'already_loaded':True,'map_id':expected['map_id'],'motion_commands_sent':False}
        request=self.types['load'].Request();request.map_path=expected['map_path'];request.mode=request.LOAD_ALL
        response=self.request('load',request);self.check_response(response)
        if response.rlt_code!=1:raise ValueError('导航加载未成功：'+response.msg)
        self.loaded_map_id=expected['map_id']
        return {'map_id':expected['map_id'],'map_path':request.map_path,'rlt_code':response.rlt_code,
            'message':response.msg,'motion_commands_sent':False}

    def ensure_localization(self,map_id):
        response=self.request('current',self.types['current'].Request());self.check_response(response)
        with self.lock:slam=dict(self.slam)
        if response.map_id==map_id and slam.get('state','').startswith('kLoc:'):
            return {'preserved_factory_localization':True}
        request=self.types['localize'].Request();request.map_id=map_id
        response=self.request('localize',request);self.check_response(response)
        if response.rlt_code!=1:raise ValueError('原厂定位启动未成功：'+response.msg)
        return {'localization_requested':True,'map_id':map_id}

    def localization_check(self,expected):
        from deepseek_mapping_finish import check_localization
        from rclpy.time import Time
        with self.lock:
            slam=dict(self.slam);loc=copy.deepcopy(self.loc_pose);grid=copy.deepcopy(self.nav_maps.get('/grid_map_origin'))
        pose=None;error=None
        try:
            tf=self.tf_buffer.lookup_transform('map','base_link',Time())
            pose={'x':tf.transform.translation.x,'y':tf.transform.translation.y,
                'stamp_sec':tf.header.stamp.sec+tf.header.stamp.nanosec/1e9,'frame_id':'map'}
            if loc and loc['frame_id']!='map':
                from deepseek_native_navigation import transform_point
                t=self.tf_buffer.lookup_transform('map',loc['frame_id'],Time())
                xyz=transform_point([loc['x'],loc['y'],loc['z']],
                    [getattr(t.transform.translation,k) for k in ('x','y','z')],
                    [getattr(t.transform.rotation,k) for k in ('x','y','z','w')])
                loc.update(x=xyz[0],y=xyz[1],z=xyz[2],frame_id='map')
        except Exception as exc:error=type(exc).__name__
        return check_localization(expected,grid,slam,pose,loc,self.now(),time.time(),error)

    def set_task_tools(self,enabled):
        request=urllib.request.Request('http://127.0.0.1:18766/api/control-mode',
            data=json.dumps({'enabled':enabled,'confirmed':enabled}).encode(),method='POST',
            headers={'Content-Type':'application/json','Origin':'http://127.0.0.1:18766'})
        with urllib.request.urlopen(request,timeout=3) as response:result=json.load(response)
        if result.get('motion_enabled') is not enabled:raise ValueError('DS运动工具状态尚未切换')
        return result

    def enable_task_tools(self):return self.set_task_tools(True)
    def disable_task_tools(self):return self.set_task_tools(False)

    def close(self):
        import rclpy
        self.executor.shutdown();self.thread.join(timeout=3);self.node.destroy_node();rclpy.shutdown()


class Handler(BaseHTTPRequestHandler):
    def send(self,status,data,kind='application/json'):
        if not isinstance(data,bytes):data=json.dumps(data,ensure_ascii=False).encode()
        self.send_response(status);self.send_header('Content-Type',kind);self.send_header('Cache-Control','no-store')
        self.send_header('Content-Length',str(len(data)));self.end_headers();self.wfile.write(data)

    def do_GET(self):
        try:
            if self.path=='/api/finish/status':return self.send(200,self.server.finish.snapshot())
            if self.path=='/api/config':return self.send(200,{'version':VERSION,'motion_enabled':False,'manual_mapping_only':True})
            if self.path=='/api/status':return self.send(200,{**self.server.mapping.snapshot(),'finish':self.server.finish.snapshot()})
            if self.path.startswith('/api/map.png'):
                png=self.server.mapping.preview();return self.send(200 if png else 404,png or b'No current map','image/png' if png else 'text/plain')
            if self.path=='/api/maps':return self.send(200,{'maps':self.server.mapping.backend.maps()})
            self.send(404,{'error':'未找到'})
        except Exception as error:self.send(503,{'error':str(error)[:250]})

    def do_POST(self):
        if self.headers.get('Host')!='127.0.0.1:18768' or self.headers.get('Origin')!='http://127.0.0.1:18768':
            return self.send(403,{'error':'仅允许本机建图页面'})
        if self.path!='/api/command':return self.send(404,{'error':'未找到'})
        if not self.server.command_lock.acquire(blocking=False):return self.send(409,{'error':'建图命令正在等待厂家回执'})
        try:
            size=int(self.headers.get('Content-Length','0'))
            if not 0<size<=1024:raise ValueError('请求长度无效')
            data=json.loads(self.rfile.read(size))
            if data.get('confirmed') is not True:raise ValueError('请明确点击建图操作')
            if data.get('action')=='finish':return self.send(202,self.server.finish.start())
            if data.get('action')=='stop_finish':return self.send(200,self.server.finish.stop())
            if self.server.finish.snapshot().get('active'):raise ValueError('一键配置正在执行，请等待或先停止配置')
            self.send(200,self.server.mapping.command(data.get('action'),data.get('map_name','')))
        except (ValueError,TimeoutError) as error:self.send(400,{'error':str(error)[:250]})
        except Exception as error:self.send(503,{'error':'厂家接口未完成：'+type(error).__name__})
        finally:self.server.command_lock.release()

    def log_message(self,*args):pass


def main():
    parser=argparse.ArgumentParser(description=__doc__);parser.add_argument('--root',type=Path,default=Path(__file__).resolve().parent/'.manual-mapping')
    args=parser.parse_args();args.root.mkdir(parents=True,exist_ok=True)
    import fcntl
    with (args.root/'server.lock').open('w') as owned:
        fcntl.flock(owned,fcntl.LOCK_EX|fcntl.LOCK_NB)
        backend=RosMappingBackend();server=ThreadingHTTPServer(('127.0.0.1',18768),Handler)
        server.mapping=ManualMapping(backend,args.root);server.command_lock=threading.Lock()
        from deepseek_mapping_finish import MappingFinish
        server.finish=MappingFinish(server.mapping)
        import signal
        def shutdown(*_):
            server.finish.stop()
            threading.Thread(target=server.shutdown,daemon=True).start()
        signal.signal(signal.SIGTERM,shutdown);signal.signal(signal.SIGINT,shutdown)
        print('Manual mapping observer ready; no mapping or motion command sent.',flush=True)
        try:server.serve_forever()
        finally:
            server.finish.stop()
            if server.finish.thread:server.finish.thread.join(timeout=15)
            server.server_close();backend.close()


if __name__=='__main__':main()
