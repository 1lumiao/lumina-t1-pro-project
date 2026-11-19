"""One explicit click: save, verify, load and check localization; never drive."""
import copy
import json
import math
import threading
import time


def map_geometry_matches(grid,expected):
    if not grid or grid.get('frame_id')!=expected.get('frame_id','map'):return False
    if any(grid.get(k)!=expected[k] for k in ('width','height')):return False
    if abs(grid.get('resolution',0)-expected['resolution'])>1e-6:return False
    return all(abs(grid.get('origin',{}).get(k,float('inf'))-expected['origin'][k])<.002 for k in ('x','y','yaw'))


def check_localization(expected,grid,slam,pose,loc,now,wall_now,tf_error=None):
    result={'ready':False,'pose':pose,'slam_state':slam.get('state'),'motion_commands_sent':False}
    reason=None
    if slam.get('state')!='kLoc:kTracking' or not 0<=wall_now-slam.get('received_at',0)<5:
        reason='原厂视觉定位尚未稳定跟踪：'+str(slam.get('state','未收到状态'))
    elif not map_geometry_matches(grid,expected):reason='定位检查所用地图与本次新图不一致'
    elif tf_error or not pose or not 0<=now-pose.get('stamp_sec',0)<=1:reason='导航位姿变换未更新：'+str(tf_error or '')
    elif not loc or loc.get('frame_id')!='map' or not 0<=now-loc.get('stamp_sec',0)<=1:
        reason='尚无同坐标系的新鲜原厂定位输出，不能只凭新TF认作定位成功'
    elif math.hypot(pose['x']-loc['x'],pose['y']-loc['y'])>.5:
        reason='原厂定位与导航TF位置不一致，检查静态/动态坐标来源'
    else:
        dx,dy=pose['x']-expected['origin']['x'],pose['y']-expected['origin']['y'];yaw=expected['origin']['yaw']
        x=math.floor((math.cos(yaw)*dx+math.sin(yaw)*dy)/expected['resolution'])
        y=math.floor((-math.sin(yaw)*dx+math.cos(yaw)*dy)/expected['resolution'])
        if not 0<=x<expected['width'] or not 0<=y<expected['height']:reason='机器人位置仍落在本次地图外'
        else:
            cells=grid.get('data',[]);index=y*expected['width']+x
            if index>=len(cells) or cells[index]!=0:reason='机器人位置未落在地图已知自由格内'
    result.update(ready=reason is None,reason=reason or '原厂跟踪、地图、定位输出和导航TF一致',
        navigation_execution_verified=False)
    return result


class MappingFinish:
    def __init__(self,mapping):
        self.mapping=mapping;self.file=mapping.root/'finish.json';self.lock=threading.Lock()
        self.thread=None;self.cancelled=threading.Event()
        self.state={'phase':'idle','stage':'等待走完后配置','ready_for_user_command':False,
                    'motion_commands_sent':False,'navigation_execution_verified':False}
        if self.file.exists():
            previous=json.loads(self.file.read_text(encoding='utf-8'))
            self.state.update(previous,phase='needs_check',active=False,ready_for_user_command=False,
                stage='服务已重连，点击一键配置重新检查；不会重发保存或自动移动')

    def update(self,**values):
        with self.lock:
            self.state.update(values,updated_at=time.time())
            temporary=self.file.with_suffix('.tmp')
            temporary.write_text(json.dumps(self.state,ensure_ascii=False,indent=2),encoding='utf-8');temporary.replace(self.file)

    def snapshot(self):
        with self.lock:return copy.deepcopy(self.state)

    def start(self):
        with self.lock:
            if self.thread and self.thread.is_alive():return {'accepted':False,'finish':copy.deepcopy(self.state)}
            self.cancelled.clear()
            self.state.update(phase='running',active=True,ready_for_user_command=False,stage='读取本次建图会话',error=None)
            self.thread=threading.Thread(target=self.run,daemon=True);self.thread.start()
            return {'accepted':True,'finish':copy.deepcopy(self.state)}

    def stop(self):
        self.cancelled.set()
        return {'cancel_requested':True,'message':'停止后续配置，不取消已保存地图；本流程没有移动任务'}

    def pause(self,seconds):
        if self.cancelled.wait(seconds):raise InterruptedError('配置已停止，地图和已完成步骤保留')

    def run(self):
        backend=self.mapping.backend
        try:
            status=backend.robot_status()
            if status.get('charging') is not False or status.get('motion_name') in ('PASSIVE_DEFAULT','QUADRUPED_GET_DOWN_DEFAULT'):
                raise ValueError('请拔线并保持站立，再点一键配置；不自动起身')
            if status.get('task_phase') not in ('idle','finished','failed','cancelled','stopped','preview'):
                raise ValueError('先结束DS任务再配置地图')
            if status.get('ds_motion_enabled') is True:backend.disable_task_tools()
            self.update(stage='保存本次地图',step='save')
            phase=self.mapping.session.get('phase')
            if phase=='building':self.mapping.command('save')
            elif phase not in ('saved','save_requested','save_unknown'):
                raise ValueError('先开始手动建图并走完路线，再使用一键配置')
            deadline=time.monotonic()+20
            while not self.mapping.session.get('saved_verified'):
                self.pause(0)
                self.update(stage='核对原厂新地图ID、名称及PNG',step='verify')
                self.mapping.command('verify')
                if self.mapping.session.get('saved_verified'):break
                if time.monotonic()>=deadline:raise TimeoutError('原厂新地图尚未保存完成；再次点击只复查，不重复保存')
                self.pause(.5)
            map_id=self.mapping.session['map_id']
            self.update(map_id=map_id,stage='读取厂家地图目录',step='resolve')
            expected=backend.resolve_map(map_id)
            self.pause(0)
            self.update(stage='恢复原厂导航服务到待命，不下发目标',step='wake')
            backend.prepare_navigation()
            self.pause(0)
            self.update(stage='加载本次地图并核对导航实际用图',step='load')
            receipt=backend.load_navigation_map(expected)
            self.update(load_receipt=receipt)
            deadline=time.monotonic()+10
            while not backend.navigation_maps_match(expected):
                if time.monotonic()>=deadline:raise TimeoutError('原厂加载回执已收到，导航地图尺寸/原点尚未一致')
                self.pause(.25)
            self.update(stage='等待原厂定位匹配本次地图；保持站立，不要搬动',step='localize')
            backend.ensure_localization(map_id)
            deadline=time.monotonic()+20;streak=0;last=None
            while True:
                self.pause(0)
                check=backend.localization_check(expected)
                pose=check.get('pose')
                stable=(last is None or pose is not None and
                    ((pose['x']-last['x'])**2+(pose['y']-last['y'])**2)**.5<=.25)
                streak=streak+1 if check.get('ready') and stable else 0
                self.update(localization=check,stable_samples=streak)
                if streak>=3:break
                if time.monotonic()>=deadline:
                    self.update(phase='waiting_localization',active=False,ready_for_user_command=False,
                        stage='地图已配置，定位尚未通过：'+check.get('reason','等待匹配')+
                        '；朝向建图看过的环境后再点一次，不重建、不重存')
                    return
                last=pose if check.get('ready') else None
                self.pause(.5)
            self.pause(0)
            self.update(stage='启用DS工具，等待你发任务',step='enable')
            backend.enable_task_tools()
            self.update(phase='ready',active=False,ready_for_user_command=True,step='done',
                ready_at=time.time(),stage='配置与定位检查通过，去工作台发任务；尚未实测导航执行',
                motion_commands_sent=False,navigation_execution_verified=False)
        except InterruptedError as error:
            self.update(phase='stopped',active=False,ready_for_user_command=False,stage=str(error))
        except Exception as error:
            self.update(phase='failed',active=False,ready_for_user_command=False,stage=str(error)[:300],error=type(error).__name__)
