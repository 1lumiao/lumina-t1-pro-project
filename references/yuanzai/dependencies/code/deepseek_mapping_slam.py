"""Run the installed factory SLAM with its documented leg-odometry input wired."""
from pathlib import Path
import copy
import os
import signal
import subprocess
import time


def prepare_slam_overlay(factory_bin,output):
    import yaml
    factory_bin=Path(factory_bin);output=Path(output);output.mkdir(parents=True,exist_ok=True)
    source=factory_bin/'cfg/vslam/configs/t1v2_aimrt.yaml'
    config=yaml.safe_load(source.read_text())
    modules=config['modules'];grid=modules['occ_grid_incremental_generator']
    assert grid['type']=='OccGridIncrementalGenerator' and modules['synchronizer']['type']=='VINSSync'
    reference=yaml.safe_load((source.parent/'q1_d435_aimrt.yaml').read_text())
    reference_grid=reference['modules']['occ_grid_incremental_generator']
    if reference_grid['type']!=grid['type'] or reference_grid['inputs'].get('legodom')!='synchronizer.legodom':
        raise ValueError('原厂里程计建图输入依据不匹配')
    previous=grid['inputs'].get('legodom')
    if previous not in (None,'synchronizer.legodom'):raise ValueError('原厂建图里程计输入已变化')
    grid['inputs']['legodom']='synchronizer.legodom'
    # The factory Q1 configuration supplies the same calibrated PoseTracker.
    # Use its odometry-driven output for continuous map->odom updates; grid-map
    # keyframes can be sparse while standing still.
    for name in ('ros2_cmd_input','pose_tracker'):
        if name in modules:raise ValueError('原厂SLAM已自带连续定位模块，需要重新核对配置')
        modules[name]=copy.deepcopy(reference['modules'][name])
    tracker=modules['pose_tracker']
    if tracker['type']!='PoseTracker' or tracker['inputs'].get('legodom')!='synchronizer.legodom':
        raise ValueError('原厂连续定位模块依据不匹配')
    tracker.setdefault('override_params',{})['pub_pose_with_odom']=True
    excluded=modules['slam_mode_manager'].setdefault('restart_exclude_paths',[])
    if 'ros2_cmd_input' not in excluded:excluded.append('ros2_cmd_input')
    output_inputs=modules['ros2_output']['inputs']
    sources=output_inputs['map_odom_tf_tracker']
    if not isinstance(sources,list) or 'occ_grid_incremental_generator.map_odom_tf' not in sources:
        raise ValueError('原厂地图定位输出链路结构已变化')
    output_inputs['map_odom_tf_tracker']=[('pose_tracker.map_odom_tf' if s=='occ_grid_incremental_generator.map_odom_tf' else s) for s in sources]
    # Detail paths are relative to the factory top-level config, not our copy.
    for module in modules.values():
        if 'detail_params_path' in module:
            module['detail_params_path']=str((source.parent/module['detail_params_path']).resolve())
    derived=output/'t1v2_aimrt.yaml';derived.write_text(yaml.safe_dump(config,sort_keys=False))
    runtime=yaml.safe_load((factory_bin/'cfg/aimrt_vslam_t1.yaml').read_text())
    runtime['VslamModule']['slam_config_path']=str(derived)
    runtime_file=output/'aimrt_vslam_t1.yaml';runtime_file.write_text(yaml.safe_dump(runtime,sort_keys=False))
    script=(factory_bin/'em_run.sh').read_text()
    old='exec ./aimrt_main --cfg_file_path=$cfg_file'
    old_cd='cd "$(dirname "$0")"'
    if script.count(old)!=1 or script.count(old_cd)!=1:raise ValueError('原厂SLAM启动脚本结构已变化')
    # Keep the original runtime setup and working directory.
    script=script.replace(old_cd,'cd '+str(factory_bin))
    script=script.replace(old,'exec ./aimrt_main --cfg_file_path='+str(runtime_file))
    launch=output/'start-slam.sh';launch.write_text(script)
    return launch,runtime_file


class FactorySlamOverlay:
    def __init__(self,process):self.process=process;self.root=process.root/'slam'
    def alive(self):
        pid=self.process.read().get('slam_pid')
        if not pid:return False
        try:
            command=Path('/proc',str(pid),'cmdline').read_bytes().decode().replace('\0',' ')
            return str(self.root/'aimrt_vslam_t1.yaml') in command or str(self.root/'start-slam.sh') in command
        except OSError:return False
    def start(self):
        if self.alive():return
        launch,_=prepare_slam_overlay('/robot/software/aimrt_slam/bin',self.root)
        import yaml
        derived=yaml.safe_load((self.root/'t1v2_aimrt.yaml').read_text())
        for name in ('ros2_cmd_input','pose_tracker'):
            if not Path(derived['modules'][name]['detail_params_path']).is_file():
                raise ValueError('原厂连续定位模块缺少配置：'+name+'；未停止原SLAM')
        self.process.write({**self.process.read(),'restore_original_slam':True})
        self.process.changed_slam=True
        if self.process.app_running('slam'):
            subprocess.run(['yamo','em','stop-app','slam'],check=True,capture_output=True,timeout=20)
            deadline=time.monotonic()+15
            while self.process.app_running('slam') and time.monotonic()<deadline:time.sleep(.2)
            if self.process.app_running('slam'):raise ValueError('原SLAM尚未退出，未启动第二套SLAM')
        log=self.root/'slam.log'
        with log.open('wb') as stream:
            p=subprocess.Popen(['bash',str(launch)],cwd='/robot/software/aimrt_slam/bin',
                env={**os.environ,'ROBOT_SERIES':'T1','LOG_PATH':str(self.root)},stdin=subprocess.DEVNULL,stdout=stream,stderr=stream,start_new_session=True)
        self.process.write({**self.process.read(),'slam_pid':p.pid})
        deadline=time.monotonic()+60
        while time.monotonic()<deadline:
            if p.poll() is not None:raise ValueError('原厂SLAM独立配置启动失败，查看.mapping/slam/slam.log')
            if b'AimRT startup completed' in log.read_bytes()[-12000:]:return
            time.sleep(.2)
        raise TimeoutError('等待原厂SLAM初始化超时')
    def restore(self):
        owned=self.process.read()
        if not owned.get('restore_original_slam'):return
        if self.alive():os.killpg(owned['slam_pid'],signal.SIGINT)
        deadline=time.monotonic()+25
        while self.alive() and time.monotonic()<deadline:time.sleep(.1)
        if self.alive():raise ValueError('独立SLAM尚未退出，未重叠启动原SLAM')
        if not self.process.app_running('slam'):
            subprocess.run(['yamo','em','start-app','slam'],check=True,capture_output=True,timeout=20)
