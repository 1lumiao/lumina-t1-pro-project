"""DS-managed direct door pushing using existing factory arm/step operations."""
import json
import math
from pathlib import Path
import time


class DoorPushSession:
    def __init__(self,config=None):
        self.config=config if config is not None else json.loads(Path(__file__).with_name('door-push-config.json').read_text(encoding='utf-8'))
        self.reference=None;self.latest=None;self.observed_at=0.
        self.steps=0;self.last_step_stamp=0.;self.view_stamp=0.
        self.started=False;self.completed=False
        self.goal='open';self.close_geometry=None

    def require_close(self):
        self.goal='close';self.started=True

    def configure_close(self,hinge,latch,pose):
        from deepseek_door_close import DoorCloseGeometry
        self.require_close()
        if self.steps:raise ValueError('推行后不能重置关门参考，请保留同一门框')
        self.close_geometry=DoorCloseGeometry(hinge,latch,pose)
        return {'goal':'close','approach_side':'inside','frame_id':self.close_geometry.frame,
                'door_width_m':self.close_geometry.width,'frame_reference_stamp_sec':self.close_geometry.stamp,
                'motion_sent':False,'door_closed_verified':False}

    def record_view(self,image):
        self.view_stamp=image.get('captured_at',0.)

    def observe(self,result):
        self.started=True
        result={**result,'object_kind':'door','door_open_verified':False}
        if not result.get('available'):
            self.latest=None
            return result
        if self.goal=='close':
            if self.close_geometry is None:raise ValueError('先door_close_setup测量同一门框并确认门内侧')
            result=self.close_geometry.alignment(result)
        if self.reference is None:self.reference=dict(result)
        yaw=result['suggested_native_goal']['yaw'];old=self.reference['suggested_native_goal']['yaw']
        angle=abs(math.degrees(math.atan2(math.sin(yaw-old),math.cos(yaw-old))))
        angle=min(angle,180-angle)
        result.update(panel_rotation_deg=angle,reference_stamp_sec=self.reference['stamp_sec'],
            panel_rotation_observed=self.steps>0 and angle>=self.config['minimum_observed_rotation_deg'],
            verification_source='DS-selected door panel patches and image-time TF; opening still needs current RGB confirmation')
        self.latest=result;self.observed_at=time.monotonic()
        return result

    def authorize_step(self,duration,holding):
        if not self.config.get('direct_push_user_confirmed'):raise ValueError('当前门是否可直接推开尚未确认')
        if type(duration) not in (int,float) or not math.isfinite(duration) or not .2<=duration<=self.config['maximum_step_sec']:
            raise ValueError('单次推门时长须为0.2至0.5秒')
        if not holding:raise ValueError('推门前先用原厂动作抬起双臂')
        if self.goal=='close' and self.latest and self.latest.get('closed_geometry_observed'):
            return {'executed':False,'requires_confirmation':True,'message':'门板已接近门框平面，先look并door_confirm_closed，不继续推行'}
        if (not self.latest or not self.latest.get('alignment_ready')
                or time.monotonic()-self.observed_at>self.config['alignment_max_age_sec']):
            return {'executed':False,'requires_alignment':True,'message':'先重新look并door_push_alignment，按门板当前角度对齐后再推'}
        self.last_step_stamp=self.latest['stamp_sec'];self.latest=None
        self.steps+=1;self.completed=False
        return {'executed':True,'contact_step':self.steps,'door_open_verified':False}

    def confirm(self,opening_clear):
        if self.goal!='open':raise ValueError('当前目标是关门，请使用door_confirm_closed')
        result=self.latest or {}
        verified=(opening_clear is True and self.steps>0 and result.get('panel_rotation_observed') is True
            and result.get('stamp_sec',0)>self.last_step_stamp and self.view_stamp>=result.get('stamp_sec',0)
            and time.monotonic()-self.observed_at<=self.config['alignment_max_age_sec'])
        self.completed=bool(verified)
        return {'door_open_verified':self.completed,'panel_rotation_deg':result.get('panel_rotation_deg'),
            'visual_opening_confirmation_source':'DS compared current RGB with the same door reference',
            'metric_source':'same-panel two-patch rotation in navigation frame',
            'requires_reobserve':not self.completed,
            'message':'已观察到门板转动且DS确认门口已打开，停止推行并收臂' if verified else '门打开尚未通过当前RGB与门板转动复核，继续观察或如实报告未完成'}

    def confirm_closed(self,closed):
        result=self.latest or {};stamp=result.get('stamp_sec',0)
        self.completed=bool(self.goal=='close' and self.close_geometry is not None and closed is True
            and result.get('closed_geometry_observed') is True and stamp>self.last_step_stamp
            and self.view_stamp>=stamp and time.monotonic()-self.observed_at<=self.config['alignment_max_age_sec'])
        return {'door_closed_verified':self.completed,'door_latched_verified':False,
                'closed_plane_error_m':result.get('closed_plane_error_m'),
                'closed_plane_angle_deg':result.get('closed_plane_angle_deg'),
                'requires_reobserve':not self.completed,
                'message':'门板已贴近门框平面且DS确认门洞已合上，请收臂' if self.completed else '尚未通过当前RGB与门框平面复核'}
