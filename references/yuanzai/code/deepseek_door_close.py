"""Measured door-frame geometry for DS room-side closing decisions. No actuation."""
import math


def dot(a,b):return sum(x*y for x,y in zip(a,b))
def delta(a,b):return [a[0]-b[0],a[1]-b[1]]


class DoorCloseGeometry:
    def __init__(self,hinge,latch,pose):
        if hinge['frame_id']!=latch['frame_id'] or hinge['frame_id']!=pose['frame_id']:
            raise ValueError('门框和机器人须使用同一导航坐标系')
        stamps=[p['measurement']['stamp_sec'] for p in (hinge,latch)]
        if abs(stamps[0]-stamps[1])>.002:raise ValueError('门框两侧必须来自同一帧RGB-D')
        self.frame=pose['frame_id'];self.hinge=hinge['target_xyz_m'][:2]
        other=latch['target_xyz_m'][:2];axis=delta(other,self.hinge)
        self.width=math.hypot(*axis)
        if not .35<=self.width<=1.8:raise ValueError('门框跨度无效，请重选同一门洞两侧实心位置')
        if abs(hinge['target_xyz_m'][2]-latch['target_xyz_m'][2])>.12:
            raise ValueError('请框选门框两侧相同高度')
        self.axis=[v/self.width for v in axis]
        self.inward=[-self.axis[1],self.axis[0]]
        room=dot(delta([pose['x'],pose['y']],self.hinge),self.inward)
        if abs(room)<.2:raise ValueError('请在门内观察门框，当前位姿太靠近门框平面')
        if room<0:self.inward=[-v for v in self.inward]
        self.stamp=max(stamps)

    def room_distance(self,point):return dot(delta(point,self.hinge),self.inward)

    def check_goal(self,goal):
        if goal.get('frame_id')!=self.frame:raise ValueError('关门任务导航坐标系发生变化，请重新观察门框')
        if self.room_distance([goal['x'],goal['y']])<.25:
            raise ValueError('关门任务航点或路径靠近/越过门框平面，请在门内重新选点')

    def alignment(self,result):
        if result.get('target_frame_id')!=self.frame:raise ValueError('门板与门框坐标系不一致')
        points=result.get('panel_points_map_m')
        if not points or len(points)!=2:raise ValueError('关门需要当前同帧门板两点的地图坐标')
        axis=delta(points[1],points[0]);length=math.hypot(*axis)
        if length<.15:raise ValueError('门板测量跨度不足')
        axis=[v/length for v in axis]
        angle=math.degrees(math.acos(min(1.,abs(dot(axis,self.axis)))))
        gap=max(abs(self.room_distance(p)) for p in points)
        center=result['target_xyz_m'][:2];radial=delta(center,self.hinge)
        cross=radial[0]*self.axis[1]-radial[1]*self.axis[0]
        tangent=[-radial[1],radial[0]]
        if cross<0:tangent=[-v for v in tangent]
        normal=[-axis[1],axis[0]]
        if dot(normal,tangent)<0:normal=[-v for v in normal]
        stand_off=result['desired_stand_off_m']
        goal={'frame_id':self.frame,'x':center[0]-stand_off*normal[0],
              'y':center[1]-stand_off*normal[1],'yaw':math.atan2(normal[1],normal[0])}
        pose=result['robot_pose'];offset=delta([goal['x'],goal['y']],[pose['x'],pose['y']])
        forward=dot(offset,[math.cos(pose['yaw']),math.sin(pose['yaw'])])
        lateral=dot(offset,[-math.sin(pose['yaw']),math.cos(pose['yaw'])])
        yaw=math.atan2(math.sin(goal['yaw']-pose['yaw']),math.cos(goal['yaw']-pose['yaw']))
        span=[dot(delta(p,self.hinge),self.axis) for p in points]
        within_frame=all(-.05<=v<=self.width+.05 for v in span)
        geometry_closed=angle<=6 and gap<=.08 and within_frame
        inside=self.room_distance([goal['x'],goal['y']])>=.25
        ready=inside and abs(forward)<=.08 and abs(lateral)<=.05 and abs(yaw)<=math.radians(5)
        return {**result,'suggested_native_goal':goal,'alignment_ready':ready and not result.get('robot_moved_since_image',False),
                'lateral_error_m':lateral,'heading_error_rad':yaw,'closing_goal_inside_room':inside,
                'closed_plane_error_m':gap,'closed_plane_angle_deg':angle,
                'closed_frame_span_observed':within_frame,
                'closed_geometry_observed':geometry_closed,'door_closed_verified':False,
                'closing_direction_source':'measured hinge/frame and current panel; DS selected semantic patches',
                'requires_reposition':not inside,'frame_reference_stamp_sec':self.stamp}
