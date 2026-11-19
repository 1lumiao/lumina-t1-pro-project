"""Keep the DS-selected push heading using the documented MC angular velocity.

No gait/joint controller. Positive angular velocity is ROS positive yaw.
These application gains require the next hardware trial; no precision claim.
"""
import math


def wrap(angle):return math.atan2(math.sin(angle),math.cos(angle))


class PushHeading:
    def __init__(self,pose):
        if not pose.get('frame_id') or not all(math.isfinite(pose[k]) for k in ('x','y','yaw')):raise ValueError('推行起始位姿无效')
        self.origin=dict(pose);self.heading=pose['yaw'];self.correcting=False
        self.max_heading_error=0.;self.max_lateral=0.;self.last={}

    def update(self,pose):
        if not all(math.isfinite(pose[k]) for k in ('x','y','yaw')):raise ValueError('推行当前位姿无效')
        if pose['frame_id']!=self.origin['frame_id']:raise ValueError('推行里程计坐标系改变')
        error=wrap(self.heading-pose['yaw'])
        dx,dy=pose['x']-self.origin['x'],pose['y']-self.origin['y']
        forward=dx*math.cos(self.heading)+dy*math.sin(self.heading)
        lateral=-dx*math.sin(self.heading)+dy*math.cos(self.heading)
        self.max_heading_error=max(self.max_heading_error,abs(error));self.max_lateral=max(self.max_lateral,abs(lateral))
        self.last={'heading_reference_rad':self.heading,'heading_error_rad':error,
            'forward_odometry_m':forward,'lateral_odometry_m':lateral}
        if abs(error)>math.radians(20):raise ValueError('推行航向偏差超过20度，停止等待DS重新对齐')
        if abs(lateral)>.15:raise ValueError('推行侧向偏移超过15厘米，停止等待DS重新对齐')
        # Hysteresis prevents switching sign around zero. Nonzero commands obey
        # the original SDK example's 0.2 rad/s minimum; limit stays at 0.25.
        if abs(error)>=math.radians(5):self.correcting=True
        elif abs(error)<=math.radians(2):self.correcting=False
        angular=math.copysign(min(.25,max(.2,1.5*abs(error))),error) if self.correcting else 0.
        self.last['command_angular_rad_s']=angular
        return angular

    def receipt(self):
        return {**self.last,'max_heading_error_rad':self.max_heading_error,
            'max_lateral_odometry_m':self.max_lateral,'measurement_scope':'base_odometry_not_chair_displacement'}
