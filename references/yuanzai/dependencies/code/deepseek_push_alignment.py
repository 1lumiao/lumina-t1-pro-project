"""Fine docking from two measured solid patches on the same chair push face."""
import math


def alignment(left,right,stand_off=.5):
    if not all(len(p)>=2 and all(math.isfinite(v) for v in p[:2]) for p in (left,right)):
        raise ValueError('椅子两侧测量无效')
    if type(stand_off) not in (int,float) or not math.isfinite(stand_off) or not .2<=stand_off<=1.:raise ValueError('停靠距离须为0.2至1米')
    dx,dy=right[0]-left[0],right[1]-left[1]
    width=math.hypot(dx,dy)
    if not .15<=width<=1.2:raise ValueError('两块表面的间距不符合单把椅子的推行面，请重新选框')
    center=[(left[0]+right[0])/2,(left[1]+right[1])/2]
    normal=[-dy/width,dx/width]
    if sum(a*b for a,b in zip(center,normal))<0:normal=[-v for v in normal]
    yaw=math.atan2(normal[1],normal[0])
    goal=[center[0]-stand_off*normal[0],center[1]-stand_off*normal[1]]
    ready=abs(center[1])<=.05 and abs(yaw)<=math.radians(5) and abs(center[0]-stand_off)<=.08
    return {'alignment_ready':ready,'chair_center_base_xy_m':center,'face_width_m':width,
        'lateral_error_m':center[1],'heading_error_rad':yaw,'forward_distance_m':center[0],
        'desired_stand_off_m':stand_off,'goal_in_base':{'x':goal[0],'y':goal[1],'yaw':yaw},
        'contact_verified':False,'chair_identity_source':'DS selected two solid patches',
        'tolerances':{'lateral_m':.05,'heading_rad':math.radians(5),'distance_m':.08}}
