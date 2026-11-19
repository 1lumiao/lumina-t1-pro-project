"""Check actual published navigation-map coverage without assuming free space."""
import math


def check_map_goal(goal,grid):
    if not grid or (not grid.get('coverage_latched') and grid.get('age_sec',99)>20) or grid.get('frame_id')!=goal.get('frame_id'):
        return None
    origin=grid['origin'];angle=origin['yaw']
    dx,dy=goal['x']-origin['x'],goal['y']-origin['y']
    x,y=dx*math.cos(angle)+dy*math.sin(angle),-dx*math.sin(angle)+dy*math.cos(angle)
    width,height=grid['width']*grid['resolution'],grid['height']*grid['resolution']
    inside=0<=x<width and 0<=y<height
    return {'goal_in_bounds':inside,'map':grid,'goal_local_xy_m':[x,y],
            'reason_code':None if inside else 'goal_outside_navigation_map',
            'message':('目标在原厂导航地图范围内；仍需原厂规划检查路径' if inside else
                '目标(%.2f, %.2f)超出原厂导航地图范围，未发送导航；需要更新地图覆盖或选择地图内目标'%(goal['x'],goal['y']))}
