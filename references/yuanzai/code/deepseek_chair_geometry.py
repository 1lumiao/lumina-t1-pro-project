"""Object-relative chair waypoints; a navigation receipt is not a relation proof."""
import math


def corrected_back_direction(direction, chair_view):
    x, z = direction
    if chair_view == 'front_visible':
        z = max(abs(z), .5)
    elif chair_view == 'back_visible':
        z = -max(abs(z), .5)
    elif chair_view not in ('side_visible', 'unknown', None):
        raise ValueError('未知椅子可见面')
    length = math.hypot(x, z)
    if not length:
        raise ValueError('椅背方向为零')
    return [x / length, z / length]


def far_side_axis(target, departure):
    """Far side means opposite the robot's departure side, independent of chair orientation."""
    dx, dy = target[0] - departure['x'], target[1] - departure['y']
    length = math.hypot(dx, dy)
    if length < .08:
        raise ValueError('机器人与椅子过近，不能确定绕行方向')
    return [dx / length, dy / length]


def chair_coordinates(target, robot, back_axis):
    bx, by = back_axis
    dx, dy = robot['x'] - target[0], robot['y'] - target[1]
    return {'behind_m': dx * bx + dy * by, 'lateral_m': -dx * by + dy * bx}


def chair_waypoint(target, robot, back_axis, stand_off, side=1, clearance=.8):
    """Choose one next waypoint from the newly measured object-relative position."""
    bx, by = back_axis
    coordinates = chair_coordinates(target, robot, back_axis)
    if coordinates['behind_m'] < .25 and abs(coordinates['lateral_m']) < clearance - .30:
        behind, lateral, stage = min(coordinates['behind_m'], -.25), side * clearance, 'move_to_side'
    elif coordinates['behind_m'] < .25:
        behind, lateral, stage = stand_off, side * clearance, 'pass_back_corner'
    else:
        behind, lateral, stage = stand_off, 0., 'dock_behind'
    x = target[0] + behind * bx - lateral * by
    y = target[1] + behind * by + lateral * bx
    return {'frame_id': robot['frame_id'], 'x': x, 'y': y,
            'yaw': math.atan2(target[1] - y, target[0] - x), 'stage': stage,
            'chair_coordinates_before': coordinates}


def behind_satisfied(target, robot, back_axis, stand_off, tolerance=.25):
    coordinates = chair_coordinates(target, robot, back_axis)
    ok = (coordinates['behind_m'] >= max(.25, stand_off - tolerance)
          and abs(coordinates['lateral_m']) <= .3)
    return {'satisfied': ok, **coordinates, 'required_behind_m': max(.25, stand_off - tolerance)}
