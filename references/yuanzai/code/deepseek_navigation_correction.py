"""Return measured waypoint residuals to the planner without claiming arrival."""
import math


def heading_radians(angle_deg):
    if type(angle_deg) not in (int,float) or not math.isfinite(angle_deg) or not -180<=angle_deg<=180:
        raise ValueError('导航角度须为-180至180度的有限数值')
    return math.radians(angle_deg)


def correction_feedback(native):
    verification = native.get('goal_verification') or {}
    errors = [verification.get(k) for k in ('position_error_m', 'yaw_error_rad')]
    recoverable = (native.get('native_state') == 'succeeded' and verification.get('verified') is False
                   and all(type(v) in (int, float) and math.isfinite(v) for v in errors))
    if not recoverable:
        return None
    return {'navigation_correction_required': True, 'requires_reobserve': True,
            'arrival_verified': False, 'remaining_error': dict(verification),
            'message': '仍超出到达容差。先重新观察同一目标并读取当前位姿，再决定修正航点；进入容差后结束，不追加移动。'}


class CorrectionProgress:
    """A new route is allowed; repeating the same unsuccessful correction is not progress."""
    def __init__(self):
        self.last = None
        self.stalled = 0

    def observe(self, goal, verification):
        position, yaw = verification['position_error_m'], verification['yaw_error_rad']
        if self.last is not None:
            old_goal, old_position, old_yaw = self.last
            same = (goal.get('frame_id') == old_goal.get('frame_id')
                    and math.hypot(goal['x']-old_goal['x'], goal['y']-old_goal['y']) < .05
                    and abs(math.atan2(math.sin(goal['yaw']-old_goal['yaw']),
                                       math.cos(goal['yaw']-old_goal['yaw']))) < .05)
            improved = old_position-position >= .02 or old_yaw-yaw >= .05
            self.stalled = self.stalled+1 if same and not improved else 0
        self.last = dict(goal), position, yaw
        return self.stalled < 2
