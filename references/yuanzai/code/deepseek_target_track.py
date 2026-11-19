"""Associate stationary task targets across robot turns using their measured map position."""
import math


class StationaryTargetTrack:
    def __init__(self, max_change_m=.65, minimum_points=20, lock_position=False):
        self.position = None
        self.max_change_m, self.minimum_points = max_change_m, minimum_points
        self.lock_position = lock_position

    def update(self, target):
        position = target['target_xyz_m']
        measurement = target.get('measurement', {})
        support = measurement.get('selected_points')
        distance = 0. if self.position is None else math.dist(position[:2], self.position[:2])
        accepted = ((support is None or support >= self.minimum_points)
                    and distance <= self.max_change_m)
        receipt = {'accepted': accepted, 'association_distance_m': distance,
                   'selected_points': support, 'measured_position': list(position),
                   'tracked_position': list(self.position) if self.position else None}
        if accepted:
            if self.position is None or not self.lock_position:self.position = list(position)
        receipt['navigation_anchor']=list(self.position) if self.position else None
        receipt['position_locked']=self.lock_position
        return receipt
