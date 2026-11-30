"""Same-map navigation for the T1 office simulations."""

import math

import numpy as np

from .t1_map_stop_selection import plan_footprint_route
from .t1_map_workspace import Geometry


def _occupancy(scene):
    resolution = .08
    xmin, ymin, xmax, ymax = scene.navigation_bounds
    width, height = (math.floor((b - a) / resolution) for a, b in ((xmin, xmax), (ymin, ymax)))
    geometry = Geometry(width, height, resolution, xmin, ymin, 0.)
    cells = np.zeros((height, width), dtype=np.uint8)
    for x0, y0, x1, y1 in scene.navigation_obstacles():
        left, bottom = (max(0, math.floor(index)) for index in geometry.pixel(x0, y0))
        right, top = (math.ceil(index) for index in geometry.pixel(x1, y1))
        if right > left and top > bottom:
            cells[bottom:top, left:right] = 254
    return geometry, cells


def _angle_error(target, current):
    return math.remainder(target - current, math.tau)


def _axle_position(pose, offset):
    x, y, yaw = pose
    forward, left = offset
    c, s = math.cos(yaw), math.sin(yaw)
    return x + c * forward - s * left, y + s * forward + c * left


def _look_ahead(path, lengths, offsets, position, progress):
    first = max(0, int(np.searchsorted(offsets, progress, side="right")) - 1)
    last = min(len(lengths), int(np.searchsorted(offsets, progress + .55, side="right")))
    starts = path[first:last]
    vectors = path[first + 1:last + 1] - starts
    lengths_here = lengths[first:last]
    ratios = np.clip(np.einsum("ij,ij->i", position - starts, vectors) / lengths_here ** 2, 0., 1.)
    projected = starts + ratios[:, None] * vectors
    nearest = int(np.argmin(np.linalg.norm(position - projected, axis=1)))
    progress = max(progress, float(offsets[first + nearest] + ratios[nearest] * lengths_here[nearest]))
    target_distance = min(float(offsets[-1]), progress + .25)
    target = (float(np.interp(target_distance, offsets, path[:, 0])),
              float(np.interp(target_distance, offsets, path[:, 1])))
    return target, progress


def navigate(scene, target, *, footprint_m=None, speed_m_s=.36, position_tolerance_m=.06,
             heading_tolerance_rad=.09, cosine_steering=False, via=(), cancelled=None):
    """Drive to a map pose using wheel commands and return measured execution evidence.

    Scene velocity is planar base speed and yaw rate, in SI units. The scene owns
    physics stepping, any recorder, and the classification of unexpected contacts.
    A non-central base pose is corrected using the scene's local axle offset.
    Cosine steering uses the motion law from the Isaac T1 navigation trials.
    """
    goal = tuple(map(float, target))
    if len(goal) != 3 or not all(math.isfinite(value) for value in goal):
        raise ValueError("target must contain finite x, y and yaw")
    if footprint_m is None:
        footprint_m = getattr(scene, "navigation_radius_m", .44)
    if not all(math.isfinite(value) and value > 0 for value in (
        footprint_m, speed_m_s, position_tolerance_m, heading_tolerance_rad,
    )):
        raise ValueError("navigation footprint, speed and tolerances must be positive and finite")
    if cancelled is None:
        cancelled = lambda: False

    start = pose = tuple(scene.pose())
    axle_offset = getattr(scene, "drive_axle_offset_m", (0., 0.))
    axle_goal = _axle_position(goal, axle_offset)
    timestep = float(scene.model.opt.timestep)
    control_steps = max(1, round(.04 / timestep))
    steps, distance = 0, 0.
    contacts = list(scene.unexpected_contacts())
    human_clearance = getattr(scene, "human_clearance", None)
    nearest_person = human_clearance(pose) if human_clearance else None

    def update_clearance():
        nonlocal nearest_person
        if human_clearance:
            current = human_clearance(pose)
            if current and (nearest_person is None or current["gap_m"] < nearest_person["gap_m"]):
                nearest_person = current

    def person_too_close():
        return nearest_person is not None and nearest_person["gap_m"] < scene.human_clearance_limit_m

    def advance(count):
        nonlocal pose, steps, distance, contacts
        for _ in range(count):
            scene.step()
            steps += 1
            if not contacts:
                contacts = list(scene.unexpected_contacts())
                if contacts:
                    break
        observed = tuple(scene.pose())
        distance += math.dist(observed[:2], pose[:2])
        pose = observed
        update_clearance()

    scene.drive(0., 0.)
    status = "collision" if contacts else "no_path"
    stall_observation = None
    route = []
    if person_too_close():
        status = "person_clearance_stop"
    elif not contacts:
        try:
            if cancelled():
                raise InterruptedError
            occupancy = _occupancy(scene)
            checkpoints = [_axle_position(start, axle_offset), *map(tuple, via), axle_goal]
            for first, last in zip(checkpoints, checkpoints[1:]):
                segment = plan_footprint_route(occupancy, first, last, footprint_m, cancelled=cancelled)
                if not segment:
                    route.clear()
                    break
                route.extend(segment[1:] if route else segment)
        except InterruptedError:
            route.clear()
            status = "cancelled"

    if route:
        length = sum(math.dist(a, b) for a, b in zip(route, route[1:]))
        if via:
            path = np.asarray([point for i, point in enumerate(route) if not i or point != route[i - 1]])
            lengths = np.linalg.norm(np.diff(path, axis=0), axis=1)
            offsets = np.r_[0., np.cumsum(lengths)]
        progress = 0.
        max_steps = math.ceil((10. + 2.5 * length / speed_m_s) / timestep)
        waypoint = 1
        checkpoint, checkpoint_steps = pose, 0
        heading_gain, turn_limit = (2.7, 1.4) if cosine_steering else (2.8, 1.05)
        aligning = False
        status = "time_budget"
        try:
            while steps < max_steps:
                if cancelled():
                    status = "cancelled"
                    break
                position = _axle_position(pose, axle_offset)
                endpoint_error = math.dist(position, axle_goal)
                align_limit = 1.35 if cosine_steering and aligning else .8
                aligning = endpoint_error <= align_limit * min(position_tolerance_m, .12)
                if aligning:
                    heading = _angle_error(goal[2], pose[2])
                    if abs(heading) <= .65 * heading_tolerance_rad:
                        if math.dist(pose[:2], goal[:2]) <= position_tolerance_m:
                            status = "reached"
                            break
                        aligning = False
                if aligning:
                    linear = 0.
                else:
                    if via and progress < offsets[-1]:
                        aim, progress = _look_ahead(path, lengths, offsets, np.asarray(position), progress)
                    else:
                        while waypoint < len(route) - 1 and math.dist(position, route[waypoint]) < .17:
                            waypoint += 1
                        aim = axle_goal if via else route[waypoint]
                    dx, dy = (a - b for a, b in zip(aim, position))
                    heading = _angle_error(math.atan2(dy, dx), pose[2])
                    scale = math.cos(heading) if cosine_steering else 1. - abs(heading) / .5
                    linear = min(speed_m_s, 1.5 * endpoint_error) * max(0., scale)
                angular = max(-turn_limit, min(turn_limit, heading_gain * heading))
                scene.drive(linear, angular)
                advance(min(control_steps, max_steps - steps))
                if contacts:
                    status = "collision"
                    break
                if person_too_close():
                    status = "person_clearance_stop"
                    break
                if math.dist(pose[:2], checkpoint[:2]) >= .035 or abs(_angle_error(pose[2], checkpoint[2])) >= .07:
                    checkpoint, checkpoint_steps = pose, steps
                elif (steps - checkpoint_steps) * timestep >= 2.0:
                    status = "stalled"
                    speed, yaw_rate = scene.velocity()
                    stall_observation = {
                        "pose": list(pose), "waypoint_xy": list(axle_goal if aligning else aim),
                        "command_linear_m_s": linear, "command_angular_rad_s": angular,
                        "actual_speed_m_s": float(speed), "actual_yaw_rate_rad_s": float(yaw_rate),
                        "progress_window_s": (steps - checkpoint_steps) * timestep,
                    }
                    break
        finally:
            scene.drive(0., 0.)

    quiet_since = None
    stop_start = steps
    stop_window, stop_window_start = [pose], steps
    stopped = False
    while (steps - stop_start) * timestep <= 2.0:
        speed, yaw_rate = scene.velocity()
        if abs(speed) <= .015 and abs(yaw_rate) <= .025:
            if quiet_since is None:
                quiet_since = steps
            if steps == 0 or (steps - quiet_since) * timestep >= .08:
                stopped = True
                break
        else:
            quiet_since = None
        if cosine_steering:
            stop_window.append(pose)
            if (steps - stop_window_start) * timestep >= .16:
                first = stop_window[0]
                if (max(math.dist(sample[:2], first[:2]) for sample in stop_window) <= .0024
                        and max(abs(_angle_error(sample[2], first[2])) for sample in stop_window) <= .004):
                    stopped = True
                    break
                stop_window, stop_window_start = [pose], steps
        advance(control_steps)

    position_error = math.dist(pose[:2], goal[:2])
    heading_error = abs(_angle_error(goal[2], pose[2]))
    if contacts:
        status = "collision"
    elif person_too_close():
        status = "person_clearance_stop"
    elif (status == "stalled" and stopped and position_error <= position_tolerance_m
          and heading_error <= heading_tolerance_rad):
        status = "reached"
    elif status == "reached":
        if not stopped:
            status = "stop_unconfirmed"
        elif position_error > position_tolerance_m or heading_error > heading_tolerance_rad:
            status = "goal_tolerance_lost"
    receipt = {
        "status": status,
        "target_pose": list(goal),
        "start_pose": list(start),
        "actual_pose": list(pose),
        "endpoint_error_m": position_error,
        "heading_error_rad": heading_error,
        "distance_m": distance,
        "physics_steps": steps,
        "simulated_s": steps * timestep,
        "planned_path_xy": [list(point) for point in route],
        "planned_path_reference": "drive_axle_center",
        "unexpected_contacts": contacts,
        "stopped": stopped,
    }
    if stall_observation is not None:
        receipt["stall_observation"] = stall_observation
    if nearest_person is not None:
        receipt["nearest_person"] = nearest_person
    return receipt
