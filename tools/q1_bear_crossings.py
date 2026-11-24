"""Resolve overlapping shoe volumes at human-derived Q1 cross steps."""

import mujoco
import numpy as np
from scipy.ndimage import gaussian_filter1d
from scipy.optimize import minimize

from simulate_q1_shanshenbu import SOLE_CENTER, sole, sole_heights


def foot_collision_pairs(model, foot_bodies):
    geoms = [np.flatnonzero((model.geom_bodyid == body) &
                           ((model.geom_contype != 0) | (model.geom_conaffinity != 0)))
             for body in foot_bodies]
    return [(int(left), int(right)) for left in geoms[0] for right in geoms[1]
            if ((model.geom_contype[left] & model.geom_conaffinity[right]) or
                (model.geom_contype[right] & model.geom_conaffinity[left]))]


def pair_distances(model, data, pairs):
    return np.array([mujoco.mj_geomDistance(model, data, left, right, .5, None)
                     for left, right in pairs])


def refine_crossings(model, reference, foot_bodies, foot_geoms, leg_joints, foot_target):
    """Keep the projected step order and resolve depth only around observed overlap."""
    data = mujoco.MjData(model)
    pairs = foot_collision_pairs(model, foot_bodies)
    joint_ids = np.concatenate(leg_joints)
    coordinates = np.r_[0, 2, model.jnt_qposadr[joint_ids]]
    low, high = model.jnt_range[joint_ids].T
    joint_bounds = list(zip(low, high, strict=True))
    bounds = [(None, None), (None, None), *joint_bounds]

    def inspect(pose):
        data.qpos[:] = pose
        mujoco.mj_kinematics(model, data)
        return pair_distances(model, data, pairs)

    baseline_distance = np.array([inspect(pose).min() for pose in reference])
    clashes = np.flatnonzero(baseline_distance < 0.)
    outcome = reference.copy()

    def solve(index, seed):
        source = reference[index]
        data.qpos[:] = source
        mujoco.mj_kinematics(model, data)
        anchors = np.array([sole(data, body, SOLE_CENTER)[0] for body in foot_bodies])
        projected = foot_target[index]
        anchors[:, 1] = projected[:, 1]
        depth_direction = np.sign(projected[0, 0] - projected[1, 0])
        crossed = projected[0, 1] < projected[1, 1]
        heights = sole_heights(model, data, foot_geoms)
        movement = np.abs(foot_target[min(index + 1, len(foot_target) - 1), :, 1] -
                          foot_target[max(index - 1, 0), :, 1])
        weight = np.broadcast_to([8., 38., 25.], (2, 3)).copy()
        # Preserve the support-side depth more strongly while its counterpart swings.
        weight[:, 0] *= 1. + (movement[::-1] / max(movement.sum(), 1e-6))
        x0 = seed[coordinates].copy()
        offset_weight = np.r_[10., 19., np.full(len(joint_ids), .32)]
        cache = None

        def measure(values):
            nonlocal cache
            if cache is not None and np.array_equal(cache[0], values):
                return cache[1:]
            data.qpos[:] = source
            data.qpos[coordinates] = values
            mujoco.mj_kinematics(model, data)
            centers = np.array([sole(data, body, SOLE_CENTER)[0] for body in foot_bodies])
            height = sole_heights(model, data, foot_geoms)
            distances = pair_distances(model, data, pairs)
            cache = values.copy(), centers, height, distances
            return cache[1:]

        def cost(values):
            centers, height, _ = measure(values)
            center_error = (centers - anchors) * weight
            height_error = (height - heights) * 38.
            regularization = (values - x0) * offset_weight
            return np.sum(center_error**2) + np.sum(height_error**2) + np.sum(regularization**2)

        def constraints(values):
            centers, height, distances = measure(values)
            delta = centers[0] - centers[1]
            order = [-delta[1]] if crossed else []
            return np.r_[distances - .001, height + .001, depth_direction * delta[0], order]

        result = minimize(cost, x0, method="SLSQP", bounds=bounds,
                          constraints={"type": "ineq", "fun": constraints},
                          options={"maxiter": 100, "ftol": 1e-8, "eps": 2e-5})
        candidate = source.copy()
        candidate[coordinates] = result.x
        if constraints(result.x).min() >= -1e-4:
            return candidate
        return seed.copy()

    for index in clashes:
        outcome[index] = solve(index, outcome[index])
    if len(clashes):
        adjustment = outcome - reference
        # Ease in/out on the two adjacent frames. Geometric projection remains
        # tied to the original overlap events, with no stance-width condition.
        blended = gaussian_filter1d(adjustment, .9, axis=0, radius=2, mode="constant")
        neighbor = np.flatnonzero(np.any(blended != 0., axis=1))
        for index in np.setdiff1d(neighbor, clashes):
            outcome[index] += blended[index]
            angles = coordinates[2:]
            outcome[index, angles] = np.clip(outcome[index, angles], low, high)
            if inspect(outcome[index]).min() < 0.:
                outcome[index] = solve(index, outcome[index])

    final_distance = np.array([inspect(pose).min() for pose in outcome])
    return outcome, baseline_distance, final_distance
