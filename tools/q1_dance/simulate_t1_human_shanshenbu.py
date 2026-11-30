"""Retarget the human Shanshenbu landmarks to the official T1 two-wheel form."""

from __future__ import annotations

import argparse
import json
import subprocess
import time
from pathlib import Path

import imageio_ffmpeg
import mujoco
import numpy as np
from mujoco import rollout
from scipy.interpolate import CubicSpline
from scipy.ndimage import gaussian_filter1d, maximum_filter1d
from scipy.spatial.transform import Rotation

ROOT = Path(__file__).resolve().parents[2]
MODEL = ROOT / "references/primebot-t1-model/xml/scene_plane.xml"
UPRIGHT = Rotation.from_euler("y", -90, degrees=True)
ARMS = ("FL", "FR")
LEGS = ("RL", "RR")
WHEEL_NAMES = ("RL_FOOT", "RR_FOOT")
DT = .002
PERIOD = .04
SETTLE = .8
# Source-local native frame numbers. Each row records first opening motion,
# both shoes back down, trailing shoe leaving, and feet together again.
SOURCE_BEATS = ((26, 31, 38, 47, 1), (75, 82, 88, 99, 0),
                (121, 129, 133, 142, 1), (172, 179, 184, 193, 0))


def unit(vector):
    return vector / max(np.linalg.norm(vector), 1e-9)


def jid(model, prefix, names):
    return np.array([model.joint(f"{prefix}_{name}_Joint").id for name in names])


def wheel_geometries(model):
    return np.array([np.flatnonzero(
        (model.geom_bodyid == model.body(name + "_Link").id)
        & (model.geom_type == mujoco.mjtGeom.mjGEOM_CYLINDER))[0] for name in WHEEL_NAMES])


def wheel_clearance(model, data, wheel_geoms):
    radii, half_widths = model.geom_size[wheel_geoms, :2].T
    axis_vertical = np.abs(data.geom_xmat[wheel_geoms, 8])
    extent = radii * np.sqrt(np.maximum(1. - axis_vertical**2, 0.)) + half_widths * axis_vertical
    return data.geom_xpos[wheel_geoms, 2] - extent


def neutral_pose(model, data, wheel_geoms):
    data.qpos[:] = model.qpos0
    data.qpos[3:7] = UPRIGHT.as_quat(scalar_first=True)
    for prefix in ARMS:
        data.qpos[model.jnt_qposadr[jid(model, prefix, ("HIP_PITCH",))]] = 1.35
    for prefix in LEGS:
        data.qpos[model.jnt_qposadr[jid(model, prefix, ("HIP_PITCH", "KNEE"))]] = [1.995, -.8]
    mujoco.mj_forward(model, data)
    data.qpos[2] -= wheel_clearance(model, data, wheel_geoms).min()
    mujoco.mj_forward(model, data)
    return data.qpos.copy()


def masked_smooth(signal, visible, width):
    """Replace isolated missing observations from their neighboring samples."""
    output = np.copy(signal)
    time_index = np.arange(len(signal))
    for landmark in range(signal.shape[1]):
        good = (visible[:, landmark] >= .45) & np.isfinite(signal[:, landmark]).all(axis=-1)
        if not good.any():
            raise ValueError(f"Landmark {landmark} has no confident measurements")
        for axis in range(signal.shape[2]):
            output[:, landmark, axis] = np.interp(time_index, time_index[good], signal[good, landmark, axis])
    return gaussian_filter1d(output, width, axis=0, mode="nearest")


def fit_leg(model, data, joints, geom, want, neutral):
    addresses = model.jnt_qposadr[joints]
    dof = model.jnt_dofadr[joints]
    low, high = model.jnt_range[joints].T
    jac = np.zeros((3, model.nv))
    regularizer = .020 * np.eye(len(joints))
    for _ in range(10):
        mujoco.mj_kinematics(model, data)
        mujoco.mj_comPos(model, data)
        mujoco.mj_jacGeom(model, data, jac, None, int(geom))
        position_error = want - data.geom_xpos[geom]
        error = np.r_[position_error, regularizer @ (neutral - data.qpos[addresses])]
        update = np.linalg.lstsq(np.vstack([jac[:, dof], regularizer]), error, rcond=None)[0]
        data.qpos[addresses] = np.clip(data.qpos[addresses] + np.clip(update, -.18, .18), low, high)


def fit_wheel_pair(model, data, leg_joints, wheels, targets, lifts, contact, neutral):
    """Adjust pelvis height together with both legs to reach the observed support plane."""
    joints = np.concatenate(leg_joints)
    qpos = np.r_[2, model.jnt_qposadr[joints]]
    dof = np.r_[2, model.jnt_dofadr[joints]]
    limits = model.jnt_range[joints]
    regularizer = np.diag(np.r_[.27, np.full(6, .018)])
    prior = np.r_[data.qpos[2], neutral[qpos[1:]]]
    weights = np.array([[.4, 1., 1.8 if planted else 1.0] for planted in contact])
    jacobian = np.empty((2, 3, model.nv))
    for _ in range(22):
        mujoco.mj_kinematics(model, data)
        mujoco.mj_comPos(model, data)
        present = data.geom_xpos[wheels].copy()
        pose_error = targets - present
        pose_error[:, 2] = lifts - wheel_clearance(model, data, wheels)
        for index, wheel in enumerate(wheels):
            mujoco.mj_jacGeom(model, data, jacobian[index], None, int(wheel))
        j = jacobian[:, :, dof] * weights[:, :, None]
        error = np.r_[(pose_error * weights).ravel(), regularizer @ (prior - data.qpos[qpos])]
        update = np.linalg.lstsq(np.vstack([j.reshape(-1, len(dof)), regularizer]), error, rcond=None)[0]
        delta = np.clip(update, -.13, .13)
        data.qpos[qpos] += delta
        data.qpos[qpos[1:]] = np.clip(data.qpos[qpos[1:]], limits[:, 0], limits[:, 1])
        if np.linalg.norm(delta) < 1e-5:
            break


def fit_arm(model, data, bodies, joints, target_directions, neutral):
    addresses = model.jnt_qposadr[joints]
    dof = model.jnt_dofadr[joints]
    low, high = model.jnt_range[joints].T
    jac = np.zeros((len(bodies), 3, model.nv))
    regularizer = .15 * np.eye(len(joints))
    for _ in range(8):
        mujoco.mj_kinematics(model, data)
        mujoco.mj_comPos(model, data)
        for j, body in enumerate(bodies):
            mujoco.mj_jacBody(model, data, jac[j], None, int(body))
        segments = np.diff(data.xpos[bodies], axis=0)
        directions = np.array([unit(segment) for segment in segments])
        derivatives = []
        for segment, direction, difference in zip(segments, directions, np.diff(jac, axis=0)):
            derivative = (np.eye(3) - np.outer(direction, direction)) @ difference / np.linalg.norm(segment)
            derivatives.append(derivative[:, dof])
        error = np.r_[(target_directions - directions).ravel(), regularizer @ (neutral - data.qpos[addresses])]
        update = np.linalg.lstsq(np.vstack([*derivatives, regularizer]), error, rcond=None)[0]
        data.qpos[addresses] = np.clip(data.qpos[addresses] + np.clip(update, -.18, .18), low, high)


def source_contact_targets(ts, targets):
    if len(ts) != 216 or not np.isclose(ts[0], 2.5, atol=.01) or not np.isclose(ts[-1], 9.667, atol=.01):
        raise ValueError("The observed flash-step contact windows are for original teaching video 2.50–9.70 s")
    contact = np.ones((len(targets), 2), dtype=bool)
    for opening, spread, follow, together, trailing in SOURCE_BEATS:
        contact[opening:spread] = False
        contact[follow:together, trailing] = False
    locked = targets.copy()
    for foot in range(2):
        boundaries = np.flatnonzero(np.diff(np.r_[False, contact[:, foot], False])).reshape(-1, 2)
        for start, end in boundaries:
            locked[start:end, foot, :2] = np.median(targets[start:end, foot, :2], axis=0)
    return locked, contact


def retarget(model, human, reference_style="previous"):
    data = mujoco.MjData(model)
    wheels = wheel_geometries(model)
    neutral = neutral_pose(model, data, wheels)
    neutral_wheels = data.geom_xpos[wheels].copy()
    # For a frontal fixed camera choose world (forward, left, up) = (-depth, image-right, -image-down).
    observed = reference_style != "previous"
    grounded = reference_style == "grounded-contact"
    width = .75 if observed else 1.25
    world = masked_smooth(human["person_xyz"], human["visibility"], width)[..., [2, 0, 1]] * [-1., 1., -1.]
    pixels = masked_smooth(human["pixels"], human["visibility"], width)
    fps = float(human["fps"])
    standing = max(3, round(.45 * fps))
    hips_pixel = pixels[:, [23, 24]].mean(axis=1)
    torso = world[:, [11, 12]].mean(axis=1) - world[:, [23, 24]].mean(axis=1)
    hip_across = world[:, 23] - world[:, 24]
    human_ankles = world[:, [27, 28]]
    ankle_pixels = pixels[:, [27, 28]]
    toe_pixels = pixels[:, [31, 32]]
    pixel_leg = np.median((ankle_pixels[:standing, :, 1] - hips_pixel[:standing, None, 1]))
    robot_leg = np.mean(data.xpos[[model.body(p + "_HIP_PITCH_Link").id for p in LEGS], 2]
                        - neutral_wheels[:, 2])
    scale_px = robot_leg / pixel_leg
    scale_3d = robot_leg / np.median(-human_ankles[:standing, :, 2])
    # Use the slowly changing floor line under the feet. A rolling maximum in
    # image coordinates follows shoe ground points, preserving brief lifts.
    toe_ground = gaussian_filter1d(maximum_filter1d(toe_pixels[:, :, 1].max(axis=1),
                                                   size=round(.54 * fps), mode="nearest"), 3.)
    lift = np.maximum((toe_ground[:, None] - toe_pixels[:, :, 1]) * scale_px - .010, 0.)
    lift_half = .019 / scale_px
    soft_contact = (toe_ground[:, None] - toe_pixels[:, :, 1]) < lift_half
    leg_joints = [jid(model, prefix, ("HIP_ROLL", "HIP_PITCH", "KNEE")) for prefix in LEGS]
    arm_joints = [jid(model, prefix, ("HIP_ROLL", "HIP_PITCH", "KNEE")) for prefix in ARMS]
    arm_bodies = [[model.body(f"{prefix}_{name}_Link").id for name in ("HIP_PITCH", "KNEE", "FOOT")]
                  for prefix in ARMS]
    data.qpos[:] = neutral
    poses, wheel_positions, requested, clearances = [], [], [], []
    neutral_lateral = hips_pixel[:standing, 0].mean()
    neutral_vertical = (toe_ground[:standing] - hips_pixel[:standing, 1]).mean()
    neutral_ankles = ankle_pixels[:standing, :, 0].mean(axis=0)
    neutral_depth = human_ankles[:standing, :, 0].mean(axis=0)
    neutral_yaw = np.mean(np.arctan2(-hip_across[:standing, 0], hip_across[:standing, 1]))
    neutral_lean = np.mean(torso[:standing, :2] / torso[:standing, 2:3], axis=0)
    all_targets = np.repeat(neutral_wheels[None], len(world), axis=0)
    all_targets[:, :, 0] += (scale_3d if observed and not grounded else .42 * scale_3d) * (human_ankles[:, :, 0] - neutral_depth)
    all_targets[:, :, 1] += (ankle_pixels[:, :, 0] - neutral_ankles) * scale_px
    wheel_bases = all_targets[:, :, 2].copy()
    if observed:
        all_targets, soft_contact = source_contact_targets(human["source_time"], all_targets)
        lift[soft_contact] = 0.
    all_targets[:, :, 2] = wheel_bases + lift
    for t, points in enumerate(world):
        lean = torso[t, :2] / max(torso[t, 2], .10) - neutral_lean
        yaw = np.arctan2(-hip_across[t, 0], hip_across[t, 1]) - neutral_yaw
        if observed:
            body_roll = np.arctan2(-lean[1], 1.)
            body_pitch = np.arctan2(lean[0], 1.) if not grounded else .42 * lean[0]
        else:
            yaw = np.clip(yaw, -.23, .23)
            body_roll = np.clip(-.76 * lean[1], -.28, .28)
            body_pitch = np.clip(.42 * lean[0], -.15, .15)
        body = Rotation.from_euler("zyx", [yaw, body_pitch, body_roll]) * UPRIGHT
        data.qpos[3:7] = body.as_quat(scalar_first=True)
        data.qpos[0] = 0.
        data.qpos[1] = (hips_pixel[t, 0] - neutral_lateral) * scale_px
        height = ((toe_ground[t] - hips_pixel[t, 1]) - neutral_vertical) * scale_px
        data.qpos[2] = neutral[2] + (height if observed else np.clip(height, -.12, .03))
        targets = all_targets[t].copy()
        for i, joints in enumerate(leg_joints):
            fit_leg(model, data, joints, wheels[i], targets[i], neutral[model.jnt_qposadr[joints]])
        if grounded:
            fit_wheel_pair(model, data, leg_joints, wheels, targets, lift[t], soft_contact[t], neutral)
        elif observed:
            mujoco.mj_kinematics(model, data)
            targets[:, 2] = data.geom_xpos[wheels, 2] - wheel_clearance(model, data, wheels) + lift[t]
            for i, joints in enumerate(leg_joints):
                fit_leg(model, data, joints, wheels[i], targets[i], neutral[model.jnt_qposadr[joints]])
        for i, landmark_ids in enumerate(((11, 13, 15), (12, 14, 16))):
            vectors = np.diff(points[list(landmark_ids)], axis=0)
            directions = np.array([unit(vector) for vector in vectors])
            joints = arm_joints[i]
            fit_arm(model, data, arm_bodies[i], joints, directions, neutral[model.jnt_qposadr[joints]])
        mujoco.mj_forward(model, data)
        # Grounding is applied to the kinematic reference only. The simulated
        # free base below is set at reset, then moves solely by contact dynamics.
        data.qpos[2] += lift[t].min() - wheel_clearance(model, data, wheels).min()
        mujoco.mj_forward(model, data)
        poses.append(data.qpos.copy())
        wheel_positions.append(data.geom_xpos[wheels].copy())
        requested.append(targets)
        clearances.append(wheel_clearance(model, data, wheels))
    return dict(poses=np.array(poses), wheels=np.array(wheel_positions), targets=np.array(requested),
                clearance=np.array(clearances), human_projected_contact=soft_contact, fps=fps,
                source_time=human["source_time"].copy(), scale_px=scale_px, scale_3d=scale_3d,
                neutral_pose=neutral, reference_style=reference_style)


def add_wheel_sensors():
    spec = mujoco.MjSpec.from_file(str(MODEL))
    for name in WHEEL_NAMES:
        body = spec.body(name + "_Link")
        wheel = next(geom for geom in body.geoms if geom.type == mujoco.mjtGeom.mjGEOM_CYLINDER)
        wheel.name = name + "_collision"
        spec.add_sensor(name=name + "_position", type=mujoco.mjtSensor.mjSENS_FRAMEPOS,
                        objtype=mujoco.mjtObj.mjOBJ_GEOM, objname=wheel.name)
    return spec.compile()


def configure_servos(model, controller="refined"):
    model.opt.timestep = DT
    wheel = np.array([model.actuator(name).id for name in WHEEL_NAMES])
    joint = np.setdiff1d(np.arange(model.nu), wheel)
    kp = np.tile([50., 70., 68.], 4)
    kd = np.tile([2.9, 3.0, 3.2], 4)
    if controller != "initial":
        kp[:6] = np.tile([24., 40., 24.], 2)
        kd[:6] = np.tile([.66, 1.35, .73], 2)
    model.actuator_ctrllimited[joint] = False
    model.actuator_biastype[joint] = mujoco.mjtBias.mjBIAS_AFFINE
    model.actuator_gainprm[joint, 0] = kp
    model.actuator_biasprm[joint, 1] = -kp
    model.actuator_biasprm[joint, 2] = -kd
    return wheel, joint, kd / kp


def up_vector(qpos):
    w, x, y, z = np.moveaxis(qpos[..., 3:7], -1, 0)
    return np.stack([1 - 2 * (y*y + z*z), 2 * (x*y + w*z), 2 * (x*z - w*y)], axis=-1)


def torque_seed(data, current_goal, neutral_pitch):
    upright = up_vector(data.qpos)
    tilt = np.arctan2(upright[0], upright[2]) - neutral_pitch
    x_error = data.qpos[0] - current_goal[0]
    tau = (35 * tilt + 12 * data.qvel[4] + 9 * x_error + 10 * data.qvel[0]) / 2
    return float(np.clip(tau, -8., 8.))


def simulate(model, ref, samples, seed, controller):
    wheel_tracking = controller in {"wheel-tracking", "support-tracking"}
    support_tracking = controller == "support-tracking"
    wheel, joint, derivative_gain = configure_servos(model, controller)
    floor = model.geom("floor").id
    wheel_bodies = {model.body(name + "_Link").id for name in WHEEL_NAMES}
    qids = model.jnt_qposadr[model.actuator_trnid[joint, 0]]
    data = mujoco.MjData(model)
    data.qpos[:] = ref["poses"][0]
    mujoco.mj_forward(model, data)
    neutral_pitch = np.arctan2(*up_vector(ref["neutral_pose"])[[0, 2]])
    fps = float(ref["fps"])
    source_times = np.arange(len(ref["poses"])) / fps
    spline = CubicSpline(source_times, ref["poses"], bc_type="clamped")
    if wheel_tracking:
        wheel_spline = CubicSpline(source_times, ref["wheels"], bc_type="clamped")
        wheel_sensor = np.array([model.sensor(name + "_position").adr[0] for name in WHEEL_NAMES])
        wheel_xyz = wheel_sensor[:, None] + np.arange(3)
    duration = len(source_times) / fps + SETTLE
    horizon = 13
    interval_steps = round(PERIOD / DT)
    steps = interval_steps * horizon
    rollout_times = DT * np.arange(1, steps + 1)
    rng = np.random.default_rng(seed)
    state_type = mujoco.mjtState.mjSTATE_FULLPHYSICS
    nstate = mujoco.mj_stateSize(model, state_type)
    state = np.empty(nstate)
    states = np.empty((samples, steps, nstate))
    sensors = np.empty((samples, steps, model.nsensordata))
    models = [model] * samples
    sim_data = [mujoco.MjData(model) for _ in range(4)]
    plan = np.zeros((horizon, model.nu))
    scale = np.array([.017, .035, .04, .017, .035, .04, .17, .13, .13, 1.8, .17, .13, .13, 1.8])
    if controller != "initial":
        scale[:6] *= .75
    last_action = np.zeros(model.nu)
    poses, velocities, torques, contacts, controls = [data.qpos.copy()], [], [], [], []
    fall_time = None
    wall_start = time.perf_counter()
    with rollout.Rollout(nthread=len(sim_data)) as planner:
        for cycle in range(round(duration / PERIOD)):
            sample_times = np.clip(data.time + rollout_times, 0., source_times[-1])
            targets = spline(sample_times)
            target_speed = spline(sample_times, 1)
            nominal = np.zeros((steps, model.nu))
            nominal[:, joint] = targets[:, qids] + derivative_gain * target_speed[:, qids]
            if cycle == 0:
                plan[:, wheel] = torque_seed(data, targets[0], neutral_pitch)
            mujoco.mj_getState(model, data, state, state_type)
            initial = np.tile(state, (samples, 1))
            target = targets[interval_steps - 1::interval_steps]
            velocity = target_speed[interval_steps - 1::interval_steps, :3]
            if wheel_tracking:
                target_times = sample_times[interval_steps - 1::interval_steps]
                target_wheel = wheel_spline(target_times)
                wheel_speed = np.linalg.norm(wheel_spline(target_times, 1), axis=-1).max(axis=-1)
                moving = wheel_speed / (wheel_speed + .26)
                blend = np.linspace(0, 1, interval_steps, endpoint=True)[:, None]
            braking = np.clip((data.time + rollout_times[interval_steps - 1::interval_steps]
                               - source_times[-1]) / SETTLE, 0., 1.)
            scale_now = scale.copy()
            if data.time > source_times[-1]:
                scale_now *= .6
            winning_cost = np.inf
            for _ in range(3):
                noise = rng.normal(size=(samples, horizon, model.nu))
                noise = gaussian_filter1d(noise, 1.2, axis=1, mode="nearest")
                noise += rng.normal(size=(samples, 1, model.nu)) * .52
                amplitude = (.3 + .7 * moving[:, None]) * scale_now if wheel_tracking else scale_now
                candidates = plan + amplitude * noise
                candidates[0] = plan
                trial_control = np.repeat(candidates, interval_steps, axis=1) + nominal[None, :, :]
                if wheel_tracking:
                    trial_control[:, :interval_steps] = (nominal[None, :interval_steps]
                                                         + (1 - blend) * last_action
                                                         + blend * candidates[:, 0:1])
                planner.rollout(models, sim_data, initial, np.ascontiguousarray(trial_control),
                                skip_checks=True, nstep=steps, state=states, sensordata=sensors)
                future = states[:, interval_steps - 1::interval_steps, 1:]
                q = future[..., :model.nq]
                v = future[..., model.nq:]
                pos_err = (q[..., :3] - target[:, :3]) * [4., 5., 5.]
                pose_error = 1 - np.einsum("ijk,jk->ij", q[..., 3:7], target[:, 3:7]) ** 2
                dof_err = q[..., qids] - target[:, qids]
                stage = (10 * np.sum(pos_err**2, axis=-1) + 145 * np.maximum(pose_error, 0.)
                         + 2.0 * np.sum((v[..., :3] - velocity[None])**2, axis=-1)
                         + 4. * np.sum(dof_err[..., :6]**2, axis=-1)
                         + 1.4 * np.sum(dof_err[..., 6:]**2, axis=-1)
                         + .07 * np.sum(v[..., 3:6]**2, axis=-1)
                         + 100 * np.square(np.maximum(.55 - q[..., 2], 0.)))
                if controller != "initial":
                    stage += braking * (32. * np.sum(v[..., :3]**2, axis=-1)
                                        + 1.6 * np.sum(v[..., 3:6]**2, axis=-1))
                if wheel_tracking:
                    future_wheel = sensors[:, interval_steps - 1::interval_steps, :][..., wheel_xyz]
                    wheel_error = future_wheel - target_wheel
                    axis_weights = [0.30, 1., 1.35] if support_tracking else [1., 1., 1.]
                    stage += (140. if support_tracking else 250.) * np.sum((wheel_error * axis_weights)**2, axis=(2, 3))
                    stage += 10. * (1 - moving) * np.sum((v[..., :3] - velocity[None])**2, axis=-1)
                    if support_tracking:
                        stage += 45. * (q[..., 0] - target[:, 0])**2 + 14. * v[..., 0]**2
                cost = stage @ np.linspace(1., 1.9, horizon)
                cost += .008 * np.sum(candidates[..., wheel]**2, axis=(1, 2))
                elite = np.argpartition(cost, 8)[:8]
                best = elite[np.argmin(cost[elite])]
                if cost[best] < winning_cost:
                    winning_cost = cost[best]
                    winner = candidates[best].copy()
                plan = .72 * winner + .28 * np.mean(candidates[elite], axis=0)
                scale_now *= .61

            residual = (1 - blend) * last_action + blend * winner[0] if wheel_tracking else winner[0]
            for cmd in nominal[:interval_steps] + residual:
                data.ctrl[:] = cmd
                mujoco.mj_step(model, data)
                poses.append(data.qpos.copy())
                velocities.append(data.qvel.copy())
                controls.append(cmd.copy())
                torques.append(data.actuator_force.copy())
                supporting = set()
                for contact in data.contact[:data.ncon]:
                    if contact.efc_address >= 0 and floor in contact.geom:
                        other = contact.geom[1] if contact.geom[0] == floor else contact.geom[0]
                        supporting.add(int(model.geom_bodyid[other]))
                contacts.append([len(supporting & wheel_bodies), bool(supporting - wheel_bodies)])
                if supporting - wheel_bodies or up_vector(data.qpos)[2] < .56 or data.qpos[2] < .32:
                    fall_time = float(data.time)
                    break
            if cycle % 25 == 24 or fall_time is not None:
                print(f"Advanced {data.time:.2f}/{duration:.2f} s; cost {winning_cost:.1f}", flush=True)
            if fall_time is not None:
                break
            last_action = winner[0].copy()
            plan = np.vstack((winner[1:], .65 * winner[-1]))

    arrays = dict(qpos=np.array(poses), qvel=np.array(velocities), torque_nm=np.array(torques),
                  contact=np.array(contacts), control=np.array(controls), dt=DT)
    qpos, speed, contact = arrays["qpos"], arrays["qvel"], arrays["contact"]
    duration_ref = len(source_times) / fps
    sample_count = len(speed)
    reference_alignment = spline(np.minimum(np.arange(sample_count + 1) * DT, source_times[-1]))
    pelvic_error = np.linalg.norm(qpos[:, :3] - reference_alignment[:, :3], axis=-1)
    joint_error = np.rad2deg(qpos[:, qids] - reference_alignment[:, qids])
    tail, peak = max(1, round(.25 / DT)), np.abs(arrays["torque_nm"])
    torque_limit = np.minimum(model.actuator_forcerange[:, 1], model.jnt_actfrcrange[model.actuator_trnid[:, 0], 1])
    tilt = np.rad2deg(np.arccos(np.clip(up_vector(qpos)[:, 2], -1., 1.)))
    terminal_speed = float(np.linalg.norm(speed[-tail:, :3], axis=-1).mean())
    metrics = dict(
        mode="free-base motor-only sampled MPC", controller=controller,
        fall_time_s=fall_time, simulated_s=float(data.time),
        reference_duration_s=duration_ref, wall_s=time.perf_counter() - wall_start, seed=seed,
        state_steps=sample_count, physics_timestep_s=DT, control_interval_s=PERIOD, horizon_s=horizon * PERIOD,
        candidates_per_refinement=samples, refinements=3, no_base_wrench=True, initial_pose_only=True,
        original_collision_geometry=True, peak_motor_torque_nm=float(peak.max()),
        torque_saturation_steps=int((peak >= torque_limit - 1e-6).any(axis=-1).sum()),
        nonwheel_floor_steps=int(np.count_nonzero(contact[:, 1])),
        both_wheels_grounded_steps=int(np.count_nonzero(contact[:, 0] == 2)),
        one_wheel_grounded_steps=int(np.count_nonzero(contact[:, 0] == 1)),
        no_wheel_grounded_steps=int(np.count_nonzero(contact[:, 0] == 0)),
        end_both_wheels_grounded_fraction=float((contact[-tail:, 0] == 2).mean()),
        end_mean_body_speed_mps=terminal_speed, max_body_tilt_deg=float(tilt.max()),
        lateral_reference_span_m=float(np.ptp(ref["poses"][:, 1])), lateral_actual_span_m=float(np.ptp(qpos[:, 1])),
        lateral_tracking_rms_m=float(np.sqrt(np.mean((qpos[:, 1] - reference_alignment[:, 1])**2))),
        root_tracking_rms_m=float(np.sqrt(np.mean(pelvic_error**2))),
        nonwheel_joint_tracking_rms_deg=float(np.sqrt(np.mean(joint_error**2))),
        passed_full_duration=fall_time is None and data.time >= duration_ref,
    )
    return arrays, metrics


def render(model, poses, fps, path, subtitle):
    width, height = 960, 540
    model.vis.global_.offwidth, model.vis.global_.offheight = width, height
    scene = mujoco.MjData(model)
    camera = mujoco.MjvCamera()
    camera.distance = 1.95
    camera.azimuth = 157
    camera.elevation = -13
    camera.lookat[:] = [*poses[:, :2].mean(axis=0), .45]
    option = mujoco.MjvOption()
    option.geomgroup[0] = 0
    model.geom_group[model.geom("floor").id] = 2
    title = ("drawbox=x=0:y=0:w=iw:h=64:color=0x142430@0.95:t=fill,"
             "drawtext=text='PRIMEBOT T1 PRO / SHANSHENBU':x=24:y=10:fontsize=22:fontcolor=white,"
             f"drawtext=text='{subtitle}':x=24:y=37:fontsize=15:fontcolor=0xb6cde0")
    command = [imageio_ffmpeg.get_ffmpeg_exe(), "-loglevel", "error", "-y", "-f", "rawvideo", "-pixel_format", "rgb24",
               "-video_size", f"{width}x{height}", "-framerate", str(round(fps)), "-i", "-", "-vf", title,
               "-c:v", "libx264", "-pix_fmt", "yuv420p", "-movflags", "+faststart", str(path)]
    with mujoco.Renderer(model, height, width) as renderer, subprocess.Popen(command, stdin=subprocess.PIPE) as ffmpeg:
        for pose in poses:
            scene.qpos[:] = pose
            mujoco.mj_forward(model, scene)
            renderer.update_scene(scene, camera, option)
            ffmpeg.stdin.write(renderer.render().tobytes())
        ffmpeg.stdin.close()
        if ffmpeg.wait():
            raise RuntimeError(f"FFmpeg could not encode {path}")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("landmarks", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("--reference-only", action="store_true")
    parser.add_argument("--no-video", action="store_true")
    parser.add_argument("--samples", type=int, default=96)
    parser.add_argument("--seed", type=int, default=115)
    parser.add_argument("--controller", choices=("refined", "initial", "wheel-tracking", "support-tracking"), default="refined")
    parser.add_argument("--reference-style", choices=("previous", "observed-contact", "grounded-contact"), default="previous")
    args = parser.parse_args()
    if args.samples < 9:
        parser.error("--samples must be at least 9")
    args.output.mkdir(parents=True, exist_ok=True)
    model = (add_wheel_sensors() if args.controller in {"wheel-tracking", "support-tracking"}
             else mujoco.MjModel.from_xml_path(str(MODEL)))
    with np.load(args.landmarks) as human:
        reference = retarget(model, human, args.reference_style)
    np.savez_compressed(args.output / "reference.npz", **reference)
    fps = float(reference["fps"])
    limits = model.jnt_range[1:]
    qpos = reference["poses"][:, 7:]
    if not np.isfinite(qpos).all() or (qpos < limits[:, 0]).any() or (qpos > limits[:, 1]).any():
        raise ValueError("The kinematic reference violates the compiled model's joint limits")
    errors = np.linalg.norm(reference["wheels"] - reference["targets"], axis=-1)
    receipt = dict(model=str(MODEL.relative_to(ROOT)), reference_frames=len(reference["poses"]),
                   input_source="human teaching video only", reference_fps=fps, reference_duration_s=len(qpos) / fps,
                   first_source_s=float(reference["source_time"][0]), last_source_s=float(reference["source_time"][-1]),
                   kinematic_reference=True, reference_style=args.reference_style, joint_limit_violations=0,
                   reference_wheel_center_ik_rms_m=float(np.sqrt(np.mean(errors**2))),
                   reference_lateral_span_m=float(np.ptp(reference["poses"][:, 1])),
                   reference_max_wheel_clearance_m=float(reference["clearance"].max()),
                   camera_scale_estimated_m_per_px=float(reference["scale_px"]),
                   camera_depth_assumption="fixed frontal camera, hip-local monocular depth, no metric world-depth calibration")
    if not args.no_video:
        render(model, reference["poses"], fps, args.output / "kinematic-reference.mp4",
               "HUMAN LANDMARKS / KINEMATIC REFERENCE")
    if not args.reference_only:
        evolution, physics = simulate(model, reference, args.samples, args.seed, args.controller)
        np.savez_compressed(args.output / "physics.npz", **evolution)
        if not args.no_video:
            frames = max(1, round(physics["simulated_s"] * fps))
            index = np.rint(np.arange(frames) / (fps * DT)).astype(int)
            render(model, evolution["qpos"][index], fps, args.output / "free-base-physics.mp4",
                   "FREE-BASE PHYSICS / MOTOR CONTROL ONLY")
        receipt["physics"] = physics
    (args.output / "receipt.json").write_text(json.dumps(receipt, indent=2) + "\n", encoding="utf-8")
    print(json.dumps(receipt, indent=2))


if __name__ == "__main__":
    main()
