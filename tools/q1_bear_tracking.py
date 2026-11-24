"""Express the demonstrated wrist approach and foot centers in Q1 task space."""

import mujoco
import numpy as np
from scipy.interpolate import CubicSpline

from simulate_q1_shanshenbu import FPS, Q1_MODEL, SIDES, SOLE_CENTER, feet, sole


def observed_wrist_approach(human, pixels, neutral_pixel_scale):
    disparity = pixels[:, 15] - pixels[:, 16]
    shoulder_width = np.linalg.norm(pixels[:, 11] - pixels[:, 12], axis=1)
    relative_gap = np.linalg.norm(disparity, axis=1) / shoulder_width
    arm_height = pixels[:, [11, 12], 1].mean(axis=1) - pixels[:, [15, 16], 1].max(axis=1)
    strength = np.clip(1.3 - relative_gap, 0., 1.) * np.clip(arm_height / 15., 0., 1.)
    # The fixed camera best observes the projected distance. MediaPipe supplies
    # relative sagittal order while both wrists are visibly approaching overhead.
    delta = np.c_[.46 * (human[:, 15, 0] - human[:, 16, 0]),
                  neutral_pixel_scale * disparity[:, 0], -neutral_pixel_scale * disparity[:, 1]]
    return strength, delta


def fit_wrist_approach(model, data, arm_joints, desired, strength):
    if strength <= 0.:
        return
    bodies = [model.body(f"{side}_wrist_yaw_link").id for side in SIDES]
    joints = np.concatenate(arm_joints)
    angles = model.jnt_qposadr[joints]
    dofs = model.jnt_dofadr[joints]
    lower, upper = model.jnt_range[joints].T
    anchor = data.qpos[angles].copy()
    regularizer = .075 * np.eye(len(angles))
    jac = np.empty((2, 3, model.nv))
    weight = np.sqrt(strength) * np.asarray([.5, 1.5, 1.])
    for _ in range(10):
        mujoco.mj_kinematics(model, data)
        mujoco.mj_comPos(model, data)
        for body, target in zip(bodies, jac, strict=True):
            mujoco.mj_jacBody(model, data, target, None, body)
        gap = data.xpos[bodies[0]] - data.xpos[bodies[1]]
        error = np.r_[(desired - gap) * weight, regularizer @ (anchor - data.qpos[angles])]
        matrix = np.vstack(((jac[0] - jac[1])[:, dofs] * weight[:, None], regularizer))
        delta = np.linalg.lstsq(matrix, error, rcond=None)[0]
        data.qpos[angles] = np.clip(data.qpos[angles] + np.clip(delta, -.16, .16), lower, upper)
        if np.linalg.norm(delta) < 1e-5:
            break


def sensed_model(*, palms=False):
    """Add only observations. Inertia, collisions and actuator limits stay in the original MJCF."""
    spec = mujoco.MjSpec.from_file(str(Q1_MODEL))
    for side in SIDES:
        foot = spec.body(f"{side}_ankle_roll_link")
        site = foot.add_site(name=f"{side}_bear_sole", pos=SOLE_CENTER,
                             size=[.001, .001, .001], rgba=[0., 0., 0., 0.])
        spec.add_sensor(name=f"{side}_bear_sole_position", type=mujoco.mjtSensor.mjSENS_FRAMEPOS,
                        objtype=mujoco.mjtObj.mjOBJ_SITE, objname=site.name)
        spec.add_sensor(name=f"{side}_bear_wrist_position", type=mujoco.mjtSensor.mjSENS_FRAMEPOS,
                        objtype=mujoco.mjtObj.mjOBJ_XBODY, objname=f"{side}_wrist_yaw_link")
        if palms:
            palm = spec.body(f"{side}_wrist_yaw_link").geoms[0]
            palm.name = f"{side}_bear_palm"
            spec.add_sensor(name=f"{side}_bear_palm_position", type=mujoco.mjtSensor.mjSENS_FRAMEPOS,
                            objtype=mujoco.mjtObj.mjOBJ_GEOM, objname=palm.name)
    return spec.compile()


def cartesian_tracking(model, ref, wrist_approach_strength):
    data = mujoco.MjData(model)
    foot_ids = feet(model)
    wrist_ids = [model.body(f"{side}_wrist_yaw_link").id for side in SIDES]
    sole_reference, wrist_reference = [], []
    for pose in ref:
        data.qpos[:] = pose
        mujoco.mj_kinematics(model, data)
        sole_reference.append([sole(data, body, SOLE_CENTER)[0] for body in foot_ids])
        wrist_reference.append(data.xpos[wrist_ids[0]] - data.xpos[wrist_ids[1]])
    time = np.arange(len(ref)) / FPS
    soles = CubicSpline(time, sole_reference, bc_type="clamped")
    wrists = CubicSpline(time, wrist_reference, bc_type="clamped")

    def sensor_indices(part):
        return np.array([model.sensor(f"{side}_bear_{part}_position").adr[0] + np.arange(3)
                         for side in SIDES])

    foot_indices = sensor_indices("sole")
    wrist_indices = sensor_indices("wrist")

    def evaluate(samples, query):
        foot_error = samples[:, :, foot_indices] - soles(query)
        positions = samples[:, :, wrist_indices]
        wrist_error = positions[:, :, 0] - positions[:, :, 1] - wrists(query)
        hand_weight = np.interp(query, time, wrist_approach_strength)
        errors = (38. * np.sum(foot_error**2, axis=(2, 3))
                  + 18. * hand_weight * np.sum(wrist_error**2, axis=2))
        return errors @ np.linspace(1., 1.6, len(query))

    return evaluate
