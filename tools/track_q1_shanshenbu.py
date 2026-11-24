"""Track the Q1 Shanshenbu reference with sampled MPC and free-base MuJoCo physics."""

from __future__ import annotations

import argparse
import json
import time
from pathlib import Path

import mujoco
import numpy as np
from mujoco import rollout
from scipy.interpolate import CubicSpline
from scipy.spatial.transform import Rotation

from simulate_q1_shanshenbu import FPS, Q1_MODEL, feet, render


CONTROL_INTERVAL = 0.04
PHYSICS_TIMESTEP = 0.002
HORIZON = 10
SAMPLES = 112
REFINEMENTS = 3
WORKERS = 8
SETTLE_TIME = 0.8
KP = np.r_[np.tile([70., 65., 45., 80., 60., 50.], 2), 80., 54., np.repeat(35., 8)]
KD = np.r_[np.tile([3., 2.8, 1.5, 3., 2.4, 1.8], 2), 3.5, 2., np.repeat(1.3, 8)]
SAMPLE_SCALE = np.r_[np.tile([.15, .12, .09, .18, .16, .13], 2), .085, .08, np.repeat(.075, 8)]
POSTURE_WEIGHT = np.r_[np.repeat(.7, 12), np.repeat(1., 2), np.repeat(1.2, 8)]


def configure_servos(model):
    model.opt.timestep = PHYSICS_TIMESTEP
    # Gains and sampling scales are in the official XML's motor order. The PD
    # actuator law is evaluated at every physics step, including in each rollout.
    expected = [f"motor_{side}_{joint}" for side in ("left", "right")
                for joint in ("hip_pitch", "hip_roll", "hip_yaw", "knee", "ankle_pitch", "ankle_roll")]
    expected += ["motor_waist_roll", "motor_waist_yaw"]
    expected += [f"motor_{side}_{joint}" for side in ("left", "right")
                 for joint in ("shoulder_pitch", "shoulder_roll", "shoulder_yaw", "elbow")]
    if [model.actuator(i).name for i in range(model.nu)] != expected:
        raise ValueError("Q1 motor order differs from the controller gains")
    model.actuator_forcerange[:] = model.actuator_ctrlrange
    model.actuator_forcelimited[:] = True
    model.actuator_ctrllimited[:] = False
    model.actuator_biastype[:] = mujoco.mjtBias.mjBIAS_AFFINE
    model.actuator_gainprm[:, 0] = KP
    model.actuator_biasprm[:, 1] = -KP
    model.actuator_biasprm[:, 2] = -KD


def trajectory_cost(states, candidates, expected, expected_velocity, settling, last, actuator_qpos, nq):
    pose = states[:, :, 1:nq + 1]
    velocity = states[:, :, nq + 1:]
    root_error = pose[:, :, :3] - expected[:, :3]
    root_velocity_error = velocity[:, :, :3] - expected_velocity[:, :3]
    quaternion_dot = np.sum(pose[:, :, 3:7] * expected[:, 3:7], axis=2)
    joint_error = (pose[:, :, actuator_qpos] - expected[:, actuator_qpos]) * POSTURE_WEIGHT
    delta = np.diff(candidates, axis=1, prepend=np.broadcast_to(last, (SAMPLES, 1, len(last))))
    cost = (
        48 * np.sum((root_error * [2., 2., 3.]) ** 2, axis=2)
        + (.4 + 12 * settling) * np.sum(root_velocity_error ** 2, axis=2)
        + 28 * (1 - np.minimum(quaternion_dot ** 2, 1.))
        + (.015 + .3 * settling) * np.sum(velocity[:, :, 3:6] ** 2, axis=2)
        + .025 * settling * np.sum(velocity[:, :, 6:] ** 2, axis=2)
        + .5 * np.sum(joint_error ** 2, axis=2)
        + .1 * np.sum(candidates ** 2, axis=2)
        + (.24 + 2 * settling) * np.sum(delta ** 2, axis=2)
    )
    return cost @ np.linspace(1., 1.6, HORIZON)


def report_air_intervals(contacts, dt):
    # Ignore isolated changes of solver contact state shorter than 30 ms.
    airborne = ~contacts.any(axis=1)
    edges = np.flatnonzero(np.diff(np.r_[False, airborne, False]))
    return [[float(start * dt), float(end * dt)] for start, end in edges.reshape(-1, 2)
            if (end - start) * dt >= .030]


def simulate(model, reference, reference_sole_heights, seed, *, pose_cost=None, motor_seed=None):
    configure_servos(model)
    data = mujoco.MjData(model)
    foot_bodies = feet(model)
    floor = model.geom("floor").id
    pelvis = model.body("pelvis").id
    qpos_indices = model.jnt_qposadr[model.actuator_trnid[:, 0]]
    dt = model.opt.timestep
    substeps = round(CONTROL_INTERVAL / dt)
    horizon_steps = np.arange(HORIZON * substeps)
    state_type = mujoco.mjtState.mjSTATE_FULLPHYSICS
    state = np.empty(mujoco.mj_stateSize(model, state_type))
    samples_state = np.empty((SAMPLES, len(horizon_steps), len(state)))
    sample_sensors = np.empty((SAMPLES, len(horizon_steps), model.nsensordata))
    sample_data = [mujoco.MjData(model) for _ in range(WORKERS)]
    sample_models = [model] * SAMPLES
    rng = np.random.default_rng(seed)
    residual = np.zeros((HORIZON, model.nu))
    last = np.zeros(model.nu)

    # The source was estimated from video and floats millimetres above the floor
    # during standing. Remove up to 10 mm of that offset from the reference only.
    reference = reference.copy()
    reference[:, 2] -= np.minimum(reference_sole_heights.min(axis=1), .010)
    reference_times = np.arange(len(reference)) / FPS
    spline = CubicSpline(reference_times, reference, bc_type="clamped")
    data.qpos[:] = reference[0]
    mujoco.mj_forward(model, data)
    poses = [data.qpos.copy()]
    speeds = []
    torques = []
    commands = []
    contacts = []
    first_fall = None
    motion_duration = len(reference) / FPS
    run_start = time.perf_counter()
    control_cycles = round((motion_duration + SETTLE_TIME) / CONTROL_INTERVAL)

    with rollout.Rollout(nthread=WORKERS) as solver:
        for cycle in range(control_cycles):
            times = data.time + (horizon_steps + .5) * dt
            query = np.minimum(times, reference_times[-1])
            expected = spline(query)
            expected_velocity = spline(query, 1)
            nominal = expected[:, qpos_indices] + KD / KP * expected_velocity[:, qpos_indices]
            if motor_seed is not None:
                motor_steps = cycle * substeps + horizon_steps
                nominal = motor_seed[np.minimum(motor_steps, len(motor_seed) - 1)]
            mujoco.mj_getState(model, data, state, state_type)
            initial = np.tile(state, (SAMPLES, 1))
            best_cost = np.inf
            end_of_interval = slice(substeps - 1, None, substeps)
            settling = np.clip((times[end_of_interval] - motion_duration) / .20, 0, 1)
            initial_scale = (1 - .78 * settling[:, None]) * SAMPLE_SCALE
            variance = initial_scale
            for _ in range(REFINEMENTS):
                noise = rng.normal(size=(SAMPLES, HORIZON, model.nu))
                noise[:, 1:] = .62 * noise[:, :-1] + .78 * noise[:, 1:]
                noise += .65 * rng.normal(size=(SAMPLES, 1, model.nu))
                candidates = residual + variance * noise
                candidates[0] = residual
                targets = nominal[None, :, :] + np.repeat(candidates, substeps, axis=1)
                solver.rollout(sample_models, sample_data, initial, np.ascontiguousarray(targets),
                               skip_checks=True, nstep=len(horizon_steps), state=samples_state,
                               sensordata=sample_sensors)
                cost = trajectory_cost(samples_state[:, end_of_interval], candidates,
                                       expected[end_of_interval], expected_velocity[end_of_interval],
                                       settling, last, qpos_indices, model.nq)
                if pose_cost is not None:
                    cost += pose_cost(sample_sensors[:, end_of_interval], query[end_of_interval])
                elite = np.argpartition(cost, 11)[:11]
                winner = elite[np.argmin(cost[elite])]
                if cost[winner] < best_cost:
                    best_cost = cost[winner]
                    best_plan = candidates[winner].copy()
                residual = .4 * best_plan + .6 * candidates[elite].mean(axis=0)
                variance = np.maximum(initial_scale * .3, variance * .66)

            for command in nominal[:substeps] + best_plan[0]:
                data.ctrl[:] = command
                mujoco.mj_step(model, data)
                poses.append(data.qpos.copy())
                speeds.append(data.qvel.copy())
                torques.append(data.actuator_force.copy())
                commands.append(command)
                floor_bodies = set()
                for contact in data.contact[:data.ncon]:
                    if contact.efc_address >= 0 and floor in contact.geom:
                        other = contact.geom[1] if contact.geom[0] == floor else contact.geom[0]
                        floor_bodies.add(model.geom_bodyid[other])
                contacts.append([*(body in floor_bodies for body in foot_bodies),
                                 bool(floor_bodies.difference(foot_bodies))])
                if first_fall is None and (data.qpos[2] < .24 or data.xmat[pelvis, 8] < .5):
                    first_fall = float(data.time)
            last = best_plan[0]
            residual = np.vstack([best_plan[1:], best_plan[-1] * .4])
            if (cycle + 1) % 25 == 0 or first_fall is not None:
                print(f"Physics {data.time:.2f}/{motion_duration + SETTLE_TIME:.2f} s, "
                      f"planning cost {best_cost:.3f}", flush=True)
            if first_fall is not None:
                break

    arrays = dict(qpos=np.asarray(poses), qvel=np.asarray(speeds), torque_nm=np.asarray(torques),
                  joint_target_rad=np.asarray(commands), floor_contact=np.asarray(contacts),
                  reference=reference, reference_fps=FPS, dt=dt)
    metrics = {"fall_time_s": first_fall, "simulated_s": round(float(data.time), 6),
               "wall_s": time.perf_counter() - run_start, "motion_duration_s": motion_duration,
               "physics_dt_s": dt, "control_interval_s": CONTROL_INTERVAL,
               "planning_horizon_s": HORIZON * CONTROL_INTERVAL, "rollout_samples": SAMPLES,
               "refinements": REFINEMENTS, "seed": seed, "sim_step_count": len(poses) - 1,
               "mujoco_version": mujoco.__version__, "base_inputs": 0}
    return arrays, metrics


def summarize(model, arrays, metrics):
    qpos = arrays["qpos"]
    qvel = arrays["qvel"]
    contacts = arrays["floor_contact"]
    dt = float(arrays["dt"])
    count = min(len(arrays["reference"]), int(len(qvel) * dt * FPS))
    indices = np.rint(np.arange(count) / (FPS * dt)).astype(int)
    reference = arrays["reference"][:count]
    root_error = np.linalg.norm(qpos[indices, :3] - reference[:, :3], axis=1)
    root_rotation = Rotation.from_quat(qpos[:, [4, 5, 6, 3]]).as_matrix()
    tilt = np.rad2deg(np.arccos(np.clip(root_rotation[:, 2, 2], -1., 1.)))
    last_window = round(.25 / dt)
    saturation = np.isclose(np.abs(arrays["torque_nm"]), model.actuator_forcerange[:, 1])
    metrics.update({
        "pelvis_position_rms_m": float(np.sqrt(np.mean(root_error ** 2))),
        "pelvis_position_max_error_m": float(root_error.max()),
        "joint_tracking_rms_deg": float(np.rad2deg(np.sqrt(np.mean((qpos[indices, 7:] - reference[:, 7:]) ** 2)))),
        "pelvis_tilt_max_deg": float(tilt.max()),
        "pelvis_height_min_m": float(qpos[:, 2].min()),
        "torque_saturation_step_count": int(saturation.any(axis=1).sum()),
        "peak_motor_torque_nm": float(np.abs(arrays["torque_nm"]).max()),
        "nonfoot_floor_contact_steps": int(contacts[:, 2].sum()),
        "air_intervals_s": report_air_intervals(contacts, dt),
        "end_both_feet_contact_fraction": float(contacts[-last_window:, :2].all(axis=1).mean()),
        "end_mean_pelvis_speed_mps": float(np.linalg.norm(qvel[-last_window:, :3], axis=1).mean()),
        "end_pelvis_tilt_deg": float(tilt[-1]),
    })
    return qpos[np.rint(np.arange(int(len(qvel) * dt * FPS)) / (FPS * dt)).astype(int)]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("reference", type=Path, help="trace.npz created by simulate_q1_shanshenbu.py")
    parser.add_argument("output", type=Path)
    parser.add_argument("--seed", type=int, default=71)
    parser.add_argument("--no-video", action="store_true")
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=True)
    model = mujoco.MjModel.from_xml_path(str(Q1_MODEL))
    with np.load(args.reference) as source:
        arrays, metrics = simulate(model, source["reference"], source["target_sole_height"], args.seed)
    frames = summarize(model, arrays, metrics)
    np.savez_compressed(args.output / "mpc_trace.npz", **arrays)
    result = json.dumps(metrics, indent=2)
    (args.output / "mpc_receipt.json").write_text(result + "\n", encoding="utf-8")
    print(result)
    if not args.no_video:
        subtitle = "FREE-BASE PHYSICS  |  MODEL PREDICTIVE CONTROL"
        render(model, frames, args.output / "q1_shanshenbu_physics.mp4", subtitle)


if __name__ == "__main__":
    main()
