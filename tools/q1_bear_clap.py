"""Fit and physically verify the two overhead claps in the Q1 bear dance."""

import argparse
import json
from pathlib import Path

import mujoco
import numpy as np
from scipy.interpolate import CubicSpline
from scipy.optimize import least_squares

from q1_bear_imitation_sim import BLOCK_STEPS, plant, replay
from q1_bear_policy import TrainedController
from q1_bear_tracking import cartesian_tracking, sensed_model
from refine_q1_bear_motion import phase_tracking
from review_q1_bear_ppo import body_paths, sampled_poses
from simulate_q1_human_bear import render
from track_q1_shanshenbu import PHYSICS_TIMESTEP, simulate, summarize


CLAPS = (1.90, 3.33)
SIDES = ("left", "right")


def hand_boxes(model):
    return [np.flatnonzero(model.geom_bodyid == model.body(f"{side}_wrist_yaw_link").id) for side in SIDES]


def clap_pose(model, reference, spread):
    data = mujoco.MjData(model)
    data.qpos[:] = reference
    mujoco.mj_kinematics(model, data)
    palms = [ids[0] for ids in hand_boxes(model)]
    joints = model.actuator_trnid[14:, 0]
    coordinates = model.jnt_qposadr[joints]
    lower, upper = model.jnt_range[joints].T
    previous = data.qpos[coordinates].copy()
    torso = data.xmat[model.body("torso_link").id].reshape(3, 3).copy()
    center = data.xpos[model.body("head_link").id] + .14 * torso[:, 0] + [0., 0., .155]
    inward = np.array([-torso[:, 1], torso[:, 1]])

    def error(angles):
        data.qpos[coordinates] = angles
        mujoco.mj_kinematics(model, data)
        frame = data.geom_xmat[palms].reshape(2, 3, 3)
        normal = frame[:, :, 1] * np.array([[-1.], [1.]])
        points = data.geom_xpos[palms] + (model.geom_size[palms, 1] + .0015)[:, None] * normal
        return np.r_[3. * (points[0] - points[1] - spread * torso[:, 1]),
                     (points.mean(axis=0) - center), (.050 * (normal - inward)).ravel(),
                     (.022 * (frame[:, :, 0] - [.10, 0., .995])).ravel(), .005 * (angles - previous)]

    guessed = [-1.3, .3, 0., 1.0, -1.3, -.3, 0., 1.0]
    candidates = [least_squares(error, np.clip(guess, lower + 1.e-7, upper - 1.e-7),
                                bounds=(lower, upper), max_nfev=160) for guess in (previous, guessed)]
    return min(candidates, key=lambda result: result.cost).x


class WithClaps:
    def __init__(self, baseline, nominal, weights, arm_feedback):
        self.baseline, self.targets, self.weights = baseline, nominal, weights
        self.arm_feedback = arm_feedback

    def nominal(self, phase, micro):
        return self.targets[phase * BLOCK_STEPS + micro]

    def feedback(self, phase, error):
        correction = self.baseline.feedback(phase, error)
        correction[14:] *= 1. - self.weights[phase * BLOCK_STEPS] * (1. - self.arm_feedback)
        return correction


def arm_plan(model, trace, lead, attack, spread):
    dt = float(trace["dt"])
    poses = trace["qpos"]
    controls = trace["joint_target_rad"].copy()
    qvel = np.vstack((np.zeros(model.nv), trace["qvel"]))
    times = np.arange(len(poses)) * dt
    coordinates = model.jnt_qposadr[model.actuator_trnid[14:, 0]]
    dofs = model.jnt_dofadr[model.actuator_trnid[14:, 0]]
    overlay = np.zeros((len(poses), len(coordinates)))
    weights = np.zeros(len(poses))
    for clap in CLAPS:
        key = clap_pose(model, poses[round(clap / dt)], spread)
        center = clap - lead
        rise = np.clip((times - center + attack) / attack, 0., 1.)
        release = np.clip((center + .19 - times) / .16, 0., 1.)
        window = rise**2 * (3. - 2. * rise) * release**2 * (3. - 2. * release)
        overlay += window[:, None] * (key - poses[:, coordinates])
        weights += window
    overlay_vel = np.gradient(overlay, dt, axis=0)
    controls[:, 14:] += overlay[:-1] + (.8 / 35.) * overlay_vel[:-1]
    positions = poses[:-1:BLOCK_STEPS].copy()
    velocities = qvel[:-1:BLOCK_STEPS].copy()
    positions[:, coordinates] += overlay[:-1:BLOCK_STEPS]
    velocities[:, dofs] += overlay_vel[:-1:BLOCK_STEPS]
    return controls, weights, positions, velocities


def plan(model, trace, baseline, lead, attack, spread, arm_feedback):
    controls, weights, positions, velocities = arm_plan(model, trace, lead, attack, spread)
    actor = WithClaps(baseline, controls, weights, arm_feedback)
    return replay(model, positions, velocities, trace["reference"], len(controls), actor, "nominal")


def replan(model, trace, human, lead, attack, spread, seed):
    controls, weights, positions, _ = arm_plan(model, trace, lead, attack, spread)
    ref = human["reference"].copy()
    frame_times = np.arange(len(ref)) / 30.
    times = np.arange(len(positions)) * PHYSICS_TIMESTEP * BLOCK_STEPS
    weight = np.interp(frame_times, np.arange(len(weights)) * PHYSICS_TIMESTEP, weights)
    arm_path = CubicSpline(times, positions[:, -8:])(frame_times)
    ref[:, -8:] = (1. - weight[:, None]) * ref[:, -8:] + weight[:, None] * arm_path
    wrists = human["wrist_approach_strength"]
    tracking = cartesian_tracking(model, ref, np.pad(wrists, (0, len(ref) - len(wrists))))
    phase = phase_tracking(model, ref, len(controls), (2.25, 2.25, 1.8), .03, 1., 32.)
    palms = [model.geom(f"{side}_bear_palm").id for side in SIDES]
    sensor_ids = [model.sensor(f"{side}_bear_palm_position").adr[0] + np.arange(3) for side in SIDES]
    data = mujoco.MjData(model)
    targets = []
    for frame in ref:
        data.qpos[:] = frame
        mujoco.mj_kinematics(model, data)
        targets.append(data.geom_xpos[palms].copy())
    target = CubicSpline(frame_times, targets)

    def cost(samples, query):
        error = samples[:, :, sensor_ids] - target(query)
        gap = error[:, :, 0] - error[:, :, 1]
        nearby = sum(np.exp(-.5 * ((query - t) / .080)**2) for t in CLAPS)
        palm_cost = (195. * np.sum(gap**2, axis=2) + 80. * np.sum(error**2, axis=(2, 3))) * nearby
        return tracking(samples, query) + phase(samples, query) + palm_cost @ np.linspace(1., 1.6, len(query))

    result, _ = simulate(model, ref, human["target_sole_height"], seed, pose_cost=cost, motor_seed=controls)
    return result


def inspect(model, trace):
    data = mujoco.MjData(model)
    data.qpos[:] = trace["qpos"][0]
    mujoco.mj_forward(model, data)
    left, right = map(set, hand_boxes(model))
    active = np.zeros(len(trace["qvel"]))
    extra = 0
    for step, control in enumerate(trace["joint_target_rad"]):
        data.ctrl[:] = control
        mujoco.mj_step(model, data)
        for collision in range(data.ncon):
            contact = data.contact[collision]
            if contact.efc_address < 0:
                continue
            a, b = contact.geom
            if (a in left and b in right) or (a in right and b in left):
                force = np.empty(6)
                mujoco.mj_contactForce(model, data, collision, force)
                active[step] += max(force[0], 0.)
            elif (a in left or b in left or a in right or b in right):
                extra += 1
        if not np.allclose(data.qpos, trace["qpos"][step + 1], atol=1.e-10, rtol=0.):
            raise RuntimeError("Independent motor replay did not reproduce the recorded trajectory")
    dt = model.opt.timestep
    ranges = np.flatnonzero(np.diff(np.r_[False, active > .5, False])).reshape(-1, 2)
    events = [{"start_s": round(float(i * dt), 4), "end_s": round(float(j * dt), 4),
               "peak_normal_n": round(float(active[i:j].max()), 2)} for i, j in ranges]
    return {"palm_contact_intervals": events, "other_hand_contacts": extra,
            "normal_force_n": active, "replayed_steps": len(active)}


def evaluate(model, trace, human):
    result = inspect(model, trace)
    frames = sampled_poses(trace["qpos"], float(trace["dt"]), np.arange(len(human["source_times"])) / 30.)
    soles, _ = body_paths(model, frames)
    reference, _ = body_paths(model, human["reference"][:len(frames)])
    matches = (soles[:, 0, 1] < soles[:, 1, 1]) & (reference[:, 0, 1] < reference[:, 1, 1])
    result["matched_cross_frames"] = int(matches.sum())
    result["sole_rms_m"] = float(np.sqrt(np.mean(np.sum((soles - reference)**2, axis=-1))))
    summarize(model, trace, result)
    return result


def render_with_hands(model, trace, path, label, *, start=0., end=None, capture_fps=60, playback_fps=60):
    for hands in hand_boxes(model):
        model.geom_group[hands] = 1
    dt = float(trace["dt"])
    duration = len(trace["qvel"]) * dt if end is None else end
    frames = sampled_poses(trace["qpos"], dt, start + np.arange(round((duration - start) * capture_fps)) / capture_fps)
    render(model, frames, path, label, fps=playback_fps)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("teacher", type=Path)
    parser.add_argument("feedback", type=Path)
    parser.add_argument("reference", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("--mpc", action="store_true")
    parser.add_argument("--seed", type=int, default=71)
    parser.add_argument("--spread", type=float, default=.008)
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=True)
    model = sensed_model(palms=True) if args.mpc else plant()
    with np.load(args.teacher) as trace, np.load(args.feedback) as file, np.load(args.reference) as human:
        baseline = TrainedController(file)
        trials = []
        best_key = None
        variants = ((.022, .26, .012, .5), (.038, .27, .012, .4), (.052, .25, .012, .4),
                    (.044, .27, .002, .4), (.035, .30, .002, .35), (.030, .31, .022, .7))
        if args.mpc:
            variants = ((.04, .27, args.spread, args.seed),)
        for settings in variants:
            trial = replan(model, trace, human, *settings) if args.mpc else plan(model, trace, baseline, *settings)
            stats = evaluate(model, trial, human)
            touched = stats.pop("normal_force_n")
            hits = [min((abs(event["start_s"] - t) for event in stats["palm_contact_intervals"]), default=1.)
                    for t in CLAPS]
            passes = int(sum(error <= .09 for error in hits))
            stable = (stats["nonfoot_floor_contact_steps"] == 0 and stats["pelvis_tilt_max_deg"] < 35
                      and stats["end_both_feet_contact_fraction"] >= .95 and len(trial["qvel"]) == 2800)
            key = (stable, passes, -stats["other_hand_contacts"], stats["matched_cross_frames"], -sum(hits))
            stats.update(settings=settings, near_clap_count=passes, stable=stable)
            trials.append(stats)
            print(key, stats["palm_contact_intervals"], flush=True)
            if best_key is None or key > best_key:
                best_key, chosen, result, force = key, trial, stats, touched
        np.savez_compressed(args.output / "clap-teacher.npz", **chosen, palm_normal_force_n=force)
        (args.output / "clap-verification.json").write_text(
            json.dumps({"selected": result, "trials": trials}, indent=2) + "\n", encoding="utf-8")
        render_with_hands(model, chosen, args.output / "q1-bear-claps.mp4",
                          "FREE-BASE PHYSICS  /  OVERHEAD CLAPS")


if __name__ == "__main__":
    main()
