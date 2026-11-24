"""Review Q1 PPO or MPC traces against the human-derived foot and wrist paths."""

import argparse
import json
from pathlib import Path

import mujoco
import numpy as np
from scipy.spatial.transform import Rotation, Slerp

from simulate_q1_human_bear import render
from simulate_q1_shanshenbu import FPS, Q1_MODEL, SIDES, SOLE_CENTER, feet, sole


def ordered_poses(model, trace):
    if "joint_names" not in trace:
        return trace["qpos"]
    names = [name.removeprefix("robot/") for name in trace["joint_names"]]
    addresses = dict(zip(names, trace["qpos_addresses"], strict=True))
    columns = np.arange(model.nq)
    for joint in range(1, model.njnt):
        address = model.jnt_qposadr[joint]
        columns[address] = addresses[model.joint(joint).name]
    return trace["qpos"][:, columns]


def sampled_poses(poses, dt, time):
    times = np.arange(len(poses)) * dt
    time = np.minimum(time, times[-1])
    values = np.stack([np.interp(time, times, column) for column in poses.T], axis=1)
    quats = Rotation.from_quat(poses[:, [4, 5, 6, 3]])
    values[:, [4, 5, 6, 3]] = Slerp(times, quats)(time).as_quat()
    return values


def body_paths(model, poses):
    data = mujoco.MjData(model)
    ankles = feet(model)
    wrists = [model.body(f"{side}_wrist_yaw_link").id for side in SIDES]
    foot_positions, wrist_positions = [], []
    for pose in poses:
        data.qpos[:] = pose
        mujoco.mj_kinematics(model, data)
        foot_positions.append([sole(data, foot, SOLE_CENTER)[0] for foot in ankles])
        wrist_positions.append(data.xpos[wrists].copy() - pose[:3])
    return np.asarray(foot_positions), np.asarray(wrist_positions)


def rms(error):
    return float(np.sqrt(np.mean(np.sum(error**2, axis=-1))))


def review(model, path, reference, make_video):
    with np.load(path, allow_pickle=False) as trace:
        dt = float(trace["dt"])
        poses = ordered_poses(model, trace)
        contact = trace["floor_contact"] if "floor_contact" in trace else None
        if contact is not None and "joint_names" not in trace:
            # The MPC trace stores left, right, then non-foot contact.
            contact = contact[:, [2, 0, 1]]
    duration = dt * (len(poses) - 1)
    count = len(reference["source_times"])
    clip = sampled_poses(poses, dt, np.arange(count) / FPS)
    actual_feet, actual_wrists = body_paths(model, clip)
    target_feet, target_wrists = body_paths(model, reference["reference"][:count])
    rotations = Rotation.from_quat(poses[:, [4, 5, 6, 3]]).as_matrix()
    tilt = np.rad2deg(np.arccos(np.clip(rotations[:, 2, 2], -1.0, 1.0)))
    fall = np.flatnonzero((poses[:, 2] < 0.23) | (tilt > 60.0))
    crosses = actual_feet[:, 0, 1] < actual_feet[:, 1, 1]
    target_crosses = target_feet[:, 0, 1] < target_feet[:, 1, 1]
    end_speeds = np.linalg.norm(np.diff(poses[:, :2], axis=0), axis=1) / dt
    result = {
        "duration_s": duration,
        "fall_time_s": float(fall[0] * dt) if fall.size else None,
        "pelvis_min_height_m": float(poses[:, 2].min()),
        "pelvis_max_tilt_deg": float(tilt.max()),
        "sole_target_rms_m": rms(actual_feet - reference["foot_targets"]),
        "sole_retargeted_reference_rms_m": rms(actual_feet - target_feet),
        "sole_target_peak_m": float(np.linalg.norm(actual_feet - reference["foot_targets"], axis=-1).max()),
        "pelvis_relative_wrist_rms_m": rms(actual_wrists - target_wrists),
        "crossed_source_s": np.round(reference["source_times"][crosses], 3).tolist(),
        "reference_crossed_source_s": np.round(reference["source_times"][target_crosses], 3).tolist(),
        "standing_final_xy_speed_m_s": float(end_speeds[-round(.25 / dt):].mean()),
    }
    if contact is not None:
        result["nonfoot_floor_contact_samples"] = int(contact[:, 0].sum())
        result["standing_final_dual_support_fraction"] = float(
            contact[-round(.25 / dt):, 1:].all(axis=1).mean()
        )
    path.with_suffix(".json").write_text(json.dumps(result, indent=2) + "\n", encoding="utf-8")
    if make_video:
        frames = sampled_poses(poses, dt, np.arange(round(duration * FPS)) / FPS)
        render(model, frames, path.with_suffix(".mp4"), path.stem.replace("-", " / "))
    print(json.dumps({path.stem: result}, ensure_ascii=False), flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("reference", type=Path)
    parser.add_argument("traces", type=Path, nargs="+")
    parser.add_argument("--video", action="store_true")
    args = parser.parse_args()
    model = mujoco.MjModel.from_xml_path(str(Q1_MODEL))
    with np.load(args.reference, allow_pickle=False) as reference:
        for trace in args.traces:
            review(model, trace, reference, args.video)


if __name__ == "__main__":
    main()
