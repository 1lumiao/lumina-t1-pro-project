"""Retarget a human Bear Shake teaching clip directly to Q1 and test it in MuJoCo."""

from __future__ import annotations

import argparse
import hashlib
import json
import subprocess
from pathlib import Path

import imageio_ffmpeg
import mujoco
import numpy as np
from scipy.ndimage import gaussian_filter1d
from scipy.spatial.transform import Rotation

from simulate_q1_shanshenbu import (
    FPS, LEG_JOINTS, Q1_MODEL, SIDES, SOLE_CENTER, feet, foot_geometries,
    save_csv, sole, sole_heights, solve_leg,
)
from track_q1_shanshenbu import simulate, summarize
from q1_bear_crossings import refine_crossings
from q1_bear_tracking import cartesian_tracking, fit_wrist_approach, observed_wrist_approach, sensed_model


BODY = {
    "left": (11, 13, 15, 23, 25, 27, 29, 31),
    "right": (12, 14, 16, 24, 26, 28, 30, 32),
}
DEFAULT_START = 25.5
DEFAULT_END = 29.5
RECOVERY_FRAMES = 24


def unit(vector):
    return vector / max(np.linalg.norm(vector), 1e-9)


def smooth(values, samples=1.25):
    return gaussian_filter1d(values, samples, axis=0, mode="nearest")


def joint_ids(model, side, suffixes):
    return np.array([model.joint(f"{side}_{suffix}_joint").id for suffix in suffixes])


def solve_arm(model, data, side, joints, target):
    origin, elbow, wrist = [model.body(f"{side}_{name}_link").id
                            for name in ("shoulder_yaw", "elbow", "wrist_yaw")]
    positions = model.jnt_qposadr[joints]
    dof = model.jnt_dofadr[joints]
    low, high = model.jnt_range[joints].T
    previous = data.qpos[positions].copy()
    jacobians = np.empty((3, 3, model.nv))
    regularizer = np.eye(len(joints)) * 0.09
    for _ in range(15):
        mujoco.mj_kinematics(model, data)
        mujoco.mj_comPos(model, data)
        for body, jacobian in zip((origin, elbow, wrist), jacobians, strict=True):
            mujoco.mj_jacBody(model, data, jacobian, None, body)
        upper = data.xpos[elbow] - data.xpos[origin]
        fore = data.xpos[wrist] - data.xpos[elbow]
        upper_dir, fore_dir = unit(upper), unit(fore)
        upper_jac = ((np.eye(3) - np.outer(upper_dir, upper_dir))
                     @ (jacobians[1] - jacobians[0])) / np.linalg.norm(upper)
        fore_jac = ((np.eye(3) - np.outer(fore_dir, fore_dir))
                    @ (jacobians[2] - jacobians[1])) / np.linalg.norm(fore)
        matrix = np.vstack((upper_jac[:, dof], fore_jac[:, dof], regularizer))
        error = np.r_[target[0] - upper_dir, target[1] - fore_dir,
                      regularizer @ (previous - data.qpos[positions])]
        delta = np.linalg.lstsq(matrix, error, rcond=None)[0]
        data.qpos[positions] = np.clip(data.qpos[positions] + np.clip(delta, -.22, .22), low, high)
        if np.linalg.norm(delta) < 1e-5:
            break


def load_human_motion(path, start, end):
    with np.load(path) as source:
        selected = (source["source_time"] >= start - .5 / FPS) & (source["source_time"] < end - .5 / FPS)
        times = source["source_time"][selected]
        positions = source["person_xyz"][selected]
        pixels = source["pixels"][selected]
        confidence = source["visibility"][selected]
    if len(times) < 15 or not np.isfinite(positions).all() or not np.isfinite(pixels).all():
        raise ValueError("The whole-body interval must have at least 15 valid landmark frames")
    # Camera points use right, down, away. Q1 uses forward, left, up.
    return times, smooth(positions[:, :, [2, 0, 1]] * [-1., 1., -1.]), smooth(pixels), confidence


def retarget(model, human, pixels, amplitude, *, task_space=False):
    data = mujoco.MjData(model)
    neutral = data.qpos.copy()
    robot_feet = feet(model)
    leg_joints = [joint_ids(model, side, LEG_JOINTS) for side in SIDES]
    arm_joints = [joint_ids(model, side, ("shoulder_pitch", "shoulder_roll", "shoulder_yaw", "elbow"))
                  for side in SIDES]
    foot_geoms = foot_geometries(model, robot_feet, mujoco.mjtGeom.mjGEOM_SPHERE)
    for index, joints in enumerate(leg_joints):
        nominal = [-.13, .018 * (2 * index - 1), 0., .29, -.16, 0.]
        neutral[model.jnt_qposadr[joints]] = nominal
    for index, joints in enumerate(arm_joints):
        neutral[model.jnt_qposadr[joints]] = [0., .15 * (1 - 2 * index), 0., 1.40]
    data.qpos[:] = neutral
    mujoco.mj_forward(model, data)
    neutral[2] -= min(sole_heights(model, data, foot_geoms))
    neutral_feet = np.array([sole(data, body, SOLE_CENTER)[0] for body in robot_feet])

    pelvis = human[:, [23, 24]].mean(axis=1)
    torso = human[:, [11, 12]].mean(axis=1) - pelvis
    pelvis_px = pixels[:, [23, 24]].mean(axis=1)
    human_sole = np.stack([human[:, list(BODY[side][-2:])].mean(axis=1) for side in SIDES], axis=1)
    sole_px = np.stack([pixels[:, list(BODY[side][-2:])].mean(axis=1) for side in SIDES], axis=1)
    sole_bottom_px = np.stack([pixels[:, list(BODY[side][-2:]), 1].max(axis=1) for side in SIDES], axis=1)
    initial = slice(0, 12)
    baseline_in_px = np.median(sole_bottom_px[initial] - pelvis_px[initial, 1, None])
    meters_per_pixel = neutral[2] / baseline_in_px
    wrist_strength, wrist_delta = observed_wrist_approach(human, pixels, meters_per_pixel)
    floor_px = np.median(sole_bottom_px[initial], axis=0)
    pelvis_side = amplitude * meters_per_pixel * (pelvis_px[:, 0] - np.median(pelvis_px[initial, 0]))
    foot_side = amplitude * meters_per_pixel * (sole_px[:, :, 0] - np.median(sole_px[initial, :, 0], axis=0))
    foot_side += neutral_feet[:, 1]
    scale_depth = neutral[2] / np.median(-human_sole[initial, :, 2])
    foot_forward = np.clip(.60 * scale_depth * (human_sole[:, :, 0] - np.median(human_sole[initial, :, 0], axis=0)),
                           -.10, .12) + neutral_feet[:, 0]
    foot_lift = np.clip(amplitude * meters_per_pixel * (floor_px - sole_bottom_px - 2.25), 0., .075)
    foot_target = np.stack((foot_forward, foot_side, foot_lift), axis=2)

    hip_axis = human[:, 23] - human[:, 24]
    shoulder_axis = human[:, 11] - human[:, 12]
    heading = np.unwrap(np.arctan2(-hip_axis[:, 0], hip_axis[:, 1]))
    torso_heading = np.unwrap(np.arctan2(-shoulder_axis[:, 0], shoulder_axis[:, 1]))
    heading = np.clip(.72 * (heading - np.median(heading[initial])), -.48, .48)
    torso_heading = np.clip(torso_heading - np.median(torso_heading[initial]), -.68, .68)
    lean = np.arctan2(-torso[:, 1], torso[:, 2])
    lean -= np.median(lean[initial])
    pitch = np.arctan2(torso[:, 0], torso[:, 2])
    pitch -= np.median(pitch[initial])
    standing_human_height = np.median(-human_sole[initial, :, 2])
    human_height = -human_sole[:, :, 2].min(axis=1)
    z = neutral[2] + np.clip(.30 * (human_height - standing_human_height), -.046, .022)
    x = np.clip(.24 * scale_depth * (torso[:, 0] - np.median(torso[initial, 0])), -.025, .030)
    reference = []
    for index in range(len(human)):
        data.qpos[:3] = [x[index], pelvis_side[index], z[index]]
        root = Rotation.from_euler("ZYX", [heading[index], .43 * pitch[index], .36 * lean[index]])
        data.qpos[3:7] = root.as_quat()[[3, 0, 1, 2]]
        data.qpos[model.joint("waist_roll_joint").qposadr[0]] = np.clip(.76 * lean[index], -.25, .25)
        data.qpos[model.joint("waist_yaw_joint").qposadr[0]] = torso_heading[index] - heading[index]
        for side_index, side in enumerate(SIDES):
            shoulder, elbow, wrist, *_ = BODY[side]
            pose = human[index]
            arm_targets = (unit(pose[elbow] - pose[shoulder]), unit(pose[wrist] - pose[elbow]))
            solve_arm(model, data, side, arm_joints[side_index], arm_targets)
            foot_orientation = Rotation.from_euler("z", heading[index]).as_matrix()
            joints = leg_joints[side_index]
            if index == 0:
                data.qpos[model.jnt_qposadr[joints]] = neutral[model.jnt_qposadr[joints]]
            solve_leg(model, data, robot_feet[side_index], foot_target[index, side_index], foot_orientation,
                      joints, neutral[model.jnt_qposadr[joints]])
        if task_space:
            fit_wrist_approach(model, data, arm_joints, wrist_delta[index], wrist_strength[index])
        mujoco.mj_forward(model, data)
        heights = sole_heights(model, data, foot_geoms)
        data.qpos[2] += min(foot_lift[index]) - min(heights)
        reference.append(data.qpos.copy())

    fitted, first_distance, final_distance = refine_crossings(
        model, np.asarray(reference), robot_feet, foot_geoms, leg_joints, foot_target,
    )
    reference = list(fitted)
    errors, plane_heights = [], []
    for pose, targets in zip(reference, foot_target, strict=True):
        data.qpos[:] = pose
        mujoco.mj_kinematics(model, data)
        errors.append([np.linalg.norm(sole(data, body, SOLE_CENTER)[0] - target)
                       for body, target in zip(robot_feet, targets, strict=True)])
        plane_heights.append(sole_heights(model, data, foot_geoms))

    # End the continuous video interval at the cut. Add a clearly labeled neutral recovery.
    start = reference[-1]
    neutral[:2] = start[:2]
    neutral_heading = Rotation.from_euler("z", heading[-1]).as_quat()[[3, 0, 1, 2]]
    neutral[3:7] = neutral_heading
    for frame in range(1, RECOVERY_FRAMES + 1):
        phase = frame / RECOVERY_FRAMES
        blend = phase**3 * (10 + phase * (-15 + 6 * phase))
        data.qpos[:] = (1 - blend) * start + blend * neutral
        data.qpos[3:7] = unit(data.qpos[3:7])
        mujoco.mj_forward(model, data)
        data.qpos[2] -= min(sole_heights(model, data, foot_geoms))
        mujoco.mj_forward(model, data)
        plane_heights.append(sole_heights(model, data, foot_geoms))
        reference.append(data.qpos.copy())

    return (np.asarray(reference), np.asarray(plane_heights), np.asarray(errors),
            foot_target, meters_per_pixel, first_distance, final_distance, wrist_strength)


def render(model, poses, path, label, *, fps=FPS):
    width, height = 800, 540
    model.vis.global_.offwidth, model.vis.global_.offheight = width, height
    model.geom_group[model.geom("floor").id] = 2
    camera = mujoco.MjvCamera()
    camera.lookat[:] = [.0, np.median(poses[:, 1]), .49]
    camera.distance, camera.azimuth, camera.elevation = 1.87, 173, -12
    option = mujoco.MjvOption()
    option.geomgroup[0] = 0
    caption = ("drawbox=x=0:y=0:w=iw:h=60:color=0x151d26@0.92:t=fill,"
               "drawtext=text='PRIMEBOT Q1  /  BEAR SHAKE':x=24:y=10:fontsize=20:fontcolor=white,"
               f"drawtext=text='{label}':x=24:y=35:fontsize=14:fontcolor=0xb6cde0")
    command = [imageio_ffmpeg.get_ffmpeg_exe(), "-loglevel", "error", "-y", "-f", "rawvideo", "-pixel_format", "rgb24",
               "-video_size", f"{width}x{height}", "-framerate", str(fps), "-i", "-", "-vf", caption,
               "-c:v", "libx264", "-pix_fmt", "yuv420p", "-movflags", "+faststart", str(path)]
    data = mujoco.MjData(model)
    with mujoco.Renderer(model, height, width) as renderer, subprocess.Popen(command, stdin=subprocess.PIPE) as encoder:
        for pose in poses:
            data.qpos[:] = pose
            mujoco.mj_forward(model, data)
            renderer.update_scene(data, camera, option)
            encoder.stdin.write(renderer.render().tobytes())
        encoder.stdin.close()
        if encoder.wait():
            raise RuntimeError(f"FFmpeg failed to encode {path}")


def write_json(path, result):
    message = json.dumps(result, indent=2)
    path.write_text(message + "\n", encoding="utf-8")
    print(message, flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("landmarks", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("--start", type=float, default=DEFAULT_START)
    parser.add_argument("--end", type=float, default=DEFAULT_END)
    parser.add_argument("--amplitude", type=float, default=1.)
    parser.add_argument("--seed", type=int, default=71)
    parser.add_argument("--reference-only", action="store_true")
    parser.add_argument("--no-video", action="store_true")
    parser.add_argument("--task-space", action="store_true", help="Track sole positions and overhead wrist approach")
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=True)
    model = sensed_model() if args.task_space else mujoco.MjModel.from_xml_path(str(Q1_MODEL))
    times, world, pixels, confidence = load_human_motion(args.landmarks, args.start, args.end)
    poses, heights, errors, foot_targets, pixel_scale, first_distance, final_distance, wrist_strength = retarget(
        model, world, pixels, args.amplitude, task_space=args.task_space,
    )
    save_csv(model, args.output / "q1-bear-reference.csv", poses)
    np.savez_compressed(args.output / "trace.npz", reference=poses, target_sole_height=heights,
                        source_times=times, sole_target_error=errors, foot_targets=foot_targets, fps=FPS,
                        initial_foot_mesh_distance=first_distance, final_foot_mesh_distance=final_distance,
                        wrist_approach_strength=wrist_strength)
    low, high = model.jnt_range[1:].T
    write_json(args.output / "reference-receipt.json", {
        "input_landmarks": str(args.landmarks),
        "landmark_sha256": hashlib.sha256(args.landmarks.read_bytes()).hexdigest(),
        "source_start_s": float(times[0]), "source_end_exclusive_s": float(times[-1] + 1 / FPS),
        "human_frames": len(times), "synthetic_recovery_frames": RECOVERY_FRAMES,
        "detected_min_visibility": float(confidence[:, 11:33].min()),
        "robot_model": "Primebot Q1 V3.0", "fps": FPS, "actuators": model.nu,
        "camera_approximation": "Fixed frontal camera, neutral ankle-to-pelvis pixel scale; relative monocular depth",
        "meters_per_pixel": pixel_scale, "translation_amplitude_factor": args.amplitude,
        "crossed_foot_target_frames": int(np.count_nonzero(foot_targets[:, 0, 1] < foot_targets[:, 1, 1])),
        "initial_foot_mesh_overlap_frames": int(np.count_nonzero(first_distance < 0.)),
        "final_foot_mesh_overlap_frames": int(np.count_nonzero(final_distance < 0.)),
        "final_min_foot_mesh_distance_m": float(final_distance.min()),
        "wrist_task_space_tracking": args.task_space,
        "foot_target_rmse_m": float(np.sqrt((errors**2).mean())),
        "foot_target_max_error_m": float(errors.max()),
        "joint_limit_violations": int(np.count_nonzero((poses[:, 7:] < low) | (poses[:, 7:] > high))),
        "max_foot_clearance_m": float(heights.max()),
    })
    if not args.no_video:
        render(model, poses, args.output / "q1-bear-reference.mp4", "HUMAN VIDEO RETARGET  |  KINEMATIC REFERENCE")
    if not args.reference_only:
        pose_cost = None
        if args.task_space:
            extended_wrist_strength = np.r_[wrist_strength, np.zeros(RECOVERY_FRAMES)]
            pose_cost = cartesian_tracking(model, poses, extended_wrist_strength)
        arrays, metrics = simulate(model, poses, heights, args.seed, pose_cost=pose_cost)
        metrics["task_space_tracking"] = args.task_space
        frames = summarize(model, arrays, metrics)
        np.savez_compressed(args.output / "mpc_trace.npz", **arrays)
        write_json(args.output / "mpc_receipt.json", metrics)
        if not args.no_video:
            render(model, frames, args.output / "q1-bear-physics.mp4", "FREE-BASE PHYSICS  |  MODEL PREDICTIVE CONTROL")


if __name__ == "__main__":
    main()
