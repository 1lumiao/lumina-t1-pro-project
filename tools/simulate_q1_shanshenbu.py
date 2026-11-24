"""Retarget the public G1 Shanshenbu reference and test it on Q1 in MuJoCo."""

from __future__ import annotations

import argparse
import csv
import json
import subprocess
import xml.etree.ElementTree as ET
from pathlib import Path

import imageio_ffmpeg
import mujoco
import numpy as np
from scipy.spatial.transform import Rotation


ROOT = Path(__file__).resolve().parents[1]
ASSETS = ROOT / "references" / "q1-shanshenbu"
Q1_MODEL = ASSETS / "primebot-q1-urdf" / "xml" / "q1_v3_mc.xml"
FPS = 30
SIDES = ("left", "right")
SOLE_CENTER = np.array([0.0225, 0.0, -0.0411])
G1_SOLE_CENTER = np.array([0.039, 0.0, -0.035])
LEG_JOINTS = ("hip_pitch", "hip_roll", "hip_yaw", "knee", "ankle_pitch", "ankle_roll")


def load_source():
    # Use the author's mjlab G1 version for FK. Visual meshes are unnecessary for FK.
    tree = ET.parse(ASSETS / "g1.xml")
    root = tree.getroot()
    for parent in root.iter():
        for child in list(parent):
            if child.tag == "mesh" or (child.tag == "geom" and "mesh" in child.attrib):
                parent.remove(child)
    model = mujoco.MjModel.from_xml_string(ET.tostring(root, encoding="unicode"))
    leg_names = [f"{side}_{joint}_joint" for side in SIDES for joint in LEG_JOINTS]
    waist_names = ["waist_yaw_joint", "waist_roll_joint", "waist_pitch_joint"]
    arm_names = [
        f"{side}_{joint}_joint"
        for side in SIDES
        for joint in ("shoulder_pitch", "shoulder_roll", "shoulder_yaw", "elbow",
                      "wrist_roll", "wrist_pitch", "wrist_yaw")
    ]
    names = leg_names + waist_names + arm_names
    if names != [model.joint(i).name for i in range(1, model.njnt)]:
        raise ValueError("G1 MJCF joint order differs from the published CSV order")
    source = np.loadtxt(ASSETS / "shanshenbu.csv", delimiter=",")
    if source.ndim != 2 or source.shape[1] != model.nq or not np.isfinite(source).all():
        raise ValueError("Invalid G1 motion CSV")
    heading = Rotation.from_quat(source[:, 3:7]).as_euler("ZYX")[0, 0]
    align = Rotation.from_euler("z", -heading)
    source[:, :3] = align.apply(source[:, :3] - [*source[0, :2], 0.0])
    source[:, 3:7] = (align * Rotation.from_quat(source[:, 3:7])).as_quat()
    return model, source[:, [0, 1, 2, 6, 3, 4, 5, *range(7, model.nq)]]


def feet(model):
    return [model.body(f"{side}_ankle_roll_link").id for side in SIDES]


def sole(data, foot, local_point):
    rotation = data.xmat[foot].reshape(3, 3)
    return data.xpos[foot] + rotation @ local_point, rotation


def sole_heights(model, data, foot_geoms):
    # Capsule center-to-end length is stored in the second size coordinate.
    result = []
    for geom_ids in foot_geoms:
        extent = model.geom_size[geom_ids, 0].copy()
        capsule = model.geom_type[geom_ids] == mujoco.mjtGeom.mjGEOM_CAPSULE
        ids = geom_ids[capsule]
        extent[capsule] += np.abs(data.geom_xmat[ids, 8]) * model.geom_size[ids, 1]
        result.append(np.min(data.geom_xpos[geom_ids, 2] - extent))
    return np.array(result)


def foot_geometries(model, bodies, geom_type):
    return [np.flatnonzero((model.geom_bodyid == foot) & (model.geom_type == geom_type))
            for foot in bodies]


def solve_leg(model, data, body, position, orientation, joints, nominal):
    dofs = model.jnt_dofadr[joints]
    positions = model.jnt_qposadr[joints]
    low, high = model.jnt_range[joints].T
    translation = np.empty((3, model.nv))
    rotation = np.empty((3, model.nv))
    regularization = np.eye(len(joints)) * 0.025
    for _ in range(12):
        mujoco.mj_kinematics(model, data)
        mujoco.mj_comPos(model, data)
        center, current = sole(data, body, SOLE_CENTER)
        mujoco.mj_jac(model, data, translation, rotation, center, body)
        attitude = Rotation.from_matrix(orientation @ current.T).as_rotvec()
        error = np.r_[position - center, 0.12 * attitude,
                      regularization @ (nominal - data.qpos[positions])]
        jacobian = np.vstack((translation[:, dofs], 0.12 * rotation[:, dofs], regularization))
        delta = np.linalg.lstsq(jacobian, error, rcond=None)[0]
        data.qpos[positions] = np.clip(data.qpos[positions] + np.clip(delta, -0.15, 0.15), low, high)
        if np.linalg.norm(delta) < 1e-5:
            break


def retarget(model):
    source_model, source = load_source()
    source_data = mujoco.MjData(source_model)
    target_data = mujoco.MjData(model)
    g1_feet = feet(source_model)
    q1_feet = feet(model)
    q1_joints = np.array([[model.joint(f"{side}_{joint}_joint").id for joint in LEG_JOINTS]
                          for side in SIDES])
    g1_geoms = foot_geometries(source_model, g1_feet, mujoco.mjtGeom.mjGEOM_CAPSULE)
    q1_geoms = foot_geometries(model, q1_feet, mujoco.mjtGeom.mjGEOM_SPHERE)
    mujoco.mj_forward(source_model, source_data)
    mujoco.mj_forward(model, target_data)
    source_height = source_data.qpos[2] - min(sole_heights(source_model, source_data, g1_geoms))
    target_height = target_data.qpos[2] - min(sole_heights(model, target_data, q1_geoms))
    scale = target_height / source_height
    neutral_g1 = [sole(source_data, body, G1_SOLE_CENTER)[0] - source_data.qpos[:3] for body in g1_feet]
    neutral_q1 = [sole(target_data, body, SOLE_CENTER)[0] - target_data.qpos[:3] for body in q1_feet]
    indices = model.jnt_qposadr[1:]
    source_indices = [source_model.joint(model.joint(i).name).qposadr[0] for i in range(1, model.njnt)]
    min_angles, max_angles = model.jnt_range[1:].T
    poses = []
    aim_heights = []
    target_heights = []
    foot_errors = []
    for frame in source:
        source_data.qpos[:] = frame
        mujoco.mj_forward(source_model, source_data)
        aim = np.maximum(0.0, scale * sole_heights(source_model, source_data, g1_geoms))
        target_data.qpos[:7] = frame[:7]
        target_data.qpos[:2] *= scale
        target_data.qpos[2] = target_height + scale * (frame[2] - source_height) - 0.012
        target_data.qpos[indices] = np.clip(frame[source_indices], min_angles, max_angles)
        for joint in q1_joints[:, 3]:
            adr = model.jnt_qposadr[joint]
            target_data.qpos[adr] = max(0.18, target_data.qpos[adr])
        yaw = Rotation.from_quat(frame[[4, 5, 6, 3]]).as_euler("ZYX")[0]
        heading = Rotation.from_euler("z", yaw)
        targets = []
        for i, body in enumerate(q1_feet):
            point, orientation = sole(source_data, g1_feet[i], G1_SOLE_CENTER)
            offset = heading.apply(neutral_q1[i] - scale * neutral_g1[i])
            position = scale * point + offset
            position[2] = scale * point[2]
            joints = q1_joints[i]
            nominal = target_data.qpos[model.jnt_qposadr[joints]].copy()
            solve_leg(model, target_data, body, position, orientation, joints, nominal)
            targets.append(position)
        mujoco.mj_forward(model, target_data)
        # Align the lowest Q1 sole to the reference clearance. This only constructs targets.
        target_data.qpos[2] += min(aim) - min(sole_heights(model, target_data, q1_geoms))
        mujoco.mj_forward(model, target_data)
        foot_errors.append([np.linalg.norm(sole(target_data, body, SOLE_CENTER)[0] - target)
                            for body, target in zip(q1_feet, targets)])
        poses.append(target_data.qpos.copy())
        aim_heights.append(aim)
        target_heights.append(sole_heights(model, target_data, q1_geoms))
    return np.array(poses), np.array(aim_heights), np.array(target_heights), np.array(foot_errors), scale


def save_csv(model, path, poses):
    with path.open("w", newline="", encoding="utf-8") as output:
        writer = csv.writer(output)
        writer.writerow(["root pos x", "root pos y", "root pos z", "root rot x", "root rot y",
                         "root rot z", "root rot w", *[model.joint(i).name for i in range(1, model.njnt)]])
        writer.writerows(poses[:, [0, 1, 2, 4, 5, 6, 3, *range(7, model.nq)]])


def render(model, poses, path, subtitle):
    width, height = 960, 540
    model.vis.global_.offwidth = width
    model.vis.global_.offheight = height
    data = mujoco.MjData(model)
    camera = mujoco.MjvCamera()
    camera.distance = 1.76
    camera.azimuth = 165
    camera.elevation = -14
    camera.lookat[:] = [*poses[:, :2].mean(axis=0), 0.45]
    option = mujoco.MjvOption()
    option.geomgroup[0] = 0  # Collision proxies; the compiled model keeps them enabled.
    model.geom_group[model.geom("floor").id] = 2
    title = ("drawbox=x=0:y=0:w=iw:h=68:color=0x151d26@0.92:t=fill,"
             "drawtext=text='PRIMEBOT Q1  /  SHANSHENBU':x=24:y=12:fontsize=21:fontcolor=white,"
             f"drawtext=text='{subtitle}':x=24:y=40:fontsize=14:fontcolor=0xb6cde0")
    command = [imageio_ffmpeg.get_ffmpeg_exe(), "-loglevel", "error", "-y", "-f", "rawvideo", "-pixel_format", "rgb24",
               "-video_size", f"{width}x{height}", "-framerate", str(FPS), "-i", "-", "-vf", title,
               "-c:v", "libx264", "-pix_fmt", "yuv420p", "-movflags", "+faststart", str(path)]
    with mujoco.Renderer(model, height, width) as renderer, subprocess.Popen(command, stdin=subprocess.PIPE) as ffmpeg:
        for pose in poses:
            data.qpos[:] = pose
            mujoco.mj_forward(model, data)
            renderer.update_scene(data, camera, option)
            ffmpeg.stdin.write(renderer.render().tobytes())
        ffmpeg.stdin.close()
        if ffmpeg.wait():
            raise RuntimeError("FFmpeg failed to encode the Q1 replay")


def physics_baseline(model, poses):
    """Use the factory tracking gains with reference feed-forward joint velocities."""
    names = [model.joint(int(jid)).name for jid in model.actuator_trnid[:, 0]]
    joint_positions = model.jnt_qposadr[model.actuator_trnid[:, 0]]
    joint_velocities = model.jnt_dofadr[model.actuator_trnid[:, 0]]
    low, high = model.actuator_ctrlrange.T
    leg_or_waist_yaw = np.array(["hip_" in n or "knee_" in n or n == "waist_yaw_joint" for n in names])
    waist_roll = np.array([n == "waist_roll_joint" for n in names])
    kp, kd = np.where(leg_or_waist_yaw, 30., 20.), np.where(leg_or_waist_yaw, 1.5, 0.8)
    kp[waist_roll], kd[waist_roll] = 80., 3.5
    data = mujoco.MjData(model)
    data.qpos[:] = poses[0]
    mujoco.mj_forward(model, data)
    replay = []
    first_fall = None
    saturation_steps = 0
    step = 0
    for frame in range(len(poses)):
        replay.append(data.qpos.copy())
        current = poses[frame, joint_positions]
        next_pose = poses[min(frame + 1, len(poses) - 1), joint_positions]
        speed = (next_pose - current) * FPS
        next_boundary = round((frame + 1) / (FPS * model.opt.timestep))
        while step < next_boundary:
            alpha = np.clip((step * model.opt.timestep * FPS) - frame, 0.0, 1.0)
            target = (1 - alpha) * current + alpha * next_pose
            torque = kp * (target - data.qpos[joint_positions]) + kd * (speed - data.qvel[joint_velocities])
            saturation_steps += int(np.any((torque < low) | (torque > high)))
            data.ctrl[:] = np.clip(torque, low, high)
            mujoco.mj_step(model, data)
            step += 1
            if first_fall is None and (data.qpos[2] < 0.24 or data.xmat[model.body("pelvis").id, 8] < 0.5):
                first_fall = data.time
    return np.array(replay), {"fall_time_s": first_fall, "torque_saturation_steps": saturation_steps,
                              "physics_steps": step, "base_actuated": False,
                              "base_initialized_at_first_reference_frame": True}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path)
    parser.add_argument("--no-video", action="store_true")
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=True)
    model = mujoco.MjModel.from_xml_path(str(Q1_MODEL))
    poses, source_heights, target_heights, errors, scale = retarget(model)
    replay, physics = physics_baseline(model, poses)
    save_csv(model, args.output / "q1_shanshenbu_30hz.csv", poses)
    np.savez_compressed(args.output / "trace.npz", reference=poses, physics=replay, fps=FPS,
                        source_sole_height=source_heights, target_sole_height=target_heights,
                        foot_ik_error=errors)
    report = {"model": model.names.split(b"\0")[0].decode(), "actuators": model.nu, "fps": FPS,
              "frames": len(poses), "duration_s": len(poses) / FPS, "motion_scale": scale,
              "max_foot_clearance_m": float(target_heights.max()),
              "sole_target_error_mean_m": float(errors.mean()), "sole_target_error_max_m": float(errors.max()),
              "joint_limit_violations": int(np.count_nonzero(
                  (poses[:, 7:] < model.jnt_range[1:, 0]) | (poses[:, 7:] > model.jnt_range[1:, 1]))),
              "mujoco_version": mujoco.__version__, "physics_baseline": physics}
    result = json.dumps(report, indent=2)
    (args.output / "receipt.json").write_text(result + "\n", encoding="utf-8")
    print(result)
    if not args.no_video:
        render(model, poses, args.output / "q1_shanshenbu_reference.mp4", "KINEMATIC REFERENCE  |  30 FPS")
        render(model, replay, args.output / "q1_shanshenbu_pd_test.mp4", "FREE-BASE TORQUE CONTROL  |  PD BASELINE")


if __name__ == "__main__":
    main()
