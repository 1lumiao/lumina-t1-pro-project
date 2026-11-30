"""Run Q1 MLP checkpoints in native, free-base MuJoCo from the same first frame."""

import argparse
import json
from pathlib import Path

import mujoco
import numpy as np
import torch

from q1_bear_ppo_env import ACTION_LIMIT, ACTION_SCALE, PHYSICS_DT, SIDES, SOLE_CENTER
from q1_bear_ppo_env import add_phase, configure_q1, phase_features, state_error
from train_q1_bear_baige import OBS_GROUPS, ResidualActor, actor_options


PUSH = {"nominal": (0., 0, 0.), "left": (.80, 1, 6.), "right": (.80, 1, -6.),
        "forward": (.80, 0, 6.), "second_cross": (2.47, 1, 8.)}


@torch.inference_mode()
def evaluate(model, motion, policy, features, case):
    start, axis, force = PUSH[case]
    data = mujoco.MjData(model)
    data.qpos[:] = motion["positions"][0]
    data.qvel[:] = motion["velocities"][0]
    mujoco.mj_forward(model, data)
    feet = [model.body(f"{side}_ankle_roll_link").id for side in SIDES]
    wrists = [model.body(f"{side}_wrist_yaw_link").id for side in SIDES]
    hands = [set(np.flatnonzero(model.geom_bodyid == wrist)) for wrist in wrists]
    floor = model.geom("floor").id
    pelvis = model.body("pelvis").id
    pose, speed, contact, torque, commands = [data.qpos.copy()], [], [], [], []
    feet_error, wrists_error, corrected, crossed = [], [], [], []
    palms = []
    fall_time = None
    targets = motion["targets"]
    position = torch.as_tensor(motion["positions"], dtype=torch.float32)
    velocity = torch.as_tensor(motion["velocities"], dtype=torch.float32)
    scale = torch.as_tensor(motion["error_scale"], dtype=torch.float32)
    for phase, targets_at_phase in enumerate(targets):
        delta = state_error(torch.as_tensor(data.qpos, dtype=torch.float32),
                            torch.as_tensor(data.qvel, dtype=torch.float32), position[phase], velocity[phase])
        obs = add_phase((delta[None] / scale).clamp(-8., 8.), torch.tensor([phase]), features)
        correction = np.clip(policy(obs)[0].numpy() * ACTION_SCALE, -ACTION_LIMIT, ACTION_LIMIT)
        corrected.append(correction)
        for micro, target in enumerate(targets_at_phase):
            t = (phase * len(targets_at_phase) + micro) * PHYSICS_DT
            data.xfrc_applied[pelvis, axis] = force if start <= t < start + .06 else 0.
            data.ctrl[:] = target + correction
            mujoco.mj_step(model, data)
            bodies = set()
            palm_force = 0.
            for contact_index, collision in enumerate(data.contact[:data.ncon]):
                if collision.efc_address >= 0 and floor in collision.geom:
                    other = collision.geom[1] if collision.geom[0] == floor else collision.geom[0]
                    bodies.add(model.geom_bodyid[other])
                if collision.efc_address >= 0:
                    a, b = collision.geom
                    if ((a in hands[0] and b in hands[1]) or (b in hands[0] and a in hands[1])):
                        force_at_contact = np.empty(6)
                        mujoco.mj_contactForce(model, data, contact_index, force_at_contact)
                        palm_force += max(force_at_contact[0], 0.)
            contact.append([*(foot in bodies for foot in feet), bool(bodies.difference(feet))])
            palms.append(palm_force)
            if fall_time is None and (data.qpos[2] < .24 or data.xmat[pelvis, 8] < .5):
                fall_time = float(data.time)
            pose.append(data.qpos.copy())
            speed.append(data.qvel.copy())
            torque.append(data.actuator_force.copy())
            commands.append(data.ctrl.copy())
        mujoco.mj_kinematics(model, data)
        soles = data.xpos[feet] + data.xmat[feet].reshape(2, 3, 3) @ SOLE_CENTER
        feet_error.append(soles - motion["feet"][phase + 1])
        wrists_error.append(data.xpos[wrists] - data.qpos[:3] - motion["wrists"][phase + 1])
        crossed.append(soles[0, 1] < soles[1, 1])
    phase_crossings = np.asarray(crossed)
    reference_crossings = motion["human_gap"][1:] < 0.
    contact = np.asarray(contact)
    speed = np.asarray(speed)

    def rms(vector):
        return float(np.sqrt(np.mean(np.sum(np.square(vector), axis=-1))))

    stats = {"case": case, "push_n": force, "duration_s": float(data.time), "fall_time_s": fall_time,
             "nonfoot_floor_steps": int(contact[:, 2].sum()),
             "final_dual_support": float(contact[-125:, :2].all(axis=1).mean()),
             "final_speed_m_s": float(np.linalg.norm(speed[-125:, :3], axis=1).mean()),
             "matched_cross_frames_at_50hz": int((phase_crossings & reference_crossings).sum()),
             "reference_cross_frames_at_50hz": int(reference_crossings.sum()),
             "extra_cross_frames_at_50hz": int((phase_crossings & ~reference_crossings).sum()),
             "sole_teacher_rms_m": rms(feet_error[:200]), "wrist_teacher_rms_m": rms(wrists_error[:200]),
             "correction_rms_rad": float(np.sqrt(np.mean(np.square(corrected))))}
    force = np.asarray(palms)
    ranges = np.flatnonzero(np.diff(np.r_[False, force > .5, False])).reshape(-1, 2)
    stats["palm_contact_intervals"] = [
        {"start_s": round(float(start * PHYSICS_DT), 4), "end_s": round(float(end * PHYSICS_DT), 4),
         "peak_normal_n": round(float(force[start:end].max()), 2)} for start, end in ranges
    ]
    return stats, dict(qpos=pose, qvel=speed, joint_target_rad=commands, torque_nm=torque,
                       floor_contact=contact, palm_normal_force_n=force,
                       dt=PHYSICS_DT, reference=motion["reference"], reference_fps=30.)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("motion", type=Path)
    parser.add_argument("model", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("checkpoints", type=Path, nargs="+")
    parser.add_argument("--cases", nargs="+", choices=list(PUSH), default=list(PUSH))
    parser.add_argument("--save-traces", action="store_true")
    args = parser.parse_args()
    torch.set_num_threads(1)
    args.output.mkdir(parents=True, exist_ok=True)
    model = configure_q1(args.model)
    with np.load(args.motion) as source:
        motion = {name: source[name] for name in source.files}
    features = phase_features(len(motion["targets"]), "cpu")
    obs = add_phase(torch.zeros((1, 2 * model.nv)), torch.tensor([0]), features)
    actor = ResidualActor(obs, OBS_GROUPS, "actor", model.nu, **actor_options()).eval()
    for checkpoint in args.checkpoints:
        state = torch.load(checkpoint, map_location="cpu", weights_only=True)
        actor.load_state_dict(state["actor_state_dict"])
        rows = []
        for case in args.cases:
            stats, trace = evaluate(model, motion, actor, features, case)
            rows.append(stats)
            if args.save_traces:
                np.savez_compressed(args.output / f"{checkpoint.stem}-{case}.npz", **trace)
        result = {"checkpoint": str(checkpoint), "iteration": state["iter"], "results": rows}
        (args.output / f"{checkpoint.stem}.json").write_text(json.dumps(result, indent=2) + "\n", encoding="utf-8")
        print(json.dumps(result), flush=True)


if __name__ == "__main__":
    main()
