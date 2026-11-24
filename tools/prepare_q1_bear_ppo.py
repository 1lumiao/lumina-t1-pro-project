"""Pack the verified Q1 demonstration and the original human timing for PPO."""

import argparse
import hashlib
from pathlib import Path

import numpy as np

from q1_bear_imitation_sim import BLOCK_STEPS, plant
from review_q1_bear_ppo import body_paths, sampled_poses
from simulate_q1_shanshenbu import FPS


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("teacher", type=Path)
    parser.add_argument("reference", type=Path)
    parser.add_argument("feedback", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    model = plant()
    sha = hashlib.sha256(args.teacher.read_bytes()).hexdigest()
    with np.load(args.teacher) as expert, np.load(args.reference) as source, np.load(args.feedback) as feedback:
        if str(feedback["source_sha256"]) != sha:
            raise ValueError("Feedback checkpoint and teacher rollout must come from the same run")
        qpos = expert["qpos"][::BLOCK_STEPS]
        qvel = np.vstack((np.zeros(model.nv), expert["qvel"]))[::BLOCK_STEPS]
        targets = expert["joint_target_rad"].reshape(len(qpos) - 1, BLOCK_STEPS, model.nu)
        feet, wrists = body_paths(model, qpos)
        frame_times = np.arange(len(qpos)) * float(expert["dt"]) * BLOCK_STEPS
        human = sampled_poses(source["reference"], 1. / FPS, frame_times)
        human_feet, _ = body_paths(model, human)
        human_gap = human_feet[:, 0, 1] - human_feet[:, 1, 1]
        if "feedback_weight" in feedback:
            gain = feedback["feedback_weight"]
        else:
            gain = -feedback["gain"] * feedback["error_scale"]
            norm = np.linalg.norm(gain, axis=2, keepdims=True)
            gain *= 2. / np.maximum(norm, 2.)
        clap = {}
        if "palm_normal_force_n" in expert:
            force_times = np.arange(len(expert["palm_normal_force_n"])) * float(expert["dt"])
            weight = np.zeros_like(frame_times)
            for event in (1.90, 3.33):
                selected = (abs(force_times - event) < .12) & (expert["palm_normal_force_n"] > .5)
                if not selected.any():
                    raise ValueError(f"Teacher lacks contact near {event} s")
                center = np.average(force_times[selected], weights=expert["palm_normal_force_n"][selected])
                weight = np.maximum(weight, np.exp(-.5 * ((frame_times - center) / .055)**2))
            clap["clap_weight"] = weight
        np.savez_compressed(args.output, positions=qpos, velocities=qvel, targets=targets,
                            feet=feet, wrists=wrists, human_gap=human_gap, reference=source["reference"],
                            teacher_gain=gain, error_scale=feedback["error_scale"],
                            dt=float(expert["dt"]), teacher_sha256=sha, **clap)
    print(f"Prepared {len(qpos) - 1} reference phases, {len(targets) * BLOCK_STEPS} motor targets")


if __name__ == "__main__":
    main()
