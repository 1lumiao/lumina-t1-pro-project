"""Replay saved Q1 actors from frame zero in free-base physics and save their traces."""

import argparse
from dataclasses import asdict
from pathlib import Path

import mujoco
import numpy as np
import torch
from mjlab.envs import ManagerBasedRlEnv
from mjlab.rl import RslRlVecEnvWrapper
from mjlab.tasks.registry import load_env_cfg, load_rl_cfg, load_runner_cls
from mjlab.utils.torch import configure_torch_backends

from train_q1_bear_ppo import TASK, use_base_state, use_reference_offset


@torch.inference_mode()
def replay(env, runner, checkpoint, out_dir, duration, zero_action, seed):
    core = env.unwrapped
    runner.load(str(checkpoint), load_cfg={"actor": True}, map_location=core.device)
    policy = runner.get_inference_policy(device=core.device)
    env.seed(seed)
    obs, _ = env.reset()
    sim = core.sim
    model = sim.mj_model
    names = [mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_JOINT, i)
             for i in range(model.njnt)]
    floor = np.flatnonzero(model.geom_type == mujoco.mjtGeom.mjGEOM_PLANE)
    foot = np.zeros(model.ngeom, dtype=int)
    for geom_id in range(model.ngeom):
        name = model.geom(geom_id).name
        if name.startswith("robot/left_foot"):
            foot[geom_id] = 1
        elif name.startswith("robot/right_foot"):
            foot[geom_id] = 2
    actions, rewards, floor_contacts = [], [], []
    qpos = [sim.data.qpos[0].cpu().numpy().copy()]
    qvel = [sim.data.qvel[0].cpu().numpy().copy()]
    for _ in range(round(duration / core.step_dt)):
        action = policy(obs)
        if zero_action:
            action.zero_()
        obs, reward, _, _ = env.step(action)
        actions.append(action[0].cpu().numpy())
        rewards.append(float(reward[0]))
        qpos.append(sim.data.qpos[0].cpu().numpy().copy())
        qvel.append(sim.data.qvel[0].cpu().numpy().copy())
        count = int(sim.data.nacon[0])
        pairs = sim.data.contact.geom[:count].cpu().numpy()
        pairs = pairs[sim.data.contact.dist[:count].cpu().numpy() <= 0.0]
        is_floor = np.isin(pairs, floor)
        partners = pairs[is_floor.any(axis=1)[:, None] & ~is_floor]
        floor_contacts.append(np.bincount(foot[partners], minlength=3) > 0)
    label = "reference-drive" if zero_action else f"{checkpoint.parent.name}-{checkpoint.stem}"
    if seed != 42:
        label += f"-seed{seed}"
    trace = out_dir / f"{label}.npz"
    np.savez_compressed(trace, joint_names=names, qpos_addresses=model.jnt_qposadr,
                        qpos=qpos, qvel=qvel, actions=actions, rewards=rewards,
                        floor_contact=floor_contacts,
                        dt=core.step_dt, checkpoint=str(checkpoint.resolve()), seed=seed)
    print(trace, flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("reference", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("checkpoints", type=Path, nargs="+")
    parser.add_argument("--device", default="cuda:0")
    parser.add_argument("--duration", type=float, default=5.6)
    parser.add_argument("--seed", type=int, default=42)
    parser.add_argument("--reference-offset", action="store_true")
    parser.add_argument("--base-state", action="store_true")
    parser.add_argument("--zero-action", action="store_true")
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=True)
    configure_torch_backends()
    env_cfg = load_env_cfg(TASK, play=True)
    env_cfg.scene.num_envs = 1
    env_cfg.seed = args.seed
    env_cfg.events.clear()
    env_cfg.terminations.clear()
    if args.reference_offset:
        use_reference_offset(env_cfg)
    if args.base_state:
        use_base_state(env_cfg)
    motion = env_cfg.commands["motion"]
    motion.motion_file = str(args.reference.resolve())
    motion.joint_position_range = (0.0, 0.0)
    motion.copy_motion_end = True
    motion.copy_motion_end_time = 1.0
    agent_cfg = load_rl_cfg(TASK)
    env = RslRlVecEnvWrapper(ManagerBasedRlEnv(cfg=env_cfg, device=args.device),
                            clip_actions=agent_cfg.clip_actions)
    try:
        runner = load_runner_cls(TASK)(env, asdict(agent_cfg), device=args.device)
        for checkpoint in args.checkpoints:
            replay(env, runner, checkpoint, args.output, args.duration, args.zero_action, args.seed)
    finally:
        env.close()


if __name__ == "__main__":
    main()
