"""Run the factory Q1 motion-tracking task with bear-shake rewards."""

import argparse
import re
from copy import deepcopy
from dataclasses import replace
from pathlib import Path

import torch
from mjlab.entity import Entity, EntityCfg
from mjlab.envs.mdp.actions.actions import JointPositionAction, JointPositionActionCfg
from mjlab.managers.reward_manager import RewardTermCfg
from mjlab.rl import MjlabOnPolicyRunner
from mjlab.tasks.registry import load_env_cfg, register_mjlab_task
from scripts.train import TrainConfig, run_train
from src.tasks.tracking import mdp


TASK = "Q1-Tracking-No-State-Estimation"
TRAIN_TASK = "Lumina-Q1-Bear-Tracking"
ANKLES = ("left_ankle_roll_link", "right_ankle_roll_link")
WRISTS = ("left_wrist_yaw_link", "right_wrist_yaw_link")


class Q1Entity(Entity):
    def initialize(self, mj_model, model, data, device):
        super().initialize(mj_model, model, data, device)
        # Warp shares static joint limits across worlds. The factory motion
        # reset indexes these tensors by environment, so expose that dimension.
        for name in ("joint_pos_limits", "default_joint_pos_limits", "soft_joint_pos_limits"):
            limits = getattr(self.data, name)
            if limits.shape[0] == 1 and data.nworld > 1:
                setattr(self.data, name, limits.expand(data.nworld, -1, -1).clone())


class Q1EntityCfg(EntityCfg):
    def build(self):
        return Q1Entity(self)


class ReferenceJointPositionAction(JointPositionAction):
    def process_actions(self, actions):
        motion = self._env.command_manager.get_term("motion")
        self._offset = motion.joint_pos[:, self._target_ids]
        super().process_actions(actions)


class ReferenceJointPositionActionCfg(JointPositionActionCfg):
    def build(self, env):
        return ReferenceJointPositionAction(self, env)


def use_reference_offset(env):
    settings = vars(env.actions["joint_pos"]).copy()
    settings["use_default_offset"] = False
    env.actions["joint_pos"] = ReferenceJointPositionActionCfg(**settings)


def use_base_state(env):
    actor = env.observations["actor"].terms
    critic = env.observations["critic"].terms
    for name in ("motion_anchor_pos_b", "base_lin_vel"):
        actor[name] = deepcopy(critic[name])


class Q1CheckpointRunner(MjlabOnPolicyRunner):
    def save(self, path, infos=None):
        # Sim replay uses the native actor checkpoint. The factory runner's
        # automatic ONNX export assumes Unix path separators.
        target = Path(path)
        pending = target.with_suffix(".tmp")
        super().save(str(pending), infos)
        pending.replace(target)
        if (target.parent / "stop.request").exists():
            raise TrainingStopped(target)


class TrainingStopped(Exception):
    pass


def foot_position_and_crossing(env, component, std):
    motion = env.command_manager.get_term("motion")
    indices = [motion.cfg.body_names.index(name) for name in ANKLES]
    target = motion.body_pos_w[:, indices]
    actual = motion.robot_body_pos_w[:, indices]
    if component == "crossing":
        # Signed lateral spacing distinguishes crossed ankles from open stance.
        target_gap = target[:, 0, 1] - target[:, 1, 1]
        actual_gap = actual[:, 0, 1] - actual[:, 1, 1]
        error = (actual_gap - target_gap).square()
    else:
        error = (actual - target).square().sum(dim=-1).mean(dim=-1)
    return torch.exp(-error / std**2)


def tune(env):
    rewards = env.rewards
    rewards["motion_global_root_pos"].weight = 0.6
    rewards["motion_global_root_pos"].params["std"] = 0.15
    rewards["motion_body_pos"].weight = 0.65
    rewards["motion_body_ori"].weight = 0.70
    rewards["motion_body_lin_vel"].weight = 0.65
    rewards["motion_body_ang_vel"].weight = 0.55
    rewards["bear_world_ankles"] = RewardTermCfg(
        func=foot_position_and_crossing, weight=0.9,
        params={"component": "position", "std": 0.085},
    )
    rewards["bear_ankle_crossing"] = RewardTermCfg(
        func=foot_position_and_crossing, weight=0.6,
        params={"component": "crossing", "std": 0.075},
    )
    rewards["bear_wrist_position"] = RewardTermCfg(
        func=mdp.motion_relative_body_position_error_exp, weight=0.50,
        params={"command_name": "motion", "std": 0.11, "body_names": WRISTS},
    )
    rewards["bear_wrist_velocity"] = RewardTermCfg(
        func=mdp.motion_global_body_linear_velocity_error_exp, weight=0.30,
        params={"command_name": "motion", "std": 0.60, "body_names": WRISTS},
    )
    # The clip already returns to standing. Add one second for settling.
    env.commands["motion"].copy_motion_end_time = 1.0


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("reference", type=Path)
    parser.add_argument("log_dir", type=Path)
    parser.add_argument("--envs", type=int, default=512)
    parser.add_argument("--iterations", type=int, default=100_000)
    parser.add_argument("--save-interval", type=int, default=25)
    parser.add_argument("--resume", type=Path)
    parser.add_argument("--factory-reward", action="store_true")
    parser.add_argument("--learn-through-misses", action="store_true")
    parser.add_argument("--reference-offset", action="store_true")
    parser.add_argument("--base-state", action="store_true")
    args = parser.parse_args()

    cfg = replace(TrainConfig.from_task(TASK), motion_file=str(args.reference.resolve()))
    cfg.env.scene.num_envs = args.envs
    cfg.env.scene.entities["robot"] = Q1EntityCfg(**vars(cfg.env.scene.entities["robot"]))
    cfg.agent.max_iterations = args.iterations
    cfg.agent.save_interval = args.save_interval
    cfg.agent.logger = "tensorboard"
    cfg.agent.upload_model = False
    if not args.factory_reward:
        tune(cfg.env)
    if args.learn_through_misses:
        # A timing or height miss is already penalized by the tracking reward.
        # Keep sampling the recovery while the base is still standing.
        cfg.env.terminations.pop("ee_body_pos")
    if args.reference_offset:
        use_reference_offset(cfg.env)
        cfg.agent.actor.distribution_cfg["init_std"] = 0.30
    if args.base_state:
        use_base_state(cfg.env)
    if args.resume:
        if args.resume.parent.parent.resolve() != args.log_dir.parent.resolve():
            parser.error("--resume must be a checkpoint in a sibling run")
        cfg.agent.resume = True
        cfg.agent.load_run = f"^{re.escape(args.resume.parent.name)}$"
        cfg.agent.load_checkpoint = f"^{re.escape(args.resume.name)}$"
    register_mjlab_task(TRAIN_TASK, cfg.env, load_env_cfg(TASK, play=True),
                        cfg.agent, runner_cls=Q1CheckpointRunner)
    try:
        run_train(TRAIN_TASK, cfg, args.log_dir.resolve())
    except TrainingStopped as stopped:
        print(f"Stopped after saving {stopped}.", flush=True)


if __name__ == "__main__":
    main()
