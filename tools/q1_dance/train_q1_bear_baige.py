"""Warm start a residual Q1 MLP and train it in parallel with RSL-RL PPO."""

import argparse
import json
import os
from pathlib import Path
import time

import numpy as np
import torch
from rsl_rl.models import MLPModel
from rsl_rl.runners import OnPolicyRunner
from rsl_rl.utils import unpad_trajectories

from q1_bear_ppo_env import ACTION_LIMIT, ACTION_SCALE, Q1BearEnv, STATE_DIM, add_phase, phase_features


ARCHITECTURE = (512, 256, 128)
OBS_GROUPS = {"actor": ["policy"], "critic": ["policy"]}


class ResidualActor(MLPModel):
    def forward(self, obs, masks=None, hidden_state=None, stochastic_output=False):
        if masks is not None:
            obs = unpad_trajectories(obs, masks)
        latent = self.get_latent(obs, masks, hidden_state)
        zero_error = torch.cat((torch.zeros_like(latent[..., :STATE_DIM]), latent[..., STATE_DIM:]), dim=-1)
        # Most of the correction is state dependent. PPO can still refine
        # the phase-dependent feedforward part by learning a nonzero bias.
        mean = self.mlp(latent) - .9 * self.mlp(zero_error)
        if stochastic_output:
            self.distribution.update(mean)
            return self.distribution.sample()
        return mean


def actor_options():
    return {"hidden_dims": ARCHITECTURE, "activation": "elu", "obs_normalization": False,
            "distribution_cfg": {"class_name": "GaussianDistribution", "init_std": .12, "std_type": "log"}}


def warm_start(motion, destination, device, seed, updates):
    clock = time.perf_counter()
    with np.load(motion) as data:
        gain = torch.as_tensor(data["teacher_gain"], dtype=torch.float32, device=device)
    features = phase_features(len(gain), device)
    generator = torch.Generator(device=device).manual_seed(seed)
    validation = torch.Generator(device=device).manual_seed(seed + 1)

    def sample(count, random):
        phases = torch.randint(len(gain), (count,), generator=random, device=device)
        spread = .025 + .32 * torch.rand((count, 1), generator=random, device=device)
        error = torch.randn((count, STATE_DIM), generator=random, device=device) * spread
        error[:count // 8] = 0.
        target = torch.bmm(gain[phases], error.unsqueeze(-1)).squeeze(-1)
        return add_phase(error, phases, features), target.clamp(-ACTION_LIMIT, ACTION_LIMIT) / ACTION_SCALE

    heldout, truth = sample(32768, validation)
    actor = ResidualActor(heldout, OBS_GROUPS, "actor", gain.shape[1], **actor_options()).to(device)
    optimizer = torch.optim.AdamW(actor.parameters(), lr=7.e-4)
    schedule = torch.optim.lr_scheduler.CosineAnnealingLR(optimizer, updates, eta_min=6.e-5)
    best = float("inf")
    destination.parent.mkdir(parents=True, exist_ok=True)
    for step in range(1, updates + 1):
        obs, target = sample(4096, generator)
        loss = (actor(obs) - target).square().mean()
        optimizer.zero_grad(set_to_none=True)
        loss.backward()
        optimizer.step()
        schedule.step()
        if step % 200 == 0 or step == updates:
            with torch.inference_mode():
                error = float((actor(heldout) - truth).square().mean().sqrt()) * ACTION_SCALE
            print(json.dumps({"supervised_step": step, "holdout_correction_rmse_rad": error}), flush=True)
            if error < best:
                best = error
                torch.save({"actor_state_dict": actor.state_dict(), "iter": -1, "supervised_steps": step,
                            "rmse_rad": best}, destination)
    print(f"Saved MLP initialization {destination} in {time.perf_counter() - clock:.2f} s", flush=True)


class AtomicRunner(OnPolicyRunner):
    def save(self, path, infos=None):
        checkpoint = Path(path)
        pending = checkpoint.with_suffix(".tmp")
        super().save(str(pending), infos)
        pending.replace(checkpoint)


def train(args, device, rank):
    env = Q1BearEnv(args.model, args.motion, args.envs, device, args.seed + rank,
                    backend=args.backend, workers=args.workers)
    if args.smoke:
        for _ in range(40):
            obs, reward, _, _ = env.step(torch.zeros((env.num_envs, env.num_actions), device=device))
            assert torch.isfinite(obs["policy"]).all() and torch.isfinite(reward).all()
        print(f"Physics smoke passed on {device}, {env.num_envs} worlds", flush=True)
        return
    cfg = {
        "actor": {"class_name": ResidualActor, **actor_options()},
        "critic": {"class_name": "MLPModel", "hidden_dims": ARCHITECTURE, "activation": "elu",
                   "obs_normalization": False},
        "obs_groups": dict(OBS_GROUPS), "num_steps_per_env": 24, "save_interval": args.save_interval,
        "logger": "tensorboard", "check_for_nan": True,
        "algorithm": {"class_name": "PPO", "rnd_cfg": None, "symmetry_cfg": None,
                      "learning_rate": args.learning_rate, "gamma": .995, "lam": .95,
                      "num_learning_epochs": 4, "num_mini_batches": 8, "entropy_coef": .001,
                      "desired_kl": .0075, "clip_param": .2, "schedule": "adaptive"},
    }
    args.output.mkdir(parents=True, exist_ok=True)
    runner = AtomicRunner(env, cfg, str(args.output), device=device)
    if args.resume:
        runner.load(str(args.resume), map_location=device)
    else:
        initial = torch.load(args.initial, map_location=device, weights_only=True)
        runner.alg.actor.load_state_dict(initial["actor_state_dict"])
    if rank == 0:
        settings = {**env.cfg, "gpus": runner.gpu_world_size, "initial": str(args.initial),
                    "resume": str(args.resume) if args.resume else None, "iterations": args.iterations,
                    "policy": list(ARCHITECTURE), "algorithm": "PPO", "learning_rate": args.learning_rate}
        (args.output / "settings.json").write_text(json.dumps(settings, indent=2) + "\n", encoding="utf-8")
    runner.learn(args.iterations)
    if runner.is_distributed:
        torch.distributed.destroy_process_group()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    stages = parser.add_subparsers(dest="stage", required=True)
    warm = stages.add_parser("warm")
    warm.add_argument("motion", type=Path)
    warm.add_argument("output", type=Path)
    warm.add_argument("--updates", type=int, default=2400)
    ppo = stages.add_parser("train")
    ppo.add_argument("motion", type=Path)
    ppo.add_argument("model", type=Path)
    ppo.add_argument("initial", type=Path)
    ppo.add_argument("output", type=Path)
    ppo.add_argument("--envs", type=int, default=1024)
    ppo.add_argument("--iterations", type=int, default=300)
    ppo.add_argument("--save-interval", type=int, default=25)
    ppo.add_argument("--learning-rate", type=float, default=2.5e-4)
    ppo.add_argument("--backend", choices=("native", "warp"), default="native")
    ppo.add_argument("--workers", type=int, default=12)
    ppo.add_argument("--resume", type=Path)
    ppo.add_argument("--smoke", action="store_true")
    for stage in (warm, ppo):
        stage.add_argument("--seed", type=int, default=71)
    args = parser.parse_args()
    local = int(os.environ.get("LOCAL_RANK", "0"))
    device = f"cuda:{local}"
    torch.cuda.set_device(local)
    torch.set_num_threads(2)
    torch.manual_seed(args.seed + local)
    torch.set_float32_matmul_precision("high")
    if args.stage == "warm":
        warm_start(args.motion, args.output, device, args.seed, args.updates)
    else:
        train(args, device, local)


if __name__ == "__main__":
    main()
