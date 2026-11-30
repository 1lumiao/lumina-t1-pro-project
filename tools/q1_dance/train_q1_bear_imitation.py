"""Distill Q1 motor targets and corrective state feedback from a physical teacher."""

import argparse
import json
import time
from pathlib import Path

import numpy as np
import torch

from q1_bear_policy import phase_basis


MIN_FEEDBACK_SCALE = .12
CORRECTION_LIMIT = .30


def fit_feedback(gain, scale, device, updates, seed, gain_limit):
    count, _, states = gain.shape
    teacher = torch.as_tensor(-gain * scale, device=device, dtype=torch.float32)
    row_scale = torch.linalg.vector_norm(teacher, dim=2, keepdim=True).clamp_min(MIN_FEEDBACK_SCALE)
    # At touchdown a finite difference may straddle different contact modes.
    # Keep these rows from dominating the fit across the entire dance.
    deployment_scale = row_scale.clamp_max(gain_limit).transpose(1, 2)
    teacher = (teacher / row_scale).transpose(1, 2).contiguous()
    weights = torch.zeros_like(teacher, requires_grad=True)
    optimizer = torch.optim.Adam([weights], lr=.035)
    scheduler = torch.optim.lr_scheduler.CosineAnnealingLR(optimizer, updates, eta_min=.001)
    rng = torch.Generator(device=device).manual_seed(seed)
    holdout_rng = torch.Generator(device=device).manual_seed(seed + 1)
    holdout = .30 * torch.randn((count, 128, states), generator=holdout_rng, device=device)
    labels = ((holdout @ teacher) * deployment_scale).clamp(-CORRECTION_LIMIT, CORRECTION_LIMIT)
    history = []
    best = weights.detach().clone()
    best_rmse = float(labels.square().mean().sqrt())
    start_rmse = best_rmse

    for step in range(1, updates + 1):
        error = torch.randn((count, 64, states), generator=rng, device=device)
        spread = torch.rand((count, 64, 1), generator=rng, device=device)
        error *= .12 + .43 * spread
        expected = error @ teacher
        difference = error @ weights - expected
        loss = difference.square().mean()
        optimizer.zero_grad(set_to_none=True)
        loss.backward()
        optimizer.step()
        scheduler.step()
        if step % 25 == 0 or step == updates:
            with torch.no_grad():
                prediction = ((holdout @ weights) * deployment_scale).clamp(-CORRECTION_LIMIT, CORRECTION_LIMIT)
                holdout_rmse = float((prediction - labels).square().mean().sqrt())
                if holdout_rmse < best_rmse:
                    best_rmse, best = holdout_rmse, weights.detach().clone()
                row = {"step": step, "normalized_feedback_training_rmse": float(loss.sqrt()),
                       "feedback_holdout_rmse_rad": holdout_rmse}
                print(json.dumps(row), flush=True)
                history.append(row)
    return (best * deployment_scale).transpose(1, 2).cpu().numpy(), start_rmse, best_rmse, history


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("teacher", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("--device", default="cuda:0")
    parser.add_argument("--updates", type=int, default=450)
    parser.add_argument("--degree", type=int, default=7)
    parser.add_argument("--seed", type=int, default=71)
    parser.add_argument("--gain-limit", type=float, default=2.)
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=True)
    clock = time.perf_counter()
    with np.load(args.teacher) as teacher:
        gain = teacher["gain"]
        scale = teacher["error_scale"]
        block_steps = int(teacher["block_steps"])
        commands = teacher["command"].reshape(len(gain), block_steps, -1)
        basis = phase_basis(block_steps, args.degree)
        coefficients = np.linalg.pinv(basis) @ commands
        target_rmse = float(np.sqrt(np.mean((basis @ coefficients - commands)**2)))
        feedback, initial, best, history = fit_feedback(gain, scale, args.device, args.updates,
                                                        args.seed, args.gain_limit)
        policy = {name: teacher[name] for name in ("position", "velocity", "reference", "dt", "block_steps",
                                                    "error_scale", "source_sha256")}
    policy.update(nominal_coefficients=coefficients, feedback_weight=feedback,
                  correction_limit_rad=CORRECTION_LIMIT)
    np.savez_compressed(args.output / "q1-bear-policy.npz", **policy)
    summary = {"method": "imitation", "device": args.device,
               "device_name": torch.cuda.get_device_name(args.device) if args.device.startswith("cuda") else "CPU",
               "wall_s": time.perf_counter() - clock, "seed": args.seed, "updates": args.updates,
               "feedback_gain_row_limit": args.gain_limit,
               "nominal_label_count": int(commands.shape[0] * block_steps), "phase_count": len(gain),
               "artificial_training_state_errors": len(gain) * 64 * args.updates,
               "artificial_holdout_state_errors": len(gain) * 128,
               "nominal_fit_rmse_rad": target_rmse, "initial_feedback_holdout_rmse_rad": initial,
               "best_feedback_holdout_rmse_rad": best, "loss": history}
    (args.output / "training.json").write_text(json.dumps(summary, indent=2) + "\n", encoding="utf-8")
    print(f"Saved {args.output / 'q1-bear-policy.npz'}", flush=True)


if __name__ == "__main__":
    main()
