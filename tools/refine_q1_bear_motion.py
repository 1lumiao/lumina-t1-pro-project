"""Replan the human-derived Q1 cross steps from a feasible motor trajectory."""

import argparse
import json
from pathlib import Path

import numpy as np
from scipy.interpolate import CubicSpline
from scipy.ndimage import gaussian_filter1d

from q1_bear_tracking import cartesian_tracking, sensed_model
from review_q1_bear_ppo import body_paths
from simulate_q1_shanshenbu import FPS, SIDES
from track_q1_shanshenbu import PHYSICS_TIMESTEP, simulate, summarize


def phase_tracking(model, reference, nsteps, phase_weights, cross_band, cross_weight, wrist_weight):
    frame_times = np.arange(len(reference)) / FPS
    times = np.arange(nsteps) * PHYSICS_TIMESTEP
    target_times = np.minimum(times, frame_times[-1])
    feet, wrists = body_paths(model, reference)
    target_feet = CubicSpline(frame_times, feet)(target_times)
    target_wrists = (CubicSpline(frame_times, wrists)(target_times)
                     + CubicSpline(frame_times, reference[:, :3])(target_times)[:, None, :])
    crossed = np.flatnonzero(feet[:, 0, 1] < feet[:, 1, 1])
    groups = np.split(crossed, np.flatnonzero(np.diff(crossed) > 1) + 1)
    if len(groups) != len(phase_weights) or not crossed.size:
        raise ValueError("Provide one phase weight per reference cross step")
    frame_weights = np.zeros(len(reference))
    for group, weight in zip(groups, phase_weights, strict=True):
        frame_weights[group] = weight
    emphasis = np.interp(times, frame_times, frame_weights, right=0.)
    if cross_band > 0.:
        soft_context = gaussian_filter1d(emphasis, cross_band / PHYSICS_TIMESTEP)
        emphasis = np.maximum(emphasis, soft_context)

    def addresses(part):
        return np.array([model.sensor(f"{side}_bear_{part}_position").adr[0] + np.arange(3)
                         for side in SIDES])

    foot_indices = addresses("sole")
    wrist_indices = addresses("wrist")

    def evaluate(sensors, query):
        steps = np.minimum(np.rint(query / PHYSICS_TIMESTEP).astype(int), nsteps - 1)
        error = sensors[:, :, foot_indices] - target_feet[steps]
        gap_error = error[:, :, 0] - error[:, :, 1]
        # Lateral order determines when the feet cross. Fore-aft clearance
        # lets the moving foot pass the other shoe in the intended direction.
        cost = cross_weight * emphasis[steps] * (
            160. * gap_error[:, :, 1]**2 + 70. * gap_error[:, :, 0]**2
        )
        if wrist_weight:
            wrist_error = sensors[:, :, wrist_indices] - target_wrists[steps]
            cost += wrist_weight * np.sum(wrist_error**2, axis=(2, 3))
        return cost @ np.linspace(1., 1.6, len(query))

    return evaluate


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("reference", type=Path)
    parser.add_argument("seed_trace", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("--seed", type=int, default=71)
    parser.add_argument("--cross-weight", type=float, default=1., help="Overall cross-step weight")
    parser.add_argument("--phase-weights", type=float, nargs="+", default=(2.25, 2.25, 1.8),
                        help="Weights in cross-step order")
    parser.add_argument("--cross-band", type=float, default=.03, help="Soft timing context in seconds")
    parser.add_argument("--wrist-weight", type=float, default=32., help="Absolute wrist path weight")
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=True)
    model = sensed_model()
    with np.load(args.reference, allow_pickle=False) as source, np.load(args.seed_trace, allow_pickle=False) as seed:
        reference = source["reference"]
        heights = source["target_sole_height"]
        wrists = source["wrist_approach_strength"]
        commands = seed["joint_target_rad"]
        if not np.isclose(float(seed["dt"]), PHYSICS_TIMESTEP) or commands.shape[1] != model.nu:
            parser.error("Seed trace must use the Q1 motor order and 2 ms physics steps")
    tracking = cartesian_tracking(model, reference, np.pad(wrists, (0, len(reference) - len(wrists))))
    phase = phase_tracking(model, reference, len(commands), args.phase_weights, args.cross_band,
                           args.cross_weight, args.wrist_weight)

    def cost(sensors, times):
        return tracking(sensors, times) + phase(sensors, times)

    arrays, metrics = simulate(model, reference, heights, args.seed, pose_cost=cost, motor_seed=commands)
    metrics.update(cross_weight=args.cross_weight, phase_weights=args.phase_weights,
                   cross_band_s=args.cross_band, wrist_weight=args.wrist_weight)
    summarize(model, arrays, metrics)
    np.savez_compressed(args.output / "refined-trace.npz", **arrays)
    (args.output / "refinement.json").write_text(json.dumps(metrics, indent=2) + "\n", encoding="utf-8")


if __name__ == "__main__":
    main()
