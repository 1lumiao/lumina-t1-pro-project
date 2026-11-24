"""Extract ordered first-person teaching images from a physical NavDP run."""

import argparse
import json
import math
from pathlib import Path

import av


def build(run, output, stages, spacing):
    events = [json.loads(line) for line in (run / "wall-clock.jsonl").read_text(encoding="utf-8").splitlines()]
    frames = [event for event in events if "frame" in event]
    receipt = json.loads((run / "receipt.json").read_text(encoding="utf-8"))
    samples = [[0., *receipt["initial_base_pose_xyz_wxyz"][:2]], *receipt["base_samples_t_xyz_yaw"]]
    stage_times = [float(stage[2]) for stage in stages]
    if sorted(set(stage_times)) != stage_times or stage_times[0] <= 0 or stage_times[-1] > frames[-1]["sim_s"] + 1e-6:
        raise ValueError("Stage timestamps must be increasing and inside the recorded motion")

    progress = 0.
    next_image_at = spacing
    image_times = []
    for previous, sample in zip(samples, samples[1:]):
        if sample[0] >= stage_times[-1]:
            break
        progress += math.dist(previous[1:3], sample[1:3])
        if progress >= next_image_at and sample[0] <= stage_times[-1] - .25:
            image_times.append(sample[0])
            next_image_at = progress + spacing
    image_times.append(stage_times[-1])

    def closest(time_s):
        return min(frames, key=lambda event: abs(event["sim_s"] - time_s))

    def entry(event):
        return {"image": f"refs/frame-{event['frame']:04d}.jpg", "source_sim_s": event["sim_s"],
                "source_frame": event["frame"]}

    images = [entry(closest(time_s)) for time_s in image_times]
    stage_entries = [{"name": name, "instruction": instruction, **entry(closest(time_s))}
                     for (name, instruction, _), time_s in zip(stages, stage_times)]
    selected = {entry["source_frame"]: entry["image"] for entry in [*images, *stage_entries]}
    (output / "refs").mkdir(parents=True, exist_ok=True)
    with av.open(str(run / "wall-clock-source.mp4")) as media:
        for index, frame in enumerate(media.decode(video=0)):
            if index in selected:
                image = frame.to_image().crop((0, 0, frame.width // 2, frame.height))
                image.save(output / selected[index], quality=96)
    if any(not (output / file).is_file() for file in selected.values()):
        raise ValueError("The source recording is missing a requested camera frame")
    document = {"version": 1, "source_run": run.name, "images": images, "stages": stage_entries}
    (output / "memory.json").write_text(json.dumps(document, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    print(f"{len(images)} route images and {len(stage_entries)} semantic checkpoints")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("run", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("--stage", required=True, action="append", nargs=3, metavar=("NAME", "INSTRUCTION", "SIM_S"))
    parser.add_argument("--spacing", type=float, default=.8)
    args = parser.parse_args()
    if not math.isfinite(args.spacing) or args.spacing <= 0:
        parser.error("--spacing must be a positive distance in metres")
    build(args.run, args.output, args.stage, args.spacing)


if __name__ == "__main__":
    main()
