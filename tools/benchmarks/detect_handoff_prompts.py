"""Find SAM 2 prompts from handoff frames, using the project's local GroundingDINO."""

import argparse
import json
from pathlib import Path
import sys
import time

import cv2
import numpy as np

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "src"))
from lumina.gsam import BumbleGsam
from lumina.t1_handoff_prompts import Detection, find_bag_pair, find_forearm, find_helper


class LocalDetector:
    def __init__(self):
        self.evidence = {}
        model = BumbleGsam(ROOT, self.evidence, "cpu", sam_device=None)
        from groundingdino.models.GroundingDINO import ms_deform_attn

        class TorchAttention:
            @staticmethod
            def apply(value, shapes, starts, locations, weights, step):
                return ms_deform_attn.multi_scale_deformable_attn_pytorch(value, shapes, locations, weights)

        ms_deform_attn.MultiScaleDeformableAttnFunction = TorchAttention
        model.dino.to("cuda").eval()
        self.model = model
        self.evidence["effective_device"] = model.torch.cuda.get_device_name(0)

    def __call__(self, frame, query, threshold, region=None):
        model = self.model
        height, width = frame.shape[:2]
        x1, y1, x2, y2 = region or (0, 0, width, height)
        rgb = cv2.cvtColor(frame[y1:y2, x1:x2], cv2.COLOR_BGR2RGB)
        _, tensor = model.preprocess.transform(rgb)
        boxes, scores, phrases = model.predict(
            model.dino, tensor, caption=query, box_threshold=threshold,
            text_threshold=.18, device="cuda",
        )
        pixels = model.box_ops.box_cxcywh_to_xyxy(boxes) * boxes.new_tensor([x2 - x1, y2 - y1] * 2)
        pixels += boxes.new_tensor([x1, y1, x1, y1])
        pixels = np.clip(pixels.cpu().numpy(), [x1, y1, x1, y1], [x2 - 1, y2 - 1, x2 - 1, y2 - 1])
        return [Detection(tuple(box), float(score), phrase) for box, score, phrase in
                zip(pixels.tolist(), scores.tolist(), phrases, strict=True)]


def locate(detector, frames, rows, sample_step):
    prompts = {}
    for row in rows[::sample_step]:
        index = row["index"]
        frame = cv2.imread(str(frames / row["file"]))
        if frame is None:
            raise ValueError(f"Cannot decode {row['file']}")
        if "bag" not in prompts:
            pair = find_bag_pair(detector, frame, row["hands"])
            if pair:
                prompts["bag"] = pair[0].prompt(1, index)
                prompts["handle"] = pair[1].prompt(3, index)
        if "forearm" not in prompts:
            forearm = find_forearm(detector, frame)
            if forearm:
                prompts["forearm"] = forearm.prompt(2, index)
        if "forearm" in prompts and "helper_hand" not in prompts:
            helper = find_helper(detector, frame, prompts["forearm"]["box"])
            if helper:
                prompts["helper_hand"] = helper.prompt(4, index)
        if len(prompts) == 4:
            break
    return prompts


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("frames", type=Path)
    parser.add_argument("hand_tracks", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("--sample-step", type=int, default=4)
    args = parser.parse_args()
    if args.sample_step < 1:
        parser.error("--sample-step must be positive")
    rows = json.loads(args.hand_tracks.read_bytes())["frames"]
    started = time.perf_counter()
    detector = LocalDetector()
    loaded = time.perf_counter()
    prompts = locate(detector, args.frames, rows, args.sample_step)
    result = {"prompts": prompts, "sample_step": args.sample_step, "model": detector.evidence,
              "load_s": loaded - started, "search_s": time.perf_counter() - loaded}
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(result, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    print(json.dumps(prompts, indent=2))


if __name__ == "__main__":
    main()
