"""Run the authors' MoMuSE checkpoint on synchronized audio and target video."""

import argparse
import importlib
import json
import math
import os
from pathlib import Path
import statistics
import subprocess
import sys
import time
from types import ModuleType, SimpleNamespace


SAMPLE_RATE = 16000
FPS = 25
SAMPLES_PER_FRAME = SAMPLE_RATE // FPS
INITIAL_FRAMES = FPS
HOP_FRAMES = FPS // 5
WINDOW_SAMPLES = 43200
MEMORY_UPDATE_THRESHOLD = 0.7
VIDEO_MEAN = 0.4161
VIDEO_STD = 0.1688
ROOT = Path(__file__).resolve().parents[1]
CACHE = ROOT / ".cache" / "active-listening" / "momuse"


def window_steps(frame_count):
    """Yield aligned audio and visual bounds, including a final partial hop."""
    for end_frame in range(INITIAL_FRAMES, frame_count + HOP_FRAMES, HOP_FRAMES):
        end_frame = min(end_frame, frame_count)
        if end_frame < INITIAL_FRAMES:
            return
        end_sample = end_frame * SAMPLES_PER_FRAME
        start_sample = max(0, end_sample - WINDOW_SAMPLES)
        start_frame = (start_sample + SAMPLES_PER_FRAME - 1) // SAMPLES_PER_FRAME
        yield start_sample, end_sample, start_frame, end_frame
        if end_frame == frame_count:
            return


def load_model(upstream, checkpoint, torch):
    upstream = upstream.resolve()
    model_path = upstream / "MoMuSE" / "model.py"
    visual_path = upstream / "MuSE" / "pretrain_networks" / "visual_frontend.pt"
    for path in (model_path, visual_path, checkpoint):
        if not path.is_file():
            raise FileNotFoundError(path)

    cwd = Path.cwd()
    original_apex = sys.modules.get("apex")
    apex = ModuleType("apex")
    # The authors' decorators only cast mixed-precision inputs to FP32.
    # This replay uses FP32 throughout, so there is no cast to perform.
    apex.amp = SimpleNamespace(float_function=lambda function: function)
    sys.modules["apex"] = apex
    sys.path.insert(0, str(upstream))
    try:
        os.chdir(upstream)
        module = importlib.import_module("MoMuSE.model")
        model = module.muse(256, 40, 256, 512, 3, 8, 4, 2, 800, causal=False)
    finally:
        os.chdir(cwd)
        sys.path.pop(0)
        if original_apex is None:
            del sys.modules["apex"]
        else:
            sys.modules["apex"] = original_apex

    archive = torch.load(checkpoint, map_location="cpu", weights_only=True)
    state = {name.removeprefix("module."): tensor for name, tensor in archive["model"].items()}
    model.load_state_dict(state, strict=True)
    return model.eval().cuda(), {"epoch_field": archive.get("epoch"), "state_entries": len(state)}


def decode_audio(ffmpeg, path, np, *, align_to_container=False):
    resample = ["-ar", str(SAMPLE_RATE)]
    if align_to_container:
        resample = ["-af", f"aresample={SAMPLE_RATE}:async=1:first_pts=0"]
    result = subprocess.run(
        [ffmpeg, "-v", "error", "-i", str(path), "-map", "0:a:0",
         "-ac", "1", *resample, "-f", "f32le", "pipe:1"],
        check=True, stdout=subprocess.PIPE,
    )
    return np.frombuffer(result.stdout, dtype="<f4").copy()


def decode_video(ffmpeg, ffprobe, path, cv2, np):
    # MoMuSE expects a centered face track. The official preprocessing takes the
    # center 112 x 112 grayscale pixels after resizing the face frame to 224 x 224.
    probe = subprocess.run(
        [ffprobe, "-v", "error", "-select_streams", "v:0", "-show_entries",
         "stream=width,height", "-of", "json", str(path)],
        check=True, stdout=subprocess.PIPE,
    )
    streams = json.loads(probe.stdout)["streams"]
    if not streams:
        raise ValueError(f"No video stream in {path}")
    width, height = streams[0]["width"], streams[0]["height"]
    command = [ffmpeg, "-v", "error", "-noautorotate", "-i", str(path), "-map", "0:v:0",
               "-vf", f"fps={FPS}", "-pix_fmt", "bgr24", "-f", "rawvideo", "pipe:1"]
    faces = []
    with subprocess.Popen(command, stdout=subprocess.PIPE) as decoder:
        frame_bytes = width * height * 3
        while pixels := decoder.stdout.read(frame_bytes):
            if len(pixels) != frame_bytes:
                raise ValueError(f"Incomplete video frame in {path}")
            frame = np.frombuffer(pixels, dtype=np.uint8).reshape(height, width, 3)
            gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY) / 255.0
            resized = cv2.resize(gray, (224, 224))
            faces.append(resized[56:168, 56:168].astype(np.float32))
        if decoder.wait():
            raise subprocess.CalledProcessError(decoder.returncode, command)
    return np.asarray(faces)


def estimate_window(model, audio, visual, memory, cached, torch):
    """Estimate one paper window and match its energy to already emitted audio."""
    _, estimate, memory, anchor_attention = model(audio, visual, memory)
    if cached is not None:
        overlap = estimate[:, :cached.shape[-1]]
        cached_power = cached.square().mean()
        new_power = overlap.square().mean()
        safe_gain = torch.sqrt(cached_power / new_power.clamp_min(torch.finfo(new_power.dtype).tiny))
        estimate = estimate * torch.where(new_power > 0, safe_gain, 1.0)
    else:
        peak = estimate.abs().amax()
        estimate = estimate / peak.clamp_min(torch.finfo(peak.dtype).tiny) * 0.5
    return estimate, memory, anchor_attention


def extract(model, mixture, faces, torch):
    frame_count = min(len(faces), len(mixture) // SAMPLES_PER_FRAME)
    if frame_count < INITIAL_FRAMES:
        raise ValueError("At least one second of synchronized audio and target video is required")
    sample_count = frame_count * SAMPLES_PER_FRAME
    audio = torch.from_numpy(mixture[:sample_count]).cuda().unsqueeze(0)
    visual = torch.from_numpy((faces[:frame_count] - VIDEO_MEAN) / VIDEO_STD).cuda().unsqueeze(0)
    output = torch.zeros_like(audio)
    memory = []
    events = []
    previous_end = 0

    with torch.inference_mode():
        torch.cuda.synchronize()
        started = time.perf_counter()
        for start, end, visual_start, visual_end in window_steps(frame_count):
            step_started = time.perf_counter()
            cached = output[:, start:previous_end] if previous_end else None
            estimate, memory, anchor_attention = estimate_window(
                model, audio[:, start:end], visual[:, visual_start:visual_end], memory, cached, torch,
            )
            output[:, previous_end:end] = estimate[:, previous_end - start:]
            weights = [float(1 - scores.mean().item()) for scores in anchor_attention]
            torch.cuda.synchronize()
            events.append({
                "input_end_s": end / SAMPLE_RATE,
                "wall_ms": (time.perf_counter() - step_started) * 1000,
                "current_embedding_attention": weights,
                "updated_memory_blocks": [i + 1 for i, weight in enumerate(weights)
                                          if weight > MEMORY_UPDATE_THRESHOLD],
            })
            previous_end = end
        elapsed = time.perf_counter() - started
    if not bool(torch.isfinite(output).all()):
        raise RuntimeError("MoMuSE returned non-finite samples")
    return output[0].cpu().numpy(), {
        "duration_s": sample_count / SAMPLE_RATE,
        "elapsed_s": elapsed,
        "rtf": elapsed * SAMPLE_RATE / sample_count,
        "hop_median_ms": statistics.median(event["wall_ms"] for event in (events[1:] or events)),
        "windows": events,
    }


def si_snr(estimate, reference, np):
    count = min(len(estimate), len(reference))
    guess = estimate[:count].astype(np.float64)
    truth = reference[:count].astype(np.float64)
    guess -= guess.mean()
    truth -= truth.mean()
    energy = truth @ truth
    if not energy:
        return None
    projection = ((guess @ truth) / energy) * truth
    residual = guess - projection
    return float(10 * np.log10((projection @ projection + 1e-12) / (residual @ residual + 1e-12)))


def write_wave(ffmpeg, path, samples):
    subprocess.run(
        [ffmpeg, "-v", "error", "-y", "-f", "f32le", "-ar", str(SAMPLE_RATE),
         "-ac", "1", "-i", "pipe:0", "-c:a", "pcm_f32le", str(path)],
        input=samples.astype("<f4", copy=False).tobytes(), check=True,
    )


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--mixture", type=Path, required=True)
    parser.add_argument("--target", nargs=3, action="append", required=True,
                        metavar=("NAME", "FACE_VIDEO", "CLEAN_AUDIO"),
                        help="repeat for several targets; use - if there is no clean reference")
    parser.add_argument("--out-dir", type=Path, required=True)
    parser.add_argument("--upstream", type=Path, default=CACHE / "src")
    parser.add_argument("--checkpoint", type=Path, default=CACHE / "MoMuSE.pt")
    parser.add_argument("--ffmpeg", default="ffmpeg")
    parser.add_argument("--ffprobe", default="ffprobe")
    parser.add_argument("--drop-visual-after", type=float,
                        help="add a replay with zeroed visual frames from this second")
    args = parser.parse_args()
    names = [name for name, _, _ in args.target]
    if len({name.casefold() for name in names}) != len(names) or any(
        not name.isascii() or not name.replace("_", "").replace("-", "").isalnum()
        for name in names
    ):
        parser.error("target names must be unique and use ASCII letters, digits, _ or -")
    if args.drop_visual_after is not None:
        if not math.isfinite(args.drop_visual_after) or args.drop_visual_after < 1:
            parser.error("visual dropout must follow the one-second initialization")
        drop_frame = round(args.drop_visual_after * FPS)
    else:
        drop_frame = None

    import cv2
    import numpy as np
    import torch

    if not torch.cuda.is_available():
        parser.error("the upstream MoMuSE overlap-add implementation requires CUDA")
    mixture = decode_audio(args.ffmpeg, args.mixture, np)
    references = {
        name: decode_audio(args.ffmpeg, Path(reference), np)
        for name, _, reference in args.target if reference != "-"
    }
    model, weights = load_model(args.upstream, args.checkpoint.resolve(), torch)
    args.out_dir.mkdir(parents=True, exist_ok=True)
    write_wave(args.ffmpeg, args.out_dir / "mixture.wav", mixture)
    receipt = {
        "source": {"mixture": str(args.mixture), "targets": args.target,
                   "checkpoint": str(args.checkpoint), **weights},
        "runtime": {"torch": torch.__version__, "gpu": torch.cuda.get_device_name()},
        "settings": {
            "sample_rate_hz": SAMPLE_RATE, "video_fps": FPS, "initial_seconds": INITIAL_FRAMES / FPS,
            "window_seconds": WINDOW_SAMPLES / SAMPLE_RATE, "hop_seconds": HOP_FRAMES / FPS,
            "memory_update_threshold": MEMORY_UPDATE_THRESHOLD,
            "drop_visual_from_frame": drop_frame,
        },
        "results": [],
    }
    for name, video, _ in args.target:
        faces = decode_video(args.ffmpeg, args.ffprobe, Path(video), cv2, np)
        modes = ["clean"]
        if drop_frame is not None:
            if drop_frame >= min(len(faces), len(mixture) // SAMPLES_PER_FRAME):
                parser.error(f"dropout leaves no frames to evaluate for {name}")
            modes.append("missing")
        for mode in modes:
            if mode == "missing":
                faces[drop_frame:] = 0
            estimate, stats = extract(model, mixture, faces, torch)
            audio_name = f"{name}-{mode}.wav"
            write_wave(args.ffmpeg, args.out_dir / audio_name, estimate)
            stats["scores"] = {}
            for reference_name, reference in references.items():
                usable = min(len(reference), len(estimate))
                ref = reference[:usable]
                pred = estimate[:usable]
                baseline = mixture[:usable]
                scores = {"estimate_si_snr_db": si_snr(pred, ref, np),
                          "mixture_si_snr_db": si_snr(baseline, ref, np)}
                if drop_frame is not None:
                    start = drop_frame * SAMPLES_PER_FRAME
                    if start < usable:
                        scores["after_drop_si_snr_db"] = si_snr(pred[start:], ref[start:], np)
                        scores["after_drop_mixture_si_snr_db"] = si_snr(baseline[start:], ref[start:], np)
                stats["scores"][reference_name] = scores
            receipt["results"].append({"target": name, "visual": mode, "audio": audio_name, **stats})
            print(f"{name}/{mode}: {stats['duration_s']:.2f}s, RTF {stats['rtf']:.3f}, "
                  f"median hop {stats['hop_median_ms']:.1f}ms", flush=True)
    (args.out_dir / "receipt.json").write_text(
        json.dumps(receipt, ensure_ascii=False, indent=2, allow_nan=False) + "\n", encoding="utf-8"
    )


if __name__ == "__main__":
    main()
