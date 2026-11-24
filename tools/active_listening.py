"""Select a face in a local video, extract that person's speech, and transcribe it."""

import argparse
from datetime import datetime
import json
from pathlib import Path
import sys
import time

from .momuse_replay import (
    CACHE, FPS, INITIAL_FRAMES, MEMORY_UPDATE_THRESHOLD, ROOT, SAMPLE_RATE,
    SAMPLES_PER_FRAME, HOP_FRAMES, WINDOW_SAMPLES, decode_audio, extract,
    load_model, write_wave,
)


def bounded_spans(segments, frame_count):
    """Clip selected identities to complete audio/video frames without joining identities."""
    spans = []
    previous_end = 0
    for segment in segments:
        begin, end = segment["start_frame"], segment["end_frame"]
        if begin < previous_end or end <= begin:
            raise ValueError("Target spans must be ordered, nonempty, and never overlap")
        previous_end = end
        if begin < frame_count:
            end = min(end, frame_count)
            context_start = segment.get("context_start_frame", begin)
            if context_start != begin and (context_start < 0 or begin - context_start != INITIAL_FRAMES):
                raise ValueError("Switch context must contain the preceding second of the selected track")
            span = {
                "start_frame": begin,
                "end_frame": end,
                "track_id": segment["track_id"],
                "eligible": end - context_start >= INITIAL_FRAMES,
            }
            if context_start < begin:
                span["context_start_frame"] = context_start
            spans.append(span)
    return spans


def write_receipt(folder, receipt):
    temporary = folder / "receipt.json.tmp"
    temporary.write_text(
        json.dumps(receipt, ensure_ascii=False, indent=2, allow_nan=False) + "\n",
        encoding="utf-8",
    )
    temporary.replace(folder / "receipt.json")


def run(args):
    folder = args.out_dir
    folder.mkdir(parents=True, exist_ok=True)
    receipt = {
        "status": "running",
        "input": str(args.video),
        "settings": {
            "attention_anchor_x": args.target_x,
            "video_fps": FPS,
            "sample_rate_hz": SAMPLE_RATE,
            "initial_seconds": INITIAL_FRAMES / FPS,
            "window_seconds": WINDOW_SAMPLES / SAMPLE_RATE,
            "hop_seconds": HOP_FRAMES / FPS,
            "memory_update_threshold": MEMORY_UPDATE_THRESHOLD,
        },
    }
    started = time.perf_counter()
    stage = "runtime_imports"
    try:
        import numpy as np
        import torch

        from .active_listening_vision import track_target

        stage = "visual_target_selection"
        vision_started = time.perf_counter()
        faces, selected, diagnostics = track_target(
            args.video, ffmpeg=args.ffmpeg, ffprobe=args.ffprobe,
            target_x=args.target_x, detector_model=args.detector_model,
            include_switch_context=True,
        )
        receipt["vision"] = diagnostics
        receipt["timings_s"] = {
            "runtime_imports": vision_started - started,
            stage: time.perf_counter() - vision_started,
        }
        stage = "audio_alignment"
        decoded_at = time.perf_counter()
        mixture = decode_audio(args.ffmpeg, args.video, np, align_to_container=True)
        frame_count = min(len(faces), len(mixture) // SAMPLES_PER_FRAME)
        spans = bounded_spans(selected, frame_count)
        contexts = {item["start_frame"]: item["context_faces"]
                    for item in selected if "context_faces" in item}
        receipt["duration_s"] = frame_count / FPS
        receipt["spans"] = spans
        receipt["timings_s"][stage] = time.perf_counter() - decoded_at
        if not any(span["eligible"] for span in spans):
            receipt["status"] = "no_target_span"
            print("No selected face span was long enough for the one-second MoMuSE initialization.")
            return 3

        stage = "momuse_load"
        if not torch.cuda.is_available():
            raise RuntimeError("The authors' MoMuSE model requires a CUDA PyTorch environment")
        load_started = time.perf_counter()
        model, weights = load_model(args.momuse_upstream, args.momuse_checkpoint, torch)
        receipt["momuse"] = {
            "checkpoint": str(args.momuse_checkpoint),
            "gpu": torch.cuda.get_device_name(),
            "torch": torch.__version__,
            **weights,
        }
        receipt["timings_s"][stage] = time.perf_counter() - load_started

        stage = "target_speech_extraction"
        extract_started = time.perf_counter()
        combined = np.zeros(frame_count * SAMPLES_PER_FRAME, dtype=np.float32)
        selected_ranges = []
        for span in spans:
            if not span["eligible"]:
                continue
            begin, end = span["start_frame"], span["end_frame"]
            samples = slice(begin * SAMPLES_PER_FRAME, end * SAMPLES_PER_FRAME)
            context_start = span.get("context_start_frame", begin)
            visual = faces[begin:end]
            if context_start < begin:
                visual = np.concatenate((contexts[begin], visual))
            input_start = context_start * SAMPLES_PER_FRAME
            # Initialize this identity independently. Its visible context may warm the
            # model, but the previous person's already selected audio stays in the output.
            part, stats = extract(model, mixture[input_start:samples.stop], visual, torch)
            combined[samples] = part[samples.start - input_start:]
            selected_ranges.append((samples.start, samples.stop, span["track_id"]))
            span["extraction"] = stats
        target_wave = folder / "target.wav"
        write_wave(args.ffmpeg, target_wave, combined)
        receipt["target_audio"] = target_wave.name
        receipt["timings_s"][stage] = time.perf_counter() - extract_started

        stage = "local_transcription"
        from .active_listening_asr import transcribe_ranges

        asr_started = time.perf_counter()
        transcript = transcribe_ranges(
            combined, ranges=selected_ranges, model=args.asr_model, language=args.language
        )
        (folder / "transcript.txt").write_text(transcript["text"] + "\n", encoding="utf-8")
        receipt["transcript"] = transcript
        receipt["timings_s"][stage] = time.perf_counter() - asr_started
        receipt["status"] = "completed"
        print(f"Transcript: {folder / 'transcript.txt'} "
              f"({len(transcript['segments'])} speech segments)")
        return 0
    except KeyboardInterrupt:
        receipt.update(status="cancelled", cancelled_stage=stage)
        return 130
    except Exception as error:
        receipt.update(status="failed", failed_stage=stage, error=str(error))
        print(f"{stage}: {error}", file=sys.stderr)
        return 1
    finally:
        receipt["wall_seconds"] = time.perf_counter() - started
        write_receipt(folder, receipt)
        print(f"Receipt: {folder / 'receipt.json'}")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("video", type=Path, help="video with the mixed sound and visible people")
    parser.add_argument("--out-dir", type=Path)
    parser.add_argument("--target-x", type=float, default=0.5,
                        help="horizontal starting point to attend to, from 0 to 1")
    parser.add_argument("--language", help="local ASR language code, such as zh or en")
    parser.add_argument("--asr-model", help="path to the local ASR model")
    parser.add_argument("--detector-model", type=Path)
    parser.add_argument("--momuse-upstream", type=Path, default=CACHE / "src")
    parser.add_argument("--momuse-checkpoint", type=Path, default=CACHE / "MoMuSE.pt")
    parser.add_argument("--ffmpeg", default="ffmpeg")
    parser.add_argument("--ffprobe", default="ffprobe")
    args = parser.parse_args()
    if not 0 <= args.target_x <= 1:
        parser.error("--target-x must be between 0 and 1")
    if not args.video.is_file():
        parser.error(f"video not found: {args.video}")
    args.video = args.video.resolve()
    args.momuse_checkpoint = args.momuse_checkpoint.resolve()
    if args.out_dir is None:
        now = datetime.now()
        args.out_dir = ROOT / "runs" / now.strftime("%Y%m%d_%H%M%S_%f_p4_active_listening")
    else:
        args.out_dir = args.out_dir.resolve()
    if any((args.out_dir / name).exists()
           for name in ("receipt.json", "receipt.json.tmp", "target.wav", "transcript.txt")):
        parser.error(f"choose a new output directory; previous run files exist in {args.out_dir}")
    return run(args)


if __name__ == "__main__":
    raise SystemExit(main())
