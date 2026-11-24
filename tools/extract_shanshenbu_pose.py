"""Extract timestamped human landmarks from a full-body teaching clip."""

import argparse
from pathlib import Path

import cv2
import mediapipe as mp
import numpy as np


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("source", type=Path)
    parser.add_argument("pose_model", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("--start", type=float, required=True)
    parser.add_argument("--end", type=float, required=True)
    args = parser.parse_args()

    capture = cv2.VideoCapture(str(args.source))
    fps = capture.get(cv2.CAP_PROP_FPS)
    if not capture.isOpened() or not 0 < fps or not 0 <= args.start < args.end:
        raise ValueError("A readable video and a positive time interval are required")
    first, last = round(args.start * fps), round(args.end * fps)
    capture.set(cv2.CAP_PROP_POS_FRAMES, first)
    options = mp.tasks.vision.PoseLandmarkerOptions(
        base_options=mp.tasks.BaseOptions(model_asset_path=str(args.pose_model)),
        running_mode=mp.tasks.vision.RunningMode.VIDEO,
    )
    world, pixels, visibility = [], [], []
    with mp.tasks.vision.PoseLandmarker.create_from_options(options) as detector:
        for frame in range(first, last):
            ok, bgr = capture.read()
            if not ok:
                raise EOFError(f"Video ended at frame {frame} before requested frame {last}")
            height, width = bgr.shape[:2]
            rgb = cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB)
            image = mp.Image(image_format=mp.ImageFormat.SRGB, data=rgb)
            pose = detector.detect_for_video(image, round(frame * 1000 / fps))
            if pose.pose_world_landmarks:
                world.append([[p.x, p.y, p.z] for p in pose.pose_world_landmarks[0]])
                pixels.append([[p.x * width, p.y * height] for p in pose.pose_landmarks[0]])
                visibility.append([p.visibility for p in pose.pose_landmarks[0]])
            else:
                world.append(np.full((33, 3), np.nan))
                pixels.append(np.full((33, 2), np.nan))
                visibility.append(np.zeros(33))
    capture.release()
    np.savez_compressed(args.output, person_xyz=np.asarray(world), pixels=np.asarray(pixels),
                        visibility=np.asarray(visibility), source_time=np.arange(first, last) / fps,
                        fps=fps, image_wh=[width, height])
    detected = np.isfinite(world).all(axis=(1, 2)).sum()
    print(f"Detected {detected}/{last - first} frames at {fps:.5f} fps")


if __name__ == "__main__":
    main()
