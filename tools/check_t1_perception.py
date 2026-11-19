"""Recheck the archived T1 image, SoM, and optical depth without a base transform."""
import argparse
import hashlib
import io
import json
import sys
from pathlib import Path

import cv2
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))
from lumina.bumble_prompts import BumblePrompts
from lumina.gsam import BumbleGsam, segment_frame
from lumina.observation import validate_intrinsics, validate_times


def checked_bytes(path, digest):
    data = path.read_bytes()
    if hashlib.sha256(data).hexdigest() != digest:
        raise ValueError(f"archive hash mismatch: {path.name}")
    return data


def inspect_archive(archive, output, result, gsam_device, sam_device):
    capture_raw = (archive / "capture.json").read_bytes()
    capture = json.loads(capture_raw)
    if capture["status"] != "paired_without_tf" or capture["image"]["frame"] != capture["cloud"]["frame"]:
        raise ValueError("expected a paired camera-frame archive")
    image_ns, cloud_ns = capture["image"]["stamp_ns"], capture["cloud"]["stamp_ns"]
    validate_times((image_ns, cloud_ns), capture["max_skew_ns"], "RGB and cloud")
    evidence = json.loads((archive / "camera-upright/result.json").read_bytes())
    if evidence["display_rotation_degrees"] != 180:
        raise ValueError("this diagnostic expects the archived 180-degree display correction")
    digest = evidence["source_observation_sha256"]
    raw = checked_bytes(archive / "camera-frame-only/optical-observation.npz", digest)
    with np.load(io.BytesIO(raw), allow_pickle=False) as source:
        rgb, depth, intrinsics = (source[key] for key in ("rgb", "depth_m", "intrinsics"))
    expected = (capture["image"]["height"], capture["image"]["width"])
    if rgb.shape != (*expected, 3) or rgb.dtype != np.uint8 or depth.shape != expected or depth.dtype.kind != "f":
        raise ValueError("archive RGB and optical depth must share the captured pixel grid")
    validate_intrinsics(intrinsics)
    display = np.ascontiguousarray(rgb[::-1, ::-1])
    result.update(
        capture=archive.name, capture_sha256=hashlib.sha256(capture_raw).hexdigest(),
        source_observation_sha256=digest, rgb_ns=image_ns, cloud_ns=cloud_ns,
        frame=capture["image"]["frame"], display_rotation_degrees=180,
        base_transform_available=False, motion_commands_sent=False,
    )
    if gsam_device:
        result["gsam"] = {}
        gsam = BumbleGsam(ROOT, result["gsam"], gsam_device, sam_device=sam_device)
        queries = []
        result["gsam"]["queries"] = queries
        display_mask = segment_frame(display, "selection", gsam.segment, queries)
        native_mask = np.ascontiguousarray(display_mask[::-1, ::-1])
        result["mask_source"] = "local_gsam"
    else:
        mask_raw = checked_bytes(archive / "camera-upright/instances-native-grid.npy",
                                 evidence["native_mask_sha256"])
        native_mask = np.load(io.BytesIO(mask_raw), allow_pickle=False)
        display_mask = native_mask[::-1, ::-1]
        result.update(mask_source="archived_gsam", gsam=evidence["gsam"])
    if native_mask.shape != expected or native_mask.dtype != np.uint8:
        raise ValueError("instance labels must be uint8 on the captured pixel grid")
    labels = [int(label) for label in np.unique(display_mask) if label]
    if not 1 <= len(labels) <= 26:
        raise ValueError("SoM needs between 1 and 26 foreground instances")
    boxes = []
    for label in labels:
        y, x = np.where(display_mask == label)
        boxes.append((label, int(x.min()), int(y.min()), int(x.max()), int(y.max())))
    boxes.sort(key=lambda box: box[1:3])
    adapter = BumblePrompts(ROOT)
    som, objects = adapter.draw_boxes(display, boxes, adapter._style(display),
                                      {"bbox_ignore_ids": [0], "bbox_id2dist": dict.fromkeys(labels)})
    marks = {}
    height, width = expected
    for obj in objects:
        label, x1, y1, x2, y2 = obj.bbox
        x, y = width - 1 - (x1 + x2) // 2, height - 1 - (y1 + y2) // 2
        measured = depth[(native_mask == label) & np.isfinite(depth) & (depth > 0)]
        center = float(depth[y, x])
        valid = native_mask[y, x] == label and np.isfinite(center) and center > 0
        marks[obj.obj_id] = {
            "instance_id": int(label), "bbox_xyxy": [x1, y1, x2, y2],
            "native_pixel_for_display_center": [x, y], "measured_pixels": int(measured.size),
            "center_optical_z_m": center if valid else None,
            "median_optical_z_m": float(np.median(measured)) if measured.size else None,
            "distance_m": None,
            "parameter_rejection": "missing validated optical-to-base transform" if valid
            else f"invalid center depth for SoM ID {obj.obj_id}",
        }
    for name, array in (("rgb.png", display), ("som.png", som)):
        if not cv2.imwrite(str(output / name), cv2.cvtColor(array, cv2.COLOR_RGB2BGR)):
            raise OSError(f"could not write {name}")
    mask_path = output / "instances-native-grid.npy"
    np.save(mask_path, native_mask, allow_pickle=False)
    result.update(status="camera_frame_checked", marks=marks, instance_count=len(marks),
                  native_mask_sha256=hashlib.sha256(mask_path.read_bytes()).hexdigest())


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("archive", type=Path)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--gsam", choices=("cpu", "cuda"), help="regenerate the mask instead of reading the archive")
    parser.add_argument("--sam-device", choices=("cpu", "cuda"), default="cuda",
                        help="HQ-SAM device when regenerating the mask (default: cuda)")
    args = parser.parse_args()
    output = args.output.resolve()
    if not output.is_relative_to((ROOT / "runs").resolve()):
        parser.error("output must be a new subdirectory of runs")
    output.mkdir(parents=True, exist_ok=False)
    result = {"status": "rejected", "mode": "camera_frame_only", "model_invocations": 0}
    try:
        inspect_archive(args.archive.resolve(), output, result, args.gsam, args.sam_device)
    except (KeyError, ValueError, TypeError, AttributeError, OSError, RuntimeError, ImportError, cv2.error) as error:
        result["error"] = str(error)
    path = output / "result.json"
    path.write_text(json.dumps(result, ensure_ascii=False, indent=2, allow_nan=False), encoding="utf-8")
    print(json.dumps({"status": result["status"], "result": str(path)}, ensure_ascii=False))
    return 1 if result["status"] == "rejected" else 0


if __name__ == "__main__":
    raise SystemExit(main())
