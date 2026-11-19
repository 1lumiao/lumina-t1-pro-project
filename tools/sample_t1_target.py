"""Record the camera XYZ of a marked target pixel in a T1 RGB/cloud archive."""

import argparse
import hashlib
import json
import sys
from pathlib import Path

import cv2
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))
from lumina.observation import validate_intrinsics, validate_times
from lumina.t1_rgbd import decode_image, decode_xyz, optical_point_at_pixel


def checked_member(archive, name, hashes):
    raw = (archive / name).read_bytes()
    if hashlib.sha256(raw).hexdigest() != hashes[name]:
        raise ValueError(f"archive hash mismatch: {name}")
    return raw


def sample(archive, profile_path, output, pixel, rotation, result):
    transfer = archive / "transfer.json"
    if transfer.is_file():
        receipt = json.loads(transfer.read_bytes())
        if receipt["exit_code"] != 0:
            raise ValueError("capture transfer did not finish successfully")
        hashes = {name: item["sha256"] for name, item in receipt["files"].items()}
    else:
        hashes = json.loads((archive / "manifest.json").read_bytes())
    capture = json.loads(checked_member(archive, "capture.json", hashes))
    image, cloud = capture["image"], capture["cloud"]
    if (capture["status"] not in ("paired_with_tf", "paired_without_tf")
            or (image["frame"], cloud["frame"]) != ("head_stereo_right", "head_stereo_right")):
        raise ValueError("expected paired RGB and XYZ both labeled head_stereo_right")
    stamp = image["stamp_ns"]
    validate_times((stamp, cloud["stamp_ns"]), 0, "target RGB and cloud")
    if stamp == 0:
        raise ValueError("target pair requires a positive timestamp")

    profile_raw = profile_path.read_bytes()
    profile = json.loads(profile_raw)
    width, height = image["width"], image["height"]
    source_ref = profile["source_ref"]
    if (profile["image_processing"] != "factory_rectified" or profile["frame"] != image["frame"]
            or profile["image_wh"] != [width, height] or not isinstance(source_ref, str) or not source_ref.strip()):
        raise ValueError("profile requires a sourced rectified intrinsics matrix matching the RGB frame and size")
    intrinsics = np.asarray(profile["intrinsics"], dtype=float)
    validate_intrinsics(intrinsics)
    rgb = decode_image(checked_member(archive, "image.bin", hashes), image, profile.get("channel_order"))
    cloud_raw = checked_member(archive, "cloud.bin", hashes)
    (output / "intrinsics.json").write_bytes(profile_raw)
    result.update(capture_ref=archive.as_posix(), stamp_ns=stamp, frame=image["frame"], image_wh=[width, height],
                  display_rotation_degrees=rotation, intrinsics_source=source_ref,
                  intrinsics_sha256=hashlib.sha256(profile_raw).hexdigest(),
                  archive_sha256={name: hashes[name] for name in ("capture.json", "image.bin", "cloud.bin")},
                  state_association_status=capture.get("state_association", {}).get("status"))
    display = cv2.cvtColor(rgb[::-1, ::-1] if rotation == 180 else rgb, cv2.COLOR_RGB2BGR)
    if pixel is not None:
        x, y = pixel
        if not (0 <= x < width and 0 <= y < height):
            raise ValueError("display pixel is outside the image")
        native = (width - 1 - x, height - 1 - y) if rotation == 180 else (x, y)
        result.update(display_pixel_xy=pixel, native_pixel_xy=native)
        cv2.drawMarker(display, (x, y), (0, 255, 255), cv2.MARKER_CROSS, 15, 1)
    if not cv2.imwrite(str(output / "target.png"), display):
        raise OSError("could not save target preview")
    if pixel is None:
        result["status"] = "awaiting_pixel"
        return
    xyz = decode_xyz(cloud_raw, cloud).astype(np.float64)
    point, index = optical_point_at_pixel(xyz, intrinsics, height, width, *native)
    result.update(status="optical_point_sampled", optical_xyz_m=point.tolist(), cloud_point_index=index)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("archive", type=Path, help="capture run directory")
    parser.add_argument("--intrinsics", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True, help="new directory under runs")
    parser.add_argument("--pixel", type=int, nargs=2, metavar=("X", "Y"), help="pixel in the saved display grid")
    parser.add_argument("--rotation", type=int, choices=(0, 180), default=0, help="display rotation only")
    args = parser.parse_args()
    output = args.output.resolve()
    runs = (ROOT / "runs").resolve()
    if not output.is_relative_to(runs) or output == runs:
        parser.error("output must be a new subdirectory of runs")
    output.mkdir(parents=True, exist_ok=False)
    result = {"status": "rejected", "calibration_accepted": False, "base_transform_exported": False}
    try:
        sample(args.archive.resolve(), args.intrinsics, output, args.pixel, args.rotation, result)
    except (ValueError, KeyError, TypeError, AttributeError, OSError, OverflowError, cv2.error) as error:
        result["error"] = str(error)
    (output / "result.json").write_text(json.dumps(result, ensure_ascii=False, indent=2, allow_nan=False) + "\n",
                                        encoding="utf-8")
    print(result["status"])
    return 1 if result["status"] == "rejected" else 0


if __name__ == "__main__":
    raise SystemExit(main())
