"""Read archived OEM calibration, compose a candidate, and replay a chessboard batch.

No SSH, ROS, TF publication, controller configuration, or hand-eye fitting.
"""

import argparse
import hashlib
import json
import sys
from pathlib import Path

import cv2
import numpy as np
import yaml
from scipy.spatial.transform import Rotation

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))
from lumina.t1_factory_calibration import rectified_right_to_base
from lumina.t1_calibration_capture import MODEL, intrinsics, stable_pose
from lumina.t1_rgbd import decode_xyz, projected_optical_samples


def read(path):
    return json.loads(path.read_bytes())


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def factory_record(records, name):
    found = [r for r in records if Path(r["path"]).name == name]
    if len(found) != 1:
        raise ValueError(f"expected one archived {name}")
    record = found[0]
    if hashlib.sha256(record["text"].encode("utf-8")).hexdigest() != record["sha256"]:
        raise ValueError(f"archived content hash mismatch: {name}")
    return record, yaml.safe_load(record["text"])


def replay(campaign, candidate):
    if (campaign / "campaign-disposition.json").exists():
        raise ValueError("campaign has a disposition; do not use automatically")
    manifest = read(campaign / "manifest.json")
    observations = []
    for row in manifest["samples"]:
        folder = (campaign / row["path"]).resolve()
        if not folder.is_relative_to(campaign / "attempts"):
            raise ValueError("sample path outside campaign attempts")
        transfer = read(folder / "transfer.json")
        if transfer["exit_code"] != 0:
            raise ValueError("failed sample transfer")
        for name in ("capture.json", "image.bin", "cloud.bin"):
            if digest(folder / name) != transfer["files"][name]["sha256"]:
                raise ValueError(f"sample hash mismatch: {folder.name}/{name}")
        capture, quality = read(folder / "capture.json"), read(folder / "quality.json")
        if capture["image"]["frame"] != "head_stereo_right" or capture["cloud"]["frame"] != "head_stereo_right":
            raise ValueError("expected archived right optical frame")
        if capture["image"]["stamp_ns"] != capture["cloud"]["stamp_ns"]:
            raise ValueError("RGB/cloud timestamps differ")
        for key in ("brain_boot_id", "odom_publisher_gid", "perception_pid"):
            if capture["calibration_capture"][key] != manifest["source"][key]:
                raise ValueError("capture source changed within campaign")
        k, _ = intrinsics(capture)
        np.testing.assert_array_equal(k, manifest["source"]["intrinsics"])
        corners = np.array(quality["corners_px"], dtype=float)
        ok, rv, tv = cv2.solvePnP(MODEL, corners, k, None)
        if not ok:
            raise ValueError("PnP failed")
        board_rotation = cv2.Rodrigues(rv)[0]
        xyz = decode_xyz((folder / "cloud.bin").read_bytes(), capture["cloud"]).astype(float)
        h, w = capture["image"]["height"], capture["image"]["width"]
        pixels, indices = projected_optical_samples(xyz, k, h, w)
        hull = cv2.convexHull(np.rint(corners).astype(np.int32))
        mask = cv2.fillConvexPoly(np.zeros((h, w), np.uint8), hull, 1)
        inside = cv2.erode(mask, np.ones((5, 5), np.uint8)).ravel()[pixels] != 0
        normal = board_rotation[:, 2]
        scale = float(np.median(xyz[indices[inside]] @ normal / (tv.ravel() @ normal)))
        if not np.isfinite(scale) or scale <= 0:
            raise ValueError("invalid cloud-derived board scale")
        pose = stable_pose(capture)
        odom = np.eye(4)
        odom[:3, :3] = Rotation.from_quat(pose["xyzw"]).as_matrix()
        odom[:3, 3] = pose["xyz"]
        observations.append((row, board_rotation, tv.ravel(), odom, scale))
    if len(observations) < 2:
        raise ValueError("need multiple archived samples for consistency comparison")
    scale = float(np.median([r[4] for r in observations]))
    worlds, rows = [], []
    for row, rotation, translation, odom, _ in observations:
        board = np.eye(4)
        board[:3, :3], board[:3, 3] = rotation, translation * scale
        base_board = candidate @ board
        world = odom @ base_board
        worlds.append(world)
        rows.append({"number": row["number"], "sample_path": row["path"],
                     "board_origin_optical_m": board[:3, 3].tolist(),
                     "board_origin_factory_base_candidate_m": base_board[:3, 3].tolist(),
                     "board_origin_odom_candidate_m": world[:3, 3].tolist()})
    worlds = np.array(worlds)
    center = worlds[:, :3, 3].mean(axis=0)
    errors = np.linalg.norm(worlds[:, :3, 3] - center, axis=1)
    rotations = Rotation.from_matrix(worlds[:, :3, :3])
    angles = np.degrees((rotations.mean().inv() * rotations).magnitude())
    for row, error in zip(rows, errors):
        row["fixed_board_position_residual_mm"] = float(error * 1000)
    return {"sample_count": len(rows), "raw_artifacts_verified": len(rows) * 3,
            "manifest_sha256": digest(campaign / "manifest.json"),
            "scale_source": "existing camera cloud, not independent physical measurement",
            "cloud_implied_square_mm": scale * 1000,
            "board_position_rms_mm": float(np.sqrt(np.mean(errors ** 2)) * 1000),
            "board_position_max_mm": float(errors.max() * 1000),
            "board_rotation_rms_deg": float(np.sqrt(np.mean(angles ** 2))),
            "metric_scope": "same-batch fixed-board/odom consistency, not ground-truth extrinsic error",
            "per_frame": rows}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--archive", type=Path, default=ROOT / "runs/20261107_a_calibration_provenance_011/calibrations.json")
    parser.add_argument("--rectification", type=Path, default=ROOT / "runs/20261107_a_rectification_004/rectification-diagnostic.json")
    parser.add_argument("--campaign", type=Path, default=ROOT / "runs/20261109_p3_web_cal_003")
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    output = args.output.resolve()
    if not output.is_relative_to(ROOT / "runs"):
        parser.error("output must be a new directory under runs")
    output.mkdir(parents=True, exist_ok=False)
    archive = read(args.archive)
    records = archive["brain"]["data"]["calibrations"]
    ext_record, ext = factory_record(records, "sensor_extrinsics_T.yaml")
    calib_record, _ = factory_record(records, "sensor_calib_params.yaml")
    entries = [r for r in ext["extrinsics"] if (r["source"], r["target"]) == ("base_link", "stereo_right")]
    if len(entries) != 1:
        raise ValueError("expected exactly one factory right extrinsic")
    rectification = read(args.rectification)["models"]
    r2 = np.asarray(rectification["pinhole"]["R2"])
    np.testing.assert_allclose(r2, rectification["fisheye"]["R2"], atol=1e-12)
    candidate = rectified_right_to_base(entries[0], r2)
    result = {"status": "factory_candidate_composed_offline", "robot_connected": False,
              "calibration_accepted": False, "tf_required_for_offline_conversion": False,
              "source_frame_candidate": "head_stereo_right", "factory_raw_frame": "stereo_right",
              "target_frame_from_factory_file": "base_link", "units": "m",
              "composition": "T_base_raw_right @ blockdiag(R2.T, 1)",
              "candidate_base_from_optical": candidate.tolist(),
              "factory_entry": entries[0], "R_rectified_from_raw": r2.tolist(),
              "factory_calibration_pairing_md5_matches": ext["sensor_calib_params_md5"] == calib_record["md5"],
              "applicability_pending": ["current physical base_link / installation applicability",
                                        "runtime right/cloud optical origin contract",
                                        "factory calibration file pairing"],
              "source_files": [{"path": str(p.resolve()), "sha256": digest(p)} for p in (args.archive, args.rectification)],
              "factory_files": [{k: r[k] for k in ("path", "sha256")} for r in (ext_record, calib_record)],
              "replay": replay(args.campaign.resolve(), candidate)}
    (output / "result.json").write_text(json.dumps(result, ensure_ascii=False, indent=2, allow_nan=False) + "\n", encoding="utf-8")
    print(json.dumps({"status": result["status"], "camera_origin_factory_base_m": candidate[:3, 3].tolist(),
                      "replay": {k: v for k, v in result["replay"].items() if k != "per_frame"}}, ensure_ascii=False))


if __name__ == "__main__":
    main()
