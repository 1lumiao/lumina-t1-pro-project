"""Quality checks for collecting standing hand-eye samples, without fitting calibration."""

import re
from datetime import datetime, timedelta, timezone

import cv2
import numpy as np
from scipy.spatial.transform import Rotation, Slerp

from .t1_rgbd import decode_xyz, projected_optical_samples


PATTERN = (11, 8)
MODEL = np.zeros((PATTERN[0] * PATTERN[1], 3), dtype=np.float64)
MODEL[:, :2] = np.array(np.meshgrid(np.arange(PATTERN[0]), np.arange(PATTERN[1]))).reshape(2, -1).T


def observe_board(rgb):
    gray = cv2.cvtColor(rgb, cv2.COLOR_RGB2GRAY)
    found, corners = cv2.findChessboardCornersSB(gray, PATTERN, cv2.CALIB_CB_NORMALIZE_IMAGE)
    if not found:
        raise ValueError("棋盘 11×8 内角点未识别全，请让整块棋盘入镜")
    grid = corners.reshape(PATTERN[1], PATTERN[0], 2)
    if grid[0, :, 1].mean() > grid[-1, :, 1].mean():
        grid = grid[::-1]
    if grid[:, 0, 0].mean() > grid[:, -1, 0].mean():
        grid = grid[:, ::-1]
    points = np.ascontiguousarray(grid.reshape(-1, 2), dtype=np.float64)
    h, w = rgb.shape[:2]
    if (np.any(np.ptp(points, axis=0) < 44) or np.any(points.min(axis=0) < 8)
            or np.any(points.max(axis=0) > [w - 9, h - 9])):
        raise ValueError("棋盘太小或靠画面边缘，请调整取景")
    return points


def intrinsics(capture):
    camera = capture["calibration_capture"]
    if not camera["perception_pid"].isdigit():
        raise ValueError("没有识别到原厂感知进程")
    at = datetime.fromtimestamp(capture["image"]["stamp_ns"] // 10**9,
                                timezone(timedelta(hours=8))).strftime("%Y-%m-%d %H:%M:%S")
    lines = [line for line in camera["intrinsics_log_tail"] if line[:19] <= at]
    line = max(lines, default="")
    match = re.search(r"output=(\d+)x(\d+).*K_right=\[([^\]]+)\]", line)
    if not match or (int(match[1]), int(match[2])) != (capture["image"]["width"], capture["image"]["height"]):
        raise ValueError("本次没有找到匹配分辨率的原厂右目内参")
    matrix = np.array([[float(value) for value in row.split(",")] for row in match[3].split(";")])
    return matrix, line


def stable_pose(capture):
    t = capture["image"]["stamp_ns"]
    if t != capture["cloud"]["stamp_ns"]:
        raise ValueError("右目和点云尚未同帧")
    state = capture["state_association"]
    if not all(row and row.get("form") == 2 and row.get("is_moving") is False and row.get("is_fallen") is False
               for row in (state.get("before"), state.get("after"))):
        raise ValueError("等 T1 双足停稳后自动采集")
    records = capture["calibration_capture"]["odom"]
    if len(records) < 6:
        raise ValueError("图像附近缺少连续的原厂底盘位姿")
    time = np.array([row["stamp_ns"] - t for row in records], dtype=np.int64)
    index = np.searchsorted(time, 0, side="right")
    if (not np.all(np.diff(time) > 0) or not 0 < index < len(time)
            or time[0] > -100_000_000 or time[-1] < 100_000_000
            or time[index] - time[index - 1] > 40_000_000):
        raise ValueError("原厂位姿与图像时间戳未形成连续包围")
    xyz = np.array([row["xyz"] for row in records], dtype=float)
    quat = np.array([row["xyzw"] for row in records], dtype=float)
    norms = np.linalg.norm(quat, axis=1)
    if not np.isfinite(xyz).all() or not np.allclose(norms, 1, atol=0.001):
        raise ValueError("原厂位姿含无效坐标或旋转")
    quat /= norms[:, None]
    delta = float(np.linalg.norm(np.ptp(xyz, axis=0)))
    swing = float(np.degrees(2 * np.arccos(np.clip(np.abs(quat @ quat.T).min(), 0, 1))))
    if delta > 0.007 or swing > 0.8:
        raise ValueError("机身仍在调整，等姿态稳定后自动采集")
    relative_seconds = time.astype(float) / 1e9
    rotation = Slerp(relative_seconds, Rotation.from_quat(quat))([0]).as_quat()[0]
    return {"xyz": [float(np.interp(0, relative_seconds, axis)) for axis in xyz.T],
            "xyzw": rotation.tolist(), "position_span_mm": 1000 * delta, "rotation_span_deg": swing,
            "odom_bracket_ms": float((time[index] - time[index - 1]) / 1e6),
            "clock_alignment_verified": False}


def inspect_sample(folder, capture, rgb, points):
    pose = stable_pose(capture)
    matrix, line = intrinsics(capture)
    ok, rvec, tvec = cv2.solvePnP(MODEL, points, matrix, None)
    if not ok:
        raise ValueError("棋盘姿态求解失败，请调整视角")
    reprojection, _ = cv2.projectPoints(MODEL, rvec, tvec, matrix, None)
    rms = float(np.sqrt(np.mean(np.sum((points - reprojection.reshape(-1, 2)) ** 2, axis=1))))
    if not np.isfinite(rms) or rms > 1:
        raise ValueError("棋盘角点误差偏大，等画面清晰后再采集")
    h, w = rgb.shape[:2]
    xyz = decode_xyz((folder / "cloud.bin").read_bytes(), capture["cloud"]).astype(float)
    pixels, _ = projected_optical_samples(xyz, matrix, h, w)
    occupied = np.zeros(h * w, dtype=bool)
    occupied[pixels] = True
    hull = cv2.convexHull(np.rint(points).astype(np.int32))
    mask = cv2.fillConvexPoly(np.zeros((h, w), dtype=np.uint8), hull, 1).ravel() != 0
    coverage = float(np.count_nonzero(occupied & mask) / mask.sum())
    if coverage < 0.1:
        raise ValueError("棋盘区域的有效点云太少")
    return {"pose": pose, "corners_px": points.tolist(), "board_rvec_rad": rvec.ravel().tolist(),
            "board_translation_in_squares": tvec.ravel().tolist(), "rms_px": rms, "cloud_coverage": coverage,
            "intrinsics": matrix.tolist(), "intrinsics_log_line": line}


def is_new_pose(current, samples):
    position = np.array(current["xyz"])
    rotation = Rotation.from_quat(current["xyzw"])
    return all(np.linalg.norm(position - old["xyz"]) >= 0.03
               or (rotation.inv() * Rotation.from_quat(old["xyzw"])).magnitude() >= np.deg2rad(3)
               for old in samples)


def angular_span(samples):
    if len(samples) < 2:
        return 0.0, 0.0
    rotation = Rotation.from_quat([sample["xyzw"] for sample in samples])
    relative = (rotation[0].inv() * rotation).as_rotvec()
    singular = np.linalg.svd(relative - relative.mean(axis=0), compute_uv=False)
    return float(np.degrees(np.linalg.norm(relative, axis=1).max())), float(np.degrees(singular[1]) / np.sqrt(len(samples)))
