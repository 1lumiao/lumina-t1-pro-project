"""Local browser console for read-only T1 calibration acquisition."""

import argparse
import hashlib
import hmac
import json
import threading
from pathlib import Path
from uuid import uuid4

import cv2
from flask import Flask, abort, jsonify, render_template_string, request, send_file

from ssh_readonly import ROOT, save
from ssh_calibration_stream import CalibrationStream
from ssh_rgbd_capture import capture
from lumina.platform.ssh_delivery import validate_run_id
from lumina.t1_calibration_capture import angular_span, inspect_sample, is_new_pose, observe_board
from lumina.t1_rgbd import decode_image


TARGET = 30
INVENTORY = "20261106_p1_firstlink_004"
TEMPLATE = ROOT / "src/lumina/t1_calibration_web.html"


class Campaign:
    def __init__(self, folder, capture_fn=capture):
        self.folder = folder
        self.folder.mkdir(parents=True, exist_ok=True)
        self.manifest = folder / "manifest.json"
        self.preview = folder / "latest.jpg"
        self.lock = threading.Lock()
        self.capture = capture_fn
        if not self.manifest.exists():
            save(self.manifest, {"schema_version": 1, "target": TARGET, "samples": [],
                                 "calibration_accepted": False})

    def state(self):
        manifest = json.loads(self.manifest.read_bytes())
        samples = manifest["samples"]
        latest_path = self.folder / "latest-review.json"
        latest = json.loads(latest_path.read_bytes()) if latest_path.exists() else {}
        angle, second_axis = angular_span([row["pose"] for row in samples])
        return {"count": len(samples), "target": TARGET, "busy": self.lock.locked(),
                "preview": latest.get("preview"), "latest": latest, "angle_deg": angle,
                "second_axis_deg": second_axis, "samples": [{key: row[key] for key in ("number", "stamp_ns", "rms_px")}
                                                             for row in samples[-5:]][::-1]}

    def sample(self, *, preview_only):
        if not self.lock.acquire(blocking=False):
            return {"status": "busy", "message": "采集正在进行"}, 409
        try:
            return self._sample(preview_only=preview_only)
        finally:
            self.lock.release()

    def _sample(self, *, preview_only):
        manifest = json.loads(self.manifest.read_bytes())
        samples = manifest["samples"]
        if len(samples) >= TARGET and not preview_only:
            return {"status": "complete", "message": "已采够 30 条"}, 200
        attempt = "webcal_" + uuid4().hex[:16]
        folder = self.folder / "attempts" / attempt
        review = {"attempt": attempt, "status": "waiting", "message": "正在等待可用样本", "preview": None}
        retained = False
        try:
            receipt = self.capture(INVENTORY, attempt, "brain", factory_dds=True, calibration=True, local_output=folder)
            if "capture_ms" in receipt:
                review["capture_ms"] = receipt["capture_ms"]
            if receipt.get("exit_code") != 0 or set(receipt["files"]) != {"capture.json", "image.bin", "cloud.bin"}:
                raise ValueError("暂未收到右目和点云，请确认机器人在线且相机有帧")
            for name, metadata in receipt["files"].items():
                raw = (folder / name).read_bytes()
                if len(raw) != metadata["bytes"] or hashlib.sha256(raw).hexdigest() != metadata["sha256"]:
                    raise ValueError("回收文件校验失败，正在等待下一帧")
            capture_record = json.loads((folder / "capture.json").read_bytes())
            rgb = decode_image((folder / "image.bin").read_bytes(), capture_record["image"], "bgr")
            bgr = cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR)
            points = None
            try:
                points = observe_board(rgb)
                cv2.drawChessboardCorners(bgr, (11, 8), points.astype("float32").reshape(-1, 1, 2), True)
            finally:
                ok, jpg = cv2.imencode(".jpg", bgr, [cv2.IMWRITE_JPEG_QUALITY, 92])
                if ok:
                    temporary = self.preview.with_suffix(".partial")
                    temporary.write_bytes(jpg.tobytes())
                    temporary.replace(self.preview)
                    review["preview"] = attempt
            quality = inspect_sample(folder, capture_record, rgb, points)
            camera = capture_record["calibration_capture"]
            if len(camera["odom_publisher_gid"]) != 1:
                raise ValueError("未发现唯一的原厂里程计发布者")
            identity = {key: camera[key] for key in ("brain_boot_id", "odom_publisher_gid", "perception_pid")}
            identity["intrinsics"] = quality["intrinsics"]
            if samples and identity != manifest["source"]:
                raise ValueError("位姿源或相机已重启，需要新批次以避免混用参考系")
            review.update(rms_px=quality["rms_px"], coverage=quality["cloud_coverage"],
                          bracket_ms=quality["pose"]["odom_bracket_ms"])
            if not is_new_pose(quality["pose"], [row["pose"] for row in samples]):
                review.update(status="duplicate", message="当前姿态与已保存样本接近，请调整站位或朝向")
            elif preview_only:
                review.update(status="ready", message="本组符合保存条件")
            else:
                number = len(samples) + 1
                save(folder / "quality.json", quality)
                samples.append({"number": number, "stamp_ns": capture_record["image"]["stamp_ns"],
                                "path": f"attempts/{attempt}", "pose": quality["pose"], "rms_px": quality["rms_px"]})
                manifest["source"] = identity
                save(self.manifest, manifest)
                retained = True
                review.update(status="saved", message=f"已保存第 {number:02d} 条样本")
        except (ValueError, OSError, KeyError, TypeError, RuntimeError, cv2.error) as error:
            review["message"] = str(error) or type(error).__name__
        finally:
            if folder.is_dir():
                save(folder / "review.json", review)
                if not retained:
                    for name in ("image.bin", "cloud.bin"):
                        (folder / name).unlink(missing_ok=True)
            if review["preview"] is None and (self.folder / "latest-review.json").exists():
                review["preview"] = json.loads((self.folder / "latest-review.json").read_bytes()).get("preview")
            save(self.folder / "latest-review.json", review)
        return review, 200


def make_app(campaign, port):
    app = Flask(__name__)
    token = uuid4().hex

    @app.before_request
    def local_host_only():
        if request.host not in (f"127.0.0.1:{port}", f"localhost:{port}"):
            abort(403)

    @app.after_request
    def no_cache(response):
        response.headers["Cache-Control"] = "no-store"
        return response

    @app.get("/")
    def home():
        return render_template_string(TEMPLATE.read_text(encoding="utf-8"), token=token, campaign=campaign.folder.name)

    @app.get("/api/state")
    def status():
        return jsonify(campaign.state())

    @app.post("/api/sample")
    def sample():
        if not hmac.compare_digest(request.headers.get("X-Lumina-Token", ""), token):
            abort(403)
        body = request.get_json()
        if not isinstance(body, dict) or type(body.get("preview_only")) is not bool:
            abort(400)
        result, code = campaign.sample(preview_only=body["preview_only"])
        return jsonify(result), code

    @app.get("/preview.jpg")
    def preview():
        if not campaign.preview.is_file():
            abort(404)
        return send_file(campaign.preview, mimetype="image/jpeg", conditional=False)

    @app.get("/manifest.json")
    def manifest():
        return send_file(campaign.manifest, mimetype="application/json", conditional=False)

    return app


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--campaign", default="20261109_p3_web_cal_001")
    parser.add_argument("--port", type=int, default=8765)
    args = parser.parse_args()
    validate_run_id(args.campaign)
    cv2.setNumThreads(1)
    cv2.ocl.setUseOpenCL(False)
    stream = CalibrationStream()
    campaign = Campaign(ROOT / "runs" / args.campaign, stream.capture)
    try:
        make_app(campaign, args.port).run(host="127.0.0.1", port=args.port, threaded=True, use_reloader=False)
    finally:
        stream.close()


if __name__ == "__main__":
    main()
