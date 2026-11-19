"""Restore missing factory RGB/cloud streams before teaching or task execution."""
import json
from pathlib import Path
import subprocess
import tempfile
import time

from .teaching_session import write_json


def ensure_camera(output, *, cancelled=lambda: False, progress=None, allow_recovery=True, boot=False):
    import fcntl
    import rclpy
    from rclpy.context import Context
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.qos import qos_profile_sensor_data
    from rosidl_runtime_py.utilities import get_message

    output = Path(output)
    output.mkdir(parents=True, exist_ok=True)
    report = {"boot_id": Path("/proc/sys/kernel/random/boot_id").read_text().strip(),
              "motion_commands_sent": False, "restarted": False, "stages": []}
    context = Context()
    rclpy.init(context=context)
    node = rclpy.create_node("lumina_camera_readiness", context=context, enable_rosout=False,
                            start_parameter_services=False)
    executor = SingleThreadedExecutor(context=context)
    executor.add_node(node)
    images, clouds, latest = {}, {}, {}
    last_event = 0.

    def emit(stage, **detail):
        nonlocal last_event
        last_event = time.monotonic()
        report.update(stage=stage, **detail)
        report["stages"].append({"stage": stage, "time_ns": time.time_ns()})
        write_json(output / "camera-health.json", report)
        if progress:
            progress(stage)
        print(json.dumps({"event": "camera_health", "stage": stage, "restarted": report["restarted"], **detail},
                         ensure_ascii=False), flush=True)

    def stamp(msg):
        return msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec

    def receive(msg, cache):
        cache[stamp(msg)] = msg
        while len(cache) > 12:
            cache.pop(next(iter(cache)))

    def state(msg):
        latest["state"] = msg, time.monotonic()

    def spin():
        nonlocal last_event
        if cancelled():
            raise InterruptedError("相机准备已取消")
        executor.spin_once(timeout_sec=.05)
        if progress and time.monotonic() - last_event >= .5:
            progress(report.get("stage", "checking"))
            last_event = time.monotonic()

    def paired():
        now = node.get_clock().now().nanoseconds
        for timestamp in sorted(images.keys() & clouds.keys(), reverse=True):
            image, cloud = images[timestamp], clouds[timestamp]
            if (0 <= now - timestamp <= 1_000_000_000 and image.width and image.height
                    and len(image.data) and cloud.width * cloud.height and len(cloud.data)):
                return {"capture_ns": timestamp, "width": image.width, "height": image.height,
                        "cloud_points": cloud.width * cloud.height}
        return None

    def probe(seconds):
        deadline = time.monotonic() + seconds
        while time.monotonic() < deadline:
            spin()
            evidence = paired()
            if evidence:
                return evidence
        return None

    def body_state():
        entry = latest.get("state")
        if entry is None or time.monotonic() - entry[1] > 1.:
            return "缺少新鲜原厂机身状态"
        if entry[0].is_moving or entry[0].is_fallen:
            return "机身正在运动或跌倒"
        return None

    def stationary():
        reason = body_state()
        if reason:
            raise RuntimeError(reason + "，未重启相机模块")

    def running(app):
        return subprocess.run(["pgrep", "-x", app], capture_output=True, text=True, timeout=3).returncode == 0

    def restart(app):
        stationary()
        emit("restarting_" + app)
        for action in ("stop-app", "start-app"):
            if action == "stop-app" and not running(app):
                continue
            with tempfile.TemporaryFile() as log:
                command = subprocess.Popen(["/usr/local/bin/yamo", "em", action, app],
                                           stdin=subprocess.DEVNULL, stdout=log, stderr=log)
                deadline = time.monotonic() + 15
                try:
                    while command.poll() is None:
                        if time.monotonic() > deadline:
                            raise RuntimeError(f"原厂 {app} {action} 超时")
                        spin()
                finally:
                    if command.poll() is None:
                        command.kill()
                    command.wait(timeout=3)
                log.seek(0)
                detail = log.read().decode("utf-8", "replace")
            report.setdefault("commands", []).append({"app": app, "action": action, "code": command.returncode,
                                                       "output": detail})
            if command.returncode:
                raise RuntimeError(f"原厂 {app} {action} 失败：{detail}")
            # YAMO acknowledges stop before the camera process has released its
            # devices. Wait for that asynchronous shutdown before starting it.
            deadline = time.monotonic() + 30
            expected = action == "start-app"
            while running(app) != expected:
                if time.monotonic() > deadline:
                    raise RuntimeError(f"原厂 {app} 未完成 {action}")
                spin()
        settle = time.monotonic() + 5
        while time.monotonic() < settle:
            spin()

    lock = None
    try:
        node.create_subscription(get_message("sensor_msgs/msg/Image"), "/percep/stereo/right",
                                 lambda msg: receive(msg, images), qos_profile_sensor_data)
        node.create_subscription(get_message("sensor_msgs/msg/PointCloud2"), "/percep/cloud",
                                 lambda msg: receive(msg, clouds), qos_profile_sensor_data)
        node.create_subscription(get_message("aimdk_msgs/msg/McCommonState"), "/aima/mc/common/state",
                                 state, qos_profile_sensor_data)
        emit("checking")
        # Give the factory stack time to publish normally during a cold boot.
        evidence = probe(25 if boot else 6)
        if evidence:
            emit("ready", status="ready", observation=evidence)
            return report
        if not allow_recovery:
            raise RuntimeError("原厂 RGB-D 未就绪；本次只读预览没有重启模块")
        if boot and body_state():
            emit("waiting_for_body_state")
            deadline = time.monotonic() + 35
            while body_state() and time.monotonic() < deadline:
                spin()
                evidence = paired()
                if evidence:
                    emit("ready", status="ready", observation=evidence)
                    return report
        lock = Path("/tmp/lumina-camera-recovery.lock").open("a")
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        stationary()
        report["restarted"] = True
        restart("hal_camera")
        restart("percep")
        images.clear()
        clouds.clear()
        emit("waiting_for_frames")
        evidence = probe(18)
        if evidence is None:
            raise RuntimeError("原厂相机和感知重启后仍未收到新鲜同帧 RGB-D")
        emit("ready", status="ready", observation=evidence)
        return report
    except Exception as error:
        emit("failed", status="failed", error=str(error))
        raise
    finally:
        if lock:
            lock.close()
        executor.remove_node(node)
        executor.shutdown()
        node.destroy_node()
        rclpy.shutdown(context=context)
