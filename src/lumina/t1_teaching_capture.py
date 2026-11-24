"""Bounded, subscriber-only capture of one T1 teaching session."""

import json
import math
import os
import re
import shutil
import subprocess
import sys
import threading
import time
from collections import deque
from pathlib import Path

from .teaching_session import write_json


SESSION_ID = re.compile(r"[0-9]{8}_[0-9]{6}_teaching_[0-9a-f]{8}")
JOINT = "/aima/hal/joint/state"
ASR = "/aima/agent/asr_result"
ROOT = Path(__file__).resolve().parents[2]
LATEST_JOINT_FEEDBACK_LIBRARY = Path("/robot/software/deeptouch_arm/libdeeptouch_joint_latest.so")
JOINT_FEEDBACK_CONFIGS = {"echo": "t1_teaching_joint_echo.yaml", "latest": "t1_joint_feedback_latest.yaml"}


def session_path(workspace, session_id):
    if not SESSION_ID.fullmatch(session_id):
        raise ValueError("无效的示教会话编号")
    return workspace / "runs" / session_id


def cancellation_file(run):
    return run.parent / (".cancel-" + run.name)


def status(path):
    file = path / "capture-status.json"
    if not file.is_file():
        return {"status": "starting"}
    result = json.loads(file.read_bytes())
    if result["status"] in ("starting", "recording", "finalizing") and time.time_ns() - result["updated_ns"] > 8_000_000_000:
        return {**result, "status": "blocked", "error": "采集进程已失去响应，原始记录已保留"}
    return result


def learning_lock_path(recording):
    return recording.parent / ('.learn-' + recording.name + '.lock')


def capture_ready_for_learning(receipt):
    state = receipt["status"]
    stopped_ns = receipt.get("stopped_ns")
    raw_stopped = type(stopped_ns) is int and stopped_ns > 0
    return state == "captured" or (raw_stopped and (
        state == "finalizing" or (state == "blocked" and receipt.get("replay_status") in ("encoding", "failed"))))


def stop_capture(path, timeout=180, *, wait_for_video=True, on_request=None):
    if not path.is_dir():
        raise ValueError("找不到这次示教会话")
    marker = path / "stop"
    try:
        marker.touch(exist_ok=False)
    except FileExistsError:
        pass
    if on_request is not None:
        on_request(marker.stat().st_mtime_ns)
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        result = status(path)
        if result["status"] not in ("starting", "recording") and (
                not wait_for_video or result["status"] != "finalizing"):
            return result
        time.sleep(0.15)
    raise RuntimeError("等待板端完成记录超时，可以再次查询这次会话")


def discard_capture(path):
    import fcntl

    if not SESSION_ID.fullmatch(path.name) or path.resolve() != path.parent.resolve() / path.name or path.is_symlink():
        raise ValueError("无效的示教录制目录")
    if not path.is_dir():
        return {"status": "discarded"}
    with learning_lock_path(path).open("a") as learning:
        try:
            fcntl.flock(learning, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError:
            raise RuntimeError("这条录制正在学习") from None
        if any((path / name).exists() for name in ("task.zip", "proposal.json")):
            raise ValueError("这条录制已学习，不能从录制界面丢弃")
        (path / "discard").touch()
        stop_capture(path, timeout=25)
        worker_lock = path / ".capture-worker.lock"
        if not worker_lock.exists():
            worker_lock = path.parent / ".motion.lock"
        with worker_lock.open("a") as lock:
            deadline = time.monotonic() + 1
            while True:
                try:
                    fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
                    break
                except BlockingIOError:
                    if time.monotonic() >= deadline:
                        raise RuntimeError("录制进程还没退出，可再次丢弃") from None
                    time.sleep(.05)
            shutil.rmtree(path)
        return {"status": "discarded"}


def mark_capture(path):
    result = status(path)
    if result["status"] != "recording":
        raise ValueError("机载采集尚未就绪")
    marker = path / "teaching-start"
    try:
        marker.touch(exist_ok=False)
    except FileExistsError:
        pass
    return {**result, "teaching_started_ns": marker.stat().st_mtime_ns}


def mark_node(path, kind='auto', label=''):
    if status(path)['status'] != 'recording' or not (path / 'teaching-start').is_file():
        raise ValueError('请在采集就绪并开始示教后标记节点')
    if kind not in ('auto', 'navigation', 'skill'):
        raise ValueError('未知节点类别')
    record = {'received_ns': time.time_ns(), 'kind': kind, 'label': label.strip()}
    with (path / 'teaching-nodes.jsonl').open('a', encoding='utf-8') as stream:
        stream.write(json.dumps(record, ensure_ascii=False) + '\n')
    return record


def start_capture(workspace, session_id, script, *, joint_only=False, site_map=None):
    path = session_path(workspace, session_id)
    binding = path / "teaching-site-map.json"
    if site_map and joint_only:
        raise ValueError("运控板关节旁路不需要地图绑定")
    if not path.exists():
        path.mkdir(parents=True, exist_ok=False)
        if site_map:
            write_json(binding, site_map)
        command = [sys.executable, str(script), "--workdir", str(workspace), "capture-worker", session_id]
        if joint_only:
            command.append("--joint-only")
        try:
            with (path / "capture-worker.log").open("xb") as log:
                subprocess.Popen(command, stdin=subprocess.DEVNULL, stdout=log, stderr=subprocess.STDOUT,
                                 start_new_session=True)
        except OSError as error:
            pending = path / ".capture-status.tmp"
            write_json(pending, {"status": "blocked", "updated_ns": time.time_ns(), "error": str(error)})
            pending.replace(path / "capture-status.json")
            raise
    elif (json.loads(binding.read_bytes()) if binding.is_file() else None) != site_map:
        raise ValueError("本次示教已绑定另一地图版本")
    deadline = time.monotonic() + 240
    while time.monotonic() < deadline:
        result = status(path)
        if result["status"] != "starting":
            return result
        time.sleep(0.15)
    raise RuntimeError("采集启动未确认，可以用同一会话编号重新查询")


def preferred_joint_feedback_backend():
    return "latest" if LATEST_JOINT_FEEDBACK_LIBRARY.is_file() else "echo"


class JointEcho:
    """Read the newest complete factory joint frame from an AimRT subscriber."""

    def __init__(self, *, backend="echo"):
        executable = "/robot/software/drp/bin/aimrt_main"
        configuration = ROOT / "configs" / JOINT_FEEDBACK_CONFIGS[backend]
        environment = dict(os.environ)
        environment["LD_LIBRARY_PATH"] = "/robot/software/drp/lib:" + environment.get("LD_LIBRARY_PATH", "")
        self.backend = backend
        self.latest = None
        self.process = subprocess.Popen(
            [executable, "--cfg_file_path=" + str(configuration)],
            stdin=subprocess.DEVNULL, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, env=environment,
        )
        self.reader = threading.Thread(target=self.read, daemon=True)
        self.reader.start()

    def read(self):
        pending = b""
        start = re.compile(rb"(?m)^\{\r?$")
        end = re.compile(rb"(?m)^\}\r?\n")
        compact = re.compile(rb"(?m)^\{[^\r\n]*\}\r?\n")
        while True:
            chunk = os.read(self.process.stdout.fileno(), 65536)
            if not chunk:
                return
            pending += chunk
            candidates = [match.span() for match in compact.finditer(pending)]
            endings = list(end.finditer(pending))
            if endings:
                stop = endings[-1].end()
                starts = list(start.finditer(pending, 0, stop))
                if starts:
                    candidates.append((starts[-1].start(), stop))
            if candidates:
                left, right = max(candidates, key=lambda pair: pair[1])
                self.latest = (pending[left:right], time.time_ns(), time.monotonic_ns())
                pending = pending[right:]
            if len(pending) > 131072:
                pending = pending[-65536:]

    def close(self):
        if self.process.poll() is None:
            self.process.terminate()
            try:
                self.process.wait(timeout=1)
            except subprocess.TimeoutExpired:
                self.process.kill()
                self.process.wait(timeout=2)
        self.reader.join(timeout=2)
        self.process.stdout.close()


def joint_readings(rows):
    return {
        row["name"]: {
            key: value if isinstance(value := row.get(key), (int, float)) and math.isfinite(value) else None
            for key in ("position", "velocity", "effort")
        }
        for row in rows if row.get("name")
    }


def joint_sample(payload, received_ns, source):
    header = payload.get("header", {})
    stamp = header.get("stamp", {})
    measurement = header.get("meas_stamp", {})
    source_ns = int(stamp.get("sec", 0)) * 10**9 + int(stamp.get("nanosec", 0))
    measurement_ns = int(measurement.get("sec", 0)) * 10**9 + int(measurement.get("nanosec", 0))
    joints = joint_readings(payload.get("joints", []))
    if not joints:
        return None
    return {"source_ns": source_ns, "measurement_ns": measurement_ns, "received_ns": received_ns,
            "source": source, "joints": joints}


def capture(path, joint_only):
    import fcntl

    with (path / '.capture-worker.lock').open('a') as worker_lock:
        fcntl.flock(worker_lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        _record_capture(path, joint_only)


def _record_capture(path, joint_only):
    import fcntl

    counts = dict.fromkeys(("rgbd", "joint", "mc", "odom", "asr", "mapping", "map_pose"), 0)
    first, last, last_write, sources = {}, {}, {}, {}
    interfaces = {}
    started = time.time_ns()

    def report(stage, **extra):
        pending = path / ".capture-status.tmp"
        write_json(pending, {"status": stage, "updated_ns": time.time_ns(), "started_ns": started,
                             "counts": counts, "first_received_ns": first, "last_received_ns": last,
                             "sources": sources, "interfaces": interfaces,
                             "video": video.snapshot() if video else None, **extra})
        pending.replace(path / "capture-status.json")

    echo = node = lock = video = observer = None
    initialized = False
    try:
        lock = (path.parent / ".motion.lock").open("a")
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        report("starting")
        if not joint_only:
            from .t1_camera_health import ensure_camera
            ensure_camera(path, cancelled=lambda: (path / "stop").exists(),
                          progress=lambda stage: report("starting", camera_stage=stage))
        import numpy as np
        import rclpy
        from PIL import Image
        from rclpy.qos import qos_profile_sensor_data
        from rosidl_runtime_py.convert import message_to_ordereddict
        from rosidl_runtime_py.utilities import get_message
        from .t1_visual_runtime import CLOUD, IMAGE, STATE, decode_pair, stamp_ns

        profile = json.loads((ROOT / "configs" / "t1_agent_rgbd.json").read_bytes())
        if not joint_only:
            from .t1_color import color_metadata
            write_json(path / 'recording-color.json', color_metadata(profile))
            from .t1_teaching_video import TeachingVideo
            video = TeachingVideo(path, profile)
        rclpy.init()
        initialized = True
        node = rclpy.create_node("lumina_teaching_capture", enable_rosout=False, start_parameter_services=False)
        binding = path / "teaching-site-map.json"
        if not joint_only and binding.is_file():
            from .t1_map_board import SavedMapObserver
            from .t1_map_extension import PoseGate, PoseSample, same_pose_solution
            from .t1_teaching_map import FactoryMapBackend

            site = json.loads(binding.read_bytes())
            backend = FactoryMapBackend().attach(node)
            if site["boot_id"] != backend.boot_id():
                raise ValueError("元仔重启后需要重新确认所选地图和位姿")
            observer = SavedMapObserver(backend, site)
            gate = PoseGate()
            last_map_pose = PoseSample(**site["reference_pose"])
            segment = 0
            next_pose = 0.
            tracking = False
        image_cache, cloud_cache = {}, {}
        pairs = deque(maxlen=2)
        next_image = 0

        with (path / "timeline.jsonl").open("x", encoding="utf-8", buffering=1) as timeline:
            def append(stream, record, interval=0):
                received = record["received_ns"]
                if interval and time.monotonic() - last_write.get(stream, -100) < interval:
                    return
                timeline.write(json.dumps({"stream": stream, **record}, ensure_ascii=False, allow_nan=False) + "\n")
                counts[stream] += 1
                first.setdefault(stream, received)
                last[stream] = received
                last_write[stream] = time.monotonic()
                sources[stream] = record["source"]

            def subscribe(topic, kind, callback, required=False):
                try:
                    node.create_subscription(get_message(kind), topic, callback, qos_profile_sensor_data)
                    interfaces[topic] = kind
                except (AttributeError, ImportError, ValueError) as error:
                    interfaces[topic] = str(error)
                    if required:
                        raise

            def camera(message, cache, other):
                stamp = stamp_ns(message)
                received = time.time_ns()
                if video and cache is image_cache and stamp > 0 and abs(received - stamp) <= 1_000_000_000:
                    video.accept(message, stamp, received)
                if stamp <= 0 or abs(received - stamp) > 1_000_000_000 or time.monotonic() < next_image:
                    return
                if stamp in other:
                    partner, partner_received = other.pop(stamp)
                    image, cloud = (message, partner) if cache is image_cache else (partner, message)
                    pairs.append((image, cloud, stamp, max(received, partner_received)))
                else:
                    cache[stamp] = (message, received)
                    if len(cache) > 4:
                        cache.pop(next(iter(cache)))

            def joint(message):
                if time.monotonic() - last_write.get("joint", -100) < .05:
                    return
                sample = joint_sample(message_to_ordereddict(message), time.time_ns(), "factory_ros2")
                if sample:
                    append("joint", sample, .05)

            def mc(message):
                key = (message.form_state.current_form, message.action_info.action_desc,
                       message.action_info.status.value, message.is_moving, message.is_fallen)
                interval = .1 if key == getattr(mc, "previous", None) else 0
                mc.previous = key
                source_ns = stamp_ns(message) if hasattr(message, "header") else 0
                append("mc", dict(zip(("form", "action", "action_status", "moving", "fallen"), key))
                       | {"received_ns": time.time_ns(), "source_ns": source_ns, "source": STATE}, interval)

            def odom(message):
                pose = message.pose.pose
                position, orientation = pose.position, pose.orientation
                values = [position.x, position.y, position.z, orientation.x, orientation.y, orientation.z, orientation.w]
                if all(map(math.isfinite, values)):
                    append("odom", {"received_ns": time.time_ns(), "source_ns": stamp_ns(message), "source": "/odom",
                                    "frame": message.header.frame_id, "child_frame": message.child_frame_id,
                                    "xyz": values[:3], "quaternion_xyzw": values[3:]}, .1)

            def asr(message):
                if message.is_final and message.text.strip():
                    append("asr", {"received_ns": time.time_ns(), "source_ns": stamp_ns(message),
                                   "source": ASR, "text": message.text[:500], "event_id": message.event_id})

            def mapping(message):
                if time.monotonic() - last_write.get('mapping', -100) < 1.:
                    return
                record = {k: getattr(message, k) for k in ('task_id', 'stage', 'state', 'mapping_type')}
                record.update(received_ns=time.time_ns(), source_ns=stamp_ns(message),
                    source='/aima/map/build_state',
                    map_info=message_to_ordereddict(message.map_info),
                    trajectory=[message_to_ordereddict(point) for point in message.trajectory])
                append('mapping', record)
                identity = path / 'teaching-map.json'
                if identity.is_file() and json.loads(identity.read_bytes()).get('task_id') == message.task_id:
                    pending = path / '.mapping-trajectory.tmp'
                    write_json(pending, record)
                    pending.replace(path / 'mapping-trajectory.json')

            subscribe(JOINT, "aimdk_msgs/msg/JointStateArray", joint)
            if not joint_only:
                subscribe(IMAGE, "sensor_msgs/msg/Image", lambda msg: camera(msg, image_cache, cloud_cache), True)
                subscribe(CLOUD, "sensor_msgs/msg/PointCloud2", lambda msg: camera(msg, cloud_cache, image_cache), True)
                subscribe(STATE, "aimdk_msgs/msg/McCommonState", mc, True)
                subscribe("/odom", "nav_msgs/msg/Odometry", odom)
                subscribe('/aima/map/build_state', 'aimdk_msgs/msg/MapBuildState', mapping)
                subscribe(ASR, "aimdk_msgs/msg/AsrResult", asr)
                (path / "rgbd").mkdir()

            began = time.monotonic()
            next_status, last_echo = began, None
            next_disk_check = began
            ready = False
            while not (path / "stop").exists():
                rclpy.spin_once(node, timeout_sec=.03)
                if video and video.error:
                    raise RuntimeError('连续视频记录失败：' + video.error)
                now = time.monotonic()
                if observer and now >= next_pose:
                    report_pose = observer.sample()
                    next_pose = time.monotonic() + .15
                    if report_pose["status"] == "lost":
                        raise RuntimeError("示教过程中原厂地图已切换，保留已录制记录")
                    sample = PoseSample(**report_pose["pose"]) if "pose" in report_pose else None
                    tracking = gate.check(sample, now_ns=report_pose.get("now_ns", 0), matching_map=True,
                                          tracking=report_pose["status"] == "tracking") == "localized"
                    if tracking and sample.stamp_ns > last_map_pose.stamp_ns:
                        if not same_pose_solution(last_map_pose, sample):
                            if not counts["map_pose"]:
                                raise RuntimeError("示教开始时的定位已变化，请核对蓝箭头")
                            segment += 1
                        last_map_pose = sample
                        append("map_pose", {"received_ns": time.time_ns(), "source_ns": sample.stamp_ns,
                                            "source": report_pose["pose_source"], "segment": segment, "pose": vars(sample)})
                if now >= next_disk_check:
                    if shutil.disk_usage(path).free < 256 * 1024 * 1024:
                        raise RuntimeError("板端可用存储低于 256 MiB，已停止录制并保留原始数据")
                    next_disk_check = now + 5
                if joint_only and echo is None and not counts["joint"] and now - began >= 3:
                    echo = JointEcho()
                if echo and echo.latest and echo.latest is not last_echo and now - last_write.get("joint", -100) >= .05:
                    last_echo = echo.latest
                    payload, received, _ = last_echo
                    sample = joint_sample(json.loads(payload), received, "factory_aimrt_iceoryx")
                    if sample:
                        append("joint", sample, .05)
                if pairs and now >= next_image:
                    image, cloud, stamp, received = pairs.pop()
                    pairs.clear()
                    next_image = now + .33
                    try:
                        rgb, depth = decode_pair(image, cloud, profile)
                    except ValueError as error:
                        if str(error) != "no forward cloud points project inside the rectified RGB":
                            raise
                    else:
                        name = f"{counts['rgbd']:05d}"
                        Image.fromarray(rgb).save(path / "rgbd" / f"{name}.jpg", quality=90)
                        np.savez_compressed(path / "rgbd" / f"{name}.npz", depth_m=depth)
                        append("rgbd", {"source_ns": stamp, "received_ns": received, "source": f"{IMAGE}+{CLOUD}",
                                        "frame": profile["frame"], "file_id": name})
                was_ready = ready
                if joint_only:
                    ready = counts["joint"] > 0
                else:
                    ready = counts["rgbd"] > 0 and counts["mc"] > 0 and video.count > 0 and (counts["joint"] > 0 or now - began >= 4)
                    ready = ready and (not observer or counts["map_pose"] > 0)
                if ready != was_ready or now >= next_status:
                    report("recording" if ready else "starting", **({"map_tracking": tracking} if observer else {}))
                    next_status = now + .5
                if not ready and now - began > 17:
                    raise RuntimeError("原厂采集未就绪，收到的流：" + json.dumps(counts, ensure_ascii=False))
        if not ready and not (path / 'discard').exists():
            raise RuntimeError("示教在必需采集流就绪前结束")
        if video:
            video.close()
    except Exception as error:
        report("blocked", error=str(error))
        raise
    finally:
        if video and video.thread.is_alive():
            video.close()
        if echo:
            echo.close()
        if node:
            node.destroy_node()
        if initialized:
            rclpy.shutdown()
        if lock:
            lock.close()

    discard = path / 'discard'
    stop = path / 'stop'
    stopped_ns = None
    try:
        stopped_ns = stop.stat().st_mtime_ns

        def finalizing():
            report('finalizing', stop_reason='requested', stopped_ns=stopped_ns, replay_status='encoding')

        if video and not discard.exists():
            finalizing()
            marked = path / 'teaching-start'
            video.encode(marked.stat().st_mtime_ns if marked.exists() else started,
                         stopped_ns, heartbeat=finalizing, cancelled=discard.exists)
        report('discarded' if discard.exists() else 'captured', stop_reason='requested', stopped_ns=stopped_ns)
    except Exception as error:
        if stopped_ns is not None and video and not discard.exists():
            report('blocked', error=str(error), stopped_ns=stopped_ns, replay_status='failed')
        else:
            report('blocked', error=str(error))
        raise
