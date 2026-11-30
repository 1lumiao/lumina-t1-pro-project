"""Factory site-map operations and map-bound navigation on the brain board."""

from array import array
from collections import deque
from contextlib import ExitStack
from dataclasses import asdict
import io
import json
import math
import os
from pathlib import Path
import shlex
import subprocess
import time
import sys
import threading
import traceback
from types import SimpleNamespace
from uuid import uuid4

import numpy as np
from PIL import Image

from .t1_factory_map import MAP_ID
from .t1_map_extension import PoseSample, decode_keepout_mask, same_pose_solution
from .t1_map_navigation import (
    COSTMAP_NODES, GLOBAL_MAP, LIVE_KEEPOUT_TOPIC, LOCALIZATION, SLAM, FactoryBaseReader, FactoryMapRequestRejected, FactoryPathUnavailable,
    LocalizationUnavailable, MapLoadBinding, MapNavigation,
    bound_costmap_service, geometry_matches, keepout_message, keepout_publisher, latest_localization_tf,
    planar_pose, read_factory_navigation_grid, resolve_factory_map, saved_pose_sample,
)
from .t1_map_workspace import (
    MAX_PREVIEW_METADATA, MAX_PREVIEW_PNG, PREVIEW_HEADER, PREVIEW_MAGIC, Geometry, digest, encode, heading, native_inventory, render_grid, write_record,
)
from .t1_mapped_route import rigid_alignment, transform_pose
from .t1_native_navigation import GRID, FactoryNavigation, fresh_base_odometry, stamp_ns, yaw_of
from .t1_rgbd import decode_image
from .t1_teaching_capture import cancellation_file
from .t1_teaching_map import FactoryMapBackend, TeachingMap
from .t1_visual_runtime import IMAGE, Robot, wait_for_navigation_body


MAPPING_CAMERA_TOPICS = ("/percep/stereo/left", "/percep/stereo/right")
MAPPING_POSE_TOPICS = (LOCALIZATION, "/odometry", "/map_loop_kf_odom", "/keyframe_pose")
FACTORY_KEEPOUT_TOPIC = "/keepout_zones"


def report_progress(detail):
    print(encode({"event": "site_map_progress", "detail": detail}), flush=True)


class SiteMapping(TeachingMap):
    def __init__(self, path, backend, archive, session):
        super().__init__(path, backend, archive)
        self.session = session

    def persist(self):
        write_record(self.file, self.value)

    def send(self, action):
        if action == "start":
            self.value["map_name"] = "lumina_site_" + self.session
            self.value["grid_after_ns"] = self.backend.node.get_clock().now().nanoseconds
            self.persist()
            report_progress("正在提交原厂手动建图请求")
        super().send(action)
        if action == "start":
            report_progress("原厂已受理 · 等待本会话建图状态")
        elif action == "save":
            report_progress("原厂已受理保存 · 等待本次地图出现在原厂列表")

    def finish_alignment(self):
        return self.value

    def require_owner(self, state):
        if (self.value["recording_boot_id"] != self.backend.boot_id()
                or state.get("task_id") != self.value["task_id"]
                or state.get("stage") != 1 or state.get("state") != 1):
            raise RuntimeError("当前原厂建图任务与本会话不匹配")

    def reconcile_terminal(self):
        # An owned terminal receipt resolves even a lost START or CANCEL reply.
        # A SAVE with unknown outcome remains queryable against the factory catalog.
        if self.value and self.value["status"] in ("start_requested", "building", "cancel_requested"):
            state = self.backend.observe()
            if state.get("task_id") == self.value["task_id"]:
                terminal = {(3, 2): "cancelled", (1, 3): "failed"}.get((state["stage"], state["state"]))
                if terminal:
                    self.value.update(status=terminal, factory_state=state)
                    self.persist()
                elif (self.value["status"] == "start_requested" and (state["stage"], state["state"]) == (1, 1)
                      and self.value["recording_boot_id"] == self.backend.boot_id()):
                    self.value.update(status="building", factory_state=state)
                    self.persist()


def export_bytes(root, body):
    path = root / (uuid4().hex + ".bin")
    path.write_bytes(body)
    return {"file": path.name, "size": len(body), "sha256": digest(body)}


def subscribe_mapping_grid(backend):
    from aimdk_msgs.msg import SlamState
    from nav_msgs.msg import OccupancyGrid, Odometry
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
    from sensor_msgs.msg import Image as RosImage
    from tf2_msgs.msg import TFMessage
    from tf2_ros import Buffer, TransformListener

    backend.grid = None
    backend.obstacle_grid = None
    backend.mapping_tf = {}
    backend.mapping_tf_buffer = Buffer()
    backend.mapping_tf_listener = TransformListener(backend.mapping_tf_buffer, backend.node)
    backend.stereo_stamps = {}
    backend.mapping_poses = {}
    backend.mapping_slam = None

    def receive_grid(message):
        backend.grid = message

    def receive_obstacles(message):
        backend.obstacle_grid = message

    def receive_tf(message, info=None):
        gid = bytes((info or {}).get("publisher_gid") or b"")
        for transform in message.transforms:
            if transform.header.frame_id == "map" and transform.child_frame_id in ("base_link", "odom"):
                backend.mapping_tf[(transform.child_frame_id, gid)] = transform

    def receive_slam(message):
        backend.mapping_slam = message.state_msg, time.monotonic()

    def receive_pose(message, topic):
        backend.mapping_poses[topic] = message

    for topic in MAPPING_CAMERA_TOPICS:
        def receive_image(message, topic=topic):
            backend.stereo_stamps[topic] = stamp_ns(message)
        backend.node.create_subscription(RosImage, topic, receive_image, qos_profile_sensor_data)
    qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    backend.node.create_subscription(OccupancyGrid, "/grid_map", receive_grid, qos)
    backend.node.create_subscription(OccupancyGrid, GRID, receive_obstacles, qos_profile_sensor_data)
    backend.node.create_subscription(TFMessage, "/tf", receive_tf, qos_profile_sensor_data)
    backend.node.create_subscription(SlamState, SLAM, receive_slam, qos_profile_sensor_data)
    for topic in MAPPING_POSE_TOPICS:
        backend.node.create_subscription(Odometry, topic,
                                         lambda message, name=topic: receive_pose(message, name),
                                         qos_profile_sensor_data)


def factory_slam_publisher(backend, topic):
    publishers = backend.node.get_publishers_info_by_topic(topic)
    return bool(publishers) and all(source.node_name == "aimrt_vslam" for source in publishers)


def mapping_tf_pose(backend, now, after):
    candidates = getattr(backend, "mapping_tf", {})
    if not candidates:
        return None
    from rclpy.time import Time
    from tf2_ros import TransformException

    publishers = backend.node.get_publishers_info_by_topic("/tf")
    sources = {bytes(endpoint.endpoint_gid) for endpoint in publishers if endpoint.node_name == "aimrt_vslam"}
    # Humble does not expose publisher_gid in the callback. An anonymous
    # transform is attributable only when the entire topic has one source.
    if len(publishers) == 1 and sources:
        sources.add(b"")
    trusted = [(child, transform) for (child, gid), transform in candidates.items() if gid in sources]
    for child, tf in sorted(trusted, key=lambda item: (item[0] != "base_link", -stamp_ns(item[1]))):
        stamp = stamp_ns(tf)
        if not after < stamp <= now or now-stamp > 1_000_000_000:
            continue
        transform = tf.transform
        pose = planar_pose(transform.translation, transform.rotation)
        if pose is None:
            continue
        if child == "odom":
            # This is the planar map alignment. Use a same-stamp body pose from the odom tree.
            if abs(transform.rotation.x) > .01 or abs(transform.rotation.y) > .01:
                continue
            try:
                odom = backend.mapping_tf_buffer.lookup_transform(
                    "odom", "base_link", Time(nanoseconds=stamp)).transform
            except TransformException:
                continue
            body = planar_pose(odom.translation, odom.rotation)
            if body is None:
                continue
            pose = transform_pose(body, dict(zip(("x_m", "y_m", "yaw_rad"), pose)))
        return {**dict(zip(("x", "y", "yaw"), pose)), "stamp_ns": stamp, "source": "/tf"}
    return None


def mapping_body_pose(backend, geometry, now, after):
    slam = backend.mapping_slam
    if not slam or not slam[0].startswith("kMap:") or time.monotonic()-slam[1] > 4:
        return None, "等待原厂建图位姿状态"
    rejected = []
    for topic in MAPPING_POSE_TOPICS:
        msg = backend.mapping_poses.get(topic)
        if msg is None:
            continue
        frame = msg.header.frame_id
        child = msg.child_frame_id
        stamp = stamp_ns(msg)
        if frame != geometry.frame or child != "base_link":
            rejected.append(f"{topic} {frame or '无坐标系'} → {child or '无机身标识'}")
            continue
        if not after < stamp <= now or now-stamp > 1_000_000_000:
            rejected.append(f"{topic} 位姿已过期")
            continue
        if not factory_slam_publisher(backend, topic):
            continue
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        pose = planar_pose(p, q)
        if pose is not None:
            return {**dict(zip(("x", "y", "yaw"), pose)), "stamp_ns": stamp, "source": topic}, None
    pose = mapping_tf_pose(backend, now, after)
    if pose is not None:
        return pose, None
    if not rejected:
        return None, "未收到原厂同图机身位姿"
    return None, "等待同图机身位姿 · " + " / ".join(rejected[:2])


def grid_geometry(grid):
    info = grid.info
    origin = info.origin
    return Geometry(info.width, info.height, info.resolution, origin.position.x,
                    origin.position.y, yaw_of(origin.orientation), grid.header.frame_id)


def realtime_obstacles(backend, now, after):
    """Return only recent, lethal cells from the original local obstacle layer."""
    grid = getattr(backend, "obstacle_grid", None)
    if grid is None or grid.header.frame_id != "map":
        return None
    stamp = stamp_ns(grid)
    if not after < stamp <= now or now-stamp > 1_000_000_000:
        return None
    publishers = backend.node.get_publishers_info_by_topic(GRID)
    if not publishers or any((source.node_namespace, source.node_name) != ("/local_costmap", "local_costmap")
                             for source in publishers):
        return None
    geometry = grid_geometry(grid)
    if geometry.width*geometry.height > 65_536:
        return None
    cells = np.asarray(grid.data).reshape(geometry.height, geometry.width) == 100
    edges = np.diff(np.pad(cells.astype(np.int8), ((0, 0), (1, 1))), axis=1)
    rows, starts = np.nonzero(edges == 1)
    _, stops = np.nonzero(edges == -1)
    if len(starts) > 4096:
        return None
    return {"geometry": asdict(geometry), "runs": np.column_stack((rows, starts, stops)).tolist()}

def mapping_snapshot(backend, value, state, boot_id):
    if not value:
        return {"status": "waiting", "detail": "未找到本次原厂建图请求 · 可点击「新建地图」重试"}, None
    phases = {"failed": "原厂建图失败", "cancelled": "原厂已取消建图",
              "start_rejected": "原厂拒绝启动建图 · 可点击「新建地图」重试",
              "saved": "原厂地图已保存 · 可点击「保存地图」收回本机",
              "save_requested": "已请求原厂保存 · 可点击「保存地图」检查结果"}
    if value["status"] in phases:
        return {"status": value["status"], "detail": phases[value["status"]]}, None
    if boot_id != value["recording_boot_id"]:
        return {"status": "interrupted", "detail": "建图期间元仔已重启，请结束旧会话"}, None
    if state.get("task_id") != value["task_id"]:
        return {"status": "waiting", "detail": "等待本次原厂建图状态"}, None
    terminal = {(1, 3): ("failed", "原厂建图失败"), (3, 2): ("cancelled", "原厂已取消建图")}
    if (state["stage"], state["state"]) in terminal:
        status, detail = terminal[state["stage"], state["state"]]
        return {"status": status, "detail": detail + " · 可点击「结束建图」清理本机会话"}, None
    if state["stage"] != 1 or state["state"] != 1:
        return {"status": "waiting", "detail": f"原厂建图状态 {state['stage']}/{state['state']}"}, None
    grid = backend.grid
    now = backend.node.get_clock().now().nanoseconds
    after = value["grid_after_ns"]
    publishers = sorted({source.node_name for source in backend.node.get_publishers_info_by_topic("/grid_map")})
    grid_ns = stamp_ns(grid) if grid is not None else None
    issue = detail = None
    if not publishers:
        issue, detail = "no_grid_publisher", "原厂已进入建图 · 未发现扫描栅格发布端"
    elif publishers != ["aimrt_vslam"]:
        issue, detail = "unverified_grid_publisher", "原厂已进入建图 · 扫描栅格来源未通过核验"
    elif grid_ns is None:
        issue, detail = "waiting_for_grid", "原厂已进入建图 · 尚未收到本次扫描栅格"
    elif grid_ns <= after:
        issue, detail = "grid_before_session", "只收到本次建图之前的扫描栅格 · 等待本次新图"
    elif grid_ns > now:
        issue, detail = "grid_after_board_clock", "扫描栅格时间晚于板端时钟 · 等待时间有效的新图"
    if issue:
        no_stereo = now-after > 6_000_000_000 and not any(
            0 <= now-stamp <= 2_000_000_000 for stamp in backend.stereo_stamps.values())
        if no_stereo:
            detail += "\n校正双目没有新帧 · 保持元仔静止，在「地图管理」选择「恢复相机与感知」"
        return {"status": "building", "detail": detail, "preview_issue": issue,
                "grid_publishers": publishers, "no_fresh_stereo": no_stereo,
                "obstacles": realtime_obstacles(backend, now, after)}, None
    geometry = grid_geometry(grid)
    age = (now-grid_ns)/1e9
    pose, reason = mapping_body_pose(backend, geometry, now, after)
    detail = "原厂手动建图中 · " + f"上一帧栅格 {age:.1f} 秒前"
    if reason:
        detail += " · " + reason
    if pose and not geometry.contains(pose["x"], pose["y"]):
        detail += " · 元仔在当前栅格范围外"
        pose = None
    if age >= 4:
        detail += " · 等待原厂发布新栅格"
    return {"status": "building", "detail": detail, "geometry": asdict(geometry),
            "grid_stamp_ns": grid_ns, "mapping_pose": pose,
            "obstacles": realtime_obstacles(backend, now, after)}, grid


def mapping_png(grid):
    data = np.asarray(grid.data, dtype=np.int8).reshape(grid.info.height, grid.info.width)
    if np.any((data < -1) | (data > 100)):
        raise ValueError("原厂栅格包含无效占用值")
    return render_grid(data)


def preview_mapping(backend, root, journal):
    subscribe_mapping_grid(backend)
    state = backend.observe()
    report, grid = mapping_snapshot(backend, journal.value, state, backend.boot_id())
    if grid is not None:
        report["preview"] = export_bytes(root, mapping_png(grid))
    return report


def serve_preview_samples(backend, commands, wire, sample, *, update_keepout=None, select_costmap=None):
    """Read lightweight requests without restarting the ROS subscriptions."""
    import select

    idle_until = time.monotonic() + 30
    while time.monotonic() < idle_until:
        backend.ros.spin_once(backend.node, timeout_sec=.03)
        if not select.select([commands], [], [], 0)[0]:
            continue
        request = commands.readline(MAX_PREVIEW_METADATA + 1 if update_keepout else 32)
        if update_keepout and request.startswith("keepout ") and request.endswith("\n"):
            update_keepout(json.loads(request.removeprefix("keepout ")))
        elif select_costmap and request.startswith("costmap ") and request.endswith("\n"):
            select_costmap(request.removeprefix("costmap ").strip())
        elif request != "sample\n":
            return
        report, png = sample()
        metadata = encode(report).encode("utf-8")
        if len(png) > MAX_PREVIEW_PNG or len(metadata) > MAX_PREVIEW_METADATA:
            raise ValueError("地图预览帧过大")
        wire.write(PREVIEW_HEADER.pack(PREVIEW_MAGIC, len(metadata), len(png)))
        wire.write(metadata)
        wire.write(png)
        wire.flush()
        idle_until = time.monotonic() + 30


def serve_mapping_preview(workspace, session, commands, wire):
    if not MAP_ID.fullmatch(session):
        raise ValueError("建图会话编号无效")
    path = workspace / "data/maps/workbench" / ("session-" + session) / "teaching-map.json"
    with FactoryMapBackend(latched_build_state=True) as backend:
        subscribe_mapping_grid(backend)
        boot = backend.boot_id()
        last_grid = None
        base_reader = None
        compared_base = None
        scan_source = 0
        costmap = LiveCostmapView(SimpleNamespace(node=backend.node, boot=boot))

        def sample():
            nonlocal last_grid, base_reader, compared_base, scan_source
            value = json.loads(path.read_bytes()) if path.is_file() else None
            report, grid = mapping_snapshot(backend, value, backend.state, boot)
            grid_key = (value["task_id"], report["grid_stamp_ns"]) if grid is not None else None
            png = mapping_png(grid) if grid_key is not None and grid_key != last_grid else b""
            last_grid = grid_key
            if costmap.scope != "map":
                source = 0
                if grid_key is not None:
                    if base_reader is None:
                        base_reader = FactoryBaseReader(backend.node)
                    base, applied = base_reader.poll()
                    key = grid_key, applied
                    if key != compared_base:
                        compared_base = key
                        scan_source = applied if (base is not None and applied > value["grid_after_ns"]
                                                  and base.info.width == grid.info.width
                                                  and base.info.height == grid.info.height
                                                  and grid_geometry(base) == grid_geometry(grid)
                                                  and np.array_equal(base.data, grid.data)) else 0
                    source = scan_source
                cost_png = costmap.receive(report, scan_source=source)
                if cost_png and not png:
                    return report, cost_png
                if cost_png:
                    report.pop("costmap")
            return report, png

        serve_preview_samples(backend, commands, wire, sample, select_costmap=costmap.select)


def localization(backend, identity, profile, *, cancelled=lambda: False, workspace=None, resources=None):
    robot = Robot(backend.node, profile, False, cancelled)
    mapped = MapNavigation(FactoryNavigation(robot, resources=resources), identity, workspace=workspace)
    mapped.expected = resolve_factory_map(identity["map_id"])
    return mapped


def verify_identity(mapped, identity):
    if native_inventory(Path(mapped.expected["map_path"]))[0] != identity["native_files"]:
        raise ValueError("板端原厂地图与所选版本的文件哈希不同")


def run_site_navigation(workspace, run, payload, profile):
    """Run one confirmed map goal in the board worker that owns its cancellation."""
    from fcntl import LOCK_EX, LOCK_NB, flock

    target = payload["goal"]
    fields = ("x_m", "y_m", "yaw_rad")
    version = payload["version"]
    if (payload["frame"] != "map" or not isinstance(version, str) or len(version) != 32
            or any(c not in "0123456789abcdef" for c in version)
            or set(target) != set(fields)
            or any(type(target[k]) not in (int, float) or not math.isfinite(target[k]) for k in fields)):
        raise ValueError("地图导航需要绑定原厂地图版本、map 坐标系及有限目标位姿")
    reference = PoseSample(**payload["reference_pose"])
    if type(reference.stamp_ns) is not int or reference.stamp_ns <= 0 or not all(
            type(v) in (int, float) and math.isfinite(v) for v in asdict(reference).values()):
        raise ValueError("起点参考位姿无效")
    identity = {k: payload[k] for k in ("map_id", "native_files")}
    goal = {"id": run.name, **target, "yaw_rad": heading(target["yaw_rad"])}
    began_ns = time.monotonic_ns()
    result = {"run_id": run.name, "map_id": identity["map_id"], "version": version,
              "frame": "map", "boot_id": payload["boot_id"], "goal": target, "board_elapsed_ms": {}}
    write_record(run / "navigation-request.json", payload)
    cancelled = cancellation_file(run).exists
    mapped = None
    trace = deque(maxlen=150)
    previous = reference

    def snapshot(pose=None):
        sample = mapped.localization_snapshot(pose)
        if pose:
            sample["map_to_odom"] = rigid_alignment((pose["x"], pose["y"], pose["yaw"]),
                                                    (pose["odom_x"], pose["odom_y"], pose["odom_yaw"]))
        return sample

    def record_fault(detail, trigger=None):
        if "localization_fault" not in result:
            result["localization_fault"] = {"detail": detail, "before": trace[-1] if trace else None,
                                            "reference_pose": asdict(reference),
                                            "trigger": trigger if trigger is not None else snapshot()}

    def record_phase(phase):
        result["board_elapsed_ms"].setdefault(phase, (time.monotonic_ns() - began_ns) / 1e6)
        result["phase"] = phase
        result["start_attempted"] = bool(mapped and mapped.robot.motion_frames)
        write_record(run / "navigation-progress.json", result)

    try:
        record_phase("checking_localization")
        with (workspace / "runs/.mapping.lock").open("a") as mapping, \
                (workspace / "runs/.motion.lock").open("a") as motion:
            flock(mapping, LOCK_EX | LOCK_NB)
            flock(motion, LOCK_EX | LOCK_NB)
            if cancelled():
                raise InterruptedError("导航已取消")
            with FactoryMapBackend(latched_build_state=True) as backend, ExitStack() as resources:
                if payload["boot_id"] != backend.boot_id():
                    raise RuntimeError("元仔已重启，请重新核对定位和目标")
                mapped = localization(backend, identity, profile, cancelled=cancelled, workspace=workspace,
                                      resources=resources)
                state = backend.observe(until_state=True)
                if state.get("stage") == 1 and state.get("state") == 1:
                    raise RuntimeError("原厂正在建图")
                verify_identity(mapped, identity)
                mapped.native.wait_idle(require_odom=True)
                def wait_for_costmap(reason):
                    result["path_wait"] = reason
                    record_phase("waiting_for_clear_path")

                mapped.wait_for_navigation_data(mapped.require_bound_base, wait_for_costmap)
                result["costmap_radius"] = mapped.configure_radius()

                def validate_pose(pose):
                    nonlocal previous
                    current = PoseSample(**pose)
                    if (current.stamp_ns < previous.stamp_ns
                            or not same_pose_solution(previous, current)
                            or not same_pose_solution(reference, current)):
                        error = "定位解与开始时不一致，请核对蓝箭头"
                        record_fault(error, snapshot(pose))
                        raise LocalizationUnavailable(error)
                    if current.stamp_ns > previous.stamp_ns or not trace:
                        trace.append(snapshot(pose))
                    previous = current

                try:
                    pose = mapped.wait_localized_pose(timeout=0.)
                except LocalizationUnavailable as error:
                    pose = None
                    result['start_pose_error'] = str(error)
                else:
                    validate_pose(pose)
                    result['start_pose'] = pose
                record_phase("planning")
                navigate = mapped.navigate
                options = {}

                try:
                    path = mapped.wait_for_navigation_data(lambda: mapped.verify_factory_path(goal), wait_for_costmap)
                    options["preflight_path"] = path
                except FactoryPathUnavailable as error:
                    result["original_plan_rejection"] = str(error)
                    navigate = mapped.navigate_with_footprint
                result.pop("path_wait", None)
                record_phase("checking_body_state")
                mapped.native.wait_idle(require_odom=True)

                def before_dispatch():
                    def waiting_for_body(reason):
                        result["path_wait"] = reason
                        record_phase("waiting_for_body_state")

                    result["phase"] = "checking_body_state"
                    wait_for_navigation_body(mapped.robot, waiting_for_body)
                    result.pop("path_wait", None)
                    result.pop("feedback", None)
                    record_phase("submitting")

                def on_feedback(feedback):
                    result["feedback"] = feedback.copy()
                    if feedback.get("localization_fault"):
                        record_fault(feedback["localization_fault"], feedback.get("localization_trigger"))
                        if feedback.get("stop_confirmed"):
                            result["localization_fault"]["after_stop"] = snapshot()
                        record_phase("localization_fault")
                    else:
                        record_phase(feedback.get("navigation_phase") or
                                     ("settling" if feedback.get("factory_state") else "executing"))

                record_phase("waiting_for_dispatch_pose")
                pose_check = validate_pose if pose is not None or 'preflight_path' not in options else None
                try:
                    feedback = navigate(goal, validate_pose=pose_check, before_dispatch=before_dispatch,
                                        on_feedback=on_feedback, **options)
                except LocalizationUnavailable as error:
                    record_fault(str(error))
                    if result.get("feedback", {}).get("stop_confirmed") and "after_stop" not in result["localization_fault"]:
                        result["localization_fault"]["after_stop"] = snapshot()
                    raise
                if feedback.get("localization_fault"):
                    on_feedback(feedback)
                result["feedback"] = feedback
                result["status"] = "arrived" if feedback["verified"] else (
                    "cancelled" if feedback["factory_state"] == "cancelled" else "waypoint_not_reached")
    except InterruptedError:
        result["status"] = "cancelled"
        if not mapped or not mapped.robot.motion_frames:
            result["start_attempted"] = False
    except BlockingIOError:
        result.update(status="blocked", error="另一项地图或运动任务正在执行")
    except (ValueError, OSError, RuntimeError, ImportError, AttributeError, KeyError) as error:
        result.update(status="blocked", error=str(error))
    except Exception as error:
        traceback.print_exc()
        result.update(status="blocked", error=f"{type(error).__name__}: {error}")
    result["start_attempted"] = bool(mapped and mapped.robot.motion_frames)
    if trace:
        result["localization_trace"] = list(trace)
    result["board_elapsed_ms"]["terminal"] = (time.monotonic_ns() - began_ns) / 1e6
    return result


def localize(backend, identity, profile, *, boot=False, workspace=None, on_localizing=None):
    mapped = localization(backend, identity, profile, workspace=workspace)
    verify_identity(mapped, identity)
    if boot:
        report_progress("双目与点云已就绪 · 等待原厂导航状态")
        mapped.native.wait_idle(timeout=50., require_odom=True, allow_missing_map_tf=True)
    else:
        mapped.native.wait_idle(allow_missing_map_tf=True)
    mapped.robot.spin(.4)
    try:
        # An explicit load also repairs older bindings: a new subscription
        # might initially see only the earlier of the two retained writers.
        mapped.load_selected(verify_previous=True, restart_untracked=True, reload_base=True)
    except FactoryMapRequestRejected as error:
        if not boot or error.kind != "MMStartLocalization" or error.message != "StartLocalization service failed":
            raise
        report_progress("原厂拒绝首次启动定位 · 等待 SLAM 恢复后重试同一地图")
        rejected_at = time.monotonic()
        # The factory restarted VSLAM about one second after the observed rejection.
        mapped.robot.spin(2.)
        deadline = rejected_at + 12.
        while time.monotonic() < deadline:
            slam, received = mapped.robot.latest.get(SLAM, (None, 0))
            if slam is not None and received > rejected_at and time.monotonic()-received < 5:
                if slam.state_msg == "kDefault" or slam.state_msg.startswith("kLoc:"):
                    break
            mapped.robot.spin(.1)
        else:
            raise RuntimeError(f"{error} · 等待原厂 SLAM 恢复超时") from error
        mapped.native.wait_idle(require_odom=True, allow_missing_map_tf=True)
        mapped.load_selected(verify_previous=True, restart_untracked=True, reload_base=True)
    receipt = {"status": "localizing", "boot_id": backend.boot_id(), "map_id": identity["map_id"]}
    return on_localizing(mapped, receipt) if on_localizing else receipt


class SemanticGridStream:
    def __init__(self):
        self.process = self.latest = None
        self.reader = None

    def __enter__(self):
        interface = Path("/robot/software/algorithm/aimdk_msgs")
        python_path = interface / "local/lib/python3.10/dist-packages"
        if not (python_path / "aimdk_msgs/msg/_percep_costmap.py").is_file():
            return self
        env = os.environ.copy()
        env["PYTHONPATH"] = os.pathsep.join(filter(None, (str(python_path), env.get("PYTHONPATH"))))
        env["LD_LIBRARY_PATH"] = os.pathsep.join(filter(None, (str(interface / "lib"), env.get("LD_LIBRARY_PATH"))))
        self.process = subprocess.Popen([sys.executable, str(Path(__file__).with_name("t1_semantic_costmap.py"))],
                                        env=env, stdout=subprocess.PIPE, text=True)

        def receive():
            for line in self.process.stdout:
                try:
                    self.latest = json.loads(line)
                except ValueError:
                    continue

        self.reader = threading.Thread(target=receive, daemon=True)
        self.reader.start()
        return self

    def __exit__(self, *args):
        if self.process:
            self.process.terminate()
            try:
                self.process.wait(timeout=3)
            except subprocess.TimeoutExpired:
                self.process.kill()
                self.process.wait()
            self.reader.join(timeout=1)
            self.process.stdout.close()


class SavedMapObserver:
    """Read the loaded map and its factory pose on an established ROS session."""

    def __init__(self, backend, identity, semantic=None, *, workspace=None):
        from aimdk_msgs.msg import SlamState
        from nav_msgs.msg import OccupancyGrid, Odometry
        from rclpy.qos import qos_profile_sensor_data
        from tf2_ros import Buffer, TransformListener

        self.backend, self.identity = backend, identity
        self.node = backend.node
        self.expected = resolve_factory_map(identity["map_id"])
        self.boot = backend.boot_id()
        self.binding = MapLoadBinding(workspace, self.boot) if workspace is not None else None
        self.source_ns = 0
        self.id_source_ns = 0
        self.current_id = None
        self.next_check = 0.
        self.file_stats = None
        self.expected_cells = None
        self.checked_grid = self.verified_grid = None
        self.grid = self.located = self.slam = self.obstacle_grid = None
        node = backend.node
        self.tf = Buffer()
        self.listener = TransformListener(self.tf, node)
        self.base_reader = FactoryBaseReader(node)
        node.create_subscription(Odometry, LOCALIZATION, lambda message: setattr(self, "located", message),
                                 qos_profile_sensor_data)
        node.create_subscription(SlamState, SLAM, self.receive_slam, qos_profile_sensor_data)
        node.create_subscription(OccupancyGrid, GRID, self.receive_obstacles, qos_profile_sensor_data)
        self.obstacles = None
        self.obstacle_stamp = None
        self.semantic = semantic
        self.semantic_stamp = 0
        self.next_diagnostics = 0.
        self.pose_diagnostics = None

    def receive_obstacles(self, message):
        self.obstacle_grid = message

    def refresh_base(self):
        message, source = self.base_reader.poll()
        if source > self.source_ns:
            self.grid, self.source_ns = message, source
            self.next_check = 0.

    def receive_slam(self, message):
        self.slam = message.state_msg, time.monotonic()

    def matching_grid(self):
        if (self.current_id != self.identity["map_id"] or self.expected_cells is None
                or not 0 < self.source_ns == self.id_source_ns):
            return None
        grid = self.grid
        if grid is not self.checked_grid:
            self.checked_grid = grid
            self.verified_grid = grid if (grid is not None and geometry_matches(grid, self.expected)
                                          and np.array_equal(grid.data, self.expected_cells)) else None
        if self.verified_grid is not None and (self.binding is None or self.binding.accepts(
                self.identity, self.expected, self.verified_grid, self.source_ns)):
            return self.verified_grid
        return None

    def check_identity(self):
        root = Path(self.expected["map_path"])
        stats = {}
        for name in self.identity["native_files"]:
            path = root / name
            if not path.resolve().is_relative_to(root.resolve()):
                raise ValueError("原厂文件路径超出所选地图目录")
            info = path.stat()
            stats[name] = info.st_size, info.st_mtime_ns, info.st_ino
        if stats != self.file_stats:
            if native_inventory(root)[0] != self.identity["native_files"]:
                raise ValueError("板端原厂地图与所选版本的文件哈希不同")
            self.expected_cells = read_factory_navigation_grid(root, include_cells=True)["cells"]
            self.checked_grid = self.verified_grid = None
            self.file_stats = stats
        source = self.source_ns
        self.current_id = self.backend.request("GetCurrentMap").map_id
        self.id_source_ns = source

    def sample(self):
        try:
            self.refresh_base()
        except (OSError, RuntimeError, ValueError, KeyError) as error:
            self.current_id = None
            return {"status": "waiting", "detail": str(error), "boot_id": self.boot}
        if self.source_ns != self.id_source_ns or time.monotonic() >= self.next_check:
            try:
                self.check_identity()
                self.refresh_base()
            except (OSError, RuntimeError, ValueError) as error:
                self.current_id = None
                self.next_check = time.monotonic() + 1
                return {"status": "waiting", "detail": str(error), "boot_id": self.boot}
            self.next_check = time.monotonic() + 1
        if self.current_id != self.identity["map_id"]:
            return {"status": "lost", "detail": "原厂当前地图已切换", "boot_id": self.boot}
        try:
            same_map = self.matching_grid() is not None
        except (OSError, RuntimeError, ValueError, KeyError) as error:
            return {"status": "waiting", "detail": str(error), "boot_id": self.boot}
        if not same_map:
            return {"status": "waiting", "detail": "等待本次原厂地图加载和底图同期", "boot_id": self.boot}
        now = self.backend.node.get_clock().now().nanoseconds
        stamp = stamp_ns(self.obstacle_grid) if self.obstacle_grid is not None else 0
        if 0 < stamp <= now <= stamp + 1_000_000_000:
            if stamp != self.obstacle_stamp:
                self.obstacles = realtime_obstacles(self, now, 0)
                self.obstacle_stamp = stamp
        else:
            self.obstacles = None
        report = {"boot_id": self.boot, "map_id": self.current_id}
        if time.monotonic() >= self.next_diagnostics:
            self.pose_diagnostics = {"now_ns": now, "tf": latest_localization_tf(self.tf),
                                     "slam": self.slam[0] if self.slam else None,
                                     "loc_pose_stamp_ns": stamp_ns(self.located) if self.located is not None else None}
            self.next_diagnostics = time.monotonic() + .2
        report["pose_diagnostics"] = self.pose_diagnostics
        if self.obstacles is not None:
            report["obstacles"] = {**self.obstacles, "stamp_ns": stamp}
        try:
            pose, source = saved_pose_sample(self.expected, self.grid, self.slam, self.located, self.tf,
                                            lambda: self.backend.node.get_clock().now().nanoseconds)
        except RuntimeError as error:
            return {**report, "status": "waiting", "detail": str(error)}
        now = max(now, pose["stamp_ns"])
        if self.semantic is not None:
            grid = self.semantic.latest
            if not self.semantic.process or self.semantic.process.poll() is not None:
                report["layout_detail"] = "板端语义栅格订阅不可用"
            elif not grid or not 0 < grid["stamp_ns"] <= now <= grid["stamp_ns"] + 1_000_000_000:
                report["layout_detail"] = "等待原厂语义栅格"
            else:
                report["layout_detail"] = "自动更新已观测区域"
                if grid["stamp_ns"] != self.semantic_stamp:
                    layout = semantic_layout_sample(self, grid, now, pose)
                    if layout is not None:
                        report["layout"] = layout
                        self.semantic_stamp = grid["stamp_ns"]
                    else:
                        report["layout_detail"] = "等待语义栅格的同帧定位"
        return {**report, "status": "tracking",
                "now_ns": now, "pose": pose, "pose_source": source}


def semantic_layout_sample(observer, grid, now, tracked):
    """Use only explicit semantic free/occupied observations in the original odom grid."""
    from rclpy.time import Time
    from tf2_ros import TransformException

    stamp = grid["stamp_ns"]
    if not 0 < stamp <= now <= stamp + 1_000_000_000:
        return None
    try:
        transform = observer.tf.lookup_transform("map", "odom", Time(nanoseconds=stamp)).transform
        body = observer.tf.lookup_transform("map", "base_link", Time(nanoseconds=stamp)).transform
        odom = observer.tf.lookup_transform("odom", "base_link", Time(nanoseconds=stamp)).transform
    except TransformException:
        return None
    origin = planar_pose(SimpleNamespace(**dict(zip(("x", "y"), grid["position"]))),
                         SimpleNamespace(**dict(zip(("x", "y", "z", "w"), grid["orientation"]))))
    odom_to_map = planar_pose(transform.translation, transform.rotation)
    body_pose = planar_pose(body.translation, body.rotation)
    odom_pose = planar_pose(odom.translation, odom.rotation)
    if origin is None or odom_to_map is None or body_pose is None or odom_pose is None:
        return None
    # The older observation must use the same localization solution as the
    # current pose. A loop correction can change it between those two stamps.
    old_yaw = body_pose[2] - odom_pose[2]
    c, s = math.cos(old_yaw), math.sin(old_yaw)
    dx, dy = tracked["odom_x"]-odom_pose[0], tracked["odom_y"]-odom_pose[1]
    if (math.hypot(tracked["x"]-body_pose[0]-c*dx+s*dy,
                   tracked["y"]-body_pose[1]-s*dx-c*dy) > .35
            or abs(heading(tracked["yaw"]-tracked["odom_yaw"]-old_yaw)) > .3):
        return None
    x, y, yaw = transform_pose(origin, dict(zip(("x_m", "y_m", "yaw_rad"), odom_to_map)))
    geometry = Geometry(grid["width"], grid["height"], grid["resolution"], x, y, yaw)
    return {"stamp_ns": stamp, "geometry": asdict(geometry), "cells": grid["cells"],
            "body_xy": body_pose[:2]}


def next_saved_pose(observer, previous):
    # Return as soon as a fresh pose or a status change is available. A bounded
    # request lets the workbench interrupt observation to run a user action.
    deadline = time.monotonic() + .25
    while True:
        report = observer.sample()
        current = {key: value for key, value in report.items() if key != "now_ns"}
        if current != previous:
            return report, current
        remaining = deadline - time.monotonic()
        if remaining <= 0:
            return {"status": "unchanged"}, previous
        backend = observer.backend
        backend.ros.spin_once(backend.node, timeout_sec=min(.03, remaining))


class LiveKeepout:
    """Publish the latest complete workbench mask on the existing pose stream."""

    def __init__(self, observer, lock_path, stack):
        self.observer, self.lock_path, self.stack = observer, lock_path, stack
        self.pending = None
        self.static_clear = None
        self.cleared_cells = 0
        self.publisher = None
        self.published_cells = None
        self.published_base = None
        self.published_source = 0
        self.edit_published_ns = 0
        self.edit_check = None
        self.retired_source = 0
        self.mask = None
        self.listeners = {}

    def update(self, payload):
        occupied = decode_keepout_mask(payload)
        static_clear = decode_keepout_mask(payload['static_clear']) if 'static_clear' in payload else None
        self.pending, self.static_clear = occupied, static_clear
        if payload.get('edit_check') != self.edit_check:
            self.edit_check = payload.get('edit_check')
            self.edit_published_ns = 0
        self.published_cells = None

    def publish(self):
        if self.pending is None:
            return None
        observer = self.observer
        try:
            base = observer.matching_grid()
        except (OSError, RuntimeError, ValueError, KeyError):
            base = None
        if base is None or observer.source_ns <= self.retired_source:
            if (self.published_source > self.retired_source and observer.current_id
                    and observer.current_id != observer.identity["map_id"]):
                self.publisher.publish(keepout_message(self.published_source))
                self.retired_source = self.published_source
                self.published_cells = None
            return {"status": "waiting_for_map"}
        node = observer.node
        if self.publisher is None:
            from fcntl import LOCK_EX, LOCK_NB, flock

            self.lock_path.parent.mkdir(parents=True, exist_ok=True)
            lock = self.lock_path.open("a")
            try:
                flock(lock, LOCK_EX | LOCK_NB)
            except BlockingIOError:
                lock.close()
                return {"status": "other_writer"}
            self.stack.callback(lock.close)
            self.publisher = keepout_publisher(node)
        listeners = {}
        for entry in node.get_subscriptions_info_by_topic(LIVE_KEEPOUT_TOPIC):
            name = f"{entry.node_namespace.rstrip('/')}/{entry.node_name}"
            listeners[name] = listeners.get(name, 0) + 1
        new_listeners = any(count > self.listeners.get(name, 0) for name, count in listeners.items())
        changed = self.published_cells is None or base is not self.published_base
        if changed:
            if observer.source_ns != self.published_source:
                self.edit_published_ns = 0
            target = grid_geometry(base)
            row, col = np.indices((target.height, target.width))
            world = target.world(col + .5, row + .5)

            def projected(value):
                source, cells = value
                x, y = (np.floor(axis).astype(int) for axis in source.pixel(*world))
                inside = (x >= 0) & (x < source.width) & (y >= 0) & (y < source.height)
                raster = np.zeros((target.height, target.width), dtype=np.int8)
                raster[inside] = cells[y[inside], x[inside]]
                return raster

            raster = projected(self.pending)
            self.published_cells = int(np.count_nonzero(raster == 100))
            self.cleared_cells = 0
            if self.static_clear is not None:
                original = np.asarray(base.data).reshape(target.height, target.width)
                clear = (projected(self.static_clear) == 100) & (original == 100) & (raster != 100)
                # A cleared cell may still lie in the margin of a different obstacle.
                raster[clear] = np.where(raster[clear] == 99, 98, 1)
                self.cleared_cells = int(np.count_nonzero(clear))
            self.mask = array("b", raster.tobytes())
            self.published_base = base
            self.published_source = observer.source_ns
        if changed or new_listeners:
            message = keepout_message(observer.source_ns, base=base, cells=self.mask)
            self.publisher.publish(message)
            if self.edit_check and not self.edit_published_ns:
                self.edit_published_ns = stamp_ns(message)
        self.listeners = listeners
        # StaticClear and DynamicKeepout each subscribe in the global node.
        # Older raster plugins do not subscribe to the bound mask topic.
        costmap_subscribers = {scope: listeners.get(name, 0) >= minimum
                               for name, scope, minimum in zip(COSTMAP_NODES, ("global", "local"), (2, 1))}
        state = {"status": "subscribed" if all(costmap_subscribers.values()) else "waiting_for_subscribers",
                 "occupied_cells": self.published_cells, "costmap_subscribers": costmap_subscribers}
        if self.static_clear is not None:
            state['static_clear_cells'] = self.cleared_cells
        return state


def render_factory_costmap(snapshot):
    origin = snapshot.metadata.origin
    pose = planar_pose(origin.position, origin.orientation)
    metadata = snapshot.metadata
    if snapshot.header.frame_id != "map" or pose is None:
        raise ValueError("原厂代价图坐标系未对齐")
    geometry = Geometry(metadata.size_x, metadata.size_y, metadata.resolution, *pose)
    costs = np.frombuffer(bytes(snapshot.data), dtype=np.uint8).reshape(geometry.height, geometry.width)
    level = costs.astype(np.float32) / 252
    rgb = np.stack((255 - 16*level, 255 - 129*level, 255 - 203*level), axis=2).astype(np.uint8)
    rgb[costs == 253] = (226, 56, 63)
    rgb[costs == 254] = (143, 20, 33)
    rgb[costs == 255] = (144, 153, 161)
    alpha = np.where(costs == 0, 0, np.where(costs == 255, 42, 72 + 148*np.minimum(level, 1))).astype(np.uint8)
    body = io.BytesIO()
    Image.fromarray(np.dstack((rgb, alpha))[::-1]).save(body, "PNG")
    return asdict(geometry), body.getvalue()


def costmap_edit_readback(snapshot, geometry, base, check):
    if 'cells' in check:
        cols, rows = np.asarray(check['cells'], dtype=int).T
    else:
        left, bottom, right, top = check['bounds']
        cols, rows = np.meshgrid(np.arange(left, right), np.arange(bottom, top))
    x, y = (np.floor(axis).astype(int) for axis in geometry.pixel(*base.world(cols + .5, rows + .5)))
    covered = (x >= 0) & (x < geometry.width) & (y >= 0) & (y < geometry.height)
    indices = y[covered] * geometry.width + x[covered]
    values, counts = np.unique(np.frombuffer(bytes(snapshot.data), dtype=np.uint8)[indices], return_counts=True)
    return {'id': check['id'], 'outside': int(covered.size - np.count_nonzero(covered)),
            'costs': {int(value): int(count) for value, count in zip(values, counts)}}


class LiveCostmapView:
    """Sample the factory costmap service without blocking the pose stream."""

    def __init__(self, observer):
        self.observer = observer
        self.scope = "map"
        self.clients = {}
        self.future = None
        self.next_request = 0.
        self.last_source = 0

    def select(self, scope):
        if scope not in ("map", "global", "local"):
            raise ValueError("未知原厂代价图")
        if scope != self.scope:
            if self.future is not None:
                self.future.cancel()
            self.scope, self.future, self.next_request = scope, None, 0.
            self.last_source = 0

    def receive(self, report, keepout=None, *, scan_source=None):
        if self.scope == "map":
            return b""
        observer = self.observer
        if scan_source is None:
            try:
                base = observer.matching_grid()
            except (OSError, RuntimeError, ValueError, KeyError):
                base = None
            source_ns = observer.source_ns if base is not None else 0
            wait_detail = "原厂底图与所选地图未对齐" if observer.grid is not None else "等待原厂底图"
        else:
            source_ns = scan_source
            wait_detail = "代价图尚未应用本次扫描底图"
        if not source_ns:
            if self.future is not None:
                self.future.cancel()
                self.future = None
            self.last_source = 0
            report["costmap"] = {"scope": self.scope, "status": "waiting_for_map",
                                 "detail": wait_detail}
            return b""
        from nav2_msgs.srv import GetCostmap

        node = observer.node
        if self.scope not in self.clients:
            self.clients[self.scope] = node.create_client(GetCostmap, bound_costmap_service(self.scope))
        client = self.clients[self.scope]
        now = time.monotonic()
        if self.future is not None and self.future.done():
            try:
                response = self.future.result()
            except (RuntimeError, OSError):
                response = None
            self.future = None
            if response is not None:
                stamp = stamp_ns(response.map)
                source = response.map.metadata.map_load_time
                applied = source.sec * 1_000_000_000 + source.nanosec
                age_ns = node.get_clock().now().nanoseconds - stamp
                if applied == source_ns and stamp and 0 <= age_ns <= 1_000_000_000:
                    try:
                        geometry, png = render_factory_costmap(response.map)
                    except (ValueError, OSError):
                        pass
                    else:
                        if len(png) <= MAX_PREVIEW_PNG:
                            self.last_source = applied
                            report["costmap"] = {"scope": self.scope, "status": "sampled", "geometry": geometry,
                                                 "stamp_ns": stamp, "age_s": age_ns/1e9, "boot_id": observer.boot}
                            if (keepout and keepout.edit_published_ns and report["keepout"]["status"] == "subscribed"
                                    and keepout.published_source == applied):
                                updated = response.map.metadata.update_time
                                if updated.sec * 1_000_000_000 + updated.nanosec >= keepout.edit_published_ns:
                                    report["costmap"]["edit_readback"] = costmap_edit_readback(
                                        response.map, Geometry(**geometry), grid_geometry(keepout.published_base),
                                        keepout.edit_check)
                            return png
        if now >= self.next_request:
            if self.future is not None:
                self.future.cancel()
                self.future = None
            if client.service_is_ready():
                self.future = client.call_async(GetCostmap.Request())
            self.next_request = now + 1.
        if self.last_source != source_ns:
            report["costmap"] = {"scope": self.scope, "status": "waiting_for_map",
                                 "detail": "等待原厂代价图应用本次底图"}
        return b""


def serve_saved_map_pose(identity, commands, wire, *, workspace):
    with FactoryMapBackend() as backend, SemanticGridStream() as semantic, ExitStack() as stack:
        observer = SavedMapObserver(backend, identity, semantic, workspace=workspace)
        keepout = LiveKeepout(observer, workspace / "data/maps/workbench/.keepout.lock", stack)
        costmap = LiveCostmapView(observer)
        previous = None

        def sample():
            nonlocal previous
            report, previous = next_saved_pose(observer, previous)
            if state := keepout.publish():
                report["keepout"] = state
            return report, costmap.receive(report, keepout)

        serve_preview_samples(backend, commands, wire, sample, update_keepout=keepout.update,
                              select_costmap=costmap.select)


def observed_pose(backend, identity, *, workspace=None):
    observer = SavedMapObserver(backend, identity, workspace=workspace)
    backend.observe()
    return observer.sample()


def take_photo(backend, root, profile):
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import Image as RosImage

    received = []
    after = backend.node.get_clock().now().nanoseconds
    backend.node.create_subscription(RosImage, IMAGE, received.append, qos_profile_sensor_data)
    deadline = time.monotonic() + 5
    while time.monotonic() < deadline:
        backend.ros.spin_once(backend.node, timeout_sec=.1)
        if not received:
            continue
        image = received.pop()
        if not after <= stamp_ns(image) <= backend.node.get_clock().now().nanoseconds:
            continue
        info = {k: getattr(image, k) for k in ("height", "width", "step", "encoding")}
        rgb = decode_image(bytes(image.data), info, profile["channel_order"])
        body = io.BytesIO()
        Image.fromarray(rgb).save(body, "JPEG", quality=93)
        return {"status": "captured", "image": export_bytes(root, body.getvalue()), "stamp_ns": stamp_ns(image)}
    raise RuntimeError("机载相机未收到新鲜右目画面")


def capability_report(backend):
    import re
    from rosidl_runtime_py import get_interface_path

    pattern = re.compile(r"slam|mapping|localization|localisation|initial.?pose|reloc|pose.?graph|grid_map", re.I)
    end = time.monotonic()+2
    while time.monotonic() < end:
        backend.ros.spin_once(backend.node, timeout_sec=.1)
    services = {name: kinds for name, kinds in backend.node.get_service_names_and_types()
                if pattern.search(name)}
    topics = {name: {"types": kinds, "publishers": [p.node_name for p in
                    backend.node.get_publishers_info_by_topic(name)], "subscribers": [p.node_name for p in
                    backend.node.get_subscriptions_info_by_topic(name)]}
              for name, kinds in backend.node.get_topic_names_and_types() if pattern.search(name)}
    definitions = {}
    for kind in {kind for entry in topics.values() for kind in entry["types"]} | {
            kind for kinds in services.values() for kind in kinds}:
        try:
            definitions[kind] = Path(get_interface_path(kind)).read_text(encoding="utf-8")[:8_000]
        except (LookupError, OSError, ValueError):
            continue
    inputs = {}
    for name, namespace in set(backend.node.get_node_names_and_namespaces()):
        if name in ("aimrt_vslam", "map_manager"):
            node_id = namespace.rstrip("/") + "/" + name
            inputs[node_id] = backend.node.get_subscriber_names_and_types_by_node(name, namespace)
    return {"status": "inspected", "boot_id": backend.boot_id(), "topics": topics,
            "services": services, "definitions": definitions, "factory_subscriptions": inputs}


BOOT_MAP_UNIT = "lumina-site-map.service"
BOOT_CAMERA_UNIT = "lumina-camera-ready.service"
BOOT_MAP_TIMER = "lumina-site-map.timer"


def boot_units_wanted():
    reply = subprocess.run(["systemctl", "--user", "show", "default.target", "-p", "Wants", "--value"],
                           capture_output=True, text=True, timeout=5)
    if reply.returncode:
        raise RuntimeError(reply.stderr.strip() or "无法读取 systemd 开机目标")
    return set(reply.stdout.split())


def wait_boot_odometry(backend):
    from nav_msgs.msg import Odometry
    from rclpy.qos import qos_profile_sensor_data

    latest = None

    def receive(message):
        nonlocal latest
        latest = message

    node = backend.node
    subscription = node.create_subscription(Odometry, "/odom", receive, qos_profile_sensor_data)
    try:
        while not fresh_base_odometry(latest, node.get_clock().now().nanoseconds):
            backend.ros.spin_once(node, timeout_sec=.2)
    finally:
        node.destroy_subscription(subscription)


def restore_boot_map(backend, workspace, root, profile, lock, motion):
    from fcntl import LOCK_EX, LOCK_NB, LOCK_UN, flock

    selection = root / "boot-selection.json"
    if not selection.exists():
        return {"status": "no_selection"}
    stage = root / "boot-restore.json"
    record = {"boot_id": backend.boot_id()}

    def report(state, **detail):
        record.update(stage=state, **detail)
        write_record(stage, record)

    def confirm(mapped, receipt):
        after_ns = backend.node.get_clock().now().nanoseconds
        write_record(root / "last-loaded.json", {"identity": identity, "boot_id": receipt["boot_id"],
                                                  "source": "boot"})
        report("localizing")
        report_progress("已启动本图定位 · 等待原厂跟踪与同帧位姿")
        # Confirmation is read-only. Let manual map operations and other
        # clients use the existing locks while the factory matches the map.
        flock(motion, LOCK_UN)
        flock(lock, LOCK_UN)
        try:
            pose = mapped.wait_localized_pose(timeout=30., after_ns=after_ns)
            mapped.require_bound_base()
        except RuntimeError:
            slam, _ = mapped.robot.latest.get(SLAM, (None, 0))
            if slam is not None:
                record["slam"] = slam.state_msg
            raise
        report("tracking", pose_stamp_ns=pose["stamp_ns"])
        return {**receipt, "status": "tracking", "pose_stamp_ns": pose["stamp_ns"]}

    try:
        report("waiting_for_odom")
        report_progress("等待原厂里程计 · 请用原厂 App 让元仔稳定站立")
        wait_boot_odometry(backend)
        flock(lock, LOCK_EX | LOCK_NB)
        flock(motion, LOCK_EX | LOCK_NB)
        try:
            identity = json.loads(selection.read_bytes())
            expected = resolve_factory_map(identity["map_id"])
            if native_inventory(Path(expected["map_path"]))[0] != identity["native_files"]:
                raise ValueError("开机选定原厂地图完整性校验失败")
        except (KeyError, OSError, ValueError):
            previous = selection.with_name("previous-boot-selection.json")
            if not previous.exists():
                raise
            identity = json.loads(previous.read_bytes())
        report("waiting_for_navigation", map_id=identity["map_id"])
        backend.start_modules()
        state = backend.observe()
        if state.get("stage") == 1 and state.get("state") == 1:
            raise RuntimeError("原厂正在建图，暂不能加载所选版本")
        return localize(backend, identity, profile, boot=True, workspace=workspace, on_localizing=confirm)
    except (RuntimeError, ValueError, OSError, KeyError) as error:
        report("failed", error=str(error))
        raise


def install_boot_service(workspace, release):
    # The user manager must be available at system boot without an SSH login.
    user = subprocess.run(["id", "-un"], check=True, capture_output=True, text=True).stdout.strip()
    check_linger = ["loginctl", "show-user", user, "-p", "Linger", "--value"]
    if subprocess.run(check_linger, check=True, capture_output=True, text=True, timeout=5).stdout.strip() != "yes":
        subprocess.run(["loginctl", "--no-ask-password", "enable-linger", user],
                       capture_output=True, text=True, timeout=5)
        if subprocess.run(check_linger, check=True, capture_output=True, text=True, timeout=5).stdout.strip() != "yes":
            raise RuntimeError(f"板端未允许用户 {user} 在开机时运行服务。请由现场管理员执行 loginctl enable-linger {user}，然后重试。")
    setup_files = ("/opt/ros/humble/setup.bash", "/robot/software/interface/setup.bash")
    dds = "/robot/software/entry/cfg/standard/ros_dds_configuration.xml"
    config_home = Path(os.environ.get("XDG_CONFIG_HOME") or Path.home() / ".config")
    data_home = Path(os.environ.get("XDG_DATA_HOME") or Path.home() / ".local/share")

    def unit_path(name):
        previous = config_home / "systemd/user" / name
        return previous if previous.exists() else data_home / "systemd/user" / name

    def write_unit(path, body):
        path.parent.mkdir(parents=True, exist_ok=True)
        temporary = path.with_name(f".{path.name}.{uuid4().hex}.tmp")
        try:
            with temporary.open("x", encoding="utf-8") as output:
                output.write(body)
            temporary.replace(path)
        finally:
            temporary.unlink(missing_ok=True)

    def install_service(name, unit_header, arguments, timeout):
        command = " && ".join(["source " + shlex.quote(path) + " >/dev/null" for path in setup_files] +
                              ["export ROS_LOCALHOST_ONLY=0 FASTRTPS_DEFAULT_PROFILES_FILE=" + shlex.quote(dds),
                               "exec " + shlex.join(["python3", str(release / "tools/t1_agent.py"),
                                                     "--workdir", str(workspace), *arguments])])
        # Escape systemd's own argument parsing before handing the command to bash.
        escaped = command.replace(chr(92), chr(92)*2).replace('"', chr(92)+'"').replace("%", "%%")
        write_unit(unit_path(name), (f"[Unit]\n{unit_header}"
                "[Service]\nType=oneshot\nUMask=0077\nRemainAfterExit=yes\n"
                f'ExecStart=/bin/bash --noprofile --norc -c "{escaped}"\nTimeoutStartSec={timeout}\n'))

    # Keep a oneshot readiness check out of the user manager's startup transaction.
    timer = unit_path(BOOT_MAP_TIMER)
    link = timer.parent / "default.target.wants" / timer.name
    legacy_links = []
    for home in {config_home, data_home}:
        directory = home / "systemd/user"
        for name in (BOOT_MAP_UNIT, BOOT_CAMERA_UNIT):
            old_link = directory / "default.target.wants" / name
            if old_link.is_symlink() and old_link.resolve() == (directory / name).resolve():
                legacy_links.append(old_link)
    if (link.exists() or link.is_symlink()) and (not link.is_symlink() or link.resolve() != timer.resolve()):
        raise RuntimeError("开机定时器链接已存在，且指向其他文件")
    install_service(BOOT_CAMERA_UNIT, "Description=Lumina T1 factory RGB-D readiness\n",
                    ("camera-ready", "--boot"), 320)
    install_service(BOOT_MAP_UNIT, "Description=Lumina T1 selected site map\n"
                    f"Requires={BOOT_CAMERA_UNIT}\nAfter={BOOT_CAMERA_UNIT}\n",
                    ("site-map", "restore"), "infinity")
    write_unit(timer, ("[Unit]\nDescription=Schedule Lumina T1 startup recovery\n"
                       "[Timer]\nOnStartupSec=15s\nAccuracySec=1s\n"
                       f"Unit={BOOT_MAP_UNIT}\n[Install]\nWantedBy=default.target\n"))
    link.parent.mkdir(parents=True, exist_ok=True)
    if not link.is_symlink():
        link.symlink_to(Path("..") / timer.name)
    for old_link in legacy_links:
        old_link.unlink()
    reply = subprocess.run(["systemctl", "--user", "daemon-reload"], capture_output=True, text=True, timeout=15)
    if reply.returncode:
        raise RuntimeError(reply.stderr.strip() or "无法重新读取开机服务")
    wanted = boot_units_wanted()
    if BOOT_MAP_TIMER not in wanted or wanted & {BOOT_MAP_UNIT, BOOT_CAMERA_UNIT}:
        raise RuntimeError("systemd 未将开机恢复切换到后台定时器")
    return {"status": "enabled"}


def site_map_status(root):
    def record(name):
        try:
            return json.loads((root / name).read_bytes())
        except FileNotFoundError:
            return None

    def unit_state(name):
        try:
            unit = subprocess.run(["systemctl", "--user", "show", name, "-p", "LoadState", "-p", "ActiveState",
                                   "-p", "SubState", "-p", "Result", "-p", "Job"],
                                  capture_output=True, text=True, timeout=3)
            return dict(line.split("=", 1) for line in unit.stdout.splitlines() if "=" in line)
        except (OSError, subprocess.TimeoutExpired):
            return {}

    boot = Path("/proc/sys/kernel/random/boot_id").read_text().strip()
    restore = unit_state(BOOT_MAP_UNIT)
    if restore.get("LoadState") == "loaded":
        # The unit file may be classified as disabled even when the manager
        # loaded the Wants link from the user data directory.
        try:
            wanted = boot_units_wanted()
            restore["wanted_at_boot"] = bool(wanted & {BOOT_MAP_UNIT, BOOT_MAP_TIMER})
            if BOOT_MAP_TIMER in wanted:
                restore["timer"] = unit_state(BOOT_MAP_TIMER)
        except (OSError, RuntimeError, subprocess.TimeoutExpired):
            pass
        restore["camera"] = unit_state(BOOT_CAMERA_UNIT)
        stage = record("boot-restore.json") or {}
        if stage.get("boot_id") == boot:
            restore.update({key: stage[key] for key in ("stage", "map_id", "pose_stamp_ns", "slam", "error")
                            if key in stage})
        try:
            health = json.loads((root.parents[2] / "camera-health/camera-health.json").read_bytes())
            if health.get("boot_id") == boot:
                restore["camera_stage"] = health.get("stage")
                restore["camera_error"] = health.get("error")
        except (OSError, ValueError):
            pass
    return {"status": "connected", "boot_id": boot,
            "selection": record("boot-selection.json"), "loaded": record("last-loaded.json"),
            "boot_restore": restore}


def run_map_command(workspace, action, payload, profile):
    root = workspace / "data/maps/workbench"
    if action == "status":
        # Both records are replaced atomically. Reading them need not wait for
        # the boot loader or acquire its exclusive map and motion locks.
        return site_map_status(root)
    from fcntl import LOCK_EX, LOCK_NB, flock

    exports = root / "exports"
    exports.mkdir(parents=True, exist_ok=True)
    (workspace / "runs").mkdir(exist_ok=True)
    if action in ("start", "save", "cancel", "preview", "check-build"):
        session = payload["session"]
        if not MAP_ID.fullmatch(session):
            raise ValueError("建图会话编号无效")
        folder = root / ("session-" + session)
        folder.mkdir(exist_ok=True)
    with (workspace / "runs/.mapping.lock").open("a") as lock, \
            (workspace / "runs/.motion.lock").open("a") as motion:
        if action != "restore":
            flock(lock, LOCK_EX | LOCK_NB)
            if action in ("start", "save", "cancel", "load", "configure-radius"):
                flock(motion, LOCK_EX | LOCK_NB)
        if action == "fetch-cleanup":
            for name in payload["files"]:
                if not name.endswith(".bin") or not MAP_ID.fullmatch(name[:-4]):
                    raise ValueError("临时文件编号无效")
                (exports / name).unlink(missing_ok=True)
            return {"status": "cleaned"}
        with FactoryMapBackend(latched_build_state=True) as backend:
            if action == "inspect":
                return capability_report(backend)
            if action == "photo":
                return take_photo(backend, exports, profile)
            if action == "pose":
                return observed_pose(backend, payload, workspace=workspace)
            if action == "configure-radius":
                mapped = localization(backend, payload, profile)
                verify_identity(mapped, payload)
                if mapped.current_map() != mapped.map_id:
                    raise RuntimeError("原厂当前地图已改变")
                return {"status": "configured", **mapped.configure_radius(),
                        "map_id": mapped.map_id, "boot_id": backend.boot_id()}
            if action == "restore":
                return restore_boot_map(backend, workspace, root, profile, lock, motion)
            if action == "load":
                selection = root / "boot-selection.json"
                backend.start_modules()
                state = backend.observe()
                if state.get("stage") == 1 and state.get("state") == 1:
                    raise RuntimeError("原厂正在建图，暂不能加载所选版本")
                result = localize(backend, payload, profile, workspace=workspace)
                previous = selection.with_name("previous-boot-selection.json")
                if selection.exists() and (saved := json.loads(selection.read_bytes())) != payload:
                    write_record(previous, saved)
                write_record(selection, payload)
                write_record(root / "last-loaded.json", {"identity": payload, "boot_id": result["boot_id"]})
                return result
            if action in ("import", "start", "save", "cancel", "preview", "check-build"):
                if action == "import":
                    map_id = payload.get("map_id") or backend.request("GetCurrentMap").map_id
                else:
                    journal = SiteMapping(folder, backend, root / "factory", session)
                    if action == "check-build":
                        journal.reconcile_terminal()
                        if not journal.value:
                            return {"status": "not_requested"}
                        if journal.value["status"] in ("building", "start_requested") and (
                                backend.boot_id() != journal.value["recording_boot_id"]):
                            return {"status": "interrupted"}
                        return {"status": journal.value["status"]}
                    if action == "preview":
                        return preview_mapping(backend, exports, journal)
                    if action == "start":
                        report_progress("正在检查原厂 SLAM 和地图管理服务")
                    value = journal.command(action)
                    if action != "save":
                        return {"status": value["status"]}
                    map_id = value["map"]["map_id"]
                metadata, png = backend.data(map_id)
                Geometry.factory(metadata)
                if metadata["map_id"] != map_id:
                    raise ValueError("GetMapData 返回了其他地图 ID")
                result = {"status": "saved", "metadata": metadata}
                try:
                    expected = resolve_factory_map(map_id)
                    directory = Path(expected["map_path"])
                    stored = json.loads((directory/"metadata.json").read_bytes())
                    if stored["create_utc_time"] != metadata["create_utc_time"]:
                        raise ValueError("原厂目录和预览图的创建时间不一致")
                    manifest, sizes = native_inventory(directory)
                    if manifest.get("occupancy_map.png") != digest(png):
                        raise ValueError("原厂目录中的预览图与 GetMapData 不一致")
                except (OSError, KeyError, ValueError) as error:
                    result["native_error"] = str(error)
                    metadata["native_error"] = str(error)
                else:
                    metadata["native_files"] = manifest
                    metadata["native_sizes"] = sizes
                    metadata["navigation_geometry"] = {k: expected[k] for k in ("width", "height", "resolution", "origin")}
                    result["native_source"] = str(directory)
                result["png"] = export_bytes(exports, png)
                return result
    raise ValueError("未知地图操作")
