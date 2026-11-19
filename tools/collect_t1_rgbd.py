"""Capture one T1 rectified RGB and cloud pair on a board with ROS2 Humble."""
import argparse
from collections import deque
import hashlib
import json
from pathlib import Path
import struct
import time


IMAGE_TOPIC = "/percep/stereo/right"
CLOUD_TOPIC = "/percep/cloud"
BASE_FRAME = "base_link"
MAX_SKEW_NS = 20_000_000
STATE_TOPIC = "/aima/mc/common/state"
STREAM_HEADER = struct.Struct("!4sIII")


def associate_state(records, image_ns, max_skew_ns=MAX_SKEW_NS):
    """Associate timestamps, without asserting common clocks or interpolating pose."""
    result = {"image_ns": image_ns, "max_skew_ns": max_skew_ns,
              "clock_alignment_verified": False, "usable_as_dynamic_transform": False}
    if type(image_ns) is not int or image_ns <= 0 or max_skew_ns < 0:
        raise ValueError("positive image time and nonnegative skew required")
    candidates = []
    for record in records:
        measurement = record.get("measurement_ns", 0)
        header = record.get("header_ns", 0)
        source = "measurement_ns" if type(measurement) is int and measurement > 0 else "header_ns"
        value = measurement if source == "measurement_ns" else header
        if type(value) is not int or value <= 0:
            continue  # Never manufacture acquisition time from receive time.
        candidates.append({**record, "association_ns": value, "time_source": source,
                           "delta_ns": value - image_ns})
    if not candidates:
        return dict(result, status="no_valid_state_timestamp")
    nearest = min(candidates, key=lambda r: (abs(r["delta_ns"]), r["association_ns"]))
    result["nearest"] = nearest
    window = sorted((r for r in candidates if abs(r["delta_ns"]) <= max_skew_ns),
                    key=lambda r: r["association_ns"])
    result["window_count"] = len(window)
    if not window:
        return dict(result, status="outside_time_bound")
    before = [r for r in window if r["delta_ns"] <= 0]
    after = [r for r in window if r["delta_ns"] >= 0]
    result.update(before=before[-1] if before else None, after=after[0] if after else None)
    forms = {r.get("form") for r in window}
    if len(forms) > 1:
        return dict(result, status="form_transition_in_window")
    if not forms.issubset({1, 2}) or any(type(r.get("is_moving")) is not bool for r in window):
        return dict(result, status="unknown_state")
    if any(r["is_moving"] for r in window):
        return dict(result, status="movement_reported_in_window")
    return dict(result, status="bracketed_stationary_unverified_clock" if before and after
                else "nearest_stationary_unverified_clock")


def stamp(message):
    return message.header.stamp.sec * 1_000_000_000 + message.header.stamp.nanosec


def calibration_metadata(node, image, odometry):
    import subprocess

    t = stamp(image)
    result = {
        "odom_frame": "odom", "base_frame": BASE_FRAME,
        "odom": [row for row in odometry if abs(row["stamp_ns"] - t) <= 200_000_000],
        "brain_boot_id": Path("/proc/sys/kernel/random/boot_id").read_text(encoding="ascii").strip(),
        "odom_publisher_gid": [list(endpoint.endpoint_gid) for endpoint in
                               node.get_publishers_info_by_topic("/odom")],
        "perception_pid": subprocess.run(["pgrep", "-x", "percep"], capture_output=True, text=True).stdout.strip(),
    }
    log = Path("/robot/persist/log/percep/percep.log")
    try:
        with log.open("rb") as stream:
            stream.seek(max(0, log.stat().st_size - 2 * 1024 * 1024))
            lines = stream.read(2 * 1024 * 1024).decode("utf-8", "replace").splitlines()
            result["intrinsics_log_tail"] = [
                line[:800] for line in lines if "Stereo calibration rectified: output=" in line][-20:]
    except OSError:
        result["intrinsics_log_tail"] = []
    return result


def describe_pair(image, cloud, convert):
    return {
        "image": {"frame": image.header.frame_id, "stamp_ns": stamp(image), "width": image.width,
                  "height": image.height, "encoding": image.encoding, "step": image.step},
        "cloud": {"frame": cloud.header.frame_id, "stamp_ns": stamp(cloud), "width": cloud.width,
                  "height": cloud.height, "point_step": cloud.point_step, "row_step": cloud.row_step,
                  "is_bigendian": cloud.is_bigendian, "fields": [convert(field) for field in cloud.fields]},
    }


def calibration_pairs(images, clouds, earliest_ns):
    cloud_by_stamp = {stamp(cloud): cloud for cloud in clouds}
    return [(stamp(image), image, cloud_by_stamp[stamp(image)]) for image in images
            if stamp(image) >= earliest_ns and stamp(image) in cloud_by_stamp
            and image.header.frame_id == "head_stereo_right"
            and cloud_by_stamp[stamp(image)].header.frame_id == image.header.frame_id]


def stream_record(wire, report, image=b"", cloud=b""):
    if any(len(raw) > 4 * 1024 * 1024 for raw in (image, cloud)):
        raise ValueError("RGB-D sample outside the stream size bound")
    report["sha256"] = {name: hashlib.sha256(raw).hexdigest()
                        for name, raw in (("image.bin", image), ("cloud.bin", cloud)) if raw}
    metadata = json.dumps(report, allow_nan=False).encode()
    wire.write(STREAM_HEADER.pack(b"LMC1", len(metadata), len(image), len(cloud)))
    wire.write(metadata)
    wire.write(image)
    wire.write(cloud)
    wire.flush()


def serve_calibration(wire, report, node, executor, images, clouds, odometry, states, convert):
    import select
    import sys

    pending = None
    idle_until = time.monotonic() + 30
    while time.monotonic() < idle_until:
        executor.spin_once(timeout_sec=0.03)
        if pending is None:
            if not select.select([sys.stdin], [], [], 0)[0]:
                continue
            command = sys.stdin.readline(32)
            if command != "sample\n":
                return
            pending = node.get_clock().now().nanoseconds
            deadline = time.monotonic() + 3
        candidates = calibration_pairs(images, clouds, pending)
        pairs = [(t, image, cloud) for t, image, cloud in candidates
                 if odometry and odometry[-1]["stamp_ns"] >= t + 150_000_000]
        if pairs:
            t, image, cloud = min(pairs, key=lambda row: row[0])
            sample = dict(report, status="paired_without_tf", sample_ros_ns=node.get_clock().now().nanoseconds,
                          state_association=associate_state(list(states), t),
                          calibration_capture=calibration_metadata(node, image, odometry),
                          **describe_pair(image, cloud, convert))
            stream_record(wire, sample, bytes(image.data), bytes(cloud.data))
        elif time.monotonic() < deadline:
            continue
        else:
            stream_record(wire, dict(report, status="rejected", error="no fresh RGB-D and odometry pair"))
        pending = None
        idle_until = time.monotonic() + 30


def capture(output, calibration=False, wire=None):
    import rclpy
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.node import Node
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
    from rclpy.time import Time
    from rosidl_runtime_py.convert import message_to_ordereddict
    from sensor_msgs.msg import Image, PointCloud2
    from tf2_ros import Buffer, TransformException, TransformListener

    if wire is None:
        output.mkdir(exist_ok=False)
    report = {"status": "sampling", "motion_commands_sent": False, "image_topic": IMAGE_TOPIC,
              "cloud_topic": CLOUD_TOPIC, "base_frame": BASE_FRAME, "max_skew_ns": MAX_SKEW_NS}
    context = rclpy.context.Context()
    rclpy.init(args=[], context=context)
    node = executor = None
    try:
        node = Node("lumina_rgbd_snapshot", context=context, enable_rosout=False,
                    start_parameter_services=False, use_global_arguments=False)
        executor = SingleThreadedExecutor(context=context)
        executor.add_node(node)
        if calibration:
            discovery_deadline = time.monotonic() + 4
            while True:
                graph = dict(node.get_topic_names_and_types())
                ready = (graph.get(IMAGE_TOPIC) == ["sensor_msgs/msg/Image"]
                         and graph.get(CLOUD_TOPIC) == ["sensor_msgs/msg/PointCloud2"]
                         and graph.get("/odom") == ["nav_msgs/msg/Odometry"]
                         and graph.get(STATE_TOPIC) == ["aimdk_msgs/msg/McCommonState"])
                if ready or time.monotonic() >= discovery_deadline:
                    break
                executor.spin_once(timeout_sec=0.1)
            report["calibration_graph"] = {topic: graph.get(topic, [])
                                           for topic in (IMAGE_TOPIC, CLOUD_TOPIC, "/odom", STATE_TOPIC)}
        else:
            for _ in range(20):
                executor.spin_once(timeout_sec=0.1)
            graph = dict(node.get_topic_names_and_types())
        if graph.get(IMAGE_TOPIC) != ["sensor_msgs/msg/Image"] or graph.get(CLOUD_TOPIC) != ["sensor_msgs/msg/PointCloud2"]:
            raise ValueError("factory image/cloud types do not uniquely match the reviewed interfaces")
        publishers = {topic: node.get_publishers_info_by_topic(topic) for topic in (IMAGE_TOPIC, CLOUD_TOPIC)}
        report["publishers"] = {
            topic: [{"node": endpoint.node_name, "namespace": endpoint.node_namespace,
                     "reliability": str(endpoint.qos_profile.reliability),
                     "durability": str(endpoint.qos_profile.durability)}
                    for endpoint in endpoints]
            for topic, endpoints in publishers.items()
        }

        def qos_for(topic):
            offered = [endpoint.qos_profile for endpoint in publishers[topic]]
            reliability = (ReliabilityPolicy.RELIABLE if offered and all(
                profile.reliability == ReliabilityPolicy.RELIABLE for profile in offered)
                else ReliabilityPolicy.BEST_EFFORT)
            durability = (DurabilityPolicy.TRANSIENT_LOCAL if offered and all(
                profile.durability == DurabilityPolicy.TRANSIENT_LOCAL for profile in offered)
                else DurabilityPolicy.VOLATILE)
            return QoSProfile(depth=6, reliability=reliability, durability=durability)

        images, clouds = deque(maxlen=6), deque(maxlen=6)
        states = deque(maxlen=500)
        odometry = deque(maxlen=150)
        if calibration and graph.get("/odom") == ["nav_msgs/msg/Odometry"]:
            from nav_msgs.msg import Odometry

            def odom_callback(message):
                if (message.header.frame_id, message.child_frame_id) == ("odom", BASE_FRAME):
                    pose = message.pose.pose
                    odometry.append({"stamp_ns": stamp(message), "received_ros_ns": node.get_clock().now().nanoseconds,
                                     "xyz": [pose.position.x, pose.position.y, pose.position.z],
                                     "xyzw": [pose.orientation.x, pose.orientation.y, pose.orientation.z,
                                              pose.orientation.w]})

            publishers["/odom"] = node.get_publishers_info_by_topic("/odom")
            node.create_subscription(Odometry, "/odom", odom_callback, qos_for("/odom"))
        report["state_topic"] = STATE_TOPIC
        if graph.get(STATE_TOPIC) == ["aimdk_msgs/msg/McCommonState"]:
            from aimdk_msgs.msg import McCommonState

            def state_callback(message):
                body = message_to_ordereddict(message)
                measured = body.get("header", {}).get("meas_stamp", {})
                states.append({"header_ns": stamp(message),
                               "measurement_ns": measured.get("sec", 0) * 1_000_000_000 + measured.get("nanosec", 0),
                               "received_ros_ns": node.get_clock().now().nanoseconds,
                               "form": body.get("form_state", {}).get("current_form"),
                               # Stationarity alone does not imply odometry readiness.
                               "action_value": body.get("action_info", {}).get("current_action", {}).get("value"),
                               "action_desc": body.get("action_info", {}).get("action_desc"),
                               "is_fallen": body.get("is_fallen"),
                               "is_moving": body.get("is_moving"), "posture": body.get("posture")})

            node.create_subscription(McCommonState, STATE_TOPIC, state_callback,
                                     QoSProfile(depth=100, reliability=ReliabilityPolicy.BEST_EFFORT,
                                                durability=DurabilityPolicy.VOLATILE))
        else:
            report["state_topic_error"] = "reviewed type not available"
        node.create_subscription(Image, IMAGE_TOPIC, images.append, qos_for(IMAGE_TOPIC))
        node.create_subscription(PointCloud2, CLOUD_TOPIC, clouds.append, qos_for(CLOUD_TOPIC))
        if wire is not None:
            serve_calibration(wire, report, node, executor, images, clouds, odometry, states, message_to_ordereddict)
            return 0
        buffer = Buffer()
        listener = TransformListener(buffer, node, spin_thread=False)
        first_ros = node.get_clock().now().nanoseconds
        deadline = time.monotonic() + (5 if calibration else 12)
        pair = None
        transforms = {}
        while time.monotonic() < deadline:
            executor.spin_once(timeout_sec=0.1)
            if not images or not clouds:
                continue
            if calibration:
                candidates = calibration_pairs(images, clouds, first_ros + 200_000_000)
                if not candidates:
                    continue
                t, image, cloud = min(candidates, key=lambda entry: entry[0])
                if not 0 <= node.get_clock().now().nanoseconds - t <= 2_000_000_000:
                    continue
                pair = image, cloud
                if odometry and max(p["stamp_ns"] for p in odometry) >= t + 150_000_000:
                    break
                continue
            image, cloud = min(((i, c) for i in images for c in clouds),
                               key=lambda candidate: (abs(stamp(candidate[0]) - stamp(candidate[1])),
                                                      -stamp(candidate[0])))
            age = node.get_clock().now().nanoseconds - min(stamp(image), stamp(cloud))
            if min(stamp(image), stamp(cloud)) <= 0 or abs(stamp(image) - stamp(cloud)) > MAX_SKEW_NS:
                continue
            if not -MAX_SKEW_NS <= age <= 2_000_000_000:
                report["last_pair_age_ns"] = age
                continue
            pair = image, cloud
            try:
                optical = image.header.frame_id
                source = cloud.header.frame_id
                base_tf = buffer.lookup_transform(BASE_FRAME, optical, Time.from_msg(image.header.stamp))
                cloud_tf = None if source == optical else buffer.lookup_transform(
                    optical, source, Time.from_msg(cloud.header.stamp))
                transforms = {"base_from_optical": message_to_ordereddict(base_tf),
                              "optical_from_cloud": None if cloud_tf is None else message_to_ordereddict(cloud_tf),
                              "cloud_already_in_image_frame": source == optical}
                break
            except TransformException as error:
                report["last_tf_error"] = str(error)[:500]
        report.update(image_samples_retained=len(images), cloud_samples_retained=len(clouds))
        if pair is None:
            raise ValueError("no factory RGB and cloud pair within the time bound")
        image, cloud = pair
        report["state_samples_retained"] = len(states)
        report["state_association"] = associate_state(list(states), stamp(image))
        if calibration:
            report["calibration_capture"] = calibration_metadata(node, image, odometry)
        for name, message in (("image", image), ("cloud", cloud)):
            if not 0 < len(message.data) <= 24 * 1024 * 1024:
                raise ValueError(f"{name} data is empty or exceeds the capture size bound")
            (output / f"{name}.bin").write_bytes(bytes(message.data))
        report.update(status="paired_with_tf" if transforms else "paired_without_tf",
                      sample_ros_ns=node.get_clock().now().nanoseconds,
                      transforms=transforms, **describe_pair(image, cloud, message_to_ordereddict))
    except (ValueError, RuntimeError) as error:
        report.update(status="rejected", error=str(error))
        if wire is not None:
            stream_record(wire, report)
    finally:
        if wire is None:
            (output / "capture.json").write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")
        if executor is not None:
            executor.shutdown()
        if node is not None:
            node.destroy_node()
        if context.ok():
            context.shutdown()
    return 0 if report["status"].startswith("paired_") else 1


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path, nargs="?")
    parser.add_argument("--calibration", action="store_true")
    parser.add_argument("--stream", action="store_true")
    args = parser.parse_args()
    if args.stream:
        import os
        import sys

        with os.fdopen(os.dup(sys.stdout.fileno()), "wb") as wire:
            os.dup2(sys.stderr.fileno(), sys.stdout.fileno())
            raise SystemExit(capture(None, calibration=True, wire=wire))
    if args.output is None:
        parser.error("output is required outside stream mode")
    raise SystemExit(capture(args.output, args.calibration))
