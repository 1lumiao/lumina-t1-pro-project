"""Board-side ROS2 reader. ROS imports occur only inside collect()."""
from __future__ import annotations

import json
import os
import platform
import shutil
import socket
import subprocess
import time
from pathlib import Path

from .capture import CURRENT_MAP, TOPICS, canonical_hash, make_record, match_type, validate_profile
from .localization import check_localization


def plain(value):
    if isinstance(value, dict):
        return {str(key): plain(item) for key, item in value.items()}
    if isinstance(value, (list, tuple)):
        return [plain(item) for item in value]
    if hasattr(value, "tolist"):
        return plain(value.tolist())
    return value


def _save(path, value):
    path.write_text(json.dumps(value, ensure_ascii=False, indent=2, allow_nan=False) + "\n", encoding="utf-8")


def collect(profile, output, board, mode="inventory", expected=None, duration=8.0):
    """Discover contracts; optionally subscribe and query current map, never command."""
    validate_profile(profile)
    if mode not in ("inventory", "localization") or board not in ("brain", "motion_control"):
        raise ValueError("Unknown collection mode or board role")
    if not 3 <= duration <= 30:
        raise ValueError("Capture duration must be 3–30 seconds")
    if mode == "localization" and not isinstance(expected, dict):
        raise ValueError("An independent expected-map file is required")
    output = Path(output)
    output.mkdir(parents=True, exist_ok=False)
    metadata = {"schema_version": 1, "declared_board_role": board, "board_identity_verified": False,
                "mode": mode, "hostname": socket.gethostname(), "system": platform.system(),
                "kernel": platform.release(), "python": platform.python_version(),
                "ros_environment": {key: os.environ.get(key) for key in ("ROS_DISTRO", "ROS_DOMAIN_ID", "RMW_IMPLEMENTATION")},
                "firmware_version": None, "firmware_version_observed": False,
                "profile_hash": canonical_hash(profile), "capture_started_wall_sec": time.time(),
                "motion_commands_sent": False, "errors": []}
    _save(output / "metadata.json", metadata)
    _save(output / "profile.json", profile)
    if expected is not None:
        _save(output / "expected-map.json", expected)
    if platform.system() != "Linux" or os.environ.get("ROS_DISTRO") != "humble":
        metadata["errors"].append({"stage": "environment", "error": "expected_linux_ros2_humble"})
        _save(output / "metadata.json", metadata)
        raise RuntimeError("Collection requires the verified Linux/ROS2 Humble environment on a robot board")
    try:
        release = platform.freedesktop_os_release()
        metadata["os_release"] = {key: release.get(key) for key in ("ID", "VERSION_ID", "PRETTY_NAME")}
    except OSError:
        metadata["os_release"] = None
    try:
        import rclpy
        from rclpy.executors import SingleThreadedExecutor
        from rclpy.node import Node
        from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
        from rclpy.time import Time
        from rosidl_runtime_py.utilities import get_message, get_service
        from rosidl_runtime_py.convert import message_to_ordereddict
    except ImportError as error:
        metadata["errors"].append({"stage": "ROS_import", "error_type": type(error).__name__})
        _save(output / "metadata.json", metadata)
        raise RuntimeError("ROS2 is unavailable here; run this reader in the robot's verified ROS2 environment") from None

    context = rclpy.context.Context()
    node = None
    executor = None
    try:
        rclpy.init(args=[], context=context)
        node = Node("lumina_readonly_" + str(os.getpid()), context=context,
                    enable_rosout=False, start_parameter_services=False, use_global_arguments=False)
        executor = SingleThreadedExecutor(context=context)
        executor.add_node(node)
        deadline = time.monotonic() + 3.0
        while time.monotonic() < deadline:
            executor.spin_once(timeout_sec=0.1)
        topics = {name: sorted(types) for name, types in node.get_topic_names_and_types()}
        services = {name: sorted(types) for name, types in node.get_service_names_and_types()}
        graph = {"topics": topics, "services": services, "publishers": {}, "capture_wall_sec": time.time()}
        qos_by_role = {}
        for role, (name, expected_type) in TOPICS.items():
            publishers = node.get_publishers_info_by_topic(name)
            graph["publishers"][name] = [
                {"node_name": entry.node_name, "node_namespace": entry.node_namespace, "topic_type": entry.topic_type,
                 "reliability": str(entry.qos_profile.reliability), "durability": str(entry.qos_profile.durability)}
                for entry in publishers]
            reliability = (ReliabilityPolicy.BEST_EFFORT if not publishers or any(
                entry.qos_profile.reliability == ReliabilityPolicy.BEST_EFFORT for entry in publishers)
                else ReliabilityPolicy.RELIABLE)
            durability = (DurabilityPolicy.TRANSIENT_LOCAL if publishers and all(
                entry.qos_profile.durability == DurabilityPolicy.TRANSIENT_LOCAL for entry in publishers)
                else DurabilityPolicy.VOLATILE)
            qos_by_role[role] = QoSProfile(depth=10, reliability=reliability, durability=durability)
        _save(output / "graph.json", graph)
        known_types = set(kind for types in list(topics.values()) + list(services.values()) for kind in types)
        interface_results = []
        ros2 = shutil.which("ros2")
        for kind in profile["inspect_interfaces"]:
            entry = {"type": kind, "seen_in_graph": kind in known_types}
            if ros2:
                try:
                    process = subprocess.run([ros2, "interface", "show", kind], capture_output=True,
                                             timeout=2.0, text=True, encoding="utf-8", errors="replace", check=False)
                    entry.update(returncode=process.returncode)
                    if process.returncode == 0:
                        definition = process.stdout
                        file = "interface-" + kind.replace("/", "__") + ".txt"
                        (output / file).write_text(definition, encoding="utf-8")
                        entry.update(definition_file=file, definition_sha256=canonical_hash(definition))
                    else:
                        entry["error"] = "interface_definition_unavailable"
                        entry["diagnostic"] = process.stderr[:2000]
                except subprocess.TimeoutExpired:
                    entry["error"] = "interface_query_timeout"
            else:
                entry["error"] = "ros2_cli_not_available"
            interface_results.append(entry)
        _save(output / "interfaces.json", interface_results)
        if mode == "inventory":
            metadata["inventory_completed"] = True
            return metadata

        from tf2_ros import Buffer, TransformListener
        buffer = Buffer()
        listener = TransformListener(buffer, node, spin_thread=False)
        latest = {}
        subscriptions = []
        issues = []

        def callback(role):
            def receive(message):
                try:
                    latest[role] = {"message": plain(message_to_ordereddict(message)),
                                    "received_wall_sec": time.time(),
                                    "received_ros_sec": node.get_clock().now().nanoseconds / 1e9}
                except Exception as error:
                    issues.append(role + "_conversion_" + type(error).__name__)
            return receive

        for role, (name, kind) in TOPICS.items():
            if not match_type(name, kind, topics):
                issues.append(role + "_type_not_uniquely_confirmed")
                continue
            try:
                subscriptions.append(node.create_subscription(get_message(kind), name, callback(role), qos_by_role[role]))
            except Exception as error:
                issues.append(role + "_subscription_" + type(error).__name__)
        query_client = query_type = None
        if match_type(CURRENT_MAP[0], CURRENT_MAP[1], services):
            try:
                query_type = get_service(CURRENT_MAP[1])
                # This is the only application service client created in this module.
                query_client = node.create_client(query_type, CURRENT_MAP[0])
            except Exception as error:
                issues.append("current_map_client_" + type(error).__name__)
        else:
            issues.append("current_map_type_not_uniquely_confirmed")

        query = None
        query_started = None
        map_query = None
        next_query = 0.0
        next_sample = time.monotonic() + 2.0
        deadline = time.monotonic() + duration
        evaluations = []
        while time.monotonic() < deadline:
            executor.spin_once(timeout_sec=0.05)
            now = time.monotonic()
            if query is not None and query.done():
                try:
                    response = plain(message_to_ordereddict(query.result()))
                    map_query = {"message": response, "received_wall_sec": time.time()}
                except Exception as error:
                    issues.append("current_map_response_" + type(error).__name__)
                query = None
            if query is not None and now - query_started > 2.0:
                # Do not retry an uncertain request in the same collection session.
                issues.append("current_map_query_timeout")
                query.cancel()
                query = None
                query_client = None
            if query_client is not None and query is None and now >= next_query:
                next_query = now + 3.0
                if query_client.service_is_ready():
                    try:
                        request = query_type.Request()
                        request.header.header.stamp = node.get_clock().now().to_msg()
                        query = query_client.call_async(request)
                        query_started = now
                    except Exception as error:
                        issues.append("current_map_request_contract_" + type(error).__name__)
                        query_client = None
            if now >= next_sample:
                next_sample = now + 1.0
                transform = None
                transform_error = None
                try:
                    transform = plain(message_to_ordereddict(buffer.lookup_transform("map", "base_link", Time())))
                except Exception as error:
                    transform_error = type(error).__name__ + ": " + str(error)[:500]
                record = make_record(expected, latest, transform, map_query,
                    node.get_clock().now().nanoseconds / 1e9, time.time(), list(dict.fromkeys(issues)))
                if transform_error:
                    record["tf_error"] = transform_error
                index = len(evaluations) + 1
                _save(output / f"localization-{index:03d}.json", record)
                evaluations.append({"record": f"localization-{index:03d}.json", "check": check_localization(record)})
        _save(output / "latest-messages.json", latest)
        _save(output / "current-map-query.json", map_query)
        _save(output / "checks.json", evaluations)
        metadata.update(records_collected=len(evaluations), subscriptions_created=len(subscriptions),
                        current_map_read_queries_enabled=query_type is not None,
                        collection_issues=list(dict.fromkeys(issues)),
                        localization_consistent_records=sum(e["check"]["localization_consistency_passed"] for e in evaluations),
                        navigation_execution_verified=False)
        # Keep listener and subscriptions alive until the node is explicitly destroyed.
        return metadata
    except Exception as error:
        metadata["errors"].append({"stage": "collection", "error_type": type(error).__name__})
        raise
    finally:
        metadata["capture_finished_wall_sec"] = time.time()
        _save(output / "metadata.json", metadata)
        if executor is not None:
            executor.shutdown()
        if node is not None:
            node.destroy_node()
        if context.ok():
            context.shutdown()
