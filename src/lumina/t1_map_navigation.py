"""Use the factory saved-map loader, localization and global navigation service."""
from contextlib import contextmanager
from copy import deepcopy
import json
import math
import time
from pathlib import Path
from uuid import uuid4

import numpy as np

from .t1_factory_map import MAP_ID
from .t1_mapped_route import angle, rigid_alignment
from .t1_map_workspace import Geometry, heading, native_inventory, write_record
from .t1_map_stop_selection import (
    cell_cost, path_footprint_collision, plan_clearance_route, plan_footprint_route, stop_candidates, stop_cost,
    wider_passage_stops,
)
from .t1_native_navigation import FactoryNavigationNotReady, yaw_of, stamp_ns

LOCALIZATION = '/loc_pose'
SLAM = '/slam_state'
GLOBAL_MAP = '/grid_map_origin'
POSITION_TOLERANCE_M = .35
HEADING_TOLERANCE_RAD = .25
COSTMAP_NODES = ("/global_costmap/global_costmap", "/local_costmap/local_costmap")
RADIUS_CONFIG = Path(__file__).resolve().parents[2] / "configs/t1_map_navigation.json"
LIVE_KEEPOUT_TOPIC = "/lumina/dynamic_keepout/mask_v4"


class FactoryBaseReader:
    """Keep the grid and DDS source stamp together on the board's Humble build."""

    def __init__(self, node):
        from nav_msgs.msg import OccupancyGrid
        from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
        from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy

        class PollOnly(MutuallyExclusiveCallbackGroup):
            def can_execute(self, entity):
                return False

        # A late joiner can receive one retained sample from each factory writer.
        qos = QoSProfile(depth=2, reliability=ReliabilityPolicy.RELIABLE,
                         durability=DurabilityPolicy.TRANSIENT_LOCAL)
        # Humble's executor discards MessageInfo. The subscription still uses
        # the owner node's lifetime and only this reader takes its samples.
        self.subscription = node.create_subscription(OccupancyGrid, GLOBAL_MAP, lambda message: None,
                                                     qos, callback_group=PollOnly())
        self.latest = None, 0

    def poll(self):
        sub = self.subscription
        with sub.handle:
            while (taken := sub.handle.take_message(sub.msg_type, sub.raw)) is not None:
                grid, info = taken
                source = info['source_timestamp']
                if source > self.latest[1]:
                    self.latest = grid, source
        return self.latest


def keepout_publisher(node):
    from nav_msgs.msg import OccupancyGrid
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy

    qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                     durability=DurabilityPolicy.TRANSIENT_LOCAL)
    return node.create_publisher(OccupancyGrid, LIVE_KEEPOUT_TOPIC, qos)


def keepout_message(source_ns, *, base=None, cells=None):
    from nav_msgs.msg import OccupancyGrid

    message = OccupancyGrid() if base is None else OccupancyGrid(
        header=deepcopy(base.header), info=deepcopy(base.info), data=cells)
    message.header.frame_id = "map"
    message.header.stamp.sec, message.header.stamp.nanosec = divmod(time.time_ns(), 1_000_000_000)
    message.info.map_load_time.sec, message.info.map_load_time.nanosec = divmod(source_ns, 1_000_000_000)
    return message


def bound_costmap_service(scope):
    return f"/{scope}_costmap/{scope}_costmap/lumina_bound_costmap"


class LocalizationUnavailable(RuntimeError):
    """The factory map and localization samples are unavailable or inconsistent."""

    def __init__(self, message, *, feedback=None):
        super().__init__(message)
        self.feedback = feedback


class FutureLocalizationSample(LocalizationUnavailable):
    def __init__(self, stamp_ns, now_ns):
        super().__init__(f"原厂地图到机身的 TF 时间超前 {(stamp_ns-now_ns)/1e6:.0f} ms")
        self.stamp_ns, self.now_ns = stamp_ns, now_ns


class UnindexableLocalizationPose(LocalizationUnavailable):
    """The factory pose cannot be represented in the navigation grid."""


class FactoryPathUnavailable(RuntimeError):
    """The planner replied, but this candidate did not yield an acceptable path."""


class FactoryPathClearanceUnavailable(FactoryPathUnavailable):
    """The returned path overlaps an obstacle or does not have footprint clearance."""


class MapCostmapUnavailable(RuntimeError):
    """A fresh costmap for the selected map is not yet available."""


class LearnedStopOccupied(RuntimeError):
    """A selected pose became occupied before any navigation command was sent."""


class FactoryMapRequestRejected(RuntimeError):
    def __init__(self, kind, message):
        super().__init__('原厂地图服务拒绝：' + message)
        self.kind, self.message = kind, message


def geometry_matches(grid, expected):
    info = grid.info
    return (grid.header.frame_id == 'map' and info.width == expected['width'] and info.height == expected['height']
        and abs(info.resolution-expected['resolution']) < 1e-6
        and abs(info.origin.position.x-expected['origin'][0]) < .002
        and abs(info.origin.position.y-expected['origin'][1]) < .002
        and abs(angle(yaw_of(info.origin.orientation)-expected['origin'][2])) < .002)


def planar_pose(position, rotation):
    quaternion = (rotation.x, rotation.y, rotation.z, rotation.w)
    if (not all(math.isfinite(v) for v in (position.x, position.y, *quaternion))
            or not math.isclose(sum(v*v for v in quaternion), 1., abs_tol=.02)):
        return None
    return position.x, position.y, yaw_of(rotation)


def latest_localization_tf(buffer):
    from rclpy.time import Time
    from tf2_ros import TransformException

    samples = {}
    for parent, child in (("map", "odom"), ("odom", "base_link"), ("map", "base_link")):
        name = f"{parent}->{child}"
        try:
            tf = buffer.lookup_transform(parent, child, Time())
        except TransformException:
            samples[name] = None
        else:
            samples[name] = {"stamp_ns": stamp_ns(tf),
                             "pose": planar_pose(tf.transform.translation, tf.transform.rotation)}
    return samples


def saved_pose_sample(expected, grid, slam, located, tf, now_ns):
    from rclpy.time import Time
    from tf2_ros import TransformException

    if grid is None or not geometry_matches(grid, expected):
        raise RuntimeError("等待所选地图的原厂导航栅格")
    if slam is None or slam[0] != "kLoc:kTracking" or time.monotonic()-slam[1] > 5:
        raise RuntimeError("原厂正在重定位或跟踪状态已过期")
    try:
        transform = tf.lookup_transform("map", "base_link", Time())
        stamp = stamp_ns(transform)
        if stamp <= 0:
            raise RuntimeError("原厂地图到机身的 TF 无有效时间戳")
        now = now_ns()
        age = now - stamp
        if age < 0:
            raise FutureLocalizationSample(stamp, now)
        if age > 1_000_000_000:
            raise RuntimeError(f"原厂地图到机身的 TF 已过期 · {age/1e6:.0f} ms")
        odom = tf.lookup_transform("odom", "base_link", Time(nanoseconds=stamp)).transform
    except TransformException as error:
        raise RuntimeError("等待同一时刻的原厂地图和里程计 TF") from error
    p = planar_pose(transform.transform.translation, transform.transform.rotation)
    o = planar_pose(odom.translation, odom.rotation)
    if p is None or o is None:
        raise RuntimeError("原厂 TF 位姿无效")
    # The factory costmap conversion uses signed int cell indices, also for points outside the saved map.
    geometry = Geometry(expected['width'], expected['height'], expected['resolution'], *expected['origin'])
    index_limit = 1 << 31
    if any(not -index_limit <= cell < index_limit for cell in geometry.pixel(*p[:2])):
        raise UnindexableLocalizationPose("原厂定位 TF 超出导航栅格索引范围")
    source = "factory_tf"
    if located is not None and 0 <= now-stamp_ns(located) <= 1_000_000_000:
        if located.header.frame_id != "map":
            raise RuntimeError("原厂定位消息坐标系与所选图不一致")
        body = located.pose.pose
        loc = planar_pose(body.position, body.orientation)
        try:
            paired = tf.lookup_transform("map", "base_link", Time(nanoseconds=stamp_ns(located))).transform
        except TransformException as error:
            raise RuntimeError("等待与原厂定位同一时刻的 TF") from error
        paired_pose = planar_pose(paired.translation, paired.rotation)
        if (loc is None or paired_pose is None or math.dist(loc[:2], paired_pose[:2]) > .5
                or abs(heading(loc[2]-paired_pose[2])) > .25):
            raise RuntimeError("原厂定位与导航 TF 不一致")
        source = "factory_tf_and_loc_pose"

    # The navigation raster is a saved snapshot. Tracking may still be valid
    # across its bounds or where the layout has changed since it was saved.
    return {"stamp_ns": stamp, **dict(zip(("x", "y", "yaw"), p)),
            **dict(zip(("odom_x", "odom_y", "odom_yaw"), o))}, source


def require_global_grid(geometry, expected):
    if (geometry.width != expected["width"] or geometry.height != expected["height"]
            or abs(geometry.resolution - expected["resolution"]) >= 1e-6
            or math.hypot(geometry.x - expected["origin"][0], geometry.y - expected["origin"][1]) >= .002
            or abs(angle(geometry.yaw - expected["origin"][2])) >= .002):
        raise RuntimeError("等待所选地图的有效原厂全局代价图")


def require_free_goal(grid, expected, goal):
    geometry, costs = grid
    require_global_grid(geometry, expected)
    x, y = (math.floor(v) for v in geometry.pixel(goal["x_m"], goal["y_m"]))
    if not (0 <= x < geometry.width and 0 <= y < geometry.height):
        raise ValueError("目标超出原厂导航栅格范围")
    if (goal.get('required_passage') or goal.get('exact_station')) and not 0 <= costs[y, x] < 253:
        raise LearnedStopOccupied('原厂有效代价图显示本次必停站位已占用')
    if not 0 <= costs[y, x] < 254:
        if goal.get('station_policy', {}).get('mode') == 'adaptive':
            raise LearnedStopOccupied('原厂有效代价图显示本次可调站位已占用')
        raise ValueError("目标必须落在原厂有效代价图的已知空地")


def read_factory_navigation_grid(root, *, include_cells=False):
    import yaml
    from PIL import Image

    grid = yaml.safe_load((root/"grid_map_origin.yaml").read_text(encoding="utf-8"))
    raster = root / grid["image"]
    if not raster.resolve().is_relative_to(root.resolve()):
        raise ValueError("导航栅格路径不在原厂地图目录内")
    with Image.open(raster) as image:
        width, height = image.size
        result = {"width": width, "height": height, "resolution": float(grid["resolution"]), "origin": grid["origin"]}
        if include_cells:
            if grid.get("mode", "trinary") != "trinary":
                raise ValueError("原厂底图编码无法核对")
            pixels = np.asarray(image.convert("L"))[::-1] / 255.
            probability = pixels if grid["negate"] else 1. - pixels
            result["cells"] = np.select(
                (probability > grid["occupied_thresh"], probability < grid["free_thresh"]),
                (100, 0), default=-1).astype(np.int8).ravel()
    return result


def resolve_factory_map(map_id):
    if not isinstance(map_id, str) or not MAP_ID.fullmatch(map_id):
        raise ValueError("地图 ID 无效")
    root = Path("/robot/data/keyinfo/MapManagerModule") / map_id
    metadata = json.loads((root/"metadata.json").read_bytes())
    if metadata["map_id"] != map_id or Path(metadata["map_path"]).resolve() != root.resolve():
        raise ValueError("厂家地图目录与所选地图 ID 不一致")
    return {"map_id": map_id, "map_path": str(root), **read_factory_navigation_grid(root)}


class MapLoadBinding:
    """Share the factory load fence across the loader, pose stream and navigation worker."""

    def __init__(self, workspace, boot_id):
        self.path = workspace / "data/maps/workbench/navigation-base.json"
        self.boot_id = boot_id
        self.unique_sample = None

    def read(self):
        try:
            record = json.loads(self.path.read_bytes())
        except FileNotFoundError:
            return None
        return record if record["boot_id"] == self.boot_id else None

    @staticmethod
    def identity_key(identity):
        return {k: identity[k] for k in ("map_id", "native_files") if k in identity}

    def record(self, identity, started_ns, source_ns=0):
        self.path.parent.mkdir(parents=True, exist_ok=True)
        write_record(self.path, {"boot_id": self.boot_id, "identity": self.identity_key(identity),
                                 "started_ns": started_ns, "source_ns": source_ns})

    def accepts(self, identity, expected, grid, source_ns):
        return self.accepts_record(self.read(), self.identity_key(identity), expected, grid, source_ns)

    def accepts_record(self, record, key, expected, grid, source_ns):
        if record is not None:
            return record["identity"] == key and record["started_ns"] < source_ns == record["source_ns"]
        if source_ns <= 0:
            return False
        # An already loaded factory map can be adopted when exactly one
        # saved map can have produced its geometry and cells.
        if self.unique_sample is not None and self.unique_sample[0] is grid:
            return self.unique_sample[1]
        root = Path(expected["map_path"])
        for candidate in root.parent.iterdir():
            if candidate == root or not (candidate / "metadata.json").is_file():
                continue
            other = read_factory_navigation_grid(candidate)
            if geometry_matches(grid, other):
                other = read_factory_navigation_grid(candidate, include_cells=True)
                if np.array_equal(grid.data, other["cells"]):
                    self.unique_sample = grid, False
                    return False
        self.unique_sample = grid, True
        return True


def factory_boot_id():
    return Path("/proc/sys/kernel/random/boot_id").read_text(encoding="ascii").strip()


class MapNavigation:
    def __init__(self, native, identity, *, workspace=None):
        from rclpy.qos import qos_profile_sensor_data
        self.native, self.robot, self.identity = native, native.robot, identity
        self.map_id = identity['map_id']
        self.clients = {}
        self.expected = None
        self.base_sample = None, 0
        self.binding = MapLoadBinding(workspace, factory_boot_id()) if workspace is not None else None
        self.robot.subscribe(LOCALIZATION, 'nav_msgs/msg/Odometry', qos_profile_sensor_data)
        self.robot.subscribe(SLAM, 'aimdk_msgs/msg/SlamState', qos_profile_sensor_data)
        self.base_reader = FactoryBaseReader(self.robot.node)

    def poll_base(self):
        reader = getattr(self, 'base_reader', None)
        if reader is not None:
            sample = reader.poll()
            if sample is not self.base_sample:
                self.base_sample = sample
                self.robot.latest[GLOBAL_MAP] = sample[0], time.monotonic()
        return getattr(self, 'base_sample', (None, 0))

    def request(self, kind, service, configure=None):
        from rosidl_runtime_py.utilities import get_service
        if service not in self.clients:
            cls = get_service('aimdk_msgs/srv/'+kind)
            self.clients[service] = cls, self.robot.node.create_client(cls, service)
        cls, client = self.clients[service]
        if not client.wait_for_service(timeout_sec=5):
            raise RuntimeError('原厂地图服务未就绪：'+service)
        request = cls.Request()
        request.header.header.stamp = self.robot.node.get_clock().now().to_msg()
        if configure:
            configure(request)
        future = client.call_async(request)
        from .t1_visual_runtime import wait_for_future
        wait_for_future(self.robot, future, 12)
        result = future.result() if future.done() else None
        if result is None:
            raise RuntimeError('原厂地图服务未返回：'+service)
        if result.header.header.code != 0 or result.header.status.value not in (0,1):
            raise FactoryMapRequestRejected(kind, result.header.message)
        return result

    def current_map(self):
        return self.request('GetCurrentMap','/aimdk_5Fmsgs/srv/GetCurrentMap').map_id

    def localized_pose(self, *, compare_loc_pose=True):
        self.poll_base()
        grid = self.robot.latest.get(GLOBAL_MAP, (None, 0))[0]
        slam, received = self.robot.latest.get(SLAM, (None, 0))
        located = self.robot.latest.get(LOCALIZATION, (None, 0))[0] if compare_loc_pose else None
        try:
            return saved_pose_sample(self.expected, grid, (slam.state_msg, received) if slam else None,
                                     located, self.native.tf, lambda: self.robot.node.get_clock().now().nanoseconds)[0]
        except (FutureLocalizationSample, UnindexableLocalizationPose):
            raise
        except RuntimeError as error:
            raise LocalizationUnavailable(str(error)) from error

    def localization_snapshot(self, pose=None):
        """Collect independent TF streams alongside the time-aligned control sample."""
        now = self.robot.node.get_clock().now().nanoseconds
        slam, received = self.robot.latest.get(SLAM, (None, 0))
        sample = {"now_ns": now, "pose": pose, "slam": slam.state_msg if slam else None,
                  "slam_received_age_s": time.monotonic() - received if slam else None, "tf": latest_localization_tf(self.native.tf)}
        for topic in (LOCALIZATION, "/odom"):
            message = self.robot.latest.get(topic, (None, 0))[0]
            if message is not None:
                body = message.pose.pose
                sample[topic] = {"stamp_ns": stamp_ns(message), "frame": message.header.frame_id,
                                 "pose": planar_pose(body.position, body.orientation)}
        return sample

    def wait_localized_pose(self, *, timeout=5., after_ns=0):
        deadline = time.monotonic() + timeout
        while True:
            if self.robot.cancelled():
                raise InterruptedError('运行已取消')
            try:
                pose = self.localized_pose()
                if not after_ns or pose["stamp_ns"] > after_ns:
                    return pose
                raise RuntimeError("等待回执之后的新鲜同图位姿")
            except RuntimeError:
                remaining = deadline - time.monotonic()
                if remaining <= 0:
                    raise
            self.robot.spin(min(.08, remaining))

    def costmap_request(self, service_type, service, request):
        return self.costmap_requests(service_type, {service: request})[service]

    def costmap_requests(self, service_type, requests):
        from contextlib import ExitStack
        from .t1_visual_runtime import wait_for_future

        node = self.robot.node
        with ExitStack() as resources:
            clients = {}
            for service in requests:
                client = clients[service] = node.create_client(service_type, service)
                resources.callback(node.destroy_client, client)
            futures = {}
            deadline = time.monotonic() + 5.
            for service, client in clients.items():
                if not client.wait_for_service(timeout_sec=max(0., deadline - time.monotonic())):
                    raise RuntimeError("原厂代价地图服务未就绪 · " + service)
                futures[service] = client.call_async(requests[service])
            responses = {}
            deadline = time.monotonic() + 5.
            for service, future in futures.items():
                if not future.done():
                    wait_for_future(self.robot, future, max(0., deadline - time.monotonic()))
                response = future.result() if future.done() else None
                if response is None:
                    raise RuntimeError("原厂代价地图服务未返回 · " + service)
                responses[service] = response
            return responses

    @contextmanager
    def watch_radius_footprints(self, radius):
        from geometry_msgs.msg import PolygonStamped
        from rclpy.qos import qos_profile_sensor_data

        samples = {}

        def receive(node, message):
            points = message.polygon.points
            samples.pop(node, None)
            if message.header.frame_id != "map" or len(points) < 3:
                return
            x = sum(p.x for p in points) / len(points)
            y = sum(p.y for p in points) / len(points)
            radii = [math.hypot(p.x-x, p.y-y) for p in points]
            if all(math.isfinite(r) and abs(r - radius) <= .001 for r in radii):
                samples[node] = {"min_vertex_radius_m": min(radii), "max_vertex_radius_m": max(radii)}

        subscriptions = []
        try:
            for node in COSTMAP_NODES:
                subscriptions.append(self.robot.node.create_subscription(
                    PolygonStamped, node.rsplit("/", 1)[0] + "/published_footprint",
                    lambda msg, target=node: receive(target, msg), qos_profile_sensor_data))
            yield samples
        finally:
            for subscription in subscriptions:
                self.robot.node.destroy_subscription(subscription)

    def verify_radius_footprints(self, samples):
        deadline = time.monotonic() + 5.
        while len(samples) < len(COSTMAP_NODES):
            if self.robot.cancelled():
                raise InterruptedError("运行已取消")
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                raise RuntimeError("未收到两张原厂代价地图更新后的足迹")
            self.robot.spin(min(.1, remaining))
        return samples.copy()

    def require_stopped_for_radius(self):
        from .t1_visual_runtime import STATE

        states = self.native.state_type
        stopped = (states.NAVI_STATE_IDLE, states.NAVI_STATE_ARRIVED, states.NAVI_STATE_FAILED,
                   states.NAVI_STATE_CANCELED, states.NAVI_STATE_LOW_POWER, states.NAVI_STATE_INIT_FAIL)
        deadline = time.monotonic() + 5.
        while time.monotonic() < deadline:
            if self.robot.cancelled():
                raise InterruptedError("运行已取消")
            self.robot.spin(.08)
            if self.native.latest is None:
                continue
            navigation, received = self.native.latest
            if time.monotonic() - received > 3.:
                continue
            state = self.robot.fresh(STATE, .35)
            if navigation.state not in stopped or state.is_moving or state.is_fallen:
                raise RuntimeError("请在元仔停稳且导航未执行时调整半径")
            return
        raise RuntimeError("未收到新鲜的原厂导航状态，无法调整半径")

    def configure_radius(self):
        """Apply the configured circular footprint to both factory costmaps while idle."""
        from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue
        from rcl_interfaces.srv import GetParameters, SetParametersAtomically

        settings = json.loads(RADIUS_CONFIG.read_bytes())
        radius = settings["robot_radius_m"]
        padding = settings["footprint_padding_m"]
        if type(radius) not in (int, float) or not math.isfinite(radius) or radius <= 0 or padding != 0:
            raise ValueError("导航圆形足迹必须使用正的有限米制半径和零填充")
        fields = ("robot_radius", "footprint_padding", "inflation_layer.inflation_radius")
        double_type = ParameterType.PARAMETER_DOUBLE

        names = (*fields, "footprint")

        def read(nodes):
            requests = {node + "/get_parameters": GetParameters.Request(names=list(names)) for node in nodes}
            responses = self.costmap_requests(GetParameters, requests)
            result = {}
            for node in nodes:
                values = dict(zip(names, responses[node + "/get_parameters"].values, strict=True))
                if (any(values[key].type != double_type for key in fields)
                        or values["footprint"].type != ParameterType.PARAMETER_STRING
                        or values["footprint"].string_value.strip() not in ("", "[]")):
                    raise RuntimeError("原厂代价地图未使用可核验的圆形足迹 · " + node)
                result[node] = {key: values[key].double_value for key in fields}
            return result

        def write(node, values):
            parameters = [Parameter(name=key, value=ParameterValue(type=double_type, double_value=float(value)))
                          for key, value in values.items()]
            response = self.costmap_request(SetParametersAtomically, node + "/set_parameters_atomically",
                                            SetParametersAtomically.Request(parameters=parameters))
            if not response.result.successful:
                raise RuntimeError("原厂代价地图拒绝修改 · " + node + " · " + response.result.reason)

        with self.watch_radius_footprints(radius) as samples:
            before = read(COSTMAP_NODES)
            expected = {node: {**values, "robot_radius": radius, "footprint_padding": padding}
                        for node, values in before.items()}
            changes = {node: {key: value for key, value in values.items() if value != before[node][key]}
                       for node, values in expected.items()}
            if not any(changes.values()):
                return {"before": before, "after": before, "changed": False,
                        "published_footprints": self.verify_radius_footprints(samples)}

            self.require_stopped_for_radius()
            attempted = []
            try:
                for node, values in changes.items():
                    if values:
                        attempted.append(node)
                        write(node, values)
                after = read(COSTMAP_NODES)
                if after != expected:
                    raise RuntimeError("两张原厂代价地图的导航半径读回不一致")
                # Parameter changes require a fresh publication after readback.
                samples.clear()
                footprints = self.verify_radius_footprints(samples)
            except Exception as error:
                rollback_errors = []
                for node in reversed(attempted):
                    try:
                        write(node, {key: before[node][key] for key in changes[node]})
                        if read((node,))[node] != before[node]:
                            raise RuntimeError("恢复后参数读回不一致")
                    except Exception as rollback:
                        rollback_errors.append(str(rollback))
                if rollback_errors:
                    raise RuntimeError(f"{error} · 恢复参数失败 · {' / '.join(rollback_errors)}") from error
                raise
            return {"before": before, "after": after, "changed": True, "published_footprints": footprints}

    def retire_corrections(self, source_ns):
        node = self.robot.node
        subscribers = sum(f"{entry.node_namespace.rstrip('/')}/{entry.node_name}" in COSTMAP_NODES
                          for entry in node.get_subscriptions_info_by_topic(LIVE_KEEPOUT_TOPIC))
        if not subscribers:
            return
        from rclpy.duration import Duration

        publisher = getattr(self, 'retirement_publisher', None)
        if publisher is None:
            # Keep the transient-local retirement available while the factory
            # finishes publishing the new base.
            self.retirement_publisher = publisher = keepout_publisher(node)
        deadline = time.monotonic() + 1.
        while publisher.get_subscription_count() < subscribers and time.monotonic() < deadline:
            self.robot.spin(.05)
        publisher.publish(keepout_message(source_ns))
        if hasattr(publisher, 'wait_for_all_acked'):
            publisher.wait_for_all_acked(Duration(seconds=.5))

    def _load_navigation_base(self, binding, identity, old_record, *, started_localization, reload_base):
        sample = self.poll_base()
        started_ns = 0
        if binding:
            key = binding.identity_key(identity)
            if (not started_localization and not reload_base and self.matches_saved_base(sample[0])
                    and binding.accepts_record(old_record, key, self.expected, *sample)):
                return 0
            previous_source = max(sample[1], old_record['source_ns'] if old_record else 0)
            # doStart() has published before kLoc. Only a later DDS write can
            # acknowledge this LoadNaviMap, even when both rasters are identical.
            started_ns = time.time_ns()
            if not started_localization:
                binding.record(identity, started_ns)
        elif not started_localization and not reload_base:
            existing = self.robot.latest.get(GLOBAL_MAP, (None, 0))[0]
            if existing is not None and geometry_matches(existing, self.expected):
                return 0

        def load(request):
            request.map_path = self.expected['map_path']
            request.mode = request.LOAD_ALL

        reply = self.request('LoadNaviMap', '/navi/loadmap', load)
        if reply.rlt_code != 1:
            raise RuntimeError('原厂加载地图失败：'+reply.msg)
        if binding and previous_source:
            self.retire_corrections(previous_source)
        return started_ns

    def _wait_slam_mode(self, mode, since, await_binding):
        deadline = math.inf if await_binding else time.monotonic() + 12.
        while True:
            if self.robot.cancelled():
                raise InterruptedError('运行已取消')
            slam, received = self.robot.latest.get(SLAM, (None, 0))
            if slam is not None and received >= since:
                matched = slam.state_msg.startswith('kLoc:') if mode == 'kLoc' else slam.state_msg == mode
                if matched:
                    return
            if time.monotonic() >= deadline:
                raise RuntimeError(f'原厂未确认进入 {mode} 模式')
            self.robot.spin(.1)

    def load_selected(self, *, verify_previous=False, restart_untracked=False, await_binding=False,
                      reload_base=False):
        if self.expected is None:
            self.expected = resolve_factory_map(self.map_id)
        binding = getattr(self, 'binding', None)
        identity = self.identity
        if binding and 'native_files' not in identity:
            identity = {**identity, 'native_files': native_inventory(Path(self.expected['map_path']))[0]}
        switching = self.current_map() != self.map_id
        if self.robot.cancelled():
            raise InterruptedError('运行已取消')
        slam = self.robot.latest.get(SLAM, (None, 0))[0]
        if slam is None:
            self.robot.spin(.2)
            slam = self.robot.latest.get(SLAM, (None, 0))[0]
        tracking = slam is not None and slam.state_msg == 'kLoc:kTracking'
        can_restart = restart_untracked and not switching
        invalid_tracking = False
        if tracking and can_restart:
            try:
                self.localized_pose(compare_loc_pose=False)
            except UnindexableLocalizationPose:
                invalid_tracking = True
            except LocalizationUnavailable:
                pass
        localizing = slam is not None and slam.state_msg.startswith('kLoc:')
        if localizing and (switching or (can_restart and (not tracking or invalid_tracking))):
            stop_requested = time.monotonic()
            reply = self.request('MMStopLocalization', '/aimdk_5Fmsgs/srv/MMStopLocalization')
            if reply.rlt_code != 1:
                raise RuntimeError('原厂结束未完成定位失败：'+reply.msg)
            self._wait_slam_mode('kDefault', stop_requested, await_binding)
            localizing = False
        start_requested = time.monotonic()
        if switching:
            self.request('SwitchCurMap', '/aimdk_5Fmsgs/srv/SwitchCurMap',
                         lambda request: setattr(request, 'map_id', self.map_id))
        old_record = binding.read() if binding else None
        started_localization = switching or not localizing
        if started_localization:
            if binding:
                # Revoke the old generation during startup, including a rejected start.
                binding.record(identity, time.time_ns())
            reply = self.request('MMStartLocalization', '/aimdk_5Fmsgs/srv/MMStartLocalization',
                                 lambda request: setattr(request, 'map_id', self.map_id))
            if reply.rlt_code != 1:
                raise RuntimeError('原厂启动同图定位失败：'+reply.msg)
            self._wait_slam_mode('kLoc', start_requested, await_binding)
        started_ns = self._load_navigation_base(binding, identity, old_record,
                                                started_localization=started_localization, reload_base=reload_base)
        if started_ns:
            deadline = math.inf if await_binding else time.monotonic() + 12.
            while time.monotonic() < deadline:
                if self.robot.cancelled():
                    raise InterruptedError('运行已取消')
                sample = self.poll_base()
                if sample[1] > started_ns and self.matches_saved_base(sample[0]):
                    try:
                        current = self.current_map()
                    except (OSError, RuntimeError):
                        current = None
                    if current == self.map_id and self.poll_base() is sample:
                        binding.record(identity, started_ns, sample[1])
                        break
                self.robot.spin(.1)
            else:
                raise MapCostmapUnavailable('原厂加载已受理，尚未收到本次底图和地图 ID')

    def prepare(self, *, absolute_goal=False):
        self.expected = resolve_factory_map(self.map_id)
        selected = "native_files" in self.identity
        if selected:
            if native_inventory(Path(self.expected["map_path"]))[0] != self.identity["native_files"]:
                raise ValueError("原厂地图与示教所选版本的文件哈希不同")
            self.wait_for_navigation_data(lambda: self.native.wait_idle(require_odom=True))
            options = {"await_binding": True} if getattr(self, 'binding', None) else {}
            self.load_selected(verify_previous=True, restart_untracked=True, **options)
            if absolute_goal:
                self.wait_for_navigation_data(self.require_bound_base)
                return {'map_id': self.map_id, 'status': 'map_ready', 'version': self.identity['version'],
                        'costmap_radius': self.configure_radius(), 'motion_commands_sent': False}
        else:
            self.wait_for_navigation_data(self.native.wait_idle)
            self.load_selected()
        deadline=time.monotonic()+30
        error='等待本图定位'
        while time.monotonic()<deadline:
            if self.robot.cancelled():
                raise InterruptedError('运行已取消')
            self.robot.spin(.1)
            self.poll_base()
            grid=self.robot.latest.get(GLOBAL_MAP,(None,0))[0]
            if grid is None or not geometry_matches(grid,self.expected):
                error='原厂导航地图尚未切换到本次示教图';continue
            try:
                self.localized_pose()
            except RuntimeError as problem:
                error=str(problem);continue
            if self.current_map() == self.map_id:
                result = {'map_id': self.map_id, 'status': 'localized', 'motion_commands_sent': False}
                if selected:
                    result.update(version=self.identity['version'], costmap_radius=self.configure_radius())
                return result
        raise RuntimeError(error+'；本次地图已保存，重试时直接加载，不重建')

    def alignment(self):
        pose = self.wait_localized_pose()
        map_pose = [pose[key] for key in ("x", "y", "yaw")]
        odom_pose = [pose[key] for key in ("odom_x", "odom_y", "odom_yaw")]
        return {'map_id':self.map_id,'source':'factory_localization_and_same_stamp_odometry',
                'source_ns':pose["stamp_ns"],'map_pose':map_pose,'odom_pose':odom_pose,
                'map_from_odom':rigid_alignment(map_pose,odom_pose)}

    def goal_matches(self, state, goal):
        p=state.goal.pose
        return state.goal.header.frame_id=='map' and math.hypot(p.position.x-goal['x_m'],p.position.y-goal['y_m'])<.001 \
            and abs(angle(yaw_of(p.orientation)-goal['yaw_rad']))<.001

    def cancel_owned(self, goal, *, since=None, on_wait=None):
        states = self.native.state_type
        terminal = (states.NAVI_STATE_ARRIVED, states.NAVI_STATE_FAILED, states.NAVI_STATE_CANCELED)
        active = (states.NAVI_STATE_NAVIGATING, getattr(states, 'NAVI_STATE_PAUSED', -1))
        cancellation, receipt = None, {}
        last_wait = None

        def waiting(reason):
            nonlocal last_wait
            if on_wait and reason != last_wait:
                last_wait = reason
                on_wait(reason)

        while True:
            latest = self.native.latest
            if latest and (since is None or latest[1] >= since) and time.monotonic() - latest[1] <= 5.:
                state, received = latest
                owned = self.goal_matches(state, goal)
                if (owned and state.state in terminal or cancellation is not None and received >= cancellation
                        and state.state == states.NAVI_STATE_IDLE):
                    wait_options = {'timeout': None, 'on_wait': waiting} if on_wait else {}
                    _, stopped = self.robot.wait_until_still(factory_terminal=True, confirm_cancel=True, **wait_options)
                    return {**receipt, 'stop_confirmed': True, 'stopped_ns': stopped,
                            'factory_description': state.description}
                if not owned and state.state in active:
                    raise RuntimeError('原厂当前目标归属其他任务，本次停止未确认')
                if owned and cancellation is None:
                    request = self.native.task_type.Request()
                    request.action = request.ACTION_CANCEL
                    cancelled_at = time.monotonic()
                    try:
                        accepted, detail = self.native.request(request)
                    except FactoryNavigationNotReady as error:
                        waiting(str(error))
                    except (OSError, RuntimeError) as error:
                        cancellation = cancelled_at
                        receipt['cancel_response_error'] = str(error)
                    else:
                        cancellation = cancelled_at
                        receipt.update(cancel_accepted=accepted, cancel_receipt=detail)
            waiting('等待本次导航的原厂停止回执' if cancellation is not None else '等待核对本次导航目标归属')
            try:
                self.robot.spin(.05)
            except (OSError, RuntimeError) as error:
                waiting('等待原厂导航反馈恢复：' + str(error))
                time.sleep(.05)

    def target_pose(self, goal):
        target = self.native.pose_type()
        target.header.frame_id = 'map'
        target.header.stamp = self.robot.node.get_clock().now().to_msg()
        target.pose.position.x = float(goal['x_m'])
        target.pose.position.y = float(goal['y_m'])
        target.pose.orientation.z = math.sin(goal['yaw_rad']/2)
        target.pose.orientation.w = math.cos(goal['yaw_rad']/2)
        return target

    def read_costmap(self, scope, *, bound=False, after_ns=None):
        from nav2_msgs.srv import GetCostmap

        service = (bound_costmap_service(scope) if bound else
                   f'/{scope}_costmap/get_costmap')
        message = self.costmap_request(GetCostmap, service, GetCostmap.Request()).map
        return self.decode_costmap(message, service, bound=bound, after_ns=after_ns)

    def decode_costmap(self, message, service, *, bound, after_ns):
        info = message.metadata
        origin = planar_pose(info.origin.position, info.origin.orientation)
        stamp = stamp_ns(message)
        if message.header.frame_id != 'map' or origin is None or stamp <= 0:
            raise RuntimeError('原厂代价地图缺少有效的 map 坐标或时间戳 · ' + service)
        now = self.robot.node.get_clock().now().nanoseconds
        if not 0 <= now-stamp <= 1_000_000_000:
            raise RuntimeError('原厂代价地图快照过期 · ' + service)
        geom = Geometry(info.size_x, info.size_y, info.resolution, *origin)
        raw = np.asarray(message.data, dtype=np.uint8).reshape(geom.height, geom.width)
        if bound or after_ns is not None:
            updated = info.update_time.sec * 1_000_000_000 + info.update_time.nanosec
            if not 0 <= now-updated <= 1_000_000_000:
                raise MapCostmapUnavailable('原厂代价地图更新过期 · ' + service)
            if after_ns is not None:
                # The bound service stamps the reply when read, not when the grid was computed.
                if updated <= after_ns:
                    raise MapCostmapUnavailable('尚无本次操作之后的局部代价图')
                stamp = updated
        if bound:
            applied = info.map_load_time
            return (geom, raw), stamp, applied.sec * 1_000_000_000 + applied.nanosec
        return (geom, raw), stamp

    def matches_saved_base(self, grid):
        if grid is None or not geometry_matches(grid, self.expected):
            return False
        if getattr(self, '_navigation_base_cells', None) is None:
            root = Path(self.expected['map_path'])
            self._navigation_base_cells = read_factory_navigation_grid(root, include_cells=True)['cells']
        return np.array_equal(grid.data, self._navigation_base_cells)

    def require_bound_base(self):
        try:
            sample = self.poll_base()
            grid, source_ns = sample
            if self.current_map() != self.map_id:
                raise MapCostmapUnavailable('等待所选原厂地图 ID')
            if not self.matches_saved_base(grid):
                raise MapCostmapUnavailable('等待与所选存档逐格匹配的原厂底图')
            binding = getattr(self, 'binding', None)
            if (source_ns <= 0 or (binding and not binding.accepts(self.identity, self.expected, *sample))
                    or self.poll_base() is not sample):
                raise MapCostmapUnavailable('等待本次原厂地图加载和底图同期')
            return sample
        except (InterruptedError, MapCostmapUnavailable):
            raise
        except (OSError, RuntimeError, ValueError, KeyError) as error:
            raise MapCostmapUnavailable(str(error)) from error

    def read_navigation_costmaps(self, *, local=False):
        scopes = ('global', 'local') if local else ('global',)
        try:
            if 'native_files' in self.identity:
                sample = self.require_bound_base()
                snapshots = {}
                for scope in scopes:
                    raster, stamp, applied = self.read_costmap(scope, bound=True)
                    if applied != sample[1]:
                        raise MapCostmapUnavailable('等待原厂代价图应用本次底图 · ' + scope)
                    snapshots[scope] = raster, stamp
                if self.require_bound_base() is not sample:
                    raise MapCostmapUnavailable('读取期间原厂底图已改变')
                now = self.robot.node.get_clock().now().nanoseconds
                if any(not 0 <= now-stamp <= 1_000_000_000 for _, stamp in snapshots.values()):
                    raise MapCostmapUnavailable('原厂代价地图快照过期')
            else:
                snapshots = {scope: self.read_costmap(scope) for scope in scopes}
            if self.expected is not None:
                require_global_grid(snapshots['global'][0][0], self.expected)
            return snapshots
        except (InterruptedError, LocalizationUnavailable, MapCostmapUnavailable):
            raise
        except (OSError, RuntimeError, ValueError) as error:
            raise MapCostmapUnavailable(str(error)) from error

    def local_costmap_tracks_unknown(self):
        from rcl_interfaces.msg import ParameterType
        from rcl_interfaces.srv import GetParameters

        request = GetParameters.Request(names=['track_unknown_space'])
        response = self.costmap_request(GetParameters, COSTMAP_NODES[1] + '/get_parameters', request)
        return (len(response.values) == 1 and response.values[0].type == ParameterType.PARAMETER_BOOL
                and response.values[0].bool_value)

    def passage_details(self, points):
        if len(points) < 2 or all(point == points[0] for point in points[1:]):
            raise ValueError('通行核验需要示教的非零长度路段')
        radius = json.loads(RADIUS_CONFIG.read_bytes())['robot_radius_m']
        details = {'source': 'factory_local_costmap', 'map_id': self.map_id,
                   'footprint_radius_m': radius, 'path_map': points}
        if 'version' in self.identity:
            details['map_version'] = self.identity['version']
        return details

    @staticmethod
    def evaluate_passage(raster, stamp, details, tracks_unknown):
        details = details.copy()
        hit = path_footprint_collision(raster, details['path_map'], details['footprint_radius_m'], require_coverage=True)
        if hit is None:
            clear, reason = (True, 'clear') if tracks_unknown() else (None, 'unknown_space_not_tracked')
        else:
            segment, cell, cost = hit
            details.update(segment=segment, cell_xy=cell, cost=cost)
            if cell is None:
                clear, reason = None, 'outside_local_costmap'
            elif cost == 254:
                clear, reason = False, 'lethal_cell'
            else:
                clear, reason = None, 'unknown_cell'
        details['reason'] = reason
        return {'capture_ns': stamp, 'passage_clear': clear, 'details': details}

    def passage_evidence(self, points, after_ns):
        """Check the taught map segment against a new rolling grid, without dispatching motion."""
        details = {'source': 'factory_local_costmap', 'map_id': self.map_id}
        try:
            details = self.passage_details(points)
            bound = 'native_files' in self.identity
            if bound:
                sample = self.require_bound_base()
                raster, stamp, applied = self.read_costmap('local', bound=True, after_ns=after_ns)
                if applied != sample[1]:
                    raise MapCostmapUnavailable('局部代价图尚未应用所选底图')
            else:
                if self.current_map() != self.map_id:
                    raise MapCostmapUnavailable('当前原厂地图与示教地图不同')
                raster, stamp = self.read_costmap('local', after_ns=after_ns)
            evidence = self.evaluate_passage(raster, stamp, details, self.local_costmap_tracks_unknown)
            details = evidence['details']
            if (self.require_bound_base() is not sample if bound else self.current_map() != self.map_id):
                raise MapCostmapUnavailable('观测期间原厂地图已改变')
            now = self.robot.node.get_clock().now().nanoseconds
            if not 0 <= now - stamp <= 1_000_000_000:
                raise MapCostmapUnavailable('判定前局部代价图已过期')
        except InterruptedError:
            raise
        except (OSError, RuntimeError, ValueError, KeyError) as error:
            details.update(reason='costmap_unavailable', error=str(error))
            return {'capture_ns': None, 'passage_clear': None, 'details': details}
        return evidence

    @contextmanager
    def departure_passage_samples(self, points, after_ns):
        """Read actual ROS update instants after the pickup observation was verified."""
        from collections import deque
        from nav2_msgs.srv import GetCostmap

        if 'native_files' not in self.identity:
            raise MapCostmapUnavailable('返程净空需要能绑定本次底图和真实更新时刻的局部代价图')
        details = self.passage_details(points)
        base = self.require_bound_base()
        if not self.local_costmap_tracks_unknown():
            raise MapCostmapUnavailable('局部代价图未跟踪未知区域，无法核验返程净空')
        node = self.robot.node
        service = bound_costmap_service('local')
        client = node.create_client(GetCostmap, service)
        samples = deque()
        pending = None
        next_request = 0.
        latest_stamp = after_ns
        latest_error = {'reason': 'costmap_unavailable', 'error': '没有收到接袋时的局部代价图'}

        def poll(*, final=False):
            nonlocal pending, next_request, latest_stamp, latest_error
            if self.robot.cancelled():
                raise InterruptedError('运行已取消')
            if self.poll_base() is not base:
                raise MapCostmapUnavailable('观测期间原厂底图已改变')
            if pending is not None and pending.done():
                try:
                    message = pending.result().map
                    raster, stamp, applied = self.decode_costmap(message, service, bound=True, after_ns=after_ns)
                    if applied != base[1]:
                        samples.clear()
                        raise MapCostmapUnavailable('局部代价图尚未应用所选底图')
                    if stamp > latest_stamp:
                        samples.append(self.evaluate_passage(raster, stamp, details, lambda: True))
                        latest_stamp = stamp
                except (OSError, RuntimeError, ValueError) as error:
                    latest_error = {'reason': 'costmap_unavailable', 'error': str(error)}
                pending = None
            current_ns = node.get_clock().now().nanoseconds
            while samples and current_ns - samples[0]['capture_ns'] > 1_000_000_000:
                samples.popleft()
            if final:
                if samples and self.require_bound_base() is not base:
                    raise MapCostmapUnavailable('观测期间原厂地图已改变')
            elif pending is None and time.monotonic() >= next_request and client.service_is_ready():
                pending = client.call_async(GetCostmap.Request())
                next_request = time.monotonic() + .10
            return list(samples) or [{'capture_ns': None, 'details': {**details, **latest_error}}]

        try:
            yield poll
        finally:
            if pending is not None:
                pending.cancel()
            node.destroy_client(client)

    def wait_for_navigation_data(self, operation, on_wait=None):
        while not self.robot.cancelled():
            try:
                return operation()
            except (MapCostmapUnavailable, FactoryNavigationNotReady) as error:
                if on_wait:
                    try:
                        on_wait(str(error))
                    except (OSError, RuntimeError) as progress_error:
                        self.last_progress_error = str(progress_error)
                self.robot.spin(.3)
        raise InterruptedError('运行已取消')

    def read_stop_costmaps(self, *, include_snapshots=False):
        selected = self.poll_base()
        snapshots = self.read_navigation_costmaps(local=True)
        samples = snapshots if include_snapshots else {scope: stamp for scope, (_, stamp) in snapshots.items()}
        return self.stop_costmap_rasters(snapshots, selected), samples

    def stop_costmap_rasters(self, snapshots, selected):
        if 'native_files' in self.identity:
            if self.poll_base() is not selected:
                raise MapCostmapUnavailable('选择停靠点期间原厂底图已改变')
            grid = selected[0]
        else:
            grid = self.robot.latest.get(GLOBAL_MAP, (None, 0))[0]
        if grid is None or not geometry_matches(grid, self.expected):
            raise MapCostmapUnavailable('等待所选地图的原厂导航栅格')
        base = Geometry(self.expected['width'], self.expected['height'], self.expected['resolution'],
                        *self.expected['origin'])
        static = np.array(grid.data, dtype=np.int16).reshape(base.height, base.width)
        rasters = [(base, static)]
        for scope, ((geom, raw), _) in snapshots.items():
            if scope == 'global':
                static[(static == 100) & (raw < 253)] = 0
            raw = raw.astype(np.int16)
            costs = np.select((raw == 0, raw == 253, raw == 254, raw == 255),
                              (0, 99, 100, -1), default=1+97*(raw-1)//251).astype(np.int16)
            rasters.append((geom, costs))
        return rasters

    def verify_effective_goal(self, goal):
        raster, _ = self.read_navigation_costmaps()['global']
        require_free_goal(raster, self.expected, goal)

    def select_learned_stop(self, anchor, diagnostics, *, preflight_nominal=True, taught_area=None, choose_stop=None,
                            accept_footprint_path=False):
        settings = json.loads(RADIUS_CONFIG.read_bytes())
        radius, search = settings['robot_radius_m'], settings['taught_stop_search_radius_m']
        if not all(type(value) in (int, float) and math.isfinite(value) and value > 0 for value in (radius, search)):
            raise ValueError('停靠足迹半径和站位搜索范围必须是正的有限米制数值')
        if 'max_shift_m' in anchor.get('station_policy', {}):
            shift = anchor['station_policy']['max_shift_m']
            if type(shift) not in (int, float) or not math.isfinite(shift) or shift <= 0:
                raise ValueError('已学可调站位的最大偏移必须是正的有限米制数值')
            search = min(search, shift)
        snapshots = None
        if 'native_files' in getattr(self, 'identity', {}):
            rasters, snapshots = self.read_stop_costmaps(include_snapshots=True)
            stamps = {scope: stamp for scope, (_, stamp) in snapshots.items()}
        else:
            rasters, stamps = self.read_stop_costmaps()
        point = anchor['x_m'], anchor['y_m']
        diagnostics.update(snapshot_ns=stamps, footprint_radius_m=radius, search_radius_m=search,
                           anchor_static_cost=cell_cost(rasters[0], point), planner_rejections=[])
        required = anchor.get('required_passage') or anchor.get('exact_station')
        passage = anchor.get('role') == 'passage' and not required
        if (not preflight_nominal and not passage) or required:
            cost = stop_cost(*rasters, point, radius)
            if cost is None and required:
                diagnostics.update(eligible=0)
                raise LearnedStopOccupied('已学操作站位当前被占用' if anchor.get('exact_station')
                                           else '用户要求的必经点当前被占用')
            if cost is not None and not preflight_nominal and (snapshots is None or required):
                diagnostics.update(eligible=1, selected={**anchor, 'offset_m': 0, 'obstacle_cost': cost},
                                   planner='factory_navigation_task')
                return anchor
        if required:
            options = [{**anchor, 'offset_m': 0., 'obstacle_cost': cost}]
        else:
            options = stop_candidates(*rasters, anchor, footprint_m=radius, search_m=search,
                                      heading_tolerance_rad=HEADING_TOLERANCE_RAD, taught_area=taught_area)
        if passage:
            options = [{**option, 'passage_clearance_m': clearance}
                       for option, clearance in wider_passage_stops(rasters, options, radius)]
        diagnostics.update(eligible=len(options))
        if choose_stop is not None and len(options) > 1:
            previous = diagnostics.get('codex_preferred')
            preferred = next((option for option in options if previous and all(
                option[key] == previous[key] for key in ('x_m', 'y_m', 'yaw_rad'))), None)
            if preferred is None:
                # Give Codex a spread of legal poses. Keep all remaining options for path fallback.
                shortlist = []
                for option in options:
                    if all(math.hypot(option['x_m']-item['x_m'], option['y_m']-item['y_m']) >= radius / 2
                           for item in shortlist):
                        shortlist.append(option)
                        if len(shortlist) == 8:
                            break
                if len(shortlist) == 1:
                    shortlist.append(options[1])
                choices = {f'C{index:02d}': option for index, option in enumerate(shortlist, 1)}
                candidates = [{**option, 'candidate_id': key} for key, option in choices.items()]
                diagnostics['codex_candidates'] = candidates
                choice = choose_stop(candidates)
                preferred = choices[choice['candidate_id']]
                diagnostics.update(codex_choice=choice, codex_preferred=preferred)
            options = [preferred, *(option for option in options if option is not preferred)]
        fallback = None
        fallback_start = None

        def select(option, goal, *, footprint=False):
            planner = 'lumina_footprint_plan_factory_follow_path' if footprint else 'factory_navigation_task'
            diagnostics.update(selected=option, planner=planner)
            if passage:
                diagnostics['passage_clearance_m'] = option['passage_clearance_m']
            return {**goal, 'footprint_replan': True} if footprint else goal

        for option in options:
            goal = anchor if passage and option['offset_m'] == 0 else {
                **anchor, **{key: option[key] for key in ('x_m', 'y_m', 'yaw_rad')},
                'id': anchor['id'] + '-' + uuid4().hex[:8], 'anchor_id': anchor['id']}
            try:
                planner_options = {'snapshots': snapshots} if snapshots is not None else {}
                path = self.verify_factory_path(goal, exact_stop=not passage, **planner_options)
            except FactoryPathUnavailable as error:
                diagnostics['planner_rejections'].append({**option, 'error': str(error)})
                if required:
                    return select(option, goal, footprint=True)
                if fallback is None and snapshots is not None:
                    if fallback_start is None:
                        try:
                            pose = self.wait_localized_pose()
                        except LocalizationUnavailable as pose_error:
                            raise MapCostmapUnavailable(str(pose_error)) from pose_error
                        fallback_start = pose['x'], pose['y']
                    target = goal['x_m'], goal['y_m']
                    planning_options = {'local': snapshots['local'][0], 'cancelled': self.robot.cancelled}
                    if accept_footprint_path:
                        points, _ = plan_clearance_route(snapshots['global'][0], fallback_start, target, radius,
                                                         **planning_options)
                        if points:
                            return select(option, {**goal, 'anchor_id': anchor['id'], 'footprint_preflight_path': points},
                                          footprint=True)
                    elif plan_footprint_route(snapshots['global'][0], fallback_start, target, radius, **planning_options):
                        fallback = option, goal
                elif fallback is None and isinstance(error, FactoryPathClearanceUnavailable):
                    fallback = option, goal
                continue
            if path:
                goal = {**goal, 'anchor_id': anchor['id'], 'factory_preflight_path': path}
            return select(option, goal)
        if fallback is not None:
            option, goal = fallback
            return select(option, {**goal, 'anchor_id': anchor['id']}, footprint=True)
        error = '示教停靠点附近没有经当前障碍和原厂路径确认的可用站位'
        if anchor.get('role'):
            raise MapCostmapUnavailable(error)
        raise RuntimeError(error)

    def require_clear_learned_stop(self, goal):
        rasters, _ = self.read_stop_costmaps()
        self.verify_stop_clearance(goal, rasters, json.loads(RADIUS_CONFIG.read_bytes())['robot_radius_m'])

    @staticmethod
    def verify_stop_clearance(goal, rasters, radius):
        if stop_cost(*rasters, (goal['x_m'], goal['y_m']), radius) is None:
            raise LearnedStopOccupied('所选站位在发车前变为占用')

    def verify_factory_path(self, goal, *, exact_stop=False, snapshots=None):
        from nav2_msgs.action import ComputePathToPose
        from nav2_msgs.srv import IsPathValid
        from rclpy.action import ActionClient
        from .t1_visual_runtime import wait_for_future

        if snapshots is None:
            snapshots = self.read_navigation_costmaps(local='native_files' in self.identity)
        require_free_goal(snapshots['global'][0], self.expected, goal)
        planner = ActionClient(self.robot.node, ComputePathToPose, '/compute_path_to_pose')
        try:
            if not planner.wait_for_server(timeout_sec=5.):
                raise MapCostmapUnavailable('原厂全局路径规划未就绪，等待接续同一目标')
            if self.robot.cancelled():
                raise InterruptedError('运行已取消')
            request = ComputePathToPose.Goal()
            request.goal, request.use_start = self.target_pose(goal), False
            sent = planner.send_goal_async(request)
            wait_for_future(self.robot, sent, 5.)
            if not sent.done():
                raise MapCostmapUnavailable('原厂全局路径规划未返回受理状态')
            handle = sent.result()
            if handle is None:
                raise MapCostmapUnavailable('原厂全局路径规划暂未提供本次动作句柄')
            if not handle.accepted:
                raise FactoryPathUnavailable('原厂拒绝规划该目标')
            result = handle.get_result_async()
            wait_for_future(self.robot, result, 8.)
            if not result.done():
                wait_for_future(self.robot, handle.cancel_goal_async(), 2.)
                raise MapCostmapUnavailable('原厂全局路径规划未返回路径')
            reply = result.result()
            if reply is None:
                raise MapCostmapUnavailable('原厂全局路径规划暂未提供本次结果')
            path = reply.result.path
            if reply.status != self.native.goal_status.STATUS_SUCCEEDED or path.header.frame_id != 'map' or not path.poses:
                raise FactoryPathUnavailable('原厂未规划出通往该点的地图路径')
            end = path.poses[-1].pose.position
            tolerance = min(POSITION_TOLERANCE_M, math.sqrt(2)*self.expected['resolution']) if exact_stop else POSITION_TOLERANCE_M
            if not math.hypot(end.x-goal['x_m'], end.y-goal['y_m']) <= tolerance:
                raise FactoryPathUnavailable('原厂规划的终点超出目标位置容差')
            check = IsPathValid.Request()
            check.path = path
            try:
                validity = self.costmap_request(IsPathValid, '/is_path_valid', check)
            except InterruptedError:
                raise
            except (OSError, RuntimeError) as error:
                raise MapCostmapUnavailable(str(error)) from error
            if validity is None:
                raise MapCostmapUnavailable('原厂暂未提供本次路径校验结果')
            if not validity.is_valid:
                reason = '原厂路径校验未通过'
                blocked = next((i for i in validity.invalid_pose_indices if 0 <= i < len(path.poses)), None)
                if blocked is not None:
                    point = path.poses[blocked].pose.position
                    reason += f' · 阻挡位置 x={point.x:.2f} m, y={point.y:.2f} m'
                raise FactoryPathClearanceUnavailable(reason)
            points = [(p.pose.position.x, p.pose.position.y) for p in path.poses]
            self.verify_path_clearance(goal, points, checked_snapshots=snapshots)
            return points
        except (FactoryPathUnavailable, MapCostmapUnavailable, InterruptedError):
            raise
        except (OSError, RuntimeError) as error:
            raise MapCostmapUnavailable(str(error)) from error
        finally:
            planner.destroy()

    def verify_path_clearance(self, goal, points, *, fallback=False, learned_stop=False, radius=None, checked_snapshots=None):
        if radius is None:
            radius = json.loads(RADIUS_CONFIG.read_bytes())['robot_radius_m']
        selected = self.poll_base() if learned_stop else None
        snapshots = checked_snapshots
        if snapshots is None:
            snapshots = self.read_navigation_costmaps(local=(fallback or learned_stop or goal.get('follow_checked_path')
                                                             or 'native_files' in self.identity))
            if not fallback:
                require_free_goal(snapshots['global'][0], self.expected, goal)
        if learned_stop:
            self.verify_stop_clearance(goal, self.stop_costmap_rasters(snapshots, selected), radius)
        target = goal['x_m'], goal['y_m']
        if points[-1] != target:
            points = [*points, target]
        for scope, (raster, _) in snapshots.items():
            collision = path_footprint_collision(raster, points, radius, require_coverage=scope == 'global')
            if collision is not None:
                segment, cell, cost = collision
                reason = f'原厂路径的 {radius*100:g} cm 足迹净空不足 · 第 {segment} 段'
                if cell is None:
                    reason += ' · 超出全局代价图的覆盖范围'
                else:
                    reason += f' · 代价 {cost}，格中心 x={cell[0]:.2f} m, y={cell[1]:.2f} m'
                raise FactoryPathClearanceUnavailable(reason)
        return snapshots

    @staticmethod
    def report_navigation(feedback, callback, **changes):
        feedback.update(changes)
        if callback:
            try:
                callback(feedback.copy())
            except (OSError, RuntimeError) as error:
                feedback['progress_error'] = str(error)

    def reuse_footprint_preflight(self, goal, start, snapshots, radius):
        path = goal.get('footprint_preflight_path')
        if not path or tuple(path[-1]) != (goal['x_m'], goal['y_m']):
            return None
        grid = snapshots['global'][0][0]
        if math.dist(start, path[0]) > grid.resolution:
            return None
        points = [start, *map(tuple, path[1:])]
        try:
            self.verify_path_clearance(goal, points, fallback=True, radius=radius, checked_snapshots=snapshots)
        except FactoryPathClearanceUnavailable:
            return None
        return points

    def navigate_with_footprint(self, goal, observation_origin=None, *, validate_pose=None,
                                before_dispatch=None, on_feedback=None, learned_stop=False, prepared=None,
                                reference_path=None):
        radius = prepared[3] if prepared else json.loads(RADIUS_CONFIG.read_bytes())['robot_radius_m']
        target = goal['x_m'], goal['y_m']
        feedback = {'tool': 'navigate_to_stop', 'map_id': self.map_id, 'waypoint_id': goal['id'],
                    'goal_map': {key: goal[key] for key in ('x_m', 'y_m', 'yaw_rad')}, 'verified': False,
                    'source': 'lumina_footprint_plan_factory_follow_path', 'footprint_radius_m': radius}
        previous = None
        last_aborted_state = None
        check_preflight = prepared is None and bool(goal.get('footprint_preflight_path'))

        def report(phase, **fields):
            self.report_navigation(feedback, on_feedback, navigation_phase=phase, **fields)

        def check_pose(pose):
            if validate_pose:
                validate_pose(pose)

        def on_follow_state(phase):
            detail = getattr(self.native, 'last_follow_detail', {})
            report(phase, controller_result=detail.copy())

        def settle():
            report('settling', controller_result=self.native.last_follow_detail, path_wait=None)
            wait_options = {'on_wait': lambda reason: report('waiting_for_stop_feedback', path_wait=reason)} if on_feedback else {}
            _, stopped = self.robot.wait_until_still(factory_terminal=True, confirm_cancel=True, timeout=None, **wait_options)
            feedback.update(controller_result=self.native.last_follow_detail, stopped_ns=stopped,
                            stop_confirmed=True, path_wait=None)
            return stopped

        def wait_for_path(reason):
            if feedback.get('navigation_phase') != 'waiting_for_clear_path' or feedback.get('path_wait') != reason:
                report('waiting_for_clear_path', path_wait=reason)
            self.robot.spin(.3)

        def planning_state(snapshots, start):
            (grid, raw), _ = snapshots['global']
            (local_grid, local_raw), _ = snapshots['local']
            start_key = tuple(round(v*4) for v in grid.pixel(*start))
            return start_key, ((grid, raw.copy()), (local_grid, np.where(local_raw >= 253, local_raw, 0)))

        def same_state(current, prior):
            return (prior is not None and current[0] == prior[0]
                    and all(grid == old_grid and np.array_equal(raw, old_raw)
                            for (grid, raw), (old_grid, old_raw) in zip(current[1], prior[1])))

        while not self.robot.cancelled():
            use_prepared = prepared is not None
            if use_prepared:
                pose, snapshots, points, _, clearance = prepared
                prepared = None
            else:
                try:
                    pose = self.wait_localized_pose()
                except LocalizationUnavailable as error:
                    wait_for_path(str(error))
                    continue
                check_pose(pose)
                try:
                    snapshots = self.read_navigation_costmaps(local=True)
                except MapCostmapUnavailable as error:
                    wait_for_path(str(error))
                    continue
            start = pose['x'], pose['y']
            raster, stamp = snapshots['global']
            state = planning_state(snapshots, start)
            if same_state(state, previous):
                wait_for_path(feedback.get('path_wait') or '等待原厂代价图变化后重算同一目标')
                continue
            previous = state
            if feedback.get('navigation_phase') != 'waiting_for_clear_path':
                report('planning_with_footprint', costmap_ns=stamp, path_wait=None)
            reused_preflight = False
            if check_preflight:
                points = self.reuse_footprint_preflight(goal, start, snapshots, radius)
                reused_preflight = bool(points)
                clearance = radius
                check_preflight = reused_preflight
            if not (use_prepared or reused_preflight):
                points, clearance = plan_clearance_route(raster, start, target, radius,
                    local=snapshots['local'][0], reference_path=reference_path, cancelled=self.robot.cancelled)
            if not points:
                if (learned_stop and goal.get('station_policy', {}).get('mode') == 'adaptive'
                        and any(path_footprint_collision(current, [target], radius, require_coverage=scope == 'global')
                                for scope, (current, _) in snapshots.items())):
                    raise LearnedStopOccupied('本次可调站位被占用，停稳后按原站位范围重新选点')
                reason = self.endpoint_obstruction(snapshots, start, target, radius)
                wait_for_path(reason or f'当前栅格没有可通行的 {radius*100:g} cm 足迹路线，等待代价图变化')
                continue
            try:
                self.native.wait_idle(require_odom=True)
            except FactoryNavigationNotReady as error:
                previous = None
                wait_for_path(str(error))
                continue
            if not self.native.controller.wait_for_server(timeout_sec=2.):
                previous = None
                wait_for_path('原厂路径跟踪暂未就绪，等待后重算同一目标')
                continue
            if before_dispatch and not use_prepared:
                before_dispatch()
            current_start = start
            if not use_prepared or validate_pose:
                try:
                    pose = self.wait_localized_pose()
                except LocalizationUnavailable as error:
                    previous = None
                    wait_for_path(str(error))
                    continue
                check_pose(pose)
                current_start = pose['x'], pose['y']
                if current_start != start:
                    points = [current_start, *points[1:]] if len(points) > 1 else [current_start, target]
            try:
                at_dispatch = self.verify_path_clearance(goal, points, fallback=True, learned_stop=learned_stop,
                                                         radius=radius)
            except MapCostmapUnavailable as error:
                previous = None
                wait_for_path(str(error))
                continue
            except FactoryPathClearanceUnavailable as error:
                wait_for_path(str(error))
                continue
            request = self.native.path_request(self.target_pose(goal), points, goal['yaw_rad'])
            if self.robot.cancelled():
                break
            check_preflight = False
            previous = planning_state(at_dispatch, current_start)
            for field in ('stopped_ns', 'controller_result', 'factory_state'):
                feedback.pop(field, None)
            route_selection = 'clearance_route'
            if use_prepared:
                route_selection = 'wider_footprint_clearance'
            elif reused_preflight:
                route_selection = 'reused_checked_footprint_path'
            report('submitting', costmap_ns=at_dispatch['global'][1], path_xy_m=points, stop_confirmed=False,
                   path_wait=None, route_selection=route_selection,
                   planning_clearance_m=round(clearance, 4),
                   planning_costmap_ns={scope: sample[1] for scope, sample in snapshots.items()})
            try:
                status = self.native.follow(request, on_state=on_follow_state)
            except InterruptedError:
                settle()
                report('settling', factory_state='cancelled')
                return feedback
            stopped = settle()
            if status == self.native.goal_status.STATUS_CANCELED:
                report('settling', factory_state='cancelled')
                return feedback
            if status == self.native.goal_status.STATUS_SUCCEEDED:
                report('settling', factory_state='arrived')
                return self.confirm_arrival(goal, feedback, stopped, observation_origin, validate_pose)
            aborted = status == self.native.goal_status.STATUS_ABORTED
            if not aborted or self.robot.cancelled() or self.native.last_follow_detail.get('cancel_requested'):
                detail = '原厂控制器中止本次路径' if aborted else '原厂控制器未执行备用路径'
                report('settling', factory_state='failed', factory_description=detail)
                return feedback
            if goal.get('follow_checked_path'):
                if same_state(previous, last_aborted_state):
                    wait_for_path('同一位置与代价图下跟踪再次中止，已停稳，等待通行条件变化')
                    continue
                last_aborted_state = previous
            previous = None
            wait_for_path('原厂控制器已停稳，核对当前位置和代价图后重算')
        report('settling', factory_state='cancelled')
        return feedback

    @staticmethod
    def endpoint_obstruction(snapshots, start, target, radius):
        for name, point in (('当前位置', start), ('原目标', target)):
            for scope, (raster, _) in snapshots.items():
                hit = path_footprint_collision(raster, [point], radius, require_coverage=scope == 'global')
                if hit is None:
                    continue
                _, cell, cost = hit
                detail = (f'扫到代价 {cost} 的格 ({cell[0]:.2f}, {cell[1]:.2f}) m'
                          if cell is not None else '超出全局代价图')
                return f'{name}的 {radius*100:g} cm 足迹{detail}，等待代价图变化'
        return None

    def navigate(self, goal, observation_origin=None, *, validate_pose=None, before_dispatch=None,
                 on_feedback=None, preflight_path=None, learned_stop=False, reference_path=None):
        options = dict(validate_pose=validate_pose, before_dispatch=before_dispatch,
                       on_feedback=on_feedback, learned_stop=learned_stop)
        if reference_path:
            options['reference_path'] = reference_path
        if goal.get('footprint_replan'):
            return self.navigate_with_footprint(goal, observation_origin, **options)
        try:
            preflight_path = preflight_path or goal.get('factory_preflight_path')
            if preflight_path is None and ('native_files' in self.identity or goal.get('follow_checked_path')):
                exact_stop = bool(goal.get('required_passage') or goal.get('exact_station'))
                preflight_path = self.wait_for_navigation_data(lambda: self.verify_factory_path(goal, exact_stop=exact_stop),
                    lambda reason: self.report_navigation({}, on_feedback, navigation_phase='waiting_for_clear_path',
                                                          path_wait=reason))
            feedback = self.navigate_factory(goal, observation_origin, preflight_path=preflight_path, **options)
        except FactoryPathUnavailable:
            return self.navigate_with_footprint(goal, observation_origin, **options)
        if 'native_files' in self.identity and feedback.get('factory_state') == 'failed' and feedback.get('stop_confirmed'):
            if learned_stop and goal.get('role') and not self.robot.cancelled():
                self.report_navigation(feedback, on_feedback, navigation_phase='replanning_after_settled_abort',
                                       path_wait='原厂本段已停稳，按当前代价图接续同一目标')
                return self.navigate_with_footprint(goal, observation_origin, **options)
            try:
                self.wait_for_navigation_data(lambda: self.verify_factory_path(goal))
            except FactoryPathUnavailable:
                return self.navigate_with_footprint(goal, observation_origin, **options)
        return feedback

    def navigate_factory(self, goal, observation_origin=None, *, validate_pose=None, before_dispatch=None,
                         on_feedback=None, preflight_path=None, learned_stop=False, reference_path=None):
        if self.robot.cancelled():raise InterruptedError('运行已取消')
        bound = 'native_files' in self.identity
        if not bound and self.current_map() != self.map_id:
            raise LocalizationUnavailable('原厂当前地图已改变，未下发旧图目标')
        radius = json.loads(RADIUS_CONFIG.read_bytes())['robot_radius_m'] if preflight_path is not None else None

        def dispatch_checks():
            # The fresh clearance/goal read below checks binding before and after reading.
            if before_dispatch:
                before_dispatch()
            pose = None
            if validate_pose:
                pose = self.wait_localized_pose()
                validate_pose(pose)
            if preflight_path is not None:
                if pose is None:
                    # ComputePathToPose used its own current position (use_start=False).
                    pose = dict(zip(('x', 'y'), preflight_path[0]))
                snapshots = self.verify_path_clearance(goal, preflight_path, learned_stop=learned_stop, radius=radius)
                return pose, snapshots
            elif learned_stop:
                self.require_clear_learned_stop(goal)
            elif bound:
                self.verify_effective_goal(goal)

        def on_wait(reason):
            self.report_navigation({}, on_feedback, navigation_phase='waiting_for_clear_path', path_wait=reason)

        dispatch = self.wait_for_navigation_data(dispatch_checks, on_wait)
        clearance = None
        if dispatch and 'local' in dispatch[1]:
            pose, snapshots = dispatch
            target = goal['x_m'], goal['y_m']
            points, clearance = plan_clearance_route(
                snapshots['global'][0], (pose['x'], pose['y']), target, radius,
                local=snapshots['local'][0], factory_path=preflight_path,
                return_factory_path=goal.get('follow_checked_path', False),
                reference_path=reference_path, cancelled=self.robot.cancelled)
            if points or clearance is None:
                return self.navigate_with_footprint(goal, observation_origin, validate_pose=validate_pose,
                                                    before_dispatch=before_dispatch, on_feedback=on_feedback,
                                                    learned_stop=learned_stop,
                                                    prepared=(pose, snapshots, points, radius, clearance),
                                                    reference_path=reference_path)
        request=self.native.task_type.Request();request.action=request.ACTION_START
        request.goal=self.target_pose(goal);request.description='Lumina waypoint '+goal['id']
        feedback={'tool':'navigate_to_stop','map_id':self.map_id,'waypoint_id':goal['id'],
            'goal_map':{k:goal[k] for k in ('x_m','y_m','yaw_rad')},'verified':False,
            'source':'factory_global_navigation','navigation_receipt':None}
        if clearance is not None:
            feedback.update(planning_clearance_m=round(clearance, 4),
                            planning_costmap_ns={scope: sample[1] for scope, sample in snapshots.items()})
        while True:
            if self.robot.cancelled():
                raise InterruptedError('运行已取消')
            if bound and learned_stop:
                try:
                    self.native.wait_idle(require_odom=True)
                except FactoryNavigationNotReady as error:
                    on_wait(str(error))
                    self.wait_for_navigation_data(dispatch_checks, on_wait)
                    continue
            started = time.monotonic()
            self.robot.motion_frames += 1
            try:
                accepted, detail = self.native.request(request)
            except FactoryNavigationNotReady as error:
                self.robot.motion_frames -= 1
                on_wait(str(error))
                self.robot.spin(.3)
                self.wait_for_navigation_data(dispatch_checks, on_wait)
                continue
            except (OSError, RuntimeError) as error:
                self.report_navigation(feedback, on_feedback, navigation_phase='waiting_for_factory_start_receipt',
                    start_response_error=str(error), path_wait='等待本次地图目标的原厂状态')
            else:
                if not accepted:
                    raise RuntimeError('原厂拒绝本次地图目标：'+detail)
                feedback['navigation_receipt'] = detail
            break
        states=self.native.state_type
        seen_owned=False
        try:
            self.report_navigation(feedback, on_feedback)
            while True:
                if self.robot.cancelled():
                    raise InterruptedError('运行已取消')
                try:
                    self.robot.spin(.08)
                except (OSError, RuntimeError) as error:
                    reason = '原厂导航反馈暂不可用：' + str(error)
                    if feedback.get('path_wait') != reason:
                        self.report_navigation(feedback, on_feedback, navigation_phase='waiting_for_factory_navigation',
                                               path_wait=reason)
                    time.sleep(.08)
                    continue
                latest=self.native.latest
                last_received = latest[1] if latest else started
                if time.monotonic() - max(started, last_received) > 5.:
                    reason = '等待本次地图目标的原厂导航反馈'
                    if feedback.get('path_wait') != reason:
                        self.report_navigation(feedback, on_feedback, navigation_phase='waiting_for_factory_navigation',
                                               path_wait=reason)
                    continue
                if not latest or last_received < started:
                    continue
                state=latest[0]
                if not self.goal_matches(state,goal):
                    if state.state in (states.NAVI_STATE_NAVIGATING, getattr(states, 'NAVI_STATE_PAUSED', -1)):
                        # Another task now owns the global controller. Do not
                        # cancel that task through the unscoped cancel service.
                        return {**feedback,'factory_state':'replaced','factory_description':state.description}
                    if seen_owned and state.state in (states.NAVI_STATE_IDLE,states.NAVI_STATE_CANCELED,states.NAVI_STATE_FAILED):
                        feedback.update(factory_state='cancelled',factory_description=state.description)
                        break
                    continue
                seen_owned=True
                if feedback['navigation_receipt'] is None or feedback.get('path_wait'):
                    self.report_navigation(feedback, on_feedback, navigation_phase='executing', path_wait=None,
                        navigation_receipt=feedback['navigation_receipt'] or 'recovered_from_owned_factory_state')
                if state.state == states.NAVI_STATE_IDLE:
                    feedback.update(factory_state='cancelled', factory_description=state.description)
                    break
                if state.state in (states.NAVI_STATE_ARRIVED,states.NAVI_STATE_FAILED,states.NAVI_STATE_CANCELED):
                    feedback.update(factory_state={states.NAVI_STATE_ARRIVED:'arrived',
                        states.NAVI_STATE_FAILED:'failed',states.NAVI_STATE_CANCELED:'cancelled'}[state.state],
                        factory_description=state.description)
                    break
        except BaseException as error:
            stopped = self.cancel_owned(goal, since=started, on_wait=(lambda reason: self.report_navigation(
                feedback, on_feedback, navigation_phase='waiting_for_factory_cancel', path_wait=reason)) if on_feedback and bound else None)
            self.report_navigation(feedback, on_feedback, **stopped, navigation_phase='settling', path_wait=None)
            if isinstance(error, InterruptedError) and observation_origin is None:
                return {**feedback, 'factory_state':'cancelled'}
            raise
        self.report_navigation(feedback, on_feedback, navigation_phase='settling', path_wait=None)
        wait_options = {}
        if bound and on_feedback:
            wait_options.update(timeout=None, on_wait=lambda reason: self.report_navigation(
                feedback, on_feedback, navigation_phase='waiting_for_stop_feedback', path_wait=reason))
        _,stopped=self.robot.wait_until_still(factory_terminal=observation_origin is not None, confirm_cancel=True,
                                            **wait_options)
        feedback.update(stopped_ns=stopped, stop_confirmed=True, navigation_phase='settling', path_wait=None)
        self.report_navigation(feedback, on_feedback)
        return self.confirm_arrival(goal, feedback, stopped, observation_origin, validate_pose)

    def confirm_arrival(self, goal, feedback, stopped, observation_origin, validate_pose):
        if feedback['factory_state'] != 'arrived':
            return feedback
        if observation_origin is not None:
            self.native.record_actual_pose(feedback,observation_origin)
        else:
            if self.current_map() != self.map_id:
                raise LocalizationUnavailable('原厂地图已切换，无法确认本次到达位姿')
            feedback['pose_error'] = '未收到停稳后的同图位姿'
            while True:
                try:
                    pose = self.localized_pose()
                except LocalizationUnavailable as error:
                    feedback['pose_error'] = str(error)
                else:
                    if pose['stamp_ns'] >= stopped:
                        if self.current_map() != self.map_id:
                            raise LocalizationUnavailable('测量到达位姿期间原厂地图已切换', feedback=feedback)
                        if validate_pose:
                            validate_pose(pose)
                        feedback.update(arrival_pose_map={'x_m':pose['x'], 'y_m':pose['y'], 'yaw_rad':pose['yaw']},
                                        arrival_stamp_ns=pose['stamp_ns'],
                                        position_error_m=math.hypot(pose['x']-goal['x_m'], pose['y']-goal['y_m']),
                                        heading_error_rad=angle(pose['yaw']-goal['yaw_rad']))
                        del feedback['pose_error']
                        break
                if self.robot.cancelled():
                    feedback['factory_state'] = 'cancelled'
                    break
                self.robot.spin(.05)
        feedback['verified']=(feedback['factory_state']=='arrived'
                              and feedback.get('position_error_m', math.inf) <= POSITION_TOLERANCE_M
                              and abs(feedback.get('heading_error_rad', math.inf)) <= HEADING_TOLERANCE_RAD)
        return feedback
