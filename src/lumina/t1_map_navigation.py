"""Use the factory saved-map loader, localization and global navigation service."""
import json
import math
import time
from pathlib import Path
from uuid import uuid4

import numpy as np

from .t1_factory_map import MAP_ID
from .t1_mapped_route import angle, rigid_alignment
from .t1_map_workspace import Geometry, heading
from .t1_map_stop_selection import stop_candidates, stop_cost
from .t1_native_navigation import yaw_of, stamp_ns

LOCALIZATION = '/loc_pose'
SLAM = '/slam_state'
GLOBAL_MAP = '/grid_map_origin'
POSITION_TOLERANCE_M = .35
HEADING_TOLERANCE_RAD = .25
COSTMAP_NODES = ("/global_costmap/global_costmap", "/local_costmap/local_costmap")
RADIUS_CONFIG = Path(__file__).resolve().parents[2] / "configs/t1_map_navigation.json"


class LocalizationUnavailable(RuntimeError):
    """The factory map and localization samples are unavailable or inconsistent."""


class FactoryPathUnavailable(RuntimeError):
    """The planner replied, but this candidate did not yield an acceptable path."""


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


def saved_pose_sample(expected, grid, slam, located, tf, now):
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
        age = now - stamp
        if age < 0:
            raise RuntimeError(f"原厂地图到机身的 TF 时间超前 {-age/1e6:.0f} ms")
        if age > 1_000_000_000:
            raise RuntimeError(f"原厂地图到机身的 TF 已过期 · {age/1e6:.0f} ms")
        odom = tf.lookup_transform("odom", "base_link", Time(nanoseconds=stamp)).transform
    except TransformException as error:
        raise RuntimeError("等待同一时刻的原厂地图和里程计 TF") from error
    p = planar_pose(transform.transform.translation, transform.transform.rotation)
    o = planar_pose(odom.translation, odom.rotation)
    if p is None or o is None:
        raise RuntimeError("原厂 TF 位姿无效")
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


def require_free_goal(grid, expected, goal):
    if grid is None or not geometry_matches(grid, expected):
        raise RuntimeError("等待所选地图的原厂导航栅格")
    g = Geometry(expected["width"], expected["height"], expected["resolution"], *expected["origin"])
    x, y = (math.floor(v) for v in g.pixel(goal["x_m"], goal["y_m"]))
    if not (0 <= x < g.width and 0 <= y < g.height):
        raise ValueError("目标超出原厂导航栅格范围")
    if len(grid.data) != g.width * g.height or grid.data[y*g.width+x] != 0:
        raise ValueError("目标必须落在原厂导航栅格的已知空地")


def read_factory_navigation_grid(root):
    import yaml
    from PIL import Image

    grid = yaml.safe_load((root/"grid_map_origin.yaml").read_text(encoding="utf-8"))
    raster = root / grid["image"]
    if not raster.resolve().is_relative_to(root.resolve()):
        raise ValueError("导航栅格路径不在原厂地图目录内")
    with Image.open(raster) as image:
        width, height = image.size
    return {"width": width, "height": height, "resolution": float(grid["resolution"]), "origin": grid["origin"]}


def resolve_factory_map(map_id):
    if not isinstance(map_id, str) or not MAP_ID.fullmatch(map_id):
        raise ValueError("地图 ID 无效")
    root = Path("/robot/data/keyinfo/MapManagerModule") / map_id
    metadata = json.loads((root/"metadata.json").read_bytes())
    if metadata["map_id"] != map_id or Path(metadata["map_path"]).resolve() != root.resolve():
        raise ValueError("厂家地图目录与所选地图 ID 不一致")
    return {"map_id": map_id, "map_path": str(root), **read_factory_navigation_grid(root)}


class MapNavigation:
    def __init__(self, native, identity):
        from rclpy.qos import qos_profile_sensor_data, QoSProfile, DurabilityPolicy, ReliabilityPolicy
        self.native, self.robot, self.identity = native, native.robot, identity
        self.map_id = identity['map_id']
        self.clients = {}
        self.expected = None
        self.robot.subscribe(LOCALIZATION, 'nav_msgs/msg/Odometry', qos_profile_sensor_data)
        self.robot.subscribe(SLAM, 'aimdk_msgs/msg/SlamState', qos_profile_sensor_data)
        self.robot.subscribe(GLOBAL_MAP, 'nav_msgs/msg/OccupancyGrid', QoSProfile(depth=1,
            reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL))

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

    def localized_pose(self):
        grid = self.robot.latest.get(GLOBAL_MAP, (None, 0))[0]
        slam, received = self.robot.latest.get(SLAM, (None, 0))
        located = self.robot.latest.get(LOCALIZATION, (None, 0))[0]
        try:
            return saved_pose_sample(self.expected, grid, (slam.state_msg, received) if slam else None,
                                     located, self.native.tf, self.robot.node.get_clock().now().nanoseconds)[0]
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
        from .t1_visual_runtime import wait_for_future

        client = self.robot.node.create_client(service_type, service)
        try:
            if not client.wait_for_service(timeout_sec=5.):
                raise RuntimeError("原厂代价地图服务未就绪 · " + service)
            future = client.call_async(request)
            wait_for_future(self.robot, future, 5.)
            response = future.result() if future.done() else None
            if response is None:
                raise RuntimeError("原厂代价地图服务未返回 · " + service)
            return response
        finally:
            self.robot.node.destroy_client(client)

    def verify_radius_footprints(self, radius):
        from geometry_msgs.msg import PolygonStamped
        from rclpy.qos import qos_profile_sensor_data

        samples = {}

        def receive(node, message):
            points = message.polygon.points
            if message.header.frame_id != "map" or len(points) < 3:
                return
            x = sum(p.x for p in points) / len(points)
            y = sum(p.y for p in points) / len(points)
            radii = [math.hypot(p.x-x, p.y-y) for p in points]
            if all(math.isfinite(r) and abs(r - radius) <= .001 for r in radii):
                samples[node] = {"min_vertex_radius_m": min(radii), "max_vertex_radius_m": max(radii)}

        subscriptions = [
            self.robot.node.create_subscription(PolygonStamped, node.rsplit("/", 1)[0]+"/published_footprint",
                                                lambda msg, target=node: receive(target, msg), qos_profile_sensor_data)
            for node in COSTMAP_NODES
        ]
        try:
            deadline = time.monotonic() + 5.
            while len(samples) < len(COSTMAP_NODES) and time.monotonic() < deadline:
                if self.robot.cancelled():
                    raise InterruptedError("运行已取消")
                self.robot.spin(.1)
            if len(samples) != len(COSTMAP_NODES):
                raise RuntimeError("未收到两张原厂代价地图更新后的足迹")
            return samples
        finally:
            for subscription in subscriptions:
                self.robot.node.destroy_subscription(subscription)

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

        def read(node):
            names = (*fields, "footprint")
            response = self.costmap_request(GetParameters, node + "/get_parameters",
                                            GetParameters.Request(names=list(names)))
            values = dict(zip(names, response.values, strict=True))
            if (any(values[key].type != double_type for key in fields)
                    or values["footprint"].type != ParameterType.PARAMETER_STRING
                    or values["footprint"].string_value.strip() not in ("", "[]")):
                raise RuntimeError("原厂代价地图未使用可核验的圆形足迹 · " + node)
            return {key: values[key].double_value for key in fields}

        def write(node, values):
            parameters = [Parameter(name=key, value=ParameterValue(type=double_type, double_value=float(value)))
                          for key, value in values.items()]
            response = self.costmap_request(SetParametersAtomically, node + "/set_parameters_atomically",
                                            SetParametersAtomically.Request(parameters=parameters))
            if not response.result.successful:
                raise RuntimeError("原厂代价地图拒绝修改 · " + node + " · " + response.result.reason)

        before = {node: read(node) for node in COSTMAP_NODES}
        expected = {node: {**values, "robot_radius": radius, "footprint_padding": padding}
                    for node, values in before.items()}
        changes = {node: {key: value for key, value in values.items() if value != before[node][key]}
                   for node, values in expected.items()}
        if not any(changes.values()):
            return {"before": before, "after": before, "changed": False,
                    "published_footprints": self.verify_radius_footprints(radius)}

        self.require_stopped_for_radius()
        attempted = []
        try:
            for node, values in changes.items():
                if values:
                    attempted.append(node)
                    write(node, values)
            after = {node: read(node) for node in COSTMAP_NODES}
            if after != expected:
                raise RuntimeError("两张原厂代价地图的导航半径读回不一致")
            footprints = self.verify_radius_footprints(radius)
        except Exception as error:
            rollback_errors = []
            for node in reversed(attempted):
                try:
                    write(node, {key: before[node][key] for key in changes[node]})
                    if read(node) != before[node]:
                        raise RuntimeError("恢复后参数读回不一致")
                except Exception as rollback:
                    rollback_errors.append(str(rollback))
            if rollback_errors:
                raise RuntimeError(f"{error} · 恢复参数失败 · {' / '.join(rollback_errors)}") from error
            raise
        return {"before": before, "after": after, "changed": True, "published_footprints": footprints}

    def load_selected(self, *, verify_previous=False, restart_untracked=False):
        if self.expected is None:
            self.expected = resolve_factory_map(self.map_id)
        existing = self.robot.latest.get(GLOBAL_MAP, (None,0))[0]
        previous = self.current_map() if verify_previous else None
        if existing is None or not geometry_matches(existing,self.expected) or (
                previous if verify_previous else self.current_map()) != self.map_id:
            def load(request):
                request.map_path=self.expected['map_path'];request.mode=request.LOAD_ALL
            reply=self.request('LoadNaviMap','/navi/loadmap',load)
            if reply.rlt_code != 1:
                raise RuntimeError('原厂加载地图失败：'+reply.msg)
        self.robot.spin(.2)
        slam = self.robot.latest.get(SLAM,(None,0))[0]
        if (restart_untracked and previous == self.map_id and slam is not None
                and slam.state_msg.startswith('kLoc:') and slam.state_msg != 'kLoc:kTracking'):
            reply = self.request('MMStopLocalization', '/aimdk_5Fmsgs/srv/MMStopLocalization')
            if reply.rlt_code != 1:
                raise RuntimeError('原厂结束未完成定位失败：'+reply.msg)
            deadline = time.monotonic() + 12.
            while time.monotonic() < deadline:
                self.robot.spin(.1)
                slam = self.robot.latest.get(SLAM, (None, 0))[0]
                if slam is not None and slam.state_msg == 'kDefault':
                    break
            else:
                raise RuntimeError('原厂未确认结束上一次定位')
        if ((verify_previous and previous != self.map_id) or self.current_map() != self.map_id
                or slam is None or not slam.state_msg.startswith('kLoc:')):
            reply=self.request('MMStartLocalization','/aimdk_5Fmsgs/srv/MMStartLocalization',
                               lambda request:setattr(request,'map_id',self.map_id))
            if reply.rlt_code != 1:
                raise RuntimeError('原厂启动同图定位失败：'+reply.msg)

    def prepare(self):
        self.expected = resolve_factory_map(self.map_id)
        selected = "native_files" in self.identity
        if selected:
            from .t1_map_workspace import native_inventory
            if native_inventory(Path(self.expected["map_path"]))[0] != self.identity["native_files"]:
                raise ValueError("原厂地图与示教所选版本的文件哈希不同")
            self.native.wait_idle(require_odom=True)
            self.load_selected(verify_previous=True, restart_untracked=True)
        else:
            self.native.wait_idle()
            self.load_selected()
        deadline=time.monotonic()+30
        error='等待本图定位'
        while time.monotonic()<deadline:
            if self.robot.cancelled():
                raise InterruptedError('运行已取消')
            self.robot.spin(.1)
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

    def cancel_owned(self, goal, *, since=None):
        deadline=time.monotonic()+3
        states=self.native.state_type
        while time.monotonic()<deadline:
            latest=self.native.latest
            if latest and (since is None or latest[1] >= since):
                state = latest[0]
                if self.goal_matches(state, goal):
                    if state.state in (states.NAVI_STATE_ARRIVED, states.NAVI_STATE_FAILED,
                                       states.NAVI_STATE_CANCELED):
                        _, stopped = self.robot.wait_until_still(factory_terminal=True, confirm_cancel=True)
                        return {'stop_confirmed': True, 'stopped_ns': stopped, 'factory_description': state.description}
                    break
                if state.state in (states.NAVI_STATE_NAVIGATING, getattr(states, 'NAVI_STATE_PAUSED', -1)):
                    raise RuntimeError('原厂当前目标归属其他任务，本次停止未确认')
            self.robot.spin(.05)
        else:
            raise RuntimeError('未确认本次地图目标归属，无法确认已停止；未取消其他目标')
        request=self.native.task_type.Request();request.action=request.ACTION_CANCEL
        cancelled_at=time.monotonic()
        accepted,detail=self.native.request(request)
        if not accepted:raise RuntimeError('原厂未确认取消本次地图目标：'+detail)
        deadline=time.monotonic()+5
        while time.monotonic()<deadline:
            self.robot.spin(.05)
            state,received=self.native.latest
            if received>=cancelled_at and (state.state==states.NAVI_STATE_IDLE or
                    self.goal_matches(state,goal) and state.state in (states.NAVI_STATE_CANCELED,
                    states.NAVI_STATE_ARRIVED,states.NAVI_STATE_FAILED)):
                _, stopped = self.robot.wait_until_still(factory_terminal=True,confirm_cancel=True)
                return {'stop_confirmed': True, 'stopped_ns': stopped, 'cancel_receipt': detail,
                        'factory_description': state.description}
        raise RuntimeError('原厂已接收取消，但本次导航停止尚未确认')

    def target_pose(self, goal):
        target = self.native.pose_type()
        target.header.frame_id = 'map'
        target.header.stamp = self.robot.node.get_clock().now().to_msg()
        target.pose.position.x = float(goal['x_m'])
        target.pose.position.y = float(goal['y_m'])
        target.pose.orientation.z = math.sin(goal['yaw_rad']/2)
        target.pose.orientation.w = math.cos(goal['yaw_rad']/2)
        return target

    def read_stop_costmaps(self):
        from nav2_msgs.srv import GetCostmap

        grid = self.robot.latest.get(GLOBAL_MAP, (None, 0))[0]
        if grid is None or not geometry_matches(grid, self.expected):
            raise RuntimeError('等待所选地图的原厂导航栅格')
        base = Geometry(self.expected['width'], self.expected['height'], self.expected['resolution'],
                        *self.expected['origin'])
        rasters = [(base, np.asarray(grid.data, dtype=np.int16).reshape(base.height, base.width))]
        stamps = {}
        for scope in ('global', 'local'):
            service = f'/{scope}_costmap/get_costmap'
            message = self.costmap_request(GetCostmap, service, GetCostmap.Request()).map
            info = message.metadata
            origin = planar_pose(info.origin.position, info.origin.orientation)
            stamp = stamp_ns(message)
            if message.header.frame_id != 'map' or origin is None or stamp <= 0:
                raise RuntimeError('原厂代价地图缺少有效的 map 坐标或时间戳 · ' + service)
            now = self.robot.node.get_clock().now().nanoseconds
            if not 0 <= now-stamp <= 1_000_000_000:
                raise RuntimeError('原厂代价地图快照过期 · ' + service)
            geom = Geometry(info.size_x, info.size_y, info.resolution, *origin)
            raw = np.asarray(message.data, dtype=np.int16).reshape(geom.height, geom.width)
            costs = np.select((raw == 0, raw == 253, raw == 254, raw == 255),
                              (0, 99, 100, -1), default=1+97*(raw-1)//251).astype(np.int16)
            rasters.append((geom, costs))
            stamps[scope] = stamp
        return rasters, stamps

    def select_learned_stop(self, anchor, diagnostics, *, preflight_nominal=True):
        settings = json.loads(RADIUS_CONFIG.read_bytes())
        radius, search = settings['robot_radius_m'], settings['taught_stop_search_radius_m']
        if not all(type(value) in (int, float) and math.isfinite(value) and value > 0 for value in (radius, search)):
            raise ValueError('停靠足迹半径和站位搜索范围必须是正的有限米制数值')
        rasters, stamps = self.read_stop_costmaps()
        diagnostics.update(snapshot_ns=stamps, footprint_radius_m=radius, search_radius_m=search,
                           planner_rejections=[])
        if not preflight_nominal:
            point = anchor['x_m'], anchor['y_m']
            cost = stop_cost(*rasters, point, radius)
            if cost is not None:
                diagnostics.update(eligible=1, selected={**anchor, 'offset_m': 0, 'obstacle_cost': cost},
                                   planner='factory_navigation_task')
                return anchor
            if anchor.get('required_passage'):
                diagnostics.update(eligible=0)
                raise LearnedStopOccupied('用户要求的必经点当前被占用')
        options = stop_candidates(*rasters, anchor, footprint_m=radius, search_m=search,
                                  heading_tolerance_rad=HEADING_TOLERANCE_RAD)
        diagnostics.update(eligible=len(options))
        for option in options:
            goal = {**anchor, **{key: option[key] for key in ('x_m', 'y_m', 'yaw_rad')},
                    'id': anchor['id'] + '-' + uuid4().hex[:8], 'anchor_id': anchor['id']}
            try:
                self.verify_factory_path(goal, exact_stop=True)
            except FactoryPathUnavailable as error:
                diagnostics['planner_rejections'].append({**option, 'error': str(error)})
                continue
            diagnostics['selected'] = option
            return goal
        raise RuntimeError('示教停靠点附近没有经当前障碍和原厂路径确认的可用站位')

    def require_clear_learned_stop(self, goal):
        rasters, _ = self.read_stop_costmaps()
        point = goal['x_m'], goal['y_m']
        radius = json.loads(RADIUS_CONFIG.read_bytes())['robot_radius_m']
        if stop_cost(*rasters, point, radius) is None:
            raise LearnedStopOccupied('所选站位在发车前变为占用')

    def verify_factory_path(self, goal, *, exact_stop=False):
        from nav2_msgs.action import ComputePathToPose
        from rclpy.action import ActionClient
        from .t1_visual_runtime import wait_for_future

        grid = self.robot.latest.get(GLOBAL_MAP, (None, 0))[0]
        require_free_goal(grid, self.expected, goal)
        planner = ActionClient(self.robot.node, ComputePathToPose, '/compute_path_to_pose')
        try:
            if not planner.wait_for_server(timeout_sec=5.):
                raise RuntimeError('原厂全局路径规划未就绪')
            if self.robot.cancelled():
                raise InterruptedError('运行已取消')
            request = ComputePathToPose.Goal()
            request.goal, request.use_start = self.target_pose(goal), False
            sent = planner.send_goal_async(request)
            wait_for_future(self.robot, sent, 5.)
            if not sent.done():
                raise RuntimeError('原厂全局路径规划未返回受理状态')
            handle = sent.result()
            if not handle.accepted:
                raise FactoryPathUnavailable('原厂拒绝规划该目标')
            result = handle.get_result_async()
            wait_for_future(self.robot, result, 8.)
            if not result.done():
                wait_for_future(self.robot, handle.cancel_goal_async(), 2.)
                raise RuntimeError('原厂全局路径规划未返回路径')
            reply = result.result()
            path = reply.result.path
            if reply.status != self.native.goal_status.STATUS_SUCCEEDED or path.header.frame_id != 'map' or not path.poses:
                raise FactoryPathUnavailable('原厂未规划出通往该点的地图路径')
            end = path.poses[-1].pose.position
            tolerance = min(POSITION_TOLERANCE_M, math.sqrt(2)*self.expected['resolution']) if exact_stop else POSITION_TOLERANCE_M
            if not math.hypot(end.x-goal['x_m'], end.y-goal['y_m']) <= tolerance:
                raise FactoryPathUnavailable('原厂规划的终点超出目标位置容差')
        finally:
            planner.destroy()

    def navigate(self, goal, observation_origin=None, *, validate_pose=None, before_dispatch=None, on_feedback=None):
        if self.robot.cancelled():raise InterruptedError('运行已取消')
        if self.current_map()!=self.map_id:raise LocalizationUnavailable('原厂当前地图已改变，未下发旧图目标')
        pose = self.wait_localized_pose()
        if validate_pose:
            validate_pose(pose)
        if before_dispatch:
            before_dispatch()
        request=self.native.task_type.Request();request.action=request.ACTION_START
        request.goal=self.target_pose(goal);request.description='Lumina waypoint '+goal['id']
        if self.robot.cancelled():raise InterruptedError('运行已取消')
        started=time.monotonic()
        self.robot.motion_frames+=1
        try:
            accepted,detail=self.native.request(request)
        except BaseException:
            self.cancel_owned(goal, since=started)
            raise
        if not accepted:raise RuntimeError('原厂拒绝本次地图目标：'+detail)
        feedback={'tool':'navigate_to_stop','map_id':self.map_id,'waypoint_id':goal['id'],
            'goal_map':{k:goal[k] for k in ('x_m','y_m','yaw_rad')},'verified':False,
            'source':'factory_global_navigation','navigation_receipt':detail}
        states=self.native.state_type
        seen_owned=False
        try:
            if on_feedback:
                on_feedback(feedback)
            while True:
                if self.robot.cancelled():
                    raise InterruptedError('运行已取消')
                self.robot.spin(.08)
                pose = self.localized_pose()
                if validate_pose:
                    validate_pose(pose)
                latest=self.native.latest
                if time.monotonic()-started>5 and (not latest or time.monotonic()-latest[1]>5):
                    raise RuntimeError('原厂地图导航反馈已中断')
                if not latest or latest[1]<started:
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
                    if not seen_owned and time.monotonic()-started > 5:
                        raise RuntimeError('原厂已受理，但未反馈本次地图目标')
                    continue
                seen_owned=True
                if state.state == states.NAVI_STATE_IDLE:
                    feedback.update(factory_state='cancelled', factory_description=state.description)
                    break
                if state.state in (states.NAVI_STATE_ARRIVED,states.NAVI_STATE_FAILED,states.NAVI_STATE_CANCELED):
                    feedback.update(factory_state={states.NAVI_STATE_ARRIVED:'arrived',
                        states.NAVI_STATE_FAILED:'failed',states.NAVI_STATE_CANCELED:'cancelled'}[state.state],
                        factory_description=state.description)
                    break
        except BaseException as error:
            fault = {"localization_fault": str(error)} if isinstance(error, LocalizationUnavailable) else {}
            try:
                if fault and on_feedback:
                    on_feedback({**feedback, **fault})
            finally:
                stopped = self.cancel_owned(goal, since=started)
            if isinstance(error, InterruptedError) and observation_origin is None:
                return {**feedback, **stopped, 'factory_state':'cancelled'}
            if on_feedback:
                on_feedback({**feedback, **stopped, **fault})
            raise
        if on_feedback:
            on_feedback(feedback)
        _,stopped=self.robot.wait_until_still(factory_terminal=observation_origin is not None, confirm_cancel=True)
        feedback.update(stopped_ns=stopped, stop_confirmed=True)
        if on_feedback:
            on_feedback(feedback)
        if observation_origin is not None:
            self.native.record_actual_pose(feedback,observation_origin)
        else:
            if self.current_map() != self.map_id:
                raise LocalizationUnavailable('原厂地图已切换，无法确认本次到达位姿')
            deadline = time.monotonic() + 2.
            feedback['pose_error'] = '未收到停稳后的同图位姿'
            while time.monotonic() < deadline:
                self.robot.spin(.05)
                try:
                    pose = self.localized_pose()
                except LocalizationUnavailable as error:
                    feedback.update(pose_error=str(error), localization_fault=str(error))
                    continue
                if pose['stamp_ns'] >= stopped:
                    if validate_pose:
                        validate_pose(pose)
                    feedback.update(arrival_pose_map={'x_m':pose['x'], 'y_m':pose['y'], 'yaw_rad':pose['yaw']},
                                    arrival_stamp_ns=pose['stamp_ns'],
                                    position_error_m=math.hypot(pose['x']-goal['x_m'], pose['y']-goal['y_m']),
                                    heading_error_rad=angle(pose['yaw']-goal['yaw_rad']))
                    del feedback['pose_error']
                    feedback.pop("localization_fault", None)
                    break
        feedback['verified']=(feedback['factory_state']=='arrived'
                              and feedback.get('position_error_m', math.inf) <= POSITION_TOLERANCE_M
                              and abs(feedback.get('heading_error_rad', math.inf)) <= HEADING_TOLERANCE_RAD)
        return feedback
