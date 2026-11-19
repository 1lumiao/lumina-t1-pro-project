"""T1 visual navigation through the factory MC and odometry feedback."""
import json
import itertools
import math
import time
import threading
from uuid import uuid4
from zipfile import ZipFile

import numpy as np

from .board_agent import _read_member, _save_observation, decide_step
from .t1_stage_execution import StageExecution
from .t1_rgbd import decode_image, decode_xyz, project_optical_depth
from .t1_factory_tools import BMS, LIMITS, FactoryTools
from .t1_motion_modes import GAITS, WBC, CUSTOM_UPPER
from .t1_native_navigation import FactoryNavigation, observation_navigation_context
from .t1_navigation_options import NavigationHistory
from .t1_execution_evidence import ExecutionEvidence, parking_result
from .t1_teaching_capture import JOINT, cancellation_file
from .teaching_session import write_json


IMAGE = "/percep/stereo/right"
CLOUD = "/percep/cloud"
STATE = "/aima/mc/common/state"
VELOCITY = "/aima/mc/locomotion/velocity"
READ_ONLY_SERVICES = frozenset(("GetMcAction", "ObstacleCheck"))
OBSTACLE_CHECK_HEIGHT_M = 1.35


def wait_for_future(robot, future, timeout):
    if getattr(robot, '_feedback_thread', None) is not None:
        deadline = time.monotonic() + timeout
        while not future.done() and time.monotonic() < deadline:
            time.sleep(.005)
    else:
        import rclpy
        rclpy.spin_until_future_complete(robot.node, future, timeout_sec=timeout)


class ObstacleCheckError(RuntimeError):
    def __init__(self, detail):
        self.detail = detail
        super().__init__("原厂障碍检查未确认通行")


def stamp_ns(message):
    stamp = message.header.stamp
    return stamp.sec * 1_000_000_000 + stamp.nanosec


def decode_pair(image, cloud, profile):
    from rosidl_runtime_py.convert import message_to_ordereddict

    if (image.header.frame_id != profile["frame"] or cloud.header.frame_id != image.header.frame_id
            or [image.width, image.height] != profile["image_wh"]):
        raise ValueError("实机相机帧或分辨率与归档原厂参数不符")
    image_meta = {key: getattr(image, key) for key in ("height", "width", "step", "encoding")}
    cloud_meta = {key: getattr(cloud, key) for key in ("height", "width", "row_step", "point_step", "is_bigendian")}
    cloud_meta["fields"] = [message_to_ordereddict(field) for field in cloud.fields]
    rgb = decode_image(bytes(image.data), image_meta, profile.get("channel_order"))
    xyz = decode_xyz(bytes(cloud.data), cloud_meta)
    depth = project_optical_depth(xyz, np.asarray(profile["intrinsics"]), image.height, image.width)
    return rgb, depth


class Robot:
    def __init__(self, node, profile, execute, cancelled=lambda: False):
        from rclpy.qos import qos_profile_sensor_data
        from rosidl_runtime_py.utilities import get_message, get_service

        self.node, self.profile, self.execute, self.cancelled = node, profile, execute, cancelled
        self.message, self.service = get_message, get_service
        self.latest, self.clients = {}, {}
        self.joint_frame = None
        self.warmed_clients = set()
        self.source = "lumina_" + uuid4().hex[:12]
        self.sequence = self.motion_frames = 0
        self.publisher = None
        self._feedback_thread = None
        self.feedback_error = None
        self.rgbd_subscribed = False
        self.subscribe(STATE, "aimdk_msgs/msg/McCommonState", qos_profile_sensor_data)
        self.subscribe("/odom", "nav_msgs/msg/Odometry", qos_profile_sensor_data)
        if execute:
            self.subscribe(BMS, "aimdk_msgs/msg/Bms", qos_profile_sensor_data, optional=True)
            self.subscribe(JOINT, "aimdk_msgs/msg/JointStateArray", qos_profile_sensor_data, optional=True)
            self.velocity = get_message("aimdk_msgs/msg/McLocomotionVelocity")
            self.publisher = node.create_publisher(self.velocity, VELOCITY, 10)
            # Discover the control service while the first observation and
            # model decision are being prepared.
            self.client("SetMcInputSource")

    def subscribe(self, topic, kind, qos, *, optional=False):
        def receive(message):
            received = time.monotonic_ns()
            self.latest[topic] = (message, received / 1e9)
            if topic == JOINT:
                self.joint_frame = message, time.time_ns(), received
        try:
            self.node.create_subscription(self.message(kind), topic, receive, qos)
        except (ImportError, ValueError):
            if not optional:
                raise

    def spin(self, duration):
        if self._feedback_thread is not None:
            time.sleep(max(0., duration))
            return
        import rclpy
        until = time.monotonic() + duration
        while time.monotonic() < until:
            rclpy.spin_once(self.node, timeout_sec=min(0.02, max(0, until - time.monotonic())))

    def start_background_feedback(self):
        if self._feedback_thread is not None:
            return
        from rclpy.executors import SingleThreadedExecutor
        self._feedback_stop = threading.Event()
        if self.node.executor is not None:
            self.node.executor.remove_node(self.node)
        self._feedback_executor = SingleThreadedExecutor(context=self.node.context)
        self._feedback_executor.add_node(self.node)

        def receive():
            try:
                while not self._feedback_stop.is_set():
                    self._feedback_executor.spin_once(timeout_sec=.01)
            except Exception as error:
                self.feedback_error = type(error).__name__ + ': ' + str(error)

        self._feedback_thread = threading.Thread(target=receive, name='lumina-feedback', daemon=True)
        self._feedback_thread.start()

    def close_background_feedback(self):
        if self._feedback_thread is not None:
            self._feedback_stop.set()
            self._feedback_executor.wake()
            self._feedback_thread.join(timeout=2)
            if self._feedback_thread.is_alive():
                raise RuntimeError('原厂反馈线程未退出')
            self._feedback_executor.remove_node(self.node)
            self._feedback_executor.shutdown()
            self._feedback_thread = None

    def fresh(self, topic, limit=0.5):
        message, received = self.latest.get(topic, (None, 0))
        if message is None or time.monotonic() - received > limit:
            raise RuntimeError(f"原厂反馈过期或缺失：{topic}")
        return message

    def observe(self, path, *, after_ns=0):
        if not self.rgbd_subscribed:
            from rclpy.qos import qos_profile_sensor_data

            self.subscribe(IMAGE, "sensor_msgs/msg/Image", qos_profile_sensor_data)
            self.subscribe(CLOUD, "sensor_msgs/msg/PointCloud2", qos_profile_sensor_data)
            self.rgbd_subscribed = True
        until = time.monotonic() + 10
        while time.monotonic() < until:
            if self.cancelled():
                raise InterruptedError("运行已取消")
            self.spin(0.08)
            try:
                image, cloud = self.fresh(IMAGE), self.fresh(CLOUD)
            except RuntimeError:
                continue
            stamp = stamp_ns(image)
            age = self.node.get_clock().now().nanoseconds - stamp
            if stamp != stamp_ns(cloud) or stamp <= after_ns or not 0 <= age <= 1_000_000_000:
                continue
            rgb, depth = decode_pair(image, cloud, self.profile)
            np.savez_compressed(path, rgb=rgb, depth_m=depth, capture_ns=stamp,
                                intrinsics=np.asarray(self.profile['intrinsics']),
                                optical_frame=self.profile['frame'])
            return rgb
        raise RuntimeError("等待原厂同帧 RGB-D 超时")

    def client(self, name):
        if name not in self.clients:
            kind = self.service("aimdk_msgs/srv/" + name)
            self.clients[name] = (kind, self.node.create_client(kind, "/aimdk_5Fmsgs/srv/" + name))
        return self.clients[name]

    def call(self, name, request=None):
        import rclpy

        kind, client = self.client(name)
        if request is None:
            return kind.Request()
        if not client.wait_for_service(timeout_sec=2.0):
            raise RuntimeError(f"原厂服务未就绪：{name}")
        if name not in self.warmed_clients:
            # The SDK notes that wait_for_service can succeed before the
            # request/response path is ready on a newly matched client.
            self.spin(.20)
            self.warmed_clients.add(name)
        header = getattr(request, "request", getattr(request, "header", None))
        stamp_header = getattr(header, "header", header)
        attempts = 2 if name in READ_ONLY_SERVICES else 1
        for _ in range(attempts):
            if hasattr(stamp_header, "stamp"):
                stamp_header.stamp = self.node.get_clock().now().to_msg()
            future = client.call_async(request)
            wait_for_future(self, future, 1.5)
            if future.done():
                response = future.result()
                if response is not None:
                    return response
            else:
                client.remove_pending_request(future)
        raise RuntimeError(f"原厂服务响应未确认：{name}（尝试 {attempts} 次）")

    def input_source(self, enable):
        request = self.call("SetMcInputSource")
        request.action.value = request.action.INPUTACTION_ADD if enable else request.action.INPUTACTION_DELETE
        request.input_source.name = self.source
        if enable:
            request.input_source.priority = 35
            request.input_source.timeout = 1000
        response = self.call("SetMcInputSource", request)
        if response.response.header.code != 0:
            raise RuntimeError("原厂输入源注册或释放失败")

    def state(self):
        state = self.fresh(STATE, 0.35)
        if (state.is_fallen
                or (state.action_info.action_desc not in GAITS.get(state.form_state.current_form, ())
                    and not (state.form_state.current_form == 2 and state.action_info.action_desc == CUSTOM_UPPER))
                or state.action_info.status.value != 100):
            raise RuntimeError(f"当前原厂模式 {state.action_info.action_desc} 不满足行走条件")
        return state

    def odom_stamp_ns(self):
        return stamp_ns(self.fresh("/odom"))

    def odometry_pose(self):
        odom = self.fresh("/odom")
        age = self.node.get_clock().now().nanoseconds - stamp_ns(odom)
        if odom.header.frame_id != "odom" or odom.child_frame_id != "base_link" or not 0 <= age <= 500_000_000:
            raise RuntimeError("原厂里程计时间或坐标系不匹配")
        return odom.pose.pose

    def pose(self):
        pose = self.odometry_pose()
        p, q = pose.position, pose.orientation
        result = p.x, p.y, math.atan2(2 * (q.w*q.z + q.x*q.y), 1 - 2 * (q.y*q.y + q.z*q.z))
        if not all(map(math.isfinite, result)):
            raise RuntimeError("原厂里程计无效")
        return result

    def publish(self, forward, angular, *, lateral=0.0, level=0.0):
        message = self.velocity()
        message.header.stamp = self.node.get_clock().now().to_msg()
        message.header.sequence = self.sequence
        self.sequence += 1
        message.source = self.source
        try:
            message.forward_velocity, message.angular_velocity = float(forward), float(angular)
            message.lateral_velocity, message.level = float(lateral), float(level)
        except AssertionError as error:
            raise ValueError(f"原厂速度消息字段赋值失败：{error}") from error
        self.publisher.publish(message)
        if forward or angular or lateral or level:
            self.motion_frames += 1

    def obstacle_request(self, direction, form, distance):
        request = self.call("ObstacleCheck")
        request.range, request.height, request.form, request.direction = distance, OBSTACLE_CHECK_HEIGHT_M, form, direction
        request.header.header.stamp = self.node.get_clock().now().to_msg()
        return request

    @staticmethod
    def confirm_obstacle_reply(direction, response, *, distance):
        detail = {"direction": direction, "range_m": distance, "height_m": OBSTACLE_CHECK_HEIGHT_M}
        if response is None:
            raise ObstacleCheckError({**detail, "reply_received": False})
        code = response.header.header.code
        if code != 0 or response.has_obstacle:
            detail.update(reply_received=True, code=code, has_obstacle=response.has_obstacle)
            for name in ("obstacle_direction", "obstacle_confidence", "obstacle_type"):
                if hasattr(response, name):
                    detail[name] = getattr(response, name)
            raise ObstacleCheckError(detail)

    def check_obstacles(self, directions, form, *, distance=.75):
        for direction in directions:
            try:
                response = self.call("ObstacleCheck", self.obstacle_request(direction, form, distance))
            except RuntimeError as error:
                raise ObstacleCheckError({"direction": direction, "range_m": distance,
                                          "height_m": OBSTACLE_CHECK_HEIGHT_M,
                                          "reply_received": False, "error": str(error)}) from error
            self.confirm_obstacle_reply(direction, response, distance=distance)

    def motion_start_pose(self):
        # The synchronous model request leaves ROS subscription callbacks pending.
        deadline = time.monotonic() + 2
        while True:
            if self.cancelled():
                raise InterruptedError("运行已取消")
            self.spin(.04)
            try:
                self.fresh(STATE, .35)
                return self.pose()
            except RuntimeError as error:
                if time.monotonic() >= deadline:
                    raise RuntimeError(f"发速度前未等到有效的原厂运动反馈：{error}") from error

    def wait_until_still(self, *, factory_terminal=False, confirm_cancel=False):
        released = time.monotonic()
        reference = None
        while time.monotonic() - released < 10:
            if self.cancelled() and not confirm_cancel:
                raise InterruptedError("运行已取消")
            self.spin(.02)
            try:
                state = self.fresh(STATE, .35)
                pose = self.pose()
            except RuntimeError:
                reference = None
                continue
            if state.is_fallen:
                raise RuntimeError("原厂反馈倒地，无法确认停车")
            odom_received = self.latest["/odom"][1]
            if state.is_moving or min(self.latest[STATE][1], odom_received) <= released:
                reference = None
                continue
            if factory_terminal:
                return pose, self.node.get_clock().now().nanoseconds
            if reference is not None:
                prior, since = reference
                translation = math.hypot(pose[0] - prior[0], pose[1] - prior[1])
                delta = pose[2] - prior[2]
                rotation = abs(math.atan2(math.sin(delta), math.cos(delta)))
                if translation < .015 and rotation < .015:
                    if odom_received - since >= .25:
                        return pose, self.node.get_clock().now().nanoseconds
                    continue
            reference = pose, odom_received
        raise RuntimeError("等待原厂反馈确认机身停稳超时")

    def move_base(self, forward_m_s, lateral_m_s, yaw_rad_s, duration_s=None, *,
                  distance_m=None, angle_rad=None, reobserve_after_s=None):
        forward, lateral, angular = forward_m_s, lateral_m_s, yaw_rad_s
        before = self.motion_start_pose()
        last_pose, traveled, turned = before, 0.0, 0.0
        last_progress, progress_distance, progress_yaw = None, 0.0, 0.0
        linear_speed = math.hypot(forward, lateral)
        review_first = reobserve_after_s is not None and (duration_s is None or reobserve_after_s < duration_s)
        command_duration = reobserve_after_s if review_first else duration_s
        goal_reached = False

        def update_progress(current):
            nonlocal last_pose, traveled, turned
            dx, dy = current[0] - last_pose[0], current[1] - last_pose[1]
            heading = last_pose[2]
            distance = ((dx * math.cos(heading) + dy * math.sin(heading)) * forward
                        + (-dx * math.sin(heading) + dy * math.cos(heading)) * lateral) / linear_speed if linear_speed else 0
            delta = math.atan2(math.sin(current[2] - heading), math.cos(current[2] - heading))
            rotation = math.copysign(1, angular) * delta if angular else 0
            traveled, turned = max(0.0, traveled + distance), max(0.0, turned + rotation)
            last_pose = current

        def reached():
            nonlocal last_progress, progress_distance, progress_yaw, goal_reached
            update_progress(self.pose())
            if last_progress is None or traveled - progress_distance > .001 or turned - progress_yaw > .001:
                last_progress = time.monotonic()
                progress_distance, progress_yaw = traveled, turned
            if time.monotonic() - last_progress > 2:
                raise RuntimeError(f"已下发速度，未收到沿指令方向更新的里程计反馈（累计 {traveled:.3f} m、{turned:.3f} rad）")
            goal_reached = (distance_m is not None and traveled >= distance_m
                            or angle_rad is not None and turned >= angle_rad)
            return goal_reached

        self.drive_segment(command_duration, forward, lateral, angular, reached=reached)
        after, stopped_ns = self.wait_until_still()
        update_progress(after)
        dx, dy = after[0] - before[0], after[1] - before[1]
        forward_distance = dx * math.cos(before[2]) + dy * math.sin(before[2])
        lateral_distance = -dx * math.sin(before[2]) + dy * math.cos(before[2])
        yaw = math.atan2(math.sin(after[2] - before[2]), math.cos(after[2] - before[2]))
        if angular and linear_speed:
            linear_moved, rotated = traveled >= .015, turned >= .015
        else:
            linear_moved = not linear_speed or (forward * forward_distance + lateral * lateral_distance) / linear_speed >= .015
            rotated = not angular or turned >= .015 or yaw * math.copysign(1, angular) >= .015
        if not linear_moved or not rotated:
            raise RuntimeError("未得到预期方向的原厂运动反馈")
        goal_reached = goal_reached or not review_first
        return {"verified": goal_reached, "progress_verified": True, "stopped_ns": stopped_ns,
                "stop_reason": "motion_goal" if goal_reached else "reobserve",
                "distance_m": math.hypot(dx, dy), "forward_distance_m": forward_distance,
                "lateral_distance_m": lateral_distance, "yaw_delta_rad": yaw,
                "along_command_distance_m": traveled, "along_command_yaw_rad": turned}

    def body_level(self, level, duration_s):
        before = self.odometry_pose().position.z
        active = self.drive_segment(duration_s, level=level, clearance_directions=(1, 2, 4, 8, 16))
        self.spin(.25)
        after = self.odometry_pose().position.z
        if not all(map(math.isfinite, (before, active, after))) or max(abs(active - before), abs(after - before)) < .008:
            raise RuntimeError("原厂高度输入已下发，但里程计未确认机身高度变化")
        return {"verified": True, "level_input": level, "active_z_change_m": active - before,
                "after_z_change_m": after - before, "feedback": "里程计 z 变化，未标定 level 与实际高度的对应"}

    def drive_segment(self, duration, forward=0.0, lateral=0.0, angular=0.0, level=0.0,
                      *, reached=None, clearance_directions=()):
        if not self.execute:
            raise RuntimeError("当前动作未启用")
        state = self.state()
        mode = state.action_info.action_desc
        if level and mode != WBC:
            raise RuntimeError("原厂高度输入要求稳定双足 WBC")
        if not self.publisher.get_subscription_count():
            raise RuntimeError("原厂速度订阅未就绪")
        if state.is_moving:
            raise RuntimeError("机身尚未停止")
        obstacle_client = None
        clearance = .75
        if clearance_directions:
            self.check_obstacles(clearance_directions, state.form_state.current_form, distance=clearance)
            _, obstacle_client = self.client("ObstacleCheck")
        if self.cancelled():
            raise InterruptedError("运行已取消")
        pending = {}
        try:
            self.input_source(True)
            current = self.state()
            if current.is_moving or current.action_info.action_desc != mode:
                raise RuntimeError("机身移动或模式发生变化，暂停该动作")
            next_check = time.monotonic() + .2
            stop = None if duration is None else time.monotonic() + duration
            while stop is None or time.monotonic() < stop:
                if self.cancelled():
                    raise InterruptedError("运行已取消")
                if self.state().action_info.action_desc != mode:
                    raise RuntimeError("当前步态在执行期间发生变化")
                now = time.monotonic()
                for direction, (future, sent) in list(pending.items()):
                    if future.done():
                        del pending[direction]
                        self.confirm_obstacle_reply(direction, future.result(), distance=clearance)
                    elif now - sent > .5:
                        self.confirm_obstacle_reply(direction, None, distance=clearance)
                if obstacle_client is not None and not pending and now >= next_check:
                    for direction in clearance_directions:
                        request = self.obstacle_request(direction, state.form_state.current_form, clearance)
                        pending[direction] = obstacle_client.call_async(request), now
                    next_check = now + .2
                if reached and reached():
                    break
                self.publish(forward, angular, lateral=lateral, level=level)
                self.spin(0.02)
            if level:
                return self.odometry_pose().position.z
        finally:
            for future, _ in pending.values():
                if not future.done():
                    obstacle_client.remove_pending_request(future)
            try:
                for _ in range(10):
                    self.publish(0.0, 0.0)
                    self.spin(0.02)
            finally:
                self.input_source(False)


def execute_task(package, intrinsics, run, model, execute, limit, *, native_waypoints=False, stage_model=None,
                 navigation_mode=None, stage_check_enabled=True, goal_check_enabled=True):
    import rclpy

    if limit is not None and limit < 1:
        raise ValueError("指定的决策数上限必须为正整数")
    profile = json.loads(intrinsics.read_bytes())
    with ZipFile(package) as archive:
        data = json.loads(_read_member(archive, "task.json", 2 * 1024 * 1024))
        from .t1_color import normalize_recorded_task
        task = normalize_recorded_task(data['task'], data.get('source_session_id', data.get('session_id', '')),
                                       data.get('image_color_profile'))
    site_bound = data.get('teaching_map', {}).get('source') == 'selected_site_map'
    if navigation_mode is None:
        navigation_mode = 'mapped' if site_bound else 'scene'
    if navigation_mode not in ('scene', 'mapped'):
        raise ValueError('未知的执行导航模式')
    if site_bound and navigation_mode != 'mapped':
        raise ValueError('地图示教任务须在绑定的二维地图中执行')
    from .t1_mapped_route import MapRouteProgress, SEMANTIC_ROUTE_VERSION

    mapped_data=data.get('mapped_route') if navigation_mode == 'mapped' else None
    semantic_map_stops = bool(mapped_data and mapped_data.get('schema_version') == SEMANTIC_ROUTE_VERSION)
    write_json(run / 'navigation-mode.json', {'mode': navigation_mode,
        'map_loading_requested': navigation_mode == 'mapped',
        'adaptive_stops': site_bound, 'semantic_map_stops': semantic_map_stops,
        'source_has_map': bool(data.get('teaching_map') or data.get('archived_teaching_map'))})
    if navigation_mode == 'mapped' and data.get('teaching_map') and not mapped_data:
        raise ValueError('本次地图已保存，但尚未生成定位与路线锚点；请重试结束并学习')
    if mapped_data and mapped_data['map'] != data['teaching_map']['map']:
        raise ValueError('地图路线与示教地图身份不一致')
    steps = task["steps"]
    if not steps:
        raise ValueError("任务没有步骤")
    stages = StageExecution(package, run)
    from .grounding import learned_grounding_keywords
    grounding_keywords = learned_grounding_keywords(task)
    write_json(run / 'grounding-keywords.json', grounding_keywords)
    write_json(run / 'stage-assessment-mode.json', {'independent_model_check': stage_check_enabled,
               'completion_source': 'stage_check' if stage_check_enabled else 'action_decision',
               'independent_goal_check': goal_check_enabled})
    memory = ExecutionEvidence(run)
    from .t1_scene_memory import SceneMemory
    scene_memory = SceneMemory(run)

    from .t1_camera_health import ensure_camera
    from .t1_map_navigation import LearnedStopOccupied, LocalizationUnavailable
    camera_ready = False
    if not mapped_data:
        ensure_camera(run, cancelled=cancellation_file(run).exists, allow_recovery=execute)
        camera_ready = True

    step = 1
    rclpy.init()
    node = rclpy.create_node("lumina_visual_task", enable_rosout=False, start_parameter_services=False)
    robot = skills = native_navigation = mapped_navigation = map_progress = None
    previous_feedback = None
    previous_navigation = None
    last_observation_ns = 0
    navigation_history = NavigationHistory()
    result = {"status": "blocked", "step": step, "motion_commands_sent": False}
    choose_map_action = getattr(model, "choose_map_action", None)
    if choose_map_action:
        result.update(decision_source="codex_dialogue", board_model_calls=0)

    def confirm_stop():
        try:
            _, stopped_ns = robot.wait_until_still(confirm_cancel=True)
        except RuntimeError as error:
            result.update(stop_confirmed=False, stop_error=str(error))
        else:
            result.update(stop_confirmed=True, stopped_ns=stopped_ns)

    try:
        robot = Robot(node, profile, execute, cancellation_file(run).exists)
        if hasattr(model, "bind_robot"):
            model.bind_robot(robot)
        skills = FactoryTools(robot)
        if native_waypoints or mapped_data:
            native_navigation = FactoryNavigation(robot)
        if mapped_data:
            from .t1_map_navigation import MapNavigation
            map_progress=MapRouteProgress(mapped_data)
            if execute:
                mapped_navigation=MapNavigation(native_navigation,mapped_data['map'])
                robot.spin(.4)
                prepared=mapped_navigation.prepare()
                write_json(run/'map-localization.json',prepared)
                print(json.dumps({'event':'map_localized',**prepared},ensure_ascii=False),flush=True)
        robot.spin(.40)
        inventory = {
            "services": dict(node.get_service_names_and_types()),
            "topics": dict(node.get_topic_names_and_types()),
        }
        try:
            from rclpy.action.graph import get_action_names_and_types
        except ImportError:
            pass
        else:
            inventory["actions"] = dict(get_action_names_and_types(node))
        write_json(run / "factory-interfaces.json", inventory)
        for index in itertools.count(1) if limit is None else range(1, limit + 1):
            evidence = run / f"decision-{index:03d}"
            evidence.mkdir()
            stage_context = None
            origin = None
            mapped_step = map_progress is not None and steps[step - 1]['kind'] == 'navigation'
            after_ns = max(last_observation_ns, (previous_feedback or {}).get("observe_after_ns", 0))
            if mapped_step:
                goals = map_progress.goals(step)
                if not goals:
                    raise ValueError('本导航阶段缺少地图路线')
                map_id = mapped_data['map']['map_id']
                if not execute:
                    preview = {'status': 'map_route_preview', 'map_id': map_id, 'stage_goals': goals,
                               'adaptive_stops': site_bound,
                               'motion_commands_sent': False}
                    write_json(evidence / 'map-route-preview.json', preview)
                    result.update(preview)
                    break
                if mapped_navigation.current_map() != map_id:
                    raise LocalizationUnavailable('原厂当前地图已改变')
                pose = mapped_navigation.wait_localized_pose(after_ns=after_ns)
                capture_ns = pose['stamp_ns']
                try:
                    state = robot.fresh(STATE)
                except RuntimeError:
                    state = None
                current = {'map_pose': pose}
                if state is not None:
                    current.update(moving=state.is_moving, fallen=state.is_fallen)
                write_json(evidence / 'map-pose.json', {'map_id': map_id, 'version': mapped_data['map'].get('version'),
                                                      'pose': pose})
                memory.observe(step, capture_ns, current)
                mapped_pose = [pose[k] for k in ('x', 'y', 'yaw')]
                stage_context = map_progress.assess(step, steps[step - 1], capture_ns, mapped_pose, current)
                write_json(evidence / 'stage-check.json', stage_context)
            else:
                if not camera_ready:
                    ensure_camera(run, cancelled=robot.cancelled, allow_recovery=execute)
                    camera_ready = True
                observation = evidence / "rgbd.npz"
                robot.observe(observation, after_ns=after_ns)
                with np.load(observation, allow_pickle=False) as observed:
                    capture_ns = int(observed["capture_ns"])
                origin = native_navigation.capture_origin(capture_ns, wait_seconds=1.) if native_navigation else None
                navigation_grid = native_navigation.decision_grid(capture_ns, origin) if native_navigation else None
                try:
                    state = robot.fresh(STATE)
                except RuntimeError:
                    state = None
                current = {"form": state.form_state.current_form, "action": state.action_info.action_desc,
                           "moving": state.is_moving, "fallen": state.is_fallen} if state else None
                if current is not None:
                    current['upper_control'] = skills.upper_status()
                    if execute:
                        try:
                            x, y, yaw = robot.pose()
                        except RuntimeError:
                            current["odometry"] = None
                        else:
                            current["odometry"] = {"x_m": x, "y_m": y, "yaw_rad": yaw}
                    try:
                        joints = robot.fresh(JOINT, .2).joints
                    except RuntimeError:
                        current["upper_joint_rad"] = None
                        current['joint_feedback'] = None
                    else:
                        current["upper_joint_rad"] = {row.name: row.position for row in joints
                                                      if row.name in LIMITS and math.isfinite(row.position)}
                        current['joint_feedback'] = {
                            row.name: {key: value if math.isfinite(value) else None
                                       for key in ('position', 'velocity', 'effort')
                                       if isinstance(value := getattr(row, key, None), (int, float))}
                            for row in joints}
                        current['joint_feedback_units'] = {'position': 'rad', 'velocity': 'rad/s', 'effort': 'Nm joint feedback, not hand contact force'}
                if native_waypoints and origin is not None:
                    current = current or {}
                    current["navigation_at_image"] = observation_navigation_context(origin, previous_navigation, step)
                memory.observe(step, capture_ns, current, evidence / 'current-rgb.png')
                scene_memory.begin(step, len(stages.route_confirmed) if stages.step == step else 0, steps[step - 1])
                if stages.enabled and stage_check_enabled:
                    _save_observation(observation, evidence)
                    stage_context = stages.assess(step, evidence / 'current-rgb.png', current, previous_feedback,
                                                 stage_model or model, evidence, capture_ns,
                                                 execution_context=memory.context(step),
                                                 scene_memory=scene_memory.context(current, capture_ns))
                    changed = scene_memory.begin(step, stage_context['completed_route_items'], steps[step - 1])
                    scene_memory.observe(evidence / 'current-rgb.png', capture_ns, current,
                        {**stage_context, 'scene_anchor': None} if changed else stage_context)
                    stage_context['scene_memory_summary'] = {
                        'label': scene_memory.anchor['label'], 'association': scene_memory.association,
                        'scope': list(scene_memory.scope)}
            last_observation_ns = capture_ns
            if stage_context is not None:
                memory.confirm(step, stage_context)
                memory.working_memory(steps, step)
                print(json.dumps({'event': 'stage_check', 'step': step, **stage_context}, ensure_ascii=False), flush=True)
                if robot.cancelled():
                    raise InterruptedError('运行已取消')
                if execute and stage_context['exit_confirmed']:
                    result.update(status='stage_completed', step=step, decision_count=index)
                    step += 1
                    previous_feedback = None
                    if step > len(steps):
                        result['status'] = 'completed_by_stage_confirmation'
                        result['confirmed_steps'] = memory.working_memory(steps, step)['completed_steps']
                        break
                    continue
            elif stages.enabled:
                stage_context = stages.decision_context(step, capture_ns)
                stage_context['grounding_keywords'] = grounding_keywords['steps'][step - 1]['keywords']
            if mapped_step:
                anchor = map_progress.next(step)
                if choose_map_action and not semantic_map_stops:
                    choice = choose_map_action(current, steps[step - 1], anchor, previous_feedback, evidence)
                    write_json(evidence / "map-dialogue-decision.json", choice)
                    if choice["action"] == "stop":
                        result.update(status="stopped_by_dialogue", reason=choice["reason"], step=step)
                        confirm_stop()
                        break
                    if choice["action"] == "observe":
                        continue
                selected = None
                if site_bound and anchor is not None:
                    selection = {'map_id': map_id, 'version': mapped_data['map']['version'], 'taught_anchor': anchor,
                                 'target': steps[step - 1]['target'], 'arrival_heading': steps[step - 1].get('arrival_heading')}
                    try:
                        selected = mapped_navigation.select_learned_stop(
                            anchor, selection, preflight_nominal=not semantic_map_stops)
                    finally:
                        write_json(evidence / 'map-stop-selection.json', selection)
                decision = map_progress.decision(step, steps[step - 1], data['session_id'], data['version'],
                                                 selected_goal=selected)
            else:
                decision = decide_step(package, observation, step, evidence, model, current=current,
                                   interfaces=inventory, feedback=previous_feedback, native_waypoints=native_waypoints,
                                   navigation_grid=navigation_grid,
                                   navigation_radius=native_navigation.decision_radius() if native_navigation else None,
                                   navigation_history=navigation_history, stage_context=stage_context,
                                   working_memory=memory.working_memory(steps, step),
                                   scene_memory=scene_memory.context(current, capture_ns),
                                   goal_check_enabled=goal_check_enabled, task_data=data)
                if not stage_check_enabled:
                    scene_memory.observe(evidence / 'current-rgb.png', capture_ns, current,
                                         decision.get('scene_observation') or {})
                scene_memory.record_plan(decision, current)
            decision["capture_ns"] = capture_ns
            decision['action_id'] = memory.plan(step, decision, capture_ns)
            write_json(evidence / "decision.json", decision)
            print(json.dumps({"event": "decision", **decision}, ensure_ascii=False), flush=True)
            result.update(decision, decision_count=index)
            if robot.cancelled():
                raise InterruptedError("运行已取消")
            if not execute:
                memory.not_dispatched(decision['action_id'], 'preview_only')
                break
            action = decision["action_candidate"]
            binding = decision.get('navigation_binding')
            if binding and binding['status'] != 'ready':
                previous_feedback = {'tool': action, 'verified': False, 'dispatched': False,
                    'failure_source': 'navigation_goal_check', 'navigation_binding': binding,
                    'reason': '拟议停靠的语义或几何条件未通过，需依据当前证据修正或重新观察'}
                memory.not_dispatched(decision['action_id'], 'goal_needs_revision', previous_feedback)
                write_json(evidence / 'motion-feedback.json', previous_feedback)
                result.update(status='navigation_goal_needs_revision', feedback=previous_feedback)
                print(json.dumps({'event': 'motion_feedback', 'step': step, **previous_feedback}, ensure_ascii=False), flush=True)
                continue
            if action == "wait":
                memory.not_dispatched(decision['action_id'], 'observing_without_robot_command')
                result["status"] = "waiting"
                if "reobserve_after_s" in decision["parameters"]:
                    end = time.monotonic() + decision["parameters"]["reobserve_after_s"]
                    while time.monotonic() < end:
                        if robot.cancelled():
                            raise InterruptedError("运行已取消")
                        robot.spin(min(.2, end - time.monotonic()))
                    continue
                break
            if action == "confirm_step":
                if stage_context and stage_context.get('assessment_mode') == 'decision':
                    memory.not_dispatched(decision['action_id'], 'step_confirmed_by_action_decision')
                    confirmation = {'exit_confirmed': True, 'capture_ns': capture_ns,
                                    'source': 'action_decision', 'reason': decision['reason'],
                                    'decision_id': decision['action_id'],
                                    'available_execution_ids': [row['id'] for row in memory.context(step)['executed']]}
                    memory.confirm(step, confirmation)
                    print(json.dumps({'event': 'step_completed', 'step': step, **confirmation}, ensure_ascii=False), flush=True)
                    step += 1
                    previous_feedback = None
                    result.update(status='step_completed', step=step - 1)
                    if step > len(steps):
                        result['status'] = 'completed_by_decision_confirmation'
                        result['confirmed_steps'] = memory.working_memory(steps, step)['completed_steps']
                        break
                    continue
                memory.not_dispatched(decision['action_id'], 'awaiting_scene_confirmation')
                if stage_context is not None:
                    # Stage transitions belong to the independent evidence check above.
                    result['status'] = 'awaiting_stage_confirmation'
                    previous_feedback = {**(previous_feedback or {}),
                        'stage_confirmation_pending': stage_context['reason']}
                    continue
                raise RuntimeError('缺少独立阶段核验，不能确认任务完成')
            if action not in ("move_base", "navigate_to_stop"):
                robot.observe(evidence / "pre-motion-rgbd.npz")
            action_id = decision['action_id']
            memory.start(action_id, node.get_clock().now().nanoseconds)
            try:
                if action == "navigate_to_stop":
                    if goal := decision.get('mapped_goal'):
                        validate_pose = None
                        if choose_map_action or semantic_map_stops:
                            from .t1_map_extension import PoseSample, same_pose_solution

                            reference = PoseSample(**pose)

                            def validate_pose(sample):
                                if not same_pose_solution(reference, PoseSample(**sample)):
                                    raise LocalizationUnavailable("定位解与本轮观测不一致")
                        if site_bound:
                            native_navigation.wait_idle(require_odom=True)

                            def before_dispatch():
                                mapped_navigation.require_clear_learned_stop(goal)
                                mapped_navigation.wait_localized_pose()
                                state = robot.fresh(STATE, .35)
                                if state.is_fallen or state.is_moving:
                                    raise RuntimeError('原厂机身未停稳或姿态异常')

                            checks = {"before_dispatch": before_dispatch}
                        else:
                            checks = {}
                        if validate_pose:
                            checks["validate_pose"] = validate_pose
                        feedback = mapped_navigation.navigate(goal, origin, **checks)
                    else:
                        feedback = native_navigation.navigate(decision["parameters"], capture_ns, origin)
                else:
                    feedback = skills.dispatch(action, decision["parameters"])
            except LearnedStopOccupied as error:
                rejected_at = node.get_clock().now().nanoseconds
                previous_feedback = {'tool': action, 'verified': False, 'dispatched': False, 'error': str(error),
                                     'observe_after_ns': rejected_at}
                memory.finish(action_id, previous_feedback, rejected_at, status='not_dispatched')
                write_json(evidence / 'motion-feedback.json', previous_feedback)
                if decision['mapped_goal'].get('required_passage'):
                    result.update(status='blocked', error=str(error), feedback=previous_feedback)
                    break
                result.update(status='reselecting_map_stop', feedback=previous_feedback)
                continue
            except ObstacleCheckError as error:
                feedback = {"verified": False, "tool": action, "blocked_by_factory_obstacle_check": error.detail,
                            "attempted_parameters": decision["parameters"]}
            except (TypeError, ValueError, RuntimeError, OSError, AssertionError) as error:
                unknown = {'tool': action, 'verified': False, 'outcome': 'unknown', 'error': str(error)}
                memory.finish(action_id, unknown, node.get_clock().now().nanoseconds, 'interrupted_outcome_unknown')
                write_json(evidence / 'motion-feedback.json', unknown)
                raise
            ended_ns = node.get_clock().now().nanoseconds
            feedback['action_id'] = action_id
            feedback['task_step_completion'] = 'not_evaluated'
            feedback['verification_scope'] = ('commanded_waypoint_only' if action == 'navigate_to_stop' else 'tool_feedback_only')
            if action == 'navigate_to_stop':
                feedback['parking_check'] = ({'status':'satisfied' if feedback.get('verified') else 'not_satisfied',
                    'scope':'saved_map_goal_and_measured_heading'} if decision.get('mapped_goal') else parking_result(binding, feedback))
            # The next observation must postdate every tool receipt, including
            # non-navigation actions whose adapter does not return stopped_ns.
            feedback['observe_after_ns'] = max(feedback.get('stopped_ns', 0), ended_ns)
            mapped_goal_accepted = False
            if decision.get('mapped_goal'):
                mapped_goal_accepted = map_progress.accept(step, decision['mapped_goal'], feedback)
                write_json(run/'map-route-progress.json',{'map_id':mapped_data['map']['map_id'],
                    'indexes':map_progress.index,'receipts':map_progress.receipts})
            memory.finish(action_id, feedback, ended_ns)
            memory.working_memory(steps, step)
            previous_feedback = feedback
            if action == "navigate_to_stop" and "goal_map" in feedback:
                previous_navigation = {"step": step, "feedback": feedback}
                navigation_history.record(step, decision, feedback)
                write_json(run / "navigation-history.json", navigation_history.entries)
            write_json(evidence / "motion-feedback.json", feedback)
            print(json.dumps({"event": "motion_feedback", "step": step, **feedback}, ensure_ascii=False), flush=True)
            if choose_map_action and robot.cancelled():
                result.update(status="cancelled", feedback=feedback, step=step)
                if feedback.get("stop_confirmed") is True and feedback.get("stopped_ns"):
                    result.update(stop_confirmed=True, stopped_ns=feedback["stopped_ns"])
                else:
                    confirm_stop()
                break
            if decision.get('mapped_goal') and not mapped_goal_accepted:
                result.update(status='failed', feedback=feedback, error='原厂回执未确认本次地图目标到位，已保留回执')
                break
            if feedback.get("accepted") and not feedback.get("verified"):
                result.update(status="awaiting_skill_feedback", feedback=feedback)
                break
        else:
            result["status"] = "decision_budget_exhausted"
    except InterruptedError:
        result.update(status="cancelled", step=step)
        if choose_map_action and execute and robot:
            confirm_stop()
    except LocalizationUnavailable as error:
        result.update(status="blocked", error=str(error), step=step)
        if choose_map_action and execute and robot:
            result["localization_fault"] = {"detail": str(error)}
            confirm_stop()
    except (TypeError, ValueError, RuntimeError, OSError, AssertionError) as error:
        result.update(status="blocked", error=str(error), step=step)
    finally:
        memory.working_memory(steps, step)
        if robot:
            result["motion_commands_sent"] = robot.motion_frames > 0
        if skills:
            skills.close()
            upper_control = skills.upper_status(audit=True)
            write_json(run / 'upper-control.json', upper_control)
            if upper_control.get('fault'):
                result['upper_control_fault'] = upper_control['fault']
        if robot and hasattr(robot, 'close_background_feedback'):
            robot.close_background_feedback()
        node.destroy_node()
        rclpy.shutdown()
    return result
