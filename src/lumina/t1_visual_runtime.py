"""T1 visual navigation through the factory MC and odometry feedback."""
from collections import deque
from concurrent.futures import Future
from contextlib import ExitStack
from io import BytesIO
import json
import math
from pathlib import Path
import time
import threading
from uuid import uuid4
from zipfile import ZipFile

import numpy as np

from .board_agent import _read_member, decide_step, learned_action_context
from .t1_rgbd import decode_image, decode_xyz, project_optical_depth
from .t1_action_session import UPPER_TOOLS
from .t1_factory_tools import BMS, LIMITS, FactoryTools, validate_parameters
from .t1_motion_modes import GAITS, WBC, CUSTOM_UPPER
from .t1_native_navigation import FactoryNavigation, observation_navigation_context
from .t1_navigation_options import NavigationHistory
from .t1_execution_evidence import ExecutionEvidence, parking_result
from .t1_program_perception import (LOCAL_PASSAGE_GRID, VISUAL_REFERENCE, ProgramPerception,
                                    mapped_passage_points, observation_key)
from .t1_teaching_capture import JOINT, cancellation_file
from .teaching_session import ARRIVAL_SKILL_TOOLS, write_json


IMAGE = "/percep/stereo/right"
HANDOFF_LEFT_IMAGE = '/percep/stereo/left'
CLOUD = "/percep/cloud"
STATE = "/aima/mc/common/state"
VELOCITY = "/aima/mc/locomotion/velocity"
READ_ONLY_SERVICES = frozenset(("GetMcAction", "ObstacleCheck"))
OBSTACLE_CHECK_HEIGHT_M = 1.35
TASK_EXECUTION_CONFIG = Path(__file__).resolve().parents[2] / 'configs/t1_task_execution.json'


def wait_for_future(robot, future, timeout):
    if getattr(robot, '_feedback_thread', None) is not None:
        deadline = time.monotonic() + timeout
        while not future.done() and time.monotonic() < deadline:
            time.sleep(.005)
    else:
        import rclpy
        rclpy.spin_until_future_complete(robot.node, future, timeout_sec=timeout)


def wait_for_navigation_body(robot, on_wait):
    try:
        state = robot.fresh(STATE, .35)
    except RuntimeError as error:
        on_wait(str(error))
        robot.wait_until_still(factory_terminal=True, timeout=None)
        return
    if state.is_fallen or state.is_moving:
        raise RuntimeError('原厂机身未停稳或姿态异常')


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
        self.operation_rgb_subscribed = False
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

    def observe(self, path, *, after_ns=0, timeout=10.):
        if not self.rgbd_subscribed:
            from rclpy.qos import qos_profile_sensor_data

            if not getattr(self, 'operation_rgb_subscribed', False):
                self.subscribe(IMAGE, "sensor_msgs/msg/Image", qos_profile_sensor_data)
            self.subscribe(CLOUD, "sensor_msgs/msg/PointCloud2", qos_profile_sensor_data)
            self.rgbd_subscribed = True
        until = math.inf if timeout is None else time.monotonic() + timeout
        while time.monotonic() < until:
            if self.cancelled():
                raise InterruptedError("运行已取消")
            try:
                image, cloud = self.fresh(IMAGE), self.fresh(CLOUD)
            except RuntimeError:
                pass
            else:
                stamp = stamp_ns(image)
                age = self.node.get_clock().now().nanoseconds - stamp
                if stamp == stamp_ns(cloud) and stamp > after_ns and 0 <= age <= 1_000_000_000:
                    rgb, depth = decode_pair(image, cloud, self.profile)
                    np.savez_compressed(path, rgb=rgb, depth_m=depth, capture_ns=stamp,
                                        intrinsics=np.asarray(self.profile['intrinsics']),
                                        optical_frame=self.profile['frame'])
                    return rgb
            self.spin(.08)
        raise RuntimeError("等待原厂同帧 RGB-D 超时")

    def observe_operation_rgb(self, after_ns, *, timeout=10.):
        if not self.rgbd_subscribed and not self.operation_rgb_subscribed:
            from rclpy.qos import qos_profile_sensor_data

            self.subscribe(IMAGE, "sensor_msgs/msg/Image", qos_profile_sensor_data)
            self.operation_rgb_subscribed = True
        until = time.monotonic() + timeout
        while time.monotonic() < until:
            if self.cancelled():
                raise InterruptedError('运行已取消')
            try:
                image = self.fresh(IMAGE)
            except RuntimeError:
                pass
            else:
                stamp = stamp_ns(image)
                age = self.node.get_clock().now().nanoseconds - stamp
                if stamp >= after_ns and 0 <= age <= 1_000_000_000:
                    metadata = {key: getattr(image, key) for key in ('height', 'width', 'step', 'encoding')}
                    return decode_image(bytes(image.data), metadata, self.profile.get('channel_order')), stamp
            self.spin(.05)
        raise RuntimeError('等待动作后的新机载画面超时')

    def handoff_camera(self, output, capture_ns):
        from PIL import Image

        try:
            image = self.fresh(HANDOFF_LEFT_IMAGE)
        except RuntimeError:
            return None
        # One frame period of the existing 10 Hz stereo stream; never wait for
        # the optional viewpoint or use its pixels for the right-eye depth.
        if (image.header.frame_id != 'head_stereo_left'
                or abs(stamp_ns(image) - capture_ns) > 100_000_000):
            return None
        meta = {key: getattr(image, key) for key in ('height', 'width', 'step', 'encoding')}
        try:
            rgb = decode_image(bytes(image.data), meta, self.profile.get('channel_order'))
        except ValueError:
            return None
        path = output / 'current-handoff-left.jpg'
        Image.fromarray(rgb).save(path, quality=85)
        return path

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

    def wait_until_still(self, *, factory_terminal=False, confirm_cancel=False, timeout=10., on_wait=None):
        released = time.monotonic()
        reference = None
        last_wait = None

        def report(reason):
            nonlocal last_wait
            if on_wait and reason != last_wait:
                last_wait = reason
                on_wait(reason)

        while timeout is None or time.monotonic() - released < timeout:
            if self.cancelled() and not confirm_cancel:
                raise InterruptedError("运行已取消")
            try:
                self.spin(.02)
            except (OSError, RuntimeError) as error:
                reference = None
                report(f"等待原厂反馈恢复：{error}")
                time.sleep(.02)
                continue
            try:
                state = self.fresh(STATE, .35)
                pose = self.pose()
            except (OSError, RuntimeError) as error:
                reference = None
                report(f"等待本次机身状态和里程计：{error}")
                continue
            if state.is_fallen:
                raise RuntimeError("原厂反馈倒地，无法确认停车")
            odom_received = self.latest["/odom"][1]
            if state.is_moving or min(self.latest[STATE][1], odom_received) <= released:
                reference = None
                report("原厂报告仍在运动" if state.is_moving else "等待动作结束后的原厂反馈")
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
        return {"verified": goal_reached, "progress_verified": True, "stop_confirmed": True, "stopped_ns": stopped_ns,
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
            errors = {}
            try:
                for _ in range(10):
                    try:
                        self.publish(0.0, 0.0)
                        self.spin(0.02)
                    except (OSError, RuntimeError) as error:
                        errors['zero_velocity'] = str(error)
            finally:
                try:
                    self.input_source(False)
                except (OSError, RuntimeError) as error:
                    errors['input_source'] = str(error)
                finally:
                    for future, _ in pending.values():
                        if not future.done():
                            try:
                                obstacle_client.remove_pending_request(future)
                            except (OSError, RuntimeError) as error:
                                errors['obstacle_request'] = str(error)
                    if errors:
                        self.motion_cleanup_errors = {**getattr(self, 'motion_cleanup_errors', {}), **errors}


def execute_task(package, intrinsics, run, model, execute, limit, *, native_waypoints=False,
                 navigation_mode=None, goal_check_enabled=True, route_binding=None):
    import rclpy

    if limit is not None and limit < 1:
        raise ValueError("指定的决策数上限必须为正整数")
    profile = json.loads(intrinsics.read_bytes())
    taught_area = None
    with ZipFile(package) as archive:
        data = json.loads(_read_member(archive, "task.json", 2 * 1024 * 1024))
        from .t1_color import normalize_recorded_task
        task = normalize_recorded_task(data['task'], data.get('source_session_id', data.get('session_id', '')),
                                       data.get('image_color_profile'))
        teaching_map = data.get('teaching_map', {})
        site_bound = teaching_map.get('source') == 'selected_site_map'
        if site_bound and teaching_map.get('layout') and 'map/teaching-map.png' in archive.namelist():
            from .t1_map_stop_selection import recorded_stop_area

            taught_area = recorded_stop_area(teaching_map['layout'],
                                             _read_member(archive, 'map/teaching-map.png', 4 * 1024 * 1024))
    if navigation_mode is None:
        navigation_mode = 'mapped' if site_bound else 'scene'
    if navigation_mode not in ('scene', 'mapped'):
        raise ValueError('未知的执行导航模式')
    if site_bound and navigation_mode != 'mapped':
        raise ValueError('地图示教任务须在绑定的二维地图中执行')
    from .t1_mapped_route import (LIVE_FOOTPRINT_PATH, MapRouteProgress, SEMANTIC_ROUTE_VERSION,
                                 bind_learned_route, recover_recorded_waypoints)

    mapped_data=data.get('mapped_route') if navigation_mode == 'mapped' else None
    follow_checked_path = bool(mapped_data and mapped_data.get('path_policy') == LIVE_FOOTPRINT_PATH)
    semantic_map_stops = bool(mapped_data and mapped_data.get('schema_version') == SEMANTIC_ROUTE_VERSION)
    absolute_map_route = site_bound and semantic_map_stops and 'native_files' in mapped_data['map']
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
    execution_setup = {}
    if mapped_data:
        settings = json.loads(TASK_EXECUTION_CONFIG.read_bytes())
        candidate = settings.get(data['session_id'], {})
        map_identity = mapped_data['map']
        if (candidate.get('version') == data['version'] and candidate.get('map_id') == map_identity['map_id']
                and candidate.get('map_version') == map_identity.get('version')):
            execution_setup = candidate
        if 'routes' not in execution_setup and (source := data.get('source_session_id')):
            for candidate in settings.values():
                if (candidate.get('routes') and candidate.get('source_session_id') == source
                        and candidate.get('map_id') == map_identity['map_id']
                        and candidate.get('map_version') == map_identity.get('version')):
                    execution_setup = {**execution_setup, 'routes': candidate['routes']}
                    break
    from .t1_teaching_program import (AFTER_ACTION_CELL, BOARD_RECEIPTS_POLICY, cell_action,
                                      uses_perception_facts, validate_program)

    learned_program = data.get('pyrua_program')
    program = (learned_program or execution_setup.get('program')) if execute else None
    board_receipts = bool(execute and learned_program and data.get('execution_policy') == BOARD_RECEIPTS_POLICY)
    perception = None
    if execution_setup.get('handoff_kinds'):
        steps = [{**definition, 'handoff_kind': execution_setup['handoff_kinds'][str(number)]}
                 if str(number) in execution_setup['handoff_kinds'] else definition
                 for number, definition in enumerate(steps, 1)]
    if program and not learned_program and (perception_setup := execution_setup.get('board_perception')):
        perception = ProgramPerception(run.parent.parent)
        configured = perception.configured_models()
        cells = list(program['cells'])
        steps = list(steps)
        for number, binding in perception_setup.items():
            index = int(number) - 1
            checks = binding['checks']
            if any(check['model'] in configured for check in checks):
                cells[index] = 'robo.verify_evidence()'
                steps[index] = {**steps[index], 'evidence_checks': checks, 'evidence_prompt': binding['prompt']}
        program = {**program, 'cells': cells}
    if program:
        validate_program(program, steps, mapped=bool(mapped_data))
        write_json(run / 'pyrua-program.json', program)
    if execution_setup.get('route_evidence'):
        mapped_data = recover_recorded_waypoints(mapped_data, data['demonstration_telemetry'],
            execution_setup['route_evidence'], exact_stations=execution_setup.get('exact_stations', ()))
    unsegmented = {stage['goals'][0]['id'] for stage in mapped_data['stages'] if len(stage['goals']) == 1} if mapped_data else set()
    reference_routes = {key: points for key, points in execution_setup.get('routes', {}).items()
                        if not follow_checked_path and key in unsegmented}
    if route_binding is not None:
        if not semantic_map_stops:
            raise ValueError('本次路线需要同一已保存地图上的示教版本')
        unchanged = {goal['id'] for stage in mapped_data['stages']
                     if str(stage['step']) not in route_binding['stages'] for goal in stage['goals']}
        reference_routes = {key: value for key, value in reference_routes.items() if key in unchanged}
        mapped_data, steps = bind_learned_route(mapped_data, steps, route_binding)
        task = {**task, 'steps': steps}
        if changed := next((item['destination']['name'] for item in route_binding['stages'].values()
                            if item.get('destination')), None):
            task['goal'] = f'沿已保存任务的各步骤执行。本次最终目的地为{changed}，按本次目标完成交付或到位。'
        data = {**data, 'task': task, 'mapped_route': mapped_data}
        write_json(run / 'route-binding.json', route_binding)
    if mapped_data:
        write_json(run / 'route-plan.json', mapped_data)
        print(json.dumps({'event': 'route_plan', 'route': mapped_data}, ensure_ascii=False), flush=True)
    handoff_steps = {i for i, definition in enumerate(steps, 1) if definition.get('operator_handoff_confirmation') is True}
    if execution_setup.get('handoff_step'):
        handoff_steps.add(execution_setup['handoff_step'])
    program_handoffs = {number for number, definition in enumerate(steps, 1)
                        if definition.get('handoff_kind') or number in handoff_steps} if program else set()
    verified_action_conditions = execution_setup.get('verified_action_conditions', {})
    operation_checks = bool(program and any('after_action' in definition for definition in steps))
    if perception is None and program and (
            operation_checks or any(definition.get('evidence_checks') for definition in steps)):
        perception = ProgramPerception(run.parent.parent)
    from .grounding import learned_grounding_keywords
    grounding_keywords = learned_grounding_keywords(task)
    write_json(run / 'grounding-keywords.json', grounding_keywords)
    memory = ExecutionEvidence(run)
    from .t1_scene_memory import SceneMemory
    scene_memory = SceneMemory(run)

    from .t1_camera_health import ensure_camera
    from .t1_map_navigation import LearnedStopOccupied, LocalizationUnavailable, MapCostmapUnavailable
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
    navigation_resources = ExitStack()
    result = {"status": "blocked", "step": step, "motion_commands_sent": False}
    choose_map_action = getattr(model, "choose_map_action", None)
    choose_map_stop = getattr(model, 'choose_map_stop', None)
    upper_io = getattr(model, 'upper_io', None) if execute else None
    upper_peer = getattr(model, 'upper_peer', None) if execute else None
    upper_used = False
    upper_motion_frames = 0
    pending_actions = deque()
    block_arrival = None
    operation_receipt = None
    reference_models = {}
    approved_map_step = None
    if choose_map_action:
        result.update(decision_source="codex_dialogue", board_model_calls=0)
    if program:
        result.update(decision_source='learned_program', codex_decisions=0)
    reobserve_step = None
    resampled_step = None
    carrying = False
    hold_watch = None
    hold_fault = None
    user_cancelled = cancellation_file(run).exists

    def watch_hold(active):
        nonlocal hold_watch
        generation = getattr(upper_peer, 'hold_id', None)
        if hold_watch and (not active or hold_watch[0] != generation):
            _, unwatch = hold_watch
            hold_watch = None
            unwatch()
        if active and hold_watch is None and hasattr(upper_peer, 'watch_hold'):
            def record_fault(detail):
                nonlocal hold_fault
                hold_fault = detail

            hold_watch = (generation, upper_peer.watch_hold(record_fault))

    def carry(active):
        nonlocal carrying
        carrying = active
        watch_hold(active)

    def confirm_program_step(source, reason, capture_ns, **receipt):
        confirmation = dict(exit_confirmed=True, source=source, reason=reason, capture_ns=capture_ns, **receipt)
        memory.confirm(step, confirmation)
        result.update(status='step_completed', step=step)
        if 'operation_ended_ns' in receipt:
            result['operation_verification'] = confirmation
        print(json.dumps({'event': 'step_completed', 'step': step, **confirmation}, ensure_ascii=False), flush=True)

    def fail_operation(reason, capture_ns, observation):
        verification = dict(exit_confirmed=False, source='board_operation_evidence', reason=reason,
                            capture_ns=capture_ns, target=definition['target'], evidence=observation,
                            **operation_receipt)
        memory.confirm(step, verification)
        result.update(status='failed', step=step, error=reason, operation_verification=verification,
                      confirmed_steps=memory.working_memory(steps, step)['completed_steps'])
        confirm_stop()

    def program_speak(prompt, capture_ns, *, wait_for_completion):
        if robot.cancelled():
            raise InterruptedError('运行已取消')
        action_id = memory.plan(step, {'action_candidate': 'speak', 'parameters': {'text': prompt},
                                      'reason': '示教程序播报'}, capture_ns)
        memory.start(action_id, capture_ns)
        try:
            feedback = skills.speak(prompt, wait_for_completion=wait_for_completion)
        except (ImportError, OSError, RuntimeError, ValueError) as error:
            feedback = {'verified': False, 'error': str(error)}
        memory.finish(action_id, feedback, node.get_clock().now().nanoseconds)
        print(json.dumps({'event': 'motion_feedback', 'step': step, 'tool': 'speak',
                          'action_id': action_id, **feedback}, ensure_ascii=False), flush=True)
        return action_id, feedback

    def queue_learned_block(block, arrival_action_id, *, learned_program):
        actions = []
        for motion in block['actions']:
            tool = motion['action']
            if tool not in ARRIVAL_SKILL_TOOLS:
                raise ValueError('已学动作块使用了不支持的停稳技能')
            validate_parameters(tool, motion['parameters'])
            actions.append({'action_candidate': tool, 'parameters': motion['parameters'],
                            'reason': motion['reason'], 'learned_program': learned_program})
        packet = {'event': 'action_block', 'step': step, 'source': 'learned_task',
                  'arrival_action_id': arrival_action_id, **block}
        memory.write(evidence / 'next-action-block.json', packet)
        print(json.dumps(packet, ensure_ascii=False), flush=True)
        pending_actions.extend(actions)

    def program_hold():
        nonlocal hold_fault
        feedback = upper_io('observe') if upper_io else {'upper_hold': skills.upper_status()}
        hold = feedback.get('upper_hold') or {}
        if hold.get('fault'):
            hold_fault = hold['fault']
            raise InterruptedError('运控报告上肢持位中断')
        return hold

    def holding(hold):
        return hold.get('holding') is True and not hold.get('fault')

    def handoff_state(*, require_hold=True):
        try:
            body = robot.fresh(STATE)
        except (RuntimeError, OSError):
            return None, {}
        if body.is_fallen:
            raise RuntimeError('原厂报告倒地，无法继续交接')
        if body.is_moving:
            return None, {}
        return body, program_hold() if require_hold else {}

    def confirmed_handoff_state(request_id, *, require_hold=True):
        waiting = False
        while not robot.cancelled():
            try:
                body, hold = handoff_state(require_hold=require_hold)
            except InterruptedError:
                raise
            except OSError:
                body, hold = None, {}
            if body and (not require_hold or holding(hold)):
                return hold
            if not waiting:
                print(json.dumps({'event': 'handoff_wait', 'step': step, 'request_id': request_id,
                                  'detail': '交接确认已收到，等待本次机身及持位反馈恢复'}, ensure_ascii=False), flush=True)
                waiting = True
            robot.spin(.05)
        raise InterruptedError('运行已取消')

    def prompt_for_evidence(definition, capture_ns):
        if step not in evidence_prompted and definition.get('evidence_prompt'):
            prompt = definition['evidence_prompt'].replace('{target}', definition['target'])
            program_speak(prompt, capture_ns, wait_for_completion=False)
            evidence_prompted.add(step)

    def observe_perception(checks, target, after_ns, *, handoff):
        local_observations = {}
        rgb_sample = None
        for check in checks:
            provider = check['model']
            if provider == VISUAL_REFERENCE:
                from PIL import Image
                from .t1_visual_reference import VisualReference

                key = observation_key(check)
                try:
                    if key not in reference_models:
                        with ZipFile(package) as archive:
                            def read_reference(ref):
                                data = _read_member(archive, f'frames/{ref}.png', 8 * 1024 * 1024)
                                with Image.open(BytesIO(data)) as stored:
                                    return stored.convert('RGB')

                            reference_models[key] = VisualReference(check['settings'], read_reference)
                    if rgb_sample is None:
                        rgb, stamp = robot.observe_operation_rgb(after_ns)
                        image = Image.fromarray(rgb)
                        destination = evidence / 'verification-rgb.png'
                        memory.write(destination, image, writer=lambda path, frame: frame.save(path))
                        rgb_sample = image, stamp, destination
                    image, stamp, destination = rgb_sample
                    value, details = reference_models[key].classify(image)
                    local_observations[key] = {'capture_ns': stamp, 'facts': {next(iter(check['facts'])): value},
                                               'details': {**details, 'image': str(destination)}}
                except InterruptedError:
                    raise
                except (KeyError, OSError, RuntimeError, ValueError) as error:
                    local_observations[key] = {'error': str(error)}
            elif provider == LOCAL_PASSAGE_GRID:
                key = observation_key(check)
                try:
                    if mapped_navigation is None:
                        raise ValueError('本次没有与示教关联的同图局部代价图')
                    points = mapped_passage_points(check['settings'], mapped_data)
                    receipt = mapped_navigation.passage_evidence(points, after_ns)
                    local_observations[key] = {'capture_ns': receipt['capture_ns'],
                        'facts': {'passage_clear': receipt['passage_clear']}, 'details': receipt['details']}
                except InterruptedError:
                    raise
                except (OSError, RuntimeError, ValueError) as error:
                    local_observations[key] = {'error': str(error)}
        future = Future()
        clock = node.get_clock()
        clock_lock = threading.Lock()
        observation_done = threading.Event()

        def cancelled():
            return observation_done.is_set() or robot.cancelled()

        def now_ns():
            with clock_lock:
                if cancelled():
                    raise InterruptedError('运行已取消')
                return clock.now().nanoseconds

        def infer():
            try:
                options = {'local_observations': local_observations} if local_observations else {}
                future.set_result(perception.check(checks, run_id=run.name, step=step, target=target,
                    after_ns=after_ns, now_ns=now_ns, cancelled=cancelled, coherent=bool(handoff),
                    retry_transient=True, **options))
            except Exception as error:
                future.set_exception(error)

        threading.Thread(target=infer, daemon=True, name='lumina-perception-check').start()
        try:
            while not future.done():
                if robot.cancelled():
                    raise InterruptedError('运行已取消')
                robot.spin(.05)
            if robot.cancelled():
                raise InterruptedError('运行已取消')
            return future.result()
        finally:
            with clock_lock:
                observation_done.set()

    def confirm_stop():
        try:
            _, stopped_ns = robot.wait_until_still(confirm_cancel=True)
        except RuntimeError as error:
            result.update(stop_confirmed=False, stop_error=str(error))
        else:
            result.update(stop_confirmed=True, stopped_ns=stopped_ns)

    def cleanup(name, operation):
        try:
            return operation()
        except Exception as error:
            result.setdefault('cleanup_errors', {})[name] = f'{type(error).__name__}: {error}'

    try:
        if upper_peer and any(definition.get('action_block') for definition in steps):
            upper_peer.warmup()
        robot = Robot(node, profile, execute, lambda: user_cancelled() or hold_fault is not None)
        if handoff_steps or program_handoffs or operation_checks:
            from rclpy.qos import qos_profile_sensor_data

            robot.subscribe(HANDOFF_LEFT_IMAGE, 'sensor_msgs/msg/Image', qos_profile_sensor_data, optional=True)
        if hasattr(model, "bind_robot"):
            model.bind_robot(robot)
        skills = FactoryTools(robot)
        if native_waypoints or mapped_data:
            native_navigation = (FactoryNavigation(robot, resources=navigation_resources) if mapped_data and execute
                                 else FactoryNavigation(robot))
        if mapped_data:
            from .t1_map_navigation import MapNavigation
            map_progress=MapRouteProgress(mapped_data)
            if execute:
                mapped_navigation=MapNavigation(native_navigation,mapped_data['map'],workspace=run.parent.parent)
                prepared = mapped_navigation.prepare(absolute_goal=True) if absolute_map_route else mapped_navigation.prepare()
                write_json(run/'map-localization.json',prepared)
                print(json.dumps({'event':'map_localized',**prepared},ensure_ascii=False),flush=True)
        else:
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
        index = decision_count = 0
        evidence_prompted = set()
        while program or pending_actions or approved_map_step == step or limit is None or decision_count < limit:
            if robot.cancelled():
                raise InterruptedError('运行已取消')
            index += 1
            evidence = run / f"decision-{index:03d}"
            evidence.mkdir()
            origin = None
            queued = bool(pending_actions)
            if queued:
                decision = pending_actions.popleft()
                scene_memory.record_plan(decision, current)
            else:
                if not program and approved_map_step != step:
                    decision_count += 1
                mapped_step = map_progress is not None and steps[step - 1]['kind'] == 'navigation'
                after_ns = max(last_observation_ns, (previous_feedback or {}).get("observe_after_ns", 0))
                program_action = None
                observation = None
                if program and reobserve_step != step:
                    state = {'holding': False, 'stopped': False, 'vision_status': 'unavailable'}
                    hold = {}
                    definition = steps[step - 1]
                    cell = program['cells'][step - 1]
                    if operation_receipt:
                        after = definition['after_action']
                        definition = {**definition, 'evidence_checks': after['evidence_checks']}
                        cell = after.get('cell', AFTER_ACTION_CELL)
                    if definition['kind'] == 'interaction' or definition.get('evidence_checks'):
                        body, hold = handoff_state(require_hold=(
                            not definition.get('evidence_checks') or step in program_handoffs))
                        if body:
                            state.update(stopped=True, holding=holding(hold))
                    if operation_receipt or uses_perception_facts(cell):
                        if not state['stopped']:
                            robot.wait_until_still(factory_terminal=True, timeout=None)
                            continue
                        if step in program_handoffs:
                            if not state['holding']:
                                result.update(status='blocked', step=step, error='本次交接未收到有效持位回执', upper_hold=hold)
                                break
                            watch_hold(True)
                        capture_ns = node.get_clock().now().nanoseconds
                        if operation_receipt:
                            capture_ns = max(after_ns, operation_receipt['operation_ended_ns'] + 1)
                        prompt_for_evidence(definition, capture_ns)
                        observation = observe_perception(definition['evidence_checks'], definition['target'],
                                                         capture_ns, handoff=step in program_handoffs)
                        memory.write(evidence / 'perception-evidence.json', observation, writer=write_json)
                        facts = observation.get('facts', {})
                        state['vision_status'] = observation.get('status', 'unknown')
                        if not facts or any(value is None for value in facts.values()):
                            program_action, program_args = 'verify_evidence', []
                        else:
                            program_action, program_args = cell_action(cell, state, facts=facts)
                    else:
                        program_action, program_args = cell_action(cell, state)
                    memory.write(evidence / 'pyrua-selection.json', {'step': step, 'state': state,
                              'primitive': program_action, 'arguments': program_args})
                    if program_action == 'pause':
                        if operation_receipt:
                            fail_operation(program_args[0], capture_ns, observation)
                            break
                        memory.save()
                        result.update(status='blocked', step=step, error=program_args[0])
                        break
                    if program_action == 'advance':
                        source = 'board_operation_evidence' if operation_receipt else 'board_perception_branch'
                        confirm_program_step(source, program_args[0], capture_ns,
                                             target=definition['target'], evidence=observation,
                                             **(operation_receipt or {}))
                        operation_receipt = None
                        step += 1
                        previous_feedback = None
                        if step > len(steps):
                            result.update(status='completed_by_stage_confirmation',
                                          confirmed_steps=memory.working_memory(steps, step)['completed_steps'])
                            confirm_stop()
                            break
                        continue
                    if program_action == 'learned_action' and block_arrival and block_arrival[0] == step:
                        queue_learned_block(definition['action_block'], block_arrival[1], learned_program=True)
                        block_arrival = None
                        continue
                    if program_action == 'speak':
                        capture_ns = node.get_clock().now().nanoseconds
                        action_id, feedback = program_speak(program_args[0], capture_ns, wait_for_completion=True)
                        if feedback.get('verified') is True:
                            confirm_program_step('verified_speech', program_args[0], capture_ns,
                                                 receipt_action_id=action_id)
                            step += 1
                            if step > len(steps):
                                result.update(status='completed_by_stage_confirmation',
                                              confirmed_steps=memory.working_memory(steps, step)['completed_steps'])
                                break
                            continue
                        previous_feedback = {'tool': 'speak', 'action_id': action_id, **feedback}
                        if board_receipts:
                            result.update(status='blocked', step=step, error='原厂播报未确认完成',
                                          feedback=previous_feedback)
                            break
                        reobserve_step = step
                if board_receipts and program_action == 'ask_user':
                    result.update(status='blocked', step=step, error='交接缺少本次可核验的现场证据')
                    break
                if program_action == 'ask_user':
                    confirmation, prompt = program_args
                    program_handoffs.add(step)
                    if not state['stopped']:
                        print(json.dumps({'event': 'handoff_wait', 'step': step,
                                         'detail': '等待本次交接站位停稳'}, ensure_ascii=False), flush=True)
                        robot.wait_until_still(factory_terminal=True, timeout=None)
                        continue
                    if not state['holding']:
                        result.update(status='blocked', step=step, error='本次交接未收到有效持位回执', upper_hold=hold)
                        break
                    watch_hold(True)
                    capture_ns = node.get_clock().now().nanoseconds
                    target = steps[step - 1]['target']
                    message = prompt.replace('{target}', target)
                    state = {'moving': body.is_moving, 'fallen': body.is_fallen, 'upper_control': hold}
                    image = robot.handoff_camera(evidence, capture_ns)
                    memory.observe(step, capture_ns, state, image)
                    _, speech = program_speak(message, capture_ns, wait_for_completion=False)
                    if speech.get('accepted') is not True:
                        message += ' 原厂播报入队未确认，请按工作台提示完成交接。'
                    request_id = model.confirm_on_site({'step_number': step, 'confirmation': confirmation,
                        'target': target, 'prompt': message, 'capture_ns': capture_ns,
                        'observation': {'status': 'operator_required', 'robot_state': state,
                                        'attachment_available': image is not None}}, image, evidence)
                    if robot.cancelled():
                        raise InterruptedError('运行已取消')
                    hold = confirmed_handoff_state(request_id)
                    reason = ('现场确认已松手、挂稳并让开。' if confirmation == 'pickup' else
                              '现场确认已取走物品并完成交付。')
                    confirm_program_step('operator_confirmation', reason, capture_ns,
                                         request_id=request_id, upper_hold=hold, target=target,
                                         confirmation=confirmation,
                                         confirmed_ns=node.get_clock().now().nanoseconds)
                    carry(confirmation == 'pickup')
                    step += 1
                    previous_feedback = None
                    if step > len(steps):
                        result['status'] = 'completed_by_stage_confirmation'
                        result['confirmed_steps'] = memory.working_memory(steps, step)['completed_steps']
                        terminal_arrival = result.get('feedback') or {}
                        if terminal_arrival.get('stop_confirmed') is True:
                            result.update(stop_confirmed=True, stopped_ns=terminal_arrival['stopped_ns'])
                        break
                    continue
                if program_action == 'verify_evidence':
                    handoff = definition.get('handoff_kind') or (
                        'pickup' if definition.get('operator_handoff_confirmation') else None)
                    if not state['stopped']:
                        robot.wait_until_still(factory_terminal=True, timeout=None)
                        continue
                    if handoff and not state['holding']:
                        result.update(status='blocked', step=step, error='本次交接未收到有效持位回执', upper_hold=hold)
                        break
                    if handoff:
                        watch_hold(True)
                    target, checks = definition['target'], definition['evidence_checks']
                    if observation is None:
                        capture_ns = max(after_ns, node.get_clock().now().nanoseconds)
                    prompt_for_evidence(definition, capture_ns)
                    if observation is None:
                        observation = observe_perception(checks, target, capture_ns, handoff=handoff)
                        memory.write(evidence / 'perception-evidence.json', observation, writer=write_json)
                    confirmed_by = 'board_operation_evidence' if operation_receipt else 'board_perception'
                    receipt = {'evidence': observation, **(operation_receipt or {})}
                    reason = ('板载模型已用动作后新观测核验实际效果' if operation_receipt
                              else '本次板载模型已核验步骤所需事实')
                    if not observation['verified']:
                        if operation_receipt and observation.get('status') == 'mismatch':
                            fail_operation(f"现场观测未达到操作完成条件：{definition['success_condition']}",
                                           capture_ns, observation)
                            break
                        if board_receipts:
                            if observation['status'] == 'unknown' and resampled_step != step:
                                latest = max((row['capture_ns'] for row in observation['receipts']
                                              if 'capture_ns' in row), default=None)
                                if latest is not None:
                                    resampled_step = step
                                    last_observation_ns = max(last_observation_ns, latest + 1)
                                    continue
                            expected = {name: value for check in checks for name, value in check['facts'].items()}
                            missing = [name for name, value in expected.items()
                                       if observation['facts'].get(name) != value]
                            details = observation.get('error') or '、'.join(missing)
                            condition = definition['success_condition']
                            error = f'现场证据未确认：{condition}' + (f'（{details}）' if details else '')
                            result.update(status='blocked', step=step, error=error,
                                          perception=observation)
                            break
                        resolver = getattr(model, 'resolve_perception_exception', None)
                        if resolver is None:
                            result.update(status='blocked', step=step, error='缺少板载感知证据和异常处理入口',
                                          perception=observation)
                            break
                        if limit is not None and decision_count >= limit:
                            result.update(status='decision_budget_exhausted', step=step, perception=observation)
                            break
                        decision_count += 1
                        result['codex_decisions'] += 1
                        image = None
                        if handoff or operation_receipt:
                            try:
                                image = robot.handoff_camera(evidence, node.get_clock().now().nanoseconds)
                            except OSError as error:
                                memory.errors[str((evidence / 'current-handoff-left.jpg').relative_to(run))] = str(error)
                        resolution = resolver({'run_id': run.name, 'step_number': step, 'target': target,
                            'success_condition': definition['success_condition'], 'checks': checks,
                            'evidence': observation, **(operation_receipt or {})},
                            image, evidence)
                        memory.write(evidence / 'perception-resolution.json', resolution, writer=write_json)
                        if resolution['action'] == 'observe_again':
                            if operation_receipt:
                                observed = [row['capture_ns'] for row in observation['receipts'] if 'capture_ns' in row]
                                if observed:
                                    last_observation_ns = max(last_observation_ns, max(observed) + 1)
                            continue
                        if resolution['action'] == 'stop':
                            result.update(status='stopped_by_dialogue', step=step, reason=resolution['reason'])
                            confirm_stop()
                            break
                        confirmation = handoff or 'verification'
                        prompt = f"请确认：{definition['success_condition']}。{resolution['reason']}"
                        _, speech = program_speak(prompt, node.get_clock().now().nanoseconds,
                                                  wait_for_completion=False)
                        if speech.get('accepted') is not True:
                            prompt += ' 原厂播报入队未确认，请查看工作台提示。'
                        request_id = model.confirm_on_site({'step_number': step, 'confirmation': confirmation,
                            'target': target, 'prompt': prompt,
                            'observation': observation, 'capture_ns': capture_ns}, image, evidence)
                        confirmed_by = 'operator_confirmation'
                        receipt.update(request_id=request_id, confirmation=confirmation)
                        reason = '异常处理后，现场人员确认了本次步骤结果'
                    if robot.cancelled():
                        raise InterruptedError('运行已取消')
                    if confirmed_by == 'operator_confirmation':
                        confirmed_handoff_state(receipt['request_id'], require_hold=bool(handoff))
                    else:
                        stopped_body, hold = handoff_state(require_hold=bool(handoff))
                        if not stopped_body or (handoff and not holding(hold)):
                            continue
                    evidence_ns = observation.get('evidence_ns') if confirmed_by != 'operator_confirmation' else None
                    confirm_program_step(confirmed_by, reason, evidence_ns or capture_ns, target=target, **receipt)
                    operation_receipt = None
                    if handoff:
                        carry(handoff == 'pickup')
                    step += 1
                    previous_feedback = None
                    if step > len(steps):
                        result.update(status='completed_by_stage_confirmation',
                                      confirmed_steps=memory.working_memory(steps, step)['completed_steps'])
                        confirm_stop()
                        break
                    continue
                if board_receipts and not (mapped_step and program_action == 'navigate'):
                    reason = (program_args[0] if program_action == 'ask_codex' else
                              '本步缺少可执行的工具绑定或原厂回执')
                    result.update(status='blocked', step=step, error=reason)
                    break
                if mapped_step:
                    goals = map_progress.goals(step)
                    if not goals:
                        raise ValueError('本导航阶段缺少地图路线')
                    map_id = mapped_data['map']['map_id']
                    if not execute:
                        preview = {'status': 'map_route_preview', 'map_id': map_id, 'stage_goals': goals,
                                   'stages': mapped_data['stages'],
                                   'adaptive_stops': site_bound,
                                   'motion_commands_sent': False}
                        write_json(evidence / 'map-route-preview.json', preview)
                        result.update(preview)
                        break
                    if site_bound and 'native_files' in mapped_data['map']:
                        mapped_navigation.wait_for_navigation_data(mapped_navigation.require_bound_base)
                    elif mapped_navigation.current_map() != map_id:
                        raise LocalizationUnavailable('原厂当前地图已改变')
                    if absolute_map_route:
                        try:
                            pose = mapped_navigation.localized_pose()
                        except LocalizationUnavailable:
                            pose = None
                        if pose and pose['stamp_ns'] <= after_ns:
                            pose = None
                    else:
                        pose = mapped_navigation.wait_localized_pose(after_ns=after_ns)
                    capture_ns = pose['stamp_ns'] if pose else node.get_clock().now().nanoseconds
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
                    mapped_pose = [pose[k] for k in ('x', 'y', 'yaw')] if pose else None
                    stage_context = map_progress.assess(step, steps[step - 1], capture_ns, mapped_pose)
                    write_json(evidence / 'stage-check.json', stage_context)
                else:
                    if not camera_ready:
                        ensure_camera(run, cancelled=robot.cancelled, allow_recovery=execute)
                        camera_ready = True
                    observation = evidence / "rgbd.npz"
                    if execute and (upper_used or skills.upper_status().get('holding')):
                        robot.observe(observation, after_ns=after_ns, timeout=None)
                    else:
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
                    if current is not None and execute:
                        try:
                            x, y, yaw = robot.pose()
                        except RuntimeError:
                            current["odometry"] = None
                        else:
                            current["odometry"] = {"x_m": x, "y_m": y, "yaw_rad": yaw}
                    if upper_io and (upper_used or steps[step - 1]['kind'] == 'operation'):
                        if current is None:
                            current = {}
                        upper = upper_io('observe')
                        joint = upper.get('joint_feedback') or {}
                        current.update(upper_joint_rad=joint.get('positions_rad') if upper.get('upper_ready') else None,
                                       joint_feedback=joint.get('joints'), upper_ready=upper.get('upper_ready', False),
                                       upper_feedback_source=joint.get('source'),
                                       upper_feedback_error=upper.get('joint_error') or upper.get('error'),
                                       upper_control=upper.get('upper_hold'))
                    elif current is not None:
                        current['upper_control'] = skills.upper_status()
                        current.update(upper_joint_rad=None, joint_feedback=None)
                        try:
                            joints = robot.fresh(JOINT, .2).joints
                        except RuntimeError:
                            pass
                        else:
                            current["upper_joint_rad"] = {row.name: row.position for row in joints
                                                          if row.name in LIMITS and math.isfinite(row.position)}
                            current['joint_feedback'] = {
                                row.name: {key: value if math.isfinite(value) else None
                                           for key in ('position', 'velocity', 'effort')
                                           if isinstance(value := getattr(row, key, None), (int, float))}
                                for row in joints}
                    if current and current.get('joint_feedback'):
                        current['joint_feedback_units'] = {'position': 'rad', 'velocity': 'rad/s', 'effort': 'Nm joint feedback, not hand contact force'}
                    if native_waypoints and origin is not None:
                        current = current or {}
                        current["navigation_at_image"] = observation_navigation_context(origin, previous_navigation, step)
                    memory.observe(step, capture_ns, current, evidence / 'current-rgb.png')
                    scene_memory.begin(step, 0, steps[step - 1])
                last_observation_ns = capture_ns
                if mapped_step:
                    memory.confirm(step, stage_context)
                    memory.working_memory(steps, step)
                    print(json.dumps({'event': 'stage_check', 'step': step, **stage_context}, ensure_ascii=False), flush=True)
                    if robot.cancelled():
                        raise InterruptedError('运行已取消')
                    anchor = map_progress.next(step)

                    def map_decision_step():
                        following = steps[step] if step < len(steps) else None
                        return {**steps[step - 1], 'task_context': {
                            **learned_action_context(data, step), 'goal': task['goal'],
                            **({'program_exception': program_args[0]} if program_action == 'ask_codex' else {}),
                            'next_step': {key: following[key] for key in ('action', 'target', 'success_condition')}
                            if following else None}}

                    ask_map = program_action == 'ask_codex' and approved_map_step != step
                    if not board_receipts and choose_map_action and (
                            (not semantic_map_stops and approved_map_step != step) or ask_map):
                        if ask_map:
                            if limit is not None and decision_count >= limit:
                                result['status'] = 'decision_budget_exhausted'
                                break
                            decision_count += 1
                            result['codex_decisions'] += 1
                        choice = choose_map_action(current, map_decision_step(), anchor, previous_feedback, evidence)
                        memory.write(evidence / "map-dialogue-decision.json", choice)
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

                        def waiting_for_stop(reason):
                            if selection.get('path_wait') != reason:
                                selection['path_wait'] = reason
                                memory.write(evidence / 'map-stop-selection.json', selection)

                        def choose_stop(candidates):
                            if program:
                                result['codex_decisions'] += 1
                            memory.write(evidence / 'map-stop-selection.json', selection)
                            return choose_map_stop({**current, 'map_id': map_id, 'version': selection['version']},
                                                   map_decision_step(), anchor, candidates, evidence)

                        def select_stop():
                            try:
                                return mapped_navigation.select_learned_stop(
                                    anchor, selection, preflight_nominal=not semantic_map_stops,
                                    taught_area=taught_area,
                                    accept_footprint_path=follow_checked_path,
                                    choose_stop=choose_stop if semantic_map_stops and choose_map_stop
                                    and not program and anchor.get('role') != 'passage'
                                    and not (anchor.get('required_passage') or anchor.get('exact_station')) else None)
                            except LearnedStopOccupied as error:
                                raise MapCostmapUnavailable(str(error)) from error

                        try:
                            selected = mapped_navigation.wait_for_navigation_data(select_stop, waiting_for_stop)
                            selection.pop('path_wait', None)
                        finally:
                            memory.write(evidence / 'map-stop-selection.json', selection)
                    decision = map_progress.decision(step, steps[step - 1], data['session_id'], data['version'],
                                                     selected_goal=selected)
                else:
                    if program:
                        if limit is not None and decision_count >= limit:
                            result['status'] = 'decision_budget_exhausted'
                            break
                        decision_count += 1
                        result['codex_decisions'] += 1
                    current_step = steps[step - 1]
                    next_nav = step + int(current_step['kind'] == 'operation' and step < len(steps)
                                          and steps[step]['kind'] == 'interaction')
                    next_saved_route = (next_nav - step + 1 if map_progress and next_nav < len(steps)
                                        and steps[next_nav]['kind'] == 'navigation'
                                        and map_progress.goals(next_nav + 1) else 0)
                    stage_context = {'assessment_mode': 'decision', 'stage_number': step, 'capture_ns': capture_ns,
                                     'contract': current_step.get('stage', {}), 'stage_kind': current_step['kind'],
                                     'remaining_route': current_step.get('route', []),
                                     'grounding_keywords': grounding_keywords['steps'][step - 1]['keywords']}
                    if program_action == 'ask_codex':
                        stage_context['program_exception'] = program_args[0]
                    handoff_view = None
                    if next_saved_route and (step in handoff_steps or step + 1 in handoff_steps):
                        stage_context['operator_handoff_confirmation'] = True
                        handoff_view = robot.handoff_camera(evidence, capture_ns)
                    decision = decide_step(package, observation, step, evidence, model, current=current,
                                       interfaces=inventory, feedback=previous_feedback, native_waypoints=native_waypoints,
                                       navigation_grid=navigation_grid,
                                       navigation_radius=native_navigation.decision_radius() if native_navigation else None,
                                       navigation_history=navigation_history, stage_context=stage_context,
                                       working_memory=memory.working_memory(steps, step),
                                       scene_memory=scene_memory.context(current, capture_ns),
                                       goal_check_enabled=goal_check_enabled, task_data=data,
                                       next_saved_route=next_saved_route, handoff_view=handoff_view)
                    scene_memory.observe(evidence / 'current-rgb.png', capture_ns, current,
                                         decision.get('scene_observation') or {})
                    scene_memory.record_plan(decision, current)
                pending_actions.extend(decision.get('followups', ()))
            decision["capture_ns"] = capture_ns
            decision['step'] = step
            decision['action_id'] = memory.plan(step, decision, capture_ns)
            write_json(evidence / "decision.json", decision)
            print(json.dumps({"event": "decision", **decision}, ensure_ascii=False), flush=True)
            result.update(decision, decision_count=decision_count)
            if robot.cancelled():
                raise InterruptedError("运行已取消")
            if not execute:
                memory.not_dispatched(decision['action_id'], 'preview_only')
                break
            action = decision["action_candidate"]
            binding = decision.get('navigation_binding')
            if binding and binding['status'] != 'ready':
                pending_actions.clear()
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
                interval = decision['parameters'].get('reobserve_after_s')
                if interval is not None:
                    end = time.monotonic() + interval
                    while time.monotonic() < end:
                        if robot.cancelled():
                            raise InterruptedError("运行已取消")
                        robot.spin(min(.2, end - time.monotonic()))
                    continue
                if ((current or {}).get('upper_control') or {}).get('holding'):
                    continue
                break
            if action == "confirm_step":
                if step in program_handoffs:
                    memory.not_dispatched(decision['action_id'], 'handoff_requires_operator_confirmation')
                    pending_actions.clear()
                    continue
                if upper_peer and decision.get('approve_next_route') and step in handoff_steps:
                    hold = (upper_io('observe').get('upper_hold') or {})
                    if hold.get('holding') is not True or hold.get('fault'):
                        memory.not_dispatched(decision['action_id'], 'handoff_hold_unconfirmed')
                        pending_actions.clear()
                        message = '运控未确认持续持位，等待本步骤重新观察'
                        print(json.dumps({'event': 'handoff_wait', 'step': step, 'detail': message},
                                         ensure_ascii=False), flush=True)
                        continue
                memory.not_dispatched(decision['action_id'], 'step_confirmed_by_action_decision')
                confirmation = {'exit_confirmed': True, 'capture_ns': capture_ns,
                                'source': 'action_decision', 'reason': decision['reason'],
                                'decision_id': decision['action_id'],
                                'available_execution_ids': [row['id'] for row in memory.context(step)['executed']]}
                if queued and previous_feedback is not None:
                    confirmation['receipt_action_id'] = previous_feedback['action_id']
                memory.confirm(step, confirmation)
                print(json.dumps({'event': 'step_completed', 'step': step, **confirmation}, ensure_ascii=False), flush=True)
                step += 1
                if decision.get('approve_next_route'):
                    approved_map_step = step
                previous_feedback = None
                result.update(status='step_completed', step=step - 1)
                if step > len(steps):
                    result['status'] = 'completed_by_decision_confirmation'
                    result['confirmed_steps'] = memory.working_memory(steps, step)['completed_steps']
                    break
                continue
            action_id = decision['action_id']
            memory.start(action_id, node.get_clock().now().nanoseconds)
            brain_motion = action in ('navigate_to_stop', 'move_base', 'body_level', 'set_motion_mode', 'transform')
            if brain_motion:
                motion_scope = {'action_id': action_id, 'tool': action}
                memory.write(run / 'brain-motion.json', motion_scope)
                print(json.dumps({'event': 'brain_motion_scope', **motion_scope}), flush=True)
            try:
                if action == "navigate_to_stop":
                    if goal := decision.get('mapped_goal'):
                        if follow_checked_path:
                            goal = {**goal, 'follow_checked_path': True}
                        validate_pose = None
                        if not site_bound and (choose_map_action or semantic_map_stops):
                            from .t1_map_extension import PoseSample, same_pose_solution

                            reference = PoseSample(**pose)

                            def validate_pose(sample):
                                if not same_pose_solution(reference, PoseSample(**sample)):
                                    raise LocalizationUnavailable("定位解与本轮观测不一致")
                        if site_bound:
                            def before_dispatch():
                                def waiting_for_body(reason):
                                    print(json.dumps({'event': 'navigation_progress', 'step': step,
                                                      'navigation_phase': 'waiting_for_body_state', 'path_wait': reason},
                                                     ensure_ascii=False), flush=True)

                                wait_for_navigation_body(robot, waiting_for_body)
                                if carrying and not holding(program_hold()):
                                    raise RuntimeError('带载导航前运控未确认有效持位，已保留本趟交接回执')

                            navigation_progress = None

                            def report_navigation_feedback(update):
                                nonlocal navigation_progress
                                latest = {key: update[key] for key in ('source', 'navigation_phase', 'path_wait',
                                          'factory_state', 'factory_description', 'stop_confirmed') if key in update}
                                controller = update.get('controller_result', {})
                                if goal_uuid := controller.get('goal_uuid'):
                                    latest['goal_uuid'] = goal_uuid
                                    if goal_uuid != motion_scope.get('goal_uuid'):
                                        motion_scope.update(goal_uuid=goal_uuid, stop_confirmed=False)
                                        memory.write(run / 'brain-motion.json', motion_scope)
                                        print(json.dumps({'event': 'brain_motion_scope', **motion_scope}), flush=True)
                                lines = controller.get('navigation_log', {}).get('lines', [])
                                if lines:
                                    latest['controller_log'] = lines[-1][:300]
                                if latest != navigation_progress:
                                    navigation_progress = latest
                                    memory.write(evidence / 'navigation-progress.json', update, writer=write_json)
                                    event = {'event': 'navigation_progress', 'step': step, **latest}
                                    print(json.dumps(event, ensure_ascii=False), flush=True)

                            reference_path = reference_routes.get(goal.get('anchor_id', goal['id']))
                            feedback = mapped_navigation.navigate(goal, origin,
                                before_dispatch=before_dispatch, learned_stop=True,
                                on_feedback=report_navigation_feedback,
                                **({'reference_path': reference_path} if reference_path is not None else {}))
                        else:
                            feedback = mapped_navigation.navigate(goal, origin, validate_pose=validate_pose)
                    else:
                        feedback = native_navigation.navigate(decision["parameters"], capture_ns, origin)
                elif upper_io and action in UPPER_TOOLS:
                    upper_used = True
                    feedback = upper_io('dispatch', tool=action, parameters=decision['parameters'])
                    upper_motion_frames = max(upper_motion_frames, feedback.get('motion_frames', 0))
                else:
                    feedback = skills.dispatch(action, decision["parameters"])
            except LearnedStopOccupied as error:
                pending_actions.clear()
                approved_map_step = None
                rejected_at = node.get_clock().now().nanoseconds
                previous_feedback = {'tool': action, 'verified': False, 'dispatched': False, 'error': str(error),
                                     'observe_after_ns': rejected_at}
                memory.finish(action_id, previous_feedback, rejected_at, status='not_dispatched')
                memory.write(evidence / 'motion-feedback.json', previous_feedback, writer=write_json)
                if decision['mapped_goal'].get('required_passage') or decision['mapped_goal'].get('exact_station'):
                    print(json.dumps({'event': 'navigation_progress', 'step': step,
                                     'navigation_phase': 'waiting_for_clear_path', 'path_wait': str(error)},
                                     ensure_ascii=False), flush=True)
                result.update(status='reselecting_map_stop', feedback=previous_feedback)
                continue
            except ObstacleCheckError as error:
                feedback = {"verified": False, "tool": action, "blocked_by_factory_obstacle_check": error.detail,
                            "attempted_parameters": decision["parameters"]}
            except (TypeError, ValueError, RuntimeError, OSError, AssertionError) as error:
                unknown = {'tool': action, 'verified': False, 'outcome': 'unknown', 'error': str(error)}
                memory.finish(action_id, unknown, node.get_clock().now().nanoseconds, 'interrupted_outcome_unknown')
                memory.write(evidence / 'motion-feedback.json', unknown, writer=write_json)
                raise
            ended_ns = node.get_clock().now().nanoseconds
            if brain_motion and feedback.get('stop_confirmed') is True:
                motion_scope.update(stop_confirmed=True, stopped_ns=feedback['stopped_ns'])
                memory.write(run / 'brain-motion.json', motion_scope)
                print(json.dumps({'event': 'brain_motion_scope', **motion_scope}), flush=True)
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
                if not robot.cancelled():
                    mapped_goal_accepted = map_progress.accept(step, decision['mapped_goal'], feedback)
                memory.write(run/'map-route-progress.json',{'map_id':mapped_data['map']['map_id'],
                    'indexes':map_progress.index,'receipts':map_progress.receipts})
            memory.finish(action_id, feedback, ended_ns)
            memory.working_memory(steps, step)
            previous_feedback = feedback
            if feedback.get('verified') is not True:
                pending_actions.clear()
            if action in UPPER_TOOLS:
                result['feedback'] = feedback
            if action == "navigate_to_stop" and "goal_map" in feedback:
                previous_navigation = {"step": step, "feedback": feedback}
                navigation_history.record(step, decision, feedback)
                memory.write(run / "navigation-history.json", navigation_history.entries)
            memory.write(evidence / "motion-feedback.json", feedback, writer=write_json)
            print(json.dumps({"event": "motion_feedback", "step": step, **feedback}, ensure_ascii=False), flush=True)
            if feedback.get('upper_execution_failed'):
                result.update(status='blocked', feedback=feedback, error=feedback['error'])
                break
            if choose_map_action and robot.cancelled():
                result.update(status="cancelled", feedback=feedback, step=step)
                if feedback.get("stop_confirmed") is True and feedback.get("stopped_ns"):
                    result.update(stop_confirmed=True, stopped_ns=feedback["stopped_ns"])
                else:
                    confirm_stop()
                break
            if (decision.get('learned_program') and not pending_actions and feedback.get('verified') is True):
                if step + 1 in program_handoffs and feedback.get('holding') is True:
                    watch_hold(True)
                if 'after_action' in steps[step - 1]:
                    operation_receipt = {'receipt_action_id': action_id, 'operation_ended_ns': ended_ns}
                    continue
                condition = steps[step - 1]['success_condition']
                if (steps[step - 1].get('action_completion') != 'tool_receipt'
                        and verified_action_conditions.get(str(step)) != condition):
                    previous_feedback = {**feedback, 'stage_outcome_unverified': True,
                                         'success_condition': condition}
                    reobserve_step = step
                    continue
                confirm_program_step('verified_learned_action', '运控回执已核验示教动作参数',
                                     ended_ns, receipt_action_id=action_id)
                step += 1
                if step > len(steps):
                    result.update(status='completed_by_stage_confirmation',
                                  confirmed_steps=memory.working_memory(steps, step)['completed_steps'])
                    break
                continue
            if decision.get('mapped_goal'):
                if not mapped_goal_accepted:
                    result.update(status='failed', feedback=feedback, error='原厂回执未确认本次地图目标到位，已保留回执')
                    break
                if map_progress.complete(step):
                    nominal_goal = map_progress.goals(step)[-1]
                    last_observation_ns = max(last_observation_ns, feedback['observe_after_ns'])
                    arrival = map_progress.assess(step, steps[step - 1],
                                                  feedback.get('arrival_stamp_ns', feedback['stopped_ns']))
                    memory.write(evidence / 'stage-check.json', arrival)
                    memory.confirm(step, arrival)
                    print(json.dumps({'event': 'stage_check', 'step': step, **arrival}, ensure_ascii=False), flush=True)
                    result.update(status='stage_completed', step=step, feedback=feedback)
                    step += 1
                    previous_feedback = None
                    if step > len(steps):
                        result['status'] = 'completed_by_stage_confirmation'
                        result['confirmed_steps'] = memory.working_memory(steps, step)['completed_steps']
                        if feedback.get('stop_confirmed') is True:
                            result.update(stop_confirmed=True, stopped_ns=feedback['stopped_ns'])
                        break
                    definition = steps[step - 1]
                    block = definition.get('action_block')
                    if (block and definition['kind'] == 'operation' and block['trigger'] == 'verified_map_stop'
                            and decision['mapped_goal'] == nominal_goal and feedback.get('stop_confirmed') is True):
                        if program:
                            block_arrival = (step, action_id)
                        else:
                            queue_learned_block(block, action_id, learned_program=False)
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
            if error.feedback and error.feedback.get('stop_confirmed'):
                result.update(feedback=error.feedback, stop_confirmed=True, stopped_ns=error.feedback['stopped_ns'])
            else:
                confirm_stop()
    except (TypeError, ValueError, RuntimeError, OSError, AssertionError) as error:
        result.update(status="blocked", error=str(error), step=step)
    finally:
        if board_receipts and robot and (robot.motion_frames or upper_used) and result['status'] == 'blocked':
            if result.get('stop_confirmed') is not True:
                cleanup('board_program_stop', confirm_stop)
        cleanup('hold_watch', lambda: carry(False))
        if upper_used or (upper_peer and upper_peer.started):
            try:
                stopped = upper_io('stop')
            except Exception as error:
                stopped = {'status': 'stop_unconfirmed', 'stop_confirmed': False, 'error': str(error)}
            result['upper_stop'] = stopped
            if fault := (stopped.get('upper_hold') or {}).get('fault'):
                result['upper_control_fault'] = fault
            release = stopped.get('upper_release')
            if release is None and stopped.get('stop_confirmed') is not True:
                release = {'released': False, 'error': stopped.get('error') or '未收到运控板上肢收尾回执'}
            if release is not None:
                result['upper_release'] = release
            upper_motion_frames = max(upper_motion_frames, stopped.get('motion_frames', 0))
            if result['status'] == 'cancelled' or result.get('stop_confirmed') is True:
                brain_stopped = result.get('stop_confirmed') is True or robot is None or not robot.motion_frames
                result['brain_stop_confirmed'] = brain_stopped
                result['stop_confirmed'] = brain_stopped and stopped.get('stop_confirmed') is True
                if result['stop_confirmed'] and stopped.get('stopped_ns'):
                    result['stopped_ns'] = max(result.get('stopped_ns') or 0, stopped['stopped_ns'])
            if upper_used and result['status'].startswith('completed') and stopped.get('stop_confirmed') is not True:
                result.update(status='upper_stop_unconfirmed', stop_confirmed=False,
                              error=stopped.get('error') or '未收到运控板停稳回执')
        if skills:
            release = cleanup('upper_release', skills.finish_upper_control) if execute else None
            if 'upper_release' in result.get('cleanup_errors', {}):
                release = {'released': False, 'error': result['cleanup_errors']['upper_release']}
            if release is not None and (not release['released'] or 'upper_release' not in result):
                result['upper_release'] = release
            cleanup('factory_tools', skills.close)
            upper_control = cleanup('upper_control_audit', lambda: skills.upper_status(audit=True)) or {}
            if upper_control.get('fault'):
                result['upper_control_fault'] = upper_control['fault']
        release = result.get('upper_release')
        if hold_fault and not user_cancelled():
            result.update(status='blocked', upper_control_fault=hold_fault,
                          error='运控报告上肢持位中断，任务未完成')
        if program and upper_used and not release and result['status'].startswith('completed'):
            release = {'released': False, 'error': '未收到本趟上肢约束解除回执'}
            result['upper_release'] = release
        if release and not release['released'] and result['status'].startswith('completed'):
            result.update(status='upper_release_unconfirmed', error=release['error'])
        if robot:
            result["motion_commands_sent"] = robot.motion_frames > 0 or upper_motion_frames > 0
            if errors := getattr(robot, 'motion_cleanup_errors', None):
                result.setdefault('cleanup_errors', {}).update(errors)
        if robot and hasattr(robot, 'close_background_feedback'):
            cleanup('feedback', robot.close_background_feedback)
        cleanup('navigation_resources', navigation_resources.close)
        cleanup('ros_node', node.destroy_node)
        cleanup('ros_context', rclpy.shutdown)
        memory.working_memory(steps, step)
        if skills:
            memory.write(run / 'upper-control.json', upper_control)
        if memory.errors:
            result['evidence_errors'] = memory.errors
    return result
