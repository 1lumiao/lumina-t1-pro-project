"""ROS2 sensor, odometry, obstacle check, and MC locomotion interface for T1."""
import math
import threading
import time
from uuid import uuid4

import numpy as np

from .t1_factory_tools import BMS
from .t1_motion_modes import CUSTOM_UPPER, GAITS, WBC
from .t1_rgbd import decode_image, decode_xyz, project_optical_depth
from .t1_teaching_capture import JOINT


IMAGE = "/percep/stereo/right"
HANDOFF_LEFT_IMAGE = '/percep/stereo/left'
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
        raise TimeoutError('等待动作后的新机载画面超时')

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
