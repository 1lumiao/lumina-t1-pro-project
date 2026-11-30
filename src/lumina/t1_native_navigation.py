"""Follow a selected body-relative waypoint using the factory local costmap and controller."""

from contextlib import contextmanager
import json
import math
from threading import Thread
import time
from pathlib import Path
from uuid import uuid4

from .t1_local_grid import plan_local_path

GRID = "/local_costmap/costmap"
FOOTPRINT = "/local_costmap/published_footprint"
NAVIGATION_LOGS = tuple(Path("/robot/persist/log/navigation") / ("navigation." + level)
                        for level in ("WARNING", "ERROR"))
NAVIGATION_RECEIPT_WINDOW_S = 5.


class FactoryNavigationNotReady(RuntimeError):
    """Transport/state was unavailable before submitting a navigation command."""


def navigation_log_marks():
    marks = {}
    for path in NAVIGATION_LOGS:
        try:
            info = path.stat()
            marks[str(path)] = (info.st_ino, info.st_size)
        except OSError:
            marks[str(path)] = None
    return marks


def navigation_log_since(marks):
    lines, errors = [], []
    truncated = False
    for name, marker in marks.items():
        try:
            path = Path(name)
            with path.open("rb") as source:
                info = path.stat()
                offset = marker[1] if marker and marker[0] == info.st_ino and info.st_size >= marker[1] else 0
                # Bound diagnostic input, without affecting controller execution.
                if info.st_size - offset > 65536:
                    offset = info.st_size - 65536
                    truncated = True
                source.seek(offset)
                for line in source.read(65536).decode("utf-8", "replace").splitlines():
                    if line not in lines:
                        lines.append(line)
        except OSError as error:
            errors.append({"path": name, "error": str(error)})
    return {"source": "factory_navigation_logs_during_action", "lines": lines,
            "truncated": truncated, "read_errors": errors}


def stamp_ns(message):
    stamp = message.header.stamp
    return stamp.sec * 1_000_000_000 + stamp.nanosec


def fresh_base_odometry(message, now_ns):
    return (message is not None and message.header.frame_id == "odom" and message.child_frame_id == "base_link"
            and 0 < stamp_ns(message) <= now_ns <= stamp_ns(message) + 1_000_000_000)


def yaw_of(quaternion):
    q = quaternion
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def set_map_goal(goal, transform, forward_m, left_m, yaw_rad):
    heading = yaw_of(transform.rotation)
    c, s = math.cos(heading), math.sin(heading)
    goal.header.frame_id = "map"
    goal.pose.position.x = float(transform.translation.x + c * forward_m - s * left_m)
    goal.pose.position.y = float(transform.translation.y + s * forward_m + c * left_m)
    goal.pose.orientation.z = math.sin((heading + yaw_rad) / 2)
    goal.pose.orientation.w = math.cos((heading + yaw_rad) / 2)


def observation_navigation_context(origin, previous, step_number):
    if origin is None:
        return None
    x, y, yaw = origin.translation.x, origin.translation.y, yaw_of(origin.rotation)
    context = {"pose_at_image_map": {"x_m": x, "y_m": y, "yaw_rad": yaw}}
    if previous is not None:
        feedback = previous["feedback"]
        goal = feedback["goal_map"]
        dx, dy = goal["x_m"] - x, goal["y_m"] - y
        context.update(previous_waypoint_step=previous["step"],
                       waypoint_belongs_to_current_step=previous["step"] == step_number,
                       previous_waypoint_state=feedback.get("factory_state"),
                       remaining_to_previous_waypoint={
                           "forward_m": math.cos(yaw) * dx + math.sin(yaw) * dy,
                           "left_m": -math.sin(yaw) * dx + math.cos(yaw) * dy,
                           "yaw_rad": math.remainder(goal["yaw_rad"] - yaw, math.tau)})
    return context


@contextmanager
def factory_navigation_tf(owner):
    from rclpy import create_node
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.qos import QoSProfile, ReliabilityPolicy
    from tf2_ros import Buffer, TransformListener

    node = create_node('lumina_nav_tf_' + uuid4().hex[:8], context=owner.context,
                       enable_rosout=False, start_parameter_services=False)
    executor = SingleThreadedExecutor(context=owner.context)
    worker = None
    try:
        buffer = Buffer()
        dynamic_qos = QoSProfile(depth=12, reliability=ReliabilityPolicy.BEST_EFFORT)
        listener = TransformListener(buffer, node, qos=dynamic_qos)
        executor.add_node(node)
        worker = Thread(target=executor.spin, name='lumina-navigation-tf', daemon=True)
        worker.start()
        yield buffer
    finally:
        executor.shutdown()
        if worker is not None:
            worker.join()
        node.destroy_node()


class FactoryNavigation:
    def __init__(self, robot, *, resources=None):
        from action_msgs.msg import GoalStatus, GoalStatusArray
        from action_msgs.srv import CancelGoal
        from aimdk_msgs.msg import NaviState
        from aimdk_msgs.srv import SetNaviTask
        from geometry_msgs.msg import PoseStamped
        from nav2_msgs.action import FollowPath
        from rclpy.action import ActionClient
        from rclpy.qos import qos_profile_action_status_default, qos_profile_sensor_data
        from tf2_ros import Buffer, TransformListener
        from unique_identifier_msgs.msg import UUID

        self.robot = robot
        self.state_type, self.task_type = NaviState, SetNaviTask
        self.client = robot.node.create_client(SetNaviTask, "/navi/command")
        self.latest = None
        self.subscription = robot.node.create_subscription(
            NaviState, "/aima/algo/navi/state", self.receive, qos_profile_sensor_data)
        if resources is None:
            self.tf = Buffer()
            self.listener = TransformListener(self.tf, robot.node)
        else:
            self.tf = resources.enter_context(factory_navigation_tf(robot.node))
        self.path_type, self.pose_type, self.goal_status = FollowPath, PoseStamped, GoalStatus
        self.controller = ActionClient(robot.node, FollowPath, "/follow_path")
        self.make_follow_goal_id = lambda: UUID(uuid=list(uuid4().bytes))
        self.follow_goal_id, self.follow_goal_status = None, None
        self.follow_status_subscription = robot.node.create_subscription(
            GoalStatusArray, "/follow_path/_action/status", self.receive_follow_status, qos_profile_action_status_default)
        self.follow_cancel_client = robot.node.create_client(CancelGoal, "/follow_path/_action/cancel_goal")
        self.follow_cancel_type = CancelGoal
        self.follow_result_type = FollowPath.Impl.GetResultService
        self.follow_result_client = robot.node.create_client(self.follow_result_type, "/follow_path/_action/get_result")
        robot.subscribe(GRID, "nav_msgs/msg/OccupancyGrid", qos_profile_sensor_data)
        robot.subscribe(FOOTPRINT, "geometry_msgs/msg/PolygonStamped", qos_profile_sensor_data)

    def receive(self, message):
        self.latest = (message, time.monotonic())

    def receive_follow_status(self, message):
        if self.follow_goal_id is None:
            return
        expected = bytes(self.follow_goal_id.uuid)
        for update in message.status_list:
            if bytes(update.goal_info.goal_id.uuid) == expected:
                self.follow_goal_status = update.status
                break

    def cancel_follow_goal(self, goal_id):
        if not self.follow_cancel_client.service_is_ready():
            return None
        request = self.follow_cancel_type.Request()
        request.goal_info.goal_id = goal_id
        return self.follow_cancel_client.call_async(request)

    def read_follow_result(self, goal_id):
        if not self.follow_result_client.service_is_ready():
            return None
        request = self.follow_result_type.Request()
        request.goal_id = goal_id
        return self.follow_result_client.call_async(request)

    def stop_follow_goal(self, goal_uuid, *, on_state=None):
        """Recover a recorded FollowPath action after its owning process exited."""
        uuid_bytes = bytes.fromhex(goal_uuid)
        if len(uuid_bytes) != 16 or not any(uuid_bytes):
            raise ValueError('原厂 FollowPath 停止恢复需要本次非零动作 UUID')
        goal_id = self.make_follow_goal_id()
        goal_id.uuid = list(uuid_bytes)
        self.follow_goal_id, self.follow_goal_status = goal_id, None
        terminal = (self.goal_status.STATUS_SUCCEEDED, self.goal_status.STATUS_CANCELED,
                    self.goal_status.STATUS_ABORTED)
        feedback = dict(goal_uuid=uuid_bytes.hex(), stop_confirmed=False, cancel_requested=True,
                        cancel_sent=False, cancel_accepted=None)

        def report(phase, **changes):
            feedback.update(navigation_phase=phase, **changes)
            if on_state:
                try:
                    on_state(feedback.copy())
                except (OSError, RuntimeError) as error:
                    feedback['progress_error'] = str(error)

        report('recovering_owned_follow_stop')
        result, cancel, cancel_reply = None, None, None
        cancel_sent_at = None
        while True:
            status = self.follow_goal_status
            stage = 'factory_action_status'
            if status not in terminal:
                try:
                    if result is None:
                        result = self.read_follow_result(goal_id)
                    if result is not None and result.done():
                        response = result.result()
                        if response is not None:
                            status, stage = response.status, 'factory_action_result'
                        else:
                            result = None
                except (OSError, RuntimeError) as error:
                    result = None
                    feedback['last_transport_error'] = str(error)
            try:
                if (cancel is not None and not cancel.done() and status not in terminal
                        and self.follow_goal_status != getattr(self.goal_status, 'STATUS_CANCELING', 3)
                        and time.monotonic() - cancel_sent_at >= NAVIGATION_RECEIPT_WINDOW_S):
                    cancel.cancel()
                    cancel = None
                if cancel is None and status not in terminal:
                    cancel = self.cancel_follow_goal(goal_id)
                    feedback['cancel_sent'] = cancel is not None
                    cancel_sent_at = time.monotonic()
                if cancel is not None and cancel_reply is None and cancel.done():
                    cancel_reply = cancel.result()
                    if cancel_reply is None:
                        cancel = None
                    else:
                        code = cancel_reply.return_code
                        report('waiting_for_follow_cancel', cancel_return_code=code,
                               cancel_accepted=code == 0 and bool(cancel_reply.goals_canceling))
            except (OSError, RuntimeError) as error:
                cancel = None
                feedback['last_transport_error'] = str(error)
            if status in terminal:
                report('settling', action_status=int(status), terminal_receipt_source=stage)
                _, stopped = self.robot.wait_until_still(factory_terminal=True, confirm_cancel=True, timeout=None,
                    **({'on_wait': lambda reason: report('waiting_for_stop_feedback', path_wait=reason)} if on_state else {}))
                report('settling', stop_confirmed=True, stopped_ns=stopped, path_wait=None)
                return feedback
            if (status == self.goal_status.STATUS_UNKNOWN and cancel_reply is not None
                    and cancel_reply.return_code == self.follow_cancel_type.Response.ERROR_UNKNOWN_GOAL_ID):
                report('follow_stop_unconfirmed', reason='owned_goal_unknown')
                return feedback
            try:
                self.robot.spin(.05)
            except (OSError, RuntimeError) as error:
                feedback['last_transport_error'] = str(error)
                time.sleep(.05)

    def request(self, command):
        import rclpy

        if not self.client.wait_for_service(timeout_sec=2.):
            raise FactoryNavigationNotReady("原厂导航服务未就绪")
        command.header.header.stamp = self.robot.node.get_clock().now().to_msg()
        future = self.client.call_async(command)
        from .t1_visual_runtime import wait_for_future
        wait_for_future(self.robot, future, NAVIGATION_RECEIPT_WINDOW_S)
        response = future.result() if future.done() else None
        if response is None:
            raise RuntimeError("原厂导航服务回执超时")
        receipt = response.response
        return receipt.header.code == 0 and receipt.status.value in (0, 1), receipt.message

    def wait_idle(self, *, timeout=18., require_odom=False, allow_missing_map_tf=False):
        states = self.state_type
        deadline = time.monotonic() + timeout
        waking = False
        while time.monotonic() < deadline:
            if self.robot.cancelled():
                raise InterruptedError("运行已取消")
            latest = self.latest
            if (latest is None or time.monotonic() - latest[1] > 5.
                    or (require_odom and not fresh_base_odometry(
                        self.robot.latest.get("/odom", (None, 0))[0], self.robot.node.get_clock().now().nanoseconds))):
                self.robot.spin(.08)
                continue
            state = latest[0]
            if state.state in (states.NAVI_STATE_IDLE, states.NAVI_STATE_ARRIVED,
                               states.NAVI_STATE_FAILED, states.NAVI_STATE_CANCELED):
                return
            # Starting localization supplies the transform needed by navigation.
            if (allow_missing_map_tf and state.state == states.NAVI_STATE_INIT_FAIL
                    and state.description.strip() == "Initialization failed: missing map tf"):
                return
            if state.state == states.NAVI_STATE_LOW_POWER and state.description.startswith("Startup:"):
                if not waking:
                    command = self.task_type.Request()
                    command.action = command.LOWPOWER_CANCEL
                    accepted, detail = self.request(command)
                    if not accepted:
                        raise RuntimeError(f"原厂导航启动失败：{detail}")
                    waking = True
            elif state.state != states.NAVI_STATE_INITING:
                raise RuntimeError(f"原厂导航未就绪：{state.description}")
            self.robot.spin(.08)
        detail = self.latest[0].description if require_odom and self.latest else ""
        raise FactoryNavigationNotReady("等待原厂导航进入待命状态超时" + (f" · {detail}" if detail else ""))

    def capture_origin(self, capture_ns, *, wait_seconds=0.):
        from rclpy.time import Time
        from tf2_ros import TransformException

        deadline = time.monotonic() + wait_seconds
        while True:
            try:
                origin = self.tf.lookup_transform("map", "base_link", Time(nanoseconds=capture_ns)).transform
                self.last_origin_error = None
                return origin
            except TransformException as error:
                self.last_origin_error = str(error)
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                return None
            if self.robot.cancelled():
                raise InterruptedError("运行已取消")
            # RGB-D and TF use separate callbacks. Drain the already arriving
            # factory transforms before inference, while this image is fresh.
            # A blocking tf timeout would not service our single-threaded node.
            self.robot.spin(min(.02, remaining))

    def decision_grid(self, capture_ns, origin):
        if origin is None:
            return None
        try:
            grid = self.robot.fresh(GRID, 1.)
        except RuntimeError:
            return None
        offset_ns = stamp_ns(grid) - capture_ns
        if grid.header.frame_id != "map" or abs(offset_ns) > 1_000_000_000:
            return None
        pose = origin.translation.x, origin.translation.y, yaw_of(origin.rotation)
        return grid, pose, round(offset_ns / 1_000_000)

    def decision_radius(self):
        try:
            footprint = self.robot.fresh(FOOTPRINT, 1.)
        except RuntimeError:
            return None
        base = self.capture_origin(stamp_ns(footprint))
        if base is None or footprint.header.frame_id != "map" or not footprint.polygon.points:
            return None
        radius = max(math.hypot(p.x - base.translation.x, p.y - base.translation.y)
                     for p in footprint.polygon.points)
        return radius if math.isfinite(radius) and radius > 0 else None

    def snapshot(self, after_ns):
        deadline = time.monotonic() + 3.
        while time.monotonic() < deadline:
            if self.robot.cancelled():
                raise InterruptedError("运行已取消")
            self.robot.spin(.05)
            try:
                grid = self.robot.fresh(GRID, 1.)
                footprint = self.robot.fresh(FOOTPRINT, 1.)
            except RuntimeError:
                continue
            grid_ns = stamp_ns(grid)
            if (grid_ns <= after_ns or self.robot.node.get_clock().now().nanoseconds - grid_ns > 1_000_000_000
                    or grid.header.frame_id != "map" or footprint.header.frame_id != grid.header.frame_id):
                continue
            base = self.capture_origin(grid_ns)
            footprint_base = self.capture_origin(stamp_ns(footprint))
            if base is None or footprint_base is None or not footprint.polygon.points:
                continue
            center = footprint_base.translation
            radius = max(math.hypot(point.x - center.x, point.y - center.y) for point in footprint.polygon.points)
            return grid, base, radius
        raise RuntimeError("未收到带同步机身位姿和足迹的原厂局部栅格")

    def path_request(self, grid, points, final_heading):
        request = self.path_type.Goal()
        request.path.header = grid.header
        for index, (x, y) in enumerate(points):
            if index == len(points) - 1:
                heading = final_heading
            else:
                next_x, next_y = points[index + 1]
                heading = math.atan2(next_y - y, next_x - x) if (next_x, next_y) != (x, y) else final_heading
            pose = self.pose_type()
            pose.header = grid.header
            pose.pose.position.x, pose.pose.position.y = x, y
            pose.pose.orientation.z = math.sin(heading / 2)
            pose.pose.orientation.w = math.cos(heading / 2)
            request.path.poses.append(pose)
        return request

    def follow(self, request, *, on_state=None):
        self.last_follow_detail = {"source": "factory_follow_path", "accepted": False,
                                   "cancel_requested": False, "cancel_sent": False, "cancel_accepted": None}
        if self.robot.cancelled():
            self.last_follow_detail.update(cancel_requested=True, reason="cancelled_before_send")
            raise InterruptedError("运行已取消")
        marks = navigation_log_marks()
        detail = self.last_follow_detail
        goal_id = self.make_follow_goal_id() if hasattr(self, 'make_follow_goal_id') else None
        self.follow_goal_id, self.follow_goal_status = goal_id, None
        if goal_id is not None:
            self.last_follow_detail['goal_uuid'] = bytes(goal_id.uuid).hex()
        last_progress = time.monotonic()

        def receive_progress(message):
            nonlocal last_progress
            progress = message.feedback
            distance, speed = float(progress.distance_to_goal), float(progress.speed)
            detail["last_progress"] = {
                "distance_to_goal_m": distance if math.isfinite(distance) else None,
                "speed_m_s": speed if math.isfinite(speed) else None}
            last_progress = time.monotonic()

        def spin():
            try:
                self.robot.spin(.05)
            except (OSError, RuntimeError) as error:
                self.last_follow_detail["last_transport_error"] = str(error)
                time.sleep(.05)

        def describe(phase):
            self.last_follow_detail['phase'] = phase
            if on_state:
                try:
                    on_state(phase)
                except (OSError, RuntimeError) as error:
                    self.last_follow_detail["last_progress_error"] = str(error)

        def check_cancel():
            if self.robot.cancelled() and not self.last_follow_detail["cancel_requested"]:
                self.last_follow_detail["cancel_requested"] = True
                describe("waiting_for_follow_cancel")

        # The already-sent UUID is authoritative if the response or result is lost.
        describe("submitting")
        if self.robot.cancelled():
            self.last_follow_detail.update(cancel_requested=True, reason='cancelled_before_send')
            raise InterruptedError('运行已取消')
        self.robot.motion_frames += 1
        options = {'goal_uuid': goal_id} if goal_id is not None else {}
        try:
            pending = self.controller.send_goal_async(request, feedback_callback=receive_progress, **options)
        except (OSError, RuntimeError) as error:
            if goal_id is None:
                raise
            self.last_follow_detail['last_transport_error'] = str(error)
            pending = None
        submitted = time.monotonic()

        terminal = (self.goal_status.STATUS_CANCELED, self.goal_status.STATUS_SUCCEEDED,
                    self.goal_status.STATUS_ABORTED)
        goal, result, cancel = None, None, None
        cancel_replied = False
        cancel_sent_at = None
        recover_cancel_by_id = False
        probed_cancel_before_acceptance = False
        cancel_sent_without_acceptance = False
        while True:
            observed = self.follow_goal_status
            if observed is not None and observed != getattr(self.goal_status, 'STATUS_UNKNOWN', 0):
                self.last_follow_detail['accepted'] = True
                self.last_follow_detail['goal_status'] = int(observed)
            try:
                if pending is not None and pending.done():
                    future, pending = pending, None
                    goal = future.result()
                    if goal is not None:
                        self.last_follow_detail['accepted'] = bool(goal.accepted)
                        if not goal.accepted:
                            self.last_follow_detail.update(reason="goal_rejected", navigation_log=navigation_log_since(marks))
                            check_cancel()
                            return self.goal_status.STATUS_UNKNOWN
                    elif goal_id is None:
                        raise RuntimeError('原厂路径受理回执缺少本次动作句柄')
                if goal is not None and result is None:
                    result = goal.get_result_async()
                elif goal is None and result is None and observed is not None and hasattr(self, 'follow_result_client'):
                    result = self.read_follow_result(goal_id)
                response = result.result() if result is not None and result.done() else None
                if result is not None and result.done() and (response is None or response.status not in terminal):
                    result = None
            except (OSError, RuntimeError) as error:
                if goal_id is None and goal is None:
                    raise
                self.last_follow_detail["last_transport_error"] = str(error)
                result = None
                response = None

            finished = response is not None and response.status in terminal or observed in terminal
            if not finished:
                check_cancel()
            requested = self.last_follow_detail["cancel_requested"]
            accepted = self.last_follow_detail['accepted']
            if not finished and not requested:
                # The original service wait is an indication for progress reporting only.
                if not accepted and time.monotonic() - submitted >= NAVIGATION_RECEIPT_WINDOW_S:
                    phase = 'waiting_for_follow_acceptance'
                elif accepted and time.monotonic() - last_progress >= NAVIGATION_RECEIPT_WINDOW_S:
                    phase = 'waiting_for_follow_feedback'
                else:
                    phase = 'executing' if accepted else 'submitting'
                if phase != self.last_follow_detail['phase']:
                    describe(phase)
            can_cancel_by_id = goal_id is not None and (
                accepted or recover_cancel_by_id or not probed_cancel_before_acceptance
                and time.monotonic() - submitted >= NAVIGATION_RECEIPT_WINDOW_S)
            if (goal_id is not None and not finished and cancel is not None and not cancel.done()
                    and observed != getattr(self.goal_status, 'STATUS_CANCELING', 3)
                    and time.monotonic() - cancel_sent_at >= NAVIGATION_RECEIPT_WINDOW_S):
                # Drop the stale local receipt only. The replacement cancellation
                # is addressed to the same goal instead of resending the path.
                cancel.cancel()
                cancel = None
                recover_cancel_by_id = True
            if not cancel_replied and (cancel is not None or requested and not finished and (goal or can_cancel_by_id)):
                try:
                    if cancel is None:
                        cancel = (goal.cancel_goal_async() if goal and not recover_cancel_by_id
                                  else self.cancel_follow_goal(goal_id))
                        if cancel is not None:
                            self.last_follow_detail["cancel_sent"] = True
                            cancel_sent_at = time.monotonic()
                            cancel_sent_without_acceptance = not accepted
                            probed_cancel_before_acceptance |= not accepted
                    if cancel is not None and cancel.done():
                        reply = cancel.result()
                        cancel_replied = reply is not None
                        if cancel_replied:
                            code = getattr(reply, "return_code", None)
                            self.last_follow_detail.update(cancel_return_code=code,
                                cancel_accepted=code in (None, 0) and bool(reply.goals_canceling))
                            # UNKNOWN_GOAL_ID can precede the delayed send; wait for evidence
                            # of acceptance and then issue the cancel on the same UUID.
                            if code == 2 and cancel_sent_without_acceptance:
                                self.last_follow_detail.update(cancel_accepted=None)
                                cancel_replied = False
                                recover_cancel_by_id = False
                            if not finished:
                                describe("waiting_for_follow_cancel")
                        cancel = None
                except (OSError, RuntimeError) as error:
                    self.last_follow_detail["last_transport_error"] = str(error)
                    cancel = None
            if finished:
                break
            if result is None or not result.done():
                spin()

        if self.robot.cancelled():
            self.last_follow_detail["cancel_requested"] = True
        from_result = response is not None and response.status in terminal
        status = int(response.status if from_result else observed)
        self.last_follow_detail.update(action_status=status, navigation_log=navigation_log_since(marks),
            terminal_receipt_source='factory_action_result' if from_result else 'factory_action_status')
        if from_result:
            try:
                from rosidl_runtime_py.convert import message_to_ordereddict
                self.last_follow_detail["result"] = message_to_ordereddict(response.result)
            except (OSError, RuntimeError, ValueError, TypeError, AttributeError, ImportError) as error:
                self.last_follow_detail['result_detail_error'] = str(error)
        return status

    def record_actual_pose(self, feedback, capture_origin):
        arrived = self.capture_origin(0)
        if arrived is None:
            return
        x, y, yaw = arrived.translation.x, arrived.translation.y, yaw_of(arrived.rotation)
        goal = feedback["goal_map"]
        feedback["arrival_pose_map"] = {"x_m": x, "y_m": y, "yaw_rad": yaw}
        feedback["position_error_m"] = math.hypot(x - goal["x_m"], y - goal["y_m"])
        feedback["heading_error_rad"] = math.remainder(yaw - goal["yaw_rad"], math.tau)
        origin_yaw = yaw_of(capture_origin.rotation)
        dx, dy = x - capture_origin.translation.x, y - capture_origin.translation.y
        feedback["actual_motion_since_observation"] = {
            "forward_m": math.cos(origin_yaw) * dx + math.sin(origin_yaw) * dy,
            "left_m": -math.sin(origin_yaw) * dx + math.cos(origin_yaw) * dy,
            "yaw_rad": math.remainder(yaw - origin_yaw, math.tau)}

    def navigate(self, parameters, capture_ns, origin):
        self.wait_idle()
        if not self.controller.wait_for_server(timeout_sec=2.):
            raise RuntimeError("原厂 /follow_path 未就绪")
        if origin is None:
            origin = self.capture_origin(capture_ns)
        if origin is None:
            raise RuntimeError("未取得本帧对应的原厂导航位姿：" +
                               (getattr(self, 'last_origin_error', None) or "map 到 base_link 变换不可用"))
        goal = self.pose_type()
        set_map_goal(goal, origin, **parameters)
        target = goal.pose.position.x, goal.pose.position.y
        heading = yaw_of(goal.pose.orientation)
        feedback = {"tool": "navigate_to_stop", "verified": False, "segments": [],
                    "verification_scope": "commanded_waypoint_only", "task_step_completion": "not_evaluated",
                    "goal_map": {"x_m": target[0], "y_m": target[1], "yaw_rad": heading}}
        sent = set()
        after_ns = 0
        while True:
            grid, base, radius = self.snapshot(after_ns)
            start = base.translation.x, base.translation.y
            planner = {"grid_ns": stamp_ns(grid)}
            points, final = plan_local_path(grid, start, target, radius, diagnostics=planner)
            feedback["planner"] = planner
            if not points:
                self.record_actual_pose(feedback, origin)
                return {**feedback, "factory_state": "no_local_path", "failure_source": "local_planner"}
            resolution = grid.info.resolution
            route = tuple((round(x / resolution), round(y / resolution)) for x, y in points)
            if route in sent:
                planner.update(reason="repeated_path", reason_text="续算路径与本次已经执行的路径相同")
                self.record_actual_pose(feedback, origin)
                return {**feedback, "factory_state": "no_local_progress", "failure_source": "local_planner"}
            sent.add(route)
            end = points[-1]
            # A rolling-window endpoint continues toward the same target. The
            # last raster edge can be diagonal even on an otherwise straight route.
            segment_heading = heading if final or end == target else math.atan2(target[1] - end[1], target[0] - end[0])
            segment = {"start_xy": start, "end_xy": end, "end_yaw_rad": segment_heading,
                       "grid_ns": stamp_ns(grid), "path_poses": len(points), "final": final}
            feedback["segments"].append(segment)
            print(json.dumps({"event": "navigation_segment", **segment}, ensure_ascii=False), flush=True)
            status = self.follow(self.path_request(grid, points, segment_heading))
            segment["action_status"] = status
            feedback["controller_result"] = getattr(self, "last_follow_detail", {"action_status": status})
            segment["controller_result"] = feedback["controller_result"]
            try:
                _, after_ns = self.robot.wait_until_still(factory_terminal=True, confirm_cancel=True)
            except RuntimeError:
                print(json.dumps({"event": "navigation_stop_unconfirmed", **segment}, ensure_ascii=False), flush=True)
                raise
            feedback["stopped_ns"] = after_ns
            self.record_actual_pose(feedback, origin)
            if status == self.goal_status.STATUS_CANCELED:
                return {**feedback, "factory_state": "cancelled"}
            if status != self.goal_status.STATUS_SUCCEEDED:
                return {**feedback, "factory_state": "path_follow_failed", "failure_source": "factory_controller"}
            if final:
                return {**feedback, "verified": True, "factory_state": "arrived"}
            if feedback["controller_result"].get("cancel_requested") or self.robot.cancelled():
                return {**feedback, "factory_state": "stopped_between_segments"}
