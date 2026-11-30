"""Verify task-selected factory commands with simulated firmware feedback."""

from io import BytesIO
import re
import sys
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest

from lumina import t1_factory_tools as factory
from lumina import t1_robot_interface as runtime
from lumina.t1_motion_modes import ACTION_IDS, CUSTOM_UPPER, WBC
from lumina.t1_robot_interface import Robot


def test_t1_mode_catalog_covers_public_table():
    sdk = Path(__file__).resolve().parents[1] / "references" / "factory" / "sdk" / "接口说明.md"
    text = sdk.read_text(encoding="utf-8").split("**SetMcAction 业务状态码", 1)[1].split("**编程示例**", 1)[0]
    public_modes = {name: int(value) for name, value in re.findall(r"\| `([A-Z0-9_]+)` \| `(\d+)` \|", text)}
    assert ACTION_IDS == public_modes
    with pytest.raises(ValueError, match="只有 SDK 枚举"):
        factory.validate_parameters("set_motion_mode", {"mode": "QUADRUPED_TO_BIPED_FRONTFLIP"})
    factory.validate_parameters("set_motion_mode", {"mode": "QUADRUPED_MIMIC", "motion": "QUAD_MIMIC_GREET"})


@pytest.mark.parametrize("available", [False, True])
def test_observation_waits_only_for_a_new_matching_pair(tmp_path, monkeypatch, available):
    stamp = 1_000_000_020
    image = SimpleNamespace(header=SimpleNamespace(stamp=SimpleNamespace(sec=1, nanosec=20)))
    old_cloud = SimpleNamespace(header=SimpleNamespace(stamp=SimpleNamespace(sec=1, nanosec=19)))
    batches = {runtime.IMAGE: image, runtime.CLOUD: image if available else old_cloud}
    waits = []

    def spin(duration):
        waits.append(duration)
        batches[runtime.CLOUD] = image

    robot = SimpleNamespace(rgbd_subscribed=True, cancelled=lambda: False, fresh=batches.__getitem__, spin=spin,
                            node=SimpleNamespace(get_clock=lambda: SimpleNamespace(
                                now=lambda: SimpleNamespace(nanoseconds=stamp))),
                            profile={"intrinsics": [1, 1, 0, 0], "frame": "right"})
    rgb, depth = np.zeros((1, 1, 3), dtype=np.uint8), np.ones((1, 1))
    monkeypatch.setattr(runtime, "decode_pair", lambda *args: (rgb, depth))
    destination = tmp_path / "observation.npz"
    assert Robot.observe(robot, destination, after_ns=stamp - 1) is rgb
    assert waits == ([] if available else [.08])
    with np.load(destination) as observation:
        assert observation["capture_ns"] == stamp


def test_backward_and_sideways_keep_signed_velocity_and_odom():
    calls = []
    poses = iter(((0., 0., 0.), (-.08, .05, 0.)))
    robot = SimpleNamespace(motion_start_pose=lambda: next(poses), wait_until_still=lambda: (next(poses), 11),
                            drive_segment=lambda *args, **kwargs: calls.append(args))
    parameters = {"forward_m_s": -.23, "lateral_m_s": .24, "yaw_rad_s": 0., "duration_s": .35,
                  "reobserve_after_s": .35}
    factory.validate_parameters("move_base", parameters)
    result = Robot.move_base(robot, **parameters)
    assert calls == [(.35, -.23, .24, 0.)]
    assert result["forward_distance_m"] == -.08 and result["lateral_distance_m"] == .05


def test_drive_uses_factory_registration_then_velocity_without_owner_query(monkeypatch):
    clock = SimpleNamespace(t=10.)
    monkeypatch.setattr(runtime, "time", SimpleNamespace(monotonic=lambda: clock.t))
    events = []
    state = SimpleNamespace(action_info=SimpleNamespace(action_desc=WBC),
                            form_state=SimpleNamespace(current_form=2), is_moving=False)
    robot = SimpleNamespace(
        execute=True, state=lambda: state, cancelled=lambda: False,
        publisher=SimpleNamespace(get_subscription_count=lambda: 1),
        input_source=lambda enable: events.append(("input_source", enable)),
        spin=lambda seconds: setattr(clock, "t", clock.t + seconds),
        publish=lambda forward, angular, **kwargs: events.append(("velocity", forward, angular)),
    )
    Robot.drive_segment(robot, .35, forward=.23)
    assert events[:2] == [("input_source", True), ("velocity", .23, 0.)]
    assert events[-11:] == [("velocity", 0., 0.)] * 10 + [("input_source", False)]


def test_pending_obstacle_cleanup_cannot_skip_zero_or_source_release(monkeypatch):
    clock = SimpleNamespace(t=10.)
    monkeypatch.setattr(runtime, "time", SimpleNamespace(monotonic=lambda: clock.t))
    events = []
    state = SimpleNamespace(action_info=SimpleNamespace(action_desc=WBC),
                            form_state=SimpleNamespace(current_form=2), is_moving=False)

    def fail_cleanup(_):
        raise OSError("DDS 请求已清理")

    client = SimpleNamespace(call_async=lambda _: SimpleNamespace(done=lambda: False),
                             remove_pending_request=fail_cleanup)
    robot = SimpleNamespace(
        execute=True, state=lambda: state, cancelled=lambda: False,
        publisher=SimpleNamespace(get_subscription_count=lambda: 1),
        input_source=lambda enable: events.append(("input_source", enable)),
        spin=lambda seconds: setattr(clock, "t", clock.t + seconds),
        publish=lambda forward, angular, **kwargs: events.append(("velocity", forward, angular)),
        check_obstacles=lambda *args, **kwargs: None, client=lambda _: (None, client),
        obstacle_request=lambda *args: object(),
    )
    Robot.drive_segment(robot, .29, forward=.23, clearance_directions=(1,))
    assert events[-11:] == [("velocity", 0., 0.)] * 10 + [("input_source", False)]
    assert robot.motion_cleanup_errors == {"obstacle_request": "DDS 请求已清理"}


def test_sdk_velocity_message_accepts_model_integer_components():
    fields = ("forward_velocity", "angular_velocity", "lateral_velocity", "level")

    class SdkVelocity(SimpleNamespace):
        def __setattr__(self, name, value):
            if name in fields:
                assert type(value) is float
            super().__setattr__(name, value)

    messages = []
    robot = SimpleNamespace(
        velocity=lambda: SdkVelocity(header=SimpleNamespace()),
        node=SimpleNamespace(get_clock=lambda: SimpleNamespace(
            now=lambda: SimpleNamespace(to_msg=lambda: None))),
        publisher=SimpleNamespace(publish=messages.append),
        source="lumina_test", sequence=0, motion_frames=0,
    )
    Robot.publish(robot, .3, 0, lateral=0, level=0)
    assert len(messages) == robot.motion_frames == 1
    assert tuple(getattr(messages[0], name) for name in fields) == (.3, 0., 0., 0.)


@pytest.mark.parametrize(("review_after", "cancelled_mid_segment"), ((10., False), (.8, False), (10., True)))
def test_distance_goal_stops_for_review_or_cancellation(monkeypatch, review_after, cancelled_mid_segment):
    clock = SimpleNamespace(t=10., x=0., velocity=0.)
    monkeypatch.setattr(runtime, "time", SimpleNamespace(monotonic=lambda: clock.t))
    state = SimpleNamespace(action_info=SimpleNamespace(action_desc=WBC),
                            form_state=SimpleNamespace(current_form=2), is_moving=False)
    operations = []

    def spin(dt):
        clock.x += clock.velocity * dt
        clock.t += dt

    robot = SimpleNamespace(
        execute=True, state=lambda: state, cancelled=lambda: cancelled_mid_segment and clock.t > 12., spin=spin,
        publisher=SimpleNamespace(get_subscription_count=lambda: 1),
        input_source=operations.append,
        publish=lambda forward, angular, **kwargs: setattr(clock, "velocity", forward),
        motion_start_pose=lambda: (clock.x, 0., 0.),
        pose=lambda: (clock.x, 0., 0.),
        wait_until_still=lambda: ((clock.x, 0., 0.), int(clock.t * 1e9)),
    )
    robot.drive_segment = lambda *args, **kwargs: Robot.drive_segment(robot, *args, **kwargs)
    command = {"forward_m_s": .3, "lateral_m_s": 0, "yaw_rad_s": 0, "distance_m": 2.,
               "reobserve_after_s": review_after}
    factory.validate_parameters("move_base", command)
    if cancelled_mid_segment:
        with pytest.raises(InterruptedError, match="运行已取消"):
            Robot.move_base(robot, **command)
        assert 0 < clock.x < 2
    else:
        result = Robot.move_base(robot, **command)
        if review_after == .8:
            assert result["stop_reason"] == "reobserve" and not result["verified"]
            assert result["along_command_distance_m"] == pytest.approx(.24, abs=.01)
        else:
            assert result["stop_reason"] == "motion_goal" and result["verified"]
            assert result["along_command_distance_m"] == pytest.approx(2, abs=.02)
    assert operations == [True, False] and clock.velocity == 0


@pytest.mark.parametrize("odometry_arrives", (True, False))
def test_motion_feedback_refreshes_after_model_call(monkeypatch, odometry_arrives):
    clock = SimpleNamespace(t=2.036)
    monkeypatch.setattr(runtime, "time", SimpleNamespace(monotonic=lambda: clock.t))
    latest = {runtime.STATE: (object(), 0.), "/odom": ((0., 0., 0.), 0.)}

    def spin(seconds):
        clock.t += seconds
        latest[runtime.STATE] = (object(), clock.t)
        if odometry_arrives and clock.t >= 2.1:
            latest["/odom"] = ((.12, 0., 0.), clock.t)

    robot = SimpleNamespace(spin=spin, cancelled=lambda: False, latest=latest)
    robot.fresh = lambda *args: Robot.fresh(robot, *args)
    robot.pose = lambda: robot.fresh("/odom")

    if odometry_arrives:
        assert Robot.motion_start_pose(robot) == (.12, 0., 0.)
    else:
        with pytest.raises(RuntimeError, match="发速度前未等到有效的原厂运动反馈.*?/odom"):
            Robot.motion_start_pose(robot)


def test_stop_confirmation_waits_for_odometry_to_settle(monkeypatch):
    clock = SimpleNamespace(t=10.)
    monkeypatch.setattr(runtime, "time", SimpleNamespace(monotonic=lambda: clock.t))
    state = SimpleNamespace(is_moving=False, is_fallen=False)
    latest = {}

    def spin(seconds):
        clock.t += seconds
        latest[runtime.STATE] = (state, clock.t)
        latest["/odom"] = (None, clock.t)

    robot = SimpleNamespace(
        spin=spin, cancelled=lambda: False, latest=latest, fresh=lambda *args: state,
        pose=lambda: (min(clock.t - 10., .4) * .2, 0., 0.),
        node=SimpleNamespace(get_clock=lambda: SimpleNamespace(
            now=lambda: SimpleNamespace(nanoseconds=round(clock.t * 1e9)))),
    )
    pose, stopped_ns = Robot.wait_until_still(robot)
    assert pose[0] == pytest.approx(.08)
    assert stopped_ns >= 10_600_000_000


def test_cancel_cleanup_can_confirm_stillness_without_reentering_cancellation(monkeypatch):
    clock = SimpleNamespace(t=10.)
    monkeypatch.setattr(runtime, 'time', SimpleNamespace(monotonic=lambda: clock.t))
    state = SimpleNamespace(is_moving=False, is_fallen=False)
    latest = {}
    def spin(seconds):
        clock.t += seconds
        latest[runtime.STATE] = (state, clock.t)
        latest['/odom'] = (None, clock.t)
    robot = SimpleNamespace(spin=spin, cancelled=lambda: True, latest=latest,
        fresh=lambda *args: state, pose=lambda: (0.,0.,0.),
        node=SimpleNamespace(get_clock=lambda: SimpleNamespace(
            now=lambda: SimpleNamespace(nanoseconds=round(clock.t*1e9)))))
    with pytest.raises(InterruptedError):
        Robot.wait_until_still(robot, factory_terminal=True)
    pose, stopped = Robot.wait_until_still(robot, factory_terminal=True, confirm_cancel=True)
    assert pose == (0.,0.,0.) and stopped > 10_000_000_000


def test_observation_uses_pair_strictly_after_stop(monkeypatch):
    stamps = iter((9999, 10_000, 10_001))
    clock = SimpleNamespace(t=0., frame=None)
    monkeypatch.setattr(runtime, "time", SimpleNamespace(monotonic=lambda: clock.t))

    def spin(seconds):
        clock.t += seconds
        clock.frame = SimpleNamespace(header=SimpleNamespace(
            stamp=SimpleNamespace(sec=0, nanosec=next(stamps))))

    def decode(image, cloud, profile):
        assert runtime.stamp_ns(image) == runtime.stamp_ns(cloud) == 10_001
        return np.zeros((4, 4, 3), np.uint8), np.ones((4, 4), np.float32)

    def fresh(topic):
        if clock.frame is None:
            raise RuntimeError(f"原厂反馈过期或缺失：{topic}")
        return clock.frame

    monkeypatch.setattr(runtime, "decode_pair", decode)
    robot = SimpleNamespace(
        spin=spin, fresh=fresh, cancelled=lambda: False, rgbd_subscribed=True,
        profile={'intrinsics': [[4, 0, 2], [0, 4, 2], [0, 0, 1]], 'frame': 'head_stereo_right'},
        node=SimpleNamespace(get_clock=lambda: SimpleNamespace(
            now=lambda: SimpleNamespace(nanoseconds=10_100))),
    )
    observation = BytesIO()
    Robot.observe(robot, observation, after_ns=10_000)
    observation.seek(0)
    with np.load(observation, allow_pickle=False) as saved:
        assert saved["capture_ns"] == 10_001
        assert saved['optical_frame'].item() == 'head_stereo_right'
        np.testing.assert_array_equal(saved['intrinsics'], robot.profile['intrinsics'])


def test_height_checks_clearance_above_and_reports_applied_and_residual_z():
    heights = iter((.9, .925))
    calls = []
    robot = SimpleNamespace(
        odometry_pose=lambda: SimpleNamespace(position=SimpleNamespace(z=next(heights))),
        spin=lambda seconds: None,
        drive_segment=lambda *args, **kwargs: (calls.append((args, kwargs)) or .94),
    )
    result = Robot.body_level(robot, .5, .6)
    assert calls == [((.6,), {"level": .5, "clearance_directions": (1, 2, 4, 8, 16)})]
    assert result["active_z_change_m"] == pytest.approx(.04)
    assert result["after_z_change_m"] == pytest.approx(.025)


def test_selects_native_mode_and_waits_for_stable_completion(monkeypatch):
    clock = SimpleNamespace(t=10.0)
    monkeypatch.setattr(factory, "time", SimpleNamespace(monotonic=lambda: clock.t))
    source = "QUADRUPED_LOCOMOTION_DEFAULT"
    target = "QUADRUPED_LOCOMOTION_TERRAIN"
    current = SimpleNamespace(mode=source)
    commands = []

    def state():
        info = SimpleNamespace(action_desc=current.mode, status=SimpleNamespace(value=100), switch_ready=True,
                               current_action=SimpleNamespace(value=ACTION_IDS[current.mode]))
        return SimpleNamespace(form_state=SimpleNamespace(current_form=1), action_info=info,
                               is_fallen=False, is_moving=False)

    robot = SimpleNamespace(
        message=lambda kind: SimpleNamespace(**ACTION_IDS), spin=lambda dt: setattr(clock, "t", clock.t + dt),
        fresh=lambda *args: state(), owner=lambda: "", check_obstacles=lambda *args, **kwargs: None,
        cancelled=lambda: False,
    )
    tools = factory.FactoryTools(robot)
    monkeypatch.setattr(tools, "battery", lambda: None)

    def switch(action_id):
        commands.append(action_id)
        current.mode = target

    monkeypatch.setattr(tools, "set_action", switch)
    assert tools.set_motion_mode(target)["verified"] is True
    assert commands == [ACTION_IDS[target]]
    assert clock.t >= 10.25


def test_stationary_upper_handoff_uses_the_same_release_path_without_clearance_poll():
    state = SimpleNamespace(
        action_info=SimpleNamespace(action_desc=CUSTOM_UPPER, status=SimpleNamespace(value=100)),
        form_state=SimpleNamespace(current_form=2), is_fallen=False, is_moving=False,
    )
    events = []

    def call(name, request=None):
        assert name == "SetMcAction"
        if request is None:
            return SimpleNamespace(command=SimpleNamespace(action=SimpleNamespace(value=0)))
        events.append(request.command.action.value)
        state.action_info.action_desc = WBC
        return SimpleNamespace(response=SimpleNamespace(
            header=SimpleNamespace(code=0), state=SimpleNamespace(value=1)))

    robot = SimpleNamespace(
        cancelled=lambda: False, motion_frames=0, call=call,
        fresh=lambda *args: state, message=lambda kind: SimpleNamespace(**ACTION_IDS),
        spin=lambda duration: events.append(duration),
    )
    tools = factory.FactoryTools(robot)
    tools.battery = lambda: None
    tools.upper_control_active = True
    tools.upper_hold = SimpleNamespace(pause=lambda: events.append("paused"))
    tools.upper_session_home = dict.fromkeys(factory.LIMITS, 0.)

    result = tools.set_motion_mode(WBC)
    assert result == {"verified": True, "mode": WBC, "requested_mode": WBC, "form": 2, "motion": None}
    assert events == ["paused", ACTION_IDS[WBC]]
    assert tools.upper_session_home is None
    assert not tools.upper_control_active


@pytest.mark.parametrize('finish', ['return', 'hold'])
@pytest.mark.parametrize('initial_state', ['ready', 'moving', 'transition', 'missing', 'tracking_error',
                                           'scheduling_gap', 'feedback_gap'])
def test_multijoint_pose_emits_six_commands_holds_and_ramps_torque_to_zero(monkeypatch, finish, initial_state):
    names = tuple(factory.LIMITS)
    first, second = names[:2]
    targets = {first: {"delta_rad": .09, "effort_nm": .6}, second: {"position_rad": -.12, "effort_nm": -.4}}
    params = {"targets": targets, "max_velocity_rad_s": .1, "hold_s": .4, 'finish': finish}
    factory.validate_parameters("upper_pose", params)
    with pytest.raises(ValueError, match="力矩"):
        factory.validate_parameters("upper_pose", {**params, "targets": {first: {"effort_nm": 61}}})
    factory.validate_parameters("upper_pose", {
        "targets": {second: {"delta_rad": .6, "effort_nm": 2}}, "max_velocity_rad_s": .5, "hold_s": 45,
    })

    clock = SimpleNamespace(t=10.)
    monkeypatch.setattr(factory, "time", SimpleNamespace(monotonic=lambda: clock.t))
    monkeypatch.setitem(sys.modules, "rclpy.qos", SimpleNamespace(qos_profile_sensor_data=object()))
    monkeypatch.setitem(sys.modules, "rosidl_runtime_py.utilities", SimpleNamespace(
        get_message=lambda name: (lambda: SimpleNamespace(header=SimpleNamespace(), joints=[]))
        if name.endswith("McCustomJointCommand") else SimpleNamespace,
    ))
    frames, modes = [], []
    last = {name: {"position": 0., "effort": 0.} for name in names}

    def publish(frame):
        frames.append((clock.t, frame))
        for joint in frame.joints:
            position = joint.position * .4 if initial_state == 'tracking_error' and joint.name == first else joint.position
            last[joint.name] = {"position": position, "effort": joint.effort}

    publisher = SimpleNamespace(publish=publish, get_subscription_count=lambda: 1)
    state = SimpleNamespace(action_info=SimpleNamespace(action_desc=WBC, status=SimpleNamespace(value=100)),
                            form_state=SimpleNamespace(current_form=2), is_fallen=False, is_moving=False)
    ready_at = 10.22 if initial_state in ('moving', 'transition', 'missing') else 10.0

    def fresh(*_):
        pending = clock.t < ready_at - 1e-9
        if pending and initial_state == 'missing':
            raise RuntimeError('原厂反馈过期或缺失')
        state.is_moving = pending and initial_state == 'moving'
        state.action_info.status.value = 200 if pending and initial_state == 'transition' else 100
        return state

    def spin(dt):
        clock.t += dt + (.105 if initial_state == 'scheduling_gap' and len(frames) == 1 else 0.)

    robot = SimpleNamespace(
        spin=spin, cancelled=lambda: False, fresh=fresh,
        node=SimpleNamespace(create_publisher=lambda *args: publisher,
                             get_clock=lambda: SimpleNamespace(now=lambda: SimpleNamespace(to_msg=lambda: clock.t))),
        motion_frames=0, sequence=0,
    )
    tools = factory.FactoryTools(robot)
    monkeypatch.setattr(tools, "battery", lambda: None)
    def joints(full=False, **kwargs):
        if full:
            if initial_state == 'feedback_gap' and len(frames) == 1:
                clock.t += .105
            return dict(last)
        return {name: value['position'] for name, value in last.items()}

    monkeypatch.setattr(tools, 'joints', joints)
    monkeypatch.setattr(tools, "set_action", modes.append)
    monkeypatch.setattr(tools, "await_mode", lambda mode, form, **_: setattr(state.action_info, "action_desc", mode))
    class Hold:
        target = None
        def require_healthy(self): pass
        def pause(self): self.target = None
        def set_target(self, positions, effort): self.target = (dict(positions), dict(effort))
        def snapshot(self):
            return {'holding': self.target is not None, 'feedforward_effort_nm': self.target[1] if self.target else None,
                    'target_positions_rad': self.target[0] if self.target else None}
    holder = Hold()
    monkeypatch.setattr(tools, '_enable_upper_hold', lambda: setattr(tools, 'upper_hold', holder))
    physical = {"right_shoulder_roll": targets[first], "right_shoulder_pitch": targets[second]}
    result = tools.dispatch("upper_pose", {**params, "targets": physical})
    assert frames[0][0] == pytest.approx(ready_at)
    assert tuple(result["target_positions_rad"]) == names
    assert all(joint.position == 0. for _, frame in frames for joint in frame.joints if joint.name.startswith("FR_"))
    if initial_state == 'tracking_error':
        assert not result['verified'] and not result['target_reached'] and not result['hold_verified']
        assert result['observed_positions_rad'][first] == pytest.approx(.036)
        assert result['holding'] is (finish == 'hold')
        if finish == 'hold':
            assert holder.target[0][first] == pytest.approx(.09)
            assert modes == [ACTION_IDS[CUSTOM_UPPER]]
        else:
            assert result['returned'] and modes == [ACTION_IDS[CUSTOM_UPPER], ACTION_IDS[WBC]]
        return
    if finish == 'hold':
        assert modes == [ACTION_IDS[CUSTOM_UPPER]]
        assert result['holding'] and not result['returned']
        assert last[first]['position'] == pytest.approx(.09)
        assert holder.target[0][first] == pytest.approx(.09)
        assert tools.upper_session_home == dict.fromkeys(names, 0.)
        # A second model decision changes the existing pose, without a hidden home leg.
        result = tools.dispatch('upper_pose', {'targets': {second: {'delta_rad': .03}}, 'max_velocity_rad_s': .1})
        assert result['holding'] and result['hold_s'] == 0 and not result['returned'] and len(modes) == 1
        assert last[first]['position'] == pytest.approx(.09)
        assert last[second]['position'] == pytest.approx(-.09)
        assert holder.target[1][first] == .6
        release_start = len(frames)
        result = tools.upper_release(.1)
        home_frames = [stamp for stamp, frame in frames[release_start:]
                       if all(joint.position == 0. and joint.effort == 0. for joint in frame.joints)]
        assert home_frames[-1] - home_frames[0] < .24
        assert result['released'] and not holder.snapshot()['holding']
        assert tools.upper_session_home is None
    assert modes == [ACTION_IDS[CUSTOM_UPPER], ACTION_IDS[WBC]]
    assert result["returned"]
    assert all(len(frame.joints) == 6 for _, frame in frames)
    assert max(abs(joint.velocity) for _, frame in frames for joint in frame.joints) <= .100001
    held = [stamp for stamp, frame in frames if frame.joints[0].position == pytest.approx(.09)
            and frame.joints[0].effort == pytest.approx(.6) and frame.joints[1].effort == pytest.approx(-.4)]
    assert max(held) - min(held) >= .4
    assert all(joint.position == pytest.approx(0) and joint.effort == pytest.approx(0) for joint in frames[-1][1].joints)


def test_tts_completion_requires_current_trace_and_playback_terminal_state(monkeypatch):
    class Status:
        PLAY_STARTED = 1
        PLAY_FINISHED = 2

        @staticmethod
        def get_fields_and_field_types():
            return {"trace_id": "string", "status": "uint8"}

    monkeypatch.setitem(sys.modules, "rclpy.qos", SimpleNamespace(qos_profile_sensor_data=object()))
    pending, events, destroyed = [], [], []
    req = SimpleNamespace(tts_req=SimpleNamespace(priority_level=SimpleNamespace()))

    def call(name, request=None):
        if request is None:
            return req
        trace = request.tts_req.trace_id
        events.extend((SimpleNamespace(trace_id="old", status=Status.PLAY_FINISHED),
                       SimpleNamespace(trace_id=trace, status=Status.PLAY_STARTED),
                       SimpleNamespace(trace_id=trace, status=Status.PLAY_FINISHED)))
        return SimpleNamespace(header=SimpleNamespace(header=SimpleNamespace(code=0)),
                               tts_resp=SimpleNamespace(is_success=True))

    node = SimpleNamespace(create_subscription=lambda kind, topic, cb, qos: pending.append(cb) or cb,
                           destroy_subscription=destroyed.append)
    robot = SimpleNamespace(node=node, message=lambda name: Status, call=call, cancelled=lambda: False,
                            spin=lambda dt: pending[0](events.pop(0)))
    result = factory.FactoryTools(robot).speak("你好")
    assert result["verified"] and not events and destroyed == pending



@pytest.mark.parametrize(("joint", "raw_joint"), [
    ("right_shoulder_pitch", "FL_HIP_PITCH_Joint"),
    ("left_shoulder_pitch", "FR_HIP_PITCH_Joint"),
    ("FR_HIP_PITCH_Joint", "FR_HIP_PITCH_Joint"),
])
def test_upper_physical_side_resolves_at_factory_dispatch(joint, raw_joint):
    from lumina.t1_action_session import DIRECT_TOOLS, validate_dispatch

    tools = factory.FactoryTools(SimpleNamespace(cancelled=lambda: False))
    sent = []

    def pose(targets, max_velocity_rad_s, hold_s, finish="hold"):
        sent.append((targets, max_velocity_rad_s, hold_s, finish))
        return {"target_positions_rad": {raw_joint: .9}}

    tools.upper_pose = pose
    params = {"joint": joint, "delta_rad": .3, "max_velocity_rad_s": .4, "finish": "return"}
    validate_dispatch({"tool": "upper_joint", "parameters": params})
    result = tools.dispatch("upper_joint", params)
    assert result["joint"] == raw_joint
    pose_params = {"targets": {joint: {"delta_rad": .3}}, "max_velocity_rad_s": .4, "hold_s": 5.}
    validate_dispatch({"tool": "upper_pose", "parameters": pose_params})
    tools.dispatch("upper_pose", pose_params)
    assert sent == [({raw_joint: {"delta_rad": .3}}, .4, 0, "return"),
                    ({raw_joint: {"delta_rad": .3}}, .4, 5., "hold")]
    if joint != raw_joint:
        assert DIRECT_TOOLS["upper_pose"]["physical_joint_aliases"][joint] == raw_joint


def test_conflicting_alias_and_raw_targets_are_rejected_before_dispatch():
    tools = factory.FactoryTools(SimpleNamespace(cancelled=lambda: False))
    tools.upper_pose = lambda **_: pytest.fail("dispatched two targets for the same motor")
    with pytest.raises(ValueError, match="重复"):
        tools.dispatch("upper_pose", {
            "targets": {"right_shoulder_pitch": {"delta_rad": .1}, "FL_HIP_PITCH_Joint": {"delta_rad": .2}},
            "max_velocity_rad_s": .2, "hold_s": 0.,
        })
