import json
import sys
import threading
from types import SimpleNamespace
from uuid import uuid4

import pytest

from lumina import t1_factory_tools as factory
from lumina.t1_action_session import ActionSession
from lumina.t1_motion_modes import CUSTOM_UPPER
from lumina.t1_upper_protection import (MeasuredUpperJoints, UpperProtectionError, UpperProtectionMonitor,
                                        load_upper_protection_config)


JOINT = 'FL_KNEE_Joint'


def sample(monitor, t, effort=0., actual=0., target=0.):
    monitor.check({JOINT: target}, {JOINT: {'position': actual, 'velocity': 0., 'effort': effort}}, t)


def test_peak_effort_and_fault_fields():
    with pytest.raises(UpperProtectionError) as exc:
        sample(UpperProtectionMonitor(), 12., effort=-28., actual=.10, target=.30)
    assert exc.value.detail == {'kind': 'peak_effort', 'joint': JOINT, 'target_rad': .30, 'actual_rad': .10,
                                'error_rad': pytest.approx(.20), 'effort_nm': -28., 'duration_s': 0.,
                                'limit': 28.}


def test_sustained_effort_resets_on_recovery_and_missing_measurement():
    monitor = UpperProtectionMonitor()
    sample(monitor, 0., effort=18.)
    sample(monitor, .14, effort=-19.)
    sample(monitor, .15, effort=17.99)
    sample(monitor, .19, effort=20.)
    sample(monitor, .28, effort=float('nan'))
    sample(monitor, .38, effort=19.)
    sample(monitor, .52, effort=19.)
    with pytest.raises(UpperProtectionError) as exc:
        sample(monitor, .54, effort=18., actual=float('nan'))
    detail = exc.value.detail
    assert detail['kind'] == 'sustained_effort' and detail['duration_s'] == pytest.approx(.16)
    assert detail['actual_rad'] is None and detail['limit'] == 18.


def test_tracking_stall_resets_per_joint_and_after_target_reset():
    monitor = UpperProtectionMonitor()
    sample(monitor, 0., target=.35)
    sample(monitor, .39, target=.35)
    sample(monitor, .4, actual=.02, target=.35)
    sample(monitor, .41, target=.36)
    monitor.reset()
    sample(monitor, .90, target=.36)
    sample(monitor, 1.29, target=.36, effort=float('inf'))
    with pytest.raises(UpperProtectionError) as exc:
        sample(monitor, 1.31, target=.36, effort=float('inf'))
    detail = exc.value.detail
    assert detail['kind'] == 'tracking_stall' and detail['effort_nm'] is None
    assert detail['duration_s'] == pytest.approx(.41) and detail['limit'] == .35


def test_invalid_and_disabled_config(tmp_path):
    config = load_upper_protection_config()
    assert config == dict(enabled=True, peak_effort_nm=28., sustained_effort_nm=18., sustained_effort_s=.15,
                          max_tracking_error_rad=.35, tracking_fault_s=.4)
    path = tmp_path / 'upper.json'
    for key, value in [('enabled', 1), ('peak_effort_nm', factory.SDK_MAX_JOINT_TORQUE_NM),
                       ('sustained_effort_nm', 29.), ('sustained_effort_s', 0), ('tracking_fault_s', '0.4'),
                       ('max_tracking_error_rad', float('nan'))]:
        path.write_text(json.dumps({**config, key: value}), encoding='utf-8')
        with pytest.raises(ValueError):
            load_upper_protection_config(path)
    for key in config:
        with pytest.raises(ValueError):
            UpperProtectionMonitor({k: v for k, v in config.items() if k != key})
    sample(UpperProtectionMonitor({**config, 'enabled': False}), 0., effort=35.)


def factory_fixture():
    state = SimpleNamespace(action_info=SimpleNamespace(action_desc=CUSTOM_UPPER, status=SimpleNamespace(value=100)),
                            form_state=SimpleNamespace(current_form=2), is_fallen=False, is_moving=False)
    robot = SimpleNamespace(fresh=lambda *_: state, latest={'/aima/mc/common/state': (state, 0)},
                            motion_frames=0, cancelled=lambda: False, start_background_feedback=lambda: None)
    tools = factory.FactoryTools(robot)
    tools.battery = lambda: None
    tools.arm_publisher = SimpleNamespace(get_subscription_count=lambda: 1)
    measured = {name: dict(position=0., velocity=0., effort=0.) for name in factory.LIMITS}
    tools.joints = lambda *, full=False, wait=True: measured if full else dict.fromkeys(measured, 0.)
    return tools, measured


@pytest.mark.parametrize('kind', ['tracking_stall', 'peak_effort', 'sustained_effort'])
def test_upper_pose_stops_before_faulting_tick_and_never_installs_hold(monkeypatch, kind):
    monkeypatch.setitem(sys.modules, 'rclpy.qos', SimpleNamespace(qos_profile_sensor_data=object()))
    monkeypatch.setitem(sys.modules, 'rosidl_runtime_py.utilities', SimpleNamespace(get_message=None))
    tools, measured = factory_fixture()
    now = 0.
    frames = []

    def advance(dt):
        nonlocal now
        now += dt

    def publish(commands):
        frames.append((now, {joint: position for joint, position, _, _ in commands}))
        if kind != 'tracking_stall':
            measured[JOINT]['effort'] = 29. if kind == 'peak_effort' else 18.

    monkeypatch.setattr(factory, 'time', SimpleNamespace(monotonic=lambda: now))
    tools.robot.spin, tools._publish_upper = advance, publish
    try:
        # The real dispatch worker records the exception detail and requests stop/release.
        stop = []
        backend = SimpleNamespace(dispatch=tools.dispatch, feedback=tools.upper_status,
                                  confirm_stop=lambda tool: stop.append(tool) or {'stopped_ns': 123},
                                  finish_upper_control=lambda: {'released': True})
        session = ActionSession('offline', 'live', '保护测试', lambda _: backend)
        session.request({'action': 'dispatch', 'id': uuid4().hex, 'revision': 1, 'tool': 'upper_pose',
                         'parameters': {'targets': {JOINT: {'position_rad': .9}}, 'max_velocity_rad_s': 1.}})
        session.worker.join(2)
        state = session.snapshot()
        assert state['status'] == 'failed' and stop == ['upper_pose']
        receipt = state['last_action']
        assert receipt['stop_confirmed'] and receipt['upper_release']['released']
        detail = receipt['detail']
        assert detail['joint'] == JOINT and detail['kind'] == kind
        assert frames[-1][0] < now and tools.upper_status()['holding'] is False
        assert tools.upper_status()['published_frames'] == 0
        if kind == 'peak_effort':
            assert len(frames) == 1 and frames[0][1][JOINT] == 0.
        if kind == 'tracking_stall':
            first = next(t for t, positions in frames if positions[JOINT] >= .35)
            assert .40 <= now - first < .42
            assert frames[-1][1][JOINT] < detail['target_rad'] < .9
    finally:
        tools.close()


def test_hold_fault_reaches_completion_and_no_more_frames_are_sent():
    tools, measured = factory_fixture()
    sent = []
    first = threading.Event()
    def publish(*_):
        sent.append(len(sent))
        first.set()
    tools._publish_hold = publish
    tools._enable_upper_hold()
    hold = tools.upper_hold
    try:
        hold.set_target(dict.fromkeys(measured, 0.), dict.fromkeys(measured, 0.))
        assert first.wait(1)
        with hold.lock:
            completion = hold.completion(hold.hold.id)
            count = len(sent)
            measured[JOINT]['effort'] = -30.
        assert completion.ended.wait(1)
        assert 'peak_effort' in completion.wait() and JOINT in completion.fault
        audit = hold.audit()
        assert audit['hold_fault'] == completion.fault == hold.error
        assert audit['events'][-1]['event'] == 'fault' and not audit['holding']
        assert tools.robot.cancelled() and len(sent) == count
        with pytest.raises(RuntimeError):
            hold.set_target({}, {})
    finally:
        tools.close()


def test_hold_timing_uses_fresh_feedback_and_resets_at_pause_and_target_change():
    tools, measured = factory_fixture()
    tools._publish_hold = lambda *_: None
    tools._enable_upper_hold()
    hold = tools.upper_hold
    target = dict.fromkeys(measured, 0.)
    measured[JOINT]['effort'] = 18.
    try:
        with hold.lock:
            def tick(stamp):
                tools.joints = lambda **_: MeasuredUpperJoints(measured, round(stamp * 1e9))
                tools._check_hold()
            hold.set_target(target, target)
            tick(.10)
            tick(.24)
            hold.set_target({**target, JOINT: .1}, target)
            tick(.26)
            tick(.40)
            hold.pause()
            hold.set_target(target, target)
            tick(.50)
            tick(.50)  # Re-reading one still-fresh sample cannot advance either timer.
            with pytest.raises(UpperProtectionError, match='sustained_effort'):
                tick(.66)
            hold.pause()
    finally:
        tools.close()
