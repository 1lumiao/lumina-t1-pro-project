import threading
import time
import sys
from types import SimpleNamespace

import pytest

from lumina.t1_upper_hold import UpperHold
from lumina.t1_visual_runtime import Robot, wait_for_future
from lumina.t1_factory_tools import validate_parameters
from lumina.t1_motion_modes import CUSTOM_UPPER


def until(predicate):
    deadline = time.monotonic() + 1
    while not predicate() and time.monotonic() < deadline:
        time.sleep(.002)
    assert predicate()


def test_holds_during_model_wait_and_handoff_never_replays_old_target():
    frames = []
    hold = UpperHold(lambda pose, effort: frames.append(dict(pose)), lambda: None, lambda: False)
    try:
        hold.set_target({'arm': .4}, {'arm': .2})
        until(lambda: len(frames) >= 3)
        # The task thread is waiting, as during an HTTP model request.
        time.sleep(.04)
        assert len(frames) >= 5
        hold.pause()
        boundary = len(frames)
        time.sleep(.025)
        assert len(frames) == boundary
        hold.set_target({'arm': .6}, {'arm': .1})
        until(lambda: len(frames) >= boundary + 3)
        assert all(row['arm'] == .6 for row in frames[boundary:])
    finally:
        hold.close()
    count = len(frames)
    time.sleep(.025)
    assert len(frames) == count and not hold.snapshot()['holding']


@pytest.mark.parametrize('cause', ['cancel', 'mode_changed', 'stale_feedback'])
def test_fault_discards_target_and_requires_new_session(cause):
    trigger = threading.Event()
    frames = []
    def check():
        if trigger.is_set() and cause != 'cancel':
            raise RuntimeError(cause)
    hold = UpperHold(lambda *args: frames.append(args), check,
                     lambda: cause == 'cancel' and trigger.is_set())
    try:
        hold.set_target({'arm': .4}, {'arm': 0.})
        until(lambda: bool(frames))
        trigger.set()
        until(lambda: hold.error is not None)
        boundary = len(frames)
        trigger.clear()
        time.sleep(.025)
        assert len(frames) == boundary and hold.snapshot()['target_positions_rad'] is None
        with pytest.raises(RuntimeError):
            hold.set_target({'arm': .5}, {'arm': 0.})
    finally:
        hold.close()


def test_slow_feedback_check_does_not_publish_stale_command():
    frames = []
    hold = UpperHold(lambda *args: frames.append(args), lambda: time.sleep(.11), lambda: False)
    try:
        hold.set_target({'arm': .4}, {'arm': 0.})
        until(lambda: hold.error is not None)
        assert not frames
    finally:
        hold.close()


def test_factory_1014_can_move_without_switching_modes():
    state = SimpleNamespace(is_fallen=False, is_moving=True,
        action_info=SimpleNamespace(action_desc=CUSTOM_UPPER, status=SimpleNamespace(value=100)),
        form_state=SimpleNamespace(current_form=2))
    robot = SimpleNamespace(fresh=lambda *args: state)
    assert Robot.state(robot) is state
    state.is_fallen = True
    with pytest.raises(RuntimeError):
        Robot.state(robot)


def test_model_parameters_are_not_clamped_to_demo_magnitudes():
    validate_parameters('upper_pose', {'targets': {'FL_KNEE_Joint': {'delta_rad': .8}},
        'max_velocity_rad_s': 1.2, 'hold_s': 40, 'finish': 'hold'})
    validate_parameters('upper_release', {'max_velocity_rad_s': .8})
    with pytest.raises(ValueError):
        validate_parameters('upper_pose', {'targets': {'FL_KNEE_Joint': {'position_rad': 9}},
            'max_velocity_rad_s': 1.2, 'hold_s': 0, 'finish': 'hold'})


def test_background_service_wait_does_not_spin_same_node_twice():
    completed = threading.Event()
    worker = threading.Timer(.025, completed.set)
    worker.start()
    try:
        wait_for_future(SimpleNamespace(_feedback_thread=worker), SimpleNamespace(done=completed.is_set), .5)
        assert completed.is_set()
    finally:
        worker.join()


def test_feedback_executor_lifecycle_during_blocking_model_call(monkeypatch):
    ticks = []
    class Executor:
        def __init__(self, context): self.node = None
        def add_node(self, node): self.node = node
        def remove_node(self, node): assert node is self.node; self.node = None
        def spin_once(self, timeout_sec):
            ticks.append(threading.current_thread().name)
            time.sleep(timeout_sec)
        def wake(self): pass
        def shutdown(self): assert self.node is None
    monkeypatch.setitem(sys.modules, 'rclpy.executors', SimpleNamespace(SingleThreadedExecutor=Executor))
    robot = Robot.__new__(Robot)
    robot._feedback_thread = None
    robot.feedback_error = None
    robot.node = SimpleNamespace(executor=None, context=object())
    robot.start_background_feedback()
    try:
        robot.spin(.04)
        assert len(ticks) >= 2 and set(ticks) == {'lumina-feedback'}
    finally:
        robot.close_background_feedback()
    assert robot._feedback_thread is None and robot.feedback_error is None
