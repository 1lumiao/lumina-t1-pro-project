"""Offline MC position servo with first-order damping and the measured static gain."""

import math
import sys
import threading
import time
from types import SimpleNamespace

import pytest

from lumina import t1_factory_tools as factory
from lumina import t1_upper_hold as hold_runtime
from lumina.t1_upper_compensation import UpperCompensation
from lumina.t1_upper_protection import MeasuredUpperJoints, UpperProtectionError


PITCH = 'FR_HIP_PITCH_Joint'
HOME, GOAL, SPEED = 1.48, 2.63593, .49


class ArmPlant:
    def __init__(self, monkeypatch):
        self.now = 100.
        self.positions = dict.fromkeys(factory.LIMITS, 0.)
        self.positions[PITCH] = HOME
        self.desired = self.positions.copy()
        self.efforts = dict.fromkeys(self.positions, 0.)
        self.velocities = self.efforts.copy()
        self.bag = 0.
        self.blocked = False
        self.frames = []
        self.trajectory_frames = 0
        self.condition = threading.Condition()
        state = SimpleNamespace(action_info=SimpleNamespace(action_desc=factory.CUSTOM_UPPER,
                                                            status=SimpleNamespace(value=100)),
                                form_state=SimpleNamespace(current_form=2), is_fallen=False, is_moving=False)
        robot = SimpleNamespace(fresh=lambda *_: state, latest={'/aima/mc/common/state': (state, 0)},
                                cancelled=lambda: False, motion_frames=0, spin=self.advance,
                                start_background_feedback=lambda: None)
        self.tools = factory.FactoryTools(robot)
        self.tools.battery = lambda: None
        self.tools.joints = self.joints
        self.tools._publish_upper = self.publish
        self.tools.arm_publisher = SimpleNamespace(get_subscription_count=lambda: 1)
        self.tools.set_action = lambda _: setattr(state.action_info, 'action_desc', factory.WBC)
        self.tools.await_mode = lambda *_, **__: None
        clock = SimpleNamespace(monotonic=lambda: self.now, time_ns=time.time_ns)
        monkeypatch.setattr(factory, 'time', clock)
        monkeypatch.setattr(hold_runtime, 'time', clock)
        monkeypatch.setitem(sys.modules, 'rclpy.qos', SimpleNamespace(qos_profile_sensor_data=None))
        monkeypatch.setitem(sys.modules, 'rosidl_runtime_py.utilities', SimpleNamespace(get_message=None))

    def load(self, joint):
        if joint != PITCH:
            return 0.
        # Lever arm decreases near the tucked pose, full 1.8 Nm over the final 0.45 rad.
        lever = min(1., max(0., (self.positions[joint] - HOME) / .70))
        return 1.8 * lever + self.bag

    def advance(self, dt):
        alpha = -math.expm1(-dt / .10)
        for name, q in self.positions.items():
            equilibrium = self.desired[name] + (self.efforts[name] - self.load(name)) / 20.
            step = 0. if self.blocked else alpha * (equilibrium - q)
            self.positions[name] += step
            self.velocities[name] = step / dt if dt else 0.
        self.now += dt

    def joints(self, *, full=False, **_):
        if not full:
            return self.positions.copy()
        return MeasuredUpperJoints(
            ((n, dict(position=q, velocity=self.velocities[n],
                      effort=20. * (self.desired[n] - q) + self.efforts[n]))
             for n, q in self.positions.items()), round(self.now * 1e9))

    def publish(self, commands):
        for n, position, _, effort in commands:
            self.desired[n], self.efforts[n] = position, effort
        with self.condition:
            self.frames.append((self.now, self.desired[PITCH], self.positions[PITCH], self.efforts[PITCH]))
            self.tools.robot.motion_frames += 1
            if not self.tools.upper_hold or threading.current_thread() is not self.tools.upper_hold.thread:
                self.trajectory_frames = len(self.frames)
            self.condition.notify_all()

    def pose(self, finish='hold'):
        return self.tools.dispatch('upper_pose', dict(targets={PITCH: {'position_rad': GOAL, 'effort_nm': 0.}},
                                                      max_velocity_rad_s=SPEED, finish=finish))

    def hold_for(self, seconds):
        frames = []
        for _ in range(round(seconds / .02)):
            with self.tools.upper_hold.lock:
                self.advance(.02)
            with self.condition:
                assert self.condition.wait_for(lambda: self.frames[-1][0] == self.now, timeout=1.)
                frames.append(self.frames[-1])
        return frames


@pytest.fixture
def plant(monkeypatch):
    arm = ArmPlant(monkeypatch)
    yield arm
    arm.tools.close()


def test_real_lift_bag_on_off_and_release(plant, record_property):
    receipt = plant.pose()
    assert receipt['verified'] and receipt['target_reached'] and receipt['hold_verified']
    end = next(i for i, f in enumerate(plant.frames) if f[1] == GOAL)
    lift = plant.frames[:plant.trajectory_frames]
    assert abs(receipt['observed_positions_rad'][PITCH] - GOAL) < .05
    assert lift[end][0] - lift[0][0] == pytest.approx(1.5 * (GOAL - HOME) / SPEED, abs=.011)
    assert lift[-1][0] - lift[end][0] < .90
    assert max(f[2] for f in lift) <= GOAL + .005
    assert 0. < receipt['feedforward_effort_nm'][PITCH] <= 1.9
    assert lift[-1][3] == receipt['feedforward_effort_nm'][PITCH]
    record_property('lift_endpoint_to_verified_s', lift[-1][0] - lift[end][0])
    record_property('lift_final_error_rad', GOAL - lift[-1][2])
    plant.hold_for(3.)
    hold = plant.tools.upper_hold
    with hold.lock:
        assert hold.snapshot()['feedforward_effort_nm'][PITCH] == plant.frames[-1][3]
        assert plant.frames[-1][3] == pytest.approx(1.8, abs=.10)
        plant.bag = 2.5
    loaded = plant.hold_for(4.)
    with hold.lock:
        assert abs(plant.positions[PITCH] - GOAL) < .006
        assert hold.snapshot()['feedforward_effort_nm'][PITCH] == pytest.approx(4.3, abs=.12)
        plant.bag = 0.
    unloaded = plant.hold_for(4.)
    for frames in (loaded, unloaded):
        assert max(abs(b[3]-a[3]) / (b[0]-a[0]) for a, b in zip(frames, frames[1:])) <= 2.51
        assert abs(frames[-1][2] - GOAL) < .006
    assert max(f[2] for f in loaded) <= GOAL + .006
    assert max(f[2] for f in unloaded) < GOAL + .125
    assert min(f[2] for f in unloaded) >= GOAL - .006
    record_property('loaded_final_nm', loaded[-1][3])
    record_property('loaded_final_error_rad', GOAL - loaded[-1][2])
    record_property('unloaded_peak_rise_rad', max(f[2] for f in unloaded) - GOAL)
    record_property('unloaded_final_error_rad', GOAL - unloaded[-1][2])
    for name, frames in [('loaded', loaded), ('unloaded', unloaded)]:
        last_outside = max(i for i, f in enumerate(frames) if abs(f[2] - GOAL) > .05)
        recovery = frames[last_outside+1][0] - frames[0][0] + .02
        assert recovery < 2.
        record_property(name + '_back_in_tolerance_s', recovery)
    with hold.lock:
        before = plant.frames[-1][3]
        boundary = len(plant.frames)
        release = plant.tools.dispatch('upper_release', {'max_velocity_rad_s': SPEED})
    frames = plant.frames[boundary:]
    assert frames[0][3] == pytest.approx(before) and before == pytest.approx(1.8, abs=.12)
    assert all(-1e-12 <= a[3]-b[3] <= 4.01*(b[0]-a[0]) for a, b in zip(frames, frames[1:]))
    assert frames[-1][3] == release['feedforward_effort_nm'][PITCH] == 0.
    assert release['returned'] and release['verified'] and release['released']
    assert abs(frames[-1][2] - HOME) < .05
    assert not hold.snapshot()['holding']


@pytest.mark.parametrize('feedback_ticks', [1, 5, 10, 15])
def test_static_sag_convergence_at_different_feedback_rates(feedback_ticks, record_property):
    comp = UpperCompensation()
    actual, previous = GOAL - .085, 0.
    entered = near_load = None
    for i in range(401):
        now = i * .01
        if i % feedback_ticks == 0:
            measured = MeasuredUpperJoints({PITCH: {'position': actual}}, round(now * 1e9))
        effort = comp.update({PITCH: 0.}, {PITCH: GOAL}, measured, now, velocities={PITCH: 0.})[PITCH]
        assert abs(effort - previous) <= .040001
        previous = effort
        if abs(actual - GOAL) < .05 and entered is None:
            entered = now
        if effort >= 1.71 and near_load is None:
            near_load = now
        actual += -math.expm1(-.01/.10) * (GOAL + (effort - 1.8) / 20. - actual)
        assert actual < GOAL + .005
    assert entered is not None and entered < .7
    assert near_load is not None and near_load < 2.
    assert abs(GOAL - actual) <= .0041
    record_property('in_tolerance_s', entered)
    record_property('ninety_five_percent_s', near_load)
    record_property('steady_nm', previous)


def test_return_unwinds_actual_effort_after_verifying_outbound_target(plant):
    receipt = plant.pose(finish='return')
    assert receipt['verified'] and receipt['hold_verified'] and receipt['returned']
    assert max(f[3] for f in plant.frames) > 1.
    assert plant.frames[-1][3] == receipt['feedforward_effort_nm'][PITCH] == 0.
    assert abs(plant.positions[PITCH] - HOME) < .05


def test_recorded_left_shoulder_roll_pitch_and_elbow_target(plant):
    elbow, roll = 'FR_KNEE_Joint', 'FR_HIP_ROLL_Joint'
    plant.desired[elbow] = plant.positions[elbow] = .52
    gravity = plant.load
    plant.load = lambda joint: .6886 if joint == elbow else gravity(joint)
    targets = {n: {'position_rad': pos, 'effort_nm': 0.}
               for n, pos in [(PITCH, GOAL), (elbow, .58655), (roll, .03128)]}
    receipt = plant.tools.dispatch('upper_pose', dict(targets=targets, max_velocity_rad_s=SPEED))
    assert receipt['verified'] and receipt['target_reached'] and receipt['hold_verified']
    for n, target in targets.items():
        assert abs(receipt['observed_positions_rad'][n] - target['position_rad']) < .05
    assert receipt['feedforward_effort_nm'][elbow] > 0.


def test_second_pose_keeps_learned_trim_and_short_home_leg_reports_residual_load(plant):
    # The saved home itself now needs gravity support. Zero effort cannot also verify this pose.
    plant.desired[PITCH] = plant.positions[PITCH] = GOAL
    assert plant.pose()['verified']
    plant.hold_for(2.)
    hold = plant.tools.upper_hold
    with hold.lock:
        prior = hold.snapshot()['feedforward_effort_nm'][PITCH]
        index = len(plant.frames)
        next_pose = plant.tools.dispatch('upper_pose', dict(targets={'FR_KNEE_Joint': {'delta_rad': .1}},
                                                            max_velocity_rad_s=SPEED))
        assert plant.frames[index][3] == pytest.approx(prior)
        assert hold.snapshot()['requested_effort_nm'][PITCH] == 0.
        assert next_pose['verified']
        assert next_pose['feedforward_effort_nm'][PITCH] == pytest.approx(prior, abs=.1)
        index = len(plant.frames)
        release = plant.tools.upper_release(1.)
    frames = plant.frames[index:]
    assert frames[0][3] == pytest.approx(next_pose['feedforward_effort_nm'][PITCH])
    assert frames[-1][3] == release['feedforward_effort_nm'][PITCH] == 0.
    assert all(0. <= a[3]-b[3] <= 4.01*(b[0]-a[0]) for a, b in zip(frames, frames[1:]))
    assert not release['verified'] and not release['returned']


@pytest.mark.parametrize(('base', 'limit'), [(1., 7.), (59., 60.), (-59., -60.)])
def test_saturation_has_no_hidden_windup_and_stale_feedback_adds_no_more(base, limit):
    comp = UpperCompensation()
    direction = math.copysign(1., base)
    target = {PITCH: 0.}
    def tick(i, error, stamp=None, speed=0.):
        measured = MeasuredUpperJoints({PITCH: {'position': -error}}, (i if stamp is None else stamp)*10_000_000)
        return comp.update({PITCH: base}, target, measured, i*.01, velocities={PITCH: speed})[PITCH]
    assert tick(0, 0.) == base
    assert tick(1, .003) == base
    assert tick(2, .08, speed=.49) == base
    for i in range(3, 401):
        effort = tick(i, direction*.11)
    assert effort == limit
    assert tick(401, -direction*.10) == pytest.approx(limit - direction*.04)
    for i in range(402, 421):
        assert tick(i, -direction*.10, stamp=401) == pytest.approx(limit - direction*.04)
    assert tick(421, direction*.30) == pytest.approx(limit - direction*.04)


def test_blocked_shoulder_freezes_before_factory_stall(plant):
    plant.blocked = True
    with pytest.raises(UpperProtectionError) as caught:
        plant.pose()
    assert caught.value.detail['kind'] == 'tracking_stall'
    blocked = [f[3] for f in plant.frames if f[1] - f[2] > .22]
    assert len(blocked) > 5 and max(blocked) == min(blocked)
    assert max(abs(f[3]) for f in plant.frames) <= 6.
    assert not plant.tools.upper_status()['holding']


@pytest.mark.parametrize('next_position', [0., .25, -.08])
def test_new_trajectory_command_cannot_accumulate_against_old_error(next_position):
    comp = UpperCompensation()
    measured = {PITCH: {'position': 0.}}
    base, old, speed = {PITCH: .6}, {PITCH: .08}, {PITCH: 0.}
    comp.update(base, old, measured, 0., velocities=speed)
    applied = comp.update(base, old, measured, .02, velocities=speed, commanded={PITCH: next_position})
    assert applied == base
