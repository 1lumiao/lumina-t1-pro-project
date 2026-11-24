import json
from pathlib import Path
import subprocess
import sys
from tempfile import TemporaryDirectory
import time
from types import SimpleNamespace
import unittest
from unittest.mock import patch
from uuid import uuid4

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT / "src"), str(ROOT / "tools")]

from lumina.t1_action_session import ActionSession, FactoryBackend, SimulatedBackend, TERMINAL
from lumina.t1_factory_tools import FactoryTools, LIMITS
from lumina.t1_motion_modes import ACTION_IDS, CUSTOM_UPPER, WBC
from lumina import t1_teaching_capture


def command(action, **values):
    return {"action": action, "id": uuid4().hex, **values}


def wait_for(session, predicate):
    deadline = time.monotonic() + 4
    while time.monotonic() < deadline:
        state = session.snapshot()
        if predicate(state):
            return state
        time.sleep(.01)
    raise AssertionError(session.snapshot())


class ActionSessionTests(unittest.TestCase):
    def session(self, scenario="normal"):
        session = ActionSession("run", "simulation", "first", lambda cancel: SimulatedBackend(cancel, scenario))
        self.addCleanup(session.close)
        return session

    def start(self, session, revision=1):
        dispatch = command("dispatch", revision=revision, tool="speak", parameters={"text": "test"})
        self.assertEqual(session.request(dispatch)["status"], "tool_received")
        wait_for(session, lambda state: state["status"] == "executing")
        return dispatch

    def test_revision_waits_for_stop_and_same_id_is_not_replayed(self):
        session = self.session()
        first = self.start(session)
        self.assertTrue(session.request(first)["duplicate"])
        with self.assertRaises(ValueError):
            session.request({**first, "parameters": {"text": "different"}})
        session.request(command("modify", cue="second"))
        changed = wait_for(session, lambda state: state["revision"] == 2)
        self.assertTrue(changed["last_action"]["stop_confirmed"])
        self.assertEqual(changed["last_action"]["id"], first["id"])
        with self.assertRaises(ValueError):
            session.request(command("dispatch", revision=1, tool="speak", parameters={"text": "stale"}))
        second = self.start(session, revision=2)
        session.request(command("stop"))
        stopped = wait_for(session, lambda state: state["status"] in TERMINAL)
        self.assertEqual(stopped["status"], "cancelled")
        self.assertEqual(stopped["last_action"]["id"], second["id"])
        self.assertTrue(stopped["last_action"]["stop_confirmed"])

    def test_failure_carries_error_and_independent_stop_evidence(self):
        session = self.session("fault")
        self.start(session)
        end = wait_for(session, lambda state: state["status"] in TERMINAL)
        self.assertEqual(end["status"], "failed")
        self.assertIn("反馈中断", end["last_action"]["error"])
        self.assertTrue(end["last_action"]["stop_confirmed"])

    def test_unconfirmed_stop_prevents_replacement_even_where_user_modified(self):
        session = self.session("unconfirmed")
        self.start(session)
        session.request(command("modify", cue="second"))
        end = wait_for(session, lambda state: state["status"] in TERMINAL)
        self.assertEqual(end["status"], "stop_unconfirmed")
        self.assertEqual(end["revision"], 1)
        self.assertFalse(end["last_action"]["stop_confirmed"])

    def test_finish_requires_verified_action_in_current_revision(self):
        session = self.session()
        with self.assertRaises(ValueError):
            session.request(command("finish", revision=1))
        self.start(session)
        end = wait_for(session, lambda state: state["status"] == "awaiting_decision")
        self.assertEqual(end["last_action"]["status"], "verified")
        self.assertEqual(session.request(command("finish", revision=1))["status"], "completed")

    def test_upper_task_returns_to_factory_control_at_termination(self):
        for outcome in ('finish', 'failed_action', 'stop', 'refused_release'):
            with self.subTest(outcome=outcome):
                info = SimpleNamespace(action_desc=CUSTOM_UPPER, status=SimpleNamespace(value=100),
                                       switch_ready=False)
                state = SimpleNamespace(action_info=info, form_state=SimpleNamespace(current_form=2),
                                        is_fallen=False, is_moving=False)
                switches = []
                readiness_queries = []
                hold = SimpleNamespace(target=True, close=lambda: None)
                hold.pause = lambda: setattr(hold, 'target', False)

                def call(service, request=None):
                    if service == 'GetMcAction':
                        readiness_queries.append(service)
                        return object() if request is None else SimpleNamespace(header=SimpleNamespace(code=0), info=info)
                    if request is None:
                        return SimpleNamespace(command=SimpleNamespace(action=SimpleNamespace(value=0)))
                    self.assertFalse(hold.target)
                    switches.append(request.command.action.value)
                    accepted = outcome != 'refused_release'
                    if accepted:
                        info.action_desc = WBC
                    return SimpleNamespace(response=SimpleNamespace(
                        header=SimpleNamespace(code=0), state=SimpleNamespace(value=1 if accepted else -1)))

                def make_backend(cancel):
                    robot = SimpleNamespace(cancelled=cancel.is_set, fresh=lambda *_: state,
                                            spin=lambda _: None, call=call, motion_frames=0)
                    tools = FactoryTools(robot)
                    tools.upper_control_active = True
                    tools.upper_hold = hold
                    tools.upper_session_home = dict.fromkeys(LIMITS, 0.)
                    tools.battery = lambda: None
                    backend = FactoryBackend.__new__(FactoryBackend)
                    backend.tools = tools
                    backend.feedback = lambda: {'mode': info.action_desc}
                    backend.confirm_stop = lambda _: {'stopped_ns': 123}
                    backend.close = tools.close

                    def dispatch(*_):
                        if outcome == 'failed_action':
                            raise RuntimeError('上肢目标或持位未获得实测确认')
                        return {'verified': True}

                    backend.dispatch = dispatch
                    return backend

                session = ActionSession('run', 'live', 'upper', make_backend)
                self.addCleanup(session.close)
                session.request(command('dispatch', revision=1, tool='upper_joint', parameters={
                    'joint': 'right_shoulder_pitch', 'delta_rad': .1, 'max_velocity_rad_s': .2}))
                if outcome != 'failed_action':
                    wait_for(session, lambda s: s['status'] == 'awaiting_decision')
                    self.assertEqual(switches, [])
                    session.request(command('stop') if outcome == 'stop' else command('finish', revision=1))
                end = wait_for(session, lambda s: s['status'] in TERMINAL)
                expected = {'finish': 'completed', 'failed_action': 'failed', 'stop': 'cancelled', 'refused_release': 'failed'}
                self.assertEqual(end['status'], expected[outcome])
                self.assertFalse(hold.target)
                self.assertEqual(readiness_queries, [])
                self.assertEqual(switches, [ACTION_IDS[WBC]])
                release = end['last_action']['upper_release']
                if outcome == 'refused_release':
                    self.assertFalse(release['released'])
                    self.assertIn('原厂拒绝运动模式请求', release['error'])
                    self.assertEqual(end['feedback']['mode'], CUSTOM_UPPER)
                else:
                    self.assertEqual(release, {'released': True, 'mode': WBC})
                    self.assertEqual(end['feedback']['mode'], WBC)


class JointSourceTests(unittest.TestCase):
    def test_live_feedback_uses_installed_latest_frame_module(self):
        robot = SimpleNamespace(cancelled=lambda: False, joint_frame=None, spin=time.sleep)
        tool = FactoryTools(robot)
        self.addCleanup(tool.close)
        popen = subprocess.Popen
        joints = [{"name": name, "position": .1, "velocity": 0., "effort": 0.} for name in LIMITS]
        legs = [{"name": f"{side}_{axis}_Joint", "position": position, "velocity": .2, "effort": 1.5}
                for side in ("RL", "RR") for axis, position in (
                    ("HIP_ROLL", .1), ("HIP_PITCH", 1.), ("KNEE", -.5), ("FOOT", -10.))]
        script = """
import json, sys, time
stamp = time.time_ns() - int(sys.argv[1])
sec, nanosec = divmod(stamp, 10**9)
print(json.dumps({"header": {"stamp": {"sec": sec, "nanosec": nanosec}},
                  "joints": json.loads(sys.argv[2])}), flush=True)
time.sleep(3)
"""

        def start_aimrt(command, **kwargs):
            config = Path(command[1].split("=", 1)[1])
            age = 25_000_000 if config.name == "t1_joint_feedback_latest.yaml" else 454_000_000
            return popen([sys.executable, "-c", script, str(age), json.dumps(joints + legs)], **kwargs)

        bindings = {"rosidl_runtime_py.convert": SimpleNamespace(message_to_ordereddict=lambda value: value)}
        with TemporaryDirectory() as folder:
            library = Path(folder) / "libdeeptouch_joint_latest.so"
            library.touch()
            with patch.dict(sys.modules, bindings), patch.object(
                    t1_teaching_capture, "LATEST_JOINT_FEEDBACK_LIBRARY", library), patch.object(
                    t1_teaching_capture.subprocess, "Popen", side_effect=start_aimrt):
                self.assertEqual(tool.joints(), dict.fromkeys(LIMITS, .1))
                feedback = tool.current_joint_feedback()
                self.assertEqual(feedback["iceoryx_backend"], "latest")
                self.assertEqual(len(feedback["joints"]), 14)
                self.assertEqual(feedback["joints"]["RR_FOOT_Joint"],
                                 {"position": -10., "velocity": .2, "effort": 1.5})

    def test_fresh_whole_body_feedback_is_readable_when_upper_pose_is_invalid(self):
        now = time.time_ns()
        pose = [{"name": name, "position": .1, "velocity": 0., "effort": 0.} for name in LIMITS]
        pose[0]["position"] = 4.0
        pose.append({"name": "RL_FOOT_Joint", "position": -10., "velocity": float("nan"), "effort": 0.})
        packet = {"header": {"stamp": {"sec": now // 10**9, "nanosec": now % 10**9}}, "joints": pose}
        robot = SimpleNamespace(cancelled=lambda: False, joint_frame=(packet, now, time.monotonic_ns()))
        tool = FactoryTools(robot)
        late_sec, late_ns = divmod(now - 454_000_000, 10**9)
        late_packet = {**packet, "header": {"stamp": {"sec": late_sec, "nanosec": late_ns}}}
        tool.echo = SimpleNamespace(backend="latest", latest=(json.dumps(late_packet), now, time.monotonic_ns()))
        bindings = {"rosidl_runtime_py.convert": SimpleNamespace(message_to_ordereddict=lambda value: value)}
        with patch.dict(sys.modules, bindings):
            with self.assertRaisesRegex(RuntimeError, "上肢反馈无效"):
                tool.joints(wait=False)
        feedback = tool.current_joint_feedback()
        self.assertEqual(feedback["source"], "ros")
        self.assertNotIn("positions_rad", feedback)
        self.assertEqual(feedback["joints"]["RL_FOOT_Joint"],
                         {"position": -10., "velocity": None, "effort": 0.})

    def test_ros_frame_with_invalid_stamp_falls_back_to_fresh_iceoryx(self):
        now, arrival = time.time_ns(), time.monotonic_ns()

        def packet(stamp):
            return {"header": {"stamp": {"sec": stamp // 10**9, "nanosec": stamp % 10**9}},
                    "joints": [{"name": name, "position": 0., "velocity": 0., "effort": 0.} for name in LIMITS]}

        robot = SimpleNamespace(cancelled=lambda: False, joint_frame=(packet(0), now, arrival))
        tool = FactoryTools(robot)
        sample = packet(now - 25_000_000)
        tool.echo = SimpleNamespace(backend="echo", latest=(json.dumps(sample), now, arrival))
        bindings = {"rosidl_runtime_py.convert": SimpleNamespace(message_to_ordereddict=lambda value: value)}
        with patch.dict(sys.modules, bindings):
            self.assertEqual(tool.joints(wait=False), dict.fromkeys(LIMITS, 0.))
            feedback = tool.current_joint_feedback()
            self.assertEqual(feedback["source"], "iceoryx")
            self.assertEqual(feedback["received_ns"], now)
            self.assertEqual(feedback["source_ns"], now - 25_000_000)
            self.assertEqual(tool.joints(wait=False), dict.fromkeys(LIMITS, 0.))
            tool.echo.latest = (json.dumps(sample), time.time_ns(), time.monotonic_ns())
            with self.assertRaisesRegex(RuntimeError, "重复"):
                tool.joints(wait=False)
            tool.echo.latest = (json.dumps(sample), now, arrival - 200_000_000)
            with self.assertRaisesRegex(RuntimeError, "接收过期"):
                tool.joints(wait=False)
