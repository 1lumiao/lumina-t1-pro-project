from contextlib import contextmanager
from threading import Event, Thread
from uuid import uuid4

from lumina.t1_action_session import ActionSession


RUN = "20261122_184935_teaching_c918725a"


class Backend:
    def __init__(self, cancelled):
        self.cancelled = cancelled
        self.active = Event()
        self.holding = False
        self.dispatched = 0

    def feedback(self):
        return {"upper_hold": {"holding": self.holding}, "motion_frames": self.dispatched}

    def dispatch(self, tool, parameters):
        self.dispatched += 1
        if parameters["finish"] == "return":
            self.active.set()
            self.cancelled.wait()
            raise InterruptedError("stopped")
        self.holding = True
        return {"verified": True, "holding": True}

    def confirm_stop(self, tool):
        return {"stopped_ns": 42}

    def finish_upper_control(self):
        self.holding = False
        return {"released": True}

    def close(self):
        pass


def setup_peer(tmp_path):
    from lumina.t1_upper_peer import MotionPeer

    @contextmanager
    def session(run, cue):
        run.mkdir(parents=True)
        action = ActionSession(run.name, "live", cue, Backend)
        try:
            yield action
        finally:
            action.close()

    return MotionPeer(tmp_path, session)


def packet(action, **kwargs):
    return {"run_id": RUN, "command": {"action": action, **kwargs}}


def dispatch(finish="hold"):
    return packet("dispatch", id=uuid4().hex, revision=1, tool="upper_pose",
                  parameters={"targets": {"left_elbow": {"position_rad": .6}},
                              "max_velocity_rad_s": .4, "finish": finish})


def test_lost_reply_preserves_hold_and_reconnect_reuses_the_same_action(tmp_path):
    peer = setup_peer(tmp_path)
    assert peer.request(packet("open", cue="取外卖"))["status"] == "awaiting_decision"
    command = dispatch()
    peer.request(command)  # Transport can close after the worker has accepted and executed this request.
    assert peer.request(packet("open", cue="取外卖"))["feedback"]["upper_hold"]["holding"]
    replay = peer.request(command)
    assert replay["last_action"]["id"] == command["command"]["id"]
    assert replay["feedback"]["motion_frames"] == 1
    terminal = peer.request(packet("stop", id=uuid4().hex))
    assert terminal["last_action"]["stop_confirmed"]
    assert terminal["last_action"]["upper_release"]["released"]
    assert setup_peer(tmp_path).request(packet("open", cue="取外卖")) == terminal


def test_independent_stop_interrupts_an_action_waiting_for_a_receipt(tmp_path):
    peer = setup_peer(tmp_path)
    peer.request(packet("open", cue="取外卖"))
    action = peer.active.backend
    replies = []
    thread = Thread(target=lambda: replies.append(peer.request(dispatch("return"))), daemon=True)
    thread.start()
    assert action.active.wait(1)
    terminal = peer.request(packet("stop", id=uuid4().hex))
    thread.join(1)
    assert not thread.is_alive()
    assert terminal["status"] == "cancelled"
    assert terminal["last_action"]["stop_confirmed"]
    assert replies[0]["status"] == "cancelled"


def test_cancel_that_arrives_before_open_prevents_a_late_dispatch(tmp_path):
    peer = setup_peer(tmp_path)
    terminal = peer.request(packet("stop", id=uuid4().hex))
    assert terminal["status"] == "cancelled"
    assert peer.request(packet("open", cue="取外卖")) == terminal
    assert peer.active is None


def test_brain_retries_a_lost_reply_with_the_original_command(tmp_path):
    from lumina.t1_upper_peer import UpperPeer

    motion = setup_peer(tmp_path / "motion")
    run = tmp_path / "brain" / "runs" / RUN
    run.mkdir(parents=True)

    class Transport:
        def __init__(self):
            self.commands = []
            self.reconnects = 0

        def request(self, request, cancelled):
            reply = motion.request(request)
            if request["command"]["action"] == "dispatch":
                self.commands.append(request["command"])
                if len(self.commands) == 1:
                    raise EOFError("reply lost")
            return reply

        def close(self):
            self.reconnects += 1

    transport = Transport()
    brain = UpperPeer(run, "取外卖", transport)
    result = brain.exchange("dispatch", **{k: v for k, v in dispatch()["command"].items()
                                          if k in ("tool", "parameters")})
    assert transport.reconnects == 1
    assert len(transport.commands) == 2 and transport.commands[0] == transport.commands[1]
    assert result["holding"] and result["motion_frames"] == 1
    assert brain.exchange("stop")["stop_confirmed"]
