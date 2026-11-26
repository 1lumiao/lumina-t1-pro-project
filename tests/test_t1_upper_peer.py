from contextlib import contextmanager
from threading import Event, Thread
from uuid import uuid4

import pytest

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


def setup_peer(tmp_path, backend_factory=Backend):
    from lumina.t1_upper_peer import MotionPeer

    @contextmanager
    def session(run, cue):
        run.mkdir(parents=True)
        action = ActionSession(run.name, "live", cue, backend_factory)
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


def test_terminal_write_error_preserves_same_run_receipt_and_retries_disk(tmp_path, monkeypatch):
    from lumina import t1_upper_peer

    write = t1_upper_peer.write_packet
    failed = False

    def flaky_write(path, state):
        nonlocal failed
        if path.name == t1_upper_peer.TERMINAL_FILE and not failed:
            failed = True
            raise OSError("terminal write fault")
        write(path, state)

    monkeypatch.setattr(t1_upper_peer, "write_packet", flaky_write)
    peer = setup_peer(tmp_path)
    peer.request(packet("open", cue="取外卖"))
    peer.request(dispatch())
    terminal = peer.request(packet("stop", id=uuid4().hex))
    assert terminal["last_action"]["stop_confirmed"]
    assert terminal["last_action"]["upper_release"]["released"]
    assert terminal["evidence_errors"][t1_upper_peer.TERMINAL_FILE] == "terminal write fault"
    peer.reap()
    assert setup_peer(tmp_path).request(packet("status")) == terminal


def test_stop_release_exception_can_recover_with_original_stop_id(tmp_path):
    class FlakyRelease(Backend):
        failed = False

        def finish_upper_control(self):
            if not self.failed:
                self.failed = True
                raise OSError("lost mode feedback")
            return super().finish_upper_control()

    peer = setup_peer(tmp_path, FlakyRelease)
    peer.request(packet("open", cue="取外卖"))
    peer.request(dispatch())
    stop = packet("stop", id=uuid4().hex)
    first = peer.request(stop)
    assert first["last_action"]["stop_confirmed"]
    assert first["last_action"]["upper_release"]["released"] is False
    assert peer.request(stop)["last_action"]["upper_release"]["released"] is True


def test_transport_close_failure_keeps_confirmed_stop_receipt(tmp_path):
    from lumina.t1_upper_peer import UpperPeer

    motion = setup_peer(tmp_path / "motion")
    run = tmp_path / "brain" / "runs" / RUN
    run.mkdir(parents=True)

    class Transport:
        def request(self, request, cancelled):
            return motion.request(request)

        def close(self):
            raise OSError("SSH 回读通道关闭失败")

    receipt = UpperPeer(run, "取外卖", Transport()).exchange("stop")
    assert receipt["stop_confirmed"]
    assert receipt["cleanup_error"] == "SSH 回读通道关闭失败"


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


@pytest.mark.parametrize('malformed', [False, True])
def test_brain_retries_a_lost_reply_with_the_original_command(tmp_path, malformed):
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
                    if malformed:
                        return {}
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


class LiveHoldBackend(Backend):
    def __init__(self, cancelled):
        super().__init__(cancelled)
        from lumina.t1_upper_hold import UpperHold

        self.fault_trigger = Event()
        self.watcher_entered = Event()
        self.hold = UpperHold(lambda *args: None, self.check_hold, cancelled.is_set)

    def check_hold(self):
        if self.fault_trigger.is_set():
            raise RuntimeError("factory mode changed")

    def dispatch(self, tool, parameters):
        self.dispatched += 1
        self.hold.set_target({"elbow": .6}, {"elbow": 0.})
        return {"verified": True, "holding": True}

    def feedback(self):
        return {"upper_hold": self.hold.snapshot(), "motion_frames": self.dispatched}

    def hold_completion(self, hold_id):
        completion = self.hold.completion(hold_id)
        self.watcher_entered.set()
        return completion

    def confirm_stop(self, tool):
        completion = self.hold.completion(self.hold.snapshot()["hold_id"])
        if completion:
            assert completion.ended.wait(1)
        return super().confirm_stop(tool)

    def finish_upper_control(self):
        self.hold.pause()
        return {"released": True}

    def close(self):
        self.hold.close()


def connected_hold(tmp_path, *, break_first_watch=False):
    from lumina.t1_upper_peer import UpperPeer

    motion = setup_peer(tmp_path / "motion", LiveHoldBackend)
    run = tmp_path / "brain" / "runs" / RUN
    run.mkdir(parents=True)

    class Transport:
        def __init__(self, loss=False):
            self.loss = loss
            self.commands = []
            self.closed = Event()

        def request(self, request, cancelled):
            self.commands.append(request["command"])
            if self.loss:
                self.loss = False
                raise EOFError("watch connection interrupted")
            return motion.request(request, watch_disconnected=cancelled)

        def close(self):
            self.closed.set()

    main, watch = Transport(), Transport(break_first_watch)
    brain = UpperPeer(run, "取外卖", main, watch_transport_factory=lambda: watch)
    command = dispatch()["command"]
    brain.exchange("dispatch", tool=command["tool"], parameters=command["parameters"])
    return brain, motion, main, watch


def test_active_hold_fault_reaches_brain_after_watch_reconnect_without_motion_replay(tmp_path):
    brain, motion, main, watch = connected_hold(tmp_path, break_first_watch=True)
    backend = motion.active.backend
    details, notified = [], Event()

    def fault(detail):
        details.append(detail)
        notified.set()

    cancel_watch = brain.watch_hold(fault)
    try:
        assert backend.watcher_entered.wait(1)
        assert not notified.is_set()
        backend.fault_trigger.set()
        assert notified.wait(1)
        assert details == ["RuntimeError: factory mode changed"]
        assert [command["action"] for command in main.commands] == ["open", "dispatch"]
        assert [command["action"] for command in watch.commands] == ["watch_hold", "watch_hold"]
        assert watch.commands[0] == watch.commands[1]
        assert backend.dispatched == 1
        assert not main.closed.is_set()
    finally:
        cancel_watch()
        brain.exchange("stop")


def test_stop_releases_live_hold_watch_without_reporting_a_fault(tmp_path):
    brain, motion, _, watch = connected_hold(tmp_path)
    backend = motion.active.backend
    details = []
    cancel_watch = brain.watch_hold(details.append)
    try:
        assert backend.watcher_entered.wait(1)
        stop = []
        stop_thread = Thread(target=lambda: stop.append(motion.request(packet("stop", id=uuid4().hex))),
                             daemon=True)
        stop_thread.start()
        stop_thread.join(1)
        assert not stop_thread.is_alive()
        assert stop[0]["last_action"]["stop_confirmed"]
        assert stop[0]["feedback"]["upper_hold"]["fault"] is None
        assert watch.closed.wait(1)
        assert details == []
    finally:
        cancel_watch()


def test_cancelling_watch_closes_only_its_channel_and_keeps_the_hold(tmp_path):
    brain, motion, main, watch = connected_hold(tmp_path)
    backend = motion.active.backend
    details = []
    cancel_watch = brain.watch_hold(details.append)
    try:
        assert backend.watcher_entered.wait(1)
        cancel_watch()
        assert watch.closed.wait(1)
        assert not main.closed.is_set()
        assert brain.exchange("observe")["upper_hold"]["holding"]
        assert details == []
    finally:
        cancel_watch()
        brain.exchange("stop")


def test_watch_rejection_reaches_the_active_run(tmp_path, monkeypatch):
    brain, _, _, watch = connected_hold(tmp_path)
    monkeypatch.setattr(watch, "request", lambda *_: {
        "status": "rejected", "error": "运控会话尚未建立或未留下停稳回执"})
    details, notified = [], Event()

    def fault(detail):
        details.append(detail)
        notified.set()

    cancel_watch = brain.watch_hold(fault)
    try:
        assert notified.wait(1)
        assert details == ["板间持位监听失效：运控会话尚未建立或未留下停稳回执"]
    finally:
        cancel_watch()
        brain.exchange("stop")
