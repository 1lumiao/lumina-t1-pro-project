"""Board-to-board upper control. A transport owns no motion state."""
import contextlib
import json
import os
import select
import socket
import subprocess
import sys
import threading
import time
from uuid import NAMESPACE_URL, uuid4, uuid5

from .t1_action_session import TERMINAL, UPPER_TOOLS, upper_stop_receipt
from .t1_dialogue_model import MAX_REPLY, UPPER_STOP_WAIT_S, json_bytes, write_packet
from .t1_teaching_capture import cancellation_file, session_path


SOCKET_NAME = "upper-peer.sock"
CLIENT_CONFIG = "upper-peer-client.json"
STARTED = "upper-peer-started"
TERMINAL_FILE = "control-terminal.json"


class MotionPeer:
    def __init__(self, workspace, open_session):
        self.workspace = workspace
        self.open_session = open_session
        self.lock = threading.Lock()
        self.active = self.run = self.resources = None
        self.pending_archive = {}

    def _flush_archives(self):
        for path, state in list(self.pending_archive.items()):
            try:
                write_packet(path / TERMINAL_FILE, state)
            except OSError as error:
                state.setdefault("evidence_errors", {})[TERMINAL_FILE] = str(error)
            else:
                del self.pending_archive[path]

    def _archive_terminal(self):
        if self.active is not None and self.active.status in TERMINAL and not self.active.stop_needs_recovery():
            run, resources = self.run, self.resources
            state = self.active.snapshot()
            self.active = self.run = self.resources = None
            try:
                resources.close()
            except Exception as error:
                state["cleanup_error"] = str(error)
            self.pending_archive[run] = state
        self._flush_archives()

    def reap(self):
        with self.lock:
            self._archive_terminal()

    def _watch_hold(self, run, hold_id, disconnected):
        with self.lock:
            if run == self.run:
                backend = self.active.backend
            else:
                terminal = run / TERMINAL_FILE
                state = self.pending_archive.get(run)
                if state is None and terminal.is_file():
                    state = json.loads(terminal.read_bytes())
                if state is None:
                    raise ValueError("本次运控会话尚未建立或未留下停稳回执")
                hold = state["feedback"].get("upper_hold", {})
                fault = hold.get("hold_fault") if hold.get("hold_id") == hold_id else None
                return {"status": "hold_ended", "fault": fault}
        # The control lock stays available to release or stop this same hold.
        completion = backend.hold_completion(hold_id)
        fault = completion.wait(disconnected) if completion is not None else None
        return {"status": "hold_ended", "fault": fault}

    def request(self, packet, *, watch_disconnected=None):
        command = packet["command"]
        action = command["action"]
        if action == "probe":
            return {"status": "ready", "motion_commands_sent": False}
        run = session_path(self.workspace, packet["run_id"])
        if action == "watch_hold":
            return self._watch_hold(run, command["hold_id"], watch_disconnected)
        with self.lock:
            self._archive_terminal()
            terminal = run / TERMINAL_FILE
            if run in self.pending_archive:
                return self.pending_archive[run]
            if terminal.is_file():
                return json.loads(terminal.read_bytes())
            if run != self.run:
                if run.exists():
                    raise ValueError("本次运控会话已退出，未留下停稳回执")
                if action == "stop":
                    run.mkdir(parents=True)
                    state = {"run_id": run.name, "status": "cancelled",
                             "last_action": {"stop_confirmed": True}, "feedback": {"motion_frames": 0}}
                    self.pending_archive[run] = state
                    self._flush_archives()
                    return state
                if self.active is not None or action != "open":
                    raise ValueError("另一个任务正在使用运控板或本次会话尚未建立")
                cue = command["cue"]
                if not isinstance(cue, str) or not cue.strip():
                    raise ValueError("缺少本次任务口令")
                with contextlib.ExitStack() as resources:
                    self.active = resources.enter_context(self.open_session(run, cue))
                    self.resources = resources.pop_all()
                    self.run = run
            session = self.active
            if action in ("open", "status"):
                return session.snapshot()
            if action != "stop" and (action != "dispatch" or command.get("tool") not in UPPER_TOOLS):
                raise ValueError("板间会话只执行上肢工具与停止")
            if action == "stop" and session.active is None and session.last is None:
                session.status = "cancelled"
                session.last = {"stop_confirmed": True}
                state = session.snapshot()
                self._archive_terminal()
                return state
            session.request(command)
            worker = session.worker
        # A second connection can submit a stop while this request awaits its receipt.
        if worker is not None:
            worker.join()
        with self.lock:
            self._archive_terminal()
            if run in self.pending_archive:
                return self.pending_archive[run]
            if terminal.is_file():
                return json.loads(terminal.read_bytes())
            return session.snapshot()


def serve(workspace, open_session):
    import socketserver

    peer = MotionPeer(workspace, open_session)

    class Handler(socketserver.StreamRequestHandler):
        def disconnected(self):
            readable, _, _ = select.select([self.connection], [], [], 0)
            return bool(readable) and not self.connection.recv(1, socket.MSG_PEEK)

        def handle(self):
            while line := self.rfile.readline(MAX_REPLY + 1):
                try:
                    if len(line) > MAX_REPLY:
                        return
                    result = peer.request(json.loads(line), watch_disconnected=self.disconnected)
                except (OSError, RuntimeError, ValueError, KeyError, TypeError) as error:
                    result = {"status": "rejected", "error": str(error)}
                try:
                    self.wfile.write(json_bytes(result))
                except (BrokenPipeError, ConnectionResetError):
                    return

    class Server(socketserver.ThreadingUnixStreamServer):
        daemon_threads = True

        def service_actions(self):
            peer.reap()

    path = workspace / SOCKET_NAME
    path.unlink(missing_ok=True)  # The systemd unit runs a single listener.
    with Server(str(path), Handler) as server:
        path.chmod(0o600)
        if address := os.environ.get("NOTIFY_SOCKET"):
            with socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM) as ready:
                ready.sendto(b"READY=1", "\0" + address[1:] if address.startswith("@") else address)
        server.serve_forever()


class SshTransport:
    def __init__(self, workspace):
        self.workspace = workspace
        self.process = None

    def request(self, packet, cancelled):
        if self.process is None:
            config = json.loads((self.workspace / CLIENT_CONFIG).read_bytes())
            args = ["ssh", "-F", "/dev/null", "-T", "-o", "BatchMode=yes",
                    "-o", "StrictHostKeyChecking=yes", "-o", "GlobalKnownHostsFile=/dev/null",
                    "-o", f"UserKnownHostsFile={self.workspace / 'upper-peer-known-hosts'}",
                    "-o", "IdentitiesOnly=yes", "-o", "ServerAliveInterval=5",
                    "-o", "ServerAliveCountMax=2", "-o", "ConnectTimeout=5",
                    "-o", "ControlMaster=auto", "-o", "ControlPersist=yes",
                    "-o", f"ControlPath={self.workspace / 'upper-peer-ssh'}",
                    "-i", str(self.workspace / "upper-peer-key"), config["target"]]
            self.process = subprocess.Popen(args, stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                                            stderr=subprocess.PIPE, bufsize=0)
        process = self.process
        data = json_bytes(packet)
        process.stdin.write(data)
        response = bytearray()
        retry_at = (time.monotonic() + UPPER_STOP_WAIT_S
                    if packet["command"]["action"] == "stop" else None)
        while not cancelled():
            if retry_at is not None and time.monotonic() >= retry_at:
                raise EOFError("未收到本次停止回执，正在续接同一停止请求")
            readable, _, _ = select.select([process.stdout], [], [], .1)
            if not readable:
                continue
            chunk = os.read(process.stdout.fileno(), 65536)
            if not chunk:
                error = (os.read(process.stderr.fileno(), 65536).decode(errors="replace").strip()
                         if select.select([process.stderr], [], [], 0)[0] else "")
                if "Host key verification failed" in error or "Permission denied" in error:
                    raise ValueError(error)
                raise EOFError(error or "板间通道已关闭")
            response.extend(chunk)
            if response.endswith(b"\n"):
                try:
                    return json.loads(response)
                except (ValueError, UnicodeError, RecursionError) as error:
                    raise EOFError(f"板间回执无法读取：{error}") from error
        raise InterruptedError("运行已取消")

    def close(self):
        if self.process is not None:
            process, self.process = self.process, None
            if process.poll() is None:
                with contextlib.suppress(OSError):
                    process.kill()
            for stream in (process.stdin, process.stdout, process.stderr):
                with contextlib.suppress(OSError):
                    stream.close()
            process.wait()


class UpperPeer:
    def __init__(self, run, cue, transport=None, *, watch_transport_factory=None):
        self.run, self.cue = run, cue
        self.cancelled = cancellation_file(run).exists
        self.transport = transport or SshTransport(run.parent.parent)
        self.watch_transport_factory = watch_transport_factory or (lambda: SshTransport(run.parent.parent))
        self.lock = threading.Lock()
        self.opened = self.dispatched = False
        self.hold_id = None
        self.closing = threading.Event()
        self.idle = None

    @property
    def started(self):
        return (self.run / STARTED).is_file()

    def _request(self, command, *, stop=False, spin=False, transport=None, watch_stop=None):
        def cancelled():
            if spin and self.idle:
                self.idle(.001)
            return not stop and (self.closing.is_set() or self.cancelled()
                                 or (watch_stop is not None and watch_stop.is_set()))

        transport = transport or self.transport
        packet = {"run_id": self.run.name, "command": command}
        failure = None
        while not cancelled():
            try:
                reply = transport.request(packet, cancelled)
                if (not isinstance(reply, dict) or not isinstance(reply.get("status"), str) or not reply["status"]
                        or any(reply.get(key) is not None and not isinstance(reply[key], dict)
                               for key in ("feedback", "last_action"))):
                    raise EOFError("板间回执格式无效，正在核对同一请求")
            except InterruptedError:
                transport.close()
                raise
            except (EOFError, BrokenPipeError, ConnectionResetError) as error:
                transport.close()
                if failure != str(error):
                    failure = str(error)
                    print(f"板间上肢通信续接 {self.run.name}: {failure}", file=sys.stderr, flush=True)
                    if stop:
                        try:
                            write_packet(self.run / "upper-peer-recovery.json",
                                         {"status": "stop_pending", "error": failure})
                        except OSError:
                            pass
                if watch_stop is None:
                    time.sleep(.25)
                else:
                    watch_stop.wait(.25)
                continue
            if reply["status"] == "rejected":
                raise RuntimeError(reply.get("error") or "运控拒绝本次请求")
            return reply
        raise InterruptedError("运行已取消")

    def _open(self, *, spin=False):
        if not self.opened:
            (self.run / STARTED).touch()
            state = self._request({"action": "open", "cue": self.cue}, spin=spin)
            if state["status"] in TERMINAL:
                if self.cancelled():
                    raise InterruptedError("运行已取消")
                raise RuntimeError("本次运控会话已结束")
            self.opened = True
            return state
        return None

    def warmup(self):
        (self.run / STARTED).touch()

        def prepare():
            try:
                with self.lock:
                    self._open()
            except (OSError, RuntimeError, ValueError):
                # The actual call reports a permanent failure, or reconnects on loss.
                return
        threading.Thread(target=prepare, daemon=True).start()

    def watch_hold(self, on_fault):
        """Observe the current hold on an independent multiplexed SSH channel."""
        hold_id = self.hold_id
        stopped = threading.Event()

        def watch():
            transport = None
            try:
                transport = self.watch_transport_factory()
                result = self._request({"action": "watch_hold", "hold_id": hold_id},
                                       transport=transport, watch_stop=stopped)
                fault = result.get("fault") if result["status"] == "hold_ended" else None
            except InterruptedError:
                return
            except (OSError, RuntimeError, ValueError) as error:
                fault = f"板间持位监听失效：{error}"
            finally:
                if transport is not None:
                    transport.close()
            if isinstance(fault, str) and fault and not (stopped.is_set() or self.closing.is_set() or self.cancelled()):
                on_fault(fault)

        if hold_id is not None:
            threading.Thread(target=watch, name="lumina-upper-watch", daemon=True).start()
        return stopped.set

    def _remember_hold(self, state):
        feedback = state.get("feedback", {})
        self.hold_id = feedback.get("upper_hold", {}).get("hold_id")
        return feedback

    def exchange(self, operation, **payload):
        if operation == "stop":
            self.closing.set()
        with self.lock:
            if operation == "stop":
                command = {"action": "stop", "id": uuid5(NAMESPACE_URL, self.run.name + "/upper-stop").hex}
                receipt = None
                try:
                    receipt = upper_stop_receipt(self._request(command, stop=True, spin=True), self.dispatched)
                finally:
                    try:
                        self.transport.close()
                    except (OSError, RuntimeError) as error:
                        if receipt is not None:
                            receipt["cleanup_error"] = str(error)
                return receipt
            opened = self._open(spin=True)
            if operation == "observe":
                return self._remember_hold(opened or self._request({"action": "status"}, spin=True))
            request_id = uuid4().hex
            self.dispatched = True
            state = self._request({"action": "dispatch", "id": request_id, "revision": 1, **payload}, spin=True)
            if self.cancelled():
                raise InterruptedError("运行已取消")
            receipt = state.get("last_action") or {}
            feedback = self._remember_hold(state)
            result = {**receipt.get("result", {}), "tool": payload["tool"],
                      "control_request_id": request_id, "control_status": receipt.get("status"),
                      "motion_frames": feedback.get("motion_frames", 0)}
            if receipt.get("id") != request_id or receipt.get("status") not in ("verified", "unverified"):
                result.update(verified=False, upper_execution_failed=True,
                              error=receipt.get("error") or "原厂上肢执行未确认")
            result.update({key: receipt[key] for key in ("detail", "stop_confirmed", "stopped_ns", "stop_error")
                           if key in receipt})
            return result
