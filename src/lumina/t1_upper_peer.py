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
from .t1_dialogue_model import MAX_REPLY, json_bytes, write_packet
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

    def _archive_terminal(self):
        if self.active is None or self.active.status not in TERMINAL:
            return
        write_packet(self.run / TERMINAL_FILE, self.active.snapshot())
        self.resources.close()
        self.active = self.run = self.resources = None

    def reap(self):
        with self.lock:
            self._archive_terminal()

    def request(self, packet):
        command = packet["command"]
        action = command["action"]
        if action == "probe":
            return {"status": "ready", "motion_commands_sent": False}
        run = session_path(self.workspace, packet["run_id"])
        with self.lock:
            self._archive_terminal()
            terminal = run / TERMINAL_FILE
            if terminal.is_file():
                return json.loads(terminal.read_bytes())
            if run != self.run:
                if run.exists():
                    raise ValueError("本次运控会话已退出，未留下停稳回执")
                if action == "stop":
                    run.mkdir(parents=True)
                    state = {"run_id": run.name, "status": "cancelled",
                             "last_action": {"stop_confirmed": True}, "feedback": {"motion_frames": 0}}
                    write_packet(terminal, state)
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
            if terminal.is_file():
                return json.loads(terminal.read_bytes())
            state = session.snapshot()
            self._archive_terminal()
            return state


def serve(workspace, open_session):
    import socketserver

    peer = MotionPeer(workspace, open_session)

    class Handler(socketserver.StreamRequestHandler):
        def handle(self):
            while line := self.rfile.readline(MAX_REPLY + 1):
                try:
                    if len(line) > MAX_REPLY:
                        return
                    result = peer.request(json.loads(line))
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
        while not cancelled():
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
                return json.loads(response)
        raise InterruptedError("运行已取消")

    def close(self):
        if self.process is not None:
            process, self.process = self.process, None
            if process.poll() is None:
                process.kill()
            for stream in (process.stdin, process.stdout, process.stderr):
                stream.close()
            process.wait()


class UpperPeer:
    def __init__(self, run, cue, transport=None):
        self.run, self.cue = run, cue
        self.cancelled = cancellation_file(run).exists
        self.transport = transport or SshTransport(run.parent.parent)
        self.lock = threading.Lock()
        self.opened = self.dispatched = False
        self.failure = None
        self.closing = threading.Event()
        self.idle = None

    @property
    def started(self):
        return (self.run / STARTED).is_file()

    def _request(self, command, *, stop=False, spin=False):
        def cancelled():
            if spin and self.idle:
                self.idle(.001)
            return not stop and (self.closing.is_set() or self.cancelled())

        packet = {"run_id": self.run.name, "command": command}
        while not cancelled():
            try:
                reply = self.transport.request(packet, cancelled)
            except InterruptedError:
                self.transport.close()
                raise
            except (EOFError, BrokenPipeError, ConnectionResetError) as error:
                self.transport.close()
                if self.failure != str(error):
                    self.failure = str(error)
                    print(f"板间上肢通信续接 {self.run.name}: {self.failure}", file=sys.stderr, flush=True)
                time.sleep(.25)
                continue
            self.failure = None
            if reply["status"] == "rejected":
                raise RuntimeError(reply["error"])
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

    def exchange(self, operation, **payload):
        if operation == "stop":
            self.closing.set()
        with self.lock:
            if operation == "stop":
                command = {"action": "stop", "id": uuid5(NAMESPACE_URL, self.run.name + "/upper-stop").hex}
                try:
                    return upper_stop_receipt(self._request(command, stop=True, spin=True), self.dispatched)
                finally:
                    self.transport.close()
            opened = self._open(spin=True)
            if operation == "observe":
                return (opened or self._request({"action": "status"}, spin=True))["feedback"]
            request_id = uuid4().hex
            self.dispatched = True
            state = self._request({"action": "dispatch", "id": request_id, "revision": 1, **payload}, spin=True)
            if self.cancelled():
                raise InterruptedError("运行已取消")
            receipt = state.get("last_action") or {}
            result = {**receipt.get("result", {}), "tool": payload["tool"],
                      "control_request_id": request_id, "control_status": receipt.get("status"),
                      "motion_frames": state.get("feedback", {}).get("motion_frames", 0)}
            if receipt.get("id") != request_id or receipt.get("status") not in ("verified", "unverified"):
                result.update(verified=False, upper_execution_failed=True,
                              error=receipt.get("error") or "原厂上肢执行未确认")
            result.update({key: receipt[key] for key in ("detail", "stop_confirmed", "stopped_ns", "stop_error")
                           if key in receipt})
            return result
