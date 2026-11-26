"""Keep one local, authenticated transport worker alive for a dialogue run."""
import hmac
from http.client import HTTPConnection, HTTPException
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import os
import secrets
import subprocess
import sys
import threading
import time

from lumina.t1_dialogue_model import json_bytes, write_packet
from t1_chat_task import task_lock


MAX_COMMAND = 2 * 1024 * 1024


def call(endpoint, command, timeout):
    conn = HTTPConnection("127.0.0.1", endpoint["port"], timeout=timeout)
    try:
        conn.request("POST", "/", json_bytes(command),
                     {"Authorization": "Bearer " + endpoint["token"], "Content-Type": "application/json"})
        response = conn.getresponse()
        if response.status != 200:
            raise RuntimeError(f"本机任务转发返回 HTTP {response.status}")
        return json.loads(response.read())
    finally:
        conn.close()


def ensure_worker(folder, command):
    info = folder / ".relay.json"
    with task_lock(folder):
        if info.is_file():
            endpoint = json.loads(info.read_bytes())
            try:
                if call(endpoint, {"action": "ping"}, 3).get("status") == "ready":
                    return endpoint
            except (OSError, HTTPException, RuntimeError):
                pass
        info.unlink(missing_ok=True)
        with (folder / "relay.log").open("ab") as logs:
            worker = subprocess.Popen(command, stdin=subprocess.DEVNULL, stdout=logs, stderr=logs,
                                      creationflags=subprocess.CREATE_NO_WINDOW if os.name == "nt" else 0,
                                      start_new_session=os.name != "nt")
        deadline = time.monotonic() + 8
        while time.monotonic() < deadline:
            if info.is_file():
                return json.loads(info.read_bytes())
            if worker.poll() is not None:
                break
            time.sleep(.05)
        raise RuntimeError("本机任务转发未启动，见 relay.log")


def serve(folder, executor, *, watch_terminal=False):
    """A stop request may use its own command channel while SFTP is reading."""
    token = secrets.token_hex(32)
    info = folder / ".relay.json"

    class Handler(BaseHTTPRequestHandler):
        def log_message(self, *args):
            return

        def do_POST(self):
            supplied = self.headers.get("Authorization", "")
            if self.path != "/" or not hmac.compare_digest(supplied, "Bearer " + token):
                self.send_error(403)
                return
            try:
                length = int(self.headers.get("Content-Length", "0"))
                if not 0 < length <= MAX_COMMAND:
                    raise ValueError("本机转发指令大小无效")
                command = json.loads(self.rfile.read(length))
                result = {"status": "ready"} if command["action"] == "ping" else executor.run(command)
            except (OSError, EOFError, RuntimeError, ValueError, KeyError, TypeError) as error:
                result = {"status": "relay_error", "error": str(error) or type(error).__name__}
            data = json_bytes(result)
            self.send_response(200)
            self.send_header("Content-Type", "application/json")
            self.send_header("Content-Length", str(len(data)))
            self.end_headers()
            try:
                self.wfile.write(data)
            finally:
                if executor.finished:
                    threading.Thread(target=self.server.shutdown, daemon=True).start()

    # Loopback only. Each request must present the token for this particular run.
    server = ThreadingHTTPServer(("127.0.0.1", 0), Handler)
    endpoint = {"port": server.server_port, "token": token}
    write_packet(info, endpoint)
    closed = threading.Event()
    if watch_terminal:
        def watch():
            while not closed.wait(.25):
                if executor.finished:
                    server.shutdown()
                    return
        threading.Thread(target=watch, daemon=True).start()
    try:
        server.serve_forever(poll_interval=.2)
    finally:
        closed.set()
        server.server_close()
        executor.close()
        if info.is_file() and json.loads(info.read_bytes()) == endpoint:
            info.unlink(missing_ok=True)


def saved_terminal(folder, command):
    from t1_workbench_status import read, stop_receipt_pending

    result = read(folder / 'terminal.json')
    if not isinstance(result.get('status'), str) or stop_receipt_pending(result):
        return None
    if (command["action"] == "start"
            and json.loads((folder / "request.json").read_bytes()) != command["launch"]):
        raise ValueError("该运行编号已绑定到另一项任务")
    return result


def relay_request(folder, run_id, command, entry):
    result = saved_terminal(folder, command)
    if result is not None:
        return result
    if command['action'] == 'start':
        prepare_launch(folder, command['launch'])
    elif command['action'] == 'stop':
        try:
            with task_lock(folder):
                intent = folder / 'stop-intent.json'
                if not intent.is_file():
                    write_packet(intent, {'board_acknowledged': False})
        except OSError:
            pass  # Still attempt the live stop if Windows could not save the intent.
    endpoint = ensure_worker(folder, [sys.executable, str(entry), "_relay", run_id])
    timeout = max(90., float(command.get("wait", 0)) + 60.)
    try:
        return call(endpoint, command, timeout)
    except (OSError, HTTPException) as error:
        result = saved_terminal(folder, command)
        if result is not None:
            return result
        raise RuntimeError("本机转发连接中断。用同一运行编号继续查询；原动作未自动重发") from error


def prepare_launch(folder, launch):
    path = folder / 'request.json'
    with task_lock(folder):
        if path.is_file():
            if json.loads(path.read_bytes()) != launch:
                raise ValueError('该运行编号已绑定到另一项任务')
        else:
            write_packet(path, launch)
