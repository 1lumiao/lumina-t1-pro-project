"""Transfer Lumina observation packets and replies for the active Codex chat."""
import argparse
from contextlib import ExitStack, contextmanager
import hashlib
import json
import math
import os
from pathlib import Path
import stat
import sys
import threading
import time
from uuid import uuid4

from paramiko import SSHException

from chat_t1 import use_existing_release
from t1_agent_remote import ROOT, TeachingConnection, new_session_id, read_run_events, remote_path
from t1_workbench_status import read
from lumina.t1_dialogue_model import MAX_IMAGE, MAX_REPLY, MEMBER, REQUEST_ID, json_bytes, response_payload, write_packet
from lumina.t1_teaching_capture import SESSION_ID, cancellation_file


MAX_REQUEST = 4 * MAX_REPLY


class LocalRun:
    def __init__(self, run):
        self.path = run

    def get(self, name, limit):
        with (self.path / name).open("rb") as stream:
            return read_limited(stream, limit)

    def store(self, name, packet):
        target = self.path / name
        temporary = target.with_name(f".{target.name}.{uuid4().hex}.partial")
        try:
            temporary.write_bytes(json_bytes(packet))
            os.link(temporary, target)
        finally:
            temporary.unlink(missing_ok=True)

    def status(self):
        try:
            return json.loads(self.get("result.json", MAX_REQUEST))
        except FileNotFoundError:
            return {"status": "running"}

    def cancel(self):
        cancellation_file(self.path).touch()
        return {"status": "cancel_requested"}


class BoardRun:
    def __init__(self, brain, run_id):
        self.brain = brain
        self.run_id = run_id
        self.path = remote_path(brain.base, "runs", run_id)

    def get(self, name, limit):
        path = remote_path(self.path, name)
        info = self.brain.sftp.lstat(path)
        if not stat.S_ISREG(info.st_mode) or info.st_size > limit:
            raise ValueError("板端对话数据类型或长度无效")
        with self.brain.sftp.open(path, "rb") as stream:
            return read_limited(stream, limit)

    def store(self, name, packet):
        path = remote_path(self.path, name)
        temporary = f"{path}.{uuid4().hex}.partial"
        sftp = self.brain.sftp
        try:
            with sftp.open(temporary, "wxb") as stream:
                stream.write(json_bytes(packet))
            sftp.rename(temporary, path)
        except (OSError, EOFError, SSHException):
            try:
                sftp.remove(temporary)
            except (OSError, EOFError, SSHException):
                pass
            raise

    def status(self):
        return self.brain.run(["run-status", self.run_id], timeout=10)

    def cancel(self):
        return self.brain.run(["cancel", self.run_id], timeout=10)

    def events(self, folder):
        cursor = folder / "event-cursor.json"
        offset = json.loads(cursor.read_bytes())["offset"] if cursor.is_file() else 0
        events = []
        received = read_run_events(self.brain.sftp, self.path, offset, events.append)
        if received != offset:
            write_packet(cursor, {"offset": received})
        return [event for event in events if event["event"] in
                ("motion_feedback", "step_completed", "task_selected", "dialogue_decision_requested", "map_localized",
                 "decision", "stage_check", "navigation_segment", "voice_armed", "voice_recalled", "camera_health")]


def read_limited(stream, limit):
    data = stream.read(limit + 1)
    if len(data) > limit:
        raise ValueError("对话数据过大")
    return data


def pending(source):
    try:
        request_id = json.loads(source.get("dialogue/pending.json", MAX_REPLY))["request_id"]
    except FileNotFoundError:
        return None
    if not REQUEST_ID.fullmatch(request_id):
        raise ValueError("无效的对话请求编号")
    return request_id


def request_packet(source, destination, request_id):
    remote = f"dialogue/{request_id}"
    raw = source.get(f"{remote}/request.json", MAX_REQUEST)
    request = json.loads(raw)
    if request["request_id"] != request_id:
        raise ValueError("观测包编号不一致")
    folder = destination / request_id
    folder.mkdir(parents=True, exist_ok=True)
    transfer = {"board_bytes_read": 0, "reference_cache_hits": 0, "reference_bytes_saved": 0}
    for item in request["attachments"]:
        name, size, digest = item["name"], item["bytes"], item["sha256"]
        if (not MEMBER.fullmatch(name) or name in (".", "..") or not 0 < size <= MAX_IMAGE
                or len(digest) != 64 or any(c not in "0123456789abcdef" for c in digest)):
            raise ValueError("无效的观测附件")
        path = folder / name
        if isinstance(source, LocalRun):
            path = source.path / remote / name
        elif (request.get("stage") == "learning"
              or item["label"].startswith(("reference-", "next-reference-", "demonstration-", "history-"))):
            path = destination / "reference-cache" / (digest + Path(name).suffix.lower())
            path.parent.mkdir(exist_ok=True)
            if path.is_file():
                with path.open("rb") as cached:
                    content = cached.read(size + 1)
                if len(content) == size and hashlib.sha256(content).hexdigest() == digest:
                    transfer["reference_cache_hits"] += 1
                    transfer["reference_bytes_saved"] += size
                    item["cache_hit"] = True
                    item["path"] = str(path.resolve())
                    continue
        content = source.get(f"{remote}/{name}", MAX_IMAGE)
        if len(content) != size or hashlib.sha256(content).hexdigest() != digest:
            raise ValueError("观测附件校验失败")
        if not isinstance(source, LocalRun):
            temporary = path.with_name(f".{path.name}.{uuid4().hex}.partial")
            try:
                temporary.write_bytes(content)
                temporary.replace(path)
            finally:
                temporary.unlink(missing_ok=True)
            transfer["board_bytes_read"] += size
        item["path"] = str(path.resolve())
    request["transfer"] = transfer
    write_packet(folder / "request.json", request)
    return request


def offer_reply(source, request_id, reply):
    packet = response_payload(request_id, reply)
    path = f"dialogue/{request_id}/reply.json"

    def check_existing():
        try:
            before = json.loads(source.get(path, MAX_REPLY))
        except FileNotFoundError:
            return False
        if before != packet:
            raise ValueError("这轮决策已经提交，不能覆盖")
        return True

    if check_existing():
        return {"status": "already_submitted", "request_id": request_id}
    if pending(source) != request_id:
        raise ValueError("对话请求已过期，先读取最新观测")
    try:
        source.store(path, packet)
    except OSError:
        if not check_existing():
            raise
    return {"status": "submitted", "request_id": request_id}


@contextmanager
def live_connection():
    with TeachingConnection(publish=False) as connection:
        use_existing_release(connection.brain)
        connection.brain.client.get_transport().set_keepalive(15)
        yield connection.brain


def next_step(source, folder, wait, after_id):
    deadline = time.monotonic() + wait
    next_status = 0.
    events = []
    while True:
        now = time.monotonic()
        if now >= next_status:
            result = source.status()
            next_status = time.monotonic() + 1.
        if isinstance(source, BoardRun):
            events.extend(source.events(folder))
        if result["status"] not in ("running", "starting"):
            return {**result, "events": events}
        request_id = pending(source)
        if request_id and request_id != after_id:
            try:
                source.get(f"dialogue/{request_id}/reply.json", MAX_REPLY)
            except FileNotFoundError:
                # Reuse a recent liveness check. Refresh if the read took longer.
                if time.monotonic() >= next_status:
                    result = source.status()
                    if result["status"] not in ("running", "starting"):
                        return {**result, "events": events}
                return {"status": "decision_required",
                        "request": request_packet(source, folder, request_id), "events": events}
        if time.monotonic() >= deadline or events:
            return {**result, "events": events}
        time.sleep(.25)


class LiveRunBridge:
    """Own the live SSH and SFTP channels for one run, across CLI commands."""

    def __init__(self, folder, run_id, connector=live_connection):
        self.folder = folder
        self.run_id = run_id
        self.connector = connector
        self.link_lock = threading.Lock()
        self.data_lock = threading.Lock()
        self.view_lock = threading.Lock()
        self.links = ExitStack()
        self.source = None
        self.connections = 0
        self.finished = False

    def _board(self):
        with self.link_lock:
            if self.source:
                transport = self.source.brain.client.get_transport()
                if transport and transport.is_active():
                    return self.source
                self.links.close()
                self.source = None
            brain = self.links.enter_context(self.connector())
            self.source = BoardRun(brain, self.run_id)
            self.connections += 1
            return self.source

    def close(self):
        with self.link_lock:
            self.links.close()
            self.source = None

    def _start(self, source, launch):
        path = self.folder / "request.json"
        if path.is_file():
            if json.loads(path.read_bytes()) != launch:
                raise ValueError("该运行编号已绑定到另一项任务")
            result = source.status()
            if result["status"] == "not_found":
                result["detail"] = "板端未确认接收。请核对现场后为新启动分配新编号"
            return result
        brain = source.brain
        operation = launch.get("operation", "run")
        if operation == "learn-session":
            command = ["learn-session", self.run_id, "--cue", launch["cue"],
                       "--notes", launch.get("notes", ""), "--detach"]
            if launch.get("external"):
                command += ["--external", launch["external"]]
        elif operation == "relearn":
            command = ["relearn", launch["cue"], "--run-id", self.run_id, "--detach"]
        elif operation == "learn":
            command = ["learn", launch["video"], "--cue", launch["cue"], "--notes", launch.get("notes", ""),
                       "--run-id", self.run_id, "--detach"]
        else:
            command = ["run", launch["cue"], "--run-id", self.run_id, "--detach", "--native-waypoints",
                       "--dialogue-model", "--intrinsics",
                       remote_path(brain.release, "configs", "t1_agent_rgbd.json")]
            if launch["task_session"]:
                command += ["--task-session", launch["task_session"]]
            if launch["execute"]:
                command += ["--execute"]
            if launch.get("listen"):
                command += ["--listen"]
            if launch.get("max_decisions") is not None:
                command += ["--max-decisions", str(launch["max_decisions"])]
        write_packet(path, launch)
        return brain.run(command, timeout=20, checked=False)

    def _perform(self, source, action, command):
        if action == "start":
            return self._start(source, command["launch"])
        if action == "next":
            return next_step(source, self.folder, command["wait"], command["after_id"])
        if action == "reply":
            return offer_reply(source, command["request_id"], command["response"])
        return source.cancel()

    def run(self, command):
        action = command["action"]
        if action not in ("start", "next", "reply", "stop"):
            raise ValueError("本机转发不支持此指令")
        if action == "stop":
            return self._request(action, command)
        with self.data_lock:
            return self._request(action, command)

    def _request(self, action, command):
        terminal = self.folder / "terminal.json"
        if terminal.is_file():
            self.finished = True
            return json.loads(terminal.read_bytes())
        source = self._board()
        try:
            result = self._perform(source, action, command)
        except (EOFError, TimeoutError, SSHException):
            with self.link_lock:
                if self.source is source:
                    self.links.close()
                    self.source = None
            raise RuntimeError("板端连接中断。可用同一运行编号续接；原动作未自动重发") from None
        result["ssh_sessions_opened"] = self.connections
        from t1_workbench_status import record_progress
        with self.view_lock:
            record_progress(self.folder, result, command)
        if action == "next" and result["status"] not in (
                "running", "starting", "decision_required", "not_found"):
            if result["status"] == "learned":
                package_folder = ROOT / "runs" / f"board_{self.run_id}"
                package_folder.mkdir(exist_ok=True)
                package = source.get("task.zip", 64 * 1024 * 1024)
                (package_folder / "task.zip").write_bytes(package)
                write_packet(package_folder / "result.json", result)
                launch = json.loads((self.folder / "request.json").read_bytes())
                write_packet(package_folder / "learning-source.json", {"cue": launch["cue"]})
                result["windows_run"] = str(package_folder)
            else:
                result["windows_run"] = str(self.folder)
            write_packet(terminal, result)
            self.finished = True
        return result


def main(argv):
    if argv[:1] == ["_relay"]:
        from t1_dialogue_relay import serve

        run_id = argv[1]
        if not SESSION_ID.fullmatch(run_id):
            raise ValueError("无效的运行编号")
        folder = ROOT / "runs" / f"dialogue_{run_id}"
        serve(folder, LiveRunBridge(folder, run_id))
        return 0
    parser = argparse.ArgumentParser(description=__doc__)
    sub = parser.add_subparsers(dest="action", required=True)
    sub.add_parser("pending")
    start = sub.add_parser("start")
    start.add_argument("cue")
    start.add_argument("--run-id")
    start.add_argument("--task-session")
    start.add_argument("--execute", action="store_true")
    learn = sub.add_parser("learn")
    learn.add_argument("run_id")
    learn.add_argument("--cue", required=True)
    learn.add_argument("--notes", default="")
    learn.add_argument("--external")
    relearn = sub.add_parser("relearn")
    relearn.add_argument("cue")
    relearn.add_argument("--run-id")
    for action in ("next", "reply", "stop"):
        command = sub.add_parser(action)
        command.add_argument("run_id")
        command.add_argument("--replay", action="store_true", help="Read only a local offline replay")
        command.add_argument("--local", action="store_true", help="Exchange with local video learning")
        command.add_argument("--folder", type=Path, help="Local dialogue folder below this project's runs/")
        if action == "next":
            command.add_argument("--wait", type=float, default=5.)
            command.add_argument("--after-id")
            command.add_argument("--ticket", help="Acknowledge this workbench ticket before reading the observation")
        if action == "reply":
            command.add_argument("--request-id", required=True)
            response = command.add_mutually_exclusive_group(required=True)
            response.add_argument("--response", type=Path)
            response.add_argument("--response-json", help="Inline JSON reply to the current observation")
            command.add_argument("--wait", type=float, help="Read the next observation or receipt after submitting")
    args = parser.parse_args(argv)
    if args.action == "pending":
        marker = ROOT / "data/teaching/pending-codex.json"
        print(marker.read_text(encoding="utf-8") if marker.is_file() else json.dumps({"status": "idle"}))
        return 0
    wait = getattr(args, "wait", None)
    if wait is not None and (not math.isfinite(wait) or wait < 0):
        parser.error("等待时间须为非负有限秒数")
    run_id = args.run_id or new_session_id()
    replay = getattr(args, "replay", False) or getattr(args, "local", False)
    mode = "live"
    if replay:
        if not MEMBER.fullmatch(run_id) or run_id in (".", ".."):
            parser.error("需要本次本机回放文件夹名")
        folder = (args.folder or ROOT / "runs" / run_id).resolve()
        if not folder.is_relative_to((ROOT / "runs").resolve()) or folder.name != run_id:
            parser.error("本机对话文件夹须在 runs/ 内且与本次编号相符")
        manifest = folder / "run.json"
        if not manifest.is_file():
            parser.error("找不到当前对话的离线回放")
        metadata = json.loads(manifest.read_bytes())
        if metadata.get("decision_source") != "codex_dialogue":
            parser.error("找不到当前对话的离线回放")
        mode = metadata.get("mode") if metadata.get("mode") in ("simulation", "local_learning", "local_dialogue") else "historical_replay"
    else:
        if not SESSION_ID.fullmatch(run_id):
            parser.error("无效的真机运行编号")
        folder = ROOT / "runs" / f"dialogue_{run_id}"
        folder.mkdir(exist_ok=True)

    if getattr(args, "ticket", None):
        from t1_codex_trigger import acknowledge

        acknowledge(folder, run_id, args.ticket, os.getenv("CODEX_THREAD_ID"))
    if args.action == "reply":
        if args.response:
            with args.response.open("rb") as stream:
                reply = json.loads(read_limited(stream, MAX_REPLY))
        else:
            reply = json.loads(args.response_json)
    if replay:
        source = LocalRun(folder)
        if args.action == "next":
            result = next_step(source, folder, args.wait, args.after_id)
        elif args.action == "reply":
            result = offer_reply(source, args.request_id, reply)
        else:
            result = source.cancel()
    else:
        from t1_dialogue_relay import relay_request

        command = {"action": args.action}
        if args.action in ("start", "learn", "relearn"):
            command["action"] = "start"
            if args.action == "learn":
                command["launch"] = {"run_id": run_id, "operation": "learn-session",
                                     "cue": args.cue, "notes": args.notes, "external": args.external}
            elif args.action == "relearn":
                command["launch"] = {"run_id": run_id, "operation": "relearn", "cue": args.cue}
            else:
                command["launch"] = {"run_id": run_id, "cue": args.cue, "execute": args.execute,
                                     "task_session": args.task_session}
        elif args.action == "next":
            command.update(wait=args.wait, after_id=args.after_id)
        elif args.action == "reply":
            command.update(request_id=args.request_id, response=reply)
        terminal = folder / "terminal.json"
        if terminal.is_file():
            if command["action"] == "start" and json.loads((folder / "request.json").read_bytes()) != command["launch"]:
                raise ValueError("该运行编号已绑定到另一项任务")
            result = json.loads(terminal.read_bytes())
        else:
            result = relay_request(folder, run_id, command, Path(__file__).resolve())
    if args.action == "reply" and wait is not None and result["status"] in ("submitted", "already_submitted"):
        submitted = {"status": result["status"], "request_id": args.request_id}
        if replay:
            result = next_step(source, folder, wait, args.request_id)
        else:
            result = relay_request(folder, run_id, {"action": "next", "wait": wait, "after_id": args.request_id},
                                   Path(__file__).resolve())
        result = {**result, "submitted_reply": submitted}
    if result["status"] == "decision_required":
        result["execute"] = not replay and read(folder / "request.json").get("execute") is True
    print(json.dumps({**result, "run_id": run_id, "mode": mode},
                     ensure_ascii=False, allow_nan=False), flush=True)
    return int(result.get("status") in ("blocked", "failed", "relay_error"))


if __name__ == "__main__":
    raise SystemExit(main(sys.argv[1:]))
