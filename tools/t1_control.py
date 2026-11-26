"""Fixed workbench-to-Codex-to-executor entry, with correlated live receipts."""
import argparse
from contextlib import ExitStack
from http.client import HTTPException
import json
import os
import re
import stat
from pathlib import Path
import threading
import time
from uuid import uuid4

from t1_agent_remote import ROOT, TeachingConnection, new_session_id
from t1_chat_task import task_lock
from t1_dialogue_relay import call, relay_request, serve
from t1_workbench_status import read
from lumina.t1_action_session import (ActionSession, DIRECT_TOOLS, LEASE_S, SimulatedBackend, TERMINAL,
                                      UPPER_TOOLS, validate_dispatch)
from lumina.t1_dialogue_model import REQUEST_ID, json_bytes, write_packet
from lumina.t1_teaching_capture import SESSION_ID


BOARD_REPLY_S = 8
BOARD_STARTUP_S = 25


def folder_for(run_id):
    if not SESSION_ID.fullmatch(run_id):
        raise ValueError("无效的运行编号")
    return ROOT / "runs" / f"dialogue_{run_id}"


def prepare(cue, mode, *, board="brain", scenario="normal"):
    cue = cue.strip()
    if (not cue or mode not in ("simulation", "live") or board not in ("auto", "brain", "motion_control")
            or board == "auto" and mode != "live"):
        raise ValueError("请输入指令并提供有效的执行参数")
    if scenario not in ("normal", "fault", "unconfirmed") or mode == "live" and scenario != "normal":
        raise ValueError("无效的模拟反馈场景")
    run_id = new_session_id()
    folder = folder_for(run_id)
    folder.mkdir(parents=True)
    write_packet(folder / "request.json", {"run_id": run_id, "operation": "control", "mode": mode,
        "execute": mode == "live", "cue": cue, "board": board, "scenario": scenario})
    return {"status": "awaiting_codex", "run_id": run_id, "windows_run": str(folder)}


def prepare_live(cue):
    return prepare(cue, "live", board="auto")


def request_record(folder):
    context = read(folder / "request.json")
    if context.get("operation") != "control":
        raise ValueError("本编号不是直接控制任务")
    if context.get("board") == "auto":
        intent = read(folder / "control-intent.json")
        context.update(cue=intent.get("cue", context["cue"]), revision=intent.get("revision", 1))
    return context


def landmark_route(context):
    """Recognize simple one-destination requests backed by saved landmarks."""
    cue = context.get("cue")
    if context.get("mode") != "live" or not isinstance(cue, str):
        return None
    match = re.fullmatch(r"(?:请\s*)?(?:导航到|移动到|走到|走去|前往|去|到)\s*([^。！？!?，,；;\n]+)",
                         cue.rstrip("。！？!? \t"))
    if not match:
        return None
    from t1_chat_task import task_targets

    targets = task_targets()
    label = match[1].strip()
    names = (label, label.removesuffix("去").strip(), label.removesuffix("位置").strip())
    matches = []
    for name in dict.fromkeys(names):
        matches = [landmark for landmark in targets["landmarks"] if landmark["name"] == name]
        if matches:
            break
    if not matches:
        aliases = {"门口", "入口", "出口"}.intersection(names)
        matches = [landmark for landmark in targets["landmarks"]
                   if any(landmark["name"].endswith(alias) for alias in aliases)]
    if not matches:
        return None
    route = {"map_id": targets["map_id"], "version": targets["version"]}
    if len(matches) == 1:
        return {**route, "status": "matched", "landmark": matches[0]}
    return {**route, "status": "ambiguous", "candidates": [landmark["name"] for landmark in matches]}


def run_status(folder):
    context = request_record(folder)
    terminal = read(folder / "terminal.json")
    if terminal:
        return terminal
    snapshot = read(folder / "control-progress.json")
    if snapshot:
        connecting = snapshot["status"] == "connecting"
        stopping_at_startup = connecting and (folder / "control-startup-stop.json").is_file()
        if stopping_at_startup:
            snapshot["cancel_requested"] = True
        if time.time_ns() - snapshot["received_ns"] > (60 if connecting else LEASE_S) * 1e9:
            return {**snapshot, "status": "feedback_lost",
                    "error": "固定工具回传超时，等待会话确认",
                    "last_action": {**(snapshot.get("last_action") or {}), "stop_confirmed": False}}
        if stopping_at_startup:
            return {**snapshot, "status": "stopping"}
        return snapshot
    delivery = read(folder / "codex-trigger.json")
    if delivery.get("status") != "received":
        return {**context, "status": "awaiting_codex"}
    return {**context, "status": "awaiting_decision" if context.get("board") == "auto" else "chat_received"}



class SSHSession:
    def __init__(self, context, *, board=None):
        from chat_t1 import use_existing_release

        self.resources = ExitStack()
        self.guard = None
        self.guard_write = None
        self.acknowledged_terminal = False
        self.io_lock = threading.Lock()
        try:
            if board is None:
                connection = self.resources.enter_context(TeachingConnection(publish=False))
                board = connection.brain
                use_existing_release(board, verify=True)
                if context["board"] == "motion_control":
                    self.guard_write, guard_read = self.channel(board, ["control-lock"])
                    if self.receive(guard_read).get("status") != "locked":
                        raise RuntimeError("未取得大脑板原厂动作互斥")
                    self.guard = guard_read.channel
                    board = connection.motion_board()
                    use_existing_release(board, verify=True)
            self.board = board
            self.transfer_lock = threading.Lock()
            self.run_id = context["run_id"]
            self.writer, self.reader = self.channel(board, ["control-session", self.run_id])
            revision = context.get("revision", 1)
            self.send(self.writer, {"cue": context["cue"], "revision": revision})
            try:
                ready = self.receive(self.reader, timeout=BOARD_STARTUP_S)
            except TimeoutError as error:
                raise RuntimeError("真机执行会话启动超时，未派发动作") from error
            if (ready.get("run_id") != self.run_id or ready.get("mode") != "live"
                    or ready.get("revision") != revision):
                raise RuntimeError("板端控制会话身份不一致")
        except BaseException:
            self.resources.close()
            raise

    def channel(self, board, args):
        transport = board.client.get_transport()
        channel = self.resources.enter_context(transport.open_session(timeout=10))
        channel.settimeout(BOARD_REPLY_S)
        channel.set_combine_stderr(True)
        channel.exec_command(board.command(args))
        return channel.makefile_stdin("wb"), channel.makefile("rb")

    @staticmethod
    def send(writer, command):
        writer.write(json_bytes(command))
        writer.flush()

    @staticmethod
    def receive(reader, *, timeout=BOARD_REPLY_S):
        # ROS may log discovery messages on the same channel. Only protocol packets are accepted.
        deadline = time.monotonic() + timeout
        try:
            while (remaining := deadline - time.monotonic()) > 0:
                reader.channel.settimeout(remaining)
                line = reader.readline()
                if not line:
                    break
                try:
                    result = json.loads(line)
                except ValueError:
                    continue
                if isinstance(result, dict) and "control" in result:
                    return result["control"]
        finally:
            reader.channel.settimeout(BOARD_REPLY_S)
        raise RuntimeError("板端未返回控制回执，请核对本次发布和板端日志")

    def request(self, command):
        with self.io_lock:
            if self.guard and (self.guard.closed or self.guard.exit_status_ready()):
                raise RuntimeError("大脑板动作互斥已丢失")
            self.send(self.writer, command)
            result = self.receive(self.reader)
            self.acknowledged_terminal = result.get("status") in TERMINAL
            return result

    def observations(self, observation, folder):
        name = observation["observation_id"]
        if not re.fullmatch(r"observation_[0-9a-f]{32}", name):
            raise ValueError("板端观察编号无效")
        local = folder / name
        local.mkdir(exist_ok=True)
        remote = self.board.base + "/runs/" + self.run_id + "/" + name
        attachments = {}
        with self.transfer_lock:
            for key, filename in (("rgb", "current-rgb.png"), ("depth", "current-depth.png"),
                                  ("grid", "current-local-grid.png")):
                try:
                    attrs = self.board.sftp.lstat(remote + "/" + filename)
                except FileNotFoundError:
                    if key == "grid":
                        continue
                    raise
                if not stat.S_ISREG(attrs.st_mode) or not 0 < attrs.st_size <= 4 * 1024 * 1024:
                    raise ValueError("板端观察文件无效")
                part = local / ("." + filename + ".partial")
                self.board.sftp.get(remote + "/" + filename, str(part))
                part.replace(local / filename)
                attachments[key] = str(local / filename)
        return {"status": "observation", "observation": observation, "attachments": attachments}

    def close(self):
        try:
            self.writer.channel.shutdown_write()
            deadline = time.monotonic() + LEASE_S
            while self.guard_write and self.acknowledged_terminal and time.monotonic() < deadline:
                if self.reader.channel.exit_status_ready():
                    if self.reader.channel.recv_exit_status() == 0:
                        self.guard_write.write(b"release\n")
                        self.guard_write.flush()
                    break
                time.sleep(.05)
        finally:
            self.resources.close()

    def terminal_snapshot(self):
        remote = self.board.base + '/runs/' + self.run_id + '/control-terminal.json'
        with self.transfer_lock, self.board.sftp.open(remote, 'rb') as stream:
            data = stream.read(1024 * 1024 + 1)
        if len(data) > 1024 * 1024:
            raise ValueError('运控终态文件超出允许大小')
        result = json.loads(data)
        if (result.get('run_id') != self.run_id or result.get('mode') != 'live'
                or result.get('status') not in TERMINAL):
            raise ValueError('板端运控终态和本趟不匹配')
        return result


class ControlRelay:
    def __init__(self, folder):
        self.folder = folder
        request_record(folder)
        self.session = None
        self.lock = threading.RLock()
        self.finished = False
        self.closed = threading.Event()
        self.last_event = None
        self.worker = threading.Thread(target=self.poll, daemon=True)
        self.worker.start()

    def poll(self):
        while not self.closed.wait(.35):
            with self.lock:
                if self.session is not None and not self.finished:
                    self.exchange({"action": "status"})

    def persist(self, state, command):
        receipt = {**state, "received_ns": time.time_ns()}
        if state["status"] in TERMINAL:
            write_packet(self.folder / "terminal.json", receipt)
            self.finished = True
        write_packet(self.folder / "control-progress.json", receipt)
        event = (state["status"], state.get("revision"), state.get("active"), state.get("last_action"))
        if event != self.last_event or command["action"] != "status":
            with (self.folder / "control-events.jsonl").open("ab") as stream:
                stream.write(json_bytes({"command": command, "receipt": receipt}))
            self.last_event = event
        return receipt

    def lost(self, error, command):
        state = run_status(self.folder)
        active = state.get("active")
        return self.persist({**state, "status": "interrupted", "error": str(error),
            "last_action": {**(active or state.get("last_action") or {}), "stop_confirmed": False,
                            "stop_error": "执行会话失联，未取得停稳回执"}}, command)

    def exchange(self, command):
        try:
            result = self.session.request(command)
            if result.get("status") == "rejected":
                return result
            return self.persist(result, command)
        except (ValueError, KeyError, TypeError) as error:
            return {"status": "rejected", "error": str(error)}
        except Exception as error:
            return self.lost(error, command)

    def run(self, command):
        action = command["action"]
        if action == "observation":
            state = run_status(self.folder)
            observation = (state.get("feedback") or {}).get("observation")
            if not isinstance(self.session, SSHSession) or not observation:
                return {"status": "rejected", "error": "当前没有待下载的原厂环境观察"}
            return self.session.observations(observation, self.folder)
        with self.lock:
            if self.finished or (self.folder / "terminal.json").is_file():
                self.finished = True
                return run_status(self.folder)
            if self.session is None:
                claim = self.folder / "control-claimed.json"
                with task_lock(self.folder):
                    if (self.folder / "terminal.json").is_file():
                        self.finished = True
                        return run_status(self.folder)
                    if claim.is_file():
                        return self.lost("已存在执行会话声明，禁止重新初始化或重放动作", command)
                    context = request_record(self.folder)
                    if context.get("board") == "auto" and action in ("open", "dispatch"):
                        tool = command.get("preferred_tool") if action == "open" else command.get("tool")
                        if action == "open" and tool is None:
                            return run_status(self.folder)
                        try:
                            if tool not in DIRECT_TOOLS:
                                raise ValueError("需要有效的原厂工具来选定板端")
                            if action == "dispatch":
                                validate_dispatch(command)
                                if not REQUEST_ID.fullmatch(command.get("id", "")) or command.get("revision") != context["revision"]:
                                    raise ValueError("请用当前修订号和唯一编号派发")
                        except (KeyError, ValueError, TypeError) as error:
                            return {"status": "rejected", "error": str(error)}
                        context["board"] = "motion_control" if tool in UPPER_TOOLS else "brain"
                    elif action != "open":
                        return {"status": "rejected", "error": "当前 Codex 尚未打开固定工具会话"}
                    write_packet(claim, {"mode": context["mode"], "board": context.get("board"),
                                         "claimed_ns": time.time_ns()})
                    self.persist({**context, "status": "connecting"}, {"action": "status"})
                try:
                    if context["mode"] == "simulation":
                        self.session = ActionSession(context["run_id"], context["mode"], context["cue"],
                            lambda cancel: SimulatedBackend(cancel, context["scenario"]))
                    else:
                        self.session = SSHSession(context)
                except Exception as error:
                    return self.lost(error, command)
                with task_lock(self.folder):
                    stop = read(self.folder / "control-startup-stop.json")
                    if stop:
                        return self.exchange(stop)
                    return self.exchange({"action": "status"} if action == "open" else command)
            return self.exchange({"action": "status"} if action == "open" else command)

    def close(self):
        self.closed.set()
        self.worker.join()
        if self.session is not None:
            self.session.close()


def undelivered_control(folder, state, delivery):
    return (state.get("status") == "awaiting_codex" and delivery.get("status") == "delivery_failed"
            and not (delivery.get("queue_message_id") or delivery.get("received_thread_id"))
            and not (state.get("active") or state.get("last_action"))
            and not (folder / "control-claimed.json").exists())


def control_request(run_id, command):
    # The operator can issue stop on the workbench even while the model is busy.
    folder = folder_for(run_id)
    context = request_record(folder)
    action = command["action"]
    state = run_status(folder)
    if state["status"] in TERMINAL:
        return state
    if action in ("open", "dispatch", "finish", "observation"):
        trigger = read(folder / "codex-trigger.json")
        thread_id = os.getenv("CODEX_THREAD_ID")
        if not thread_id or trigger.get("received_thread_id") != thread_id:
            raise ValueError("须由目标 Codex 对话先用工作台票据确认接收")
    direct_tool = command.get("preferred_tool") if action == "open" else command.get("tool")
    if action in ("open", "dispatch") and direct_tool:
        if route := landmark_route({**context, **state}):
            return {**state, "status": "rejected", "map_navigation": route,
                    "error": "本次目标对应保存地图，请使用地图导航入口"}
    claim = folder / "control-claimed.json"
    if action == "stop":
        with task_lock(folder):
            state = run_status(folder)
            if state["status"] in TERMINAL:
                return state
            if command.get("unsubmitted_only") and not undelivered_control(folder, state, read(folder / "codex-trigger.json")):
                raise RuntimeError("票据状态已变化，不能按未投递关闭")
            if not claim.exists():
                state.update(status="cancelled", cancel_requested=True, no_execution_started=True,
                             received_ns=time.time_ns())
                write_packet(folder / "terminal.json", state)
                return state
            progress = read(folder / "control-progress.json")
            if progress.get("status") == "connecting":
                marker = folder / "control-startup-stop.json"
                if not marker.is_file():
                    if not REQUEST_ID.fullmatch(command.get("id", "")):
                        raise ValueError("停止请求需要唯一编号")
                    write_packet(marker, command)
                # Keep the startup fence even if we need to check the stale relay below.
                if state["status"] != "feedback_lost":
                    return {**state, "status": "stopping", "cancel_requested": True}
    auto = context.get("board") == "auto"
    if auto and action == "modify":
        intent_path = folder / "control-intent.json"
        with task_lock(folder):
            if (folder / "terminal.json").is_file():
                return run_status(folder)
            intent = read(intent_path)
            previous = intent.get("requests", {})
            command_id = command["id"]
            if command_id in previous:
                if command != previous[command_id]:
                    raise ValueError("同一编号不能提交不同请求")
                return {**run_status(folder), "accepted_id": command_id, "duplicate": True}
            if not claim.exists():
                cue = command["cue"].strip()
                if not cue or not REQUEST_ID.fullmatch(command_id):
                    raise ValueError("修改需要指令及唯一编号")
                current = request_record(folder)
                write_packet(intent_path, {"cue": cue, "revision": current["revision"] + 1,
                                            "requests": {**previous, command_id: command}})
                return {**run_status(folder), "accepted_id": command_id}
    if not claim.exists():
        if auto and action == "open" and not command.get("preferred_tool"):
            return run_status(folder)
        if action == "open" or auto and action == "dispatch":
            return relay_request(folder, run_id, command, Path(__file__))
    endpoint = read(folder / ".relay.json")
    refused = False
    try:
        if endpoint:
            result = call(endpoint, command, 45)
            if result.get("status") == "relay_error":
                raise RuntimeError(result.get("error"))
            return result
    except ConnectionRefusedError:
        refused = True
    except (OSError, HTTPException, RuntimeError):
        # An ambiguous response never authorizes a new worker or another action.
        pass
    if claim.exists():
        terminal = read(folder / "terminal.json")
        if terminal:
            return terminal
        state = run_status(folder)
        active = state.get("active") or state.get("last_action") or {}
        interruption = {**state, "status": "interrupted" if refused else "feedback_lost",
            "error": "固定工具暂不可达，未重发请求",
            "last_action": {**active, "stop_confirmed": False, "stop_error": "未取得停稳回执"}}
        if refused:
            with task_lock(folder):
                terminal = read(folder / "terminal.json")
                if terminal:
                    return terminal
                write_packet(folder / "terminal.json", interruption)
        return interruption
    return {**context, "status": "rejected", "error": "等待当前 Codex 打开工具会话"}


def wait_for_receipt(folder, state, wait):
    deadline = time.monotonic() + min(max(0., wait), 45.)
    while state["status"] in ("connecting", "tool_received", "executing", "revising", "stopping", "finishing"):
        remaining = deadline - time.monotonic()
        if remaining <= 0:
            break
        time.sleep(min(.25, remaining))
        state = run_status(folder)
    return state


def main(argv):
    parser = argparse.ArgumentParser(description=__doc__)
    sub = parser.add_subparsers(dest="action", required=True)
    sub.add_parser("tools")
    accept = sub.add_parser("accept", help="Acknowledge the workbench ticket and return its current state")
    accept.add_argument("run_id")
    accept.add_argument("--ticket", required=True)
    for action in ("next", "status", "dispatch", "finish", "modify", "stop", "observation", "_relay"):
        args = sub.add_parser(action)
        args.add_argument("run_id")
        if action in ("dispatch", "finish"):
            args.add_argument("--revision", required=True, type=int)
            args.add_argument("--id", required=True)
        if action == "dispatch":
            args.add_argument("--tool", choices=DIRECT_TOOLS, required=True)
            parameters = args.add_mutually_exclusive_group(required=True)
            parameters.add_argument("--parameters", type=Path)
            parameters.add_argument("--parameters-json", help="Inline JSON object from the selected tool schema")
            args.add_argument("--reason", required=True)
        if action == "modify":
            args.add_argument("cue")
        if action in ("next", "status", "dispatch", "finish"):
            args.add_argument("--wait", type=float, default=24. if action == "finish" else 0.)
        if action == "next":
            args.add_argument("--tool", choices=DIRECT_TOOLS, help="Warm the board for the intended tool")
    args = parser.parse_args(argv)
    action = args.action
    if action == "tools":
        result = DIRECT_TOOLS
    elif action == "accept":
        from t1_codex_trigger import acknowledge

        folder = folder_for(args.run_id)
        request_record(folder)
        acknowledge(folder, args.run_id, args.ticket, os.getenv("CODEX_THREAD_ID"))
        result = run_status(folder)
        if result["status"] not in TERMINAL:
            route = landmark_route(result)
            result = ({**result, "map_navigation": route} if route else {**result, "tools": DIRECT_TOOLS})
    elif action == "_relay":
        folder = folder_for(args.run_id)
        serve(folder, ControlRelay(folder), watch_terminal=True)
        return 0
    elif action in ("next", "status"):
        folder = folder_for(args.run_id)
        if action == "next":
            result = control_request(args.run_id, {"action": "open", "preferred_tool": args.tool})
        else:
            result = run_status(folder)
        result = wait_for_receipt(folder, result, args.wait)
    else:
        command = {"action": action, "id": getattr(args, "id", uuid4().hex)}
        if action in ("dispatch", "finish"):
            command["revision"] = args.revision
        if action == "dispatch":
            parameters = args.parameters.read_bytes() if args.parameters else args.parameters_json
            command.update(tool=args.tool, parameters=json.loads(parameters), reason=args.reason)
        if action == "modify":
            command["cue"] = args.cue
        result = control_request(args.run_id, command)
        if action in ("dispatch", "finish"):
            result = wait_for_receipt(folder_for(args.run_id), result, args.wait)
    print(json.dumps(result, ensure_ascii=False))
    return int(result.get("status") == "rejected")


if __name__ == "__main__":
    import sys
    sys.exit(main(sys.argv[1:]))
