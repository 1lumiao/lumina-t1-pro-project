"""Transfer Lumina observation packets and replies for the active Codex chat."""
import argparse
from contextlib import ExitStack, contextmanager
import hashlib
import json
import math
import os
from pathlib import Path
import re
import stat
import sys
import threading
import time
from uuid import uuid4
from zipfile import ZipFile

from paramiko import SSHException

from t1_agent_remote import (ROOT, TeachingConnection, deployment_sources, new_session_id,
                             read_run_events, release_fingerprint, remote_path)
from t1_workbench_status import (operator_handoff_reply, read, record_progress, stop_receipt_pending,
                                 sync_relearned_selection)
from lumina.t1_dialogue_model import MAX_IMAGE, MAX_REPLY, MEMBER, REQUEST_ID, json_bytes, response_payload, write_packet
from lumina.t1_teaching_capture import SESSION_ID, cancellation_file


MAX_REQUEST = 4 * MAX_REPLY
CONTINUING = ('running', 'starting', 'not_found', 'launch_retryable', 'stop_pending')
RELAY_ERRORS = (OSError, EOFError, RuntimeError, SSHException, ValueError, KeyError, TypeError)


class LocalRun:
    def __init__(self, run):
        self.path = run

    def get(self, name, limit):
        with (self.path / name).open("rb") as stream:
            return read_limited(stream, limit)

    def store(self, name, packet, *, before_publish=None):
        target = self.path / name
        temporary = target.with_name(f".{target.name}.{uuid4().hex}.partial")
        try:
            temporary.write_bytes(json_bytes(packet))
            if before_publish:
                before_publish()
            os.link(temporary, target)
        finally:
            temporary.unlink(missing_ok=True)

    def status(self):
        try:
            result = json.loads(self.get('result.json', MAX_REQUEST))
            if not isinstance(result, dict) or not isinstance(result.get('status'), str):
                raise ValueError('本机任务终态格式无效')
            return result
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
        self.event_offset = None

    def get(self, name, limit):
        path = remote_path(self.path, name)
        info = self.brain.sftp.lstat(path)
        if not stat.S_ISREG(info.st_mode) or info.st_size > limit:
            raise ValueError("板端对话数据类型或长度无效")
        with self.brain.sftp.open(path, "rb") as stream:
            return read_limited(stream, limit)

    def store(self, name, packet, *, before_publish=None):
        path = remote_path(self.path, name)
        temporary = f"{path}.{uuid4().hex}.partial"
        sftp = self.brain.sftp
        try:
            with sftp.open(temporary, "wxb") as stream:
                stream.write(json_bytes(packet))
            if before_publish:
                before_publish()
            sftp.rename(temporary, path)
        except (OSError, EOFError, SSHException, ValueError):
            try:
                sftp.remove(temporary)
            except (OSError, EOFError, SSHException):
                pass
            raise

    def status(self):
        result = self.brain.run(["run-status", self.run_id], timeout=10)
        if stop_receipt_pending(result):
            return {**result, 'status': 'stop_pending'}
        return result

    def cancel(self):
        return self.brain.run(["cancel", self.run_id], timeout=10)

    def events(self, folder, *, drain=False):
        cursor = folder / "event-cursor.json"
        offset = self.event_offset
        if offset is None:
            offset = read(cursor).get('offset', 0)
            if type(offset) is not int or offset < 0:
                offset = 0
        events = []
        received = offset
        while True:
            next_offset = read_run_events(self.brain.sftp, self.path, received, events.append)
            if not drain or next_offset == received:
                received = next_offset
                break
            received = next_offset
        if received != offset:
            self.event_offset = received
        return [event for event in events if event["event"] in
                ("motion_feedback", "step_completed", "task_selected", "dialogue_decision_requested", "map_localized", "route_plan",
                 "decision", "action_block", "stage_check", "navigation_segment", "navigation_recovery", "navigation_progress",
                 "program_handoff_wait",
                 "voice_armed", "voice_recalled", "camera_health")]

    def commit_events(self, folder):
        if self.event_offset is not None:
            write_packet(folder / 'event-cursor.json', {'offset': self.event_offset})
            self.event_offset = None


def read_limited(stream, limit):
    data = stream.read(limit + 1)
    if len(data) > limit:
        raise ValueError("对话数据过大")
    return data


def pending(source, *, detail=False):
    try:
        state = json.loads(source.get('dialogue/pending.json', MAX_REPLY))
        request_id = state['request_id']
    except FileNotFoundError:
        return None
    if not isinstance(request_id, str) or not REQUEST_ID.fullmatch(request_id):
        raise ValueError("无效的对话请求编号")
    return state if detail else request_id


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


def offer_reply(source, request_id, reply, *, stale_ok=False, before_publish=None):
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
        if stale_ok:
            return
        raise ValueError("对话请求已过期，先读取最新观测")
    try:
        if before_publish:
            source.store(path, packet, before_publish=before_publish)
        else:
            source.store(path, packet)
    except OSError:
        if not check_existing():
            raise
    return {"status": "submitted", "request_id": request_id}


@contextmanager
def live_connection(release=None, base=None):
    with TeachingConnection(publish=False, lazy_files=True, known_base=base) as connection:
        if release is None:
            manifest = {name: hashlib.sha256(body).hexdigest() for name, body in deployment_sources().items()}
            release = release_fingerprint(manifest)
        if not re.fullmatch(r'[0-9a-f]{16}', release):
            raise ValueError('无效的板端发布编号')
        connection.brain.release = remote_path(connection.brain.base, 'releases', release)
        connection.brain.client.get_transport().set_keepalive(15)
        yield connection


def terminal_with_events(source, folder, result, events=()):
    if isinstance(source, BoardRun):
        try:
            events = [*events, *source.events(folder, drain=True)]
        except RELAY_ERRORS as error:
            result = {**result, "event_read_error": str(error)}
    return {**result, "events": list(events)}


def next_step(source, folder, wait, after_id, *, upper_io=None, on_progress=None):
    deadline = time.monotonic() + wait
    next_status = 0.
    events = []
    request = None
    while True:
        now = time.monotonic()
        if now >= next_status:
            result = source.status()
            next_status = time.monotonic() + 1.
        if result['status'] in ('not_found', 'launch_retryable', 'stop_pending'):
            return {**result, 'events': events}
        terminal = result['status'] not in CONTINUING
        if terminal:
            return terminal_with_events(source, folder, result, events)
        if isinstance(source, BoardRun):
            events.extend(source.events(folder))
        current = pending(source, detail=True) or {}
        request_id = current.get('request_id')
        # Keep the displayed request while polling for a different one or a corrected reply.
        reply_error = current.get('reply_error')
        if request_id and (request_id != after_id or (reply_error and reply_error != read(
                folder / 'dialogue-progress.json').get('reply_error'))):
            try:
                source.get(f"dialogue/{request_id}/reply.json", MAX_REPLY)
            except FileNotFoundError:
                # Reuse a recent liveness check. Refresh if the read took longer.
                if time.monotonic() >= next_status:
                    result = source.status()
                    next_status = time.monotonic() + 1.
                    if result['status'] not in CONTINUING:
                        return terminal_with_events(source, folder, result, events)
                    if result['status'] != 'running':
                        return {**result, 'events': events}
                if request is None or request['request_id'] != request_id:
                    request = request_packet(source, folder, request_id)
                if request.get('stage') != 'upper-io':
                    status = ('operator_confirmation_required' if request.get('stage') == 'operator-confirmation'
                              else 'decision_required')
                    return {'status': status, 'request': request, 'events': events, 'reply_error': reply_error}
                reply = (upper_io(request_id, request['task']) if upper_io else
                         {'upper_execution_failed': True, 'error': '未连接运控板动作会话'})
                if reply is not None:
                    offer_reply(source, request_id, reply, stale_ok=True)
        if time.monotonic() >= deadline:
            return {**result, 'events': events, 'pending_request_id': request_id}
        if events:
            if on_progress is None:
                return {**result, "events": events}
            on_progress({**result, 'events': events, 'pending_request_id': request_id})
            events = []
        time.sleep(.25)


class TaskUpperSession:
    """Keep one existing factory control session through positioning and handover."""

    def __init__(self, session, *, run_active=None):
        self.session = session
        self.run_active = run_active
        self.action_id = None
        self.terminal = None
        self.first_observation = True
        self.closed = threading.Event()
        self.keepalive = threading.Thread(target=self._keepalive, daemon=True)
        self.keepalive.start()

    def _keepalive(self):
        while not self.closed.wait(3):
            try:
                self._status()
                if self.terminal is not None:
                    return
            except (OSError, EOFError, RuntimeError, SSHException):
                continue
            if self.action_id is not None and self.run_active:
                try:
                    if not self.run_active():
                        return
                except (OSError, EOFError, RuntimeError, SSHException):
                    # A temporary status query failure must not drop an active hold.
                    continue

    def _status(self):
        from lumina.t1_action_session import TERMINAL

        if self.terminal is None:
            try:
                state = self.session.request({'action': 'status'})
            except (OSError, EOFError, RuntimeError, SSHException):
                if not hasattr(self.session, 'terminal_snapshot'):
                    raise
                state = self.session.terminal_snapshot()
            if state['status'] in TERMINAL:
                self.terminal = state
            return state
        return self.terminal

    def exchange(self, request_id, command):
        from lumina.t1_action_session import TERMINAL, UPPER_TOOLS

        operation = command['operation']
        if operation == 'observe':
            deadline = time.monotonic() + (.6 if self.first_observation else 0.)
            self.first_observation = False
            while True:
                feedback = self._status()['feedback']
                if (self.terminal is not None or feedback.get('upper_ready')
                        or (feedback.get('upper_hold') or {}).get('holding') or time.monotonic() >= deadline):
                    return feedback
                time.sleep(.08)
        if operation != 'dispatch' or command['tool'] not in UPPER_TOOLS:
            raise ValueError('示教运控会话只接收已适配的上肢工具')
        if self.terminal is not None or self.action_id == request_id:
            state = self._status()
        else:
            self.action_id = request_id
            state = self.session.request({'action': 'dispatch', 'id': request_id, 'revision': 1,
                                          'tool': command['tool'], 'parameters': command['parameters']})
        receipt = state.get('last_action') or {}
        if state['status'] == 'rejected':
            raise RuntimeError(state['error'])
        if receipt.get('id') != request_id:
            if state['status'] not in TERMINAL:
                return None
            receipt = {}
        if state['status'] in TERMINAL:
            self.terminal = state
        feedback = {**receipt.get('result', {}), 'tool': command['tool'],
                    'control_request_id': request_id, 'control_status': receipt.get('status'),
                    'motion_frames': state.get('feedback', {}).get('motion_frames', 0)}
        if receipt.get('status') not in ('verified', 'unverified'):
            feedback.update(verified=False, upper_execution_failed=True,
                            error=receipt.get('error') or state.get('error') or '原厂上肢执行未确认')
        feedback.update({key: receipt[key] for key in ('detail', 'stop_confirmed', 'stopped_ns', 'stop_error')
                         if key in receipt})
        return feedback

    def stop(self):
        from lumina.t1_action_session import TERMINAL, upper_stop_receipt
        from lumina.t1_dialogue_model import UPPER_STOP_WAIT_S

        deadline = time.monotonic() + UPPER_STOP_WAIT_S
        try:
            state = self._status()
            if state['status'] not in TERMINAL:
                state = self.session.request({'action': 'stop', 'id': uuid4().hex})
            while state['status'] not in TERMINAL and time.monotonic() < deadline:
                time.sleep(.1)
                state = self._status()
            if state['status'] not in TERMINAL:
                raise RuntimeError('运控板未返回上肢停稳与交还回执')
            return upper_stop_receipt(state, bool(self.action_id))
        except (OSError, EOFError, RuntimeError, SSHException, ValueError) as error:
            return {'status': 'stop_unconfirmed', 'stop_confirmed': False, 'error': str(error)}
        finally:
            self.close()

    def close(self):
        if self.closed.is_set():
            return
        self.closed.set()
        self.keepalive.join()
        self.session.close()


class LiveRunBridge:
    """Own the live SSH and SFTP channels for one run, across CLI commands."""

    def __init__(self, folder, run_id, connector=None):
        self.folder = folder
        self.run_id = run_id
        self.connector = connector
        self.link_lock = threading.Lock()
        self.data_lock = threading.Lock()
        self.view_lock = threading.Lock()
        self.stop_lock = threading.Lock()
        self.links = ExitStack()
        self.upper_links = None
        self.source = None
        self.connections = 0
        self.finished = False
        self.known_terminal = None
        self.stop_watch = None
        self.program_watch = None
        self.program_changed = threading.Event()
        self.teaching_connection = None
        self.upper = None
        self.upper_cancelled = threading.Event()
        self.stop_intent = folder / "stop-intent.json"
        self.stop_acknowledged = read(self.stop_intent).get('board_acknowledged') is True
        self.arrival_upper_prepared = False
        self.board_upper_peer = False
        self.board_upper_peer = self._uses_board_upper_peer()

    def _uses_board_upper_peer(self):
        if self.board_upper_peer:
            return True
        release_info = read(self.folder / 'board-release.json')
        if 'upper_transport' in release_info:
            return release_info.get('upper_transport') == 'board'
        if 'release' in release_info:
            return False
        launch_info = read(self.folder / 'request.json')
        return launch_info.get('operation', 'run') == 'run' and launch_info.get('execute') is True

    def _board(self):
        with self.link_lock:
            if self.source:
                transport = self.source.brain.client.get_transport()
                if transport and transport.is_active():
                    return self.source
                self._disconnect_board()
            release_file = self.folder / 'board-release.json'
            if self.connector:
                brain = self.links.enter_context(self.connector())
            else:
                release = read(release_file)
                self.teaching_connection = self.links.enter_context(live_connection(
                    release.get('release'), release.get('base')))
                brain = self.teaching_connection.brain
                if not release.get('base'):
                    try:
                        write_packet(release_file, {**release, 'release': Path(brain.release).name, 'base': brain.base})
                    except OSError:
                        pass  # The live board command channel has already been established.
            self.source = BoardRun(brain, self.run_id)
            self.connections += 1
            return self.source

    def close(self):
        with self.link_lock:
            self._close_links()
            self.source = None

    def _close_links(self):
        if self.upper:
            self.upper.close()
            self.upper = None
        self.links.close()
        if self.upper_links is not None:
            self.upper_links.close()
            self.upper_links = None

    def _disconnect_board(self):
        # One brain/SFTP failure can leave the distinct motion-board channel healthy.
        if self.upper and self.upper_links is None:
            self.upper_links = self.links.pop_all()
        else:
            self.links.close()
        self.source = None
        self.teaching_connection = None

    def _service_upper(self, request_id, packet):
        from t1_control import SSHSession

        try:
            if packet['operation'] == 'stop':
                if not self.upper:
                    raise RuntimeError('运控板动作会话已断开，停稳未确认')
                upper, self.upper = self.upper, None
                return upper.stop()
            if not self.upper:
                if self.upper_cancelled.is_set():
                    raise RuntimeError('本次示教任务已取消')
                if not self.teaching_connection:
                    raise RuntimeError('未取得运控板连接')
                launch = read(self.folder / 'request.json')
                if launch.get('execute') is not True or launch.get('operation', 'run') != 'run':
                    raise RuntimeError('当前任务无上肢执行权限')
                motion = self.teaching_connection.motion_board()
                release = Path(self.teaching_connection.brain.release).name
                motion.release = remote_path(motion.base, 'releases', release)
                session = SSHSession({'run_id': self.run_id, 'cue': launch['cue']}, board=motion)
                self.upper = TaskUpperSession(session, run_active=self._upper_run_active)
            if self.upper_cancelled.is_set():
                raise RuntimeError('本次示教任务已取消')
            return self.upper.exchange(request_id, packet)
        except (OSError, EOFError, RuntimeError, SSHException, ValueError) as error:
            return {'upper_execution_failed': True, 'verified': False, 'tool': packet.get('tool'),
                    'error': str(error) or type(error).__name__}

    def _upper_run_active(self):
        source = self.source
        return source is None or source.status()['status'] in CONTINUING

    def _start(self, source, launch):
        from t1_dialogue_relay import prepare_launch

        prepare_launch(self.folder, launch)
        if self.upper_cancelled.is_set() or self.stop_intent.is_file():
            return source.status()
        brain = source.brain
        operation = launch.get("operation", "run")
        if operation == "learn-session":
            source_session = launch.get("source_session_id", self.run_id)
            if not SESSION_ID.fullmatch(source_session):
                raise ValueError("无效的原示教会话编号")
            command = ["learn-session", source_session, "--cue", launch["cue"],
                       "--notes", launch.get("notes", ""), "--detach"]
            if source_session != self.run_id:
                command += ["--run-id", self.run_id]
            if launch.get("external"):
                command += ["--external", launch["external"]]
        elif operation == "relearn":
            command = ["relearn", launch["cue"], "--run-id", self.run_id, "--detach"]
            if launch.get("source_session_id") is not None:
                if not SESSION_ID.fullmatch(launch["source_session_id"]):
                    raise ValueError("无效的原示教会话编号")
                command += ["--source-session-id", launch["source_session_id"]]
            if launch.get("notes") is not None:
                command += ["--notes", launch["notes"]]
            if launch.get("discard_version") is not None:
                command += ["--discard-version", str(launch["discard_version"])]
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
                from lumina.t1_step_improvement import improvement_sources

                command += ["--execute", "--upper-peer"]
                sources = improvement_sources(self.folder.parent.parent / 'data' / 'teaching',
                                              launch.get('task_session'), launch['cue'])
                if sources:
                    command += ['--improvement-sources', json.dumps(sources)]
                self.board_upper_peer = True
                release_file = self.folder / 'board-release.json'
                write_packet(release_file, {**read(release_file), 'upper_transport': 'board'})
            if launch.get("listen"):
                command += ["--listen"]
            if launch.get("max_decisions") is not None:
                command += ["--max-decisions", str(launch["max_decisions"])]
            if launch.get('route_binding') is not None:
                command += ['--route-binding', json.dumps(launch['route_binding'], ensure_ascii=False)]
        return brain.run(command, timeout=20, checked=False)

    def _perform(self, source, action, command):
        def require_active():
            if self.upper_cancelled.is_set():
                raise ValueError('本次已请求取消，未提交新答复')

        if action == "start":
            return self._start(source, command["launch"])
        if action == "next":
            if self._uses_board_upper_peer():
                self.board_upper_peer = True
            if self.board_upper_peer:
                upper_io = None
            else:
                upper_io = self._service_upper
            if upper_io and not self.arrival_upper_prepared and self.teaching_connection and not self.upper_cancelled.is_set():
                self.arrival_upper_prepared = True
                launch = read(self.folder / 'request.json')
                session = launch.get('task_session')
                if launch.get('execute') is True and isinstance(session, str) and SESSION_ID.fullmatch(session) and not self.upper:
                    package = ROOT / 'runs' / f'board_{session}' / 'task.zip'
                    if package.is_file():
                        with ZipFile(package) as archive:
                            steps = json.loads(archive.read('task.json'))['task']['steps']
                        if any(step.get('action_block') for step in steps):
                            self._service_upper(None, {'operation': 'observe'})
            result = next_step(source, self.folder, command['wait'], command['after_id'], upper_io=upper_io,
                               on_progress=lambda progress: self._record_running_progress(source, progress))
            if result['status'] in ('not_found', 'launch_retryable') and not self.upper_cancelled.is_set():
                launch = read(self.folder / 'request.json')
                if launch.get('run_id') == self.run_id:
                    return self._start(source, launch)
            return result
        if action == "reply":
            confirmation = read(self.folder / 'operator-handoff.json')
            if confirmation.get('request_id') == command['request_id']:
                return {'status': 'already_submitted', 'request_id': command['request_id']}
            response = command['response']
            if isinstance(response, dict) and 'operator_confirmation' in response:
                raise ValueError('现场确认使用工作台按钮提交')
            request = (read(self.folder / command['request_id'] / 'request.json')
                       if REQUEST_ID.fullmatch(command['request_id']) else {})
            if request.get('stage') == 'operator-confirmation':
                raise ValueError('当前步骤正在等待现场确认')
            actions = response.get('actions', []) if isinstance(response, dict) else []
            if (not self.board_upper_peer and REQUEST_ID.fullmatch(command['request_id'])
                    and isinstance(actions, list) and actions and isinstance(actions[-1], dict)
                    and actions[-1].get('action') == 'follow_saved_route'):
                task = json.loads(request['task']) if request.get('stage') == 'decision' else {}
                if (task.get('stage_context') or {}).get('operator_handoff_confirmation'):
                    self.require_handoff_hold(command['request_id'])
            return offer_reply(source, command["request_id"], command["response"], before_publish=require_active)
        if action == 'confirm_handoff':
            launch = read(self.folder / 'request.json')
            request_id = command['request_id']
            if (not REQUEST_ID.fullmatch(request_id) or launch.get('execute') is not True or self.upper_cancelled.is_set()
                    or read(self.folder / 'dialogue-progress.json').get('handoff_confirmation_request_id') != request_id):
                raise ValueError('当前没有可确认挂稳的运行观测')
            request = read(self.folder / request_id / 'request.json')
            stage = request.get('stage')
            if stage == 'operator-confirmation':
                kind = json.loads(request['task']).get('confirmation')
                if kind not in ('pickup', 'delivery', 'verification'):
                    raise ValueError('本次未请求可确认的交接')
                reply = {'operator_confirmation': kind}
            else:
                reply = operator_handoff_reply(json.loads(request['task'])) if stage == 'decision' else None
            if reply is None:
                raise ValueError('需等本趟停稳、持位并进入接袋步骤')
            if not self.board_upper_peer and stage == 'decision':
                self.require_handoff_hold(request_id)
            result = offer_reply(source, request_id, reply, before_publish=require_active)
            result['operator_response'] = reply
            try:
                write_packet(self.folder / 'operator-handoff.json', {'request_id': request_id,
                             'confirmed_ns': time.time_ns(), 'response': reply})
            except OSError as error:
                result['receipt_write_error'] = str(error)
            return result
        if action == 'exception_unavailable':
            request_id = command['request_id']
            if pending(source) != request_id:
                return {'status': 'request_changed'}
            request = read(self.folder / request_id / 'request.json')
            if request.get('stage') != 'perception-exception':
                raise ValueError('当前请求不属于感知异常')
            try:
                source.get(f'dialogue/{request_id}/reply.json', MAX_REPLY)
            except FileNotFoundError:
                try:
                    source.store(f'dialogue/{request_id}/codex-unavailable.json', {
                        'request_id': request_id, 'error': command['error']}, before_publish=require_active)
                except OSError:
                    source.get(f'dialogue/{request_id}/codex-unavailable.json', MAX_REPLY)
                return {'status': 'exception_provider_unavailable', 'request_id': request_id}
            return {'status': 'already_submitted', 'request_id': request_id}
        if action == "status":
            result = source.status()
            if isinstance(source, BoardRun) and result['status'] not in CONTINUING:
                return terminal_with_events(source, self.folder, result)
            if self.upper and result['status'] == 'running' and (request_id := pending(source)):
                request = json.loads(source.get(f'dialogue/{request_id}/request.json', MAX_REQUEST))
                if request.get('stage') == 'upper-io' and request['task']['operation'] == 'stop':
                    reply = self._service_upper(request_id, request['task'])
                    offer_reply(source, request_id, reply, stale_ok=True)
            return result
        return source.cancel()

    def require_handoff_hold(self, request_id):
        feedback = self.upper.exchange(request_id, {'operation': 'observe'}) if self.upper else {}
        hold = feedback.get('upper_hold') or {}
        if hold.get('holding') is not True or hold.get('fault') or self.upper_cancelled.is_set():
            raise ValueError('运控未确认持续持位，未接续返程')

    def _record_running_progress(self, source, result):
        with self.view_lock:
            record_progress(self.folder, self.cancellation_progress(result), {'action': 'next'})
            if isinstance(source, BoardRun):
                source.commit_events(self.folder)

    def cancellation_progress(self, result):
        if not self.upper_cancelled.is_set() or result['status'] == 'stop_pending':
            return {**result, 'ssh_sessions_opened': self.connections}
        progress = read(self.folder / 'dialogue-progress.json')
        status = 'stop_feedback_lost' if progress.get('status') == 'stop_feedback_lost' else 'cancel_requested'
        return {'status': status, 'events': result.get('events', []), 'ssh_sessions_opened': self.connections}

    def run(self, command):
        action = command["action"]
        if action not in ('start', 'next', 'reply', 'stop', 'status', 'confirm_handoff', 'exception_unavailable'):
            raise ValueError("本机转发不支持此指令")
        if action == "stop":
            self.upper_cancelled.set()
            self.program_changed.set()
            result = self._submit_stop()
            if result['status'] in ('cancel_requested', 'stop_feedback_lost'):
                self.watch_stop()
            return result
        launch = command.get('launch') if action == 'start' else None
        if (action == 'status' and self.board_upper_peer and self.upper_cancelled.is_set()
                and self.data_lock.locked()):
            return self._board().status()  # Stop/status remain usable during asset downloads.
        try:
            with self.data_lock:
                if launch:
                    from t1_dialogue_relay import prepare_launch
                    prepare_launch(self.folder, launch)
                result = self._request(action, command)
        except (OSError, EOFError, RuntimeError, SSHException) as error:
            if not (launch and (launch.get('program_watch') or launch.get('operation') in ('learn-session', 'relearn'))
                    and read(self.folder / 'request.json') == launch):
                raise
            result = {'status': 'start_unconfirmed', 'error': str(error)}
        if launch and launch.get('program_watch') and result['status'] in (
                'launched', 'attached', *CONTINUING, 'start_unconfirmed'):
            self.watch_program()
        if action in ('confirm_handoff', 'reply') and result['status'] in ('submitted', 'already_submitted'):
            self.program_changed.set()
        return result

    def watch_program(self):
        if not (self.program_watch and self.program_watch.is_alive()):
            self.program_watch = threading.Thread(target=self._follow_program, daemon=True)
            self.program_watch.start()

    def _submit_stop(self):
        from t1_dialogue_relay import saved_terminal

        with self.stop_lock:
            if (terminal := saved_terminal(self.folder, {'action': 'stop'})) is not None:
                self.finished = True
                return terminal
            if not self.stop_intent.is_file():
                try:
                    write_packet(self.stop_intent, {'board_acknowledged': False})
                except OSError:
                    pass  # A Windows receipt failure must not prevent the board cancel command.
            if self.stop_acknowledged and read(self.folder / 'dialogue-progress.json').get('status') != 'stop_pending':
                return {'status': 'cancel_requested'}
            try:
                result = self._request('stop', {'action': 'stop'})
            except RELAY_ERRORS as error:
                result = {'status': 'stop_feedback_lost', 'error': str(error)}
                with self.view_lock:
                    try:
                        record_progress(self.folder, result, {'action': 'stop'})
                    except OSError:
                        pass
            if result['status'] == 'cancel_requested':
                self.stop_acknowledged = True
                try:
                    write_packet(self.stop_intent, {'board_acknowledged': True})
                except OSError as error:
                    result['receipt_write_error'] = str(error)
            return result

    def watch_stop(self):
        self.upper_cancelled.set()
        with self.view_lock:
            if not self.finished and not (self.stop_watch and self.stop_watch.is_alive()):
                self.stop_watch = threading.Thread(target=self._follow_stop, daemon=True)
                self.stop_watch.start()

    def _follow_program(self):
        after_id = None
        while not self.finished and not self.upper_cancelled.is_set():
            try:
                self.program_changed.clear()
                result = self.run({'action': 'next', 'wait': 0. if after_id else 1., 'after_id': after_id})
                if result.get('request'):
                    after_id = result['request']['request_id']
                elif result['status'] == 'running' and result.get('pending_request_id') != after_id:
                    after_id = None
                if (after_id or result.get('terminal_write_error')
                        or result['status'] in ('not_found', 'launch_retryable', 'stop_pending', 'starting', 'attached')):
                    self.program_changed.wait(1.)
            except RELAY_ERRORS:
                self.program_changed.wait(2.)

    def _follow_stop(self):
        while not self.finished:
            try:
                self.run({'action': 'status'})
            except RELAY_ERRORS:
                pass
            if not self.finished:
                if not self.stop_acknowledged:
                    self._submit_stop()
                time.sleep(.5)

    def _request(self, action, command):
        from t1_dialogue_relay import saved_terminal

        terminal_result = saved_terminal(self.folder, command)
        if terminal_result is not None:
            self.finished = True
            return terminal_result
        if self.known_terminal is not None:
            return self._publish_terminal(self.known_terminal)
        source = self._board()
        carries_events = action in ('next', 'status') and isinstance(source, BoardRun)
        if carries_events:
            source.event_offset = None
        try:
            result = self._perform(source, action, command)
        except (EOFError, TimeoutError, SSHException):
            with self.link_lock:
                if self.source is source:
                    transport = source.brain.client.get_transport()
                    if not transport or not transport.is_active():
                        self._disconnect_board()
                    elif action != 'stop':
                        reset_files = getattr(source.brain, 'reset_file_channel', None)
                        if reset_files:
                            reset_files()
                        else:
                            self._disconnect_board()
            raise RuntimeError("板端连接中断。可用同一运行编号续接；原动作未自动重发") from None
        result["ssh_sessions_opened"] = self.connections
        try:
            with self.view_lock:
                running = result['status'] in CONTINUING
                if self.upper_cancelled.is_set() and action == 'next' and (running or result.get('request')):
                    record_progress(self.folder, self.cancellation_progress(result), command)
                elif self.upper_cancelled.is_set() and action in ('reply', 'confirm_handoff'):
                    pass
                elif action == 'confirm_handoff' and result['status'] == 'submitted':
                    record_progress(self.folder, result, {'action': 'reply', 'response': result['operator_response']})
                elif action == 'exception_unavailable':
                    pass
                elif action == 'reply' and result['status'] == 'already_submitted' and (
                        read(self.folder / 'operator-handoff.json').get('request_id') == command['request_id']):
                    pass  # Preserve the actual response supplied by the operator.
                elif not running or (action != 'status' and not self.upper_cancelled.is_set()) or result['status'] == 'stop_pending':
                    record_progress(self.folder, result, command)
                if carries_events:
                    source.commit_events(self.folder)
        except OSError as error:
            result['progress_write_error'] = str(error)
        if action in ('next', 'status') and result['status'] not in (
                *CONTINUING, 'launched', 'attached', 'start_unconfirmed', 'decision_required', 'operator_confirmation_required'):
            if self.upper:
                upper, self.upper = self.upper, None
                result['upper_stop'] = upper.stop()
                if fault := (result['upper_stop'].get('upper_hold') or {}).get('fault'):
                    result['upper_control_fault'] = fault
                if 'upper_release' in result['upper_stop']:
                    release = result['upper_stop']['upper_release']
                    result['upper_release'] = release
                    if not release['released'] and result['status'].startswith('completed'):
                        result.update(status='upper_release_unconfirmed', error=release['error'])
                if result['status'] == 'cancelled':
                    result['stop_confirmed'] = (result.get('brain_stop_confirmed', result.get('stop_confirmed')) is True
                                                and result['upper_stop']['stop_confirmed'])
            if result["status"] in ("learned", "testable"):
                package_folder = ROOT / "runs" / f"board_{self.run_id}"
                package_folder.mkdir(exist_ok=True)
                package = source.get("task.zip", 64 * 1024 * 1024)
                (package_folder / "task.zip").write_bytes(package)
                write_packet(package_folder / "result.json", result)
                launch = json.loads((self.folder / "request.json").read_bytes())
                write_packet(package_folder / "learning-source.json", {"cue": launch["cue"]})
                sync_relearned_selection(ROOT, self.run_id, result, launch)
                result["windows_run"] = str(package_folder)
            else:
                result["windows_run"] = str(self.folder)
            self.known_terminal = result
            return self._publish_terminal(result)
        return result

    def _publish_terminal(self, result):
        try:
            write_packet(self.folder / 'terminal.json', result)
        except OSError as error:
            return {**result, 'terminal_write_error': str(error)}
        self.finished = True
        return result


def main(argv):
    if argv[:1] == ["_relay"]:
        from t1_dialogue_relay import serve

        run_id = argv[1]
        if not SESSION_ID.fullmatch(run_id):
            raise ValueError("无效的运行编号")
        folder = ROOT / "runs" / f"dialogue_{run_id}"
        bridge = LiveRunBridge(folder, run_id)
        if bridge.stop_intent.is_file():
            bridge.watch_stop()
        elif read(folder / 'request.json').get('program_watch'):
            bridge.watch_program()
        serve(folder, bridge, watch_terminal=True)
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
    relearn.add_argument("--source-session-id")
    relearn.add_argument("--notes")
    relearn.add_argument("--discard-version", type=int)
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
                if args.source_session_id is not None:
                    command["launch"]["source_session_id"] = args.source_session_id
                if args.notes is not None:
                    command["launch"]["notes"] = args.notes
                if args.discard_version is not None:
                    if args.discard_version < 1 or args.source_session_id is None:
                        parser.error("清除旧版并重学需要正整数版本号和明确的原示教会话")
                    command["launch"]["discard_version"] = args.discard_version
            else:
                command["launch"] = {"run_id": run_id, "cue": args.cue, "execute": args.execute,
                                     "task_session": args.task_session}
        elif args.action == "next":
            command.update(wait=args.wait, after_id=args.after_id)
        elif args.action == "reply":
            command.update(request_id=args.request_id, response=reply)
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
