"""Run one-shot teaching and visual task execution on the T1 Pro brain board."""
import argparse
import json
import os
import sqlite3
import subprocess
import sys
import time
from contextlib import contextmanager
from pathlib import Path
from urllib.parse import urlsplit
from zipfile import BadZipFile, ZipFile

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))

from lumina.teaching_memory import (export_memory, memory_is_retired, normalize_cue, recall_memory,
                                    retire_memory, reusable_action_blocks, save_memory)
from lumina.teaching_session import write_json
from lumina.t1_task_checkpoint import last_run_event
from lumina.t1_teaching_program import BOARD_RECEIPTS_POLICY, format_learning_gaps
from lumina.t1_teaching_capture import (cancellation_file, capture, capture_ready_for_learning, discard_capture,
                                        learning_lock_path, mark_capture, mark_node, session_path,
                                        start_capture, status, stop_capture)


def remember(memory, run, cue, draft, *, require_program=False, source_session=None):
    session = json.loads((run / 'session.json').read_bytes())
    gaps = list(draft.get('learning_gaps', ()))
    testable_until = 0
    if require_program:
        from lumina.teaching_session import mapped_learning_gaps, unmeasured_upper_joints
        from lumina.t1_teaching_program import validate_program

        if draft['session_id'] != run.name or (source_session is not None
                and draft.get('source_session_id', draft['session_id']) != source_session):
            raise ValueError('已有学习提案与本次示教录制或运行不一致')
        steps = draft['task']['steps']
        mapped = bool(session.get('teaching_map') and session.get('navigation_mode', 'mapped') == 'mapped')
        validate_program(draft.get('pyrua_program'), steps, mapped=mapped, learning_gaps=gaps)
        if mapped:
            for gap in mapped_learning_gaps(steps):
                if gap not in gaps:
                    gaps.append(gap)
        for number, step in enumerate(steps, 1):
            if missing := unmeasured_upper_joints(step, session.get('telemetry', {})):
                gaps.append({'step': number, 'action': step['action'],
                             'reason': '停稳示教帧缺少当前关节的对齐实测：' + '、'.join(sorted(missing))})
        if mapped and not (run / 'mapped-route.json').is_file() and not gaps:
            for number, step in enumerate(steps, 1):
                if step['kind'] == 'navigation':
                    gaps.append({'step': number, 'action': step['action'], 'reason': '尚未保存同图实测路线。'})
                    break
    if gaps:
        write_json(run / 'proposal.json', {**draft, 'learning_gaps': gaps})
        if require_program:
            outstanding_hold = False
            first_gap = min(gap['step'] for gap in gaps)
            for number, step in enumerate(steps[:first_gap - 1], 1):
                if step['kind'] == 'navigation' and not session.get('teaching_map', {}).get('navigation_ready'):
                    break
                handoff = step.get('handoff_kind')
                holding_action = any(item['action'] in ('upper_joint', 'upper_pose')
                                     and item['parameters'].get('finish', 'hold') == 'hold'
                                     for item in (step.get('action_block') or {}).get('actions', ()))
                if handoff == 'delivery':
                    outstanding_hold = False
                elif handoff == 'pickup' or holding_action:
                    outstanding_hold = True
                if not outstanding_hold:
                    testable_until = number
        if not testable_until:
            return {'status': 'blocked', 'proposal_preserved': True, 'learning_gaps': gaps,
                    'error': '示教草案已保存。部分步骤仍缺执行证据。' + format_learning_gaps(gaps)}
        draft = {**draft, 'task': {**draft['task'], 'steps': steps[:testable_until]},
                 'pyrua_program': {**draft['pyrua_program'], 'cells': draft['pyrua_program']['cells'][:testable_until]},
                 'testable_until_step': testable_until, 'learning_gaps': gaps,
                 'execution_policy': BOARD_RECEIPTS_POLICY}

    def prepare(version):
        temporary = run / ".task-pending.zip"
        temporary.unlink(missing_ok=True)
        export_memory(temporary, run, cue, version, draft)
        temporary.replace(run / "task.zip")

    def restore_package(version):
        if not (run / 'task.zip').is_file():
            prepare(version)

    version = save_memory(memory, cue, draft, prepare=prepare, restore=restore_package)
    result = {"status": "learned", "version": version, "task": draft["task"], "package": "task.zip"}
    if testable_until:
        result.update(status='testable', testable_until_step=testable_until, learning_gaps=gaps,
                      proposal_preserved=True)
    if program := draft.get('pyrua_program'):
        result['pyrua_program'] = program
    if policy := draft.get('execution_policy'):
        result['execution_policy'] = policy
    result['navigation_mode'] = session.get('navigation_mode', 'scene')
    if session.get('teaching_map'):
        result['teaching_map'] = session['teaching_map']
    return result


def select_run_task(workspace, memory, cue, task_session, *, pinned=False):
    if task_session is None:
        version, draft = recall_memory(memory, cue)
        return session_path(workspace, draft["session_id"]) / "task.zip", version
    from lumina.board_agent import _read_member

    package = session_path(workspace, task_session) / "task.zip"
    with ZipFile(package) as archive:
        task = json.loads(_read_member(archive, "task.json", 2 * 1024 * 1024))
    if task["session_id"] != task_session:
        raise ValueError("恢复的任务包与示教会话不一致")
    # A restored session identifies a demonstration, not a frozen revision.
    # The wake phrase may differ from the saved cue, so resolve using the package cue.
    source = task.get("source_session_id", task["session_id"])
    latest = None
    if not pinned and not task.get('testable_until_step'):
        try:
            latest_version, latest = recall_memory(memory, task["cue"], source_session_id=source)
        except ValueError:
            pass
    if latest is not None and latest_version > task["version"]:
        package = session_path(workspace, latest["session_id"]) / "task.zip"
        with ZipFile(package) as archive:
            selected = json.loads(_read_member(archive, "task.json", 2 * 1024 * 1024))
        if (selected["version"] != latest_version or selected["session_id"] != latest["session_id"]
                or selected.get("source_session_id", selected["session_id"]) != source):
            raise ValueError("最新任务记忆与任务包版本不一致")
        return package, latest_version
    if memory_is_retired(memory, task["cue"], task_session):
        raise ValueError("所选任务版本已清除，请等待重新学习完成")
    return package, task["version"]


def publish_result(run, result):
    result["run"] = str(run)
    temporary = run / ".result.tmp"
    try:
        write_json(temporary, result)
        temporary.replace(run / "result.json")
    except OSError as error:
        from lumina.t1_dialogue_model import write_packet

        result.setdefault("evidence_errors", {})["result.json"] = str(error)
        try:
            write_packet(run / "result.json", result)
        except OSError:
            # Detached workers already have an open event stream for this run.
            print(json.dumps({"event": "run_terminal", "result": result}, ensure_ascii=False), flush=True)


def recorded_terminal(run):
    result = run / "result.json"
    try:
        return json.loads(result.read_bytes())
    except (OSError, ValueError):
        pass
    event = last_run_event(run, "run_terminal")
    return event.get("result") if event else None


@contextmanager
def launch_lock(run, name=".launch.lock"):
    if os.name == "nt":
        import msvcrt

        with (run / name).open("a+b") as lock:
            lock.seek(0)
            try:
                msvcrt.locking(lock.fileno(), msvcrt.LK_NBLCK, 1)
            except OSError:
                yield None
            else:
                try:
                    yield lock
                finally:
                    lock.seek(0)
                    msvcrt.locking(lock.fileno(), msvcrt.LK_UNLCK, 1)
        return
    from fcntl import LOCK_EX, LOCK_NB, flock

    with (run / name).open("a") as lock:
        try:
            flock(lock, LOCK_EX | LOCK_NB)
        except BlockingIOError:
            yield None
        else:
            yield lock


@contextmanager
def motion_action_session(run, cue, revision=1):
    from fcntl import LOCK_EX, LOCK_NB, flock

    import rclpy
    from lumina.t1_action_session import ActionSession, FactoryBackend

    run.parent.mkdir(parents=True, exist_ok=True)
    with (run.parent / ".motion.lock").open("a") as lock:
        flock(lock, LOCK_EX | LOCK_NB)
        run.mkdir(exist_ok=False)
        context = rclpy.Context()
        rclpy.init(args=[], context=context)
        node = rclpy.create_node("lumina_codex_control", context=context,
                                 enable_rosout=False, start_parameter_services=False)
        try:
            profile = json.loads((ROOT / "configs/t1_agent_rgbd.json").read_bytes())
            session = ActionSession(run.name, "live", cue,
                                    lambda cancel: FactoryBackend(node, profile, cancel, run), revision=revision)
            try:
                yield session
            finally:
                session.close()
        finally:
            node.destroy_node()
            context.shutdown()


def detached_status(run):
    if (run / "result.json").is_file():
        result = recorded_terminal(run)
        if result is not None:
            return with_upper_recovery(run, result)
    launch = run / "launch.json"
    if not launch.is_file():
        if run.is_dir() and sys.platform.startswith("linux"):
            with launch_lock(run) as lock:
                if lock is None:
                    return {"status": "starting"}
                if launch.is_file():
                    return detached_status(run)
                if (result := recorded_terminal(run)) is not None:
                    return with_upper_recovery(run, result)
        if cancellation_file(run).exists() and not (
                (run / ".launch-claimed").exists() and (run / "run-events.jsonl").is_file()):
            return cancelled_before_launch(run)
        if not run.is_dir():
            return {"status": "not_found"}
        if (run / ".launch-claimed").exists() and (run / "run-events.jsonl").is_file():
            return with_upper_recovery(run, {"status": "stop_pending", "process_exited": True,
                "error": "旧版启动记录缺少进程登记，尚无法核对本次执行与停稳", "run": str(run)})
        return {"status": "launch_retryable"}
    progress = run / "navigation-progress.json"
    try:
        navigation = json.loads(progress.read_bytes())
    except (OSError, ValueError):
        navigation = {}
    launch_data = json.loads(launch.read_bytes())
    pid = launch_data["pid"]
    if sys.platform.startswith("linux"):
        try:
            command = Path(f"/proc/{pid}/cmdline").read_bytes().split(b"\0")
        except FileNotFoundError:
            command = []
        if b"--detached-worker" not in command or run.name.encode("ascii") not in command:
            if (result := recorded_terminal(run)) is not None:
                return with_upper_recovery(run, result)
            if launch_data.get("motion") is False:
                return {**navigation, "status": "blocked", "process_exited": True,
                        "motion_commands_sent": False,
                        "error": "板端进程已退出，未写出终态", "run": str(run)}
            return with_upper_recovery(run, {**navigation, "status": "stop_pending", "process_exited": True,
                "error": "板端进程已退出，正在核对同次执行与停稳", "run": str(run)})
    recovery = run / "upper-peer-recovery.json"
    if recovery.is_file():
        try:
            return {**navigation, **json.loads(recovery.read_bytes())}
        except (OSError, ValueError):
            pass
    return {**navigation, "status": "running"}


def with_upper_recovery(run, result):
    result = result.copy()
    native = run / "native-stop.json"
    try:
        result["native_stop"] = json.loads(native.read_bytes())
    except (OSError, ValueError):
        try:
            result["native_stop"] = json.loads((run / "native-stop-progress.json").read_bytes())
        except (OSError, ValueError):
            pass
    if (native_stop := result.get("native_stop")) and native_stop.get("stop_confirmed") is True:
        result.update(brain_stop_confirmed=True, stopped_ns=native_stop["stopped_ns"])
    previous_stop = result.get("upper_stop") or {}
    try:
        stopped = json.loads((run / "upper-peer-stop.json").read_bytes())
    except (OSError, ValueError):
        stopped = previous_stop
    else:
        result["upper_stop"] = stopped
        if (stopped.get("stop_confirmed") is True and stopped.get("motion_frames") == 0
                and not previous_stop.get("motion_frames") and not stopped.get("upper_release")):
            result["upper_release"] = {"released": True, "required": False, "source": "no_upper_motion"}
    if release := stopped.get("upper_release"):
        result["upper_release"] = release
    upper_needed = (run / "upper-peer-started").is_file() or bool(stopped)
    upper_finished = stopped.get("stop_confirmed") is True and stopped.get("upper_release", {}).get("released") is not False
    if result.get("brain_stop_confirmed") is True and (not upper_needed or upper_finished):
        result["stop_confirmed"] = True
        if stopped.get("stopped_ns"):
            result["stopped_ns"] = max(result.get("stopped_ns") or 0, stopped["stopped_ns"])
        if result["status"] in ("stop_pending", "upper_stop_unconfirmed", "upper_release_unconfirmed"):
            if cancellation_file(run).exists():
                result["status"] = "cancelled"
    return result


def recover_native_stop(run):
    from fcntl import LOCK_EX, LOCK_NB, flock
    import rclpy

    from lumina.t1_dialogue_model import write_packet
    from lumina.t1_native_navigation import FactoryNavigation
    from lumina.t1_visual_runtime import Robot

    def save_progress(update):
        write_packet(run / "native-stop-progress.json", update)

    with (run.parent / ".motion.lock").open("a") as lock:
        flock(lock, LOCK_EX | LOCK_NB)
        if detached_status(run).get("process_exited") is not True or not cancellation_file(run).is_file():
            return
        scope = last_run_event(run, "brain_motion_scope")
        if scope is None:
            try:
                scope = json.loads((run / "brain-motion.json").read_bytes())
            except (OSError, ValueError):
                scope = {}
        if scope.get("stop_confirmed") is True:
            # The last dispatched brain-side motion already left a stop receipt.
            receipt = {**scope, "source": "same_run_motion_receipt"}
        elif goal_uuid := scope.get("goal_uuid"):
            rclpy.init()
            node = rclpy.create_node("lumina_owned_stop_recovery", enable_rosout=False, start_parameter_services=False)
            try:
                profile = json.loads((ROOT / "configs/t1_agent_rgbd.json").read_bytes())
                robot = Robot(node, profile, True)
                receipt = FactoryNavigation(robot).stop_follow_goal(goal_uuid, on_state=save_progress)
                write_packet(run / "native-stop.json", receipt)
            finally:
                try:
                    node.destroy_node()
                finally:
                    rclpy.shutdown()
            return
        else:
            receipt = {"stop_confirmed": False, "reason": "missing_owned_motion_receipt"}
        write_packet(run / "native-stop.json", receipt)


def request_native_stop(run, state):
    if (os.name == "nt" or state.get("status") != "stop_pending" or state.get("process_exited") is not True
            or not cancellation_file(run).is_file() or (run / "native-stop.json").is_file()):
        return
    # The worker inherits the same lock, so status polling can only attach.
    with launch_lock(run, ".native-stop-worker.lock") as lock:
        if lock is None or (run / "native-stop.json").is_file():
            return
        with (run / "native-stop.log").open("ab") as log:
            subprocess.Popen([sys.executable, str(Path(__file__).resolve()), "--workdir",
                              str(run.parent.parent), "recover-native-stop", run.name],
                             stdin=subprocess.DEVNULL, stdout=log, stderr=log, start_new_session=True,
                             pass_fds=(lock.fileno(),))


def cancelled_before_launch(run):
    return {"status": "cancelled", "run": str(run), "stop_confirmed": True,
            "motion_commands_sent": False}


def launch_detached(run, key):
    run.mkdir(parents=True, exist_ok=True)
    with launch_lock(run) as lock:
        if lock is None or (run / "launch.json").exists() or recorded_terminal(run) is not None:
            return {"status": "attached", "run": str(run)}
        if (run / ".launch-claimed").exists() and (run / "run-events.jsonl").exists():
            return {"status": "attached", "run": str(run)}
        if cancellation_file(run).exists():
            result = cancelled_before_launch(run)
            publish_result(run, result)
            return result
        command = [sys.executable, str(Path(__file__).resolve()),
                   *(arg for arg in sys.argv[1:] if arg != "--detach"), "--detached-worker"]
        child = None
        try:
            with (run / "run-events.jsonl").open("ab") as events, (run / "run-stderr.log").open("ab") as errors:
                options = {} if os.name == "nt" else {"pass_fds": (lock.fileno(),)}
                child = subprocess.Popen(command, stdin=subprocess.DEVNULL if key is None else subprocess.PIPE,
                                         stdout=events, stderr=errors, start_new_session=True,
                                         **options)
                if os.name == "nt":
                    # Local offline launches cannot inherit a POSIX lock.
                    (run / ".launch-claimed").mkdir(exist_ok=True)
                if key is not None:
                    with child.stdin as pipe:
                        pipe.write((key + "\n").encode("utf-8"))
        except OSError as error:
            return {"status": "launch_retryable" if child is None else "starting",
                    "error": str(error), "run": str(run)}
    return {"status": "launched", "run": str(run)}


def register_detached_worker(run, *, motion):
    from lumina.t1_dialogue_model import write_packet

    write_packet(run / "launch.json", {"pid": os.getpid(), "motion": motion})


def model_credentials(line, provider='deepseek'):
    """Legacy DS-only input or a private JSON envelope, never included in logs."""
    if line.lstrip().startswith('{'):
        try:
            data = json.loads(line)
        except ValueError:
            raise ValueError('模型凭据封装无效') from None
        if (not isinstance(data, dict) or set(data) - {'deepseek', 'ace', 'openai'} or
                any(not isinstance(v, str) or '\n' in v or '\r' in v for v in data.values())):
            raise ValueError('模型凭据封装无效')
        return data
    return {provider: line, 'ace': os.getenv('LUMINA_ACE_API_KEY', '')}


def main():
    runtime = json.loads((ROOT / 'configs/t1_model_runtime.json').read_bytes())
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--workdir", type=Path, default=ROOT)
    parser.add_argument("--provider", choices=("codex",), default="codex")
    parser.add_argument("--model", help=argparse.SUPPRESS)
    parser.add_argument("--port", type=int, default=8080, help=argparse.SUPPRESS)
    parser.add_argument("--key-stdin", action="store_true", help=argparse.SUPPRESS)
    commands = parser.add_subparsers(dest="command", required=True)
    for action in ('chat-observe', 'chat-move'):
        chat = commands.add_parser(action)
        chat.add_argument('--run-id', required=True)
        chat.add_argument('--intrinsics', type=Path, default=ROOT / 'configs/t1_agent_rgbd.json')
        if action == 'chat-move':
            chat.add_argument('--observation', required=True)
            chat.add_argument('--forward-m', type=float, required=True)
            chat.add_argument('--left-m', type=float, required=True)
            chat.add_argument('--yaw-rad', type=float, required=True)
            chat.add_argument('--reason', required=True)
    control = commands.add_parser("control-session")
    control.add_argument("run_id")
    commands.add_parser("control-lock")
    commands.add_parser("upper-peer-server")
    commands.add_parser("upper-peer-probe")
    peer_stop = commands.add_parser("upper-peer-stop")
    peer_stop.add_argument("run_id")
    commands.add_parser("control-check")
    learning = commands.add_parser("learn")
    learning.add_argument("video", type=Path)
    learning.add_argument("--cue", required=True)
    learning.add_argument("--notes", default="")
    learning.add_argument("--run-id")
    learning.add_argument("--detach", action="store_true")
    learning.add_argument("--detached-worker", action="store_true", help=argparse.SUPPRESS)
    recall = commands.add_parser("recall")
    recall.add_argument("cue")
    improve = commands.add_parser("improve-task", help="从已有运行回执改进所选任务的失败步骤")
    improve.add_argument("--task-session", required=True)
    improve.add_argument("--failure-run", required=True, help="原运行编号或工作台回执目录")
    commands.add_parser("clock")
    camera_ready = commands.add_parser("camera-ready")
    camera_ready.add_argument("--output", type=Path)
    camera_ready.add_argument("--boot", action="store_true", help=argparse.SUPPRESS)
    run_status = commands.add_parser("run-status")
    run_status.add_argument("session")
    commands.add_parser("recover-native-stop").add_argument("session")
    commands.add_parser("map-backup")
    site_map = commands.add_parser("site-map")
    site_map.add_argument("action", choices=("status", "inspect", "import", "start", "save", "cancel", "preview",
                                             "load", "restore", "pose", "photo", "check-build", "fetch-cleanup", "enable-boot",
                                             "configure-radius"))
    site_map.add_argument("--payload", default="{}")
    commands.add_parser("site-map-preview-stream").add_argument("session")
    commands.add_parser("site-map-pose-stream").add_argument("identity")
    site_nav = commands.add_parser("site-navigate")
    site_nav.add_argument("session")
    site_nav.add_argument("--payload", required=True)
    site_nav.add_argument("--detach", action="store_true")
    site_nav.add_argument("--detached-worker", action="store_true", help=argparse.SUPPRESS)
    for action in ('start', 'save', 'cancel'):
        commands.add_parser('teaching-map-' + action).add_argument('session')
    node_marker = commands.add_parser('capture-node')
    node_marker.add_argument('session')
    node_marker.add_argument('--kind', choices=('auto', 'navigation', 'skill'), default='auto')
    node_marker.add_argument('--label', default='')
    for action in ("capture-start", "capture-worker", "capture-mark", "capture-stop", "capture-discard", "capture-status", "cancel"):
        collection = commands.add_parser(action)
        collection.add_argument("session")
        if action in ("capture-start", "capture-worker"):
            collection.add_argument("--joint-only", action="store_true")
        if action == "capture-start":
            collection.add_argument("--site-map")
        if action == "capture-stop":
            collection.add_argument("--background", action="store_true")
    teaching = commands.add_parser("learn-session")
    teaching.add_argument("session")
    teaching.add_argument("--cue", required=True)
    teaching.add_argument("--notes", default="")
    teaching.add_argument("--external", type=Path)
    teaching.add_argument("--run-id")
    teaching.add_argument("--detach", action="store_true")
    teaching.add_argument("--detached-worker", action="store_true", help=argparse.SUPPRESS)
    relearn = commands.add_parser("relearn")
    relearn.add_argument("cue")
    relearn.add_argument("--run-id", required=True)
    relearn.add_argument("--source-session-id")
    relearn.add_argument("--failure-run", help="根据这次执行的失败回执重学原示教")
    relearn.add_argument("--notes")
    relearn.add_argument("--discard-version", type=int)
    relearn.add_argument("--detach", action="store_true")
    relearn.add_argument("--detached-worker", action="store_true", help=argparse.SUPPRESS)
    decision = commands.add_parser("decide")
    decision.add_argument("package", type=Path)
    decision.add_argument("observation", type=Path)
    decision.add_argument("--step", type=int, default=1)
    decision.add_argument("--native-waypoints", action="store_true")
    decision.add_argument('--ace-grounding', action='store_true')
    decision.add_argument("--detach", action="store_true")
    decision.add_argument("--detached-worker", action="store_true", help=argparse.SUPPRESS)
    decision.add_argument("--run-id")
    running = commands.add_parser("run")
    running.add_argument("cue")
    running.add_argument("--task-session", help="Use this saved task version and the entered cue for this run")
    running.add_argument("--improvement-sources", type=json.loads, default=[], help=argparse.SUPPRESS)
    running.add_argument('--ace-grounding', action='store_true')
    running.add_argument("--intrinsics", type=Path, required=True)
    running.add_argument("--execute", action="store_true", help="Explicitly enable factory movement and speech")
    running.add_argument("--native-waypoints", action="store_true")
    running.add_argument("--max-decisions", type=int)
    running.add_argument("--route-binding", type=json.loads, help="Use a same-map route binding for this run")
    running.add_argument("--dialogue-model", action="store_true", help="Use the active Codex chat for runtime decisions")
    running.add_argument("--motion-relay", action="store_true", help=argparse.SUPPRESS)
    running.add_argument("--upper-peer", action="store_true", help=argparse.SUPPRESS)
    running.add_argument("--run-id")
    running.add_argument("--resume-run", help="Continue from the last confirmed step of this previous run")
    running.add_argument("--listen", action="store_true")
    running.add_argument("--detach", action="store_true")
    running.add_argument("--detached-worker", action="store_true", help=argparse.SUPPRESS)
    args = parser.parse_args()
    if args.command == "relearn" and args.discard_version is not None:
        if args.discard_version < 1 or args.source_session_id is None:
            parser.error("清除旧版并重学需要正整数版本号和明确的原示教会话")
    if args.command == 'run' and args.route_binding is not None and not args.task_session:
        parser.error('本次路线需要指定对应的示教版本会话')

    workspace = args.workdir.resolve()
    if args.command == 'relearn' and args.failure_run is not None:
        try:
            failed_run = session_path(workspace, args.failure_run)
            if args.failure_run == args.run_id or not failed_run.is_dir():
                raise ValueError('失败反馈需指定已有且与本次重学不同的运行编号')
        except ValueError as error:
            print(json.dumps({'status': 'blocked', 'error': str(error)}, ensure_ascii=False))
            return 1
    memory = workspace / "data" / "teaching" / "memory.sqlite3"
    if args.command == 'improve-task':
        from lumina.t1_step_improvement import package_identity, record_failure

        try:
            selected = session_path(workspace, args.task_session)
            package = selected / 'task.zip'
            if not package.is_file():
                package = selected.with_name('board_' + selected.name) / 'task.zip'
            identity = package_identity(package)
            if identity['session_id'] != selected.name:
                raise ValueError('任务包与所选版本会话不一致')
            failed = Path(args.failure_run)
            if not failed.exists():
                failed = session_path(workspace, args.failure_run)
            change = record_failure(memory.parent, package, failed, identity=identity)
            result = {'status': 'improvement_saved' if change else 'no_applicable_improvement',
                      'step_improvement': change, 'motion_commands_sent': False}
        except (OSError, ValueError, KeyError, BadZipFile, sqlite3.Error) as error:
            result = {'status': 'blocked', 'error': str(error), 'motion_commands_sent': False}
        print(json.dumps(result, ensure_ascii=False))
        return int(result['status'] == 'blocked')
    if args.command == "control-check":
        import rclpy
        from rosidl_runtime_py.utilities import get_message
        from lumina.t1_action_session import FactoryBackend
        from lumina.t1_teaching_capture import preferred_joint_feedback_backend

        for kind in ("aimdk_msgs/msg/McCommonState", "aimdk_msgs/msg/McLocomotionVelocity",
                     "aimdk_msgs/msg/JointStateArray", "nav_msgs/msg/Odometry"):
            get_message(kind)
        print(json.dumps({"status": "ready", "control_protocol": 1, "motion_commands_sent": False,
                          "iceoryx_joint_backend": preferred_joint_feedback_backend()}))
        return 0
    if args.command.startswith("upper-peer-"):
        from lumina.t1_upper_peer import SshTransport, UpperPeer, serve

        if args.command == "upper-peer-server":
            serve(workspace, motion_action_session)
        elif args.command == "upper-peer-probe":
            transport = SshTransport(workspace)
            try:
                result = transport.request({"command": {"action": "probe"}}, lambda: False)
            finally:
                transport.close()
            print(json.dumps(result))
        else:
            from fcntl import LOCK_EX, LOCK_NB, flock
            from lumina.t1_dialogue_model import write_packet

            run = session_path(workspace, args.run_id)
            with (run / ".upper-peer-stop.lock").open("a") as lock:
                try:
                    flock(lock, LOCK_EX | LOCK_NB)
                except BlockingIOError:
                    return 0
                result = UpperPeer(run, "").exchange("stop")
                write_packet(run / "upper-peer-stop.json", result)
                print(json.dumps(result, ensure_ascii=False))
        return 0
    if args.command in ("control-session", "control-lock"):
        from fcntl import LOCK_EX, LOCK_NB, flock
        from lumina.t1_action_session import LEASE_S, ActionSession, FactoryBackend, serve_board
        from lumina.t1_dialogue_model import json_bytes

        (workspace / "runs").mkdir(parents=True, exist_ok=True)
        with (workspace / "runs" / ".motion.lock").open("a") as lock:
            flock(lock, LOCK_EX | LOCK_NB)
            if args.command == "control-lock":
                sys.stdout.buffer.write(json_bytes({"control": {"status": "locked"}}))
                sys.stdout.buffer.flush()
                if sys.stdin.buffer.readline() != b"release\n":
                    time.sleep(LEASE_S + 15)
                return 0
            run = session_path(workspace, args.run_id)
            run.mkdir(exist_ok=False)  # A previously started session cannot be replayed.
            context = json.loads(sys.stdin.buffer.readline())
            import rclpy
            rclpy.init(args=[])
            node = rclpy.create_node("lumina_codex_control", enable_rosout=False, start_parameter_services=False)
            try:
                profile = json.loads((ROOT / "configs/t1_agent_rgbd.json").read_bytes())
                revision = context.get("revision", 1)
                if type(revision) is not int or revision < 1:
                    raise ValueError("无效的控制修订号")
                session = ActionSession(args.run_id, "live", context["cue"],
                                        lambda cancel: FactoryBackend(node, profile, cancel, run), revision=revision)
                serve_board(session, run)
            finally:
                node.destroy_node()
                rclpy.shutdown()
        return 0
    if args.command == "clock":
        print(json.dumps({"time_ns": time.time_ns()}))
        return 0
    if args.command == 'capture-node':
        print(json.dumps(mark_node(session_path(workspace, args.session), args.kind, args.label), ensure_ascii=False))
        return 0
    if args.command == "camera-ready":
        from fcntl import LOCK_EX, LOCK_NB, flock
        from lumina.t1_camera_health import ensure_camera
        (workspace / "runs").mkdir(parents=True, exist_ok=True)
        with (workspace / "runs" / ".motion.lock").open("a") as lock:
            flock(lock, LOCK_EX | LOCK_NB)
            result = ensure_camera(args.output or workspace / "camera-health", boot=args.boot)
        print(json.dumps(result, ensure_ascii=False))
        return 0
    if args.command == "run-status":
        run = session_path(workspace, args.session)
        state = detached_status(run)
        try:
            request_native_stop(run, state)
        except OSError as error:
            state["stop_recovery_error"] = str(error)
        print(json.dumps(state, ensure_ascii=False))
        return 0
    if args.command == "recover-native-stop":
        try:
            recover_native_stop(session_path(workspace, args.session))
        except BlockingIOError:
            pass  # The original worker or another recovery already owns the motion context.
        return 0
    if args.command.startswith('teaching-map-'):
        from lumina.t1_teaching_map import teaching_map_command
        try:
            result = teaching_map_command(workspace, session_path(workspace, args.session), args.command.rsplit('-', 1)[1])
        except (ValueError, RuntimeError, OSError, ImportError) as error:
            result = {'status': 'blocked', 'error': str(error)}
        print(json.dumps(result, ensure_ascii=False))
        return int(result['status'] == 'blocked')
    if args.command == "site-map-preview-stream":
        from lumina.t1_map_board import serve_mapping_preview

        serve_mapping_preview(workspace, args.session, sys.stdin, sys.stdout.buffer)
        return 0
    if args.command == "site-map-pose-stream":
        from lumina.t1_map_board import serve_saved_map_pose

        serve_saved_map_pose(json.loads(args.identity), sys.stdin, sys.stdout.buffer, workspace=workspace)
        return 0
    if args.command == "site-navigate":
        run = session_path(workspace, args.session)
        if args.detach:
            run.parent.mkdir(parents=True, exist_ok=True)
            result = launch_detached(run, None)
        else:
            from lumina.t1_map_board import run_site_navigation

            if not args.detached_worker:
                run.mkdir(parents=True, exist_ok=False)
            try:
                if args.detached_worker:
                    register_detached_worker(run, motion=True)
                if cancellation_file(run).exists():
                    result = cancelled_before_launch(run)
                    publish_result(run, result)
                    print(json.dumps(result, ensure_ascii=False), flush=True)
                    return 0
                profile = json.loads((ROOT / "configs/t1_agent_rgbd.json").read_bytes())
                result = run_site_navigation(workspace, run, json.loads(args.payload), profile)
            except (ValueError, TypeError, OSError, KeyError) as error:
                result = {"status": "blocked", "error": str(error), "start_attempted": False}
            publish_result(run, result)
        print(json.dumps(result, ensure_ascii=False), flush=True)
        return int(result["status"] == "blocked")
    if args.command == "site-map":
        from lumina.t1_map_board import install_boot_service, run_map_command

        try:
            profile = json.loads((ROOT / "configs/t1_agent_rgbd.json").read_bytes())
            if args.action == "enable-boot":
                result = install_boot_service(workspace, ROOT)
            else:
                result = run_map_command(workspace, args.action, json.loads(args.payload), profile)
        except (ValueError, OSError, RuntimeError, ImportError, AttributeError, KeyError, subprocess.SubprocessError) as error:
            result = {"status": "blocked", "error": str(error)}
        print(json.dumps(result, ensure_ascii=False))
        return int(result["status"] == "blocked")
    if args.command == "map-backup":
        try:
            from lumina.t1_factory_map import backup_current_map

            result = {"status": "saved", **backup_current_map(workspace / "data" / "maps" / "factory")}
        except (ValueError, OSError, RuntimeError, ImportError, AttributeError) as error:
            result = {"status": "blocked", "error": str(error)}
        print(json.dumps(result, ensure_ascii=False))
        return int(result["status"] == "blocked")
    if args.command.startswith("capture-") or args.command == "cancel":
        try:
            path = session_path(workspace, args.session)
            if args.command == "capture-worker":
                capture(path, args.joint_only)
                return 0
            if args.command == "capture-start":
                site_map = json.loads(args.site_map) if args.site_map else None
                result = start_capture(workspace, args.session, Path(__file__).resolve(), joint_only=args.joint_only,
                                       site_map=site_map)
            elif args.command == "capture-mark":
                result = mark_capture(path)
            elif args.command == "capture-stop":
                def acknowledge(stopped_ns):
                    print(json.dumps({"event": "capture_stop_requested", "stopped_ns": stopped_ns}), flush=True)

                result = stop_capture(path, wait_for_video=not args.background,
                                      on_request=acknowledge if args.background else None)
            elif args.command == "capture-discard":
                result = discard_capture(path)
            elif args.command == "cancel":
                path.parent.mkdir(parents=True, exist_ok=True)
                from lumina.t1_dialogue_model import reply_transaction
                from lumina.t1_upper_peer import STARTED

                with reply_transaction(path):
                    cancellation_file(path).touch()
                terminal = recorded_terminal(path) if (path / STARTED).is_file() else None
                if (path / STARTED).is_file() and (terminal is None or not (
                        (terminal.get("upper_stop") or {}).get("stop_confirmed") is True
                        and (terminal.get("upper_release") or {}).get("released") is True)):
                    with (path / "upper-peer-stop.log").open("ab") as log:
                        subprocess.Popen([sys.executable, str(Path(__file__).resolve()), "--workdir",
                                          str(workspace), "upper-peer-stop", path.name],
                                         stdin=subprocess.DEVNULL, stdout=log, stderr=log, start_new_session=True)
                exited = detached_status(path)
                request_native_stop(path, exited)
                result = {"status": "cancel_requested"}
            else:
                if not path.is_dir():
                    raise ValueError("找不到这次示教会话")
                result = status(path)
        except (ValueError, OSError, RuntimeError) as error:
            result = {"status": "blocked", "error": str(error)}
        print(json.dumps(result, ensure_ascii=False))
        return int(result["status"] == "blocked")
    if args.command == "recall":
        try:
            version, draft = recall_memory(memory, args.cue)
            print(json.dumps({"version": version, "draft": draft}, ensure_ascii=False))
            return 0
        except (ValueError, OSError) as error:
            parser.exit(1, str(error) + "\n")

    if args.command in ('chat-observe', 'chat-move'):
        from lumina.t1_chat_control import run_chat_command
        try:
            params = ({'forward_m': args.forward_m, 'left_m': args.left_m, 'yaw_rad': args.yaw_rad}
                      if args.command == 'chat-move' else None)
            result = run_chat_command(workspace, args.run_id, args.intrinsics,
                source_id=getattr(args, 'observation', None), parameters=params, reason=getattr(args, 'reason', ''))
        except (ValueError, OSError) as error:
            result = {'status': 'blocked', 'error': str(error), 'motion_commands_sent': False}
        print(json.dumps(result, ensure_ascii=False))
        return int(result['status'] == 'blocked')

    # All model work is answered by the current Codex chat.
    dialogue = True
    credential_line = None
    model_id = "codex_dialogue"
    if args.command == "learn-session":
        recording = session_path(workspace, args.session)
        if not recording.is_dir():
            parser.exit(1, "找不到这次示教会话\n")
        run = recording if args.run_id is None else session_path(workspace, args.run_id)
        if args.run_id is not None and run == recording:
            parser.error("学习重试需要新的运行编号")
        if args.detach:
            result = launch_detached(run, None)
            print(json.dumps(result, ensure_ascii=False))
            return int(result["status"] == "blocked")
        if run != recording and not args.detached_worker:
            run.mkdir(parents=True, exist_ok=False)
    elif args.command == "relearn" or (args.command in ("learn", "decide") and args.run_id):
        run = session_path(workspace, args.run_id)
        if args.detach:
            result = launch_detached(run, None)
            print(json.dumps(result, ensure_ascii=False))
            return int(result["status"] == "blocked")
        if not args.detached_worker:
            run.mkdir(parents=True, exist_ok=False)
    elif args.command == "run" and args.run_id:
        run = session_path(workspace, args.run_id)
        if args.detach:
            result = launch_detached(run, credential_line)
            print(json.dumps(result, ensure_ascii=False))
            return int(result["status"] == "blocked")
        if not args.detached_worker:
            run.mkdir(parents=True, exist_ok=False)
    elif args.command == "run" and (args.detach or args.detached_worker):
        parser.error("板端后台运行需要指定 --run-id")
    else:
        from lumina.teaching_session import new_run

        run = new_run(workspace / "runs")
    if getattr(args, 'detached_worker', False):
        register_detached_worker(run, motion=args.command == "run" and args.execute)
    if getattr(args, 'detached_worker', False) and cancellation_file(run).exists():
        result = cancelled_before_launch(run)
        publish_result(run, result)
        print(json.dumps(result, ensure_ascii=False))
        return 0
    try:
        from lumina.t1_dialogue_model import DialogueModel
        model = DialogueModel(run, motion_relay=True) if getattr(args, 'motion_relay', False) else DialogueModel(run)
        if args.command == "run" and args.execute and args.upper_peer:
            from lumina.t1_upper_peer import UpperPeer

            model.upper_peer = UpperPeer(run, args.cue)
            model.upper_io = model.upper_peer.exchange
        if getattr(args, "ace_grounding", False):
            from lumina.grounding import GroundingAssistant
            model.grounder = GroundingAssistant(model, model)
        if args.command in ("learn", "learn-session"):
            from lumina.teaching_session import learn_evidence, learn_task

            if args.command == "learn":
                draft = learn_task(args.video, run, args.notes, "", model_id, model_call=model, cue=args.cue,
                                   require_program=True, experience_memory=memory.parent)
            else:
                from fcntl import LOCK_EX, LOCK_NB, flock
                from lumina.t1_teaching_evidence import extract_recording

                with learning_lock_path(recording).open("a") as lock:
                    flock(lock, LOCK_EX | LOCK_NB)
                    if (recording / "discard").exists() or not capture_ready_for_learning(status(recording)):
                        raise ValueError("示教尚未成功结束")
                    original_cue = recording / "teaching-cue.json"
                    if original_cue.is_file() and json.loads(original_cue.read_bytes())["cue"] != args.cue:
                        raise ValueError("这次示教已绑定召回词，重试时请使用原召回词")
                    if (run / "proposal.json").is_file():
                        draft = json.loads((run / "proposal.json").read_bytes())
                    else:
                        session = extract_recording(recording, args.notes, args.external,
                                                    output=run if run != recording else None)
                        draft = learn_evidence(session, run, "", model_id, model_call=model, require_heading=True,
                                               cue=args.cue, reusable_skills=reusable_action_blocks(memory, args.cue),
                                               require_program=True, experience_memory=memory.parent)
                    saved_cue = run / "teaching-cue.json"
                    if not saved_cue.exists():
                        write_json(saved_cue, {"cue": args.cue})
                    result = remember(memory, run, args.cue, draft, require_program=True, source_session=recording.name)
                    result['source_session_id'] = recording.name
                    write_json(run / 'learning-source.json', {'cue': args.cue, 'session_id': recording.name})
                    result["time_alignment"] = json.loads((run / "session.json").read_bytes())["telemetry"]["time_alignment"]
            if args.command == "learn":
                result = remember(memory, run, args.cue, draft, require_program=True)
        elif args.command == "relearn":
            from lumina.teaching_session import learn_evidence
            from fcntl import LOCK_EX, LOCK_NB, flock
            from lumina.t1_teaching_evidence import extract_recording

            with (run / ".learn.lock").open("a") as lock:
                flock(lock, LOCK_EX | LOCK_NB)
                source_file = run / "learning-source.json"
                if source_file.is_file():
                    source_ref = json.loads(source_file.read_bytes())
                    if (source_ref["cue"] != args.cue or
                            (args.source_session_id is not None and source_ref["session_id"] != args.source_session_id) or
                            source_ref.get("failure_feedback_run_id") != args.failure_run or
                            source_ref.get("discard_version") != args.discard_version or
                            source_ref.get("notes") != args.notes):
                        raise ValueError("本次重新学习已绑定另一组学习输入")
                elif args.source_session_id is not None:
                    source_ref = {"cue": args.cue, "session_id": args.source_session_id}
                else:
                    version, previous = recall_memory(memory, args.cue)
                    source_ref = {"cue": args.cue, "version": version,
                                  "session_id": previous.get("source_session_id", previous["session_id"])}
                source = session_path(workspace, source_ref["session_id"])
                if source == run or (source / "discard").exists() or not capture_ready_for_learning(status(source)):
                    raise ValueError("找不到已完成的原示教录制")
                cue_file = source / "teaching-cue.json"
                if not cue_file.is_file():
                    cue_file = source / "learning-source.json"
                if args.source_session_id is not None:
                    if (cue_file.is_file() and
                            normalize_cue(json.loads(cue_file.read_bytes())["cue"]) != normalize_cue(args.cue)):
                        raise ValueError("所选原示教与本次召回词不一致")
                failure_feedback = None
                if args.failure_run is not None:
                    from lumina.t1_failure_feedback import feedback_for_relearning

                    failure_feedback = feedback_for_relearning(failed_run, run, source,
                                                              source_ref.get('failure_feedback_run_id'))
                    source_ref['failure_feedback_run_id'] = args.failure_run
                if not source_file.is_file():
                    if args.discard_version is not None:
                        source_ref["discard_version"] = args.discard_version
                    if args.notes is not None:
                        source_ref["notes"] = args.notes
                    write_json(source_file, source_ref)
                reference = source
                if args.discard_version is not None:
                    retired_session_id = retire_memory(memory, args.cue, args.discard_version,
                                                        source_session_id=source.name)
                    reference = session_path(workspace, retired_session_id)
                else:
                    missing_proposal = not (source / "proposal.json").is_file()
                    if missing_proposal or (args.source_session_id is not None and not cue_file.is_file()):
                        _, learned = recall_memory(memory, args.cue, source_session_id=source.name)
                        if missing_proposal:
                            reference = session_path(workspace, learned["session_id"])
                if (run / "proposal.json").is_file():
                    draft = json.loads((run / "proposal.json").read_bytes())
                else:
                    original = json.loads((reference / "session.json").read_bytes())
                    notes = original.get("notes", "") if args.notes is None else args.notes
                    evidence = extract_recording(source, notes, output=run, supplemental_from=reference)
                    reference_goal = None
                    if args.discard_version is None:
                        original_plan = json.loads((reference / "proposal.json").read_bytes())
                        reference_goal = original_plan["task"]["goal"]
                    draft = learn_evidence(evidence, run, "", model_id, model_call=model, require_heading=True,
                                           reference_goal=reference_goal, cue=args.cue,
                                           reusable_skills=reusable_action_blocks(memory, args.cue), require_program=True,
                                           failure_feedback=failure_feedback, experience_memory=memory.parent)
                result = remember(memory, run, args.cue, draft, require_program=True, source_session=source.name)
                if args.discard_version is not None:
                    result["discarded_version"] = args.discard_version
                result["source_session_id"] = source.name
                result["time_alignment"] = json.loads((run / "session.json").read_bytes())["telemetry"]["time_alignment"]
        elif args.command == "decide":
            from lumina.board_agent import decide_step

            result = decide_step(args.package, args.observation, args.step, run, model,
                                 native_waypoints=args.native_waypoints)
        else:
            package, version = select_run_task(workspace, memory, args.cue, args.task_session,
                                               pinned=args.route_binding is not None)
            from lumina.t1_visual_runtime import execute_task
            from lumina.t1_step_improvement import (load_step_improvements, package_identity,
                                                   record_failure, verify_step_improvements)

            identity = package_identity(package)
            changes = (load_step_improvements(memory.parent, package, identity=identity,
                                              sources=args.improvement_sources) if args.execute else {})
            write_json(run / "task-source.json", {**identity, "run_cue": args.cue,
                                                  "requested_session_id": args.task_session,
                                                  "step_improvements": changes, "release": str(ROOT)})
            print(json.dumps({"event": "task_selected", "session_id": package.parent.name,
                              "version": version, "requested_session_id": args.task_session,
                              "run_cue": args.cue}, ensure_ascii=False), flush=True)
            if args.listen:
                from lumina.t1_teaching_voice import wait_for_cue

                print(json.dumps({"event": "voice_armed", "cue": args.cue, "version": version}, ensure_ascii=False), flush=True)
                heard = wait_for_cue(args.cue, cancellation_file(run).exists)
                write_json(run / "voice.json", heard)
                print(json.dumps({"event": "voice_recalled", **heard}, ensure_ascii=False), flush=True)
            if args.execute:
                from fcntl import LOCK_EX, LOCK_NB, flock

                with (workspace / "runs" / ".motion.lock").open("a") as lock:
                    flock(lock, LOCK_EX | LOCK_NB)
                    result = execute_task(package, args.intrinsics, run, model, True, args.max_decisions,
                                          native_waypoints=args.native_waypoints,
                                          goal_check_enabled=runtime.get('goal_check_enabled', True),
                                          route_binding=args.route_binding,
                                          step_improvements=changes,
                                          resume_from=session_path(workspace, args.resume_run) if args.resume_run else None)
                    try:
                        if changes:
                            result['step_improvements'] = changes
                            checks = verify_step_improvements(memory.parent, package, run, result, identity=identity)
                            summaries = [{k: v for k, v in row.items() if k != 'step_receipt'} for row in checks]
                            result['step_improvement_checks'] = summaries
                            result['verified_step_improvements'] = [row for row in summaries if row['status'] == 'verified']
                        if result['status'] in ('failed', 'blocked'):
                            change = record_failure(memory.parent, package, run, result=result, identity=identity)
                            if change:
                                result['step_improvement'] = change
                    except (OSError, ValueError, KeyError, BadZipFile, sqlite3.Error) as error:
                        result.setdefault('evidence_errors', {})['step_improvement'] = str(error)
            else:
                result = execute_task(package, args.intrinsics, run, model, False, args.max_decisions,
                                      native_waypoints=args.native_waypoints,
                                      goal_check_enabled=runtime.get('goal_check_enabled', True),
                                      route_binding=args.route_binding)
    except InterruptedError:
        result = {"status": "cancelled"}
    except sqlite3.Error as error:
        result = {"status": "blocked", "error": f"任务记忆读写失败：{error}",
                  "proposal_preserved": (run / "proposal.json").is_file()}
    except (ValueError, KeyError, TypeError, OSError, RuntimeError, BadZipFile) as error:
        result = {"status": "blocked", "error": str(error)}
    if args.command == 'relearn' and args.failure_run is not None:
        result['failure_feedback_run_id'] = args.failure_run
    publish_result(run, result)
    print(json.dumps(result, ensure_ascii=False))
    return 1 if result["status"] in ("blocked", "failed") else 0


if __name__ == "__main__":
    sys.stdout.reconfigure(encoding="utf-8")
    raise SystemExit(main())
