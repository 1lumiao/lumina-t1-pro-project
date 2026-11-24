"""Run one-shot teaching and visual task execution on the T1 Pro brain board."""
import argparse
import json
import os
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
from lumina.t1_teaching_capture import (cancellation_file, capture, capture_ready_for_learning, discard_capture,
                                        learning_lock_path, mark_capture, mark_node, session_path,
                                        start_capture, status, stop_capture)


def remember(memory, run, cue, draft):
    def prepare(version):
        temporary = run / ".task-pending.zip"
        temporary.unlink(missing_ok=True)
        export_memory(temporary, run, cue, version, draft)
        temporary.replace(run / "task.zip")

    version = save_memory(memory, cue, draft, prepare=prepare)
    result = {"status": "learned", "version": version, "task": draft["task"], "package": "task.zip"}
    session = json.loads((run / 'session.json').read_bytes())
    result['navigation_mode'] = session.get('navigation_mode', 'scene')
    if session.get('teaching_map'):
        result['teaching_map'] = session['teaching_map']
    return result


def select_run_task(workspace, memory, cue, task_session):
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
    try:
        latest_version, latest = recall_memory(memory, task["cue"])
    except ValueError:
        latest = None
    if latest is not None and latest_version > task["version"]:
        source = task.get("source_session_id", task["session_id"])
        latest_source = latest.get("source_session_id", latest["session_id"])
        if latest_source == source:
            package = session_path(workspace, latest["session_id"]) / "task.zip"
            with ZipFile(package) as archive:
                selected = json.loads(_read_member(archive, "task.json", 2 * 1024 * 1024))
            if selected["version"] != latest_version or selected["session_id"] != latest["session_id"]:
                raise ValueError("最新任务记忆与任务包版本不一致")
            return package, latest_version
    if memory_is_retired(memory, task["cue"], task_session):
        raise ValueError("所选任务版本已清除，请等待重新学习完成")
    return package, task["version"]


def publish_result(run, result):
    result["run"] = str(run)
    temporary = run / ".result.tmp"
    write_json(temporary, result)
    temporary.replace(run / "result.json")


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
    result = run / "result.json"
    if result.is_file():
        return json.loads(result.read_bytes())
    launch = run / "launch.json"
    if not launch.is_file():
        return {"status": "starting" if run.is_dir() else "not_found"}
    progress = run / "navigation-progress.json"
    navigation = json.loads(progress.read_bytes()) if progress.is_file() else {}
    pid = json.loads(launch.read_bytes())["pid"]
    if sys.platform.startswith("linux"):
        try:
            command = Path(f"/proc/{pid}/cmdline").read_bytes().split(b"\0")
        except FileNotFoundError:
            command = []
        if b"--detached-worker" not in command or run.name.encode("ascii") not in command:
            if result.is_file():
                return json.loads(result.read_bytes())
            return {**navigation, "status": "blocked", "error": "板端进程已退出，未写出终态", "run": str(run)}
    return {**navigation, "status": "running"}


def launch_detached(run, key, *, allow_existing=False):
    try:
        run.mkdir(parents=True, exist_ok=False)
    except FileExistsError:
        if not allow_existing:
            return {"status": "attached", "run": str(run)}
    claim = run / ".launch-claimed"
    try:
        claim.mkdir()
    except FileExistsError:
        return {"status": "attached", "run": str(run)}
    command = [sys.executable, str(Path(__file__).resolve()),
               *(arg for arg in sys.argv[1:] if arg != "--detach"), "--detached-worker"]
    child = None
    try:
        with (run / "run-events.jsonl").open("xb") as events, (run / "run-stderr.log").open("xb") as errors:
            child = subprocess.Popen(command, stdin=subprocess.DEVNULL if key is None else subprocess.PIPE,
                                     stdout=events, stderr=errors, start_new_session=True)
            pending = run / ".launch.tmp"
            write_json(pending, {"pid": child.pid})
            pending.replace(run / "launch.json")
            if key is not None:
                with child.stdin as pipe:
                    pipe.write((key + "\n").encode("utf-8"))
    except OSError as error:
        if child is None:
            publish_result(run, {"status": "blocked", "error": str(error)})
        return {"status": "blocked", "error": str(error), "run": str(run)}
    return {"status": "launched", "run": str(run)}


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
    commands.add_parser("clock")
    camera_ready = commands.add_parser("camera-ready")
    camera_ready.add_argument("--output", type=Path)
    camera_ready.add_argument("--boot", action="store_true", help=argparse.SUPPRESS)
    run_status = commands.add_parser("run-status")
    run_status.add_argument("session")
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
    running.add_argument('--ace-grounding', action='store_true')
    running.add_argument("--intrinsics", type=Path, required=True)
    running.add_argument("--execute", action="store_true", help="Explicitly enable factory movement and speech")
    running.add_argument("--native-waypoints", action="store_true")
    running.add_argument("--max-decisions", type=int)
    running.add_argument("--dialogue-model", action="store_true", help="Use the active Codex chat for runtime decisions")
    running.add_argument("--motion-relay", action="store_true", help=argparse.SUPPRESS)
    running.add_argument("--upper-peer", action="store_true", help=argparse.SUPPRESS)
    running.add_argument("--run-id")
    running.add_argument("--listen", action="store_true")
    running.add_argument("--detach", action="store_true")
    running.add_argument("--detached-worker", action="store_true", help=argparse.SUPPRESS)
    args = parser.parse_args()
    if args.command == "relearn" and args.discard_version is not None:
        if args.discard_version < 1 or args.source_session_id is None:
            parser.error("清除旧版并重学需要正整数版本号和明确的原示教会话")

    workspace = args.workdir.resolve()
    memory = workspace / "data" / "teaching" / "memory.sqlite3"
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

            run = session_path(workspace, args.run_id)
            with (run / ".upper-peer-stop.lock").open("a") as lock:
                try:
                    flock(lock, LOCK_EX | LOCK_NB)
                except BlockingIOError:
                    return 0
                result = UpperPeer(run, "").exchange("stop")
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
        print(json.dumps(detached_status(session_path(workspace, args.session)), ensure_ascii=False))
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
                cancellation_file(path).touch()
                from lumina.t1_upper_peer import STARTED

                if (path / STARTED).is_file() and not (path / "result.json").is_file():
                    with (path / "upper-peer-stop.log").open("ab") as log:
                        subprocess.Popen([sys.executable, str(Path(__file__).resolve()), "--workdir",
                                          str(workspace), "upper-peer-stop", path.name],
                                         stdin=subprocess.DEVNULL, stdout=log, stderr=log, start_new_session=True)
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
            result = launch_detached(run, None, allow_existing=run == recording)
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
                                   reusable_skills=reusable_action_blocks(memory, args.cue))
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
                                               cue=args.cue, reusable_skills=reusable_action_blocks(memory, args.cue))
                    saved_cue = run / "teaching-cue.json"
                    if not saved_cue.exists():
                        write_json(saved_cue, {"cue": args.cue})
                    result = remember(memory, run, args.cue, draft)
                    result['source_session_id'] = recording.name
                    write_json(run / 'learning-source.json', {'cue': args.cue, 'session_id': recording.name})
                    result["time_alignment"] = json.loads((run / "session.json").read_bytes())["telemetry"]["time_alignment"]
            if args.command == "learn":
                result = remember(memory, run, args.cue, draft)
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
                                           reusable_skills=reusable_action_blocks(memory, args.cue))
                result = remember(memory, run, args.cue, draft)
                if args.discard_version is not None:
                    result["discarded_version"] = args.discard_version
                result["source_session_id"] = source.name
                result["time_alignment"] = json.loads((run / "session.json").read_bytes())["telemetry"]["time_alignment"]
        elif args.command == "decide":
            from lumina.board_agent import decide_step

            result = decide_step(args.package, args.observation, args.step, run, model,
                                 native_waypoints=args.native_waypoints)
        else:
            from lumina.t1_visual_runtime import execute_task

            package, version = select_run_task(workspace, memory, args.cue, args.task_session)
            write_json(run / "task-source.json", {"session_id": package.parent.name, "version": version,
                                                   "run_cue": args.cue, "requested_session_id": args.task_session,
                                                   "release": str(ROOT)})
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
                                          goal_check_enabled=runtime.get('goal_check_enabled', True))
            else:
                result = execute_task(package, args.intrinsics, run, model, False, args.max_decisions,
                                      native_waypoints=args.native_waypoints,
                                      goal_check_enabled=runtime.get('goal_check_enabled', True))
    except InterruptedError:
        result = {"status": "cancelled"}
    except (ValueError, KeyError, TypeError, OSError, RuntimeError, BadZipFile) as error:
        result = {"status": "blocked", "error": str(error)}
    publish_result(run, result)
    print(json.dumps(result, ensure_ascii=False))
    return 1 if result["status"] in ("blocked", "failed") else 0


if __name__ == "__main__":
    sys.stdout.reconfigure(encoding="utf-8")
    raise SystemExit(main())
