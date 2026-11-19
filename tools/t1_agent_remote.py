"""Deploy the T1 board agent and run it over the pinned Windows SSH route."""
import argparse
from copy import deepcopy
import hashlib
import io
import json
import os
import posixpath
import re
import shlex
import stat
import sys
import time
from contextlib import ExitStack
from datetime import datetime
from pathlib import Path
from types import SimpleNamespace
from uuid import uuid4
from urllib.parse import urlsplit

from paramiko import SFTPClient, SSHException

from ssh_readonly import DEFAULT_STORE, ROOT, connect_target, save
from ssh_rgbd_capture import FACTORY_DDS, verified_inventory_target
from lumina.platform.credentials import decrypt_secure_string
from lumina.platform.ssh_delivery import SETUP_FILES, execute_capture


INVENTORY = "20261106_p1_firstlink_004"
def source_files():
    # Read on each deployment, including in a workbench opened before new modules
    # were added. A module-level cached list can publish incomplete releases.
    files = json.loads((ROOT / "configs/t1_agent_files.json").read_text(encoding="utf-8"))
    if not isinstance(files, list) or not files or any(not isinstance(name, str) for name in files):
        raise ValueError("板端发布清单无效")
    if len(set(files)) != len(files):
        raise ValueError("板端发布清单含重复文件")
    for name in files:
        path = ROOT / name
        if (not path.resolve().is_relative_to(ROOT.resolve()) or ".private" in path.parts
                or path.suffix not in (".py", ".json", ".yaml")):
            raise ValueError("板端发布清单包含非源码路径")
    return files


FILES = source_files()  # Compatibility for callers inspecting the current bundle.


def directory(sftp, path):
    try:
        attrs = sftp.lstat(path)
    except FileNotFoundError:
        sftp.mkdir(path, mode=0o700)
    else:
        if not stat.S_ISDIR(attrs.st_mode):
            raise ValueError(f"板端路径不是常规目录：{path}")


def remote_path(*parts):
    return posixpath.join(*parts)


def ensure_tree(sftp, base, relative):
    for component in relative.split("/")[:-1]:
        base = remote_path(base, component)
        directory(sftp, base)
    return remote_path(base, relative.rsplit("/", 1)[-1])


def verify_release(client, release, manifest):
    # Hash installed files on the board. A reconnect normally needs one SSH
    # command instead of streaming the whole release back through the gateway.
    script = '''
import hashlib, json, pathlib, stat, sys
root = pathlib.Path(sys.argv[1])
entries = json.load(sys.stdin)
try:
    if not stat.S_ISDIR(root.parent.lstat().st_mode) or not stat.S_ISDIR(root.lstat().st_mode):
        sys.exit(1)
    for name, (digest, size) in entries.items():
        path = root / name
        if any(not stat.S_ISDIR(parent.lstat().st_mode)
               for parent in path.parents if parent != root and root in parent.parents):
            sys.exit(1)
        attrs = path.lstat()
        if not stat.S_ISREG(attrs.st_mode) or attrs.st_size != size:
            sys.exit(1)
        with path.open('rb') as source:
            if hashlib.sha256(source.read(size + 1)).hexdigest() != digest:
                sys.exit(1)
except OSError:
    sys.exit(1)
print('verified')
'''
    command = shlex.join(["python3", "-c", script, release])
    response = execute_capture(client, command, timeout=15, input_text=json.dumps(manifest))
    if response["exit_code"] < 0:
        raise SSHException("板端发布校验通道已断开")
    return response["exit_code"] == 0 and response["stdout"].strip() == "verified"


def deploy(sftp, base, *, client=None):
    entries = {name: (ROOT / name).read_bytes() for name in source_files()}
    manifest = {name: hashlib.sha256(body).hexdigest() for name, body in entries.items()}
    release_id = hashlib.sha256(json.dumps(manifest, sort_keys=True).encode()).hexdigest()[:16]
    releases = remote_path(base, "releases")
    release = remote_path(releases, release_id)
    if client is not None:
        sized_manifest = {name: (digest, len(entries[name])) for name, digest in manifest.items()}
        if verify_release(client, release, sized_manifest):
            return release, manifest
    directory(sftp, releases)
    directory(sftp, release)
    for name, body in entries.items():
        target = ensure_tree(sftp, release, name)
        install_release_file(sftp, target, body)
    return release, manifest


def install_release_file(sftp, target, body):
    # An interrupted direct upload can leave a byte-identical prefix behind.
    # Publish via a verified temporary file so future retries never see one.
    try:
        attrs = sftp.lstat(target)
    except FileNotFoundError:
        before = None
    else:
        if not stat.S_ISREG(attrs.st_mode):
            raise ValueError("板端发布目录含非普通文件")
        with sftp.open(target, "rb") as existing:
            before = existing.read(len(body) + 1)
        if before == body:
            return
        if not body.startswith(before):
            raise ValueError(f"板端发布文件内容不一致：{target}")

    temporary = f"{target}.{uuid4().hex}.partial"
    try:
        sftp.putfo(io.BytesIO(body), temporary, file_size=len(body), confirm=True)
        with sftp.open(temporary, "rb") as staged:
            if staged.read(len(body) + 1) != body:
                raise ValueError(f"板端暂存文件校验失败：{target}")
        if before is None:
            sftp.rename(temporary, target)
        else:
            sftp.posix_rename(temporary, target)
    finally:
        try:
            sftp.remove(temporary)
        except FileNotFoundError:
            pass
        except (OSError, SSHException):
            # The randomized staging path is not used by the release.
            pass
    with sftp.open(target, "rb") as installed:
        if installed.read(len(body) + 1) != body:
            raise ValueError(f"板端发布文件读回校验失败：{target}")


def secret(provider=None):
    config = ROOT / 'configs/t1_model_runtime.json'
    settings = json.loads(config.read_bytes()) if config.is_file() else {}
    provider = provider or settings.get('provider', 'deepseek')
    env_name, filename = {'deepseek': ('DEEPSEEK_API_KEY', 'deepseek-key.dpapi'),
                          'openai': ('LUMINA_OPENAI_API_KEY', 'ifeasyai-key.dpapi')}[provider]
    if provider == 'openai' and urlsplit(settings.get('base_url', '')).hostname == 'api.openai.com':
        env_name, filename = 'LUMINA_OPENAI_OFFICIAL_API_KEY', 'openai-official-key.dpapi'
    value = os.getenv(env_name, "").strip()
    path = ROOT / ".private" / filename
    if not value and path.is_file():
        value = decrypt_secure_string(path.read_text(encoding="utf-8-sig").strip())
    if not value or "\n" in value or "\r" in value:
        raise ValueError(f"缺少可用的 {provider} 私有凭据")
    return value + "\n"


def runtime_secret():
    """Pass provider-specific secrets through SSH stdin, not argv or source files."""
    settings = json.loads((ROOT / 'configs/t1_model_runtime.json').read_bytes())
    provider = settings.get('provider', 'deepseek')
    primary = secret(provider).strip()
    if not settings['ace_grounding_enabled']:
        return json.dumps({provider: primary}) + '\n', False
    value = os.getenv('LUMINA_ACE_API_KEY', '').strip()
    path = ROOT / '.private/ace-key.dpapi'
    if not value and path.is_file():
        value = decrypt_secure_string(path.read_text(encoding='utf-8-sig').strip())
    if not value or '\n' in value or '\r' in value:
        raise ValueError('ACE 定位已启用，但缺少 ACE 私有凭据；可在 t1_model_runtime.json 关闭定位辅助')
    return json.dumps({provider: primary, 'ace': value}) + '\n', True


def fetch_result(sftp, base, run):
    name = posixpath.basename(run)
    if run != remote_path(base, "runs", name) or not re.fullmatch(r"[0-9]{8}_[0-9]{6}_teaching_[0-9a-f]{8}", name):
        raise ValueError("板端返回了未知的运行目录")
    if not stat.S_ISDIR(sftp.lstat(run).st_mode):
        raise ValueError("板端运行目录无效")
    local = ROOT / "runs" / ("board_" + name)
    local.mkdir(exist_ok=True)

    def retrieve(remote, destination, limit):
        try:
            attrs = sftp.lstat(remote)
        except FileNotFoundError:
            return
        if not stat.S_ISREG(attrs.st_mode) or attrs.st_size > limit:
            raise ValueError(f"板端回收文件类型或大小异常：{remote}")
        temporary = destination.with_name(destination.name + "." + uuid4().hex + ".partial")
        try:
            sftp.get(remote, str(temporary))
            temporary.replace(destination)
        finally:
            temporary.unlink(missing_ok=True)

    for file in ("result.json", "proposal.json", "task.zip", "session.json", "evidence.png", "evidence-depth.png",
                 "evidence-external.png", "voice.json", "capture-status.json", "joint-sync.json",
                 "factory-interfaces.json", "run-events.jsonl", "run-stderr.log", "learning-source.json", "task-source.json", "model.json",
                 "learning.deepseek-request.json", "learning.deepseek-reply.txt", "turn-conflict.json",
                 'learning.openai-request.json', 'learning.openai-reply.txt', 'learning.openai-response.json',
                 'learning.openai-normalized.json', 'stage-assessment-mode.json', 'grounding-keywords.json',
                 "navigation-history.json", "camera-health.json", 'stage-history.json', 'teaching-nodes.jsonl',
                 'execution-evidence.json', 'working-memory.json', 'scene-memory.json', 'navigation-mode.json', 'upper-control.json',
                 'teaching-replay.json', 'video-encode.log', 'recording-color.json',
                 'teaching-map.json', 'teaching-map.png', 'teaching-map-metadata.json', 'mapping-trajectory.json',
                 'mapped-route.json', 'demonstration-odom.json', 'demonstration-map-poses.json', 'teaching-site-map.json',
                 'map-localization.json', 'map-route-progress.json'):
        retrieve(remote_path(run, file), local / file, 64 * 1024 * 1024)
    video_path = remote_path(run, 'teaching-replay.mp4')
    try:
        attrs = sftp.lstat(video_path)
    except FileNotFoundError:
        pass
    else:
        if not stat.S_ISREG(attrs.st_mode):
            raise ValueError('板端视频不是普通文件')
        target = local / 'teaching-replay.mp4'
        partial = local / 'teaching-replay.download.partial'
        stamp = local / 'teaching-replay.download.json'
        identity = {'size': attrs.st_size, 'mtime': attrs.st_mtime}
        if not target.is_file() or target.stat().st_size != attrs.st_size:
            if not stamp.is_file() or json.loads(stamp.read_bytes()) != identity or (partial.exists() and partial.stat().st_size > attrs.st_size):
                partial.write_bytes(b'')
                save(stamp, identity)
            offset = partial.stat().st_size if partial.exists() else 0
            with sftp.open(video_path, 'rb') as source, partial.open('ab') as output:
                source.seek(offset)
                while offset < attrs.st_size:
                    block = source.read(min(1024 * 1024, attrs.st_size - offset))
                    if not block:
                        raise RuntimeError('视频回收未完成，已保留续传位置')
                    output.write(block)
                    offset += len(block)
            partial.replace(target)
            stamp.unlink(missing_ok=True)
    for entry in sftp.listdir_attr(run):
        if re.fullmatch(r"decision-[0-9]{3,}", entry.filename) and stat.S_ISDIR(entry.st_mode):
            destination = local / entry.filename
            destination.mkdir(exist_ok=True)
            for file in ("decision.json", "motion-feedback.json", "decision-model.json", "current-rgb.png", "current-depth.png",
                         "depth-metrics.json", "current-local-grid.png", "local-grid-metrics.json",
                         "navigation-options.json", "navigation-recovery.json", "current-navigation-options.png",
                         "local-navigation-input.npz", 'stage-check.json', 'stage-check-model.json',
                         'visual-route-match.json', 'stage-check.deepseek-request.json', 'stage-check.deepseek-reply.txt',
                         'route-belief.json', 'working-memory.json', 'scene-memory-input.json', 'navigation-binding.json', 'goal-check-model.json',
                         'goal-check.deepseek-request.json', 'goal-check.deepseek-reply.txt',
                         'reference-color.json', 'grounding.json', 'grounding-depth.json',
                         'grounding-visibility.deepseek-request.json', 'grounding-visibility.deepseek-reply.txt',
                         'grounding-visibility.deepseek-response.json', 'grounding-boxes.ace-request.json',
                         'grounding-boxes.ace-reply.txt', 'grounding-boxes.ace-response.json',
                         'decision.deepseek-request.json', 'decision.deepseek-reply.txt', 'decision.deepseek-response.json',
                         *(f'{stage}.openai-{kind}' for stage in ('decision', 'stage-check', 'goal-check', 'grounding-visibility')
                           for kind in ('request.json', 'response.json', 'reply.txt', 'normalized.json'))):
                retrieve(remote_path(run, entry.filename, file), destination / file, 4 * 1024 * 1024)
            for frame in sftp.listdir_attr(remote_path(run, entry.filename)):
                if (re.fullmatch(r'history-(anchor|last-visible|previous)-[0-9]+\.png', frame.filename)
                        and stat.S_ISREG(frame.st_mode)):
                    retrieve(remote_path(run, entry.filename, frame.filename), destination / frame.filename, 4 * 1024 * 1024)
    return local


def new_session_id():
    return f"{datetime.now():%Y%m%d_%H%M%S}_teaching_{uuid4().hex[:8]}"


class Board:
    def __init__(self, client, sftp, base, release):
        self.client, self.sftp, self.base, self.release = client, sftp, base, release

    def command(self, arguments, *, key_stdin=False):
        command = ["python3", remote_path(self.release, "tools/t1_agent.py"), "--workdir", self.base]
        if key_stdin:
            command.append("--key-stdin")
        command += arguments
        setup = "\n".join("source " + shlex.quote(path) + " >/dev/null" for path in SETUP_FILES)
        shell = ("set -e\numask 077\n" + setup + "\nexport ROS_LOCALHOST_ONLY=0 FASTRTPS_DEFAULT_PROFILES_FILE="
                 + shlex.quote(FACTORY_DDS) + "\nexec " + shlex.join(command))
        return "bash --noprofile --norc -c " + shlex.quote(shell)

    def run(self, arguments, *, key=None, timeout=40, on_event=None, checked=True):
        pending = bytearray()

        def stream(chunk):
            pending.extend(chunk)
            while b"\n" in pending:
                line, _, rest = pending.partition(b"\n")
                pending[:] = rest
                try:
                    event = json.loads(line)
                except ValueError:
                    continue
                if isinstance(event, dict) and "event" in event:
                    on_event(event)

        response = execute_capture(self.client, self.command(arguments, key_stdin=bool(key)),
                                   timeout=timeout, input_text=key, stdout_chunk=stream if on_event else None)
        try:
            result = json.loads(response["stdout"].strip().splitlines()[-1])
        except (ValueError, IndexError) as error:
            raise RuntimeError(response["stderr"].strip()[-1200:] or "板端未返回结构化结果") from error
        if checked and response["exit_code"]:
            raise RuntimeError(result.get("error", "板端操作失败"))
        return result

    def upload_video(self, path):
        path = Path(path).resolve(strict=True)
        if not path.is_file():
            raise ValueError("请选择一个第三人录像文件")
        incoming = remote_path(self.base, "incoming")
        directory(self.sftp, incoming)
        target = remote_path(incoming, uuid4().hex + ".video")
        self.sftp.put(str(path), target, confirm=True)
        return target


class TeachingConnection(ExitStack):
    def __init__(self, publish=True):
        super().__init__()
        self.publish = publish

    def __enter__(self):
        previous, target = verified_inventory_target(INVENTORY, "brain")
        connection = SimpleNamespace(credentials=DEFAULT_STORE, board="brain",
                                     via_motion_control=previous["via_motion_control"], compress=True)
        try:
            client, self.gateway = connect_target(connection, target)
            if self.gateway:
                self.callback(self.gateway.close)
            self.callback(client.close)
            self.brain = self.attach(client)
            return self
        except BaseException:
            self.close()
            raise

    def attach(self, client):
        transport = client.get_transport()
        try:
            channel = self.enter_context(transport.open_session(timeout=10))
            channel.settimeout(10)
            channel.invoke_subsystem("sftp")
            sftp = self.enter_context(SFTPClient(channel))
        except (SSHException, OSError, EOFError) as error:
            detail = str(error).strip() or ("SSH 通道已断开" if isinstance(error, EOFError) else type(error).__name__)
            raise SSHException(f"板端文件通道未就绪（{detail}）") from error
        channel.settimeout(40)
        base = remote_path(sftp.normalize("."), ".lumina-agent")
        directory(sftp, base)
        release = deploy(sftp, base, client=client)[0] if self.publish else None
        return Board(client, sftp, base, release)

    def motion_board(self):
        if self.gateway:
            return self.attach(self.gateway)
        from lumina.platform.ssh_delivery import target_info

        target = target_info(DEFAULT_STORE, "motion_control")
        connection = SimpleNamespace(credentials=DEFAULT_STORE, board="motion_control", via_motion_control=False)
        client, _ = connect_target(connection, target)
        self.callback(client.close)
        return self.attach(client)


def measure_clock_pair(brain, motion):
    def measure(board):
        # Open and warm the channel outside the measured round trips. The
        # The Windows performance counter is only a common reference between
        # boards. Older Python versions have a coarser monotonic timer.
        probe = ("import sys,time\nprint('ready',flush=True)\n"
                 "for line in sys.stdin:\n print(time.time_ns(),flush=True)\n")
        stdin, stdout, _ = board.client.exec_command(
            "python3 -u -c " + shlex.quote(probe), get_pty=False, timeout=5)
        try:
            if stdout.readline().strip() not in ("ready", b"ready"):
                raise RuntimeError("板端对时探测进程未就绪")
            samples = []
            for _ in range(7):
                before = time.perf_counter_ns()
                stdin.write("t\n")
                stdin.flush()
                reply = stdout.readline()
                after = time.perf_counter_ns()
                if not reply.strip().isdigit():
                    raise RuntimeError("板端对时探测未返回时钟读数")
                if after <= before:
                    continue
                remote_ns = int(reply)
                samples.append(((after - before + 1) // 2, remote_ns - (before + after) // 2))
            if not samples:
                raise RuntimeError("本机计时器无法分辨板端探测往返时间")
            return min(samples)
        finally:
            stdout.channel.close()

    brain_error, brain_offset = measure(brain)
    motion_error, motion_offset = measure(motion)
    return {"mc_minus_brain_ns": motion_offset - brain_offset, "uncertainty_ns": brain_error + motion_error,
            "method": "persistent_ssh_perf_counter_rtt", "brain_uncertainty_ns": brain_error,
            "mc_uncertainty_ns": motion_error}


ACTIVE = ROOT / "data" / "teaching" / "active-board.json"
ACTIVE_RUN = ROOT / "data" / "teaching" / "active-run.json"


class RunNotLaunched(ValueError):
    pass


def start_teaching(session_id, *, site_map=None):
    ACTIVE.parent.mkdir(parents=True, exist_ok=True)
    if ACTIVE.exists():
        receipt = json.loads(ACTIVE.read_bytes())
        if receipt["session"] != session_id:
            raise ValueError("已有示教记录待结束")
        if site_map is not None and receipt.get("site_map") != site_map:
            raise ValueError("本次示教已经固定地图版本")
    else:
        receipt = {"session": session_id, "joint_sidecar": False}
        if site_map:
            receipt["site_map"] = site_map
        save(ACTIVE, receipt)
    with TeachingConnection() as connection:
        brain = connection.brain
        command = ["capture-start", session_id]
        if receipt.get("site_map"):
            command += ["--site-map", json.dumps(receipt["site_map"], ensure_ascii=False)]
        result = brain.run(command, timeout=270)
        if result["status"] != "recording":
            raise ValueError("这次示教已结束，可以直接学习")
        if receipt["joint_sidecar"] or not result["counts"]["joint"]:
            motion = connection.motion_board()
            if not receipt.get("start_sync"):
                receipt.update(joint_sidecar=True, start_sync=measure_clock_pair(brain, motion))
                save(ACTIVE, receipt)
            joint = motion.run(["capture-start", session_id, "--joint-only"])
            if joint["status"] != "recording":
                raise RuntimeError("运控板关节采集已结束，请结束当前会话")
            result["counts"]["joint"] = joint["counts"]["joint"]
            result["joint_source"] = joint["sources"]["joint"]
        else:
            result["joint_source"] = result["sources"]["joint"]
        result['navigation_mode'] = 'mapped' if receipt.get("site_map") else 'scene'
        result['site_map'] = receipt.get("site_map")
        brain.run(["capture-mark", session_id])
    return result


def _transfer_joints(brain, motion, session, sync):
    name = "timeline.jsonl"
    source = remote_path(motion.base, "runs", session, name)
    destination = remote_path(brain.base, "runs", session)
    attrs = motion.sftp.lstat(source)
    limit = 64 * 1024 * 1024
    if not stat.S_ISREG(attrs.st_mode) or not 0 < attrs.st_size <= limit:
        raise RuntimeError("关节采集记录类型或大小异常")
    with motion.sftp.open(source, "rb") as stream:
        data = stream.read(limit + 1)
    if len(data) != attrs.st_size:
        raise RuntimeError("关节记录未稳定，请重试")
    for filename, content in (("joint-sidecar.jsonl", data),
                              ("joint-sync.json", json.dumps(sync).encode("utf-8"))):
        path = remote_path(destination, filename)
        temporary = path + "." + uuid4().hex + ".partial"
        with brain.sftp.open(temporary, "wxb") as stream:
            stream.write(content)
        brain.sftp.posix_rename(temporary, path)


def _transfer_teaching_layout(brain, session, binding):
    from lumina.t1_map_extension import render_saved_layout
    from lumina.t1_map_workspace import MapWorkspace, digest, encode, site_map_identity

    db = MapWorkspace(ROOT / "data/maps/workbench/maps.sqlite3")
    row = db.read(binding["version"])
    identity = site_map_identity(row)
    if any(binding[key] != value for key, value in identity.items()):
        raise ValueError("结束示教时的地图版本与开始录制时不一致")
    folder = remote_path(brain.base, "runs", session)
    marker = remote_path(folder, "teaching-map-metadata.json")
    try:
        brain.sftp.lstat(marker)
    except FileNotFoundError:
        pass
    else:
        return
    cells = db.read_layout(row["artifact"])
    geometry, image = render_saved_layout(row, cells)
    evidence = {**identity, "layout_geometry": vars(geometry), "layout_sha256": digest(image),
                "observed_cells": len(cells), "landmarks": row["visual"]["landmarks"],
                "connections": row["visual"]["connections"]}
    for name, content in (("teaching-map.png", image), ("teaching-map-metadata.json", encode(evidence).encode("utf-8"))):
        path = remote_path(folder, name)
        temporary = path + "." + uuid4().hex + ".partial"
        with brain.sftp.open(temporary, "wxb") as stream:
            stream.write(content)
        brain.sftp.posix_rename(temporary, path)


def finish_teaching(cue, notes, external):
    if not cue.strip():
        raise ValueError("先填本任务的召回词")
    receipt = json.loads(ACTIVE.read_bytes())
    session = receipt["session"]
    with TeachingConnection() as connection:
        brain = connection.brain
        capture = brain.run(["capture-stop", session], timeout=210, checked=False)
        if receipt["joint_sidecar"]:
            motion = connection.motion_board()
            joint = motion.run(["capture-stop", session])
            if joint["status"] != "captured":
                raise RuntimeError("运控板未保存完整关节记录")
            if not receipt.get("end_sync"):
                receipt["end_sync"] = measure_clock_pair(brain, motion)
                save(ACTIVE, receipt)
            _transfer_joints(brain, motion, session, {"start": receipt["start_sync"], "end": receipt["end_sync"]})
        if capture["status"] != "captured":
            raise RuntimeError(capture.get("error", "大脑板未保存完整录制"))
        if receipt.get("site_map"):
            _transfer_teaching_layout(brain, session, receipt["site_map"])
        external_path = brain.upload_video(external) if external else None
    from t1_dialogue_relay import relay_request
    folder = ROOT / "runs" / f"dialogue_{session}"
    folder.mkdir(exist_ok=True)
    launch = {"run_id": session, "operation": "learn-session", "cue": cue, "notes": notes,
              "external": external_path}
    result = relay_request(folder, session, {"action": "start", "launch": launch},
                           ROOT / "tools/t1_dialogue_remote.py")
    if result["status"] in ("launched", "attached"):
        save(ACTIVE.with_name("pending-codex.json"), {"run_id": session, "operation": "learning", "cue": cue})
        ACTIVE.unlink(missing_ok=True)
        result.update(status="awaiting_codex", run_id=session, windows_run=str(folder))
    return result


def mark_teaching_node(kind='auto', label=''):
    session = json.loads(ACTIVE.read_bytes())['session']
    with TeachingConnection() as connection:
        return connection.brain.run(['capture-node', session, '--kind', kind, '--label', label])


def close_teaching():
    """End an abandoned capture while retaining the recorded evidence."""
    receipt = json.loads(ACTIVE.read_bytes())
    with TeachingConnection() as connection:
        connection.brain.run(["capture-stop", receipt["session"]], timeout=210, checked=False)
        if receipt["joint_sidecar"]:
            connection.motion_board().run(["capture-stop", receipt["session"]], checked=False)
    ACTIVE.unlink(missing_ok=True)


def backup_factory_map():
    from lumina.t1_factory_map import archive_map, map_archive_path

    root = ROOT / "data" / "maps" / "factory"
    with TeachingConnection() as connection:
        brain = connection.brain
        result = brain.run(["map-backup"])
        map_id, revision = result["map_id"], result["revision"]
        destination = map_archive_path(root, map_id, revision)
        source = remote_path(brain.base, "data", "maps", "factory", map_id, revision)
        files = {}
        for name, limit in (("metadata.json", 256 * 1024), ("factory-map.png", 64 * 1024 * 1024)):
            path = remote_path(source, name)
            attrs = brain.sftp.lstat(path)
            if not stat.S_ISREG(attrs.st_mode) or not 0 < attrs.st_size <= limit:
                raise ValueError(f"板端地图文件类型或大小异常：{name}")
            with brain.sftp.open(path, "rb") as stream:
                files[name] = stream.read(attrs.st_size + 1)
            if len(files[name]) != attrs.st_size:
                raise ValueError(f"板端地图文件长度不一致：{name}")
        metadata = json.loads(files["metadata.json"])
        if metadata["map_id"] != map_id or hashlib.sha256(files["metadata.json"]).hexdigest() != revision:
            raise ValueError("板端地图 ID 或版本校验失败")
        if metadata["png_sha256"] != hashlib.sha256(files["factory-map.png"]).hexdigest():
            raise ValueError("板端地图 PNG 校验失败")
        archive_map(root, metadata, files["factory-map.png"])
    return {**result, "windows_map": str(destination)}


def recall_teaching(cue):
    with TeachingConnection() as connection:
        return connection.brain.run(["recall", cue])


def learning_operation_timeout():
    # Learning can make a second model request to correct a measured turn
    # conflict. Keep SSH alive for both requests plus evidence/video export.
    settings = json.loads((ROOT / 'configs/t1_model_runtime.json').read_bytes())
    timeout = settings.get('timeout_seconds', 90)
    return 2 * max(timeout, 600) + 300 if timeout is not None else None


def relearn_teaching(cue, run_id):
    from t1_dialogue_relay import relay_request
    folder = ROOT / "runs" / f"dialogue_{run_id}"
    folder.mkdir(exist_ok=True)
    result = relay_request(folder, run_id,
        {"action": "start", "launch": {"run_id": run_id, "operation": "relearn", "cue": cue}},
        ROOT / "tools/t1_dialogue_remote.py")
    if result["status"] in ("launched", "attached"):
        save(ACTIVE.with_name("pending-codex.json"), {"run_id": run_id, "operation": "learning", "cue": cue})
        result.update(status="awaiting_codex", run_id=run_id, windows_run=str(folder))
    return result


def read_run_events(sftp, run, offset, on_event):
    try:
        with sftp.open(remote_path(run, "run-events.jsonl"), "rb") as events:
            events.seek(offset)
            pending = events.read(256 * 1024)
    except FileNotFoundError:
        return offset
    complete, separator, _ = pending.rpartition(b"\n")
    if not separator:
        if len(pending) == 256 * 1024:
            raise ValueError("板端单条运行日志过长")
        return offset
    for line in complete.splitlines():
        try:
            event = json.loads(line)
        except ValueError:
            continue
        if isinstance(event, dict) and "event" in event and on_event:
            on_event(event)
    return offset + len(complete) + 1


def follow_teaching_run(session_id, on_event=None):
    from lumina.t1_teaching_capture import SESSION_ID

    if not SESSION_ID.fullmatch(session_id):
        raise ValueError("无效的运行编号")
    offset = 0
    reconnects = 0
    unknown_since = None
    while True:
        try:
            with TeachingConnection() as connection:
                brain = connection.brain
                run = remote_path(brain.base, "runs", session_id)
                next_status = 0
                while True:
                    offset = read_run_events(brain.sftp, run, offset, on_event)
                    if time.monotonic() < next_status:
                        time.sleep(.7)
                        continue
                    result = brain.run(["run-status", session_id])
                    next_status = time.monotonic() + 3
                    if reconnects and on_event:
                        on_event({"event": "connection_restored"})
                    reconnects = 0
                    if result["status"] in ("not_found", "starting"):
                        unknown_since = unknown_since or time.monotonic()
                        if time.monotonic() - unknown_since > 20:
                            if result["status"] == "not_found":
                                raise RunNotLaunched("板端未收到本次运行请求，可以重新发起")
                            raise ValueError("板端启动未完成，未见后台进程记录")
                        time.sleep(.7)
                        continue
                    else:
                        unknown_since = None
                    if result["status"] != "running":
                        while True:
                            next_offset = read_run_events(brain.sftp, run, offset, on_event)
                            if next_offset == offset:
                                break
                            offset = next_offset
                        result["windows_run"] = str(fetch_result(brain.sftp, brain.base, run))
                        return result
                    time.sleep(.7)
        except (EOFError, OSError, SSHException):
            reconnects += 1
            if reconnects == 1 and on_event:
                on_event({"event": "connection_lost"})
            if reconnects >= 6:
                raise RuntimeError("暂时无法读取板端进度，重连后用「继续查看」恢复本次运行记录")
            time.sleep(3)


def resume_teaching_run(on_event=None):
    pending = ACTIVE.with_name("pending-codex.json")
    if pending.is_file():
        return {**json.loads(pending.read_bytes()), "status": "awaiting_codex"}
    session = json.loads(ACTIVE_RUN.read_bytes())["session"]
    try:
        result = follow_teaching_run(session, on_event)
    except RunNotLaunched:
        ACTIVE_RUN.unlink(missing_ok=True)
        raise
    ACTIVE_RUN.unlink(missing_ok=True)
    return result


def run_teaching(cue, session_id, *, listen=False, execute=False, task_session=None, on_event=None, max_decisions=None):
    from t1_dialogue_relay import relay_request
    folder = ROOT / "runs" / f"dialogue_{session_id}"
    folder.mkdir(exist_ok=True)
    launch = {"run_id": session_id, "cue": cue, "execute": execute, "task_session": task_session,
              "listen": listen}
    if max_decisions is not None:
        launch["max_decisions"] = max_decisions
    result = relay_request(folder, session_id, {"action": "start", "launch": launch},
                           ROOT / "tools/t1_dialogue_remote.py")
    if result["status"] in ("launched", "attached"):
        save(ACTIVE.with_name("pending-codex.json"), {"run_id": session_id, "operation": "execution", "cue": cue})
        result.update(status="awaiting_codex", run_id=session_id, windows_run=str(folder))
    return result


def cancel_teaching(session_id):
    from lumina.t1_teaching_capture import SESSION_ID

    if not SESSION_ID.fullmatch(session_id):
        raise ValueError("无效的运行编号")
    folder = ROOT / "runs" / f"dialogue_{session_id}"
    if (folder / "request.json").is_file():
        from t1_dialogue_relay import relay_request
        return relay_request(folder, session_id, {"action": "stop"}, ROOT / "tools/t1_dialogue_remote.py")
    with TeachingConnection(publish=False) as connection:
        brain = connection.brain
        runs = remote_path(brain.base, "runs")
        directory(brain.sftp, runs)
        with brain.sftp.open(remote_path(runs, ".cancel-" + session_id), "a"):
            pass
    return {"status": "cancel_requested"}


def add_keepout_to_t1_profile(original):
    import yaml
    from lumina.t1_map_board import FACTORY_KEEPOUT_TOPIC, LIVE_KEEPOUT_TOPIC

    text = original.decode("utf-8")
    expected = yaml.safe_load(text)
    document = yaml.compose(text)
    lines = text.splitlines(keepends=True)
    edits = []
    plugin = {"plugin": "nav2_costmap_2d::KeepoutFilter", "enabled": True}
    legacy = {"filters": ["lumina_keepout"], "lumina_keepout": {
        **plugin, "filter_info_topic": "/lumina/dynamic_keepout/info"}}
    candidate = {"filters": ["factory_keepout", "lumina_keepout"],
                 "factory_keepout": {**plugin, "keepout_zones_topic": FACTORY_KEEPOUT_TOPIC},
                 "lumina_keepout": {**plugin, "keepout_zones_topic": LIVE_KEEPOUT_TOPIC,
                                    "use_zones_from_file": False, "inflation_radius": 0.0}}
    # Both instances need the base-class parameter even though T1 subscribes to zone paths.
    updates = {"filters": candidate["filters"],
               "factory_keepout": {**candidate["factory_keepout"], "filter_info_topic": "/costmap_filter_info"},
               "lumina_keepout": {**candidate["lumina_keepout"], "filter_info_topic": "/lumina/dynamic_keepout/info"}}
    for scope in ("local_costmap", "global_costmap"):
        parameters = expected[scope][scope]["ros__parameters"]
        if parameters.get("global_frame") != "map" or "obstacle_layer" not in parameters.get("plugins", ()):
            raise ValueError(f"原厂配置的地图或障碍层与已核对的 T1 接口不一致：{scope}")
        if all(parameters.get(name) == value for name, value in updates.items()):
            continue
        node = document
        for component in (scope, scope, "ros__parameters"):
            node = next(value for key, value in node.value if key.value == component)
        first_key = node.value[0][0].start_mark
        start, end = first_key.line, first_key.line
        indent = " " * first_key.column
        if any(name in parameters for name in updates):
            previous = candidate if "factory_keepout" in parameters else legacy
            old_lines = [indent + item for item in yaml.safe_dump(previous, sort_keys=False).splitlines()]
            end += len(old_lines)
            if (any(parameters.get(k) != v for k, v in previous.items())
                    or [line.rstrip("\r\n") for line in lines[start:end]] != old_lines):
                raise ValueError(f"原厂配置已有其他禁行设置：{scope}")
        parameters.update(updates)
        edits.append((start, end, [indent + item + "\n" for item in yaml.safe_dump(updates, sort_keys=False).splitlines()]))
    for start, end, block in sorted(edits, reverse=True):
        lines[start:end] = block
    updated = "".join(lines)
    if yaml.safe_load(updated) != expected:
        raise ValueError("原厂导航配置中存在不相关的修改，未写入")
    return updated.encode("utf-8")


def configure_factory_keepout(board):
    root = "/robot/software/algorithm/nav2_bringup/share/nav2_bringup/config"
    sftp = board.sftp
    records = []
    backup_root = remote_path(board.base, "factory-nav2-backup")
    directory(sftp, backup_root)
    profiles = {}
    for filename in ("nav2_t1_dog.yaml", "nav2_t1_wheel.yaml"):
        path = remote_path(root, filename)
        info = sftp.lstat(path)
        if not stat.S_ISREG(info.st_mode) or info.st_size > 1024 * 1024:
            raise ValueError(f"原厂导航配置文件类型或大小不符：{path}")
        with sftp.open(path, "rb") as source:
            original = source.read(info.st_size + 1)
        profiles[path] = original, add_keepout_to_t1_profile(original), stat.S_IMODE(info.st_mode)

    def install(path, body, mode):
        staging = path + "." + uuid4().hex + ".lumina"
        try:
            install_release_file(sftp, staging, body)
            sftp.chmod(staging, mode)
            sftp.posix_rename(staging, path)
        finally:
            try:
                sftp.remove(staging)
            except FileNotFoundError:
                pass

    installed = []
    try:
        for path, (original, updated, mode) in profiles.items():
            record = {"path": path, "sha256": hashlib.sha256(updated).hexdigest(), "changed": updated != original}
            if updated != original:
                backup = remote_path(backup_root, posixpath.basename(path) + "." + hashlib.sha256(original).hexdigest())
                install_release_file(sftp, backup, original)
                record["backup"] = backup
                installed.append(path)
                install(path, updated, mode)
            with sftp.open(path, "rb") as source:
                if source.read(len(updated) + 1) != updated:
                    raise RuntimeError(f"原厂导航配置读回不一致：{path}")
            records.append(record)
    except (OSError, SSHException, RuntimeError, ValueError):
        for path in reversed(installed):
            original, _, mode = profiles[path]
            install(path, original, mode)
        raise
    return records


def deploy_direct_control(*, dynamic_keepout=False):
    with TeachingConnection() as connection:
        receipts = {}
        for role, board in (("brain", connection.brain), ("motion_control", connection.motion_board())):
            check = board.run(["control-check"])
            if check.get("status") != "ready" or check.get("motion_commands_sent") is not False:
                raise RuntimeError(f"{role} 的板端控制入口未通过导入检查")
            receipts[role] = {"release": posixpath.basename(board.release), "check": check}
        keepout = configure_factory_keepout(connection.brain) if dynamic_keepout else None
    result = {"status": "deployed", "boards": receipts}
    if keepout is not None:
        result["factory_keepout_profiles"] = keepout
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    sub = parser.add_subparsers(dest="action", required=True)
    deployment = sub.add_parser("deploy")
    deployment.add_argument("--control", action="store_true", help="Install and import-check direct control on both boards")
    deployment.add_argument("--dynamic-keepout", action="store_true",
                            help="Back up and enable the live Keepout Filter in the factory T1 profiles")
    sub.add_parser("map-backup")
    learn = sub.add_parser("learn")
    learn.add_argument("video", type=Path)
    learn.add_argument("--cue", required=True)
    learn.add_argument("--notes", default="")
    recall = sub.add_parser("recall")
    recall.add_argument("cue")
    run = sub.add_parser("run")
    run.add_argument("cue")
    run.add_argument("--execute", action="store_true")
    run.add_argument("--max-decisions", type=int)
    args = parser.parse_args()
    if args.action == "deploy" and args.dynamic_keepout and not args.control:
        parser.error("--dynamic-keepout requires --control")
    if args.action == "deploy" and args.control:
        print(json.dumps(deploy_direct_control(dynamic_keepout=args.dynamic_keepout), ensure_ascii=False))
        return 0
    if args.action == "map-backup":
        print(json.dumps(backup_factory_map(), ensure_ascii=False))
        return 0

    source = args.video.resolve(strict=True) if args.action == "learn" else None
    if source is not None and not source.is_file():
        parser.error("需要示教视频文件")
    if args.action in ("run", "learn"):
        session = new_session_id()
        if args.action == "run":
            result = run_teaching(args.cue, session, execute=args.execute, max_decisions=args.max_decisions)
        else:
            with TeachingConnection() as connection:
                video = connection.brain.upload_video(source)
            from t1_dialogue_relay import relay_request
            folder = ROOT / "runs" / f"dialogue_{session}"
            folder.mkdir(exist_ok=True)
            launch = {"run_id": session, "operation": "learn", "video": video, "cue": args.cue, "notes": args.notes}
            result = relay_request(folder, session, {"action": "start", "launch": launch},
                                   ROOT / "tools/t1_dialogue_remote.py")
            if result["status"] in ("launched", "attached"):
                save(ACTIVE.with_name("pending-codex.json"), {"run_id": session, "operation": "learning", "cue": args.cue})
                result.update(status="awaiting_codex", run_id=session, windows_run=str(folder))
        print(json.dumps(result, ensure_ascii=False))
        return int(result["status"] in ("blocked", "failed", "relay_error"))
    key = None
    previous, target = verified_inventory_target(INVENTORY, "brain")
    connection = SimpleNamespace(credentials=DEFAULT_STORE, board="brain", via_motion_control=previous["via_motion_control"])
    client, gateway = connect_target(connection, target)
    try:
        with client.open_sftp() as sftp:
            sftp.get_channel().settimeout(90 if args.action == "deploy" else 30)
            base = remote_path(sftp.normalize("."), ".lumina-agent")
            directory(sftp, base)
            release, manifest = deploy(sftp, base)
            command = ["python3", remote_path(release, "tools/t1_agent.py"), "--workdir", base]
            if key:
                command.append("--key-stdin")
            if args.action == "deploy":
                command += ["--help"]
            elif args.action == "learn":
                incoming = remote_path(base, "incoming")
                directory(sftp, incoming)
                target_video = remote_path(incoming, uuid4().hex + ".video")
                sftp.put(str(source), target_video, confirm=True)
                command += ["learn", target_video, "--cue", args.cue, "--notes", args.notes]
            elif args.action == "recall":
                command += ["recall", args.cue]
            else:
                command += ["run", args.cue, "--intrinsics", remote_path(release, "configs/t1_agent_rgbd.json")]
                if args.max_decisions is not None:
                    command += ["--max-decisions", str(args.max_decisions)]
                if args.execute:
                    command.append("--execute")
        setup = "\n".join("source " + shlex.quote(path) + " >/dev/null" for path in SETUP_FILES)
        shell = "set -e\numask 077\n" + setup + "\nexport ROS_LOCALHOST_ONLY=0 FASTRTPS_DEFAULT_PROFILES_FILE=" + shlex.quote(FACTORY_DDS)
        def stream(chunk):
            sys.stdout.buffer.write(chunk)
            sys.stdout.buffer.flush()
        result = execute_capture(client, "bash --noprofile --norc -c " + shlex.quote(shell + "\n" + shlex.join(command)),
                                 timeout=None if args.action in ("run", "learn") else 180, input_text=key,
                                 stdout_chunk=stream if args.action == "run" else None)
        if args.action == "deploy" and result["exit_code"] == 0:
            print(json.dumps({"status": "deployed", "release": release, "files": manifest}, ensure_ascii=False))
        elif args.action != "run":
            print(result["stdout"], end="")
        if args.action in ("learn", "run") and result["stdout"].strip():
            last = json.loads(result["stdout"].strip().splitlines()[-1])
            with client.open_sftp() as sftp:
                sftp.get_channel().settimeout(30)
                directory_path = fetch_result(sftp, base, last["run"])
            print(json.dumps({"windows_run": str(directory_path)}, ensure_ascii=False))
        if result["stderr"]:
            print(result["stderr"], file=sys.stderr, end="")
        return result["exit_code"]
    finally:
        client.close()
        if gateway:
            gateway.close()


if __name__ == "__main__":
    raise SystemExit(main())
