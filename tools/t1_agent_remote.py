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
import threading
import time
from concurrent.futures import ThreadPoolExecutor
from contextlib import ExitStack
from datetime import datetime
from pathlib import Path
from types import SimpleNamespace
from uuid import uuid4
from urllib.parse import urlsplit
from urllib.request import urlopen

from paramiko import SFTPClient, SSHException

from ssh_readonly import DEFAULT_STORE, ROOT, connect_target, save
from ssh_rgbd_capture import FACTORY_DDS, verified_inventory_target
from lumina.platform.credentials import decrypt_secure_string
from lumina.platform.ssh_delivery import SETUP_FILES, channel_handshake, execute_capture, target_info


INVENTORY = "20261106_p1_firstlink_004"


def brain_connection(*, compress=False):
    try:
        target = target_info(DEFAULT_STORE, "brain")
    except FileNotFoundError:
        raise ValueError("此电脑尚未配置元仔 SSH。请按 docs/WINDOWS_SSH.md 首次录入板卡凭据") from None
    if target["blockers"]:
        details = ", ".join(target["blockers"])
        raise ValueError(f"大脑板 SSH 配置不完整（{details}），见 docs/WINDOWS_SSH.md")
    via_motion = target.get("via_motion_control")
    if via_motion is None:
        # Older installations recorded their connection route in the original inventory.
        try:
            previous, _ = verified_inventory_target(INVENTORY, "brain")
        except (FileNotFoundError, ValueError):
            via_motion = False
        else:
            via_motion = previous.get("via_motion_control", False)
    args = SimpleNamespace(credentials=DEFAULT_STORE, board="brain", via_motion_control=via_motion,
                           compress=compress)
    return connect_target(args, target)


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
                or (path.suffix not in (".py", ".json", ".yaml")
                    and not (path.parent == ROOT / "src/native/t1_costmap"
                             and (path.suffix in (".cpp", ".hpp")
                                  or path.name in ("CMakeLists.txt", "footprint_critic.xml"))))):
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


def deployment_sources():
    return {name: (ROOT / name).read_bytes() for name in source_files()}


def release_fingerprint(manifest):
    return hashlib.sha256(json.dumps(manifest, sort_keys=True).encode()).hexdigest()[:16]


def deploy(sftp, base, *, client=None, entries=None):
    if entries is None:
        entries = deployment_sources()
    manifest = {name: hashlib.sha256(body).hexdigest() for name, body in entries.items()}
    release_id = release_fingerprint(manifest)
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


def _fetch_replay_video(sftp, run, local):
    from contextlib import nullcontext

    # Old and new result readers share the same resumable file on Windows.
    if os.name == "nt":
        from t1_chat_task import task_lock
        lock = task_lock(local)
    else:
        lock = nullcontext()
    with lock:
        return _download_replay_video(sftp, run, local)


def _download_replay_video(sftp, run, local):
    video_path = remote_path(run, "teaching-replay.mp4")
    try:
        attrs = sftp.lstat(video_path)
    except FileNotFoundError:
        return None
    if not stat.S_ISREG(attrs.st_mode) or attrs.st_size <= 0:
        raise ValueError("板端视频不是有效的普通文件")
    target = local / "teaching-replay.mp4"
    partial = local / "teaching-replay.download.partial"
    stamp = local / "teaching-replay.download.json"
    identity = {"size": attrs.st_size, "mtime": attrs.st_mtime}
    if target.is_file() and target.stat().st_size == attrs.st_size:
        return target
    if (not stamp.is_file() or json.loads(stamp.read_bytes()) != identity
            or (partial.exists() and partial.stat().st_size > attrs.st_size)):
        partial.write_bytes(b"")
        save(stamp, identity)
    offset = partial.stat().st_size if partial.exists() else 0
    with sftp.open(video_path, "rb") as source, partial.open("ab") as output:
        source.seek(offset)
        while offset < attrs.st_size:
            block = source.read(min(1024 * 1024, attrs.st_size - offset))
            if not block:
                raise RuntimeError("视频回收未完成，已保留续传位置")
            output.write(block)
            offset += len(block)
    current = sftp.lstat(video_path)
    if (current.st_size, current.st_mtime) != (attrs.st_size, attrs.st_mtime):
        raise RuntimeError("板端录像在下载期间发生变化，请重试")
    partial.replace(target)
    stamp.unlink(missing_ok=True)
    return target


def fetch_teaching_replay(source_session_id):
    from lumina.t1_teaching_capture import SESSION_ID

    if not SESSION_ID.fullmatch(source_session_id):
        raise ValueError("无效的原示教会话编号")
    local = ROOT / "runs" / ("board_" + source_session_id)
    target = local / "teaching-replay.mp4"
    if target.is_file() and target.stat().st_size > 0:
        return {"status": "ready", "video": str(target)}
    local.mkdir(parents=True, exist_ok=True)
    try:
        with TeachingConnection(publish=False) as connection:
            brain = connection.brain
            run = remote_path(brain.base, "runs", source_session_id)
            try:
                with brain.sftp.open(remote_path(run, "capture-status.json"), "rb") as stream:
                    capture = json.loads(stream.read(1024 * 1024))
            except FileNotFoundError:
                capture = {}
            # Older recorders write directly to the public MP4 path.
            if capture.get("status") in ("starting", "recording", "finalizing"):
                return capture
            target = _fetch_replay_video(brain.sftp, run, local)
            if target is None and capture.get("status") == "blocked":
                return capture
    except (OSError, EOFError, SSHException) as error:
        raise RuntimeError("视频下载未完成，重试可续传：" + (str(error).strip() or type(error).__name__)) from error
    return {"status": "ready", "video": str(target)} if target else {"status": "not_found"}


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
                 'learning.openai-normalized.json', 'grounding-keywords.json',
                 "navigation-history.json", "camera-health.json", 'stage-history.json', 'teaching-nodes.jsonl',
                 'execution-evidence.json', 'working-memory.json', 'scene-memory.json', 'navigation-mode.json', 'upper-control.json',
                 'teaching-replay.json', 'video-encode.log', 'recording-color.json',
                 'teaching-map.json', 'teaching-map.png', 'teaching-map-metadata.json', 'mapping-trajectory.json',
                 'mapped-route.json', 'demonstration-odom.json', 'demonstration-map-poses.json', 'teaching-site-map.json',
                 'map-localization.json', 'map-route-progress.json'):
        retrieve(remote_path(run, file), local / file, 64 * 1024 * 1024)
    _fetch_replay_video(sftp, run, local)
    for entry in sftp.listdir_attr(run):
        if re.fullmatch(r"decision-[0-9]{3,}", entry.filename) and stat.S_ISDIR(entry.st_mode):
            destination = local / entry.filename
            destination.mkdir(exist_ok=True)
            for file in ("decision.json", "motion-feedback.json", "decision-model.json", "current-rgb.png", "current-depth.png",
                         "depth-metrics.json", "current-local-grid.png", "local-grid-metrics.json",
                         "navigation-options.json", "navigation-recovery.json", "navigation-progress.json", "current-navigation-options.png",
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
    def __init__(self, client, sftp, base, release, *, open_files=None):
        self.client, self._sftp, self.base, self.release = client, sftp, base, release
        self.open_files = open_files

    @property
    def sftp(self):
        if self._sftp is None and self.open_files:
            self._sftp = self.open_files(self.client)
        return self._sftp

    def reset_file_channel(self):
        sftp, self._sftp = self._sftp, None
        if sftp is not None:
            sftp.close()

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
                                   timeout=timeout, input_text=key, stdout_chunk=stream if on_event else None,
                                   bounded_handshake=True)
        try:
            result = json.loads(response["stdout"].strip().splitlines()[-1])
        except (ValueError, IndexError) as error:
            raise RuntimeError(response["stderr"].strip()[-1200:] or "板端未返回结构化结果") from error
        if not isinstance(result, dict):
            raise RuntimeError('板端命令返回了无效结果')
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
    def __init__(self, publish=True, *, lazy_files=False, known_base=None):
        super().__init__()
        self.publish = publish
        self.release_entries = None
        self.lazy_files = lazy_files
        self.known_base = known_base

    def __enter__(self):
        try:
            client, self.gateway = brain_connection(compress=True)
            if self.gateway:
                self.callback(self.gateway.close)
            self.callback(client.close)
            if self.lazy_files:
                base = self.known_base
                if base is None:
                    response = execute_capture(client, 'pwd -P', timeout=10, bounded_handshake=True)
                    home = response['stdout'].strip()
                    if response['exit_code'] or not home.startswith('/') or '\n' in home:
                        raise RuntimeError('无法确认板端工作目录')
                    base = remote_path(home, '.lumina-agent')
                self.brain = Board(client, None, base, None, open_files=self.open_files)
            else:
                self.brain = self.attach(client)
            return self
        except BaseException:
            self.close()
            raise

    def open_files(self, client):
        transport = client.get_transport()
        try:
            with ExitStack() as opening:
                channel = opening.enter_context(transport.open_session(timeout=10))
                channel.settimeout(10)

                def start_sftp():
                    channel.invoke_subsystem('sftp')
                    return SFTPClient(channel)

                sftp = opening.enter_context(channel_handshake(
                    channel, start_sftp, 10, '板端文件通道握手未收到'))
                channel.settimeout(40)
                self.enter_context(opening.pop_all())
        except (SSHException, OSError, EOFError) as error:
            detail = str(error).strip() or ("SSH 通道已断开" if isinstance(error, EOFError) else type(error).__name__)
            raise SSHException(f"板端文件通道未就绪（{detail}）") from error
        return sftp

    def attach(self, client):
        sftp = self.open_files(client)
        base = remote_path(sftp.normalize("."), ".lumina-agent")
        directory(sftp, base)
        release = None
        if self.publish:
            if self.release_entries is None:
                self.release_entries = deployment_sources()
            release = deploy(sftp, base, client=client, entries=self.release_entries)[0]
        return Board(client, sftp, base, release)

    def motion_board(self):
        if self.gateway:
            return self.attach(self.gateway)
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
    with TeachingConnection() as connection:
        brain = connection.brain
        command = ["capture-start", session_id]
        if receipt.get("site_map"):
            command += ["--site-map", json.dumps(receipt["site_map"], ensure_ascii=False)]
        save(ACTIVE, receipt)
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


def stop_teaching_boards(connection, receipt, *, discard=False):
    session = receipt["session"]
    command = ["capture-discard" if discard else "capture-stop", session]
    brain_command = command if discard else [*command, "--background"]
    timeout = 40 if discard else 45

    def stop_brain(on_event=None):
        return connection.brain.run(brain_command, timeout=timeout, checked=discard, on_event=on_event)

    motion = joint = None
    if receipt["joint_sidecar"] and not discard:
        marker_seen = threading.Event()
        ready = threading.Event()

        def receive(event):
            if event["event"] == "capture_stop_requested":
                marker_seen.set()
                ready.set()

        # Warm the second connection during the brain stop. The sidecar
        # continues to record until the brain confirms its stop timestamp.
        with ThreadPoolExecutor(max_workers=1) as workers:
            brain_stop = workers.submit(stop_brain, receive)
            brain_stop.add_done_callback(lambda _: ready.set())
            motion = connection.motion_board()
            ready.wait()
            if not marker_seen.is_set():
                capture = brain_stop.result()
                if capture["status"] not in ("captured", "finalizing"):
                    return capture, motion, None
            joint = motion.run(command, checked=False)
            capture = brain_stop.result()
    else:
        capture = stop_brain()
        if receipt["joint_sidecar"] and capture["status"] == "discarded":
            motion = connection.motion_board()
            joint = motion.run(command)
    return capture, motion, joint


def finish_teaching(cue, notes, external):
    from lumina.t1_teaching_capture import capture_ready_for_learning

    if not cue.strip():
        raise ValueError("先填本任务的召回词")
    receipt = json.loads(ACTIVE.read_bytes())
    session = receipt["session"]
    with TeachingConnection() as connection:
        brain = connection.brain
        capture, motion, joint = stop_teaching_boards(connection, receipt)
        if not capture_ready_for_learning(capture) and capture["status"] != "finalizing":
            raise RuntimeError(capture.get("error", "大脑板未保存完整录制"))
        if joint is not None:
            if joint["status"] != "captured":
                raise RuntimeError("运控板未保存完整关节记录")
            if not receipt.get("end_sync"):
                receipt["end_sync"] = measure_clock_pair(brain, motion)
                save(ACTIVE, receipt)
            _transfer_joints(brain, motion, session, {"start": receipt["start_sync"], "end": receipt["end_sync"]})
        if receipt.get("site_map"):
            _transfer_teaching_layout(brain, session, receipt["site_map"])
        external_path = brain.upload_video(external) if external else None
        if not capture_ready_for_learning(capture):
            # Older releases do not report the raw stop timestamp during encoding.
            capture = brain.run(["capture-stop", session], timeout=210, checked=False)
        if not capture_ready_for_learning(capture):
            raise RuntimeError(capture.get("error", "大脑板未保存完整录制"))
    launch = {"run_id": session, "operation": "learn-session", "cue": cue, "notes": notes,
              "external": external_path}
    result = _start_learning_dialogue(launch)
    if result["status"] == "awaiting_codex":
        ACTIVE.unlink(missing_ok=True)
    return result


def mark_teaching_node(kind='auto', label=''):
    session = json.loads(ACTIVE.read_bytes())['session']
    with TeachingConnection() as connection:
        return connection.brain.run(['capture-node', session, '--kind', kind, '--label', label])


def close_teaching(*, discard=False, expected_session=None):
    receipt = json.loads(ACTIVE.read_bytes())
    session = receipt["session"]
    if expected_session is not None and session != expected_session:
        raise ValueError("当前录制已切换，请重新选择")
    with TeachingConnection() as connection:
        result, _, joint = stop_teaching_boards(connection, receipt, discard=discard)
    if discard and result["status"] != "discarded":
        raise RuntimeError(result.get("error", "大脑板未丢弃本次录制"))
    if joint is not None and joint["status"] != ("discarded" if discard else "captured"):
        raise RuntimeError(joint.get("error", "运控板未结束本次录制"))
    ACTIVE.unlink(missing_ok=True)
    return {"status": "discarded"} if discard else result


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


def remember_pending_dialogue(record):
    ACTIVE.parent.mkdir(parents=True, exist_ok=True)
    save(ACTIVE.with_name("pending-codex.json"), record)


def _start_learning_dialogue(launch):
    from t1_dialogue_relay import relay_request
    from t1_workbench_status import read

    run_id = launch["run_id"]
    folder = ROOT / "runs" / f"dialogue_{run_id}"
    folder.mkdir(parents=True, exist_ok=True)
    try:
        result = relay_request(folder, run_id, {"action": "start", "launch": launch}, ROOT / "tools/t1_dialogue_remote.py")
    except (OSError, RuntimeError) as error:
        if read(folder / 'request.json') != launch:
            raise
        result = {'status': 'start_unconfirmed', 'error': str(error)}
    uncertain = (result['status'] in ('start_unconfirmed', 'relay_error', 'not_found')
                 and read(folder / 'request.json') == launch)
    if uncertain or result["status"] in ("launched", "attached", "running", "starting"):
        remember_pending_dialogue({"run_id": run_id, "operation": "learning", "cue": launch["cue"]})
        result.update(status="awaiting_codex", run_id=run_id, windows_run=str(folder), start_unconfirmed=uncertain)
    return result


def relearn_teaching(cue, run_id, *, source_session_id=None, notes=None, discard_version=None):
    from lumina.t1_teaching_capture import SESSION_ID

    launch = {"run_id": run_id, "operation": "relearn", "cue": cue}
    if source_session_id is not None:
        if not SESSION_ID.fullmatch(source_session_id):
            raise ValueError("无效的原示教会话编号")
        launch["source_session_id"] = source_session_id
    if notes is not None:
        launch["notes"] = notes
    if discard_version is not None:
        if discard_version < 1 or source_session_id is None:
            raise ValueError("清除旧版并重学需要正整数版本号和明确的原示教会话")
        launch["discard_version"] = discard_version
    return _start_learning_dialogue(launch)


def retry_teaching(failed_run_id, new_run_id, *, notes=None):
    from lumina.t1_teaching_capture import SESSION_ID

    if (failed_run_id == new_run_id or not SESSION_ID.fullmatch(failed_run_id)
            or not SESSION_ID.fullmatch(new_run_id)):
        raise ValueError("学习重试需要新的有效运行编号")
    folder = ROOT / "runs" / f"dialogue_{failed_run_id}"
    try:
        terminal = json.loads((folder / "terminal.json").read_bytes())
        request = json.loads((folder / "request.json").read_bytes())
    except FileNotFoundError:
        raise ValueError("找不到上次学习的请求和终态") from None
    if (not isinstance(terminal, dict) or not isinstance(request, dict)
            or terminal.get("status") not in ("failed", "blocked", "cancelled") or
            request.get("operation") != "learn-session" or request.get("run_id") != failed_run_id):
        raise ValueError("只能重试已结束且未学成的首次学习")
    source = request.get("source_session_id", failed_run_id)
    cue, external = request.get("cue"), request.get("external")
    if notes is None:
        notes = request.get("notes", "")
    if (not isinstance(source, str) or not SESSION_ID.fullmatch(source) or source == new_run_id
            or not isinstance(cue, str) or not cue.strip() or not isinstance(notes, str)
            or (external is not None and not isinstance(external, str))):
        raise ValueError("上次学习输入无效")
    launch = {"run_id": new_run_id, "operation": "learn-session", "source_session_id": source,
              "cue": cue, "notes": notes, "external": external, "retry_of": failed_run_id}
    return _start_learning_dialogue(launch)


def read_run_events(sftp, run, offset, on_event):
    try:
        with sftp.open(remote_path(run, "run-events.jsonl"), "rb") as events:
            events.seek(offset)
            pending = events.read(256 * 1024)
            if len(pending) == 256 * 1024 and b"\n" not in pending:
                pending += events.readline()
    except FileNotFoundError:
        return offset
    complete, separator, _ = pending.rpartition(b"\n")
    if not separator:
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
                    if result['status'] == 'stop_pending':
                        return {**result, 'run_id': session_id}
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
        record = json.loads(pending.read_bytes())
        folder = ROOT / "runs" / f"dialogue_{record['run_id']}"
        if record.get('program_watch'):
            from t1_dialogue_relay import relay_request

            result = relay_request(folder, record['run_id'], {'action': 'status'}, ROOT / 'tools/t1_dialogue_remote.py')
            if result['status'] in ('running', 'starting', 'stop_pending'):
                if result['status'] == 'stop_pending':
                    return {**record, **result, 'windows_run': str(folder)}
                return {**record, 'status': 'program_started', 'windows_run': str(folder)}
            if result['status'] in ('not_found', 'launch_retryable', 'relay_error'):
                return {**record, **result, 'status': 'program_start_unknown', 'windows_run': str(folder)}
            return result
        return {**record, "status": "awaiting_codex", "windows_run": str(folder)}
    session = json.loads(ACTIVE_RUN.read_bytes())["session"]
    try:
        result = follow_teaching_run(session, on_event)
    except RunNotLaunched:
        ACTIVE_RUN.unlink(missing_ok=True)
        raise
    if result['status'] != 'stop_pending':
        ACTIVE_RUN.unlink(missing_ok=True)
    return result


def run_teaching(cue, session_id, *, listen=False, execute=False, task_session=None, on_event=None, max_decisions=None,
                 route_binding=None, program_watch=False):
    from t1_dialogue_relay import relay_request
    folder = ROOT / "runs" / f"dialogue_{session_id}"
    folder.mkdir(parents=True, exist_ok=True)
    launch = {"run_id": session_id, "cue": cue, "execute": execute, "task_session": task_session,
              "listen": listen}
    if max_decisions is not None:
        launch["max_decisions"] = max_decisions
    if route_binding is not None:
        launch['route_binding'] = route_binding
    if program_watch:
        launch['program_watch'] = True
    from t1_workbench_status import read

    try:
        result = relay_request(folder, session_id, {"action": "start", "launch": launch},
                               ROOT / "tools/t1_dialogue_remote.py")
    except (RuntimeError, OSError) as error:
        if not (program_watch and read(folder / 'request.json') == launch):
            raise
        result = {'status': 'start_unconfirmed', 'error': str(error)}
    uncertain = (program_watch and result['status'] in ('start_unconfirmed', 'relay_error', 'not_found', 'launch_retryable')
                 and read(folder / 'request.json') == launch)
    if uncertain or result["status"] in ("launched", "attached", "running", "starting"):
        pending = {"run_id": session_id, "operation": "execution", "cue": cue}
        if program_watch:
            pending['program_watch'] = True
        remember_pending_dialogue(pending)
        status = "awaiting_codex"
        if program_watch:
            status = "program_start_unknown" if uncertain else "program_started"
        result.update(status=status,
                      run_id=session_id, windows_run=str(folder))
    return result


def cancel_teaching(session_id):
    from lumina.t1_teaching_capture import SESSION_ID
    from t1_dialogue_relay import relay_request, saved_terminal

    if not SESSION_ID.fullmatch(session_id):
        raise ValueError("无效的运行编号")
    folder = ROOT / "runs" / f"dialogue_{session_id}"
    command = {"action": "stop"}
    if (folder / "request.json").is_file():
        return relay_request(folder, session_id, command, ROOT / "tools/t1_dialogue_remote.py")
    terminal = saved_terminal(folder, command)
    if terminal is not None:
        return terminal
    folder.mkdir(parents=True, exist_ok=True)
    return relay_request(folder, session_id, command, ROOT / 'tools/t1_dialogue_remote.py')


def add_keepout_to_t1_profile(original):
    import yaml
    from lumina.t1_map_board import FACTORY_KEEPOUT_TOPIC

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
                 "lumina_keepout": {**plugin, "keepout_zones_topic": "/lumina/dynamic_keepout/zones",
                                    "use_zones_from_file": False, "inflation_radius": 0.0}}
    point_filter = {"filters": candidate["filters"],
               "factory_keepout": {**candidate["factory_keepout"], "filter_info_topic": "/costmap_filter_info"},
               "lumina_keepout": {**candidate["lumina_keepout"], "filter_info_topic": "/lumina/dynamic_keepout/info"}}
    updates = {**point_filter, "lumina_keepout": {"plugin": "lumina::DynamicKeepout", "enabled": True}}
    for scope in ("local_costmap", "global_costmap"):
        parameters = expected[scope][scope]["ros__parameters"]
        plugins = parameters.get('plugins', ())
        if parameters.get("global_frame") != "map" or "obstacle_layer" not in plugins:
            raise ValueError(f"原厂配置的地图或障碍层与已核对的 T1 接口不一致：{scope}")
        node = document
        for component in (scope, scope, "ros__parameters"):
            node = next(value for key, value in node.value if key.value == component)
        patch = updates
        if scope == 'global_costmap' and 'static_layer' in plugins:
            patch = {**updates, 'lumina_static_clear': {'plugin': 'lumina::StaticClear', 'enabled': True}}
            static = plugins.index('static_layer')
            if not ('inflation_layer' in plugins and static < plugins.index('obstacle_layer') < plugins.index('inflation_layer')):
                raise ValueError('原厂静态、实时障碍与膨胀层的顺序不符')
            if 'lumina_static_clear' not in plugins:
                mark = next(value for key, value in node.value if key.value == 'plugins')
                start_mark, end_mark = mark.start_mark, mark.end_mark
                if start_mark.line != end_mark.line:
                    raise ValueError('原厂规划层列表格式与已核对的 T1 配置不符')
                plugins.insert(static+1, 'lumina_static_clear')
                rendered = yaml.safe_dump(plugins, default_flow_style=True, width=1024).strip()
                line = lines[start_mark.line]
                lines[start_mark.line] = line[:start_mark.column] + rendered + line[end_mark.column:]
            elif plugins.index('lumina_static_clear') != static+1:
                raise ValueError('静态空地修正必须在原厂静态层之后')
        if all(parameters.get(name) == value for name, value in patch.items()):
            continue
        first_key = node.value[0][0].start_mark
        start, end = first_key.line, first_key.line
        indent = " " * first_key.column
        if any(name in parameters for name in patch):
            previous = next((known for known in (updates, point_filter, candidate, legacy)
                             if all(parameters.get(k) == v for k, v in known.items())), {})
            old_lines = [indent + item for item in yaml.safe_dump(previous, sort_keys=False).splitlines()]
            end += len(old_lines)
            if not previous or [line.rstrip("\r\n") for line in lines[start:end]] != old_lines:
                raise ValueError(f"原厂配置已有其他禁行设置：{scope}")
        parameters.update(patch)
        edits.append((start, end, [indent + item + "\n" for item in yaml.safe_dump(patch, sort_keys=False).splitlines()]))
    for start, end, block in sorted(edits, reverse=True):
        lines[start:end] = block
    updated = "".join(lines)
    if yaml.safe_load(updated) != expected:
        raise ValueError("原厂导航配置中存在不相关的修改，未写入")
    return updated.encode("utf-8")


def factory_nav2_sdk_packages():
    packages = (
        ("google-glog", "libgoogle-glog-dev_0.5.0+really0.4.0-2_arm64.deb",
         "0404ed13bda10be1350ed3497ec3e4b19edc45e4d5ed609f2ee2fdf0861d271e"),
        ("gflags", "libgflags-dev_2.2.2-2_arm64.deb",
         "69ddfc2dfecc6fe318da420e887154a37f50999823cd0c10997bdc0b6152dd95"),
    )
    cache = ROOT / "runs/cache/factory-nav2-sdk"
    cache.mkdir(parents=True, exist_ok=True)
    for folder, name, expected in packages:
        path = cache / name
        body = path.read_bytes() if path.is_file() else b""
        if hashlib.sha256(body).hexdigest() != expected:
            url = f"https://ports.ubuntu.com/ubuntu-ports/pool/universe/g/{folder}/{name}"
            with urlopen(url, timeout=15) as response:
                body = response.read(1024 * 1024)
            if hashlib.sha256(body).hexdigest() != expected:
                raise ValueError(f"板端编译依赖的校验值不符：{name}")
            staged = cache / (name + "." + uuid4().hex)
            staged.write_bytes(body)
            staged.replace(path)
        yield name, body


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

    package = "/robot/software/algorithm/nav2_costmap_2d"
    source = remote_path(board.release, "src/native/t1_costmap")
    build = remote_path(board.base, "factory-nav2-build-" + posixpath.basename(board.release))
    sdk = remote_path(board.base, "factory-nav2-sdk")
    directory(sftp, sdk)
    extract = []
    for name, body in factory_nav2_sdk_packages():
        target = remote_path(sdk, name)
        install_release_file(sftp, target, body)
        extract.append(["dpkg-deb", "--extract", target, sdk])
    env = "\n".join("source " + shlex.quote(path) + " >/dev/null" for path in SETUP_FILES)
    factory_libs = ("nav2_costmap_2d", "nav2_util", "algorithm_common", "aimdk_msgs", "nav2_msgs", "nav_2d_msgs")
    lib_path = ":".join(f"/robot/software/algorithm/{name}/lib" for name in factory_libs)
    env += f"\nexport LD_LIBRARY_PATH={shlex.quote(lib_path)}\"${{LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}}\""
    configure = ["cmake", "-S", source, "-B", build, "-DCMAKE_BUILD_TYPE=Release",
                 f"-DLUMINA_SDK_INCLUDE={sdk}/usr/include"]
    output = remote_path(build, "liblumina_t1_costmap.so")
    steps = (*extract, configure, ["cmake", "--build", build, "--parallel", "2"], ["ldd", output])
    shell = "set -e\n" + env + "\n" + "\n".join(map(shlex.join, steps))
    built = execute_capture(board.client, "bash --noprofile --norc -c " + shlex.quote(shell), timeout=90)
    if (built["exit_code"] != 0 or f"=> {package}/lib/libnav2_costmap_2d_core.so" not in built["stdout"]
            or "=> not found" in built["stdout"]):
        raise RuntimeError("板端栅格插件编译或链接核对失败：" + (built["stdout"] + built["stderr"])[-4000:])
    with sftp.open(output, "rb") as compiled:
        binary = compiled.read(8 * 1024 * 1024 + 1)
    if not binary.startswith(b"\x7fELF") or len(binary) > 8 * 1024 * 1024:
        raise ValueError("板端栅格插件库格式无效")
    library = "lumina_t1_costmap_" + hashlib.sha256(binary).hexdigest()[:16]
    install_release_file(sftp, remote_path(package, "lib", "lib" + library + ".so"), binary)
    manifest = f"share/nav2_costmap_2d/{library}.xml"
    xml = (f'<library path="{library}">\n'
           '  <class type="lumina::DynamicKeepout" base_class_type="nav2_costmap_2d::Layer"/>\n'
           '  <class type="lumina::StaticClear" base_class_type="nav2_costmap_2d::Layer"/>\n'
           '</library>\n').encode("utf-8")
    install_release_file(sftp, remote_path(package, manifest), xml)
    index = remote_path(package, "share/ament_index/resource_index/nav2_costmap_2d__pluginlib__plugin/nav2_costmap_2d")
    with sftp.open(index, "rb") as registered:
        content = registered.read()
    index_mode = stat.S_IMODE(sftp.lstat(index).st_mode)
    original_entries = [line for line in content.splitlines()
                        if not line.startswith(b"share/nav2_costmap_2d/lumina_t1_costmap_")]
    updated_index = b"\n".join((*original_entries, manifest.encode())) + b"\n"
    if updated_index != content:
        install_release_file(sftp, remote_path(backup_root, "nav2_costmap_2d-plugins." +
                                                   hashlib.sha256(content).hexdigest()), content)
        install(index, updated_index, index_mode)
    installed = []
    try:
        smoke = ("set -e\n" + env + "\nexport AMENT_PREFIX_PATH=" + shlex.quote(package) +
                 '"${AMENT_PREFIX_PATH:+:$AMENT_PREFIX_PATH}"\n' + shlex.quote(remote_path(build, "check_lumina_plugin")))
        loaded = execute_capture(board.client, "bash --noprofile --norc -c " + shlex.quote(smoke), timeout=15)
        if loaded["exit_code"] != 0:
            raise RuntimeError("原厂插件加载预检未通过：" + (loaded["stdout"] + loaded["stderr"])[-3000:])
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
        if updated_index != content:
            install(index, content, index_mode)
        raise
    return records


def configure_upper_peer(brain, motion):
    """Install an internal SSH-only endpoint without handing a board the user's SSH password."""
    brain_host, motion_host = "10.1.1.101", "10.1.1.100"  # Verified robot-internal interface.
    tag = b"lumina-brain-upper-peer"
    unit = "lumina-upper-peer.service"

    def shell(board, script):
        result = execute_capture(board.client, "bash --noprofile --norc -c " + shlex.quote(script), timeout=25)
        if result["exit_code"]:
            raise RuntimeError(result["stderr"].strip() or "板间上肢入口安装失败")

    def read(board, path):
        try:
            with board.sftp.open(path, "rb") as file:
                return file.read()
        except FileNotFoundError:
            return b""

    def put(board, path, body, mode=0o600):
        if read(board, path) == body:
            return False
        temporary = f"{path}.{uuid4().hex}.partial"
        try:
            with board.sftp.open(temporary, "wxb") as file:
                file.write(body)
            board.sftp.chmod(temporary, mode)
            board.sftp.posix_rename(temporary, path)
        finally:
            try:
                board.sftp.remove(temporary)
            except FileNotFoundError:
                pass
        return True

    private_key = shlex.quote(remote_path(brain.base, "upper-peer-key"))
    shell(brain, f"umask 077; test -s {private_key} || ssh-keygen -q -t ed25519 -N '' "
                 f"-C {tag.decode()} -f {private_key}")
    public_key = read(brain, remote_path(brain.base, "upper-peer-key.pub")).strip()
    if not public_key.startswith(b"ssh-ed25519 ") or not public_key.endswith(b" " + tag):
        raise RuntimeError("大脑板板间公钥格式错误")
    transport = motion.client.get_transport()
    host_key = transport.get_remote_server_key()
    put(brain, remote_path(brain.base, "upper-peer-known-hosts"),
        f"{motion_host} {host_key.get_name()} {host_key.get_base64()}\n".encode())
    put(brain, remote_path(brain.base, "upper-peer-client.json"),
        json.dumps({"target": f"{transport.get_username()}@{motion_host}"}).encode())

    home = motion.sftp.normalize(".")
    ssh_dir = remote_path(home, ".ssh")
    unit_dir = remote_path(home, ".config", "systemd", "user")
    shell(motion, "umask 077; mkdir -p " + shlex.join([ssh_dir, unit_dir, remote_path(motion.base, "runs")]))
    gateway = remote_path(motion.base, "upper-peer-gate.sh")
    launcher = remote_path(motion.base, "upper-peer-server.sh")
    gate = shlex.join(["python3", remote_path(motion.release, "tools", "t1_upper_peer_gate.py"),
                       remote_path(motion.base, "upper-peer.sock")])
    put(motion, gateway, ("#!/bin/bash\nexec " + gate + "\n").encode(), 0o700)
    changed = put(motion, launcher,
                  ("#!/bin/bash\nexec " + motion.command(["upper-peer-server"]) + "\n").encode(), 0o700)
    changed |= put(motion, remote_path(unit_dir, unit),
                   ("[Unit]\nDescription=Lumina upper control peer\n"
                    "[Service]\nType=notify\nUMask=0077\nRestart=on-failure\n"
                    f"ExecStart=/bin/bash {json.dumps(launcher)}\n"
                    "[Install]\nWantedBy=default.target\n").encode())
    authorized_path = remote_path(ssh_dir, "authorized_keys")
    preserved = [line for line in read(motion, authorized_path).splitlines() if not line.endswith(b" " + tag)]
    authorized = (f'restrict,from="{brain_host}",command="/bin/bash {gateway}" '.encode() + public_key)
    put(motion, authorized_path, b"\n".join([*preserved, authorized]) + b"\n")

    lock = shlex.quote(remote_path(motion.base, "runs", ".motion.lock"))
    if not changed:
        probe_pid = execute_capture(
            motion.client,
            "bash --noprofile --norc -c " + shlex.quote(
                f"pid=$(systemctl --user show -p MainPID --value {unit} 2>/dev/null || echo 0); "
                "[ \"$pid\" -gt 0 ] 2>/dev/null && tr '\\0' ' ' < /proc/\"$pid\"/cmdline 2>/dev/null || true"),
            timeout=10,
        )
        running_cmd = probe_pid["stdout"] if probe_pid["exit_code"] == 0 else ""
        changed = motion.release not in running_cmd
    if changed:
        shell(motion, f"flock -n {lock} bash -c " + shlex.quote(
            f"set -e; systemctl --user daemon-reload; systemctl --user enable {unit}; systemctl --user restart {unit}"))
    else:
        shell(motion, f"systemctl --user enable --now {unit}")
    receipt = brain.run(["upper-peer-probe"], timeout=20)
    if receipt != {"status": "ready", "motion_commands_sent": False}:
        raise RuntimeError("新板间上肢入口未通过只读握手")
    return receipt


def deploy_direct_control(*, dynamic_keepout=False):
    with TeachingConnection() as connection:
        receipts = {}
        motion = connection.motion_board()
        for role, board in (("brain", connection.brain), ("motion_control", motion)):
            check = board.run(["control-check"])
            if check.get("status") != "ready" or check.get("motion_commands_sent") is not False:
                raise RuntimeError(f"{role} 的板端控制入口未通过导入检查")
            receipts[role] = {"release": posixpath.basename(board.release), "check": check}
        if receipts['brain']['release'] != receipts['motion_control']['release']:
            raise RuntimeError('两块板的发布版本不一致')
        upper_peer = configure_upper_peer(connection.brain, motion)
        keepout = configure_factory_keepout(connection.brain) if dynamic_keepout else None
        # The factory image can report a disabled unit file even when the user
        # manager has loaded its default.target.wants link (including legacy installs).
        wants = execute_capture(connection.brain.client, "systemctl --user show default.target -p Wants --value",
                                timeout=5)
        if wants["exit_code"] != 0:
            raise RuntimeError(wants["stderr"].strip() or "无法读取大脑板开机目标")
        if {"lumina-site-map.timer", "lumina-site-map.service"}.intersection(wants["stdout"].split()):
            boot = connection.brain.run(["site-map", "enable-boot"])
            if boot.get("status") != "enabled":
                raise RuntimeError("大脑板未确认刷新开机地图服务")
            receipts["brain"]["site_map_boot"] = boot
    result = {"status": "deployed", "boards": receipts, "upper_peer": upper_peer}
    if keepout is not None:
        result["factory_keepout_profiles"] = keepout
        result["factory_keepout_runtime_verified"] = False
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
            folder.mkdir(parents=True, exist_ok=True)
            launch = {"run_id": session, "operation": "learn", "video": video, "cue": args.cue, "notes": args.notes}
            result = relay_request(folder, session, {"action": "start", "launch": launch},
                                   ROOT / "tools/t1_dialogue_remote.py")
            if result["status"] in ("launched", "attached"):
                remember_pending_dialogue({"run_id": session, "operation": "learning", "cue": args.cue})
                result.update(status="awaiting_codex", run_id=session, windows_run=str(folder))
        print(json.dumps(result, ensure_ascii=False))
        return int(result["status"] in ("blocked", "failed", "relay_error"))
    key = None
    client, gateway = brain_connection()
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
