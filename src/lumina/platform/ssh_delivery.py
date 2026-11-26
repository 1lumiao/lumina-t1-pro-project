"""Windows-side, explicit SSH delivery for the bounded read-only collector."""
from __future__ import annotations

import base64
import hashlib
import hmac
import io
import json
import posixpath
import re
import shlex
import stat
import threading
import time
import zipfile
from pathlib import Path, PurePosixPath

from .credentials import read_store


SOURCE_FILES = {
    "src/lumina/__init__.py", "src/lumina/platform/__init__.py",
    "src/lumina/platform/capture.py", "src/lumina/platform/localization.py",
    "src/lumina/platform/ros_capture.py", "tools/collect_platform_readonly.py",
    "tools/check_localization_record.py", "configs/readonly_capture.json", "docs/READONLY_CAPTURE.md",
}
SETUP_FILES = ("/opt/ros/humble/setup.bash", "/robot/software/interface/setup.bash")
OUTPUT_FILES = {"metadata.json", "profile.json", "expected-map.json", "graph.json", "interfaces.json",
                "latest-messages.json", "current-map-query.json", "checks.json"}


def validate_run_id(value):
    if not isinstance(value, str) or not re.fullmatch(r"[A-Za-z0-9][A-Za-z0-9_-]{0,79}", value):
        raise ValueError("Run ID must contain only letters, numbers, underscores or hyphens")


def target_info(store_path, board):
    if board not in ("brain", "motion_control"):
        raise ValueError("Unknown board role")
    entry = read_store(store_path)["boards"].get(board)
    if not isinstance(entry, dict):
        raise ValueError(f"尚未配置板卡 {board}，见 docs/WINDOWS_SSH.md")
    result = {"board": board, "username": entry.get("username"), "host": entry.get("host"),
              "port": entry.get("port", 22), "host_key_sha256": entry.get("host_key_sha256"),
              "ros_setup": entry.get("ros_setup", list(SETUP_FILES))}
    blockers = []
    if result["username"] != "run":
        blockers.append("unexpected_username")
    host = result["host"]
    if not isinstance(host, str) or not host or not re.fullmatch(r"[A-Za-z0-9][A-Za-z0-9_.:-]{0,252}", host):
        blockers.append("host_not_configured_or_invalid")
    if type(result["port"]) is not int or not 1 <= result["port"] <= 65535:
        blockers.append("invalid_port")
    pin = result["host_key_sha256"]
    if not isinstance(pin, str) or not re.fullmatch(r"SHA256:[A-Za-z0-9+/]{43}", pin):
        blockers.append("verified_host_fingerprint_missing")
    if result["ros_setup"] != list(SETUP_FILES):
        blockers.append("unreviewed_ros_setup")
    if "via_motion_control" in entry:
        result["via_motion_control"] = entry["via_motion_control"]
        if board != "brain" or type(result["via_motion_control"]) is not bool:
            blockers.append("invalid_board_route")
    result["blockers"] = blockers
    return result


def validate_bundle(package, expected_sha256):
    """A manifest alone is not trusted: first match the independently saved ZIP hash."""
    content = package if isinstance(package, bytes) else Path(package).read_bytes()
    if len(content) > 10 * 1024 * 1024 or hashlib.sha256(content).hexdigest() != expected_sha256:
        raise ValueError("Bundle SHA256 or size check failed")
    members = {}
    with zipfile.ZipFile(io.BytesIO(content)) as archive:
        if len(archive.infolist()) != len(SOURCE_FILES) + 1:
            raise ValueError("Unexpected bundle member count")
        names = archive.namelist()
        allowed = {"lumina-readonly/" + name for name in SOURCE_FILES} | {"lumina-readonly/bundle-manifest.json"}
        if len(names) != len(set(names)) or set(names) != allowed:
            raise ValueError("Unreviewed bundle paths")
        if sum(entry.file_size for entry in archive.infolist()) > 20 * 1024 * 1024:
            raise ValueError("Unpacked bundle too large")
        for entry in archive.infolist():
            if stat.S_ISLNK(entry.external_attr >> 16):
                raise ValueError("Bundle links are not allowed")
        manifest = json.loads(archive.read("lumina-readonly/bundle-manifest.json"))
        entries = manifest.get("files", [])
        if len(entries) != len(SOURCE_FILES) or {entry["path"] for entry in entries} != SOURCE_FILES:
            raise ValueError("Bundle manifest does not match source whitelist")
        for entry in entries:
            body = archive.read("lumina-readonly/" + entry["path"])
            if hashlib.sha256(body).hexdigest() != entry["sha256"] or len(body) != entry["bytes"]:
                raise ValueError("Bundle member integrity check failed")
            members[entry["path"]] = body
    return members


def command_for(remote_directory, board, mode, expected_map=False, duration=8.0):
    if board not in ("brain", "motion_control") or mode not in ("inventory", "localization"):
        raise ValueError("Unknown collection board or mode")
    if not isinstance(duration, (int, float)) or not 3 <= duration <= 30:
        raise ValueError("Capture duration must be 3–30 seconds")
    if mode == "localization" and not expected_map:
        raise ValueError("Localization needs independent expected-map input")
    path = PurePosixPath(remote_directory)
    if not path.is_absolute() or ".." in path.parts or "\n" in str(path):
        raise ValueError("Invalid remote working directory")
    args = ["python3", "tools/collect_platform_readonly.py", mode, "--board", board,
            "--output", "capture", "--duration", str(duration)]
    if expected_map:
        args += ["--expected-map", "input/expected-map.json"]
    lines = ["set -e", "umask 077"]
    for setup in SETUP_FILES:
        quoted = shlex.quote(setup)
        lines += [f"test -f {quoted} || exit 20", f"source {quoted} >/dev/null 2>&1"]
    lines += ["cd " + shlex.quote(str(path)), "exec " + shlex.join(args)]
    return "bash --noprofile --norc -c " + shlex.quote("\n".join(lines))


def connect_pinned(target, login, client_factory=None, *, sock=None, compress=False):
    import paramiko

    class PinnedPolicy(paramiko.MissingHostKeyPolicy):
        def missing_host_key(self, client, hostname, key):
            actual = "SHA256:" + base64.b64encode(hashlib.sha256(key.asbytes()).digest()).decode().rstrip("=")
            if not hmac.compare_digest(actual, target["host_key_sha256"]):
                raise paramiko.SSHException("Host fingerprint does not match the configured board")

    if target.get("blockers"):
        raise ValueError("Target configuration is incomplete")
    client = (client_factory or paramiko.SSHClient)()
    client.set_missing_host_key_policy(PinnedPolicy())
    try:
        transport = {"sock": sock} if sock is not None else {}
        client.connect(hostname=target["host"], port=target["port"], username=login.username,
                       password=login.password, timeout=10, banner_timeout=10, auth_timeout=10,
                       allow_agent=False, look_for_keys=False, compress=compress, **transport)
        return client
    except Exception:
        client.close()
        raise


def _directory(sftp, path):
    try:
        info = sftp.lstat(path)
    except OSError as error:
        if getattr(error, "errno", None) != 2:
            raise
        sftp.mkdir(path, mode=0o700)
        info = sftp.lstat(path)
    if not stat.S_ISDIR(info.st_mode) or stat.S_ISLNK(info.st_mode):
        raise ValueError("Remote application path is not an ordinary directory")


def upload_sources(sftp, run_id, board, package_sha256, members, expected_map=None, on_directory=None):
    validate_run_id(run_id)
    if board not in ("brain", "motion_control"):
        raise ValueError("Unknown board")
    if set(members) != SOURCE_FILES or not re.fullmatch(r"[0-9a-f]{64}", package_sha256):
        raise ValueError("Upload requires a verified collector bundle")
    home = sftp.normalize(".")
    if not PurePosixPath(home).is_absolute() or ".." in PurePosixPath(home).parts:
        raise ValueError("Could not establish the account home directory")
    root = posixpath.join(home, ".lumina-readonly")
    _directory(sftp, root)
    destination = posixpath.join(root, f"{run_id}-{board}-{package_sha256[:12]}")
    # Exclusive run directory: no replacement of old apps or capture data.
    sftp.mkdir(destination, mode=0o700)
    if on_directory is not None:
        on_directory(destination)
    files = dict(members)
    if expected_map is not None:
        files["input/expected-map.json"] = (json.dumps(expected_map, allow_nan=False) + "\n").encode()
    files["deployment.json"] = (json.dumps({"run_id": run_id, "board": board, "bundle_sha256": package_sha256,
                                           "motion_commands_sent": False}, sort_keys=True) + "\n").encode()
    for relative, body in sorted(files.items()):
        path = PurePosixPath(relative)
        if path.is_absolute() or ".." in path.parts:
            raise ValueError("Unsafe upload path")
        directory = destination
        for part in path.parent.parts:
            directory = posixpath.join(directory, part)
            _directory(sftp, directory)
        remote_path = posixpath.join(destination, relative)
        # Paramiko 2.x needs 'w' for WRITE in addition to 'x' for exclusive create.
        with sftp.open(remote_path, "wxb") as stream:
            stream.write(body)
        with sftp.open(remote_path, "rb") as stream:
            remote = stream.read(len(body) + 1)
        if hashlib.sha256(remote).digest() != hashlib.sha256(body).digest():
            raise ValueError("Uploaded file differs from the verified bundle")
    return destination


def channel_handshake(channel, request, timeout, description):
    """Paramiko's channel-request acknowledgement ignores the channel read timeout."""
    expired = threading.Event()

    def expire():
        expired.set()
        channel.close()

    timer = threading.Timer(timeout, expire)
    timer.daemon = True
    timer.start()
    try:
        result = request()
    except Exception as error:
        if expired.is_set():
            raise TimeoutError(description) from error
        raise
    finally:
        timer.cancel()
    if expired.is_set():
        raise TimeoutError(description)
    return result


def execute_capture(client, command, timeout=120.0, *, input_text=None, stdout_chunk=None,
                    bounded_handshake=False):
    if bounded_handshake:
        channel = client.get_transport().open_session(timeout=10)
        channel.settimeout(10)
        try:
            channel_handshake(channel, lambda: channel.exec_command(command), 10, "板端命令受理回执未收到")
            stdin = channel.makefile_stdin("wb")
        except Exception:
            channel.close()
            raise
    else:
        stdin, stdout, _ = client.exec_command(command, get_pty=False, timeout=10)
        channel = stdout.channel
    if input_text is not None:
        stdin.write(input_text)
        stdin.flush()
    stdin.close()
    output = bytearray()
    errors = bytearray()
    deadline = time.monotonic() + timeout if timeout is not None else None
    while True:
        if channel.recv_ready():
            chunk = channel.recv(32768)
            output.extend(chunk)
            if stdout_chunk is not None:
                stdout_chunk(chunk)
        if channel.recv_stderr_ready():
            errors.extend(channel.recv_stderr(32768))
        if len(output) + len(errors) > 1024 * 1024:
            channel.close()
            raise RuntimeError("Collector console output exceeded its bound")
        if channel.exit_status_ready() and not channel.recv_ready() and not channel.recv_stderr_ready():
            return {"exit_code": channel.recv_exit_status(), "stdout": output.decode("utf-8", errors="replace"),
                    "stderr": errors.decode("utf-8", errors="replace")}
        if deadline is not None and time.monotonic() >= deadline:
            channel.close()
            raise TimeoutError("Remote completion unknown; retrieve existing results before considering another run")
        time.sleep(0.02)


def download_capture(sftp, remote_directory, local_directory):
    """Fetch flat collector output; refuse links, unexpected names and overwrites."""
    destination = Path(local_directory).resolve()
    destination.mkdir(parents=True, exist_ok=True)
    remote = posixpath.join(remote_directory, "capture")
    entries = sftp.listdir_attr(remote)
    if len(entries) > 64:
        raise ValueError("Unexpected result file count")
    total = 0
    manifest = []
    for entry in entries:
        name = entry.filename
        allowed = (name in OUTPUT_FILES or re.fullmatch(r"interface-[A-Za-z0-9_]+\.txt", name)
                   or re.fullmatch(r"localization-[0-9]{3}\.json", name))
        if not allowed or not stat.S_ISREG(entry.st_mode) or stat.S_ISLNK(entry.st_mode):
            raise ValueError("Unexpected capture member")
        if not 0 <= entry.st_size <= 32 * 1024 * 1024:
            raise ValueError("Capture member too large")
        total += entry.st_size
        if total > 256 * 1024 * 1024:
            raise ValueError("Capture exceeds total transfer limit")
        with sftp.open(posixpath.join(remote, name), "rb") as stream:
            body = stream.read(32 * 1024 * 1024 + 1)
        if len(body) != entry.st_size:
            raise ValueError("Capture changed while being retrieved")
        path = destination / name
        if path.is_symlink():
            raise ValueError("Local capture path must not be a link")
        if path.exists() and path.read_bytes() != body:
            raise ValueError("Refusing to overwrite different local capture data")
        path.write_bytes(body)
        manifest.append({"path": name, "sha256": hashlib.sha256(body).hexdigest(), "bytes": len(body)})
    return manifest
