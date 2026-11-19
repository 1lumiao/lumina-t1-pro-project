"""Reuse a pinned SSH channel and a board-side ROS subscriber for web acquisition."""

import hashlib
import json
import shlex
import time
from types import SimpleNamespace

from collect_t1_rgbd import STREAM_HEADER
from ssh_readonly import DEFAULT_STORE, ROOT, connect_target, save
from ssh_rgbd_capture import FACTORY_DDS, verified_inventory_target
from lumina.platform.ssh_delivery import SETUP_FILES, validate_run_id


class CalibrationStream:
    def __init__(self):
        self.client = self.gateway = self.channel = None

    def close(self):
        for connection in (self.channel, self.client, self.gateway):
            if connection is not None:
                connection.close()
        self.client = self.gateway = self.channel = None

    def _open(self, inventory):
        self.close()
        previous, target = verified_inventory_target(inventory, "brain")
        args = SimpleNamespace(credentials=DEFAULT_STORE, board="brain",
                               via_motion_control=previous.get("via_motion_control", False))
        self.client, self.gateway = connect_target(args, target)
        transport = self.client.get_transport()
        self.channel = transport.open_session(timeout=6)
        source = (ROOT / "tools/collect_t1_rgbd.py").read_bytes()
        self.source_sha256 = hashlib.sha256(source).hexdigest()
        setup = " && ".join("source " + shlex.quote(path) + " >/dev/null 2>&1" for path in SETUP_FILES)
        remote = (setup + f" && export FASTRTPS_DEFAULT_PROFILES_FILE={shlex.quote(FACTORY_DDS)} ROS_LOCALHOST_ONLY=0"
                  + " && exec python3 -u -c " + shlex.quote(source.decode()) + " --stream")
        self.channel.exec_command("bash --noprofile --norc -c " + shlex.quote(remote))

    def _read(self, size, deadline):
        content = bytearray()
        while len(content) < size:
            if self.channel.recv_stderr_ready():
                self.channel.recv_stderr(32768)
            if self.channel.recv_ready():
                content.extend(self.channel.recv(min(size - len(content), 131072)))
            elif self.channel.exit_status_ready() or self.channel.closed:
                raise EOFError("相机采集连接已关闭")
            else:
                time.sleep(0.006)
            if time.monotonic() >= deadline:
                raise TimeoutError("等待相机数据超时")
        return bytes(content)

    def capture(self, inventory_run, run_id, board, factory_dds=False, *, calibration=False, local_output=None):
        validate_run_id(run_id)
        if board != "brain" or not factory_dds or not calibration or local_output is None:
            raise ValueError("stream capture is limited to the factory brain-board calibration path")
        folder = local_output.resolve()
        runs = (ROOT / "runs").resolve()
        if folder == runs or not folder.is_relative_to(runs):
            raise ValueError("capture output must be under runs")
        folder.mkdir(parents=True, exist_ok=False)
        started = time.monotonic()
        receipt = {"board": board, "parent_inventory_run": inventory_run, "motion_commands_sent": False,
                   "transport": "persistent_ssh", "files": {}, "exit_code": 1}
        try:
            warm = self.channel is not None and not self.channel.closed and not self.channel.exit_status_ready()
            if not warm:
                self._open(inventory_run)
            receipt.update(reused_ssh_channel=warm, collector_sha256=self.source_sha256)
            self.channel.sendall(b"sample\n")
            deadline = time.monotonic() + (5 if warm else 9)
            magic, meta_bytes, image_bytes, cloud_bytes = STREAM_HEADER.unpack(self._read(STREAM_HEADER.size, deadline))
            if (magic != b"LMC1" or not 0 < meta_bytes <= 128 * 1024
                    or max(image_bytes, cloud_bytes) > 4 * 1024 * 1024):
                raise ValueError("采集流帧头无效")
            raw = self._read(meta_bytes, deadline)
            meta = json.loads(raw)
            members = {"capture.json": raw}
            if image_bytes and cloud_bytes and meta.get("status") == "paired_without_tf":
                for name, size in (("image.bin", image_bytes), ("cloud.bin", cloud_bytes)):
                    binary = self._read(size, deadline)
                    if hashlib.sha256(binary).hexdigest() != meta["sha256"][name]:
                        raise ValueError("采集流文件校验失败")
                    members[name] = binary
            elif image_bytes or cloud_bytes:
                raise ValueError("采集流缺少配对数据")
            for name, binary in members.items():
                (folder / name).write_bytes(binary)
                receipt["files"][name] = {"bytes": len(binary), "sha256": hashlib.sha256(binary).hexdigest()}
            if len(members) == 3:
                receipt["exit_code"] = 0
        except Exception as error:
            receipt["error_type"] = type(error).__name__
            self.close()
        finally:
            receipt["capture_ms"] = round((time.monotonic() - started) * 1000, 1)
            save(folder / "transfer.json", receipt)
        return receipt
