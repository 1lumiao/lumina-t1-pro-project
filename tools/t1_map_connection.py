"""SSH connection, streaming map preview, and costmap layer helpers for the T1 map workbench."""

from dataclasses import dataclass, field
import io
import json
from pathlib import Path
import shutil
import stat
import sys
import tempfile
import time

from paramiko import SSHException
from PIL import Image

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT / "src") not in sys.path:
    sys.path.insert(0, str(ROOT / "src"))

from lumina.t1_map_workspace import (
    MAX_PREVIEW_METADATA, MAX_PREVIEW_PNG, PREVIEW_HEADER, PREVIEW_MAGIC, Geometry,
    digest, encode, safe_native_member, stream_digest,
)
from t1_agent_remote import TeachingConnection, remote_path


STORE = ROOT / "data/maps/workbench/maps.sqlite3"
ACTIVE_NAVIGATION = STORE.with_name("active-navigation.json")
NAVIGATION_ACTIONS = ("navigation-start", "navigation-status", "navigation-stop")
RECONNECT_INITIAL_S = 2
RECONNECT_MAX_S = 30
IDLE_STATUS_INTERVAL_S = 10
POSE_DISPLAY_TIMEOUT_S = 4
COSTMAP_VIEWS = {"工作台地图": "map", "全局代价图": "global", "局部代价图": "local"}
COSTMAP_LEGEND = "黄橙 代价升高 · 红 阻挡 · 灰 原厂未知 · 虚线 原厂覆盖范围。无颜色处显示底图。"
GRID_TOOLS = {"查看 / 导航": None, "添加占用": 100, "清除占用": 0}


def align_costmap_layer(body, source, target, width, height):
    def convert(x, y):
        u, v = target.world(x * target.width/width, target.height - y * target.height/height)
        col, row = source.pixel(u, v)
        return col, source.height - row

    x0, y0 = convert(0, 0)
    xx, yx = convert(1, 0)
    xy, yy = convert(0, 1)
    affine = (xx-x0, xy-x0, x0, yx-y0, yy-y0, y0)
    with Image.open(io.BytesIO(body)) as image:
        return image.transform((width, height), Image.Transform.AFFINE, affine, Image.Resampling.NEAREST)


def summarize_edit_readback(readback):
    raw = {int(value): count for value, count in readback['costs'].items()}
    counts = (('空地', raw.get(0, 0)), ('膨胀代价', sum(count for value, count in raw.items() if 0 < value < 253)),
              ('253 阻挡', raw.get(253, 0)), ('254 占用', raw.get(254, 0)),
              ('未知', raw.get(255, 0)), ('未覆盖', readback['outside']))
    return '、'.join(f'{count} 格{label}' for label, count in counts if count)


class MapDisconnected(RuntimeError):
    pass


class MapStreamInterrupted(RuntimeError):
    pass


class MapSamplePending(RuntimeError):
    """The active stream has a response in flight that can still be read."""


class MapNavigationRequestError(RuntimeError):
    pass


class MapConnection:
    """Reuse the pinned SSH route and one release across observation requests."""

    def __init__(self, connection_factory=TeachingConnection):
        self.connection_factory = connection_factory
        self.connection = None
        self.preview_channel = None
        self.preview_session = None
        self.preview_failures = 0
        self.preview_buffer = bytearray()
        self.preview_requested_at = None
        self.preview_keepout = None
        self.preview_costmap = "map"

    def close_preview(self):
        if self.preview_channel is not None:
            self.preview_channel.close()
        self.preview_channel = self.preview_session = None
        self.preview_buffer.clear()
        self.preview_requested_at = None
        self.preview_keepout = None
        self.preview_costmap = "map"

    def close(self):
        self.close_preview()
        self.preview_failures = 0
        if self.connection:
            self.connection.close()
            self.connection = None

    def connect(self):
        if self.connection is None:
            connection = self.connection_factory()
            try:
                connection.__enter__()
            except (SSHException, OSError, EOFError) as error:
                detail = str(error).strip() or type(error).__name__
                raise MapDisconnected(f"连接元仔未完成：{detail}") from error
            self.connection = connection
        return self.connection.brain

    def call(self, action, *, on_event=None, **payload):
        if action in NAVIGATION_ACTIONS:
            return self.navigation_request(action, **payload)
        brain = self.connect()
        try:
            if action in ("pose", "preview"):
                if action == "preview":
                    result = self.preview(brain, payload["session"], costmap_view=payload.get("costmap_view", "map"))
                else:
                    keepout = payload.pop("keepout", None)
                    costmap = payload.pop("costmap_view", None)
                    command = ["site-map-pose-stream", encode(payload)]
                    options = {}
                    if keepout is not None:
                        options["keepout"] = keepout
                    if costmap is not None:
                        options["costmap_view"] = costmap
                    result = self.preview_sample(brain, command, **options)
                self.preview_failures = 0
                return result
            self.close_preview()
            if action == "recover-camera":
                return brain.run(["camera-ready"], timeout=240, on_event=on_event)
            timeout = {"start": 150, "status": 15}.get(action, 110)
            result = brain.run(["site-map", action, "--payload", encode(payload)],
                               timeout=timeout, on_event=on_event)
            files = []
            for key, limit in (("native", 512), ("png", 32), ("image", 32)):
                if key not in result:
                    continue
                item = result[key]
                name = item["file"]
                if len(name) != 36 or not name.endswith(".bin") or not all(c in "0123456789abcdef" for c in name[:-4]):
                    raise ValueError("板端地图文件名无效")
                path = remote_path(brain.base, "data/maps/workbench/exports", name)
                attrs = brain.sftp.lstat(path)
                if not stat.S_ISREG(attrs.st_mode) or not 0 < attrs.st_size == item["size"] <= limit * 1024**2:
                    raise ValueError("板端地图文件大小或类型无效")
                with brain.sftp.open(path, "rb") as stream:
                    result[key] = stream.read(attrs.st_size + 1)
                if len(result[key]) != attrs.st_size or digest(result[key]) != item["sha256"]:
                    raise ValueError("地图文件传输校验失败")
                files.append(name)
            if files:
                try:
                    brain.run(["site-map", "fetch-cleanup", "--payload", encode({"files": files})], timeout=5)
                except (OSError, RuntimeError):
                    pass
            if "native_source" in result:
                result["native"] = self.download_native(brain, result, on_event)
            return result
        except MapSamplePending:
            raise
        except Exception as error:
            transport = brain.client.get_transport()
            active = transport is not None and transport.is_active()
            if (action in ("pose", "preview") and active
                    and isinstance(error, (MapStreamInterrupted, TimeoutError, SSHException, EOFError))):
                self.close_preview()
                self.preview_failures += 1
                detail = str(error) or type(error).__name__
                if self.preview_failures == 1:
                    raise MapStreamInterrupted(detail) from error
                self.close()
                raise MapDisconnected(f"地图数据流重建失败 · {detail}") from error
            disconnected = (not active or isinstance(error, (SSHException, EOFError))
                            or (action == "status" and isinstance(error, OSError)))
            if disconnected:
                self.close()
                detail = str(error).strip() or type(error).__name__
                raise MapDisconnected(f"SSH 会话中断：{detail}") from error
            raise

    def navigation_request(self, action, *, session, goal=None):
        connection = self.connection
        if connection is None:
            raise MapNavigationRequestError("等待地图 SSH 会话恢复")
        brain = connection.brain
        try:
            if action == "navigation-start":
                return brain.run(["site-navigate", session, "--detach", "--payload", encode(goal)],
                                 timeout=20, checked=False)
            if action == "navigation-stop":
                return brain.run(["cancel", session], timeout=10)
            result = brain.run(["run-status", session], timeout=10)
            if result["status"] == "not_found":
                # Fence a late launch after an interrupted SSH reply.
                brain.run(["cancel", session], timeout=10)
            return result
        except (OSError, EOFError, RuntimeError, SSHException) as error:
            raise MapNavigationRequestError(str(error) or type(error).__name__) from error

    def navigation_snapshot(self, session):
        """Read an existing run on the current SSH connection without fencing it."""
        connection = self.connection
        if connection is None:
            raise MapNavigationRequestError("等待地图 SSH 会话")
        try:
            return connection.brain.run(["run-status", session], timeout=4)
        except (OSError, EOFError, RuntimeError, SSHException) as error:
            raise MapNavigationRequestError(str(error) or type(error).__name__) from error

    def download_native(self, brain, result, on_event):
        metadata = result["metadata"]
        root = result["native_source"]
        if root != "/robot/data/keyinfo/MapManagerModule/" + metadata["map_id"]:
            raise ValueError("原厂地图文件路径与 ID 不一致")
        hashes, sizes = metadata["native_files"], metadata["native_sizes"]
        if set(hashes) != set(sizes) or not hashes or any(not safe_native_member(name) for name in hashes):
            raise ValueError("原厂地图文件清单无效")
        STORE.parent.mkdir(parents=True, exist_ok=True)
        staging = Path(tempfile.mkdtemp(prefix=".native-download-", dir=STORE.parent))
        total = sum(sizes.values())
        transferred = 0
        last_report = 0.

        def report(sent, size):
            nonlocal last_report
            now = time.monotonic()
            if on_event and (sent == size or now-last_report >= .4):
                on_event({"event": "site_map_progress",
                          "detail": f"正在补备份原厂定位数据 · {(transferred+sent)/1e6:.0f}/{total/1e6:.0f} MB"})
                last_report = now

        try:
            for name, size in sizes.items():
                remote = remote_path(root, name)
                info = brain.sftp.lstat(remote)
                if not stat.S_ISREG(info.st_mode) or info.st_size != size:
                    raise ValueError(f"原厂文件大小或类型已变化：{name}")
                local = staging / name
                local.parent.mkdir(parents=True, exist_ok=True)
                brain.sftp.get(remote, str(local), callback=report)
                with local.open("rb") as body:
                    if stream_digest(body) != hashes[name]:
                        raise ValueError(f"原厂地图文件传输校验失败：{name}")
                transferred += size
            return staging
        except BaseException:
            shutil.rmtree(staging)
            raise

    def preview(self, brain, session, *, costmap_view="map"):
        return self.preview_sample(brain, ["site-map-preview-stream", session], costmap_view=costmap_view)

    def preview_sample(self, brain, command, *, keepout=None, costmap_view=None):
        channel = self.preview_channel
        if channel is None or channel.closed or channel.exit_status_ready() or self.preview_session != command:
            self.close_preview()
            channel = brain.client.get_transport().open_session(timeout=6)
            self.preview_channel, self.preview_session = channel, command
            channel.settimeout(5)
            channel.exec_command(brain.command(command))
        if self.preview_requested_at is None:
            if keepout is not None and keepout != self.preview_keepout:
                packet = ("keepout " + encode(keepout) + "\n").encode("utf-8")
                if len(packet) > MAX_PREVIEW_METADATA:
                    raise ValueError("实时禁行图超过工作台数据帧上限")
                channel.sendall(packet)
                self.preview_keepout = keepout
            elif costmap_view is not None and costmap_view != self.preview_costmap:
                if costmap_view not in COSTMAP_VIEWS.values():
                    raise ValueError("未知原厂代价图")
                channel.sendall(f"costmap {costmap_view}\n".encode("ascii"))
                self.preview_costmap = costmap_view
            else:
                channel.sendall(b"sample\n")
            self.preview_requested_at = time.monotonic()
        deadline = time.monotonic() + 5
        stderr = bytearray()
        data = self.preview_buffer
        size = PREVIEW_HEADER.size
        metadata_size = png_size = None
        while True:
            if metadata_size is None and len(data) >= PREVIEW_HEADER.size:
                magic, metadata_size, png_size = PREVIEW_HEADER.unpack(data[:PREVIEW_HEADER.size])
                if magic != PREVIEW_MAGIC or not 0 < metadata_size <= MAX_PREVIEW_METADATA or png_size > MAX_PREVIEW_PNG:
                    self.close_preview()
                    raise ValueError("板端扫描预览数据无效")
                size += metadata_size + png_size
            if len(data) == size and metadata_size is not None:
                break
            if channel.recv_stderr_ready():
                stderr.extend(channel.recv_stderr(32768))
                del stderr[:-4096]
            if channel.recv_ready():
                data.extend(channel.recv(min(size-len(data), 131072)))
                continue
            if channel.closed or channel.exit_status_ready():
                raise MapStreamInterrupted(stderr.decode("utf-8", errors="replace").strip()[-1200:]
                                           or "板端地图数据流已关闭")
            now = time.monotonic()
            if now - self.preview_requested_at >= 20:
                raise TimeoutError("等待板端地图状态超时")
            if now >= deadline:
                raise MapSamplePending("地图数据延迟 · 正在等待当前帧")
            time.sleep(.008)
        metadata_end = PREVIEW_HEADER.size + metadata_size
        result = json.loads(data[PREVIEW_HEADER.size:metadata_end])
        if png_size:
            result["preview"] = bytes(data[metadata_end:])
        result["stream_timing"] = {"request_ms": round((time.monotonic()-self.preview_requested_at)*1000, 1),
                                   "response_bytes": len(data)}
        self.preview_requested_at = None
        self.preview_buffer.clear()
        return result


@dataclass
class GridStroke:
    geometry: Geometry
    display: tuple
    layer: str
    value: int
    cells: set = field(default_factory=set)
    last_cell: tuple | None = None


@dataclass
class MapRefresh:
    identity: tuple
    version: str
    clicked_ns: int
    observations: int = 0
    first_stamp_ns: int = 0
    last_stamp_ns: int = 0
    scope: str = "global"
    scope_started: float = field(default_factory=time.monotonic)

    def next_scope(self, now):
        self.scope = "local" if self.scope == "global" else "global"
        self.scope_started = now
