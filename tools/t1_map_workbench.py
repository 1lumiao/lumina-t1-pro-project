"""Windows workbench for independent T1 Pro site maps."""

from dataclasses import dataclass, field
import io
import math
import json
from pathlib import Path
import queue
import stat
import sys
import tempfile
import shutil
import threading
import time
import tkinter as tk
from tkinter import filedialog, messagebox, simpledialog, ttk
from uuid import uuid4
from weakref import WeakSet

from paramiko import SSHException
from PIL import Image, ImageTk

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))

from lumina.t1_map_extension import (GridExtension, PoseGate, PoseSample, covering_grid, live_keepout_mask, registered_layout,
                                     render_saved_layout, same_pose_solution, static_clear_mask)
from lumina.t1_map_navigation import RADIUS_CONFIG
from lumina.t1_map_workspace import (
    MAX_PREVIEW_METADATA, MAX_PREVIEW_PNG, PREVIEW_HEADER, PREVIEW_MAGIC, Geometry, MapWorkspace,
    digest, encode, heading, image_size, safe_native_member, site_map_identity, site_navigation_payload, stream_digest,
)
from t1_agent_remote import TeachingConnection, new_session_id, remote_path
from ssh_readonly import save
from t1_chat_monitor import ChatMonitor, NavigationReplay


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


class MapWorkbench:
    open_views = WeakSet()

    def __init__(self, root, db=None, *, can_start_navigation=None, navigation_changed=None, teach_on_map=None):
        self.root = root
        self.db = db or MapWorkspace(STORE)
        self.navigation_only = can_start_navigation is not None
        self.can_start_navigation = can_start_navigation
        self.navigation_changed = navigation_changed
        self.nav_run = None
        self.nav_goal = self.nav_press = None
        self.nav_poll_due = 0.
        self.nav_stop_due = 0.
        self.nav_jobs = queue.Queue()
        self.nav_in_flight = set()
        self.nav_stop_pending = self.nav_stop_sent = False
        self.remote = MapConnection()
        self.chat_view = None
        self.chat_live = None
        self.chat_replay = None
        self.chat_poll_due = 0.
        self.chat_in_flight = False
        self.chat_jobs = queue.Queue()
        self.chat_monitor = ChatMonitor(ROOT / "runs", self.db, lambda session: self.remote.navigation_snapshot(session))
        self.jobs = queue.Queue()
        self.progress = queue.Queue()
        self.busy = False
        self.background = False
        self.pending_action = None
        self.online = False
        self.check_connection = False
        self.reconnect_delay = RECONNECT_INITIAL_S
        self.build = None
        self.watched = None
        self.pose = None
        self.pose_at = 0.
        self.last_blue_point = None
        self.last_pose_state = None
        self.last_diagnostic_ns = None
        self.gate = PoseGate(max_gap_ns=6_000_000_000)
        self.boot_id = None
        self.row = None
        self.point = None
        self.live_png = None
        self.live_geometry = None
        self.build_preview = None
        self.build_costmap = None
        self.build_costmap_until = 0.
        self.live_pose = None
        self.live_obstacles = None
        self.live_pose_at = 0.
        self.live_obstacles_at = 0.
        self.map_render = None
        self.layout_artifact = self.layout_extension = self.layout_image = self.layout_geometry = None
        self.layout_reference = self.layout_pose = None
        self.map_refresh = None
        self.obstacle_snapshots = {}
        self.resuming_layout = False
        self.layout_saved, self.layout_types = {}, {}
        self.keepout_mask = None
        self.live_keepout = None
        self.last_keepout_feedback = None
        radius = json.loads(RADIUS_CONFIG.read_bytes())
        self.keepout_footprint_m = radius["robot_radius_m"] + radius.get("footprint_padding_m", 0.)
        self.link_log = ROOT / "runs" / f"{time.strftime('%Y%m%d_%H%M%S')}_p1_map_workbench_{uuid4().hex[:8]}" / "link.jsonl"
        self.layout_detail = tk.StringVar(value="定位和朝向核对后可手动更新")
        self.keepout_detail = tk.StringVar(value="等待禁行图同步")
        self.costmap_mode = tk.StringVar(value="全局代价图" if self.navigation_only else "工作台地图")
        self.costmap_detail = tk.StringVar()
        self.costmap_snapshots = {}
        self.costmap_render = None
        self.costmap_read_scope = "map"
        self.manual_costmap_overlay = None
        self.costmap_edit = None
        self.edit_readback_detail = tk.StringVar()
        self.grid_tool = tk.StringVar(value=next(iter(GRID_TOOLS)))
        self.grid_press = None
        self.next_poll = 0.
        self.status = tk.StringVar(value="可查看已保存地图 · 点「连接元仔」获取定位")
        self.annotation = tk.StringVar()
        self.action_error = tk.StringVar()
        self.landmark_index = []
        self.interval = tk.StringVar()
        self.retention = tk.StringVar()
        self.open_views.add(self)
        root.bind("<Destroy>", self.unregister_view, add="+")

        panel = ttk.Frame(root, padding=16)
        panel.pack(fill="both", expand=True)
        panel.columnconfigure(1, weight=1)
        panel.rowconfigure(2, weight=1)
        ttk.Label(panel, text="元仔地图", font=("Microsoft YaHei UI", 20, "bold")).grid(row=0, column=0, sticky="w")
        ttk.Label(panel, textvariable=self.status, wraplength=760).grid(row=0, column=1, columnspan=2, sticky="w")
        ttk.Label(panel, textvariable=self.action_error, foreground="#a52c24", wraplength=1100).grid(
            row=4, column=0, columnspan=3, sticky="w", pady=(4, 0))
        toolbar = ttk.Frame(panel)
        toolbar.grid(row=1, column=0, columnspan=3, sticky="ew", pady=(12, 12))
        actions_bar = ttk.Frame(toolbar)
        actions_bar.pack(fill="x")
        self.toolbar = []
        actions = (("连接元仔", self.connect), ("新建地图", self.start),
                   ("保存地图", self.save), ("结束建图", self.cancel))
        if not self.navigation_only:
            actions += (("导入本机地图", self.import_local), ("导入原厂当前图", self.import_factory),
                        ("加载并定位", self.load), ("切回所选版本", self.select), ("删除所选旧版", self.delete))
        for label, fn in actions:
            self.toolbar.append(self.button(actions_bar, label, fn))
        if self.navigation_only:
            self.nav_load_button = self.button(actions_bar, "加载并定位", self.load)
            self.nav_load_button.state(["disabled"])
            self.layout_button = self.button(actions_bar, "开始更新地图和代价图", self.toggle_layout)
            if teach_on_map:
                self.button(actions_bar, "在此地图示教", teach_on_map)
            management = ttk.Menubutton(actions_bar, text="地图管理")
            menu = tk.Menu(management, tearoff=False)
            for label, handler in (("导入原厂当前图", self.import_factory), ("导入本机地图", self.import_local),
                                   ("查看上次建图", self.inspect_saved_build),
                                   ("补备份原厂定位数据", self.backup_selected), ("切回所选版本", self.select),
                                   ("删除所选旧版", self.delete), ("同层连通关系", self.connections),
                                   ("恢复相机与感知", self.recover_camera), ("核对原厂接口", self.inspect_factory),
                                   ("启用板端开机恢复", self.enable_boot), ("回放增量观测", self.replay_observations),
                                   ("地图设置", self.edit_settings)):
                menu.add_command(label=label, command=handler)
            management.configure(menu=menu)
            management.pack(side="left", padx=(0, 5), pady=2)
            self.build_chat_panel(panel)

        edit_bar = ttk.Frame(toolbar)
        edit_bar.pack(fill="x", pady=(8, 0))
        ttk.Label(edit_bar, text="地图图层").pack(side="left", padx=(0, 6))
        layer = ttk.Combobox(edit_bar, textvariable=self.costmap_mode, values=tuple(COSTMAP_VIEWS),
                             state="readonly", width=12)
        layer.pack(side="left", padx=(0, 6))
        layer.bind("<<ComboboxSelected>>", self.select_layer)
        self.button(edit_bar, "刷新代价图", self.read_costmap_once)
        ttk.Separator(edit_bar, orient="vertical").pack(side="left", fill="y", padx=8)
        ttk.Label(edit_bar, text="手动编辑").pack(side="left", padx=(0, 6))
        for label in GRID_TOOLS:
            ttk.Radiobutton(edit_bar, text=label, value=label, variable=self.grid_tool).pack(side="left", padx=(0, 8))
        self.button(edit_bar, "撤销上一步", self.undo_grid_edit)
        ttk.Label(toolbar, textvariable=self.edit_readback_detail, wraplength=920).pack(anchor="w")

        self.tree = ttk.Treeview(panel, show="tree", selectmode="browse", height=16)
        self.tree.column("#0", width=248, minwidth=200)
        self.tree.grid(row=2, column=0, sticky="nsew", padx=(0, 10))
        self.tree.bind("<<TreeviewSelect>>", self.view)
        self.canvas = tk.Canvas(panel, bg="#252b31", highlightthickness=0, width=500, height=520)
        self.canvas.grid(row=2, column=1, sticky="nsew")
        self.canvas.bind("<Configure>", lambda event: self.draw())
        self.canvas.bind("<Button-1>", self.pick)
        self.canvas.bind("<B1-Motion>", self.drag_map)
        self.canvas.bind("<ButtonRelease-1>", self.release_map)
        self.obstacles_panel = ttk.Frame(panel)
        ttk.Label(self.obstacles_panel, text="原厂实时障碍").pack(anchor="w")
        self.obstacles_canvas = tk.Canvas(self.obstacles_panel, width=200, height=155,
                                          bg="#f1f3f4", highlightthickness=0)
        self.obstacles_canvas.pack(anchor="w", pady=(3, 0))


        side = ttk.Frame(panel, padding=(12, 0, 0, 0))
        side.grid(row=2, column=2, sticky="nsew")
        ttk.Label(side, text="地标", font=("Microsoft YaHei UI", 12, "bold")).pack(anchor="w")
        self.landmarks = tk.Listbox(side, width=29, height=10, exportselection=False)
        self.landmarks.pack(fill="x", pady=8)
        self.landmarks.bind("<Double-Button-1>", lambda event: self.edit_landmark("edit"))
        if self.navigation_only:
            self.landmarks.configure(height=5)
            landmark_actions = ttk.Frame(side)
            landmark_actions.pack(fill="x")
            self.button(landmark_actions, "添加地标", lambda: self.edit_landmark("nav-point"))
            self.button(landmark_actions, "删除地标", lambda: self.edit_landmark("delete"))
            self.nav_text = tk.StringVar()
            self.nav_status = tk.StringVar()
            ttk.Label(side, textvariable=self.nav_text, wraplength=205).pack(anchor="w", pady=(4, 8))
            self.nav_start_button = self.button(side, "开始导航", self.start_navigation, side="top")
            self.nav_stop_button = self.button(side, "停止导航", self.stop_navigation, side="top")
            ttk.Label(side, textvariable=self.nav_status, wraplength=205).pack(anchor="w", pady=(8, 0))
            if ACTIVE_NAVIGATION.is_file():
                record = json.loads(ACTIVE_NAVIGATION.read_bytes())
                self.nav_run = record["session"]
                self.nav_stop_pending = bool(record.get("stop_requested"))
                self.nav_status.set("有待提交的停止请求 · 连接后继续" if self.nav_stop_pending
                                    else "有待查看的导航 · 连接后读取板端回执")
        else:
            for label, mode in (("在图上新增", "point"), ("用当前可信位姿新增", "robot"), ("查看 / 编辑", "edit"),
                                ("删除地标", "delete")):
                self.button(side, label, lambda m=mode: self.edit_landmark(m), side="top")
            self.button(side, "同层连通关系", self.connections, side="top")
        ttk.Label(side, textvariable=self.annotation, wraplength=235).pack(fill="x", pady=14)
        if not self.navigation_only:
            self.layout_button = self.button(side, "开始更新地图和代价图", self.toggle_layout, side="top")
        ttk.Label(side, textvariable=self.layout_detail, wraplength=235).pack(fill="x")
        ttk.Label(side, textvariable=self.keepout_detail, wraplength=235).pack(fill="x")
        ttk.Label(side, textvariable=self.costmap_detail, wraplength=235).pack(anchor="w", pady=(4, 0))

        settings = ttk.Frame(panel)
        if not self.navigation_only:
            settings.grid(row=3, column=0, columnspan=3, sticky="ew", pady=(12, 0))
        for label, var in (("自动检查间隔（秒，0 为关闭）", self.interval),
                           ("旧版保留数（空白为不限）", self.retention)):
            ttk.Label(settings, text=label).pack(side="left", padx=(0, 5))
            ttk.Entry(settings, textvariable=var, width=8).pack(side="left", padx=(0, 12))
        self.button(settings, "应用设置", self.configure)
        self.button(settings, "启用板端开机恢复", self.enable_boot)
        self.button(settings, "核对原厂接口", self.inspect_factory)
        if not self.navigation_only:
            self.button(settings, "恢复相机与感知", self.recover_camera)
            self.button(side, "补备份原厂定位数据", self.backup_selected, side="top")
            self.button(side, "回放增量观测", self.replay_observations, side="top")
        maps, state = self.db.list()
        latest = max((version for item in maps for version in item["versions"] if version["id"] == item["current"]),
                     key=lambda version: version["created"], default=None)
        self.interval.set(state["interval"])
        self.retention.set("" if state["keep"] is None else state["keep"])
        self.refresh(state["selected"] or (latest and latest["id"]))
        root.after(150, self.poll)

    @staticmethod
    def button(parent, label, fn, side="left"):
        button = ttk.Button(parent, text=label, command=fn)
        button.pack(side=side, anchor="w", padx=(0, 5), pady=2)
        return button

    def close(self):
        if self.busy:
            self.status.set("等待当前原厂请求返回后关闭")
            self.closing = True
            return
        self.remote.close()
        self.root.destroy()

    def unregister_view(self, event):
        if event.widget is self.root:
            self.open_views.discard(self)

    def refresh(self, prefer=None):
        previous = prefer or (self.row and self.row["id"])
        maps, state = self.db.list()
        self.tree.delete(*self.tree.get_children())
        for item in maps:
            site, floor = item["site"], item["floor"]
            site_key, floor_key = "site:"+encode(site), "floor:"+encode([site, floor])
            for key, parent, label in ((site_key, "", site), (floor_key, site_key, floor)):
                if not self.tree.exists(key):
                    self.tree.insert(parent, "end", key, text=label, open=True)
            self.tree.insert(floor_key, "end", item["id"], text=item["name"], open=True)
            for version in item["versions"]:
                key = version["id"]
                date = time.strftime("%m-%d %H:%M:%S", time.localtime(version["created"]/1e9))
                flags = (" · 实验" if version["experiment"] else "") + (" · 当前" if key == item["current"] else "")
                flags += " · 已选" if key == state["selected"] else ""
                flags += " · 已加载" if key == state["loaded"] else ""
                self.tree.insert(item["id"], "end", key, text=f"{date}  {key[:6]}{flags}")
        if previous and self.tree.exists(previous):
            self.tree.selection_set(previous)
            self.tree.see(previous)
        self.view()

    def view(self, event=None):
        chosen = self.tree.selection()
        old = self.row and self.row["id"]
        self.row = None
        if chosen:
            try:
                self.row = self.db.read(chosen[0])
            except (ValueError, OSError):
                pass
        if old != (self.row and self.row["id"]):
            self.costmap_read_scope = "map"
            self.costmap_edit = None
            self.edit_readback_detail.set("")
            self.point = None
            self.nav_goal = self.nav_press = None
            self.grid_press = None
            if getattr(self, "map_refresh", None):
                self.finish_map_refresh("已切换地图，更新已结束")
            if self.row:
                artifact = self.row["artifact"]
                self.costmap_snapshots.update(self.db.read_costmap_snapshots(artifact))
                self.show_costmap_edits(self.row, self.db.read_grid_edits(artifact)[1])
            else:
                self.manual_costmap_overlay = None
        self.landmarks.delete(0, "end")
        self.landmark_index = self.row["visual"]["landmarks"] if self.row else []
        for landmark in self.landmark_index:
            self.landmarks.insert("end", landmark["name"] + ("  · 待核对" if landmark.get("review") else ""))
        self.render_layout()
        if self.row:
            geometry = self.layout_geometry
            desc = (f"{self.row['site']} / {self.row['floor']}\n{geometry.width} × {geometry.height} 格"
                    f" · {geometry.resolution:.3f} m/格")
            if self.row["experiment"]:
                desc += "\n实验栅格 · 待扩展区重定位验收"
            elif not self.row["native_ready"]:
                desc += "\n可预览 · 待补原厂定位文件"
                if self.row["metadata"].get("native_error"):
                    desc += "\n" + self.row["metadata"]["native_error"]
            elif self.row["evidence"]:
                desc += "\n已有原厂跟踪记录"
            else:
                desc += "\n原厂目录已归档 · 待同图定位"
        else:
            desc = "从左侧选择地图版本"
        self.annotation.set(desc)
        self.draw()

    def build_chat_panel(self, parent):
        card = ttk.Labelframe(parent, text="Codex 任务", padding=(10, 5))
        card.grid(row=3, column=0, columnspan=3, sticky="ew", pady=(8, 0))
        card.columnconfigure(0, weight=1)
        self.chat_title = tk.StringVar(value="等待对话发起任务")
        self.chat_detail = tk.StringVar()
        ttk.Label(card, textvariable=self.chat_title, font=("Microsoft YaHei UI", 10, "bold"),
                  wraplength=650).grid(row=0, column=0, sticky="w")
        ttk.Label(card, textvariable=self.chat_detail, wraplength=650).grid(row=1, column=0, sticky="w")
        self.chat_map_button = ttk.Button(card, text="查看任务地图", command=self.show_chat_map, state="disabled")
        self.chat_map_button.grid(row=0, column=1, padx=(8, 0))
        self.chat_replay_button = ttk.Button(card, text="回放导航记录", command=self.toggle_chat_replay)
        self.chat_replay_button.grid(row=0, column=2, rowspan=2, padx=(8, 0))
        ttk.Label(card, text="蓝色 位置   紫色 目标").grid(row=1, column=1, sticky="e")

    def show_chat_map(self):
        if self.chat_view:
            self.guard(lambda: self.refresh(self.chat_view["version"]))

    def toggle_chat_replay(self):
        if self.chat_replay:
            self.chat_replay = None
            self.chat_replay_button.configure(text="回放导航记录")
            self.present_chat(self.chat_live)
            self.chat_poll_due = 0.
            return
        path = filedialog.askopenfilename(title="选择导航回执", initialdir=ROOT / "runs",
                                          filetypes=[("导航回执", "navigation-result.json"), ("JSON 文件", "*.json")])
        if path:
            self.guard(lambda: self.start_chat_replay(path))

    def start_chat_replay(self, path):
        try:
            replay = NavigationReplay(path)
            row = self.db.read(replay.version)
            if row["metadata"]["map_id"] != replay.map_id:
                raise ValueError("导航回执与本机地图不一致")
        except (KeyError, TypeError, OSError, ValueError) as error:
            raise ValueError(f"无法回放导航记录 · {error}") from error
        self.chat_replay = replay
        self.chat_replay_start = time.monotonic()
        self.chat_replay_button.configure(text="返回实时")
        self.present_chat(replay.frame(0.))
        self.refresh(replay.version)

    @staticmethod
    def chat_overlay(view):
        if not view:
            return None
        return view["version"], view.get("goal"), view.get("pose"), view["source"] == "历史回放"

    def present_chat(self, view):
        previous = self.chat_overlay(self.chat_view)
        self.chat_view = view
        if view:
            title = " · ".join(filter(None, (view["source"], view.get("task"), view["message"])))
            detail = " · ".join(filter(None, (view.get("task_id"), view.get("run_id"), view.get("detail"))))
            if self.row and self.row["id"] != view["version"]:
                detail += " · 当前打开的是另一地图版本"
        else:
            title, detail = "等待对话发起任务", "任务进度与位置会在此页更新"
        if self.chat_title.get() != title:
            self.chat_title.set(title)
            self.chat_map_button.configure(state="normal" if view else "disabled")
        if self.chat_detail.get() != detail:
            self.chat_detail.set(detail)
        if previous != self.chat_overlay(view):
            self.draw()

    def poll_chat(self):
        now = time.monotonic()
        if self.chat_in_flight:
            try:
                boot, view = self.chat_jobs.get_nowait()
            except queue.Empty:
                pass
            else:
                self.chat_in_flight = False
                if not boot or boot == self.boot_id:
                    self.chat_live = view
                    self.chat_received_at = now
        if self.chat_replay:
            self.present_chat(self.chat_replay.frame(now - self.chat_replay_start))
            return
        view = self.chat_live
        if view and view["source"] == "板端回执" and (
                not self.online or now - self.chat_received_at > 3.):
            view = {**view, "source": "最近一次板端回执", "detail": "板端进度等待刷新"}
        self.present_chat(view)
        if not self.chat_in_flight and now >= self.chat_poll_due:
            boot = self.boot_id if self.online and self.remote.connection is not None else None
            self.chat_in_flight = True
            self.chat_poll_due = now + .8

            def read():
                try:
                    view = self.chat_monitor.sample(boot)
                except (RuntimeError, OSError, KeyError, ValueError, TypeError):
                    view = None
                self.chat_jobs.put((boot, view))

            threading.Thread(target=read, daemon=True).start()

    def select_layer(self, event=None):
        self.costmap_read_scope = "map"
        self.grid_press = None
        self.canvas.delete("grid-selection")
        self.draw_obstacles()
        self.draw()

    def read_costmap_once(self):
        if self.build and self.online:
            if self.costmap_mode.get() == "工作台地图":
                self.costmap_mode.set("全局代价图")
                self.select_layer()
            return
        if (not self.online or self.build or self.chat_replay or not self.row or not self.watched
                or self.row["artifact"] != self.watched["artifact"]):
            self.status.set("连接元仔并加载所选地图后可刷新原厂代价图")
            return
        if self.costmap_mode.get() == "工作台地图":
            self.costmap_mode.set("全局代价图")
            self.select_layer()
        self.costmap_read_scope = COSTMAP_VIEWS[self.costmap_mode.get()]
        self.draw()

    def draw(self):
        if getattr(self, "grid_press", None):
            return
        canvas = self.canvas
        canvas.delete("map-overlay")
        self.display = None
        body = self.live_png if self.build else (self.layout_image or (self.row and self.row["png"]))
        geometry = self.live_geometry if self.build else self.layout_geometry
        replaying = bool(getattr(self, "chat_replay", None))
        mode = getattr(self, "costmap_mode", None)
        scope = COSTMAP_VIEWS[mode.get()] if mode and not replaying else "map"
        sample = None
        edits = self.manual_costmap_overlay if scope != "map" and not self.build else None
        label = ""
        if self.build and scope != "map":
            live = self.build_costmap
            if live and live[1] == scope and time.monotonic() < self.build_costmap_until:
                sample = live
                label = f"原厂实时{mode.get()}\n{COSTMAP_LEGEND}"
            else:
                label = "原厂代价图尚未应用本次扫描底图"
        elif scope != "map":
            key = (scope, self.row["artifact"]) if self.row else None
            sample = getattr(self, "costmap_snapshots", {}).get(key)
            if self.costmap_read_scope == scope:
                label = "正在读取一帧原厂代价图"
            elif sample:
                captured = time.strftime("%H:%M:%S", time.localtime(sample[4]/1e9))
                label = f"原厂代价图快照 · {captured}\n{COSTMAP_LEGEND}"
            elif not (self.row and self.watched and self.row["artifact"] == self.watched["artifact"]):
                label = "在元仔上加载所选地图后查看代价图"
            else:
                label = "点「刷新代价图」读取一帧"
            if edits:
                label += "\n紫色 手动添加"
        if mode and self.costmap_detail.get() != label:
            self.costmap_detail.set(label)
        if not body or geometry is None:
            canvas.delete("all")
            self.map_canvas_key = None
            receipt = self.build_preview if self.build else None
            detail = receipt["detail"] if receipt else "等待原厂扫描" if self.build else "选择地图版本"
            canvas.create_text(canvas.winfo_width()/2, canvas.winfo_height()/2,
                               text=detail, width=max(100, canvas.winfo_width()-48),
                               justify="center", fill="#d5dce2")
            return
        chat = getattr(self, "chat_view", None)
        matching_chat = bool(chat and self.row and chat["version"] == self.row["id"])
        if replaying:
            saved_pose = chat.get("pose") if matching_chat else None
        else:
            saved_pose = (self.pose if not self.build and self.pose and self.watched
                          and self.watched["artifact"] == self.row["artifact"] else None)
        g, x0, y0 = geometry, 0, 0
        if saved_pose and not g.contains(saved_pose.x, saved_pose.y):
            cell = tuple(math.floor(v) for v in g.pixel(saved_pose.x, saved_pose.y))
            try:
                g, x0, y0 = covering_grid(g, (cell,))
            except ValueError:
                saved_pose = None
        dimensions = canvas.winfo_width(), canvas.winfo_height()
        view = dimensions, g
        if not self.map_render or self.map_render[0] is not body or self.map_render[1] != view:
            scale = min(max(1, dimensions[0]-28)/g.width, max(1, dimensions[1]-28)/g.height)
            width, height = max(1, round(g.width*scale)), max(1, round(g.height*scale))
            sx, sy = width/g.width, height/g.height
            with Image.open(io.BytesIO(body)) as image:
                xx, yy = round(-x0*sx), round((g.height+y0-geometry.height)*sy)
                w = max(1, round((geometry.width-x0)*sx)-xx)
                h = max(1, round((g.height+y0)*sy)-yy)
                scaled = image.resize((w, h), Image.Resampling.NEAREST)
                if g != geometry:
                    padded = Image.new("RGB", (width, height), (160, 160, 160))
                    padded.paste(scaled, (xx, yy))
                    scaled = padded
                self.map_photo = ImageTk.PhotoImage(scaled)
            self.map_render = body, view, width, height
        _, _, width, height = self.map_render
        left, top = (dimensions[0]-width)/2, (dimensions[1]-height)/2
        sx, sy = width/g.width, height/g.height

        def xy(x, y):
            u, v = g.pixel(x, y)
            return left+u*sx, top+(g.height-v)*sy

        obstacles = self.displayed_obstacles() if not replaying and (scope == "map" or self.build and sample is None) else None
        connections = self.row["visual"]["connections"] if not self.build else ()
        landmarks = self.landmark_index if not self.build else ()
        canvas_key = (self.map_photo, scope, None if sample is None else sample[2:4],
                      edits, obstacles, landmarks, connections)
        if getattr(self, "map_canvas_key", None) != canvas_key:
            canvas.delete("all")
            canvas.create_image(left, top, image=self.map_photo, anchor="nw")
            if sample:
                source, layer = sample[2:4]
                key = (source, g, width, height)
                if not self.costmap_render or self.costmap_render[0] is not layer or self.costmap_render[1] != key:
                    aligned = align_costmap_layer(layer, source, g, width, height)
                    self.costmap_render = layer, key, ImageTk.PhotoImage(aligned)
                canvas.create_image(left, top, image=self.costmap_render[2], anchor="nw")
                border = [xy(*source.world(u, v)) for u, v in (
                    (0, 0), (source.width, 0), (source.width, source.height), (0, source.height), (0, 0))]
                canvas.create_line(*[coordinate for point in border for coordinate in point],
                                   fill="#39647b", width=2, dash=(4, 4))
            if edits:
                source, overlay = edits
                self.manual_costmap_photo = ImageTk.PhotoImage(align_costmap_layer(overlay, source, g, width, height))
                canvas.create_image(left, top, image=self.manual_costmap_photo, anchor="nw")

            if obstacles:
                local = Geometry(**obstacles["geometry"])
                for row, start, end in obstacles["runs"]:
                    corners = [xy(*local.world(u, v)) for u, v in (
                        (start, row), (end, row), (end, row+1), (start, row+1))]
                    if any(left <= x <= left+width and top <= y <= top+height for x, y in corners):
                        clipped = [(min(left+width, max(left, x)), min(top+height, max(top, y)))
                                   for x, y in corners]
                        canvas.create_polygon(clipped, fill="#dc682e", outline="")

            rows = {row["id"]: row for row in landmarks if not row.get("review")}
            for link in connections:
                a, b = rows.get(link["from"]), rows.get(link["to"])
                if a and b:
                    p, q = a["pose"], b["pose"]
                    canvas.create_line(*xy(p["x_m"], p["y_m"]), *xy(q["x_m"], q["y_m"]),
                                       fill="#297d75", dash=(4, 3), arrow="both" if link["bidirectional"] else "last")
            for item in landmarks:
                if item.get("review"):
                    continue
                pose = item["pose"]
                x, y = xy(pose["x_m"], pose["y_m"])
                canvas.create_oval(x-5, y-5, x+5, y+5, fill="#18aa9b", outline="#203631")
                canvas.create_text(x+8, y-9, text=item["name"], fill="#00675d", anchor="w")
            self.map_canvas_key = canvas_key

        if self.build:
            if self.live_pose:
                pose = self.live_pose
                self.draw_arrow(*xy(pose["x"], pose["y"]), pose["yaw"]-g.yaw, sx, sy)
            return
        self.display = g, left, top, sx, sy
        if self.point:
            x, y = xy(*self.point)
            canvas.create_oval(x-7, y-7, x+7, y+7, outline="#1467ba", width=2, tags="map-overlay")
        target = chat.get("goal") if matching_chat else None
        manual_goal = getattr(self, "nav_goal", None)
        terminal = chat and chat.get("status") in ("arrived", "blocked", "stopped", "taken_over")
        if not replaying and manual_goal and (not target or terminal or getattr(self, "nav_run", None)):
            x, y, yaw = manual_goal
            self.draw_arrow(*xy(x, y), yaw-g.yaw, sx, sy, color="#8922a4")
        elif target:
            x, y = xy(target.x, target.y)
            self.draw_arrow(x, y, target.yaw-g.yaw, sx, sy, color="#8922a4")
            # The goal remains distinguishable when the blue marker reaches it.
            self.canvas.create_oval(x-10, y-10, x+10, y+10, outline="#8922a4", width=2, tags="map-overlay")
        if saved_pose:
            x, y = xy(saved_pose.x, saved_pose.y)
            self.draw_arrow(x, y, saved_pose.yaw-g.yaw, sx, sy)
            if not replaying:
                self.record_blue_point(saved_pose, (x, y), geometry, g, (left, top, sx, sy))

    def draw_arrow(self, x, y, theta, sx, sy, *, color="#005bbb"):
        dx, dy = math.cos(theta)*sx, -math.sin(theta)*sy
        length = math.hypot(dx, dy)
        x2, y2 = x+27*dx/length, y+27*dy/length
        self.canvas.create_line(x, y, x2, y2, arrow="last", fill="white", width=7, tags="map-overlay")
        self.canvas.create_line(x, y, x2, y2, arrow="last", fill=color, width=4, tags="map-overlay")
        self.canvas.create_oval(x-5, y-5, x+5, y+5, fill=color, outline="white", tags="map-overlay")

    def canvas_world(self, event, *, within_map, display=None):
        display = self.display if display is None else display
        if not display:
            return None
        g, left, top, sx, sy = display
        u, v = (event.x-left)/sx, g.height-(event.y-top)/sy
        if not within_map or (0 <= u < g.width and 0 <= v < g.height):
            return g.world(u, v)
        return None

    def pick(self, event):
        if getattr(self, "chat_replay", None):
            return
        point = self.canvas_world(event, within_map=True)
        value = GRID_TOOLS[self.grid_tool.get()]
        if value is not None:
            self.nav_press = None
            if point and self.row and not self.build:
                geometry = Geometry.factory(self.row["metadata"])
                if geometry.contains(*point):
                    layer = "map" if COSTMAP_VIEWS[self.costmap_mode.get()] == "map" else "costmap"
                    self.grid_press = GridStroke(geometry, self.display, layer, value)
                    self.paint_grid(event)
            return
        if getattr(self, "navigation_only", False):
            self.nav_press = None
            if point and not self.nav_run:
                self.nav_goal = (*point, self.pose.yaw if self.pose and self.same_navigation_map() else 0.)
                self.nav_press = event.x, event.y
                self.draw()
        elif point:
            self.point = point
            self.draw()

    def drag_map(self, event):
        if self.grid_press:
            self.paint_grid(event)
        elif self.navigation_only:
            self.drag_heading(event)

    def paint_grid(self, event):
        stroke = self.grid_press
        point = self.canvas_world(event, within_map=True, display=stroke.display)
        if point is None or not stroke.geometry.contains(*point):
            stroke.last_cell = None
            return
        u, v = map(math.floor, stroke.geometry.pixel(*point))
        old_u, old_v = stroke.last_cell or (u, v)
        stroke.last_cell = u, v
        length = max(abs(u-old_u), abs(v-old_v))
        cells = ([(u, v)] if not length else
                 [(round(old_u+(u-old_u)*i/length), round(old_v+(v-old_v)*i/length)) for i in range(1, length+1)])
        shown, left, top, sx, sy = stroke.display
        color = "#6e2eaf" if stroke.value else "#e2f6f0"
        for cell in cells:
            if cell in stroke.cells:
                continue
            stroke.cells.add(cell)
            x, y = cell
            outline = [shown.pixel(*stroke.geometry.world(x+dx, y+dy))
                       for dx, dy in ((0, 0), (1, 0), (1, 1), (0, 1))]
            self.canvas.create_polygon([(left+a*sx, top+(shown.height-b)*sy) for a, b in outline],
                                       fill=color, tags="grid-selection")

    def release_map(self, event):
        if self.grid_press:
            self.paint_grid(event)
            stroke = self.grid_press
            self.grid_press = None
            self.canvas.delete("grid-selection")
            self.guard(lambda: self.edit_occupancy(stroke))
        elif self.navigation_only:
            self.release_heading(event)

    def edit_occupancy(self, stroke):
        row = self.row
        cells = self.db.edit_grid_cells(row['artifact'], stroke.layer, sorted(stroke.cells), stroke.value)
        self.grid_tool.set("查看 / 导航")
        if cells:
            self.sync_grid_edit(row, stroke.layer, cells, stroke.value, '添加' if stroke.value else '清除')
        else:
            self.draw()

    def undo_grid_edit(self):
        if not self.row:
            return
        if edit := self.db.undo_grid_edit(self.row['artifact']):
            layer, cells = edit
            self.sync_grid_edit(self.row, layer, cells, 'undo', '撤销')
        else:
            self.status.set('当前地图没有可撤销的编辑')

    def sync_grid_edit(self, row, layer, cells, value, action):
        artifact = row["artifact"]
        edits = self.db.read_grid_edits(artifact)
        occupied = self.db.read_live_keepout(artifact)
        check = {"id": uuid4().hex, "cells": cells}
        edit = {"artifact": artifact, "check": check, "readback": {}, "value": value}
        for view in self.open_views:
            if view.db.path != self.db.path:
                continue
            if view.row and view.row["artifact"] == artifact:
                view.costmap_edit = edit
                view.edit_readback_detail.set("手动修正已保存 · 等待两张原厂代价图读回")
            if view.watched and view.watched["artifact"] == artifact:
                view.costmap_edit = edit
                view.refresh_keepout_mask(row, (view.boot_id, artifact), occupied, edits=edits)
                view.keepout_detail.set("编辑已保存 · 等待原厂代价图同步")
            if view.row and view.row["artifact"] == artifact:
                if layer == "map":
                    view.render_layout()
                else:
                    view.show_costmap_edits(row, edits[1])
                view.draw()
        name = "地图" if layer == "map" else "全局和局部代价图"
        self.status.set(f"{name} · 已{action} {len(cells)} 格占用")

    def drag_heading(self, event):
        if self.nav_press is None or self.nav_run or math.dist(self.nav_press, (event.x, event.y)) < 3:
            return
        point = self.canvas_world(event, within_map=False)
        if point is not None:
            x, y, _ = self.nav_goal
            self.nav_goal = x, y, math.atan2(point[1]-y, point[0]-x)
            self.draw()

    def release_heading(self, event):
        self.drag_heading(event)
        self.nav_press = None

    def same_navigation_map(self):
        return (self.watched and self.row and self.row["native_ready"] and not self.row["experiment"]
                and self.watched["artifact"] == self.row["artifact"])

    def navigation_ready(self):
        return bool(not getattr(self, "chat_replay", None) and self.can_start_navigation()
                    and not self.nav_run and not self.build and self.nav_goal and self.nav_press is None
                    and self.online and not self.check_connection and self.boot_id and self.same_navigation_map()
                    and self.pose and time.monotonic()-self.pose_at <= 1)

    def teaching_identity(self, version):
        if (getattr(self, "chat_replay", None) or not self.can_start_navigation()
                or not self.online or self.check_connection or self.nav_run or self.build
                or not self.same_navigation_map() or self.row["id"] != version
                or not self.pose or time.monotonic() - self.pose_at > 1):
            raise ValueError("请在「地图导航」选中并定位到示教地图，等蓝箭头稳定后开始")
        if not self.layout_reference or self.layout_reference[:2] != (self.boot_id, self.row["artifact"]):
            raise ValueError("核对蓝箭头的位置和朝向后，点「开始更新地图和代价图」，再开始示教")
        self.db.verify_local_native(self.row["metadata"])
        return {**site_map_identity(self.row), "boot_id": self.boot_id, "reference_pose": vars(self.pose)}

    def can_reload_navigation_map(self):
        return bool(not getattr(self, "chat_replay", None) and self.online
                    and self.row and self.row["native_ready"] and not self.row["experiment"]
                    and self.can_start_navigation() and not self.nav_run and not self.build
                    and self.pending_action is None and (not self.busy or self.background))

    def update_navigation_controls(self):
        enabled = (self.navigation_ready(), self.can_reload_navigation_map(),
                   bool(self.nav_run and not self.nav_stop_pending and not self.nav_stop_sent))
        previous = getattr(self, "_nav_enabled", (None, None, None))
        for button, ready, was_ready in zip(
                (self.nav_start_button, self.nav_load_button, self.nav_stop_button), enabled, previous):
            if ready != was_ready:
                button.configure(state="normal" if ready else "disabled")
        self._nav_enabled = enabled
        if self.nav_goal:
            x, y, yaw = self.nav_goal
            detail = f"目标  x {x:.2f} m  y {y:.2f} m\n朝向 {math.degrees(yaw):.1f}°"
        else:
            detail = "在图上按下选位置，拖动设置到达朝向。"
        if not self.nav_run:
            detail += ("\n核对蓝箭头与现场一致后开始。" if self.same_navigation_map() and self.pose
                       else "\n等待所选地图的原厂定位。")
        if detail != getattr(self, "_nav_control_detail", None):
            self.nav_text.set(detail)
            self._nav_control_detail = detail

    def start_navigation(self):
        if not self.navigation_ready():
            return
        clicked_ns = time.monotonic_ns()
        x, y, yaw = self.nav_goal
        payload = site_navigation_payload(self.row, self.boot_id, self.pose, {"x_m": x, "y_m": y, "yaw_rad": yaw})
        session = new_session_id()
        try:
            ACTIVE_NAVIGATION.parent.mkdir(parents=True, exist_ok=True)
            save(ACTIVE_NAVIGATION, {"session": session})
        except OSError as error:
            self.nav_status.set(f"无法保存本次导航编号 · {error}")
            return
        self.nav_run = session
        self.nav_clicked_ns = clicked_ns
        self.nav_timing_ms = {}
        self.nav_status.set("正在核对地图版本、定位和原厂路径")
        self.run_navigation("navigation-start", session, goal=payload)
        self.update_navigation_controls()
        self.navigation_changed()

    def stop_navigation(self):
        if not self.nav_run:
            return
        self.nav_stop_pending = True
        self.nav_stop_due = 0.
        label = "正在请求停止本次导航…"
        try:
            save(ACTIVE_NAVIGATION, {"session": self.nav_run, "stop_requested": True})
        except OSError as error:
            label += f"\n本机无法保存停止请求 · {error}"
        self.nav_status.set(label)
        self.update_navigation_controls()

    def navigation_stopping(self):
        self.nav_stop_pending = False
        self.nav_stop_sent = True
        self.nav_status.set("已请求停止 · 等待原厂停稳回执")

    def navigation_status(self, result):
        state = result["status"]
        feedback = result.get("feedback", {})
        if state in ("starting", "running"):
            if not (self.nav_stop_pending or self.nav_stop_sent):
                labels = {"arrived": "原厂已报告到达 · 正在核对停稳位姿",
                          "failed": "原厂报告失败 · 正在核对停稳",
                          "cancelled": "原厂已取消 · 正在核对停稳"}
                phases = {"checking_localization": "正在核对地图版本与同图定位",
                          "planning": "正在请求原厂全局规划",
                          "planning_with_footprint": "正在按机身足迹重算同一目标",
                          "waiting_for_clear_path": (feedback.get("path_wait") or result.get("path_wait")
                                                     or "正在等待原厂代价图"),
                          "checking_body_state": "正在核对原厂机身状态",
                          "waiting_for_body_state": "等待新的原厂停稳反馈",
                          "waiting_for_dispatch_pose": "等待发车前的新鲜同图位姿",
                          "submitting": "正在提交目标 · 等待原厂受理",
                          "waiting_for_follow_cancel": "正在等待本次路径受理或取消终态",
                          "executing": "原厂正在导航"}
                self.nav_status.set(labels.get(feedback.get("factory_state"),
                                    phases.get(result.get("phase"), "正在启动板端导航进程")))
            return
        stopped = feedback.get("stop_confirmed") is not False and bool(
            feedback.get("stop_confirmed") or result.get("stop_confirmed") or feedback.get("stopped_ns"))
        labels = {"arrived": "已到位并停稳" if stopped else "已到位 · 未收到停稳回执", "cancelled": "已取消",
                  "waypoint_not_reached": "未通过到位核对", "not_found": "未找到板端导航记录",
                  "blocked": "导航未完成"}
        label = labels.get(state, state)
        if feedback.get("factory_state") == "replaced":
            label = "原厂导航已被接管"
        elif state == "cancelled":
            if stopped:
                label += " · 停止已确认"
            elif result.get("start_attempted") is not False:
                label += " · 未收到停稳回执"
        elif state in ("waypoint_not_reached", "blocked") and result.get("start_attempted") and not stopped:
            label += " · 未收到停稳回执"
        controller = feedback.get("controller_result", {})
        if controller.get("cancel_requested"):
            accepted = controller.get("cancel_accepted")
            label += " · 已请求取消，" + {True: "原厂接受取消", False: "原厂拒绝取消",
                                          None: "原厂取消答复未确认"}[accepted]
        if "arrival_pose_map" in feedback:
            label += (f"\n位置误差 {feedback['position_error_m']:.2f} m"
                      f" · 朝向误差 {math.degrees(abs(feedback['heading_error_rad'])):.1f}°")
        reason = (result.get("error") or feedback.get("pose_error") or feedback.get("factory_description")
                  or feedback.get("navigation_receipt"))
        if reason:
            label += "\n" + reason
        run = ROOT / "runs" / self.nav_run
        try:
            run.mkdir(parents=True, exist_ok=True)
            if hasattr(self, "nav_clicked_ns") and self.nav_clicked_ns:
                timing = {**self.nav_timing_ms, "terminal_received": (
                    time.monotonic_ns() - self.nav_clicked_ns) / 1e6}
                result = {**result, "workbench_elapsed_ms": timing}
            save(run / "navigation-result.json", result)
            ACTIVE_NAVIGATION.unlink(missing_ok=True)
        except OSError as error:
            self.nav_status.set(f"{label}\n保存结果失败 · {error}")
            return
        self.nav_run = None
        self.nav_clicked_ns = None
        self.nav_stop_pending = self.nav_stop_sent = False
        self.nav_status.set(label)
        self.navigation_changed()

    def run_navigation(self, action, session, **payload):
        ticket = action, session
        self.nav_in_flight.add(ticket)

        def worker():
            try:
                result = self.remote.call(action, session=session, **payload)
            except Exception as error:
                self.nav_jobs.put((ticket, None, error))
            else:
                self.nav_jobs.put((ticket, result, None))

        threading.Thread(target=worker, daemon=True).start()

    def poll_navigation(self):
        while True:
            try:
                ticket, result, error = self.nav_jobs.get_nowait()
            except queue.Empty:
                break
            self.nav_in_flight.discard(ticket)
            action, session = ticket
            if session != self.nav_run:
                continue
            if not error and action in ("navigation-start", "navigation-status") and getattr(self, "nav_clicked_ns", None):
                elapsed_ms = (time.monotonic_ns() - self.nav_clicked_ns) / 1e6
                field = "launch_received" if action == "navigation-start" else "first_status_received"
                self.nav_timing_ms.setdefault(field, elapsed_ms)
            if error:
                self.nav_status.set(f"导航请求未返回 · {error}")
                self.nav_poll_due = self.nav_stop_due = time.monotonic() + 1
                self.record_link_error(error)
            elif action == "navigation-stop":
                self.navigation_stopping()
            elif action == "navigation-start":
                self.nav_poll_due = 0.
                if not self.nav_stop_pending and not self.nav_stop_sent:
                    if result["status"] in ("launched", "attached"):
                        self.nav_status.set("板端已接单 · 等待导航进度")
                    else:
                        self.nav_status.set("正在核对板端启动结果")
            elif action == "navigation-status":
                self.guard(lambda: self.navigation_status(result))
        if not self.nav_run or not self.online:
            return
        session = self.nav_run
        now = time.monotonic()
        if (self.nav_stop_pending and now >= self.nav_stop_due
                and ("navigation-stop", session) not in self.nav_in_flight):
            self.run_navigation("navigation-stop", session)
        if (now >= self.nav_poll_due and ("navigation-start", session) not in self.nav_in_flight
                and ("navigation-status", session) not in self.nav_in_flight):
            self.nav_poll_due = now + 1.
            self.run_navigation("navigation-status", session)

    def run(self, label, fn, done):
        if self.busy:
            if label and self.background and self.pending_action is None:
                self.pending_action = (label, fn, done)
                self.status.set("当前状态读取结束后 · " + label)
            return
        self.busy = True
        self.background = label is None
        if label:
            self.status.set(label)
            self.action_error.set("")
        def worker():
            try:
                self.jobs.put((done, fn(), None))
            except Exception as error:
                self.jobs.put((done, None, error))
        threading.Thread(target=worker, daemon=True).start()

    def poll(self):
        navigation = getattr(self, "navigation_only", False)
        while True:
            try:
                event = self.progress.get_nowait()
            except queue.Empty:
                break
            if not getattr(self, "closing", False):
                if event.get("event") == "site_map_progress":
                    self.status.set(event["detail"])
                elif event.get("event") == "camera_health":
                    detail = {"checking": "正在检查双目和深度点云", "restarting_hal_camera": "正在恢复原厂相机",
                              "waiting_for_body_state": "等待原厂机身静止状态",
                              "restarting_percep": "正在恢复原厂感知", "waiting_for_frames": "等待新鲜同帧 RGB-D",
                              "ready": "原厂双目和深度点云已就绪"}
                    if event["stage"] in detail:
                        self.status.set(detail[event["stage"]])
        try:
            done, result, error = self.jobs.get_nowait()
        except queue.Empty:
            pass
        else:
            background = self.background
            self.busy = self.background = False
            if getattr(self, "closing", False):
                self.close()
                return
            if isinstance(error, MapSamplePending):
                self.status.set(str(error))
                self.next_poll = time.monotonic() + .05
            elif error:
                delay = 1 if self.build else 5
                detail = str(error)
                self.pose = self.live_pose = self.live_obstacles = None
                self.reset_costmap_feedback("连接中断 · 等待原厂回执")
                stream_interrupted = isinstance(error, MapStreamInterrupted)
                if stream_interrupted:
                    self.layout_extension = self.layout_artifact = None
                    self.resuming_layout = self.layout_reference is not None
                    self.layout_detail.set("正在恢复地图数据流 · 暂停写入")
                else:
                    self.pause_layout()
                self.draw_obstacles()
                state = self.gate.check(None, now_ns=0, matching_map=False, tracking=False)
                label = "定位丢失" if state == "lost" else "操作未完成"
                if isinstance(error, MapDisconnected):
                    self.online = False
                    self.check_connection = True
                    delay = self.reconnect_delay
                    self.reconnect_delay = min(2 * delay, RECONNECT_MAX_S)
                    label = f"等待重连 · {delay} 秒后重试"
                elif stream_interrupted:
                    label = "恢复地图数据流"
                    detail = detail.splitlines()[-1] if detail else label
                    delay = 1
                elif done == self.connected:
                    self.online = False
                    self.check_connection = False
                elif background and self.watched:
                    self.check_connection = True
                if isinstance(error, (MapDisconnected, MapStreamInterrupted)) or done == self.connected:
                    self.record_link_error(error)
                if not background or done == self.connected:
                    self.action_error.set(detail)
                self.status.set(f"{label} · {detail}")
                self.next_poll = time.monotonic() + delay
                self.draw()
            else:
                if self.pending_action is None or done in (self.connected, self.preview):
                    self.guard(lambda: done(result))
                delay = 2 if self.check_connection else .12 if self.build else 0
                if self.online and not (self.check_connection or self.build or self.watched):
                    delay = IDLE_STATUS_INTERVAL_S
                self.next_poll = time.monotonic() + delay
            if self.pending_action is not None:
                pending, self.pending_action = self.pending_action, None
                self.run(*pending)
        if self.build and self.live_obstacles and time.monotonic()-self.live_obstacles_at > 1:
            self.live_obstacles = None
            self.draw_obstacles()
            self.draw()
        if self.build and self.build_costmap and time.monotonic() >= self.build_costmap_until:
            self.build_costmap = None
            self.draw()
        if self.live_pose and time.monotonic()-self.live_pose_at > 1:
            self.live_pose = None
            self.draw()
        if self.pose and time.monotonic()-self.pose_at > POSE_DISPLAY_TIMEOUT_S:
            self.pose = None
            self.wait_for_update_pose()
            self.status.set("定位数据刷新超时 · 等待新鲜位姿")
            self.draw()
        if not self.busy and time.monotonic() >= self.next_poll:
            if self.check_connection:
                self.run(None, lambda: self.remote.call("status"), self.connected)
            elif self.online and self.build:
                session = self.build["session"]
                scope = COSTMAP_VIEWS[self.costmap_mode.get()]
                self.run(None, lambda: self.remote.call("preview", session=session, costmap_view=scope), self.preview)
            elif self.online and self.watched:
                metadata = self.watched["metadata"]
                payload = {k: metadata[k] for k in ("map_id", "native_files")}
                mask = getattr(self, "keepout_mask", None)
                if mask and mask[0] == (self.boot_id, self.watched["artifact"]):
                    payload["keepout"] = mask[1]
                refresh = getattr(self, "map_refresh", None)
                now = time.monotonic()
                if refresh and now - refresh.scope_started >= 3.:
                    refresh.next_scope(now)
                payload["costmap_view"] = self.requested_costmap_scope()
                self.run(None, lambda: self.remote.call("pose", **payload), self.receive_pose)
            elif self.online:
                self.run(None, lambda: self.remote.call("status"), self.connected)
        if navigation:
            self.poll_navigation()
            self.poll_chat()
            self.update_navigation_controls()
        interval_ms = 60 if self.build else (30 if self.watched else 150)
        self.root.after(interval_ms, self.poll)

    def guard(self, fn):
        try:
            return fn()
        except (ValueError, OSError, RuntimeError) as error:
            self.status.set(str(error))

    def record_blue_point(self, pose, pixel, base, display, view):
        sample = {"map_id": self.watched["metadata"]["map_id"], "version": self.row["id"],
                  "boot_id": self.boot_id, "pose": vars(pose), "canvas_xy": pixel,
                  "base_geometry": vars(base), "display_geometry": vars(display), "view": view}
        before = self.last_blue_point
        self.last_blue_point = sample
        if not before:
            self.write_blue_point_event("first_render", after=sample)
            return
        view_changed = any(before[key] != sample[key] for key in
                           ("map_id", "boot_id", "version", "base_geometry", "display_geometry", "view"))
        prior = PoseSample(**before["pose"])
        if view_changed or not same_pose_solution(prior, pose):
            self.write_blue_point_event("display_changed" if view_changed else "rendered_pose_discontinuity",
                                        before=before, after=sample)

    def write_blue_point_event(self, kind, **data):
        file = self.link_log.with_name("blue-point.jsonl")
        try:
            file.parent.mkdir(parents=True, exist_ok=True)
            with file.open("a", encoding="utf-8") as stream:
                stream.write(encode({"kind": kind, "time_ns": time.time_ns(), **data}) + "\n")
        except OSError:
            pass

    def record_link_error(self, error):
        self.record_link(type(error).__name__, detail=str(error),
                         cause=type(error.__cause__).__name__ if error.__cause__ else None)

    def record_link(self, kind, **details):
        event = {"time_ns": time.time_ns(), "kind": kind, "boot_id": self.boot_id, **details}
        try:
            self.link_log.parent.mkdir(parents=True, exist_ok=True)
            with self.link_log.open("a", encoding="utf-8") as stream:
                stream.write(encode(event) + "\n")
        except OSError:
            pass

    def connect(self):
        self.reconnect_delay = RECONNECT_INITIAL_S

        def reconnect():
            self.remote.close()
            return self.remote.call("status")

        self.run("正在连接元仔 · 读取本次开机地图状态", reconnect, self.connected)

    def connected(self, result):
        was_online = self.online
        self.online = True
        self.check_connection = False
        self.reconnect_delay = RECONNECT_INITIAL_S
        self.action_error.set("")
        boot = result.get("boot_id")
        self.boot_id = boot
        if not was_online:
            self.record_link("MapConnected")
        self.gate = PoseGate(max_gap_ns=6_000_000_000)
        self.pause_layout()
        self.watched = self.pose = self.live_pose = self.live_obstacles = None
        self.reset_costmap_feedback()
        self.draw_obstacles()
        self.draw()
        self.status.set("已连接元仔 · 选择地图加载或新建地图")
        loaded = result.get("loaded") or {}
        selection = result.get("selection")
        restore = result.get("boot_restore", {})
        if not boot or loaded.get("boot_id") != boot:
            if selection:
                camera = restore.get("camera", {})
                timer = restore.get("timer", {})
                stage = restore.get("camera_stage")
                if camera.get("ActiveState") == "failed":
                    detail = restore.get("camera_error") or "双目和点云检查未通过"
                    self.status.set(f"已连接元仔 · 开机感知恢复失败 · {detail}")
                elif camera.get("ActiveState") == "activating":
                    self.check_connection = True
                    detail = {"waiting_for_body_state": "等待机身静止状态",
                              "restarting_hal_camera": "正在恢复原厂相机",
                              "restarting_percep": "正在恢复原厂感知",
                              "waiting_for_frames": "等待新鲜同帧 RGB-D"}.get(stage, "检查双目和点云")
                    self.status.set(f"已连接元仔 · {detail}")
                elif restore.get("ActiveState") == "activating" or restore.get("Job", "") not in ("", "0"):
                    self.check_connection = True
                    if restore.get("stage") == "waiting_for_odom":
                        self.status.set("已连接元仔 · 等待原厂里程计 · 请用原厂 App 让元仔稳定站立")
                    else:
                        self.status.set("已连接元仔 · 正在开机恢复地图")
                elif timer.get("SubState") == "waiting":
                    self.check_connection = True
                    self.status.set("已连接元仔 · 等待开机恢复任务启动")
                elif restore.get("ActiveState") == "failed":
                    self.status.set("已连接元仔 · 开机地图恢复失败，可选原版本后点「加载并定位」")
                    self.action_error.set(restore.get("error", ""))
                elif restore.get("LoadState") == "not-found" or restore.get("wanted_at_boot") is False:
                    self.status.set("已连接元仔 · 开机地图恢复未启用，可选原版本后点「加载并定位」")
                else:
                    self.check_connection = True
                    self.status.set("已连接元仔 · 等待本次开机地图加载回执")
            return
        boot_result = None
        if loaded.get("source") == "boot":
            stage = restore.get("stage")
            if restore.get("ActiveState") == "activating" and stage not in ("tracking", "failed"):
                self.check_connection = True
                self.status.set("已连接元仔 · 正在本机定位，等待原厂跟踪")
                return
            if stage == "tracking":
                boot_result = f"元仔已完成开机定位 · 地图 {restore['map_id']}"
            elif stage == "failed" or restore.get("ActiveState") == "failed":
                boot_result = "元仔开机定位未确认"
                self.action_error.set(restore.get("error", ""))
            if boot_result:
                self.status.set(boot_result)
        _, settings = self.db.list()
        actual = loaded.get("identity")
        for key in ("selected", "loaded", "previous"):
            if settings[key]:
                candidate = self.db.read(settings[key])
                metadata = candidate["metadata"]
                if candidate["native_ready"] and actual == {k: metadata[k] for k in ("map_id", "native_files")}:
                    self.watched = candidate
                    self.restore_grid_edits(candidate)
                    row = getattr(self, "row", None)
                    if ((row and row["artifact"] != candidate["artifact"])
                            or (not row and getattr(self, "navigation_only", False))):
                        self.refresh(candidate["id"])
                    if not boot_result:
                        self.status.set("等待已加载版本的原厂定位状态")
                    break

    def enable_boot(self):
        if not self.require_online():
            return
        if messagebox.askyesno("启用板端开机恢复", "允许在元仔上设置开机服务（含允许板端账号在未登录时运行服务），"
                               "让元仔下次开机自动加载本工作台上次加载的地图？",
                               parent=self.root):
            self.run("正在配置板端开机地图服务", lambda: self.remote.call("enable-boot"),
                     lambda result: self.status.set("已启用板端开机地图服务 · 重启结果待核对"))

    def recover_camera(self):
        if not self.require_online():
            return
        if not messagebox.askyesno("恢复相机与感知", "保持元仔静止。缺少新鲜画面时，原厂相机和感知会短暂重启。继续？",
                                   parent=self.root):
            return

        def done(result):
            self.status.set("原厂双目和深度点云已就绪")

        self.run("正在检查原厂相机", lambda: self.remote.call("recover-camera", on_event=self.progress.put), done)

    def replay_observations(self):
        if self.busy or self.build or not self.row:
            return
        path = filedialog.askopenfilename(title="选择已配准的同步观测 JSONL", filetypes=[("JSONL", "*.jsonl")])
        if not path:
            return
        from t1_map_replay import replay
        key = self.row["id"]
        interval = self.db.list()[1]["interval"]

        def apply():
            with open(path, encoding="utf-8-sig") as source:
                return replay(self.db, key, (json.loads(line) for line in source if line.strip()),
                              auto_interval=interval)

        def done(result):
            versions = result["versions"]
            self.refresh(versions[-1] if versions else key)
            self.status.set(f"回放完成 · {len(versions)} 个实验版本 · "
                            f"{result['layout_review_cells']} 格长期变化待复核")
        self.run("正在回放地图增量观测", apply, done)

    def inspect_factory(self):
        if not self.require_online():
            return
        path = filedialog.asksaveasfilename(title="保存原厂接口证据", defaultextension=".json",
                                            initialfile="t1-map-capabilities.json")
        if path:
            def done(result):
                Path(path).write_text(json.dumps(result, indent=2, ensure_ascii=False), encoding="utf-8")
                self.status.set("原厂接口证据已保存")
            self.run("正在只读核对建图、定位及初始位姿端点", lambda: self.remote.call("inspect"), done)

    def require_online(self):
        if not self.online:
            self.status.set("请先连接元仔")
            return False
        if self.pending_action is not None:
            return False
        if self.busy and not self.background:
            return False
        return True

    def place(self):
        site = simpledialog.askstring("地图场地", "场地名称", parent=self.root)
        if not site or not site.strip():
            return None
        floor = simpledialog.askstring("地图楼层", "楼层", parent=self.root)
        if not floor or not floor.strip():
            return None
        name = simpledialog.askstring("地图名称", "地图名称", parent=self.root)
        if not name or not name.strip():
            return None
        return {"site": site.strip(), "floor": floor.strip(), "name": name.strip()}

    def import_local(self):
        if self.busy or self.build:
            return
        path = filedialog.askdirectory(title="选择包含 metadata.json 和 factory-map.png 的原厂地图目录")
        if not path:
            return
        place = self.place()
        if place:
            directory = Path(path)
            self.guard(lambda: self.import_directory(place, directory))

    def import_directory(self, place, directory):
        metadata = json.loads((directory/"metadata.json").read_bytes())
        png = (directory/"factory-map.png").read_bytes()
        visual_path = directory/"visual-map.json"
        if not visual_path.is_file():
            self.save_import(place, {"metadata": metadata, "png": png})
            return
        from check_visual_map import read_visual_map
        previous = read_visual_map(visual_path)
        if previous["map_id"] != metadata["map_id"]:
            raise ValueError("原有地标地图 ID 与所选栅格不一致")
        photos = [(directory/p["image"]).read_bytes() for p in previous["landmarks"]]
        visual = {"landmarks": [{"id": p["id"], "name": p.get("name", p["id"]), "notes": p.get("notes", ""),
                                 "pose": p["pose"], "photos": [digest(body)]}
                                for p, body in zip(previous["landmarks"], photos)],
                  "connections": previous["connections"]}
        key = self.db.create(**place, metadata=metadata, png=png, visual=visual, photos=photos)
        self.refresh(key)
        self.status.set("地图和原有地标已导入 · 可预览")

    def import_factory(self):
        if not self.require_online() or self.build:
            return
        place = self.place()
        if place:
            self.run("正在核对原厂地图文件", lambda: self.remote.call("import", on_event=self.progress.put),
                     lambda result: self.save_import(place, result))

    def backup_selected(self):
        if not self.row:
            self.status.set("请先在左侧选中一张已保存的地图版本")
            return
        if self.build:
            self.status.set("请先保存或结束当前建图，再补备份")
            return
        if not self.require_online():
            return
        row = self.row
        if row["experiment"]:
            self.status.set("请选择原厂保存的地图版本")
            return
        if row["native_ready"]:
            self.status.set("原厂定位文件已备份 · 可点「加载并定位」")
            return
        map_id = row["metadata"]["map_id"]

        def done(result):
            if not result.get("native"):
                self.action_error.set(result.get("native_error", "原厂仍未返回可归档的定位文件"))
                self.status.set("二维图已保存 · 定位文件归档未完成")
                return
            if (result["metadata"]["map_id"] != map_id
                    or result["metadata"]["create_utc_time"] != row["metadata"]["create_utc_time"]
                    or result["png"] != row["png"]
                    or Geometry.factory(result["metadata"]) != Geometry.factory(row["metadata"])):
                if isinstance(result["native"], Path):
                    shutil.rmtree(result["native"])
                raise ValueError("原厂返回的数据与所选版本不一致，原图已保留")
            self.save_import({k: row[k] for k in ("site", "floor", "name")}, result)

        self.run(f"正在读取原厂地图 ID {map_id} 的定位文件",
                 lambda: self.remote.call("import", map_id=map_id, on_event=self.progress.put), done)

    def save_import(self, place, result):
        native = result.get("native")
        try:
            version = self.db.create(**place, metadata=result["metadata"], png=result["png"], native=native)
        finally:
            if isinstance(native, Path) and native.exists():
                shutil.rmtree(native)
        self.db.prune()
        self.refresh(version)
        if "native_error" in result:
            self.action_error.set(result["native_error"])
            self.status.set("二维图已保存 · 定位文件归档未完成")
        elif result.get("native"):
            self.status.set("二维图与原厂目录已归档 · 待同图定位")
        else:
            self.status.set("地图版本已保存 · 可预览")

    def start(self):
        if not self.require_online():
            return
        if (self.busy and not self.background) or self.pending_action is not None:
            return
        if record := self.saved_build():
            def checked(result):
                if self.clear_finished_build(record, result):
                    self.new_build()
                    return
                detail = ("点「保存地图」检查并收回这次地图" if result["status"] in ("saved", "save_requested")
                          else "上次建图还未结束 · 可查看上次建图、保存或结束")
                self.status.set(detail)
            self.run("正在核对上次建图状态", lambda: self.remote.call("check-build", session=record["session"]), checked)
            return
        self.new_build()

    def new_build(self):
        if self.navigation_only and (self.nav_run or self.chat_replay or not self.can_start_navigation()):
            self.status.set("请先结束当前导航或任务")
            return
        place = self.place()
        if not place:
            return
        if any(all(item[k] == place[k] for k in place) for item in self.db.list()[0]):
            self.status.set("同场地楼层已存在同名地图")
            return
        self.build = {**place, "session": uuid4().hex}
        path = STORE.parent / "pending-build.json"
        temporary = path.with_suffix(".tmp")
        temporary.write_text(encode(self.build), encoding="utf-8")
        temporary.replace(path)
        self.live_png = self.live_geometry = self.live_pose = self.live_obstacles = None
        self.build_costmap = None
        self.pose = self.watched = None
        self.pause_layout()
        self.keepout_detail.set("建图中的实时障碍")
        self.draw()
        session = self.build["session"]
        self.run("等待原厂开始手动建图", lambda: self.remote.call("start", session=session, on_event=self.progress.put),
                 lambda result: self.status.set("原厂已开始建图 · 等待首张扫描栅格"))

    def saved_build(self):
        if self.build:
            return self.build
        try:
            return json.loads((STORE.parent / "pending-build.json").read_bytes())
        except FileNotFoundError:
            return None

    def clear_finished_build(self, record, result):
        if result["status"] not in ("failed", "cancelled", "not_requested", "start_rejected", "interrupted"):
            return False
        self.clear_build(record["session"])
        self.status.set(result.get("detail") or "上次建图已结束 · 可以新建地图")
        return True

    def inspect_saved_build(self):
        if not self.require_online():
            return
        record = self.saved_build()
        if not record:
            self.status.set("没有待处理的建图会话")
            return

        def checked(result):
            if self.clear_finished_build(record, result):
                return
            if result["status"] in ("saved", "save_requested"):
                self.status.set("点「保存地图」检查并收回这次地图")
                return
            self.build = record
            self.keepout_detail.set("建图中的实时障碍")
            self.status.set("正在读取本次建图预览")

        self.run("正在核对上次建图状态", lambda: self.remote.call("check-build", session=record["session"]), checked)

    def preview(self, result):
        detail = result["detail"]
        receipt = {"status": result["status"], "detail": detail}
        if "preview_issue" in result:
            receipt.update((key, result[key]) for key in ("preview_issue", "grid_publishers", "no_fresh_stereo"))
        if "grid_stamp_ns" in result:
            receipt["detail"] = "已收到本次扫描栅格"
        if receipt != self.build_preview:
            self.build_preview = receipt
            self.record_link("map_preview", session=self.build["session"], **receipt)
        if self.clear_finished_build(self.build, result):
            return
        costmap = result.get("costmap", {})
        scope = COSTMAP_VIEWS[self.costmap_mode.get()]
        is_costmap_png = costmap.get("status") == "sampled"
        if costmap.get("scope") == scope:
            self.build_costmap = None
            age = costmap.get("age_s", 0.) + result.get("stream_timing", {}).get("request_ms", 0.)/1000
            if (is_costmap_png and costmap["boot_id"] == self.boot_id and "preview" in result
                    and age < POSE_DISPLAY_TIMEOUT_S):
                self.build_costmap = (self.build["session"], scope, Geometry(**costmap["geometry"]),
                                      result["preview"], costmap["stamp_ns"])
                self.build_costmap_until = time.monotonic() + POSE_DISPLAY_TIMEOUT_S - age
        if result["status"] not in ("building", "waiting"):
            self.live_png = self.live_geometry = None
            self.build_costmap = None
        elif "preview" in result and not is_costmap_png:
            self.action_error.set("")
            self.live_png = result["preview"]
            self.live_geometry = Geometry(**result["geometry"])
        elif self.live_png and "grid_stamp_ns" not in result:
            detail = "保留上一张扫描图 · " + detail
        self.live_pose = result.get("mapping_pose") if "grid_stamp_ns" in result else None
        self.live_obstacles = result.get("obstacles") if result["status"] == "building" else None
        if self.live_pose:
            self.live_pose_at = time.monotonic()
        if self.live_obstacles:
            self.live_obstacles_at = time.monotonic()
        self.status.set(detail)
        self.draw()
        self.draw_obstacles()

    def displayed_obstacles(self):
        if self.build:
            return self.live_obstacles
        return getattr(self, "obstacle_snapshots", {}).get(self.row["artifact"]) if self.row else None

    def draw_obstacles(self):
        mode = getattr(self, "costmap_mode", None)
        if (mode and mode.get() != "工作台地图" and not self.build) or not (self.build or self.watched):
            self.obstacles_panel.place_forget()
            return
        self.obstacles_panel.place(in_=self.canvas, relx=1., x=-12, y=12, anchor="ne")
        canvas = self.obstacles_canvas
        canvas.delete("all")
        obstacles = self.displayed_obstacles()
        if not obstacles:
            canvas.create_text(100, 77, text="暂无障碍快照", fill="#4a555c")
            return
        geometry = Geometry(**obstacles["geometry"])
        scale = min(196/geometry.width, 151/geometry.height)
        x = (200-geometry.width*scale)/2
        y = (155+geometry.height*scale)/2
        for row, start, end in obstacles["runs"]:
            canvas.create_rectangle(x+start*scale, y-(row+1)*scale, x+end*scale, y-row*scale,
                                    fill="#d85129", width=0)
        pose = self.live_pose if self.build else (vars(self.pose) if self.pose else None)
        if pose and geometry.contains(pose["x"], pose["y"]):
            u, v = geometry.pixel(pose["x"], pose["y"])
            cx, cy = x+u*scale, y-v*scale
            angle = pose["yaw"]-geometry.yaw
            canvas.create_line(cx, cy, cx+14*math.cos(angle), cy-14*math.sin(angle),
                               fill="#005bbb", width=3, arrow="last")
            canvas.create_oval(cx-3, cy-3, cx+3, cy+3, fill="#005bbb", outline="white")
        if not obstacles["runs"]:
            canvas.create_text(100, 77, text="当前窗口未标记障碍", fill="#4a555c")

    def clear_build(self, session):
        path = STORE.parent / "pending-build.json"
        if path.is_file() and json.loads(path.read_bytes())["session"] == session:
            path.unlink(missing_ok=True)
        if self.build and self.build["session"] != session:
            return
        self.live_png = self.live_geometry = self.live_pose = self.live_obstacles = self.build = None
        self.build_costmap = None
        self.build_preview = None
        self.draw_obstacles()
        self.draw()

    def save(self):
        if record := self.saved_build():
            if self.require_online():
                session = record["session"]
                recovering = self.build is None
                place = {k: record[k] for k in ("site", "floor", "name")}
                def done(result):
                    if self.clear_finished_build(record, result):
                        return
                    if result["status"] != "saved":
                        self.status.set("上次建图状态尚未确认 · 可查看上次建图")
                        return
                    self.save_import(place, result)
                    self.clear_build(session)
                def save_owned():
                    if recovering:
                        status = self.remote.call("check-build", session=session)
                        if status["status"] not in ("building", "saved", "save_requested"):
                            return status
                    return self.remote.call("save", session=session, on_event=self.progress.put)
                self.run("正在保存原厂地图", save_owned, done)
        elif self.row and not self.busy:
            self.status.set("当前版本已保存，地图内容无变化")

    def cancel(self):
        record = self.saved_build()
        if not record or not self.require_online():
            return
        session = record["session"]
        if not messagebox.askyesno("结束建图", "结束本次原厂建图会话？", parent=self.root):
            return
        def done(result):
            if result["status"] in ("saved", "save_requested"):
                self.status.set("这次建图已进入保存 · 点「保存地图」查看结果")
                return
            if result["status"] in ("start_requested", "cancel_requested"):
                self.status.set("等待原厂确认这次建图状态 · 可查看上次建图")
                return
            self.clear_build(session)
            self.status.set("已结束建图会话")

        def cancel_owned():
            status = self.remote.call("check-build", session=session)
            if status["status"] != "building":
                return status
            return self.remote.call("cancel", session=session)
        self.run("等待原厂结束建图", cancel_owned, done)

    def select(self):
        if self.row and not self.busy and not self.build:
            self.guard(lambda: self.select_version(self.row["id"]))

    def select_version(self, key):
        self.db.select(key)
        self.refresh(key)
        self.status.set("已切回所选版本 · 点「加载并定位」同步到元仔")

    def load(self):
        if getattr(self, "navigation_only", False) and not self.can_reload_navigation_map():
            return
        if not self.row or self.build or not self.require_online():
            return
        row = self.row
        if row["experiment"]:
            self.status.set("所选实验版本等待扩展区定位验收")
            return
        if not row["native_ready"]:
            self.status.set("请先点「补备份原厂定位数据」")
            return
        if not messagebox.askyesno("加载原厂地图", "将所选版本加载到元仔并设为板端开机地图？", parent=self.root):
            return
        payload = {k: row["metadata"][k] for k in ("map_id", "native_files")}
        self.pose = self.watched = None
        self.pause_layout()
        self.gate = PoseGate(max_gap_ns=6_000_000_000)
        self.draw()
        def done(result):
            self.db.select(row["id"])
            self.db.set_loaded(row["id"])
            self.watched = row
            self.boot_id = result["boot_id"]
            self.restore_grid_edits(row)
            self.check_connection = False
            self.refresh(row["id"])
            self.status.set("定位中 · 等待原厂跟踪和同帧 TF")
        def load_verified():
            self.db.verify_local_native(row["metadata"])
            return self.remote.call("load", **payload)

        self.run("正在加载所选原厂地图", load_verified, done)

    def reset_costmap_feedback(self, label="等待原厂回执"):
        self.last_keepout_feedback = None
        if hasattr(self, "keepout_detail"):
            self.keepout_detail.set(label)
        refresh = getattr(self, "map_refresh", None)
        if refresh:
            refresh.observations = 0
            self.layout_extension = self.layout_artifact = self.live_keepout = None

    def receive_pose(self, result):
        if result.get("boot_id") and result["boot_id"] != self.boot_id:
            self.watched = self.pose = self.live_obstacles = None
            self.reset_costmap_feedback()
            self.pause_layout()
            self.check_connection = True
            self.status.set("已检测到元仔重启 · 正在读取开机地图")
            self.draw()
            self.draw_obstacles()
            return
        timing = result.get("stream_timing") or {}
        if timing.get("request_ms", 0) > POSE_DISPLAY_TIMEOUT_S * 1000:
            self.pose = self.live_obstacles = None
            self.reset_costmap_feedback("回执已过期 · 等待新帧")
            self.wait_for_update_pose()
            self.status.set("定位帧传输延迟 · 等待当前位姿")
            self.write_blue_point_event("delayed_frame", stream_timing=timing, map_id=result.get("map_id"))
            self.draw_obstacles()
            self.draw()
            return
        if keepout := result.get("keepout"):
            if keepout != self.last_keepout_feedback:
                self.record_link("keepout_update", **keepout)
                self.last_keepout_feedback = keepout
            subscribers = keepout.get("costmap_subscribers", {})
            missing = [name for scope, name in (("global", "全局"), ("local", "局部"))
                       if subscribers.get(scope) is False]
            waiting = f"等待原厂{'、'.join(missing)}代价图订阅" if missing else "等待原厂代价图订阅禁行更新"
            labels = {
                "subscribed": f"原厂导航已订阅禁行更新 · {keepout.get('occupied_cells', 0)} 格",
                "waiting_for_subscribers": waiting,
                "waiting_for_map": "禁行同步等待原厂地图一致",
                "other_writer": "已有工作台在同步禁行图",
            }
            detail = labels[keepout["status"]]
            if keepout.get('static_clear_cells'):
                detail += f" · 已发送 {keepout['static_clear_cells']} 格静态空地修正"
            self.keepout_detail.set(detail)
        updated = self.collect_costmap_snapshot(result, timing)
        if result["status"] == "unchanged":
            if updated:
                self.draw()
            return
        sample = PoseSample(**result["pose"]) if "pose" in result else None
        prior = self.gate.previous
        state = self.gate.check(sample, now_ns=result.get("now_ns", 0),
                                matching_map=result["status"] != "lost", tracking=result["status"] == "tracking")
        diagnostics = result.get("pose_diagnostics") or {}
        diagnostic_ns = diagnostics.get("now_ns")
        if diagnostic_ns and diagnostic_ns != self.last_diagnostic_ns:
            self.last_diagnostic_ns = diagnostic_ns
            self.write_blue_point_event("pose_sample", boot_id=self.boot_id, map_id=result.get("map_id"),
                                        tracking=state, pose=result.get("pose"), diagnostics=diagnostics,
                                        detail=result.get("detail"), stream_timing=result.get("stream_timing"))
        if state in ("jump", "out_of_order") or (state != self.last_pose_state and
                                                  (state == "lost" or self.last_pose_state == "lost")):
            self.write_blue_point_event("incoming_" + state, boot_id=self.boot_id,
                                        map_id=result.get("map_id"), now_ns=result.get("now_ns"),
                                        detail=result.get("detail"), pose_source=result.get("pose_source"),
                                        before=vars(prior) if prior else None, after=result.get("pose"),
                                        last_render=self.last_blue_point)
        self.last_pose_state = state
        self.pose = sample if state == "localized" else None
        changed_obstacles = False
        if not (self.resuming_layout and state == "localizing" and sample and result["status"] == "tracking"):
            self.resuming_layout = False
            changed_obstacles = self.collect_map_observation(result, self.pose)
        if self.pose:
            self.pose_at = time.monotonic()
            label = "定位已核对" if self.layout_reference else "原厂跟踪中"
            self.status.set(f"{label} · x {sample.x:.2f} m  y {sample.y:.2f} m  朝向 {math.degrees(sample.yaw):.1f}°")
        else:
            labels = {"lost": "定位丢失", "jump": "检测到位姿跳变", "localizing": "定位中", "out_of_order": "定位时间戳倒退"}
            self.status.set(labels[state] + (" · "+result["detail"] if result.get("detail") else ""))
        self.draw()
        if changed_obstacles:
            self.draw_obstacles()

    def pause_layout(self):
        self.layout_reference = self.layout_pose = self.layout_extension = self.layout_artifact = None
        self.resuming_layout = False
        self.finish_map_refresh("核对蓝箭头后可开始更新")

    def wait_for_update_pose(self):
        refresh = getattr(self, "map_refresh", None)
        if refresh:
            refresh.observations = 0
            self.layout_extension = self.layout_artifact = self.live_keepout = None
            self.layout_detail.set("等待新鲜位姿 · 地图暂缓写入，代价图仍可查看")

    def finish_map_refresh(self, detail):
        self.map_refresh = None
        self.costmap_read_scope = "map"
        self.layout_extension = self.layout_artifact = self.live_keepout = None
        if hasattr(self, "layout_button"):
            self.layout_button.configure(text="开始更新地图和代价图")
            self.layout_detail.set(detail)

    def toggle_layout(self):
        if getattr(self, "chat_replay", None):
            return
        if getattr(self, "map_refresh", None):
            self.finish_map_refresh("已停止更新 · 保留最后的地图和代价图")
            return
        if (self.build or self.check_connection or not self.pose or time.monotonic()-self.pose_at > 1
                or not self.boot_id or not self.watched or not self.row or not self.row.get("native_ready")
                or self.row.get("experiment") or self.watched["artifact"] != self.row["artifact"]):
            self.layout_detail.set("等待当前地图的新鲜位姿")
            return
        identity = self.boot_id, self.watched["artifact"]
        if not self.layout_reference or self.layout_reference[:2] != identity:
            self.db.loaded(self.watched["id"], {"boot_id": self.boot_id, "pose": vars(self.pose), "verified_by": "operator"})
            self.layout_reference = *identity, self.pose
        self.layout_pose = self.pose
        mode = getattr(self, "costmap_mode", None)
        scope = "local" if mode and COSTMAP_VIEWS[mode.get()] == "local" else "global"
        self.map_refresh = MapRefresh(identity, self.row["id"], self.pose.stamp_ns, scope=scope)
        self.layout_extension = self.layout_artifact = self.live_keepout = None
        self.refresh_keepout_mask(self.watched, identity, self.db.read_live_keepout(identity[1]))
        self.layout_button.configure(text="停止更新地图和代价图")
        self.layout_detail.set("正在持续更新 · 等待原厂观测")
        self.draw()

    def collect_map_observation(self, result, pose):
        if not self.layout_reference:
            return False
        boot, artifact, reference = self.layout_reference
        if (not self.watched or self.watched["artifact"] != artifact or self.boot_id != boot
                or result.get("status") == "lost" or (pose and not same_pose_solution(self.layout_pose, pose))):
            self.pause_layout()
            self.layout_detail.set("地图更新已暂停 · 请重新核对蓝箭头")
            return False
        if not pose:
            self.wait_for_update_pose()
            return False
        self.layout_pose = pose
        refresh = getattr(self, "map_refresh", None)
        if not refresh:
            return False
        observation = result.get("layout")
        if not observation:
            return False
        stamp = observation["stamp_ns"]
        now = result["now_ns"]
        if not refresh.clicked_ns < stamp <= now <= stamp + 1_000_000_000:
            return False
        if refresh.observations and stamp - refresh.last_stamp_ns < 400_000_000:
            return False
        if refresh.observations and stamp - refresh.last_stamp_ns > 2_000_000_000:
            self.layout_extension = self.layout_artifact = self.live_keepout = None
            refresh.observations = 0
        if not self.observe_layout(observation, extend_only=not same_pose_solution(reference, pose), artifact=artifact):
            self.layout_extension = self.layout_artifact = self.live_keepout = None
            refresh.observations = 0
            return False
        self.observe_keepout(result)
        if not refresh.observations:
            refresh.first_stamp_ns = stamp
        refresh.last_stamp_ns = stamp
        refresh.observations += 1
        if refresh.observations < 3:
            self.layout_detail.set(f"采集当前地图 · 已确认 {refresh.observations}/3 帧")
            return False

        extension = self.layout_extension
        _, keepout, previous = self.live_keepout
        if (stamp - refresh.first_stamp_ns < 2 * keepout.interval_ns
                and any(value == 100 and count < keepout.confirmations for value, count, _ in keepout.evidence.values())):
            self.layout_detail.set("采集当前地图 · 等待新障碍确认")
            return False
        occupied = {cell: value for cell, value in keepout.confirmed.items() if value == 100}
        changed_layout = extension.confirmed != self.layout_saved or extension.cell_types != self.layout_types
        if changed_layout or occupied != previous:
            self.layout_saved, self.layout_types, saved = self.db.save_map_update(
                artifact, boot, stamp, layout=(self.layout_saved, extension.confirmed, self.layout_types, extension.cell_types),
                keepout=(previous, occupied))
            extension.confirmed = self.layout_saved.copy()
            extension.cell_types = self.layout_types.copy()
            for cell in occupied.keys() - saved.keys():
                keepout.confirmed.pop(cell, None)
            keepout.confirmed.update(saved)
            self.live_keepout = refresh.identity, keepout, saved
            self.refresh_keepout_mask(self.watched, refresh.identity, saved)
            if changed_layout:
                self.render_layout()
        obstacles = result.get("obstacles")
        changed_obstacles = self.displayed_obstacles() != obstacles
        if changed_obstacles:
            self.obstacle_snapshots[artifact] = obstacles
        self.layout_detail.set("正在持续更新 · 再点一次停止")
        return changed_obstacles

    def requested_costmap_scope(self):
        if getattr(self, "chat_replay", None) or not self.row:
            return "map"
        if edit := self.pending_costmap_readback():
            return "local" if "global" in edit["readback"] else "global"
        manual = getattr(self, "costmap_read_scope", "map")
        if manual != "map":
            return manual
        refresh = getattr(self, "map_refresh", None)
        if refresh and self.row["id"] == refresh.version:
            return refresh.scope
        return "map"

    def pending_costmap_readback(self):
        edit = getattr(self, "costmap_edit", None)
        if (edit and len(edit['readback']) < 2 and self.watched
                and self.row['artifact'] == self.watched['artifact'] == edit['artifact']):
            return edit
        return None

    def collect_costmap_snapshot(self, result, timing):
        scope = self.requested_costmap_scope()
        if scope == "map":
            return False
        refresh = getattr(self, "map_refresh", None)
        if refresh and self.row["id"] != refresh.version:
            refresh = None
        boot, artifact = refresh.identity if refresh else (self.boot_id, self.row["artifact"])
        costmap = result.get("costmap", {})
        body = result.get("preview")
        if (costmap.get("scope") != scope or costmap.get("status") != "sampled"
                or costmap.get("boot_id") != boot or not body
                or (refresh and costmap["stamp_ns"] <= refresh.clicked_ns)
                or costmap["age_s"] + timing.get("request_ms", 0)/1000 >= POSE_DISPLAY_TIMEOUT_S):
            return False
        edit = self.pending_costmap_readback()
        if edit:
            readback = costmap.get('edit_readback', {})
            if readback.get('id') != edit['check']['id']:
                return False
            edit['readback'][scope] = {**readback, 'stamp_ns': costmap['stamp_ns']}
            if len(edit['readback']) == 2:
                self.record_link('manual_edit_readback', artifact=artifact, edit=edit['check'],
                                 value=edit['value'], scopes=edit['readback'])
                text = '原厂同格读回 · ' + ' | '.join(
                    f'{name} {summarize_edit_readback(edit["readback"][key])}'
                    for key, name in (('global', '全局'), ('local', '局部')))
                for view in self.open_views:
                    if view.costmap_edit is edit and view.row and view.row['artifact'] == artifact:
                        view.edit_readback_detail.set(text)
        key = scope, artifact
        geometry = Geometry(**costmap["geometry"])
        prior = self.costmap_snapshots.get(key)
        if not prior or prior[2:4] != (geometry, body):
            self.db.save_costmap_snapshot(*key, geometry, body, costmap["stamp_ns"])
        else:
            geometry, body = prior[2:4]
        self.costmap_snapshots[key] = (*key, geometry, body, costmap["stamp_ns"])
        if getattr(self, "costmap_read_scope", "map") == scope:
            self.costmap_read_scope = "map"
        elif refresh:
            refresh.next_scope(time.monotonic())
        return True

    def observe_layout(self, observation, *, extend_only, artifact):
        if artifact != self.layout_artifact:
            from t1_map_replay import archived_cells

            row = self.watched
            geometry = Geometry.factory(row["metadata"])
            self.layout_extension = GridExtension(geometry, archived_cells(row["png"]),
                                                  interval_ns=0, update_layout=True, min_occupied_component=3)
            self.layout_artifact = artifact
            self.layout_saved, self.layout_types = self.db.read_layout_state(artifact)
            self.layout_extension.confirmed = self.layout_saved.copy()
            self.layout_extension.cell_types = self.layout_types.copy()
        stamp = observation["stamp_ns"]
        body = observation.get("body_xy") if extend_only else None
        if extend_only and body is None:
            self.layout_detail.set("等待续建区域的同帧机身位姿")
            return
        extension = self.layout_extension
        patch = registered_layout(extension.geometry, observation)
        if patch is None:
            extension.observe(None, None, stamp_ns=0, pose_stamp_ns=0, trusted=False)
            self.layout_detail.set("人员遮挡 · 等待无遮挡观测")
            return
        # The board registers each observation with TF at its own timestamp
        # and checks consistency with the tracked pose before sending it.
        outcome = extension.observe(*patch, stamp_ns=stamp, pose_stamp_ns=stamp, trusted=True, extend_from=body)
        if outcome == "overlap_rejected":
            self.layout_detail.set("等待与已保存地图连通的空地观测")
        elif outcome == "waiting_for_body_observation":
            self.layout_detail.set("等待机器人所在区域的空地观测")
        return outcome == "observed"

    def render_layout(self):
        self.layout_image = self.layout_geometry = None
        if not self.row:
            return
        self.layout_geometry, self.layout_image = render_saved_layout(self.row, self.db.read_layout(self.row["artifact"]))

    def show_costmap_edits(self, row, edits):
        self.manual_costmap_overlay = None
        occupied = [cell for cell, value in edits.items() if value == 100]
        if occupied:
            geometry = Geometry.factory(row["metadata"])
            overlay = Image.new("RGBA", (geometry.width, geometry.height))
            for u, v in occupied:
                overlay.putpixel((u, geometry.height - v - 1), (110, 46, 175, 210))
            output = io.BytesIO()
            overlay.save(output, format="PNG")
            self.manual_costmap_overlay = geometry, output.getvalue()

    def restore_grid_edits(self, row):
        artifact = row['artifact']
        edits = self.db.read_grid_edits(artifact)
        if any(edits):
            self.refresh_keepout_mask(row, (self.boot_id, artifact), self.db.read_live_keepout(artifact), edits=edits)

    def refresh_keepout_mask(self, row, identity, occupied, *, edits=None):
        artifact = row['artifact']
        layout, types = self.db.read_layout_state(artifact)
        map_edits, costmap_edits = self.db.read_grid_edits(artifact) if edits is None else edits
        manual = map_edits | costmap_edits
        mask = live_keepout_mask(row, occupied | manual, footprint_m=self.keepout_footprint_m)
        mask['static_clear'] = static_clear_mask(row, layout, types, edits=manual)
        edit = getattr(self, 'costmap_edit', None)
        if edit and edit['artifact'] == artifact:
            mask['edit_check'] = edit['check']
        self.keepout_mask = identity, mask

    def observe_keepout(self, result):
        record = getattr(self, "live_keepout", None)
        row = self.watched
        artifact = row["artifact"]
        identity = self.boot_id, artifact
        if not record or record[0] != identity:
            from t1_map_replay import archived_cells

            geometry = Geometry.factory(row["metadata"])
            extension = GridExtension(geometry, archived_cells(row["png"]), update_layout=True,
                                      min_occupied_component=3, keep_new_structures=False,
                                      clear_interval_ns=400_000_000)
            active = self.db.read_live_keepout(artifact)
            extension.confirmed = active.copy()
            record = self.live_keepout = (identity, extension, active)
        _, extension, _ = record
        observation = result.get("layout")
        now = result["now_ns"]
        if extension.start_ns is not None and now - extension.start_ns > extension.interval_ns + 1_000_000_000:
            extension.observe(None, None, stamp_ns=0, pose_stamp_ns=0, trusted=False)
        if observation is None or observation.get("body_xy") is None or not 0 <= now - observation["stamp_ns"] <= 1_000_000_000:
            return
        stamp = observation["stamp_ns"]
        if extension.start_ns is not None and stamp-extension.start_ns < extension.clear_interval_ns:
            return
        patch = registered_layout(extension.geometry, observation)
        if patch is None:
            extension.observe(None, None, stamp_ns=0, pose_stamp_ns=0, trusted=False)
            return
        # Ignore measurements inside the body footprint. The registered depth
        # frame still has to report the old obstacle cell as free to clear it.
        u, v = extension.geometry.pixel(*observation["body_xy"])
        radius = self.keepout_footprint_m/extension.geometry.resolution
        body = ((x, y) for x in range(math.floor(u-radius), math.ceil(u+radius))
                for y in range(math.floor(v-radius), math.ceil(v+radius))
                if math.hypot(x+.5-u, y+.5-v) <= radius)
        extension.observe(*patch, stamp_ns=stamp, pose_stamp_ns=stamp, trusted=True, dynamic=body)

    def delete(self):
        if self.row and not self.busy and not self.build and messagebox.askyesno("删除旧版", "删除所选地图版本？", parent=self.root):
            def commit():
                self.db.delete(self.row["id"])
                self.refresh()
                self.status.set("指定旧版已删除")
            self.guard(commit)

    def configure(self):
        if self.busy:
            return
        def commit():
            self.db.configure(int(self.interval.get()), int(self.retention.get()) if self.retention.get() else None)
            self.db.prune()
            self.refresh()
            self.status.set("保存间隔和旧版保留数已应用")
        self.guard(commit)

    def edit_settings(self):
        if self.busy:
            return
        parent = self.root.winfo_toplevel()
        interval = simpledialog.askinteger("地图设置", "自动检查间隔（秒，0 为关闭）",
                                           initialvalue=int(self.interval.get()), minvalue=0, parent=parent)
        if interval is None:
            return
        keep = simpledialog.askstring("地图设置", "旧版保留数（空白为不限）",
                                      initialvalue=self.retention.get(), parent=parent)
        if keep is None:
            return
        self.interval.set(interval)
        self.retention.set(keep.strip())
        self.configure()

    def saved_edit(self, key, same=False):
        row = self.db.read(key)
        if self.watched and row["artifact"] == self.watched["artifact"] and not row["experiment"]:
            self.db.set_loaded(key)
            self.watched = row
        self.db.prune()
        self.refresh(key)
        status = self.nav_status if self.navigation_only else self.status
        status.set("地图内容无变化" if same else "地标和地图版本已保存")

    def edit_landmark(self, mode):
        status = self.nav_status if self.navigation_only else self.status
        parent = self.root.winfo_toplevel()

        def editing_busy():
            if self.navigation_only:
                return bool(self.nav_run or self.chat_replay or self.build or self.pending_action
                            or (self.busy and not self.background))
            return bool(self.build or self.busy)

        if not self.row:
            status.set("请先选中地图版本")
            return
        if editing_busy():
            status.set("等当前地图操作结束后再编辑地标")
            return
        row = self.row
        index = self.landmarks.curselection()
        item = self.landmark_index[index[0]] if index else None
        if mode in ("edit", "delete") and not item:
            status.set("请先在列表中选择地标")
            return
        if mode == "delete":
            if messagebox.askyesno("删除地标", f"删除「{item['name']}」及其连通关系？", parent=parent):
                visual = json.loads(encode(row["visual"]))
                visual["landmarks"] = [p for p in visual["landmarks"] if p["id"] != item["id"]]
                visual["connections"] = [p for p in visual["connections"] if item["id"] not in (p["from"], p["to"])]
                self.guard(lambda: self.saved_edit(self.db.commit(row["id"], visual)))
            return
        if mode == "nav-point" and (self.nav_goal is None or self.nav_press is not None):
            status.set("先在地图上选好位置和停靠朝向")
            return
        if mode == "point" and not self.point:
            status.set("先在地图上点击位置")
            return
        if mode == "robot" and (not self.pose or time.monotonic()-self.pose_at > 2.5
                                or not self.watched or self.watched["artifact"] != row["artifact"]):
            self.status.set("等待所选地图的可信位姿")
            return
        from math import degrees, radians
        if mode == "edit":
            landmark = json.loads(encode(item))
        else:
            if mode == "nav-point":
                x, y, yaw = self.nav_goal
            elif mode == "point":
                x, y, yaw = *self.point, 0.
            else:
                x, y, yaw = self.pose.x, self.pose.y, self.pose.yaw
            landmark = {"id": uuid4().hex, "name": "", "notes": "", "photos": [],
                        "pose": {"x_m": x, "y_m": y, "yaw_rad": yaw}}
        win = tk.Toplevel(self.root)
        win.title("地标")
        win.transient(parent)
        win.grab_set()
        form = ttk.Frame(win, padding=12)
        form.pack()
        values = {}
        for i, (key, label, initial) in enumerate((
            ("name", "名称", landmark["name"]), ("notes", "备注", landmark["notes"]),
            ("x_m", "X（米）", landmark["pose"]["x_m"]), ("y_m", "Y（米）", landmark["pose"]["y_m"]),
            ("yaw", "停靠朝向（度）", degrees(landmark["pose"]["yaw_rad"])),
        )):
            ttk.Label(form, text=label).grid(row=i, column=0, sticky="w", padx=(0, 12), pady=4)
            var = values[key] = tk.StringVar(value=initial)
            ttk.Entry(form, textvariable=var, width=46).grid(row=i, column=1, sticky="ew")
        photos = {key: self.db.photo(key) for key in landmark["photos"]}
        display = tk.Listbox(form, height=4, exportselection=False)
        display.grid(row=5, column=1, sticky="ew")
        photo_preview = ttk.Label(form)
        photo_preview.grid(row=6, column=1)

        def list_photos():
            display.delete(0, "end")
            for i in range(len(photos)):
                display.insert("end", f"照片 {i+1}")

        def display_photo(event=None):
            picked = display.curselection()
            if not picked:
                photo_preview.configure(image="")
                return
            with Image.open(io.BytesIO(list(photos.values())[picked[0]])) as image:
                image.thumbnail((320, 180))
                photo_preview.image = ImageTk.PhotoImage(image)
            photo_preview.configure(image=photo_preview.image)

        def add_photo(body):
            image_size(body, {"PNG", "JPEG"})
            photos[digest(body)] = body
            list_photos()
            display.selection_set(len(photos)-1)
            display_photo()

        def upload():
            for path in filedialog.askopenfilenames(parent=win, filetypes=[("照片", "*.png *.jpg *.jpeg")]):
                add_photo(Path(path).read_bytes())

        def camera():
            if self.require_online():
                self.run("正在从元仔右目取图", lambda: self.remote.call("photo"),
                         lambda result: add_photo(result["image"]) if win.winfo_exists() else None)

        def remove():
            picked = display.curselection()
            if picked:
                photos.pop(list(photos)[picked[0]])
                list_photos()
                display_photo()

        def finish():
            if editing_busy():
                raise ValueError("请等待当前地图或相机操作返回")
            if self.navigation_only and (not self.row or self.row["id"] != row["id"]):
                raise ValueError("地图版本已切换，请在当前版本重新选点")
            landmark.update(name=values["name"].get().strip(), notes=values["notes"].get(), photos=list(photos),
                            pose={"x_m": float(values["x_m"].get()), "y_m": float(values["y_m"].get()),
                                  "yaw_rad": heading(radians(float(values["yaw"].get())))})
            landmark.pop("review", None)
            visual = json.loads(encode(row["visual"]))
            visual["landmarks"] = [p if p["id"] != landmark["id"] else landmark for p in visual["landmarks"]]
            if mode != "edit":
                visual["landmarks"].append(landmark)
            key = self.db.commit(row["id"], visual, photos=photos.values())
            win.destroy()
            self.saved_edit(key, same=(key == row["id"]))

        def checked(fn):
            try:
                fn()
            except (ValueError, OSError, RuntimeError) as error:
                messagebox.showerror("地标", str(error), parent=win)

        actions = ttk.Frame(form)
        actions.grid(row=7, column=0, columnspan=2, pady=(8, 0))
        def use_point():
            values["x_m"].set(self.point[0])
            values["y_m"].set(self.point[1])

        for label, fn in (("上传照片", upload), ("机载拍照", camera), ("移除照片", remove), ("保存地标", finish)):
            self.button(actions, label, lambda f=fn: checked(f))
        if mode == "edit" and self.point:
            self.button(actions, "使用图上选点", use_point)
        display.bind("<<ListboxSelect>>", display_photo)
        list_photos()
        if photos:
            display.selection_set(0)
            display_photo()

    def connections(self):
        if self.busy or self.build or not self.row or len(self.landmark_index) < 2:
            return
        row = self.row
        visual = json.loads(encode(row["visual"]))
        labels = {f"{i+1}. {p['name']}": p["id"] for i, p in enumerate(self.landmark_index)}
        reverse = {v: k for k, v in labels.items()}
        win = tk.Toplevel(self.root)
        win.title("同层连通关系")
        win.transient(self.root)
        win.grab_set()
        form = ttk.Frame(win, padding=12)
        form.pack(fill="both", expand=True)
        listing = tk.Listbox(form, width=48, height=8, exportselection=False)
        listing.pack(fill="x", pady=(0, 8))

        def refresh():
            listing.delete(0, "end")
            for link in visual["connections"]:
                arrow = " ↔ " if link["bidirectional"] else " → "
                listing.insert("end", reverse[link["from"]] + arrow + reverse[link["to"]])

        start = ttk.Combobox(form, values=list(labels), state="readonly")
        end = ttk.Combobox(form, values=list(labels), state="readonly")
        start.pack(anchor="w", pady=2)
        end.pack(anchor="w", pady=2)
        start.current(0)
        end.current(1)
        both = tk.BooleanVar(value=True)
        ttk.Checkbutton(form, text="双向连通", variable=both).pack(anchor="w")

        def add():
            visual["connections"].append({"from": labels[start.get()], "to": labels[end.get()],
                                          "bidirectional": both.get(), "evidence_ref": None})
            refresh()

        def remove():
            index = listing.curselection()
            if index:
                del visual["connections"][index[0]]
                refresh()

        def save():
            try:
                key = self.db.commit(row["id"], visual)
            except ValueError as error:
                messagebox.showerror("连通关系", str(error), parent=win)
                return
            win.destroy()
            self.saved_edit(key, same=(key == row["id"]))

        actions = ttk.Frame(form)
        actions.pack(pady=8)
        for label, fn in (("新增连接", add), ("移除连接", remove), ("保存", save)):
            self.button(actions, label, fn)
        refresh()


if __name__ == "__main__":
    from teach_t1_board import main

    main(["--map", *sys.argv[1:]])
