"""Transactional storage and metric geometry for independent T1 site maps."""

import hashlib
import io
import json
import math
import sqlite3
import struct
import time
from pathlib import Path, PurePosixPath
import os
import stat
from zipfile import BadZipFile, ZipFile
from contextlib import contextmanager
from dataclasses import dataclass
from uuid import uuid4

import numpy as np
from PIL import Image

from .t1_factory_map import MAP_ID
from .t1_semantic_costmap import STRUCTURE


PREVIEW_HEADER = struct.Struct("!4sII")
PREVIEW_MAGIC = b"LMP1"
MAX_PREVIEW_PNG = 32 * 1024**2
MAX_PREVIEW_METADATA = 128 * 1024


def digest(body):
    return hashlib.sha256(body).hexdigest()


def encode(value):
    return json.dumps(value, sort_keys=True, ensure_ascii=False, allow_nan=False)


def write_record(path, value):
    temporary = path.with_name(f".{path.name}.{uuid4().hex}")
    try:
        with temporary.open("x", encoding="utf-8") as output:
            output.write(encode(value))
            output.flush()
            os.fsync(output.fileno())
        temporary.replace(path)
        if os.name == "posix":
            directory = os.open(path.parent, os.O_RDONLY)
            try:
                os.fsync(directory)
            finally:
                os.close(directory)
    finally:
        temporary.unlink(missing_ok=True)


def heading(value):
    return math.atan2(math.sin(value), math.cos(value))


def site_map_identity(row):
    return {"map_id": row["metadata"]["map_id"], "native_files": row["metadata"]["native_files"],
            "version": row["id"], "frame": "map"}


def site_navigation_payload(row, boot_id, pose, goal):
    return {**site_map_identity(row), "boot_id": boot_id,
            "reference_pose": vars(pose), "goal": goal}


@dataclass(frozen=True)
class Geometry:
    width: int
    height: int
    resolution: float
    x: float
    y: float
    yaw: float
    frame: str = "map"

    def __post_init__(self):
        if (type(self.width) is not int or type(self.height) is not int
                or self.width < 1 or self.height < 1 or self.width * self.height > 16_000_000
                or not all(math.isfinite(v) for v in (self.resolution, self.x, self.y, self.yaw))
                or self.resolution <= 0 or self.frame != "map"):
            raise ValueError("地图几何无效")

    @classmethod
    def factory(cls, metadata):
        info = metadata["map_info"]
        origin = info["origin"]
        return cls(info["width"], info["height"], info["resolution"],
                   origin["x"], origin["y"], origin["yaw"])

    def world(self, u, v):
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        return (self.x + self.resolution * (c*u - s*v),
                self.y + self.resolution * (s*u + c*v))

    def pixel(self, x, y):
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        dx, dy = x-self.x, y-self.y
        return ((c*dx + s*dy)/self.resolution, (-s*dx + c*dy)/self.resolution)

    def contains(self, x, y):
        u, v = self.pixel(x, y)
        return 0 <= u < self.width and 0 <= v < self.height


def image_size(body, formats, limit=32 * 1024**2):
    if not 0 < len(body) <= limit:
        raise ValueError("图片大小超出范围")
    with Image.open(io.BytesIO(body)) as image:
        if image.format not in formats or image.width * image.height > 32_000_000:
            raise ValueError("图片格式或尺寸无效")
        size = image.size
        image.verify()
    return size


def render_grid(cells):
    cells = np.asarray(cells)
    pixels = np.where(cells < 0, 160, np.rint(255*(1-cells/100))).astype(np.uint8)
    result = io.BytesIO()
    Image.fromarray(pixels[::-1]).save(result, "PNG")
    return result.getvalue()


def safe_native_member(name):
    path = PurePosixPath(name)
    return bool(path.parts) and not path.is_absolute() and ".." not in path.parts and (
        "\\" not in name and ":" not in name and name == path.as_posix())


def native_inventory(root):
    """Hash in chunks and confirm the factory directory did not change mid-read."""
    if not root.is_dir() or root.is_symlink():
        raise ValueError("原厂地图目录不可读")

    def list_files():
        members = {}
        for path in sorted(root.rglob("*")):
            info = path.lstat()
            if stat.S_ISDIR(info.st_mode):
                continue
            name = path.relative_to(root).as_posix()
            if not stat.S_ISREG(info.st_mode) or not safe_native_member(name):
                raise ValueError(f"原厂地图目录包含不支持的文件：{name}")
            members[name] = info.st_size, info.st_mtime_ns, info.st_ino
        return members

    before = list_files()
    hashes = {}
    for name in before:
        with (root/name).open("rb") as body:
            hashes[name] = stream_digest(body)
    if before != list_files():
        raise ValueError("原厂地图目录仍在写入，请重试备份")
    return hashes, {name: fields[0] for name, fields in before.items()}


def stream_digest(body):
    checksum = hashlib.sha256()
    for chunk in iter(lambda: body.read(1024 * 1024), b""):
        checksum.update(chunk)
    return checksum.hexdigest()


def verify_native(metadata, body):
    if body is None:
        if metadata.get("native_files") and metadata.get("native_storage") != "directory":
            raise ValueError("原厂清单缺少对应文件")
        return
    manifest = metadata["native_files"]
    try:
        archive_file = ZipFile(io.BytesIO(body))
    except BadZipFile as error:
        raise ValueError("原厂数据归档无法读取") from error
    with archive_file as archive:
        files = archive.infolist()
        if len(files) != len(manifest) or sum(f.file_size for f in files) > 512 * 1024**2:
            raise ValueError("原厂文件清单大小异常")
        for item in files:
            name = item.filename
            path = PurePosixPath(name)
            if (path.is_absolute() or ".." in path.parts or "\\" in name or item.is_dir()
                    or manifest.get(name) != digest(archive.read(item))):
                raise ValueError("原厂数据文件校验失败")
        if set(archive.namelist()) != set(manifest):
            raise ValueError("原厂数据归档文件不完整")


def empty_visual():
    return {"landmarks": [], "connections": []}


def validate_visual(visual, geometry, photos):
    ids = set()
    for row in visual["landmarks"]:
        key = row["id"]
        pose = row["pose"]
        if (not MAP_ID.fullmatch(key) or key in ids or not row["name"].strip()
                or not isinstance(row["notes"], str)
                or not all(type(pose[k]) in (float, int) and math.isfinite(pose[k])
                           for k in ("x_m", "y_m", "yaw_rad"))
                or (not row.get("review") and not geometry.contains(pose["x_m"], pose["y_m"]))
                or len(set(row["photos"])) != len(row["photos"])
                or any(photo not in photos for photo in row["photos"])):
            raise ValueError("地标位置、名称或照片无效")
        ids.add(key)
    arcs = set()
    for link in visual["connections"]:
        a, b = link["from"], link["to"]
        if a == b or a not in ids or b not in ids or type(link["bidirectional"]) is not bool:
            raise ValueError("连通关系须连接同层的两个地标")
        directions = {(a, b), (b, a)} if link["bidirectional"] else {(a, b)}
        if arcs & directions:
            raise ValueError("连通关系重复")
        arcs.update(directions)


def migrate_visual(visual, geometry, same_frame, transform=None):
    """Transform is old→new SE(2), supplied only with independently verified evidence."""
    result = json.loads(encode(visual))
    if transform is not None:
        dx, dy, yaw = transform["se2"]
        if not transform.get("verified_evidence") or not all(map(math.isfinite, (dx, dy, yaw))):
            raise ValueError("缺少已验证的地图坐标变换")
    for row in result["landmarks"]:
        pose = row["pose"]
        if transform is not None and not row.get("review"):
            x, y = pose["x_m"], pose["y_m"]
            c, s = math.cos(yaw), math.sin(yaw)
            pose.update(x_m=dx+c*x-s*y, y_m=dy+s*x+c*y, yaw_rad=heading(pose["yaw_rad"]+yaw))
        if (not same_frame and transform is None) or not geometry.contains(pose["x_m"], pose["y_m"]):
            row["review"] = True
    return result


class MapWorkspace:
    def __init__(self, path):
        path.parent.mkdir(parents=True, exist_ok=True)
        self.path = path
        with self.db() as db:
            db.executescript("""
                CREATE TABLE IF NOT EXISTS maps(
                    id TEXT PRIMARY KEY, site TEXT NOT NULL, floor TEXT NOT NULL, name TEXT NOT NULL,
                    current TEXT, UNIQUE(site, floor, name));
                CREATE TABLE IF NOT EXISTS artifacts(
                    id TEXT PRIMARY KEY, metadata TEXT NOT NULL, png BLOB NOT NULL, native BLOB);
                CREATE TABLE IF NOT EXISTS photos(id TEXT PRIMARY KEY, body BLOB NOT NULL);
                CREATE TABLE IF NOT EXISTS versions(
                    id TEXT PRIMARY KEY, map_id TEXT NOT NULL REFERENCES maps(id), parent TEXT,
                    created INTEGER NOT NULL, artifact TEXT NOT NULL REFERENCES artifacts(id),
                    visual TEXT NOT NULL, hash TEXT NOT NULL, experiment INTEGER NOT NULL,
                    evidence TEXT, UNIQUE(id, map_id));
                CREATE TABLE IF NOT EXISTS settings(
                    id INTEGER PRIMARY KEY CHECK(id=1), selected TEXT, loaded TEXT, interval INTEGER,
                    keep INTEGER, previous TEXT);
                INSERT OR IGNORE INTO settings(id,selected,loaded,interval,keep) VALUES (1, NULL, NULL, 0, NULL);
                CREATE TABLE IF NOT EXISTS verified_layout(
                    artifact TEXT PRIMARY KEY REFERENCES artifacts(id) ON DELETE CASCADE,
                    cells TEXT NOT NULL, cell_types TEXT NOT NULL);
                CREATE TABLE IF NOT EXISTS live_keepout(
                    artifact TEXT PRIMARY KEY REFERENCES artifacts(id) ON DELETE CASCADE,
                    boot_id TEXT NOT NULL, stamp_ns INTEGER NOT NULL, cells TEXT NOT NULL);
                CREATE TABLE IF NOT EXISTS costmap_snapshots(
                    artifact TEXT NOT NULL REFERENCES artifacts(id) ON DELETE CASCADE,
                    scope TEXT NOT NULL, geometry TEXT NOT NULL, png BLOB NOT NULL, stamp_ns INTEGER NOT NULL,
                    PRIMARY KEY(artifact, scope));
                CREATE TABLE IF NOT EXISTS manual_grid_cells(
                    artifact TEXT NOT NULL REFERENCES artifacts(id) ON DELETE CASCADE,
                    layer TEXT NOT NULL CHECK(layer IN ('map', 'costmap')),
                    u INTEGER NOT NULL, v INTEGER NOT NULL, value INTEGER NOT NULL CHECK(value IN (0, 100)),
                    PRIMARY KEY(artifact, layer, u, v));
                CREATE TABLE IF NOT EXISTS manual_grid_undo(
                    artifact TEXT PRIMARY KEY REFERENCES artifacts(id) ON DELETE CASCADE,
                    layer TEXT NOT NULL, previous TEXT NOT NULL);
            """)
            columns = {row["name"] for row in db.execute("PRAGMA table_info(settings)")}
            if "previous" not in columns:
                db.execute("ALTER TABLE settings ADD COLUMN previous TEXT")

    @contextmanager
    def db(self, write=False):
        db = sqlite3.connect(self.path, timeout=15)
        db.row_factory = sqlite3.Row
        try:
            db.execute("PRAGMA foreign_keys = ON")
            db.execute("PRAGMA synchronous = EXTRA")
            if write:
                db.execute("BEGIN IMMEDIATE")
            with db:
                yield db
        finally:
            db.close()

    def list(self):
        with self.db() as db:
            maps = [dict(row) for row in db.execute("SELECT * FROM maps ORDER BY site,floor,name")]
            for item in maps:
                item["versions"] = [dict(row) for row in db.execute(
                    "SELECT id,parent,created,experiment,evidence FROM versions WHERE map_id=? ORDER BY created DESC",
                    (item["id"],))]
            return maps, dict(db.execute("SELECT * FROM settings").fetchone())

    def native_directory(self, metadata):
        return self.path.parent / "native" / digest(encode(metadata["native_files"]).encode("utf-8"))

    def place_native_directory(self, metadata, incoming):
        expected = metadata["native_files"], metadata["native_sizes"]
        target = self.native_directory(metadata)
        if native_inventory(incoming) != expected:
            raise ValueError("原厂地图文件与传输清单不一致")
        target.parent.mkdir(exist_ok=True)
        if not target.exists():
            try:
                os.rename(incoming, target)
            except OSError:
                if not target.is_dir():
                    raise
        if native_inventory(target) != expected:
            raise ValueError("本机原厂定位文件校验失败")

    def native_ready(self, metadata, legacy):
        if legacy is not None:
            return True
        if metadata.get("native_storage") != "directory":
            return False
        sizes = metadata.get("native_sizes", {})
        if not sizes or set(sizes) != set(metadata.get("native_files", {})):
            return False
        folder = self.native_directory(metadata)
        if not folder.is_dir() or folder.is_symlink():
            return False
        for name, size in sizes.items():
            if not safe_native_member(name):
                return False
            try:
                info = (folder/name).lstat()
            except OSError:
                return False
            if not stat.S_ISREG(info.st_mode) or info.st_size != size:
                return False
        return True

    def verify_local_native(self, metadata):
        if metadata.get("native_storage") == "directory":
            if native_inventory(self.native_directory(metadata)) != (metadata["native_files"], metadata["native_sizes"]):
                raise ValueError("本机原厂定位文件校验失败，请补备份")

    def _read(self, db, version):
        row = db.execute("""SELECT v.*, m.site,m.floor,m.name, a.metadata,a.png,a.native
                            FROM versions v JOIN maps m ON m.id=v.map_id
                            JOIN artifacts a ON a.id=v.artifact WHERE v.id=?""", (version,)).fetchone()
        if row is None:
            raise ValueError("地图版本不存在")
        result = dict(row)
        result["metadata"] = json.loads(result["metadata"])
        result["visual"] = json.loads(result["visual"])
        result["native_ready"] = self.native_ready(result["metadata"], result["native"])
        if result["artifact"] != self._artifact_id(result["metadata"], result["png"], result["native"]):
            raise ValueError("地图文件校验失败")
        if result["hash"] != self._version_hash(result["metadata"], result["png"], result["visual"], result["native"]):
            raise ValueError("地图版本校验失败")
        for landmark in result["visual"]["landmarks"]:
            for photo in landmark["photos"]:
                self._photo(db, photo)
        return result

    def read(self, version):
        with self.db() as db:
            db.execute("BEGIN")
            return self._read(db, version)

    @staticmethod
    def _photo(db, key):
        row = db.execute("SELECT body FROM photos WHERE id=?", (key,)).fetchone()
        if row is None or digest(row["body"]) != key:
            raise ValueError("地标照片校验失败")
        return row["body"]

    def photo(self, key):
        with self.db() as db:
            return self._photo(db, key)

    @staticmethod
    def _artifact_id(metadata, png, native):
        return digest(encode([metadata, digest(png), digest(native) if native is not None else None]).encode())

    @staticmethod
    def _version_hash(metadata, png, visual, native):
        return digest(encode([MapWorkspace._artifact_id(metadata, png, native), visual]).encode())

    def _insert(self, db, map_id, parent, metadata, png, native, visual, experiment, activate):
        geometry = Geometry.factory(metadata)
        verify_native(metadata, native)
        if metadata.get("native_storage") == "directory" and not self.native_ready(metadata, native):
            raise ValueError("本机原厂定位文件不完整")
        if not MAP_ID.fullmatch(metadata["map_id"]) or image_size(png, {"PNG"}) != (geometry.width, geometry.height):
            raise ValueError("地图图片与原厂几何不一致")
        photo_ids = {key for item in visual["landmarks"] for key in item["photos"]}
        for key in photo_ids:
            self._photo(db, key)
        validate_visual(visual, geometry, photo_ids)
        artifact = self._artifact_id(metadata, png, native)
        fingerprint = self._version_hash(metadata, png, visual, native)
        if parent:
            old = db.execute("SELECT hash,experiment FROM versions WHERE id=?", (parent,)).fetchone()
            if old["hash"] == fingerprint and bool(old["experiment"]) == experiment:
                return parent
            if experiment:
                duplicate = db.execute("SELECT id FROM versions WHERE parent=? AND hash=? AND experiment=1",
                                       (parent, fingerprint)).fetchone()
                if duplicate:
                    self._read(db, duplicate["id"])
                    return duplicate["id"]
        version = uuid4().hex
        db.execute("INSERT OR IGNORE INTO artifacts VALUES (?,?,?,?)", (artifact, encode(metadata), png, native))
        db.execute("INSERT INTO versions VALUES (?,?,?,?,?,?,?,?,NULL)",
                   (version, map_id, parent, time.time_ns(), artifact, encode(visual), fingerprint, experiment))
        self._read(db, version)
        if activate and not experiment:
            db.execute("UPDATE maps SET current=? WHERE id=?", (version, map_id))
        return version

    def create(self, site, floor, name, metadata, png, native=None, *, visual=None, photos=()):
        site, floor, name = site.strip(), floor.strip(), name.strip()
        if not all((site, floor, name)):
            raise ValueError("请填写场地、楼层和地图名称")
        if isinstance(native, Path):
            metadata = {**metadata, "native_storage": "directory"}
            self.place_native_directory(metadata, native)
            native = None
        elif metadata.get("native_storage") == "directory":
            raise ValueError("缺少已校验的原厂地图文件目录")
        with self.db(write=True) as db:
            existing = db.execute("SELECT id,current FROM maps WHERE site=? AND floor=? AND name=?",
                                  (site, floor, name)).fetchone()
            if existing:
                previous = self._read(db, existing["current"])
                if previous["artifact"] == self._artifact_id(metadata, png, native):
                    return previous["id"]
                if (not previous["native_ready"] and self.native_ready(metadata, native) and previous["png"] == png
                        and previous["metadata"]["map_id"] == metadata["map_id"]
                        and previous["metadata"].get("create_utc_time") == metadata.get("create_utc_time")
                        and Geometry.factory(previous["metadata"]) == Geometry.factory(metadata)):
                    return self._insert(db, existing["id"], previous["id"], metadata, png, native,
                                        previous["visual"], False, True)
                raise ValueError("同场地楼层已存在同名地图")
            for body in photos:
                image_size(body, {"PNG", "JPEG"})
                db.execute("INSERT OR IGNORE INTO photos VALUES (?,?)", (digest(body), body))
            map_id = uuid4().hex
            db.execute("INSERT INTO maps VALUES (?,?,?,?,NULL)", (map_id, site, floor, name))
            return self._insert(db, map_id, None, metadata, png, native, empty_visual() if visual is None else visual, False, True)

    def commit(self, base, visual=None, *, photos=(), replacement=None, activate=True):
        with self.db(write=True) as db:
            old = self._read(db, base)
            for body in photos:
                image_size(body, {"PNG", "JPEG"})
                db.execute("INSERT OR IGNORE INTO photos VALUES (?,?)", (digest(body), body))
            metadata, png, native = old["metadata"], old["png"], old["native"]
            experiment = bool(old["experiment"])
            if replacement is not None:
                metadata, png, native = replacement
                experiment = True
            version = self._insert(db, old["map_id"], base, metadata, png, native,
                                   old["visual"] if visual is None else visual, experiment, activate)
            if activate and not experiment and replacement is None:
                db.execute("UPDATE settings SET selected=? WHERE id=1 AND selected=?", (version, base))
                if old["evidence"]:
                    db.execute("UPDATE versions SET evidence=COALESCE(evidence,?) WHERE id=?",
                               (old["evidence"], version))
            return version

    def select(self, version):
        with self.db(write=True) as db:
            row = self._read(db, version)
            if row["experiment"]:
                raise ValueError("实验版本须先通过扩展区域同图重定位验收")
            db.execute("UPDATE maps SET current=? WHERE id=?", (version, row["map_id"]))
            db.execute("UPDATE settings SET selected=? WHERE id=1", (version,))

    def set_loaded(self, version):
        with self.db(write=True) as db:
            row = self._read(db, version)
            if row["experiment"] or not row["native_ready"]:
                raise ValueError("该版本没有可核验的原厂数据")
            state = db.execute("SELECT loaded,previous FROM settings").fetchone()
            prior = state["loaded"]
            previous = state["previous"]
            if prior and self._read(db, prior)["artifact"] != row["artifact"]:
                previous = prior
            db.execute("UPDATE settings SET loaded=?,previous=? WHERE id=1", (version, previous))

    def loaded(self, version, evidence):
        with self.db(write=True) as db:
            row = self._read(db, version)
            if row["experiment"] or not row["native_ready"]:
                raise ValueError("该版本没有可核验的原厂数据")
            db.execute("UPDATE settings SET loaded=? WHERE id=1", (version,))
            db.execute("UPDATE versions SET evidence=? WHERE id=?",
                       (encode(evidence), version))

    @staticmethod
    def _layout_state(db, artifact):
        row = db.execute("SELECT cells,cell_types FROM verified_layout WHERE artifact=?", (artifact,)).fetchone()
        if row is None:
            return {}, {}
        return tuple({tuple(point): value for point, value in json.loads(row[key])}
                     for key in ("cells", "cell_types"))

    def read_layout_state(self, artifact):
        with self.db() as db:
            return self._layout_state(db, artifact)

    def read_layout(self, artifact):
        with self.db() as db:
            return self._layout_state(db, artifact)[0] | self._manual_grid_cells(db, artifact)[0]

    @staticmethod
    def _manual_grid_cells(db, artifact):
        rows = db.execute("SELECT layer,u,v,value FROM manual_grid_cells WHERE artifact=?", (artifact,))
        layers = {"map": {}, "costmap": {}}
        for row in rows:
            layers[row["layer"]][row["u"], row["v"]] = row["value"]
        return layers["map"], layers["costmap"]

    def read_grid_edits(self, artifact):
        with self.db() as db:
            return self._manual_grid_cells(db, artifact)

    def edit_grid_cells(self, artifact, layer, cells, value):
        with self.db(write=True) as db:
            map_edits, costmap_edits = self._manual_grid_cells(db, artifact)
            current = map_edits if layer == 'map' else costmap_edits
            previous = [(u, v, current.get((u, v))) for u, v in cells if current.get((u, v)) != value]
            if previous:
                self._put_grid_cells(db, artifact, layer, ((u, v, value) for u, v, _ in previous))
                db.execute("INSERT INTO manual_grid_undo VALUES (?,?,?) ON CONFLICT(artifact) DO UPDATE SET "
                           "layer=excluded.layer,previous=excluded.previous", (artifact, layer, encode(previous)))
            return [(u, v) for u, v, _ in previous]

    @staticmethod
    def _put_grid_cells(db, artifact, layer, cells):
        db.executemany("INSERT INTO manual_grid_cells VALUES (?,?,?,?,?) "
                       "ON CONFLICT(artifact,layer,u,v) DO UPDATE SET value=excluded.value",
                       ((artifact, layer, u, v, value) for u, v, value in cells))

    def undo_grid_edit(self, artifact):
        with self.db(write=True) as db:
            row = db.execute("SELECT layer,previous FROM manual_grid_undo WHERE artifact=?", (artifact,)).fetchone()
            if row is None:
                return None
            layer, previous = row['layer'], json.loads(row['previous'])
            db.executemany("DELETE FROM manual_grid_cells WHERE artifact=? AND layer=? AND u=? AND v=?",
                           ((artifact, layer, u, v) for u, v, value in previous if value is None))
            self._put_grid_cells(db, artifact, layer, (cell for cell in previous if cell[2] is not None))
            db.execute("DELETE FROM manual_grid_undo WHERE artifact=?", (artifact,))
            return layer, [(u, v) for u, v, _ in previous]

    def read_costmap_snapshots(self, artifact):
        with self.db() as db:
            rows = db.execute("SELECT scope,geometry,png,stamp_ns FROM costmap_snapshots WHERE artifact=?", (artifact,))
            return {(r["scope"], artifact): (r["scope"], artifact, Geometry(**json.loads(r["geometry"])),
                                             r["png"], r["stamp_ns"]) for r in rows}

    def save_costmap_snapshot(self, scope, artifact, geometry, png, stamp_ns):
        with self.db(write=True) as db:
            db.execute("INSERT INTO costmap_snapshots VALUES (?,?,?,?,?) ON CONFLICT(artifact,scope) "
                       "DO UPDATE SET geometry=excluded.geometry,png=excluded.png,stamp_ns=excluded.stamp_ns",
                       (artifact, scope, encode(vars(geometry)), png, stamp_ns))

    def read_live_keepout(self, artifact):
        with self.db() as db:
            row = db.execute("SELECT cells FROM live_keepout WHERE artifact=?", (artifact,)).fetchone()
            return {tuple(point): 100 for point in json.loads(row["cells"])} if row else {}

    def save_live_keepout(self, artifact, boot_id, stamp_ns, previous, occupied):
        with self.db(write=True) as db:
            return self._save_live_keepout(db, artifact, boot_id, stamp_ns, previous, occupied)

    @staticmethod
    def _save_live_keepout(db, artifact, boot_id, stamp_ns, previous, occupied):
        row = db.execute("SELECT boot_id,stamp_ns,cells FROM live_keepout WHERE artifact=?", (artifact,)).fetchone()
        current = {tuple(point) for point in json.loads(row["cells"])} if row else set()
        # The map owns confirmed cells. Boot IDs only scope the order of sensor samples.
        if row and row["boot_id"] == boot_id and row["stamp_ns"] >= stamp_ns:
            return dict.fromkeys(current, 100)
        current.difference_update(previous.keys() - occupied.keys())
        current.update(occupied.keys() - previous.keys())
        db.execute("INSERT INTO live_keepout VALUES (?,?,?,?) ON CONFLICT(artifact) DO UPDATE SET "
                   "boot_id=excluded.boot_id,stamp_ns=excluded.stamp_ns,cells=excluded.cells",
                   (artifact, boot_id, stamp_ns, encode(sorted(current))))
        return dict.fromkeys(current, 100)

    def save_layout(self, artifact, previous, cells, previous_types=None, cell_types=None):
        with self.db(write=True) as db:
            return self._save_layout(db, artifact, previous, cells, previous_types, cell_types)

    def _save_layout(self, db, artifact, previous, cells, previous_types, cell_types):
        current, types = self._layout_state(db, artifact)
        for point in previous.keys() - cells.keys():
            if current.get(point) == previous[point]:
                current.pop(point)
        current.update({point: value for point, value in cells.items() if previous.get(point) != value})
        for point, kind in (cell_types or {}).items():
            if (previous_types or {}).get(point) != kind and types.get(point) != STRUCTURE:
                types[point] = kind
        # A simultaneous writer with newer wall evidence takes precedence.
        current = {point: value for point, value in current.items()
                   if value != 0 or types.get(point) != STRUCTURE}
        db.execute("INSERT INTO verified_layout VALUES (?,?,?) ON CONFLICT(artifact) "
                   "DO UPDATE SET cells=excluded.cells,cell_types=excluded.cell_types",
                   (artifact, encode(sorted(current.items())), encode(sorted(types.items()))))
        return current, types

    def save_map_update(self, artifact, boot_id, stamp_ns, *, layout, keepout):
        with self.db(write=True) as db:
            row = db.execute("SELECT boot_id,stamp_ns,cells FROM live_keepout WHERE artifact=?", (artifact,)).fetchone()
            if row and row["boot_id"] == boot_id and row["stamp_ns"] >= stamp_ns:
                cells, types = self._layout_state(db, artifact)
                return cells, types, {tuple(point): 100 for point in json.loads(row["cells"])}
            cells, types = self._save_layout(db, artifact, *layout)
            occupied = self._save_live_keepout(db, artifact, boot_id, stamp_ns, *keepout)
            return cells, types, occupied

    def configure(self, seconds, keep):
        if seconds < 0 or (keep is not None and keep < 0):
            raise ValueError("间隔和保留数量须为非负整数")
        with self.db(write=True) as db:
            db.execute("UPDATE settings SET interval=?,keep=? WHERE id=1", (seconds, keep))

    def _delete(self, db, version):
        row = db.execute("SELECT map_id,artifact FROM versions WHERE id=?", (version,)).fetchone()
        if row is None:
            raise ValueError("地图版本不存在")
        current = db.execute("SELECT current FROM maps WHERE id=?", (row["map_id"],)).fetchone()
        state = db.execute("SELECT selected,loaded,previous FROM settings").fetchone()
        if version in (current["current"], state["selected"], state["loaded"], state["previous"]):
            raise ValueError("该版本仍被当前、开机或机器人地图引用")
        db.execute("DELETE FROM versions WHERE id=?", (version,))
        db.execute("DELETE FROM artifacts WHERE id=? AND NOT EXISTS (SELECT 1 FROM versions WHERE artifact=?)",
                   (row["artifact"], row["artifact"]))
        db.execute("""DELETE FROM photos WHERE NOT EXISTS (
            SELECT 1 FROM versions, json_each(versions.visual, '$.landmarks') AS lm,
                json_each(lm.value, '$.photos') AS p WHERE p.value=photos.id)""")

    def delete(self, version):
        with self.db(write=True) as db:
            self._delete(db, version)

    def prune(self):
        with self.db(write=True) as db:
            state = db.execute("SELECT * FROM settings").fetchone()
            if state["keep"] is None:
                return
            for row in db.execute("SELECT id,current FROM maps").fetchall():
                candidates = [r["id"] for r in db.execute(
                    "SELECT id FROM versions WHERE map_id=? AND experiment=0 ORDER BY created DESC", (row["id"],))
                    if r["id"] not in (row["current"], state["selected"], state["loaded"], state["previous"])]
                for old in candidates[state["keep"]:]:
                    self._delete(db, old)
