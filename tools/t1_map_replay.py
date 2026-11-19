"""Replay synchronized registered observations into an isolated map version."""

import argparse
import io
import json
from pathlib import Path
import sys

import numpy as np
from PIL import Image

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))

from lumina.t1_map_extension import GridExtension, PoseGate, PoseSample
from lumina.t1_map_workspace import Geometry, MapWorkspace, migrate_visual


def archived_cells(png):
    with Image.open(io.BytesIO(png)) as image:
        pixels = np.asarray(image.convert("RGB"))[::-1]
    if not np.all(pixels == pixels[..., :1]) or not np.isin(pixels[..., 0], [0, 160, 205, 254, 255]).all():
        raise ValueError("地图 PNG 色值无已核实的占用编码，请提供原始 ROS 栅格")
    return np.select([pixels[..., 0] == 0, pixels[..., 0] >= 254], [100, 0], -1).astype(np.int8)


def replay(store, base, frames, *, auto_interval=0, static=(), base_cells=None, update_layout=False):
    if update_layout and static:
        raise ValueError("行人掩码回放已自动应用重复观测，无需另传布局复核")
    row = store.read(base)
    geometry = Geometry.factory(row["metadata"])
    cells = archived_cells(row["png"]) if base_cells is None else base_cells
    extension = GridExtension(geometry, cells, update_layout=update_layout)
    gate = PoseGate()
    outcomes, versions = [], []
    last_check = None
    active_boot = None
    source_base = row["metadata"].get("extension_source", base)

    def save():
        result = extension.snapshot(row["metadata"])
        if not result:
            return
        change, metadata, png = result
        for key in ("native_files", "native_sizes", "native_storage", "navigation_geometry"):
            metadata.pop(key, None)
        metadata["extension_source"] = source_base
        if static and any(tuple(point) in extension.confirmed for point in static["cells_base"]):
            metadata["layout_evidence"] = static["evidence"]
        visual = migrate_visual(row["visual"], Geometry.factory(metadata), same_frame=True)
        version = store.commit(base, visual, replacement=(metadata, png, None), activate=False)
        extension.last_saved = change
        if version not in versions:
            versions.append(version)

    for frame in frames:
        boot = frame["boot_id"]
        if active_boot is not None and boot != active_boot:
            gate = PoseGate()
            extension.observe(geometry, None, stamp_ns=0, pose_stamp_ns=0, trusted=False)
            extension.last_stamp = -1
        active_boot = boot
        sample = PoseSample(**frame["pose"]) if frame.get("pose") else None
        pose_state = gate.check(sample, now_ns=frame["received_ns"],
                                matching_map=frame["base_version"] == base and frame["map_id"] == row["metadata"]["map_id"],
                                tracking=frame["slam_state"] == "kLoc:kTracking")
        if pose_state != "localized":
            extension.observe(geometry, None, stamp_ns=0, pose_stamp_ns=0, trusted=False)
            outcomes.append(pose_state)
            continue
        scan = frame.get("grid")
        if not scan:
            outcomes.append("no_grid")
            continue
        stamp = scan["stamp_ns"]
        if not 0 <= frame["received_ns"]-stamp <= 1_000_000_000:
            outcomes.append("stale_grid")
            continue
        mask = "person_cells_base" if update_layout else "dynamic_cells_base"
        if mask not in scan:
            raise ValueError(f"每帧须携带已与原图配准的 {mask}")
        status = extension.observe(Geometry(**scan["geometry"]), scan["cells"],
                                   stamp_ns=stamp, pose_stamp_ns=sample.stamp_ns, trusted=True,
                                   dynamic=[tuple(point) for point in scan[mask]])
        outcomes.append(status)
        if auto_interval and status == "observed":
            if last_check is None:
                last_check = stamp
            elif stamp-last_check >= auto_interval*10**9:
                save()
                last_check = stamp
    if static:
        points = [tuple(point) for point in static["cells_base"]]
        if not static["evidence"] or any(point not in extension.layout_review for point in points):
            raise ValueError("长期布局变更须有独立证据并通过重复观测")
        extension.accept_layout(points)
    save()
    return {"versions": versions, "observations": outcomes,
            "layout_review_cells": len(extension.layout_review), "active_version_unchanged": True}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("base", help="源地图版本 ID")
    parser.add_argument("observations", type=Path, help="同步观测 JSONL")
    parser.add_argument("--store", type=Path, default=ROOT / "data/maps/workbench/maps.sqlite3")
    parser.add_argument("--static-review", type=Path, help="含长期布局复核证据和已确认网格坐标的 JSON")
    parser.add_argument("--base-grid", type=Path, help="与源版本同几何的 ROS 行序二维栅格 JSON")
    parser.add_argument("--update-layout", action="store_true", help="用含行人掩码及可见性证据的栅格更新物件占用")
    args = parser.parse_args()
    store = MapWorkspace(args.store)
    frames = (json.loads(line) for line in args.observations.read_text(encoding="utf-8").splitlines() if line.strip())
    static = json.loads(args.static_review.read_bytes()) if args.static_review else ()
    cells = json.loads(args.base_grid.read_bytes()) if args.base_grid else None
    print(json.dumps(replay(store, args.base, frames, auto_interval=store.list()[1]["interval"],
                            static=static, base_cells=cells, update_layout=args.update_layout), ensure_ascii=False))


if __name__ == "__main__":
    main()
