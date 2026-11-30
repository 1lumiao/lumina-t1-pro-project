import io
import json
from pathlib import Path
import sqlite3
from zipfile import ZipFile

import numpy as np
from PIL import Image
import pytest

from lumina.t1_map_board import write_record
from lumina.t1_map_extension import GridExtension, PoseGate, PoseSample, decode_keepout_mask, live_keepout_mask
from lumina.t1_map_workspace import Geometry, MapWorkspace, digest, migrate_visual, native_inventory, render_grid
from t1_map_replay import archived_cells, replay
from windows_tk import create_root


def test_factory_costmap_uses_native_geometry_and_cost_values():
    from types import SimpleNamespace as S
    from lumina.t1_map_board import costmap_edit_readback, render_factory_costmap

    origin = S(position=S(x=-1.5, y=2., z=0.), orientation=S(x=0., y=0., z=0., w=1.))
    snapshot = S(header=S(frame_id="map"), metadata=S(size_x=3, size_y=2, resolution=.1, origin=origin),
                 data=bytes((0, 252, 255, 253, 254, 0)))
    geometry, png = render_factory_costmap(snapshot)
    assert Geometry(**geometry) == Geometry(3, 2, .1, -1.5, 2., 0.)
    with Image.open(io.BytesIO(png)) as image:
        assert list(image.getdata()) == [(226, 56, 63, 220), (143, 20, 33, 220), (255, 255, 255, 0),
                                         (255, 255, 255, 0), (239, 126, 52, 220), (144, 153, 161, 42)]
    assert costmap_edit_readback(snapshot, Geometry(**geometry), Geometry(4, 1, .1, -1.5, 2., 0.),
                                 {'id': 'clear', 'bounds': [0, 0, 4, 1]}) == {
        'id': 'clear', 'outside': 1, 'costs': {0: 1, 252: 1, 255: 1}}
    snapshot.header.frame_id = "odom"
    with pytest.raises(ValueError, match="坐标系"):
        render_factory_costmap(snapshot)


def test_rolling_costmap_marks_covered_cells_without_cropping_or_covering_the_base():
    from t1_map_workbench import align_costmap_layer

    png = io.BytesIO()
    local = Image.new("RGBA", (2, 1))
    local.putpixel((0, 0), (143, 20, 33, 220))
    local.save(png, "PNG")
    site = Geometry(6, 5, .1, 0., 0., 0.)
    source = Geometry(2, 1, .1, .2, .1, 0.)
    aligned = align_costmap_layer(png.getvalue(), source, site, site.width, site.height)
    assert aligned.size == (6, 5)
    assert aligned.getbbox() == (2, 3, 3, 4)
    assert aligned.getpixel((2, 3)) == (143, 20, 33, 220)


def artifact():
    cells = np.array([[100]*6, [0]*6, [0]*6, [0, 0, -1, -1, 0, 0], [100]*6], dtype=np.int8)
    info = {"map_id": "1", "map_name": "site", "map_info": {
        "width": 6, "height": 5, "resolution": .05,
        "origin": {"x": 0., "y": 0., "yaw": 0.}}}
    return info, render_grid(cells), cells


def native_bundle(metadata):
    buffer = io.BytesIO()
    files = {"metadata.json": b"metadata", "grid_map_origin.yaml": b"yaml",
             "grid_map_origin.pgm": b"grid", "opaque/state": b"slam"}
    with ZipFile(buffer, "w") as archive:
        for name, body in files.items():
            archive.writestr(name, body)
    return {**metadata, "native_files": {key: digest(body) for key, body in files.items()}}, buffer.getvalue()


def landmark(key, photo):
    return {"id": key, "name": key, "notes": "停在此处", "photos": [digest(photo)],
            "pose": {"x_m": .12, "y_m": .06, "yaw_rad": 1.2}}


def test_live_keepout_can_add_and_remove_confirmed_occupancy_without_changing_map():
    metadata, png, base = artifact()
    row = {"metadata": metadata, "png": png}
    occupied = live_keepout_mask(row, {(-1, 3): 100, (1, 2): 100, (2, 2): 0})
    changes = {(-1, 3): 0, (1, 2): 100, (2, 2): 0}
    geometry, mask = decode_keepout_mask(occupied)
    assert geometry.x == -.05 and geometry.width == 7
    assert np.argwhere(mask).tolist() == [[2, 2], [3, 0]]
    geometry, mask = decode_keepout_mask(live_keepout_mask(row, changes))
    assert geometry == Geometry.factory(metadata)
    assert np.argwhere(mask).tolist() == [[2, 1]]
    _, mask = decode_keepout_mask(live_keepout_mask(row, {}))
    assert not np.any(mask) and np.any(base == 100)
    assert row["png"] == png
    _, footprint_mask = decode_keepout_mask(live_keepout_mask(row, {(1, 2): 100}, footprint_m=.05))
    assert np.argwhere(footprint_mask).tolist() == [[1, 1], [2, 0], [2, 1], [2, 2], [3, 1]]
    assert np.argwhere(footprint_mask == 100).tolist() == [[2, 1]]
    assert footprint_mask[2, 0] == footprint_mask[2, 2] == 99


def test_only_confirmed_clear_movable_cells_are_sent_to_the_static_layer():
    from lumina.t1_map_extension import static_clear_mask
    from lumina.t1_semantic_costmap import MOVABLE, STRUCTURE

    metadata, png, _ = artifact()
    row = {'metadata': metadata, 'png': png}
    layout = {(2, 2): 0, (2, 3): 0, (3, 2): 100, (3, 3): 0}
    kinds = {(2, 2): MOVABLE, (2, 3): STRUCTURE, (3, 2): MOVABLE}
    _, mask = decode_keepout_mask(static_clear_mask(row, layout, kinds))
    assert np.argwhere(mask).tolist() == [[2, 2]]


def test_manual_cells_persist_and_merge_into_the_live_costmap(tmp_path):
    from t1_map_workbench import MapWorkbench

    metadata, png, _ = artifact()
    store = MapWorkspace(tmp_path / "maps.sqlite3")
    row = store.read(store.create("实验室", "一层", "测试", metadata, png))
    key = row["artifact"]
    view = MapWorkbench.__new__(MapWorkbench)
    view.db = store
    view.keepout_footprint_m = .05
    store.edit_grid_cells(key, "map", [(1, 0)], 0)
    store.edit_grid_cells(key, "map", [(2, 2)], 100)
    store.edit_grid_cells(key, "costmap", [(3, 2)], 100)
    store.edit_grid_cells(key, "costmap", [(4, 2)], 0)
    view.db = MapWorkspace(store.path)

    assert view.db.read_layout(key) == {(1, 0): 0, (2, 2): 100}
    view.refresh_keepout_mask(row, ("boot", key), {(4, 2): 100, (5, 3): 100})
    mask = view.keepout_mask[1]
    _, occupied = decode_keepout_mask(mask)
    _, cleared = decode_keepout_mask(mask["static_clear"])
    assert np.argwhere(occupied == 100).tolist() == [[2, 2], [2, 3], [3, 5]]
    assert np.argwhere(cleared == 100).tolist() == [[0, 1], [2, 4]]
    assert view.db.read(row["id"])["png"] == png


def test_map_workbench_paints_a_stroke_and_undoes_the_last_edit(tmp_path, monkeypatch):
    import tkinter as tk
    from tkinter import ttk
    from types import SimpleNamespace as Event
    import t1_map_workbench as ui

    monkeypatch.setattr(ui, "ACTIVE_NAVIGATION", tmp_path / "active-navigation.json")
    store = MapWorkspace(tmp_path / "maps.sqlite3")
    metadata, png, _ = artifact()
    row = store.read(store.create("实验室", "一层", "测试", metadata, png))
    geometry = Geometry.factory(metadata)
    root = create_root()
    root.withdraw()
    try:
        first = ui.MapWorkbench(ttk.Frame(root), store, can_start_navigation=lambda: True)
        second = ui.MapWorkbench(ttk.Frame(root), store, can_start_navigation=lambda: True)
        second.watched, second.boot_id = row, "boot"
        first.display = geometry, 0, 0, 20, 20
        first.costmap_mode.set("工作台地图")
        first.grid_tool.set("清除占用")
        first.pick(Event(x=30, y=90))
        first.release_map(Event(x=30, y=90))
        assert store.read_layout(row["artifact"]) == {(1, 0): 0}
        assert first.nav_goal is None
        assert first.grid_tool.get() == "查看 / 导航"
        with Image.open(io.BytesIO(second.layout_image)) as image:
            assert image.getpixel((1, 4)) == (254, 254, 254)
        assert second.keepout_mask[0] == ("boot", row["artifact"])

        first.display = geometry, 0, 0, 20, 20
        first.costmap_mode.set("局部代价图")
        first.grid_tool.set("添加占用")
        first.pick(Event(x=50, y=70))
        first.display = geometry, -30, -20, 10, 10
        first.drag_map(Event(x=70, y=49))
        assert len(first.canvas.find_withtag('grid-selection')) == 2
        assert store.read_grid_edits(row['artifact'])[1] == {}
        first.release_map(Event(x=70, y=49))
        assert first.grid_tool.get() == "查看 / 导航"
        edits = store.read_grid_edits(row["artifact"])[1]
        assert edits == {(2, 1): 100, (3, 2): 100}
        assert store.read_layout(row["artifact"]) == {(1, 0): 0}
        mask_geometry, mask = decode_keepout_mask(second.keepout_mask[1])
        u, v = map(int, mask_geometry.pixel(*geometry.world(2.5, 1.5)))
        assert mask[v, u] == 100
        second.costmap_mode.set("局部代价图")
        assert second.requested_costmap_scope() == "global"
        with Image.open(io.BytesIO(second.manual_costmap_overlay[1])) as image:
            assert image.getpixel((2, geometry.height - 2))[3] > 0
        first.display = geometry, 0, 0, 20, 20
        first.grid_tool.set("清除占用")
        first.pick(Event(x=50, y=70))
        first.release_map(Event(x=50, y=70))
        assert store.read_grid_edits(row["artifact"])[1][(2, 1)] == 0
        with Image.open(io.BytesIO(second.manual_costmap_overlay[1])) as image:
            assert image.getpixel((2, geometry.height - 2))[3] == 0
        edit_id = second.keepout_mask[1]['edit_check']['id']
        for scope, costs, outside in (('global', {'253': 1}, 0), ('local', {}, 1)):
            sample = {'costmap': {'scope': scope, 'status': 'sampled', 'boot_id': 'boot', 'geometry': vars(geometry),
                                  'stamp_ns': 1, 'age_s': .1,
                                  'edit_readback': {'id': 'older-edit', 'costs': costs, 'outside': outside}}, 'preview': png}
            assert second.requested_costmap_scope() == scope
            assert not second.collect_costmap_snapshot(sample, {})
            sample['costmap']['edit_readback']['id'] = edit_id
            assert second.collect_costmap_snapshot(sample, {})
        assert second.requested_costmap_scope() == 'map'
        assert '1 格253 阻挡' in first.edit_readback_detail.get() and '1 格未覆盖' in first.edit_readback_detail.get()
        first.db = MapWorkspace(store.path)
        first.undo_grid_edit()
        assert store.read_grid_edits(row['artifact'])[1] == {(2, 1): 100, (3, 2): 100}
        assert store.undo_grid_edit(row['artifact']) is None
        first.display = geometry, 0, 0, 20, 20
        first.grid_tool.set('添加占用')
        first.pick(Event(x=70, y=70))
        first.release_map(Event(x=70, y=70))
        first.undo_grid_edit()
        assert (3, 1) not in store.read_grid_edits(row['artifact'])[1]
    finally:
        root.destroy()


def test_t1_factory_profile_adds_keepout_to_both_costmaps_and_is_idempotent():
    import yaml
    from t1_agent_remote import add_keepout_to_t1_profile
    from lumina.t1_map_board import FACTORY_KEEPOUT_TOPIC

    original = b"""# Factory profile
local_costmap:
  local_costmap:
    ros__parameters:
      global_frame: map
      plugins: [obstacle_layer, inflation_layer]  # Keep existing plugins
global_costmap:
  global_costmap:
    ros__parameters:
      global_frame: map
      plugins: [static_layer, obstacle_layer, inflation_layer]
"""
    updated = add_keepout_to_t1_profile(original)
    assert b"# Keep existing plugins" in updated
    assert add_keepout_to_t1_profile(updated) == updated
    legacy_section = b"""      filters:
      - lumina_keepout
      lumina_keepout:
        plugin: nav2_costmap_2d::KeepoutFilter
        enabled: true
        filter_info_topic: /lumina/dynamic_keepout/info
"""
    legacy = original.replace(b"      global_frame: map\n", legacy_section + b"      global_frame: map\n")
    assert add_keepout_to_t1_profile(legacy) == updated
    parsed = yaml.safe_load(updated)
    assert parsed['global_costmap']['global_costmap']['ros__parameters']['plugins'] == [
        'static_layer', 'lumina_static_clear', 'obstacle_layer', 'inflation_layer']
    assert parsed['local_costmap']['local_costmap']['ros__parameters']['plugins'] == ['obstacle_layer', 'inflation_layer']
    for scope in ("local_costmap", "global_costmap"):
        settings = parsed[scope][scope]["ros__parameters"]
        assert settings["filters"] == ["factory_keepout", "lumina_keepout"]
        assert settings["factory_keepout"]["keepout_zones_topic"] == FACTORY_KEEPOUT_TOPIC
        assert settings["lumina_keepout"] == {"plugin": "lumina::DynamicKeepout", "enabled": True}
        assert settings["factory_keepout"]["filter_info_topic"] == "/costmap_filter_info"


def fake_occupancy_grid(**attributes):
    from types import SimpleNamespace as S

    if attributes:
        return S(**attributes)
    return S(header=S(frame_id='', stamp=S(sec=0, nanosec=0)),
             info=S(width=0, height=0, map_load_time=S(sec=0, nanosec=0)), data=[])


def test_keepout_publisher_replaces_native_grid_after_each_confirmed_change(tmp_path, monkeypatch):
    import sys
    from contextlib import ExitStack
    from types import SimpleNamespace as S
    from lumina import t1_map_board as board

    monkeypatch.setitem(sys.modules, "nav_msgs.msg", S(OccupancyGrid=fake_occupancy_grid))
    monkeypatch.setattr(board, "geometry_matches", lambda *_: True)
    scopes = ["local", "global", "global"]
    node = S(get_clock=lambda: S(now=lambda: S(to_msg=lambda: "now")),
             get_subscriptions_info_by_topic=lambda topic: [
                 S(node_namespace=f"/{scope}_costmap", node_name=f"{scope}_costmap")
                 for scope in (scopes if topic == board.LIVE_KEEPOUT_TOPIC else ["global", "local"])])
    metadata, png, _ = artifact()
    geometry = Geometry.factory(metadata)
    monkeypatch.setattr(board, "grid_geometry", lambda grid: geometry)
    base = S(header=S(frame_id="map", stamp=S(sec=0, nanosec=0)),
             info=S(map_load_time=S(sec=0, nanosec=0)))
    observer = S(current_id="1", identity={"map_id": "1"}, grid=base, expected={}, node=node, source_ns=37)
    observer.matching_grid = lambda: base if observer.current_id == "1" else None
    row = {"metadata": metadata, "png": png}
    published = []
    with ExitStack() as stack:
        sync = board.LiveKeepout(observer, tmp_path / "owner.lock", stack)
        sync.publisher = S(publish=published.append)
        sync.update(live_keepout_mask(row, {(2, 3): 100}))
        assert sync.publish() == {"status": "subscribed", "occupied_cells": 1,
                                  "costmap_subscribers": {"local": True, "global": True}}
        scopes.remove("local")
        assert sync.publish() == {"status": "waiting_for_subscribers", "occupied_cells": 1,
                                  "costmap_subscribers": {"local": False, "global": True}}
        sync.publish()
        assert len(published) == 1 and base.header.stamp.sec == 0
        assert published[0].info.map_load_time.nanosec == 37
        assert published[0].data[3 * geometry.width + 2] == 100
        sync.update(live_keepout_mask(row, {(2, 3): 0}))
        scopes.append("local")
        assert sync.publish() == {"status": "subscribed", "occupied_cells": 0,
                                  "costmap_subscribers": {"local": True, "global": True}}
        assert len(published) == 2 and not any(published[-1].data)
        base.data = [0] * (geometry.height * geometry.width)
        base.data[3 * geometry.width + 2] = 100
        payload = live_keepout_mask(row, {})
        payload['static_clear'] = live_keepout_mask(row, {(2, 3): 100, (1, 3): 100})
        sync.update(payload)
        assert sync.publish()['static_clear_cells'] == 1
        assert published[-1].data[3 * geometry.width + 2] == 1 and published[-1].data[3 * geometry.width + 1] == 0
        payload = live_keepout_mask(row, {(2, 3): 100})
        payload['static_clear'] = live_keepout_mask(row, {(2, 3): 100})
        sync.update(payload)
        assert sync.publish()['static_clear_cells'] == 0 and published[-1].data[3 * geometry.width + 2] == 100
        payload = live_keepout_mask(row, {(3, 3): 100}, footprint_m=geometry.resolution)
        payload['static_clear'] = live_keepout_mask(row, {(2, 3): 100})
        sync.update(payload)
        assert sync.publish()['static_clear_cells'] == 1 and published[-1].data[3 * geometry.width + 2] == 98
        sync.update(live_keepout_mask(row, {(2, 3): 100}))
        assert sync.publish()["occupied_cells"] == 1
        before_switch = len(published)
        observer.current_id = "2"
        assert sync.publish()["status"] == "waiting_for_map" and len(published) == before_switch + 1
        assert not published[-1].data and published[-1].info.width == 0
        observer.current_id = "1"
        assert sync.publish()["status"] == "waiting_for_map"
        observer.source_ns += 1
        scopes.remove("global")
        assert sync.publish()["costmap_subscribers"] == {"global": False, "local": True}
        scopes.append("global")
        assert sync.publish() == {"status": "subscribed", "occupied_cells": 1,
                                  "costmap_subscribers": {"local": True, "global": True}}


@pytest.mark.parametrize('id_lookup_unavailable', [False, True])
def test_same_map_preview_shutdown_preserves_the_confirmed_mask(tmp_path, monkeypatch, id_lookup_unavailable):
    import sys
    from contextlib import ExitStack
    from types import SimpleNamespace as S
    from lumina import t1_map_board as board

    for name, module in {
        'fcntl': S(LOCK_EX=1, LOCK_NB=2, flock=lambda *args: None),
        'nav_msgs.msg': S(OccupancyGrid=fake_occupancy_grid),
        'rclpy.qos': S(DurabilityPolicy=S(TRANSIENT_LOCAL=1), ReliabilityPolicy=S(RELIABLE=1), QoSProfile=dict),
    }.items():
        monkeypatch.setitem(sys.modules, name, module)
    row = {'metadata': {'map_info': {'width': 3, 'height': 1, 'resolution': .05,
                                     'origin': {'x': 0., 'y': 0., 'yaw': 0.}}}}
    geometry = Geometry.factory(row['metadata'])
    monkeypatch.setattr(board, 'grid_geometry', lambda grid: geometry)
    base = S(header=S(frame_id='map', stamp=S(sec=0, nanosec=0)),
             info=S(map_load_time=S(sec=0, nanosec=0)), data=[0, 100, 0])
    messages = []
    node = S(create_publisher=lambda *args: S(publish=messages.append),
             get_subscriptions_info_by_topic=lambda _: [])
    observer = S(matching_grid=lambda: base, current_id='3', identity={'map_id': '3'}, source_ns=10, node=node)
    payload = live_keepout_mask(row, {(0, 0): 100})
    payload['static_clear'] = live_keepout_mask(row, {(1, 0): 100})
    with ExitStack() as stack:
        sync = board.LiveKeepout(observer, tmp_path / 'owner.lock', stack)
        sync.update(payload)
        sync.publish()
        if id_lookup_unavailable:
            observer.current_id = None
            observer.matching_grid = lambda: None
            assert sync.publish()['status'] == 'waiting_for_map'
    assert [list(message.data) for message in messages] == [[100, 1, 0]]


@pytest.mark.parametrize('identity_first', [False, True])
def test_saved_map_stream_revokes_both_masks_during_same_geometry_switch(tmp_path, monkeypatch, identity_first):
    import sys
    from collections import deque
    from contextlib import ExitStack
    from types import SimpleNamespace as S
    from lumina import t1_map_board as board
    from lumina.t1_map_workspace import native_inventory

    archive = tmp_path / 'native'
    archive.mkdir()
    expected = {'map_path': str(archive), 'width': 4, 'height': 4, 'resolution': .05, 'origin': [0., 0., 0.]}
    Image.fromarray(np.array([[254] * 4] * 3 + [[0, 254, 205, 254]], dtype=np.uint8)).save(archive / 'grid.pgm')
    (archive / 'grid_map_origin.yaml').write_text(
        'image: grid.pgm\nmode: trinary\nresolution: 0.05\norigin: [0, 0, 0]\n'
        'negate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.196\n')
    identity = {'map_id': '3', 'native_files': native_inventory(archive)[0]}
    base_samples = deque()

    class SubscriptionHandle:
        def __enter__(self):
            return self

        def __exit__(self, *args):
            pass

        def take_message(self, _, raw):
            assert not raw
            return base_samples.popleft() if base_samples else None

    def create_subscription(kind, topic, callback, qos, *, callback_group=None):
        if topic == board.GLOBAL_MAP:
            assert qos['depth'] >= 2
            subscription = S(handle=SubscriptionHandle(), msg_type=kind, raw=False)
            assert not callback_group.can_execute(subscription)
            return subscription

    node = S(create_subscription=create_subscription,
             get_subscriptions_info_by_topic=lambda _: [], get_clock=lambda: S(now=lambda: S(nanoseconds=1)))
    backend = S(node=node, boot_id=lambda: 'boot', request=lambda _: S(map_id=current_map))
    modules = {
        'aimdk_msgs.msg': S(SlamState=object),
        'nav_msgs.msg': S(OccupancyGrid=fake_occupancy_grid, Odometry=object),
        'rclpy.callback_groups': S(MutuallyExclusiveCallbackGroup=object),
        'rclpy.qos': S(DurabilityPolicy=S(TRANSIENT_LOCAL=1), ReliabilityPolicy=S(RELIABLE=1),
                       QoSProfile=dict, qos_profile_sensor_data=None),
        'tf2_ros': S(Buffer=object, TransformListener=lambda *args: None),
    }
    for name, module in modules.items():
        monkeypatch.setitem(sys.modules, name, module)
    monkeypatch.setattr(board, 'resolve_factory_map', lambda _: expected)
    monkeypatch.setattr(board, 'latest_localization_tf', lambda _: None)
    monkeypatch.setattr(board, 'saved_pose_sample', lambda *args: ({'stamp_ns': 1}, 'mock-pose'))
    observer = board.SavedMapObserver(backend, identity, workspace=tmp_path / 'board')
    info = S(map_load_time=S(sec=0, nanosec=0), width=4, height=4, resolution=.05, origin=S(position=S(x=0., y=0.),
             orientation=S(x=0., y=0., z=0., w=1.)))
    base_data = [100, 0, -1, 0] + [0] * 12
    messages = []

    def sample(sync, map_id, *sources):
        nonlocal current_map
        current_map = map_id
        for source in sources:
            base_samples.append((S(header=S(frame_id='map', stamp=S(sec=0, nanosec=0)),
                                   info=info, data=base_data), {'source_timestamp': source}))
        observer.next_check = 0.
        observer.sample()
        return sync.publish()['status']

    current_map = None
    with ExitStack() as stack:
        sync = board.LiveKeepout(observer, tmp_path / 'owner.lock', stack)
        sync.publisher = S(publish=messages.append)
        row = {'metadata': {'map_info': {'width': 4, 'height': 4, 'resolution': .05,
                                        'origin': {'x': 0., 'y': 0., 'yaw': 0.}}}}
        payload = live_keepout_mask(row, {(1, 0): 100})
        payload['static_clear'] = live_keepout_mask(row, {(0, 0): 100})
        sync.update(payload)
        observer.binding.record(identity, 9, 10)
        retained = (9, 10) if identity_first else (10, 9)
        assert sample(sync, '3', *retained) == 'waiting_for_subscribers'
        assert not base_samples and observer.source_ns == 10
        assert list(messages[-1].data[:2]) == [1, 100]
        assert sample(sync, '4' if identity_first else '3', 10 if identity_first else 20) == 'waiting_for_map'
        assert len(messages) == (2 if identity_first else 1)
        assert sample(sync, '4', 20) == 'waiting_for_map'
        assert messages[-1].info.map_load_time.nanosec == 10 and not messages[-1].data
        assert sample(sync, '3', 20) == 'waiting_for_map'
        assert sample(sync, '3', 30) == 'waiting_for_map'
        observer.binding.record(identity, 29, 30)
        assert sync.publish()['status'] == 'waiting_for_subscribers'
        assert messages[-1].info.map_load_time.nanosec == 30
        assert list(messages[-1].data[:2]) == [1, 100]
    assert len(messages) == 3 and not messages[1].data
    assert list(messages[-1].data[:2]) == [1, 100]


def test_workbench_load_closes_pose_stream_before_request():
    from types import SimpleNamespace as S
    from t1_map_workbench import MapConnection

    calls = []
    remote = MapConnection()
    remote.preview_session = ['site-map-pose-stream', 'old']
    remote.preview_channel = S(close=lambda: calls.append('close'))

    def load(command, **options):
        calls.append(command[:2])
        return {'status': 'localizing'}

    remote.connect = lambda: S(run=load)
    assert remote.call('load', map_id='new')['status'] == 'localizing'
    assert calls == ['close', ['site-map', 'load']]


def test_workbench_keepout_draft_waits_for_seen_free_cells_and_explicit_save(tmp_path, monkeypatch):
    import t1_map_workbench as ui
    from lumina.t1_semantic_costmap import FREE, STRUCTURE

    metadata, png, _ = artifact()
    metadata, native = native_bundle(metadata)
    geometry = Geometry.factory(metadata)
    path = tmp_path / "maps.sqlite3"
    db = MapWorkspace(path)
    version = db.create("实验室", "11", "测试", metadata, png, native)
    other_version = db.create("实验室", "11", "另一份原厂地图", {**metadata, "capture": "other"}, png, native)

    def reopen(boot="boot", map_version=version):
        view = ui.MapWorkbench.__new__(ui.MapWorkbench)
        view.db = MapWorkspace(path)
        view.boot_id = boot
        view.watched = view.db.read(map_version)
        view.row = {"artifact": "archived-preview"}
        view.keepout_footprint_m = 0.
        return view

    view = reopen()
    grid = np.zeros((geometry.height, geometry.width), dtype=np.int8)
    kinds = np.full_like(grid, FREE)
    monkeypatch.setattr(ui, "registered_layout", lambda *_: (geometry, grid, kinds))

    def observe(index, *, visible=True):
        stamp = int(index * 1_000_000_000)
        result = {"now_ns": stamp}
        if visible:
            result["layout"] = {"stamp_ns": stamp, "body_xy": (0., 0.)}
        view.observe_keepout(result)
        return sum(value == 100 for value in view.live_keepout[1].confirmed.values())

    obstacles = ([2, 3, 3], [2, 2, 3])
    grid[obstacles], kinds[obstacles] = 100, STRUCTURE
    assert [observe(index) for index in (1, 1.5, 2, 2.5, 3)] == [0, 0, 0, 0, 3]
    assert view.db.read_live_keepout(view.watched["artifact"]) == {}
    _, draft, prior = view.live_keepout
    view.db.save_live_keepout(view.watched["artifact"], "boot", 3_000_000_000, prior, draft.confirmed)
    view = reopen("rebooted", other_version)
    assert observe(4, visible=False) == 0
    view = reopen("rebooted")
    assert getattr(view, "keepout_mask", None) is None
    assert observe(4, visible=False) == 3
    assert view.live_keepout[0] == ("rebooted", view.watched["artifact"])

    grid[obstacles] = -1
    assert [observe(index) for index in range(4, 7)] == [3, 3, 3]
    grid[obstacles], kinds[obstacles] = 0, FREE
    assert [observe(7), observe(8), observe(11, visible=False)] == [3, 3, 3]
    assert [observe(index) for index in (12, 12, 12.5)] == [3, 3, 3]
    grid[obstacles] = -1
    assert observe(13) == 3
    grid[obstacles] = 0
    assert [observe(index) for index in (13.5, 14, 14.5)] == [3, 3, 0]
    _, draft, prior = view.live_keepout
    assert len(view.db.read_live_keepout(view.watched["artifact"])) == 3
    view.db.save_live_keepout(view.watched["artifact"], "rebooted", 14_500_000_000, prior,
                             {cell: value for cell, value in draft.confirmed.items() if value == 100})
    view = reopen("following-boot")
    assert observe(15, visible=False) == 0



def test_site_version_lifecycle_with_restart_and_history(tmp_path):
    path = tmp_path / "maps.sqlite3"
    store = MapWorkspace(path)
    metadata, png, _ = artifact()
    metadata, native = native_bundle(metadata)
    first = store.create("小屋", "一层", "办公室", metadata, png, native)
    store.select(first)
    store.set_loaded(first)
    assert store.commit(first) == first

    photo = render_grid([[0, 100]])
    other = io.BytesIO()
    Image.new("RGB", (3, 3), "green").save(other, "JPEG")
    visual = {"landmarks": [landmark("door", photo), landmark("desk", photo)],
              "connections": [{"from": "door", "to": "desk", "bidirectional": True}]}
    visual["landmarks"][0]["photos"].append(digest(other.getvalue()))
    second = store.commit(first, visual, photos=[photo, other.getvalue()])
    assert first != second
    reopened = MapWorkspace(path)
    assert reopened.list()[1]["selected"] == second
    assert reopened.read(second)["native"] == native
    assert reopened.read(second)["visual"] == visual
    assert reopened.photo(digest(other.getvalue())) == other.getvalue()
    with pytest.raises(ValueError, match="仍被"):
        reopened.delete(first)
    reopened.loaded(second, {"boot_id": "mock-boot", "pose": {"x": .12, "y": .06, "yaw": 1.2}})
    reopened.select(first)
    visual["landmarks"][0]["name"] = "旧版分支"
    third = reopened.commit(first, visual)
    assert reopened.read(third)["parent"] == first
    assert reopened.read(second)["visual"]["landmarks"][0]["name"] == "door"
    reopened.loaded(third, {"boot_id": "mock-boot-2"})
    reopened.delete(second)
    reopened.configure(1, 0)
    reopened.prune()
    assert [v["id"] for v in reopened.list()[0][0]["versions"]] == [third]


def test_integrity_failure_leaves_previous_boot_version(tmp_path, monkeypatch):
    path = tmp_path / "maps.sqlite3"
    store = MapWorkspace(path)
    metadata, png, _ = artifact()
    metadata, native = native_bundle(metadata)
    base = store.create("小屋", "一层", "办公室", metadata, png, native)
    store.select(base)
    original = store._read
    photo = render_grid([[100, 0]])
    visual = {"landmarks": [landmark("door", photo)], "connections": []}

    def fail_read(db, key):
        if key != base:
            raise OSError("simulated readback failure")
        return original(db, key)

    monkeypatch.setattr(store, "_read", fail_read)
    with pytest.raises(OSError):
        store.commit(base, visual, photos=[photo])
    reopened = MapWorkspace(path)
    maps, settings = reopened.list()
    assert settings["selected"] == maps[0]["current"] == base
    assert len(maps[0]["versions"]) == 1
    with pytest.raises(ValueError):
        reopened.photo(digest(photo))
    with pytest.raises(ValueError):
        reopened.create("小屋", "二层", "失败样例", {**metadata, "native_files": {}}, png, native)


def test_sqlite_incomplete_transaction_rolls_back_on_reopen(tmp_path):
    path = tmp_path / "maps.sqlite3"
    store = MapWorkspace(path)
    metadata, png, _ = artifact()
    first = store.create("小屋", "1", "原图", metadata, png)
    store.select(first)
    db = sqlite3.connect(path)
    db.execute("UPDATE settings SET selected='interrupted'")
    db.execute("UPDATE maps SET current='interrupted'")
    db.close()
    maps, state = MapWorkspace(path).list()
    assert state["selected"] == maps[0]["current"] == first


def test_pose_loss_jump_and_fresh_recovery():
    gate = PoseGate()
    def check(t, x=0., odom=0., matching=True, tracking=True):
        sample = PoseSample(t, x, 0., 0., odom, 0., 0.)
        return gate.check(sample, now_ns=t, matching_map=matching, tracking=tracking)
    assert [check(t) for t in (1, 2, 3)] == ["localizing", "localizing", "localized"]
    assert check(4, x=.5, odom=.5) == "localized"
    assert check(5, x=2, odom=.5) == "jump"
    assert check(6, matching=False) == "lost"
    assert [check(t) for t in (7, 8, 9)] == ["localizing", "localizing", "localized"]
    assert check(10, tracking=False) == "lost"


def test_experimental_extension_replay_and_rejection(tmp_path):
    store = MapWorkspace(tmp_path / "store.db")
    metadata, png, initial = artifact()
    base = store.create("小屋", "一层", "原图", metadata, png)
    photo = render_grid([[0]])
    base = store.commit(base, {"landmarks": [landmark("door", photo)], "connections": []}, photos=[photo])
    store.select(base)
    obs = np.full((5, 10), -1, dtype=np.int8)
    obs[:, 2:8] = initial
    obs[1:4, :2] = 0
    obs[1:4, 8] = 0
    obs[3, 4:6] = 0
    obs[2, 3] = 100                    # Person over existing free space.
    obs[2, 9] = 100                    # Unreviewed occupied cell in new area.
    g = dict(width=10, height=5, resolution=.05, x=-.10, y=0., yaw=0., frame="map")
    frames = []
    for i in range(11):
        t = (i+1)*10**9
        grid = obs.copy()
        if i == 4:
            grid[0, 0] = 0            # One bad observation.
        frames.append({"base_version": base, "boot_id": "mock-boot", "map_id": "1", "received_ns": t,
                       "slam_state": "kLoc:kRecovering" if i == 3 else "kLoc:kTracking",
                       "pose": {"stamp_ns": t, "x": .12, "y": .06, "yaw": 1.2,
                                "odom_x": 0., "odom_y": 0., "odom_yaw": 0.},
                       "grid": {"stamp_ns": t, "geometry": g, "cells": grid.tolist(),
                                "dynamic_cells_base": [[1, 2]]}})
    result = replay(store, base, frames, auto_interval=1)
    assert "lost" in result["observations"]
    assert len(result["versions"]) == 1
    child = store.read(result["versions"][0])
    geometry = Geometry.factory(child["metadata"])
    cells = archived_cells(child["png"])
    assert geometry.x == -.10
    assert cells[3, 4] == 0            # Interior unknown was filled.
    assert cells[3, 8] == 0            # Outside previous bounds.
    assert cells[2, 3] == 0            # Person remains a dynamic obstacle.
    assert cells[0, 0] == -1           # Isolated frame did not extend here.
    assert child["experiment"] and child["native"] is None
    assert child["visual"] == store.read(base)["visual"]
    assert store.list()[1]["selected"] == base
    with pytest.raises(ValueError, match="重定位"):
        store.select(child["id"])


def test_repeated_layout_requires_explicit_review_and_frame_change_requires_transform():
    metadata, png, cells = artifact()
    g = Geometry.factory(metadata)
    ext = GridExtension(g, cells)
    modified = cells.copy()
    modified[2, 2] = 100
    for i in range(3):
        t = (i+1)*10**9
        assert ext.observe(g, modified, stamp_ns=t, pose_stamp_ns=t, trusted=True) == "observed"
    assert ext.snapshot(metadata) is None
    ext.accept_layout([(2, 2)])
    assert archived_cells(ext.snapshot(metadata)[2])[2, 2] == 100
    visual = {"landmarks": [landmark("door", png)], "connections": []}
    assert migrate_visual(visual, g, False)["landmarks"][0]["review"]
    with pytest.raises(ValueError):
        migrate_visual(visual, g, False, {"se2": [.05, 0, 0]})
    relocated = migrate_visual(visual, g, False, {"se2": [.05, 0, 0], "verified_evidence": "control-points"})
    assert relocated["landmarks"][0]["pose"]["x_m"] == pytest.approx(.17)


def test_repeated_free_observations_retract_misclassified_additions_over_factory_floor(tmp_path):
    from lumina.t1_semantic_costmap import FREE, STRUCTURE, UNKNOWN

    metadata, png, cells = artifact()
    db = MapWorkspace(tmp_path / "maps.sqlite3")
    row = db.read(db.create("实验室", "11", "测试", metadata, png))
    saved = {(3, 2): 100, (4, 2): 100, (2, 3): 100}
    types = {point: STRUCTURE for point in (*saved, (5, 0))}
    db.save_layout(row["artifact"], {}, saved, {}, types)
    extension = GridExtension(Geometry.factory(metadata), cells, interval_ns=0, update_layout=True)
    extension.confirmed, extension.cell_types = saved.copy(), types.copy()
    observed = cells.copy()
    observed[0, 5], observed[3, 2], observed[2, 4] = 0, 0, -1
    kinds = np.where(observed < 0, UNKNOWN, np.where(observed == 0, FREE, STRUCTURE))

    for stamp in (1, 2):
        extension.observe(extension.geometry, observed, kinds, stamp_ns=stamp, pose_stamp_ns=stamp, trusted=True)
        assert extension.confirmed[(3, 2)] == 100
    extension.observe(extension.geometry, observed, kinds, stamp_ns=2, pose_stamp_ns=2, trusted=True)
    assert extension.confirmed[(3, 2)] == 100
    extension.observe(extension.geometry, observed, kinds, stamp_ns=3, pose_stamp_ns=3, trusted=True)
    assert (3, 2) not in extension.confirmed
    assert extension.confirmed[(4, 2)] == extension.confirmed[(2, 3)] == 100
    assert (5, 0) not in extension.confirmed
    db.save_layout(row["artifact"], saved, extension.confirmed, types, extension.cell_types)
    reopened = db.read_layout(row["artifact"])
    assert (3, 2) not in reopened and reopened[(4, 2)] == 100


def test_saved_obstacle_filter_rejects_small_speckles_and_keeps_supported_objects():
    from lumina.t1_semantic_costmap import FREE, OCCUPIED

    geometry = Geometry(8, 8, .05, 0., 0., 0.)
    base = np.zeros((8, 8), dtype=np.int8)
    base[7, 7] = 100
    observed = base.copy()
    speckles = ((1, 2), (5, 2), (6, 2))
    object_points = ((2, 5), (3, 5), (2, 6))
    for x, y in (*speckles, *object_points):
        observed[y, x] = 100
    kinds = np.where(observed == 100, OCCUPIED, FREE)
    extension = GridExtension(geometry, base, interval_ns=0, update_layout=True, min_occupied_component=3)
    for stamp in (1, 2, 3):
        extension.observe(geometry, observed, kinds, stamp_ns=stamp, pose_stamp_ns=stamp, trusted=True)
    assert extension.confirmed == {point: 100 for point in object_points}
    assert all(point not in extension.confirmed for point in speckles)
    assert extension.base[7, 7] == 100


def test_factory_door_label_is_movable_geometry_and_requires_image_semantics():
    from types import SimpleNamespace
    from lumina.t1_semantic_costmap import FREE, MOVABLE, OCCUPIED, semantic_cells

    grid = SimpleNamespace(width=3, height=1, occupancy=[100, 100, 0],
                           semantic_class=[30, 30, 30], semantic_source=[3, 2, 3])
    assert semantic_cells(grid).tolist() == [MOVABLE, OCCUPIED, FREE]


def test_revisit_updates_objects_and_preserves_occluded_and_unseen_cells(tmp_path):
    store = MapWorkspace(tmp_path / "maps.sqlite3")
    metadata, _, cells = artifact()
    cells[2, 1] = 100
    base = store.create("实验室", "11", "测试", metadata, render_grid(cells))
    moved = cells.copy()
    moved[2, 1], moved[2, 3], moved[2, 4], moved[4, 5] = 0, 100, 100, -1
    occluded = moved.copy()
    occluded[2, 3] = 0
    frames = []
    for grid, people in [(moved, [[4, 2]])]*5 + [(occluded, [[3, 2], [4, 2]])]*3:
        stamp = (len(frames)+1)*10**9
        frames.append({"base_version": base, "boot_id": "boot", "map_id": "1", "received_ns": stamp,
                       "slam_state": "kLoc:kTracking",
                       "pose": {"stamp_ns": stamp, "x": .1, "y": .1, "yaw": 0.,
                                "odom_x": 0., "odom_y": 0., "odom_yaw": 0.},
                       "grid": {"stamp_ns": stamp, "geometry": vars(Geometry.factory(metadata)),
                                "cells": grid.tolist(), "person_cells_base": people}})
    result = replay(store, base, frames, auto_interval=1, update_layout=True)
    assert len(result["versions"]) == 1
    updated = archived_cells(store.read(result["versions"][0])["png"])
    expected = cells.copy()
    expected[2, 1], expected[2, 3] = 0, 100
    np.testing.assert_array_equal(updated, expected)
    assert store.list()[0][0]["current"] == base


def test_registered_live_layout_preserves_unknown_cells_and_persists(tmp_path):
    import base64
    from types import SimpleNamespace
    from lumina.t1_map_extension import registered_layout
    from lumina.t1_semantic_costmap import semantic_cells

    metadata, png, _ = artifact()
    path = tmp_path / "maps.sqlite3"
    store = MapWorkspace(path)
    version = store.create("实验室", "11", "测试", metadata, png)
    key = store.read(version)["artifact"]
    base = Geometry.factory(metadata)
    factory = SimpleNamespace(width=2, height=2, occupancy=[10, 95, -1, 0],
                              semantic_class=[26, 29, 255, 255], semantic_source=[3, 3, 0, 0])
    observation = {"geometry": vars(Geometry(2, 2, .05, .20, .05, np.pi/2)),
                   "cells": base64.b64encode(semantic_cells(factory)).decode()}
    geometry, cells, _ = registered_layout(base, observation)
    for x, y, value in ((.175, .075, 0), (.175, .125, 100), (.125, .075, -1), (.125, .125, 0)):
        u, v = geometry.pixel(x, y)
        assert cells[int(v), int(u)] == value
    factory.semantic_class[2] = 11
    observation["cells"] = base64.b64encode(semantic_cells(factory)).decode()
    assert registered_layout(base, observation) is None
    store.save_layout(key, {}, {(3, 2): 100})
    assert MapWorkspace(path).read_layout(key) == {(3, 2): 100}
    store.save_layout(key, {(3, 2): 100}, {})
    assert MapWorkspace(path).read_layout(key) == {}
    assert store.read(version)["png"] == png


def test_whole_directory_snapshot_and_preview_archive(tmp_path):
    metadata, _, _ = artifact()
    (tmp_path / "metadata.json").write_text(json.dumps(metadata))
    for name in ("grid_map_origin.pgm", "grid_map_origin.yaml", "opaque"):
        (tmp_path / name).write_bytes(name.encode())
    hashes, sizes = native_inventory(tmp_path)
    assert hashes["opaque"] == digest(b"opaque") and sizes["opaque"] == 6
    journal = tmp_path / "journal"
    write_record(journal, {"map_id": "1"})
    assert json.loads(journal.read_text(encoding="utf-8")) == {"map_id": "1"}


def test_real_archive_pixels_and_geometry():
    path = Path(__file__).resolve().parents[1] / "data/maps/factory_map_1_20261102"
    if not path.is_dir():
        pytest.skip("需本机归档的原厂地图 1，源码副本未附带")
    metadata = json.loads((path / "metadata.json").read_bytes())
    geometry = Geometry.factory(metadata)
    cells = archived_cells((path / "factory-map.png").read_bytes())
    assert (geometry.width, geometry.height) == (216, 196)
    assert dict(zip(*np.unique(cells, return_counts=True))) == {-1: 28862, 0: 12944, 100: 530}


def test_live_preview_distinguishes_owned_empty_grid_from_camera_loss(tmp_path, monkeypatch):
    from types import SimpleNamespace as S
    from lumina import t1_map_board as board

    now = 12_000_000_000
    build_state = {"task_id": "owned", "stage": 1, "state": 1}
    backend = S(grid=None, stereo_stamps={}, observe=lambda: build_state, boot_id=lambda: "boot",
                node=S(get_clock=lambda: S(now=lambda: S(nanoseconds=now)),
                       get_publishers_info_by_topic=lambda _: [S(node_name="aimrt_vslam")]))
    journal = S(value={"status": "building", "task_id": "owned", "recording_boot_id": "boot",
                       "grid_after_ns": 1_000_000_000})
    monkeypatch.setattr(board, "subscribe_mapping_grid", lambda backend: None)
    result = board.preview_mapping(backend, tmp_path, journal)
    assert result["status"] == "building" and "校正双目没有新帧" in result["detail"]
    backend.stereo_stamps[board.MAPPING_CAMERA_TOPICS[0]] = now
    result = board.preview_mapping(backend, tmp_path, journal)
    assert result["status"] == "building" and "尚未收到本次扫描栅格" in result["detail"]
    assert "校正双目" not in result["detail"]
    build_state.update(stage=3, state=2)
    assert board.preview_mapping(backend, tmp_path, journal)["status"] == "cancelled"


def test_queued_save_keeps_the_last_scan_diagnostic_visible(tmp_path):
    import json
    from t1_map_workbench import MapWorkbench

    root = create_root()
    root.withdraw()
    try:
        view = MapWorkbench(root, MapWorkspace(tmp_path / "maps.sqlite3"))
        view.link_log = tmp_path / "link.jsonl"
        view.build = {"session": "current"}
        view.busy = view.background = True
        detail = "原厂已进入建图 · 尚未收到本次扫描栅格"
        result = {"status": "building", "detail": detail, "preview_issue": "waiting_for_grid",
                  "grid_publishers": ["aimrt_vslam"], "no_fresh_stereo": False}

        def start_save(label, *_):
            view.status.set(label)
            view.busy = True

        view.run = start_save
        view.pending_action = ("正在保存原厂地图", None, None)
        view.jobs.put((view.preview, result, None))
        view.poll()

        assert view.status.get() == "正在保存原厂地图"
        assert view.canvas.itemcget(view.canvas.find_all()[0], "text") == detail
        assert json.loads(view.link_log.read_bytes())["preview_issue"] == "waiting_for_grid"
    finally:
        root.destroy()


@pytest.mark.parametrize("factory_status", ["cancelled", "building", "save_requested"])
def test_new_map_click_checks_the_previous_session_without_resending(tmp_path, monkeypatch, factory_status):
    import queue
    from types import SimpleNamespace as S
    import t1_map_workbench as ui

    monkeypatch.setattr(ui, "STORE", tmp_path / "maps.sqlite3")
    pending = tmp_path / "pending-build.json"
    pending.write_text('{"session":"old-session"}', encoding="utf-8")
    view = ui.MapWorkbench.__new__(ui.MapWorkbench)
    messages, calls = [], []
    view.status = S(set=messages.append)
    view.jobs, view.progress = queue.Queue(), queue.Queue()
    view.build = None
    view.busy, view.background, view.online = True, True, True
    view.pending_action = None
    view.remote = S(call=lambda action, **kwargs: calls.append((action, kwargs["session"])) or {"status": factory_status})
    view.draw = view.draw_obstacles = lambda: None
    view.new_build = lambda: calls.append("fresh-dialog")
    view.start()
    view.start()
    assert not calls
    assert "当前状态读取结束后" in messages[-1]
    _, worker, done = view.pending_action
    done(worker())
    assert calls[0] == ("check-build", "old-session")
    assert calls[1:] == (["fresh-dialog"] if factory_status == "cancelled" else [])
    assert pending.exists() == (factory_status != "cancelled")


def test_map_navigation_connect_does_not_reopen_a_saved_build(tmp_path, monkeypatch):
    import tkinter as tk
    from tkinter import ttk
    import t1_map_workbench as ui

    monkeypatch.setattr(ui, "STORE", tmp_path / "maps.sqlite3")
    monkeypatch.setattr(ui, "ACTIVE_NAVIGATION", tmp_path / "navigation.json")
    record = tmp_path / "pending-build.json"
    record.write_text('{"session":"previous"}', encoding="utf-8")
    root = create_root()
    root.withdraw()
    try:
        frame = ttk.Frame(root)
        view = ui.MapWorkbench(frame, can_start_navigation=lambda: True)
        view.link_log = tmp_path / "link.jsonl"
        view.connected({"boot_id": "current-boot"})
        assert view.build is None and record.is_file()
        widgets = [frame]
        labels = []
        while widgets:
            widget = widgets.pop()
            widgets.extend(widget.winfo_children())
            if isinstance(widget, ttk.Button):
                labels.append(widget.cget("text"))
        assert {"新建地图", "保存地图", "结束建图"}.issubset(labels)
    finally:
        root.destroy()

def test_new_map_draws_live_costmap_without_replacing_the_scan(tmp_path, monkeypatch):
    import t1_map_workbench as ui

    monkeypatch.setattr(ui, 'STORE', tmp_path / 'maps.sqlite3')
    root = create_root()
    root.withdraw()
    try:
        view = ui.MapWorkbench(root, can_start_navigation=lambda: True)
        view.link_log = tmp_path / 'link.jsonl'
        view.boot_id = 'boot'
        view.build = {'session': 'build'}
        geometry = vars(Geometry(4, 3, .05, 0., 0., 0.))
        frame = {'status': 'building', 'detail': '建图中', 'grid_stamp_ns': 1, 'geometry': geometry}
        scan = render_grid(np.zeros((3, 4), dtype=np.int8))
        view.preview({**frame, 'preview': scan})
        assert view.live_png == scan and '本次扫描' in view.costmap_detail.get()
        output = io.BytesIO()
        Image.new('RGBA', (4, 3), (143, 20, 33, 220)).save(output, 'PNG')
        costmap = {'scope': 'global', 'status': 'sampled', 'boot_id': 'boot', 'geometry': geometry,
                   'stamp_ns': 2, 'age_s': .1}
        view.preview({**frame, 'costmap': costmap, 'preview': output.getvalue()})
        assert view.live_png == scan and '实时全局代价图' in view.costmap_detail.get()
        assert sum(view.canvas.type(item) == 'image' for item in view.canvas.find_all()) == 2
        view.costmap_mode.set('局部代价图')
        view.select_layer()
        assert sum(view.canvas.type(item) == 'image' for item in view.canvas.find_all()) == 1
    finally:
        root.destroy()


@pytest.mark.parametrize("phase", ["start_requested", "building", "cancel_requested"])
def test_owned_cancelled_session_clears_without_map_command(tmp_path, phase):
    from types import SimpleNamespace as S
    from lumina.t1_map_board import SiteMapping

    backend = S(observe=lambda: {"task_id": "owned", "stage": 3, "state": 2})
    journal = SiteMapping(tmp_path, backend, tmp_path/"archive", "session")
    journal.value = {"status": phase, "task_id": "owned"}
    journal.persist()
    assert journal.command("cancel")["status"] == "cancelled"
    assert SiteMapping(tmp_path, backend, tmp_path/"archive", "session").value["status"] == "cancelled"


def test_owned_start_acceptance_is_recovered_from_status_without_resending(tmp_path):
    from types import SimpleNamespace as S
    from lumina.t1_map_board import SiteMapping

    state = {"task_id": "owned", "stage": 1, "state": 1}
    backend = S(observe=lambda: state, boot_id=lambda: "boot")
    journal = SiteMapping(tmp_path, backend, tmp_path / "archive", "session")
    journal.value = {"status": "start_requested", "task_id": "owned", "recording_boot_id": "boot"}
    journal.persist()

    journal.reconcile_terminal()

    saved = SiteMapping(tmp_path, backend, tmp_path / "archive", "session").value
    assert saved["status"] == "building" and saved["factory_state"] == state


def test_workbench_recovery_calls_existing_camera_only():
    from types import SimpleNamespace as S
    from t1_map_workbench import MapConnection

    events, commands = [], []

    def run(args, *, timeout, on_event):
        commands.append(args)
        assert timeout >= 180
        on_event({"event": "camera_health", "stage": "ready"})
        return {"status": "ready", "restarted": True}

    remote = MapConnection()
    remote.connection = S(brain=S(run=run))
    assert remote.call("recover-camera", on_event=events.append)["status"] == "ready"
    assert commands == [["camera-ready"]]
    assert events[0]["stage"] == "ready"


def test_connect_click_reopens_already_online_workbench():
    from types import SimpleNamespace as S
    from t1_map_workbench import MapWorkbench

    workbench = MapWorkbench.__new__(MapWorkbench)
    workbench.online = True
    workbench.busy = True  # A background read can be in progress after reboot.
    calls = []
    workbench.remote = S(close=lambda: calls.append("close"), call=lambda action: calls.append(action))
    jobs = []
    workbench.run = lambda label, worker, done: jobs.append((worker, done))
    workbench.connect()
    worker, done = jobs.pop()
    assert done == workbench.connected
    worker()
    assert calls == ["close", "status"]


def test_pose_stream_timeout_rebuilds_channel_over_existing_ssh():
    from types import SimpleNamespace as S
    from t1_map_workbench import MapConnection, MapDisconnected, MapStreamInterrupted

    remote = MapConnection()
    closed = []
    transport = S(is_active=lambda: True)
    brain = S(client=S(get_transport=lambda: transport))
    ssh = S(brain=brain, close=lambda: closed.append("ssh"))
    remote.connection = ssh
    remote.preview_channel = S(close=lambda: closed.append("channel"))

    def timeout(*args):
        raise TimeoutError("等待板端地图状态超时")

    remote.preview_sample = timeout
    with pytest.raises(MapStreamInterrupted, match="超时"):
        remote.call("pose")
    assert remote.connection is ssh and closed == ["channel"]
    remote.preview_sample = lambda *args: {"status": "tracking"}
    assert remote.call("pose") == {"status": "tracking"}
    assert remote.connection is ssh and remote.preview_failures == 0

    remote.preview_sample = timeout
    with pytest.raises(MapStreamInterrupted):
        remote.call("pose")
    with pytest.raises(MapDisconnected, match="重建失败"):
        remote.call("pose")
    assert remote.connection is None and closed == ["channel", "ssh"]


def test_reconnect_distinguishes_previous_boot_from_current_load(tmp_path, monkeypatch):
    from types import SimpleNamespace as S
    import t1_map_workbench as ui

    monkeypatch.setattr(ui, "STORE", tmp_path / "maps.sqlite3")
    workbench = ui.MapWorkbench.__new__(ui.MapWorkbench)
    workbench.online = False
    workbench.link_log = tmp_path / "link.jsonl"
    messages = []
    workbench.status = S(set=messages.append)
    workbench.action_error = S(set=lambda value: None)
    workbench.draw = workbench.draw_obstacles = lambda: None
    identity = {"map_id": "3", "native_files": {"metadata.json": "digest"}}
    row = {"native_ready": True, "metadata": identity, "artifact": "map-artifact"}
    workbench.db = S(list=lambda: ([], {"selected": "version"}), read=lambda _: row,
                     read_grid_edits=lambda _: ({}, {}))
    result = {"boot_id": "new", "selection": identity,
              "loaded": {"boot_id": "old", "identity": identity},
              "boot_restore": {"LoadState": "not-found", "ActiveState": "inactive"}}

    workbench.watched, workbench.pose = row, object()
    workbench.connected(result)
    assert workbench.watched is None and workbench.pose is None
    assert workbench.online and not workbench.check_connection
    assert "开机地图恢复未启用" in messages[-1]

    result["boot_restore"] = {"LoadState": "loaded", "ActiveState": "inactive", "UnitFileState": "disabled",
                              "wanted_at_boot": True}
    workbench.connected(result)
    assert workbench.check_connection and "等待本次开机地图加载回执" in messages[-1]

    result["boot_restore"]["timer"] = {"SubState": "waiting"}
    workbench.connected(result)
    assert workbench.check_connection and "等待开机恢复任务启动" in messages[-1]

    result["boot_restore"]["camera"] = {"ActiveState": "activating"}
    result["boot_restore"]["camera_stage"] = "waiting_for_body_state"
    workbench.connected(result)
    assert workbench.check_connection and "等待机身静止状态" in messages[-1]

    result["boot_restore"]["camera"]["ActiveState"] = "failed"
    result["boot_restore"]["camera_error"] = "未收到新鲜同帧 RGB-D"
    workbench.connected(result)
    assert not workbench.check_connection and "未收到新鲜同帧 RGB-D" in messages[-1]

    result["boot_restore"] = {"LoadState": "loaded", "ActiveState": "activating"}
    workbench.connected(result)
    assert workbench.check_connection and "正在开机恢复地图" in messages[-1]

    result["boot_restore"]["stage"] = "waiting_for_odom"
    workbench.connected(result)
    assert workbench.check_connection and "等待原厂里程计" in messages[-1]

    result["loaded"]["boot_id"] = "new"
    workbench.connected(result)
    assert workbench.watched == row and not workbench.check_connection
    assert "等待已加载版本" in messages[-1]


@pytest.mark.parametrize('tracks', [True, False])
def test_boot_restore_records_its_own_tracking_result(tmp_path, monkeypatch, tracks):
    from contextlib import nullcontext
    from types import SimpleNamespace as S
    import sys
    from lumina import t1_map_board as board

    root = tmp_path / 'data/maps/workbench'
    root.mkdir(parents=True)
    identity = {'map_id': '3', 'native_files': {'metadata.json': 'digest'}}
    write_record(root / 'boot-selection.json', identity)
    backend = S(boot_id=lambda: 'boot', start_modules=lambda: None, observe=lambda: {},
                node=S(get_clock=lambda: S(now=lambda: S(nanoseconds=20))))
    locks = set()

    def flock(file, flag):
        if flag == 4:
            locks.remove(Path(file.name).name)
        else:
            locks.add(Path(file.name).name)

    monkeypatch.setitem(sys.modules, 'fcntl', S(LOCK_EX=1, LOCK_NB=2, LOCK_UN=4, flock=flock))
    monkeypatch.setattr(board, 'FactoryMapBackend', lambda **_: nullcontext(backend))
    monkeypatch.setattr(board, 'wait_boot_odometry', lambda _: None)
    monkeypatch.setattr(board, 'resolve_factory_map', lambda _: {'map_path': str(root)})
    monkeypatch.setattr(board, 'native_inventory', lambda _: (identity['native_files'], {}))
    verified = []

    def wait_localized_pose(*, timeout, after_ns):
        stage = json.loads((root / 'boot-restore.json').read_bytes())
        assert stage['stage'] == 'localizing' and after_ns == 20
        assert not locks
        if not tracks:
            raise RuntimeError('原厂正在重定位')
        return {'stamp_ns': 22}

    nav = S(wait_localized_pose=wait_localized_pose,
            require_bound_base=lambda: verified.append(True),
            robot=S(latest={board.SLAM: (S(state_msg='kLoc:kInitializing'), 1.)}))

    def start(_backend, actual, profile, *, boot, workspace, on_localizing=None):
        assert locks == {'.mapping.lock', '.motion.lock'}
        assert actual == identity and boot
        receipt = {'status': 'localizing', 'boot_id': 'boot', 'map_id': '3'}
        return on_localizing(nav, receipt) if on_localizing else receipt

    monkeypatch.setattr(board, 'localize', start)
    if tracks:
        assert board.run_map_command(tmp_path, 'restore', {}, {})['status'] == 'tracking'
    else:
        with pytest.raises(RuntimeError, match='原厂正在重定位'):
            board.run_map_command(tmp_path, 'restore', {}, {})
    assert verified == ([True] if tracks else [])
    loaded = json.loads((root / 'last-loaded.json').read_bytes())
    assert loaded == {'boot_id': 'boot', 'identity': identity, 'source': 'boot'}
    result = json.loads((root / 'boot-restore.json').read_bytes())
    assert result['stage'] == ('tracking' if tracks else 'failed')
    assert result['map_id'] == '3'
    assert result.get('pose_stamp_ns') == (22 if tracks else None)
    if not tracks:
        assert result['error'] == '原厂正在重定位' and result['slam'] == 'kLoc:kInitializing'


def test_reconnected_workbench_shows_boards_boot_result(tmp_path, monkeypatch):
    from types import SimpleNamespace as S
    from t1_map_workbench import MapWorkbench

    view = MapWorkbench.__new__(MapWorkbench)
    view.online = True
    messages, errors = [], []
    view.status = S(set=messages.append)
    view.action_error = S(set=errors.append)
    view.pause_layout = view.reset_costmap_feedback = view.draw = view.draw_obstacles = lambda: None
    view.db = S(list=lambda: ([], dict.fromkeys(('selected', 'loaded', 'previous'))))
    identity = {'map_id': '3', 'native_files': {}}
    report = {'boot_id': 'boot', 'selection': identity,
              'loaded': {'identity': identity, 'boot_id': 'boot', 'source': 'boot'},
              'boot_restore': {'stage': 'localizing', 'ActiveState': 'activating', 'map_id': '3'}}
    view.connected(report)
    assert view.check_connection and '正在本机定位' in messages[-1]
    report['boot_restore'].update(stage='tracking', ActiveState='active')
    view.connected(report)
    assert not view.check_connection and '已完成开机定位' in messages[-1]
    report['boot_restore'].update(stage='failed', ActiveState='failed', error='原厂未进入跟踪')
    view.connected(report)
    assert not view.check_connection and '开机定位未确认' in messages[-1]
    assert errors[-1] == '原厂未进入跟踪'


def test_idle_map_connection_recovers_with_backoff_and_keeps_navigation_id(tmp_path, monkeypatch):
    import queue
    from types import SimpleNamespace as S
    import t1_map_workbench as ui

    monkeypatch.setattr(ui, "STORE", tmp_path / "maps.sqlite3")
    now = 100.
    monkeypatch.setattr(ui.time, "monotonic", lambda: now)
    workbench = ui.MapWorkbench.__new__(ui.MapWorkbench)
    workbench.online, workbench.check_connection = True, False
    workbench.busy, workbench.background = False, False
    workbench.build = workbench.watched = workbench.pending_action = None
    workbench.pose = workbench.live_pose = workbench.live_obstacles = None
    workbench.reconnect_delay = ui.RECONNECT_INITIAL_S
    workbench.next_poll = now
    workbench.boot_id, workbench.nav_run = "old", "original-run"
    workbench.status = workbench.action_error = S(set=lambda value: None)
    workbench.root = S(after=lambda *args: None)
    workbench.jobs, workbench.progress = queue.Queue(), queue.Queue()
    workbench.draw = workbench.draw_obstacles = workbench.pause_layout = lambda: None
    workbench.gate = PoseGate()
    workbench.link_log = tmp_path / "link.jsonl"
    responses = iter([ui.MapDisconnected("SSH lost"), ui.MapDisconnected("offline"), {"boot_id": "new"}])
    calls = []

    def remote_call(action):
        calls.append(action)
        response = next(responses)
        if isinstance(response, Exception):
            raise response
        return response

    def run(label, worker, done):
        workbench.busy = workbench.background = True
        try:
            workbench.jobs.put((done, worker(), None))
        except ui.MapDisconnected as error:
            workbench.jobs.put((done, None, error))

    workbench.remote = S(call=remote_call)
    workbench.run = run
    workbench.poll()
    workbench.poll()
    assert not workbench.online and workbench.next_poll == 102.
    now = 101.
    workbench.poll()
    assert calls == ["status"]
    now = 102.
    workbench.poll()
    workbench.poll()
    assert workbench.next_poll == 106.
    now = 106.
    workbench.poll()
    workbench.poll()
    assert calls == ["status"] * 3
    assert workbench.online and workbench.boot_id == "new" and workbench.nav_run == "original-run"
    assert workbench.reconnect_delay == ui.RECONNECT_INITIAL_S
    assert workbench.next_poll == now + ui.IDLE_STATUS_INTERVAL_S
    events = [json.loads(line)["kind"] for line in workbench.link_log.read_text(encoding="utf-8").splitlines()]
    assert events == ["MapDisconnected", "MapDisconnected", "MapConnected"]


def test_reconnect_validates_installed_release_on_the_board(tmp_path, monkeypatch):
    import hashlib
    import shlex
    import subprocess
    import sys
    import t1_agent_remote as remote

    release = tmp_path / "releases" / "version"
    source = release / "src" / "agent.py"
    source.parent.mkdir(parents=True)
    content = b"print('same release')\n"
    source.write_bytes(content)
    entries = {"src/agent.py": (hashlib.sha256(content).hexdigest(), len(content))}

    def execute(client, command, *, timeout, input_text):
        completed = subprocess.run([sys.executable, *shlex.split(command)[1:]], input=input_text,
                                   capture_output=True, text=True, timeout=timeout)
        return {"exit_code": completed.returncode, "stdout": completed.stdout}

    monkeypatch.setattr(remote, "execute_capture", execute)
    assert remote.verify_release(None, str(release), entries)
    source.write_bytes(b"X" + content[1:])
    assert not remote.verify_release(None, str(release), entries)
    source.unlink()
    assert not remote.verify_release(None, str(release), entries)


def test_status_reads_restore_state_without_creating_map_locks(tmp_path, monkeypatch):
    from types import SimpleNamespace as S
    from lumina.t1_map_board import run_map_command

    root = tmp_path / "data/maps/workbench"
    root.mkdir(parents=True)
    (root / "boot-selection.json").write_text('{"map_id":"3"}', encoding="utf8")
    (root / "last-loaded.json").write_text('{"boot_id":"old"}', encoding="utf8")
    monkeypatch.setattr(Path, "read_text", lambda self, **kw: "new\n")
    monkeypatch.setattr("lumina.t1_map_board.subprocess.run",
                        lambda *a, **kw: S(stdout="LoadState=not-found\nActiveState=inactive\n"))
    result = run_map_command(tmp_path, "status", {}, {})
    assert result["boot_id"] == "new" and result["loaded"]["boot_id"] == "old"
    assert result["selection"]["map_id"] == "3" and result["boot_restore"]["LoadState"] == "not-found"
    assert not (tmp_path / "runs").exists()


@pytest.mark.parametrize("permitted", [True, False])
def test_boot_enable_checks_linger_without_starting_map(tmp_path, monkeypatch, permitted):
    from types import SimpleNamespace as S
    from lumina.t1_map_board import install_boot_service

    monkeypatch.setattr(Path, "home", lambda: tmp_path)
    monkeypatch.delenv("XDG_CONFIG_HOME", raising=False)
    monkeypatch.delenv("XDG_DATA_HOME", raising=False)
    calls = []

    def run(args, **kwargs):
        calls.append(args)
        if args[0] == "id":
            return S(stdout="run\n")
        if args[:2] == ["loginctl", "show-user"]:
            granted = permitted and any("enable-linger" in call for call in calls)
            return S(stdout="yes\n" if granted else "no\n")
        if args[2:4] == ["show", "default.target"]:
            wants = tmp_path / ".local/share/systemd/user/default.target.wants"
            return S(returncode=0, stdout=" ".join(link.name for link in wants.iterdir()), stderr="")
        return S(returncode=0, stdout="", stderr="")

    monkeypatch.setattr("lumina.t1_map_board.subprocess.run", run)
    service = tmp_path / ".local/share/systemd/user/lumina-site-map.service"
    if permitted:
        wants = service.parent / "default.target.wants"
        wants.mkdir(parents=True)
        for name in (service.name, "lumina-camera-ready.service"):
            (service.parent / name).write_text("previous unit")
            (wants / name).symlink_to(Path("..") / name)
        (wants / "other.service").symlink_to(Path("..") / "other.service")
        assert install_boot_service(tmp_path, tmp_path)["status"] == "enabled"
        assert service.is_file()
        timer = service.with_suffix(".timer")
        link = wants / timer.name
        assert link.is_symlink() and link.resolve() == timer
        assert "OnStartupSec=" in timer.read_text() and f"Unit={service.name}" in timer.read_text()
        camera = service.with_name("lumina-camera-ready.service")
        assert "camera-ready --boot" in camera.read_text()
        assert "Requires=lumina-camera-ready.service\nAfter=lumina-camera-ready.service\n" in service.read_text()
        assert {p.name for p in wants.iterdir()} == {timer.name, "other.service"}
        assert not (tmp_path / ".config").exists()
        assert install_boot_service(tmp_path, tmp_path)["status"] == "enabled"
    else:
        with pytest.raises(RuntimeError, match="loginctl enable-linger run"):
            install_boot_service(tmp_path, tmp_path)
        assert not service.exists()
    assert ["loginctl", "--no-ask-password", "enable-linger", "run"] in calls
    assert all("start" not in call and "--now" not in call for call in calls)


def test_mapping_snapshot_keeps_old_grid_and_uses_only_fresh_map_body_pose():
    import math
    import time
    from types import SimpleNamespace as S
    from lumina import t1_map_board as board

    def header(ns, frame):
        return S(stamp=S(sec=ns//10**9, nanosec=ns%10**9), frame_id=frame)

    now = 10_000_000_000
    stamp = now - 100_000_000
    q = S(x=0., y=0., z=math.sin(math.pi/4), w=math.cos(math.pi/4))
    pose = S(header=header(stamp, "map"), child_frame_id="base_link",
             pose=S(pose=S(position=S(x=1., y=.5), orientation=q)))
    grid = S(header=header(2_000_000_000, "map"),
             info=S(width=40, height=30, resolution=.05,
                    origin=S(position=S(x=0., y=0.), orientation=S(x=0., y=0., z=0., w=1.))))
    backend = S(grid=grid, mapping_poses={"/odometry": pose}, mapping_slam=("kMap:kMapping", time.monotonic()),
                node=S(get_clock=lambda: S(now=lambda: S(nanoseconds=now)),
                       get_publishers_info_by_topic=lambda topic: [S(node_name="aimrt_vslam")]))
    value = {"status": "building", "task_id": "owned", "recording_boot_id": "boot", "grid_after_ns": 1_000_000_000}
    state = {"task_id": "owned", "stage": 1, "state": 1}

    result, seen = board.mapping_snapshot(backend, value, state, "boot")
    assert seen is grid and "上一帧栅格 8.0 秒前" in result["detail"]
    assert result["mapping_pose"]["yaw"] == pytest.approx(math.pi/2)
    assert result["mapping_pose"]["stamp_ns"] == stamp
    pose.child_frame_id = "camera"
    assert board.mapping_snapshot(backend, value, state, "boot")[0]["mapping_pose"] is None
    pose.child_frame_id = "base_link"
    pose.header.frame_id = "odom"
    assert board.mapping_snapshot(backend, value, state, "boot")[0]["mapping_pose"] is None
    pose.header = header(5_000_000_000, "map")
    assert board.mapping_snapshot(backend, value, state, "boot")[0]["mapping_pose"] is None
    assert board.mapping_snapshot(backend, value, {**state, "task_id": "foreign"}, "boot")[1] is None


@pytest.mark.parametrize('publishers,grid_ns,camera_fresh,reason', [
    ([], None, True, 'no_grid_publisher'),
    (['aimrt_vslam'], None, False, 'waiting_for_grid'),
    (['aimrt_vslam'], 1_000_000_000, True, 'grid_before_session'),
    (['aimrt_vslam'], 11_000_000_000, True, 'grid_after_board_clock'),
    (['other'], 9_000_000_000, True, 'unverified_grid_publisher'),
])
def test_mapping_snapshot_reports_why_the_canvas_has_no_grid(publishers, grid_ns, camera_fresh, reason):
    from types import SimpleNamespace as S
    from lumina.t1_map_board import mapping_snapshot

    now = 10_000_000_000
    node = S(get_clock=lambda: S(now=lambda: S(nanoseconds=now)),
             get_publishers_info_by_topic=lambda _: [S(node_name=name) for name in publishers])
    grid = None if grid_ns is None else S(header=S(stamp=S(sec=grid_ns // 10**9, nanosec=0)))
    backend = S(node=node, grid=grid, stereo_stamps={'right': now} if camera_fresh else {})
    value = {'status': 'building', 'task_id': 'owned', 'recording_boot_id': 'boot', 'grid_after_ns': 1_000_000_000}
    status, accepted = mapping_snapshot(backend, value, {'task_id': 'owned', 'stage': 1, 'state': 1}, 'boot')
    assert accepted is None
    assert status['preview_issue'] == reason
    assert ('恢复相机与感知' in status['detail']) is not camera_fresh


def test_new_map_stream_reuses_bound_costmaps_for_this_scan_only(tmp_path, monkeypatch):
    from contextlib import nullcontext
    import sys
    from types import SimpleNamespace as S
    from lumina import t1_map_board as board

    clock = [0.]
    monkeypatch.setattr(board.time, 'monotonic', lambda: clock[0])
    def abstamp(ns):
        return S(sec=0, nanosec=ns)

    origin = S(position=S(x=0., y=0., z=0.), orientation=S(x=0., y=0., z=0., w=1.))
    grid = S(info=S(width=2, height=1, resolution=.05, origin=origin),
             header=S(frame_id='map', stamp=abstamp(20)), data=[0, 100])
    base = [grid, 5]
    response = S(header=S(frame_id='map', stamp=abstamp(29)), data=bytes([0, 254]),
                 metadata=S(size_x=2, size_y=1, resolution=.05, origin=origin, map_load_time=abstamp(5)))
    requested = []
    client = S(service_is_ready=lambda: True, call_async=lambda _: S(
        done=lambda: True, result=lambda: S(map=response)))
    node = S(get_clock=lambda: S(now=lambda: S(nanoseconds=30)),
             create_client=lambda _type, service: requested.append(service) or client)
    backend = S(node=node, state={}, boot_id=lambda: 'boot')
    monkeypatch.setattr(board, 'FactoryMapBackend', lambda **_: nullcontext(backend))
    monkeypatch.setattr(board, 'subscribe_mapping_grid', lambda _: None)
    monkeypatch.setattr(board, 'FactoryBaseReader', lambda _: S(poll=lambda: tuple(base)))
    monkeypatch.setattr(board, 'mapping_snapshot', lambda *_: ({'status': 'building', 'grid_stamp_ns': 20}, grid))
    monkeypatch.setitem(sys.modules, 'nav2_msgs.srv', S(GetCostmap=S(Request=object)))
    session = 'a'*32
    journal = tmp_path / 'data/maps/workbench' / ('session-' + session) / 'teaching-map.json'
    journal.parent.mkdir(parents=True)
    journal.write_text('{"task_id":"task","grid_after_ns":10}', encoding='utf-8')

    def serve(_backend, _commands, _wire, sample, *, select_costmap):
        select_costmap('global')
        meta, scan_png = sample()
        assert scan_png and meta['costmap']['status'] == 'waiting_for_map'
        assert not requested
        base[:] = [S(info=grid.info, header=grid.header, data=[100, 100]), 22]
        meta, png = sample()
        assert not png and meta['costmap']['status'] == 'waiting_for_map'
        assert not requested
        base[:] = [grid, 24]
        sample()
        assert requested == [board.bound_costmap_service('global')]
        meta, png = sample()
        assert not png and meta['costmap']['status'] == 'waiting_for_map'
        clock[0] += 1
        response.metadata.map_load_time = abstamp(24)
        sample()
        meta, png = sample()
        assert meta['costmap']['scope'] == 'global' and meta['costmap']['status'] == 'sampled'
        assert png != scan_png
        with Image.open(io.BytesIO(png)) as image:
            assert image.getpixel((1, 0)) == (143, 20, 33, 220)

    monkeypatch.setattr(board, 'serve_preview_samples', serve)
    board.serve_mapping_preview(tmp_path, session, None, None)


def test_preview_stream_reuses_channel_and_sends_png_only_on_grid_change():
    from types import SimpleNamespace as S
    from lumina.t1_map_workspace import PREVIEW_HEADER, PREVIEW_MAGIC, encode
    from t1_map_workbench import MapConnection

    png = render_grid([[0, 100]])

    class Channel:
        closed = False
        count = 0

        def settimeout(self, value):
            pass

        def exec_command(self, command):
            assert command == ["site-map-preview-stream", "session"]

        def exit_status_ready(self):
            return False

        def recv_stderr_ready(self):
            return False

        def sendall(self, data):
            assert data == b"sample\n"
            body = png if self.count == 0 else b""
            self.count += 1
            meta = encode({"status": "building", "grid_stamp_ns": 1, "mapping_pose": {"x": self.count}}).encode()
            self.wire = bytearray(PREVIEW_HEADER.pack(PREVIEW_MAGIC, len(meta), len(body)) + meta + body)

        def recv_ready(self):
            return bool(self.wire)

        def recv(self, n):
            chunk = self.wire[:min(n, 3)]
            del self.wire[:len(chunk)]
            return bytes(chunk)

    channel = Channel()
    opened = []

    def open_session(*, timeout):
        opened.append(timeout)
        return channel

    remote = MapConnection()
    brain = S(client=S(get_transport=lambda: S(open_session=open_session)), command=lambda args: args)
    assert remote.preview(brain, "session")["preview"] == png
    next_frame = remote.preview(brain, "session")
    assert next_frame["mapping_pose"]["x"] == 2 and "preview" not in next_frame
    assert len(opened) == 1

@pytest.mark.parametrize("split", [3, 16, -3])
def test_preview_delayed_partial_frame_resumes_without_resending_or_restarting(monkeypatch, split):
    from types import SimpleNamespace as S
    import t1_map_workbench as ui
    from lumina.t1_map_workspace import PREVIEW_HEADER, PREVIEW_MAGIC, encode

    clock = [0.]
    monkeypatch.setattr(ui.time, "monotonic", lambda: clock[0])
    monkeypatch.setattr(ui.time, "sleep", lambda seconds: clock.__setitem__(0, clock[0] + 5))
    png = render_grid([[0, 100]])
    meta = encode({"status": "building", "grid_stamp_ns": 1}).encode()
    wire = PREVIEW_HEADER.pack(PREVIEW_MAGIC, len(meta), len(png)) + meta + png
    boundary = split if split > 0 else len(wire) + split

    class Channel:
        closed = False
        allowance = boundary
        requests = 0

        def settimeout(self, value):
            pass

        def exec_command(self, command):
            pass

        def exit_status_ready(self):
            return False

        def recv_stderr_ready(self):
            return False

        def sendall(self, data):
            assert data == b"sample\n"
            self.requests += 1
            self.data = bytearray(wire)

        def recv_ready(self):
            return self.allowance > 0 and bool(self.data)

        def recv(self, size):
            size = min(size, self.allowance)
            result = bytes(self.data[:size])
            del self.data[:size]
            self.allowance -= len(result)
            return result

        def close(self):
            self.closed = True

    channel = Channel()
    opened = []
    transport = S(is_active=lambda: True, open_session=lambda **kwargs: opened.append(True) or channel)
    brain = S(client=S(get_transport=lambda: transport), command=lambda args: args)
    remote = ui.MapConnection()
    remote.connection = S(brain=brain)

    with pytest.raises(ui.MapSamplePending):
        remote.call("preview", session="same-session")
    assert not channel.closed and bytes(remote.preview_buffer) == wire[:boundary]
    assert channel.requests == 1 and remote.preview_failures == 0
    channel.allowance = len(wire)
    result = remote.call("preview", session="same-session")
    assert result["preview"] == png and result["status"] == "building"
    assert result["stream_timing"]["request_ms"] == 5000
    assert channel.requests == 1 and len(opened) == 1 and not remote.preview_buffer


def test_delayed_complete_frame_keeps_ui_waiting_for_current_position():
    from types import SimpleNamespace as S
    from t1_map_workbench import MapWorkbench

    view = MapWorkbench.__new__(MapWorkbench)
    view.boot_id = "same-boot"
    view.pose = object()
    view.live_obstacles = object()
    view.costmap_snapshots = {("global", "map"): object()}
    view.last_keepout_feedback = {"status": "subscribed"}
    feedback = []
    view.keepout_detail = S(set=feedback.append)
    messages, events = [], []
    view.status = S(set=messages.append)
    view.pause_layout = view.draw = view.draw_obstacles = lambda: None
    view.write_blue_point_event = lambda kind, **details: events.append(kind)
    view.receive_pose({"status": "tracking", "boot_id": "same-boot", "pose": {},
                       "keepout": {"status": "subscribed"},
                       "stream_timing": {"request_ms": 6200}})
    assert view.pose is None and view.live_obstacles is None
    assert ("global", "map") in view.costmap_snapshots and view.last_keepout_feedback is None
    assert feedback == ["回执已过期 · 等待新帧"]
    assert "等待当前位姿" in messages[-1] and events == ["delayed_frame"]


def test_costmap_layers_update_independently_until_stop_and_survive_reopen(tmp_path):
    from t1_map_workbench import MapRefresh, MapWorkbench

    path = tmp_path / "maps.sqlite3"
    db = MapWorkspace(path)
    metadata, png, _ = artifact()
    row = db.read(db.create("实验室", "11", "测试", metadata, png))
    map_artifact, version = row["artifact"], row["id"]
    global_key = ("global", map_artifact)
    local_key = ("local", map_artifact)
    view = MapWorkbench.__new__(MapWorkbench)
    view.db, view.row = db, row
    geometry = Geometry(2, 2, .05, 0., 0., 0.)
    prior = (*global_key, geometry, b"old", 5)
    view.costmap_snapshots = {global_key: prior}

    def frame(scope, stamp, body=b"new", boot="boot"):
        return {"costmap": {"scope": scope, "status": "sampled", "boot_id": boot,
                           "stamp_ns": stamp, "age_s": .1, "geometry": vars(geometry)}, "preview": body}

    assert not view.collect_costmap_snapshot(frame("global", 15), {})
    assert view.costmap_snapshots == {global_key: prior}
    view.map_refresh = MapRefresh(("boot", map_artifact), version, 10)
    assert not view.collect_costmap_snapshot(frame("global", 10), {})
    assert not view.collect_costmap_snapshot(frame("global", 15, boot="old-boot"), {})
    assert view.collect_costmap_snapshot(frame("global", 15), {})
    assert view.costmap_snapshots[global_key][3:] == (b"new", 15)
    assert local_key not in view.costmap_snapshots
    assert view.map_refresh.scope == "local"
    assert view.collect_costmap_snapshot(frame("local", 16, b"local"), {})
    assert view.collect_costmap_snapshot(frame("global", 17, b"newer"), {})
    assert view.costmap_snapshots[global_key][3:] == (b"newer", 17)
    assert view.costmap_snapshots[local_key][3:] == (b"local", 16)
    view.toggle_layout()
    assert view.map_refresh is None
    assert not view.collect_costmap_snapshot(frame("local", 20, b"late"), {})
    assert MapWorkspace(path).read_costmap_snapshots(map_artifact) == view.costmap_snapshots


def test_costmap_button_accepts_one_snapshot_and_ignores_later_frames(tmp_path):
    from types import SimpleNamespace as S
    from t1_map_workbench import MapWorkbench

    view = MapWorkbench.__new__(MapWorkbench)
    view.row = view.watched = {"id": "v", "artifact": "a"}
    view.boot_id, view.online, view.build, view.chat_replay = "boot", True, None, None
    view.status = S(set=lambda text: None)
    view.costmap_mode = S(get=lambda: "全局代价图")
    view.draw = lambda: None
    view.db = MapWorkspace(tmp_path / "maps.sqlite3")
    view.db.save_costmap_snapshot = lambda *args: None
    view.costmap_snapshots = {}
    geometry = Geometry(2, 2, .05, 0., 0., 0.)
    sample = {"costmap": {"scope": "global", "status": "sampled", "boot_id": "boot",
                         "stamp_ns": 15, "age_s": .1, "geometry": vars(geometry)}, "preview": b"snapshot"}

    assert view.requested_costmap_scope() == "map"
    assert not view.collect_costmap_snapshot(sample, {})
    view.read_costmap_once()
    assert view.requested_costmap_scope() == "global"
    assert view.collect_costmap_snapshot(sample, {})
    assert view.requested_costmap_scope() == "map"
    assert not view.collect_costmap_snapshot(sample, {})


@pytest.mark.parametrize("message_info", [(), ({"publisher_gid": [1, 2]},)])
def test_mapping_subscription_keeps_running_after_tf_and_returns_first_grid(monkeypatch, message_info):
    import sys
    from types import SimpleNamespace as S
    from lumina.t1_map_board import mapping_snapshot, subscribe_mapping_grid

    qos = S(QoSProfile=lambda **_: object(), DurabilityPolicy=S(TRANSIENT_LOCAL=1),
            ReliabilityPolicy=S(RELIABLE=1), qos_profile_sensor_data=object())
    modules = {"aimdk_msgs.msg": S(SlamState=object), "nav_msgs.msg": S(OccupancyGrid=object, Odometry=object),
               "rclpy.qos": qos, "sensor_msgs.msg": S(Image=object), "tf2_msgs.msg": S(TFMessage=object),
               "tf2_ros": S(Buffer=object, TransformListener=lambda *_: None)}
    for name, module in modules.items():
        monkeypatch.setitem(sys.modules, name, module)

    callbacks = {}
    now = 10_000_000_000
    node = S(create_subscription=lambda _, topic, callback, qos: callbacks.setdefault(topic, callback),
             get_clock=lambda: S(now=lambda: S(nanoseconds=now)),
             get_publishers_info_by_topic=lambda _: [S(node_name="aimrt_vslam")])
    backend = S(node=node)
    subscribe_mapping_grid(backend)

    header = S(stamp=S(sec=9, nanosec=0), frame_id="map")
    transform = S(header=header, child_frame_id="odom")
    callbacks["/tf"](S(transforms=[transform]), *message_info)
    grid = S(header=header, info=S(width=2, height=2, resolution=.05, origin=S(
        position=S(x=0., y=0.), orientation=S(x=0., y=0., z=0., w=1.))))
    callbacks["/grid_map"](grid)

    value = {"status": "building", "task_id": "owned", "recording_boot_id": "boot", "grid_after_ns": 1}
    state = {"task_id": "owned", "stage": 1, "state": 1}
    receipt, accepted = mapping_snapshot(backend, value, state, "boot")
    key = bytes(message_info[0]["publisher_gid"]) if message_info else b""
    assert backend.mapping_tf[("odom", key)] is transform
    assert accepted is grid and receipt["grid_stamp_ns"] == 9_000_000_000


def test_mapping_tf_accepts_humble_single_factory_publisher_and_rejects_ambiguous_tf(monkeypatch):
    import sys
    from types import SimpleNamespace as S
    from lumina import t1_map_board as board

    monkeypatch.setitem(sys.modules, "rclpy.time", S(Time=lambda **kwargs: kwargs))
    monkeypatch.setitem(sys.modules, "tf2_ros", S(TransformException=RuntimeError))
    rotation = S(x=0., y=0., z=0., w=1.)
    tf = S(header=S(stamp=S(sec=9, nanosec=900_000_000)),
           transform=S(translation=S(x=1., y=2.), rotation=rotation))
    publishers = [S(node_name="aimrt_vslam", endpoint_gid=[1, 2])]
    backend = S(mapping_tf={("odom", b""): tf},
                node=S(get_publishers_info_by_topic=lambda topic: publishers),
                mapping_tf_buffer=S(lookup_transform=lambda target, source, stamp: S(
                    transform=S(translation=S(x=.2, y=.3), rotation=rotation))))
    pose = board.mapping_tf_pose(backend, 10_000_000_000, 1)
    assert (pose["x"], pose["y"], pose["source"]) == (1.2, 2.3, "/tf")
    publishers.append(S(node_name="map_to_odom_tf_publisher", endpoint_gid=[3, 4]))
    assert board.mapping_tf_pose(backend, 10_000_000_000, 1) is None
    backend.mapping_tf = {("odom", b"\x01\x02"): tf}
    assert board.mapping_tf_pose(backend, 10_000_000_000, 1)["source"] == "/tf"
    assert board.mapping_tf_pose(backend, 12_000_000_000, 1) is None


def test_obstacle_window_contains_only_fresh_factory_lethal_cells():
    from types import SimpleNamespace as S
    from lumina import t1_map_board as board

    grid = S(header=S(frame_id="map", stamp=S(sec=9, nanosec=900_000_000)),
             info=S(width=5, height=2, resolution=.05,
                    origin=S(position=S(x=-.2, y=-.1), orientation=S(x=0., y=0., z=0., w=1.))),
             data=[-1, 100, 100, 99, 0, 100, 99, 0, 100, 100])
    publisher = S(node_namespace="/local_costmap", node_name="local_costmap")
    backend = S(obstacle_grid=grid, node=S(get_publishers_info_by_topic=lambda topic: [publisher]))
    result = board.realtime_obstacles(backend, 10_000_000_000, 1)
    assert result["runs"] == [[0, 1, 3], [1, 0, 1], [1, 3, 5]]
    assert board.realtime_obstacles(backend, 11_000_000_000, 1) is None
    assert board.realtime_obstacles(backend, 10_000_000_000, 9_900_000_000) is None
    publisher.node_name = "other"
    assert board.realtime_obstacles(backend, 10_000_000_000, 1) is None


def test_factory_archive_retry_keeps_existing_png_and_landmarks(tmp_path):
    db = MapWorkspace(tmp_path/"maps.db")
    metadata, png, _ = artifact()
    metadata["create_utc_time"] = 10
    preview = db.create("A", "1", "Map", metadata, png)
    photo = render_grid([[0]])
    visual = {"landmarks": [landmark("door", photo)], "connections": []}
    annotated = db.commit(preview, visual, photos=[photo])
    factory_metadata, native = native_bundle(metadata)
    with pytest.raises(ValueError):
        db.create("A", "1", "Map", {**factory_metadata, "create_utc_time": 20}, png, native)
    full = db.create("A", "1", "Map", factory_metadata, png, native)
    assert db.read(full)["parent"] == annotated
    assert db.read(full)["png"] == png
    assert db.read(full)["visual"] == visual
    assert db.read(annotated)["native"] is None

def test_streamed_native_backup_uses_independent_navigation_geometry(tmp_path):
    from lumina.t1_map_navigation import read_factory_navigation_grid

    store = MapWorkspace(tmp_path/"workspace"/"maps.sqlite3")
    metadata, png, _ = artifact()
    metadata["create_utc_time"] = 10
    preview = store.create("A", "1", "Map", metadata, png)
    folder = tmp_path/"incoming"
    folder.mkdir()
    (folder/"occupancy_map.png").write_bytes(png)
    (folder/"metadata.json").write_text(json.dumps(metadata), encoding="utf-8")
    (folder/"grid_map_origin.yaml").write_text(
        "image: grid_map_origin.pgm\nresolution: 0.05\norigin: [0, 0.05, 0]\n", encoding="utf-8")
    Image.new("L", (7, 4)).save(folder/"grid_map_origin.pgm")
    hashes, sizes = native_inventory(folder)
    nav = read_factory_navigation_grid(folder)
    assert nav["width"] == 7 and nav["height"] == 4 and nav["origin"] == [0, .05, 0]
    record = {**metadata, "native_files": hashes, "native_sizes": sizes, "navigation_geometry": nav}
    full = store.create("A", "1", "Map", record, png, folder)
    row = store.read(full)
    assert row["native_ready"] and row["parent"] == preview and row["png"] == png
    assert Geometry.factory(row["metadata"]) == Geometry.factory(metadata)
    assert row["native"] is None and not folder.exists()
    store.verify_local_native(row["metadata"])
    archived = store.native_directory(row["metadata"])/"occupancy_map.png"
    archived.write_bytes(bytes([0]) + png[1:])
    with pytest.raises(ValueError, match="校验失败"):
        store.verify_local_native(row["metadata"])


def test_workbench_downloads_native_files_over_existing_sftp(tmp_path, monkeypatch):
    from types import SimpleNamespace as S
    import t1_map_workbench as ui

    monkeypatch.setattr(ui, "STORE", tmp_path/"maps.sqlite3")
    files = {"data.bin": b"native", "index/parts.bin": b"index"}
    requests, events = [], []
    root = "/robot/data/keyinfo/MapManagerModule/3"

    def lstat(path):
        return S(st_mode=0o100600, st_size=len(files[path.removeprefix(root+"/")]))

    def download(remote, local, *, callback):
        requests.append(remote)
        data = files[remote.removeprefix(root+"/")]
        Path(local).write_bytes(data)
        callback(len(data), len(data))

    result = {"native_source": root, "metadata": {"map_id": "3",
              "native_files": {name: digest(body) for name, body in files.items()},
              "native_sizes": {name: len(body) for name, body in files.items()}}}
    brain = S(sftp=S(lstat=lstat, get=download))
    local = ui.MapConnection().download_native(brain, result, events.append)
    assert native_inventory(local) == (result["metadata"]["native_files"], result["metadata"]["native_sizes"])
    assert requests == [root+"/"+name for name in files] and len(events) == len(files)


def test_saved_map_tracks_with_fresh_factory_tf_when_loc_pose_is_silent(monkeypatch):
    import sys
    import time
    from types import SimpleNamespace as S
    from lumina import t1_map_board as board

    monkeypatch.setitem(sys.modules, "rclpy.time", S(Time=lambda **kwargs: kwargs))
    monkeypatch.setitem(sys.modules, "tf2_ros", S(TransformException=LookupError))
    stamp = 9_900_000_000
    header = S(frame_id="map", stamp=S(sec=9, nanosec=900_000_000))
    q = S(x=0., y=0., z=0., w=1.)
    grid = S(header=header, info=S(width=6, height=5, resolution=.05,
             origin=S(position=S(x=0., y=0.), orientation=q)), data=[0]*30)
    expected = {"width": 6, "height": 5, "resolution": .05, "origin": [0., 0., 0.]}
    calls = []
    map_x = .1

    def lookup(frame, child, query):
        calls.append((frame, child, query))
        x = map_x if frame == "map" else .2
        return S(header=header, transform=S(translation=S(x=x, y=.08), rotation=q))

    slam = ("kLoc:kTracking", time.monotonic())
    tf = S(lookup_transform=lookup)
    def checked_clock():
        assert calls[-1] == ("map", "base_link", {})
        return 10_000_000_000

    pose, source = board.saved_pose_sample(expected, grid, slam, None, tf, checked_clock)
    assert source == "factory_tf"
    assert pose == {"stamp_ns": stamp, "x": .1, "y": .08, "yaw": 0.,
                    "odom_x": .2, "odom_y": .08, "odom_yaw": 0.}
    assert calls == [("map", "base_link", {}), ("odom", "base_link", {"nanoseconds": stamp})]
    nav = board.MapNavigation.__new__(board.MapNavigation)
    nav.expected = expected
    nav.map_id = "3"
    nav.native = S(tf=tf)
    nav.robot = S(latest={board.GLOBAL_MAP: (grid, slam[1]), board.SLAM: (S(state_msg=slam[0]), slam[1])},
                  cancelled=lambda: False,
                  node=S(get_clock=lambda: S(now=lambda: S(nanoseconds=10_000_000_000))))
    assert nav.localized_pose() == pose and nav.alignment()["source_ns"] == stamp
    with pytest.raises(RuntimeError, match="重定位"):
        board.saved_pose_sample(expected, grid, ("kLoc:kRecovering", slam[1]), None, tf, checked_clock)
    with pytest.raises(RuntimeError, match="过期"):
        board.saved_pose_sample(expected, grid, slam, None, tf, lambda: 12_000_000_000)
    with pytest.raises(RuntimeError, match="栅格"):
        board.saved_pose_sample({**expected, "width": 8}, grid, slam, None, tf, checked_clock)
    loc = S(header=header, pose=S(pose=S(position=S(x=1., y=.08), orientation=q)))
    with pytest.raises(RuntimeError, match="不一致"):
        board.saved_pose_sample(expected, grid, slam, loc, tf, checked_clock)
    for coverage in (100, -1):
        grid.data = [coverage]*30
        assert board.saved_pose_sample(expected, grid, slam, None, tf, checked_clock)[0] == pose
    map_x = .42
    outside, _ = board.saved_pose_sample(expected, grid, slam, None, tf, checked_clock)
    assert outside["x"] == .42
    # Original TF diverged during factory relocalization, while tracked odometry stayed near the robot.
    map_x = 428027342821.6424
    for located in (None, S(header=S(frame_id="map", stamp=S(sec=8, nanosec=0)), pose=loc.pose)):
        with pytest.raises(RuntimeError, match="栅格索引"):
            board.saved_pose_sample(expected, grid, slam, located, tf, checked_clock)
    with pytest.raises(board.LocalizationUnavailable, match="栅格索引"):
        nav.localized_pose(compare_loc_pose=False)


def test_teaching_map_page_selects_heading_before_sending_versioned_goal(tmp_path, monkeypatch):
    import math
    import time
    from types import SimpleNamespace as S
    import t1_map_workbench as ui

    marker = tmp_path / "active-navigation.json"
    monkeypatch.setattr(ui, "ACTIVE_NAVIGATION", marker)
    geometry = Geometry(30, 20, .1, 2., -3., math.pi / 2)
    view = ui.MapWorkbench.__new__(ui.MapWorkbench)
    view.build = None
    view.navigation_only = True
    view.grid_tool = S(get=lambda: "查看 / 导航")
    view.display = geometry, 20., 40., 4., 5.
    view.nav_run, view.nav_stop_pending, view.nav_stop_sent = None, False, False
    view.can_start_navigation = lambda: True
    view.online, view.check_connection, view.busy = True, False, False
    view.boot_id, view.pose_at = "boot", time.monotonic()
    view.pose = PoseSample(100, 0., 0., -.5, 0., 0., 0.)
    view.row = view.watched = {"id": "ab"*16, "artifact": "same", "native_ready": True, "experiment": False,
                               "metadata": {"map_id": "3", "native_files": {"metadata.json": "12"*32}}}
    view.draw = view.navigation_changed = view.update_navigation_controls = lambda: None
    view.nav_status = S(set=lambda message: None)
    commands = []
    view.remote = S(call=lambda action, **payload: commands.append((action, payload)))
    view.run_navigation = lambda action, session, **payload: view.remote.call(action, session=session, **payload)

    view.pick(S(x=40, y=115))
    assert not view.navigation_ready()
    view.release_heading(S(x=60, y=115))
    assert not commands and view.navigation_ready()
    view.start_navigation()
    action, payload = commands[0]
    assert action == "navigation-start" and payload["session"] == json.loads(marker.read_bytes())["session"]
    goal = payload["goal"]
    assert (goal["map_id"], goal["version"], goal["frame"], goal["boot_id"]) == ("3", "ab"*16, "map", "boot")
    assert (goal["goal"]["x_m"], goal["goal"]["y_m"]) == pytest.approx(geometry.world(5, 5))
    assert goal["goal"]["yaw_rad"] == pytest.approx(math.pi / 2)


def test_navigation_rpc_timeout_keeps_live_map_stream_on_active_ssh():
    from types import SimpleNamespace as S
    from t1_map_workbench import MapConnection, MapNavigationRequestError

    def timeout(*args, **kwargs):
        raise TimeoutError("navigation status reply missing")

    transport = S(is_active=lambda: True)
    remote = MapConnection()
    connection = S(brain=S(client=S(get_transport=lambda: transport), run=timeout))
    remote.connection = connection
    stream = object()
    remote.preview_channel = stream
    with pytest.raises(MapNavigationRequestError, match="navigation status reply missing"):
        remote.call("navigation-status", session="pending")
    assert remote.connection is connection and remote.preview_channel is stream


def test_navigation_stop_can_submit_while_start_and_pose_calls_are_pending():
    import queue
    from t1_map_workbench import MapWorkbench

    view = MapWorkbench.__new__(MapWorkbench)
    view.nav_jobs = queue.Queue()
    view.nav_run = "confirmed"
    view.nav_in_flight = {("navigation-start", view.nav_run)}
    view.nav_poll_due = view.nav_stop_due = 0.
    view.nav_stop_pending = view.online = view.busy = True
    calls = []
    view.run_navigation = lambda action, session: calls.append((action, session))
    view.poll_navigation()
    assert calls == [("navigation-stop", "confirmed")]
    assert view.busy and ("navigation-start", view.nav_run) in view.nav_in_flight


def test_navigation_stop_requested_offline_is_saved_for_reconnect(tmp_path, monkeypatch):
    from types import SimpleNamespace as S
    import t1_map_workbench as ui

    marker = tmp_path / "active-navigation.json"
    marker.write_text('{"session":"old-run"}', encoding="utf-8")
    monkeypatch.setattr(ui, "ACTIVE_NAVIGATION", marker)
    view = ui.MapWorkbench.__new__(ui.MapWorkbench)
    view.nav_run = "old-run"
    view.online = False
    view.nav_status = S(set=lambda _: None)
    view.update_navigation_controls = lambda: None
    view.stop_navigation()
    assert view.nav_stop_pending
    assert json.loads(marker.read_bytes()) == {"session": "old-run", "stop_requested": True}


@pytest.mark.parametrize(("state", "feedback", "expected"), [
    ("arrived", {}, "已到位 · 未收到停稳回执"),
    ("arrived", {"stop_confirmed": True, "controller_result": {"cancel_requested": True, "cancel_accepted": False}},
     "已到位并停稳 · 已请求取消，原厂拒绝取消"),
    ("cancelled", {}, "已取消 · 未收到停稳回执"),
    ("cancelled", {"stopped_ns": 1}, "已取消 · 停止已确认"),
    ("blocked", {}, "导航未完成 · 未收到停稳回执"),
    ("waypoint_not_reached", {"factory_state": "replaced"}, "原厂导航已被接管"),
])
def test_navigation_status_reports_actual_stop_evidence(tmp_path, monkeypatch, state, feedback, expected):
    from types import SimpleNamespace as S
    import t1_map_workbench as ui

    monkeypatch.setattr(ui, "ROOT", tmp_path)
    marker = tmp_path / "active-navigation.json"
    marker.write_text("{}", encoding="utf-8")
    monkeypatch.setattr(ui, "ACTIVE_NAVIGATION", marker)
    view = ui.MapWorkbench.__new__(ui.MapWorkbench)
    view.nav_run = "session"
    messages = []
    view.nav_status = S(set=messages.append)
    view.navigation_changed = lambda: None
    result = {"status": state, "feedback": feedback, "start_attempted": True}
    view.navigation_status(result)
    assert messages == [expected]
    assert json.loads((tmp_path / "runs/session/navigation-result.json").read_bytes()) == result


@pytest.mark.parametrize('result,expected', [
    ({'feedback': {'path_wait': '原厂局部跟踪中止，已停稳'}}, '原厂局部跟踪中止，已停稳'),
    ({'path_wait': '等待原厂代价图应用本次底图'}, '等待原厂代价图应用本次底图'),
])
def test_navigation_wait_displays_the_reported_reason(result, expected):
    from types import SimpleNamespace as S
    import t1_map_workbench as ui

    messages = []
    view = S(nav_stop_pending=False, nav_stop_sent=False, nav_status=S(set=messages.append))
    ui.MapWorkbench.navigation_status(view, {'status': 'running', 'phase': 'waiting_for_clear_path', **result})
    assert messages == [expected]


def test_navigation_page_can_reload_saved_map_when_localization_is_missing(tmp_path, monkeypatch):
    from types import SimpleNamespace as S
    import t1_map_workbench as ui

    monkeypatch.setattr(ui, "STORE", tmp_path / "maps.sqlite3")
    row = {"id": "version", "native_ready": True, "experiment": False,
           "metadata": {"map_id": "3", "native_files": {"metadata.json": "ab"*32}}}
    view = ui.MapWorkbench.__new__(ui.MapWorkbench)
    view.navigation_only = view.online = view.busy = view.background = True
    view.row = row
    view.build = view.nav_run = view.pending_action = view.pose = None
    view.can_start_navigation = lambda: True
    view.pause_layout = view.draw = lambda: None
    view.root = None
    view.db = S(verify_local_native=lambda metadata: None)
    requests = []
    view.run = lambda label, request, done: request()
    view.remote = S(call=lambda action, **payload: requests.append((action, payload)))
    monkeypatch.setattr(ui.messagebox, "askyesno", lambda *args, **kwargs: True)

    assert view.can_reload_navigation_map()
    view.load()
    assert requests == [("load", row["metadata"])]
    view.nav_run = "running"
    assert not view.can_reload_navigation_map()


def test_layout_rejects_old_pose_solution_after_relocalization(monkeypatch):
    import sys
    from types import SimpleNamespace as S
    from lumina import t1_map_board as board

    monkeypatch.setitem(sys.modules, "rclpy.time", S(Time=lambda **kwargs: kwargs))
    monkeypatch.setitem(sys.modules, "tf2_ros", S(TransformException=LookupError))
    stamp = 9_400_000_000
    rotation = S(x=0., y=0., z=0., w=1.)
    grid = {"stamp_ns": stamp, "width": 2, "height": 2, "resolution": .05,
            "position": [0., 0.], "orientation": [0., 0., 0., 1.], "cells": "AQIAAA=="}

    def lookup(target, source, stamp_query):
        assert stamp_query == {"nanoseconds": stamp}
        x = {("map", "odom"): 1., ("map", "base_link"): 1.2, ("odom", "base_link"): .2}[target, source]
        return S(transform=S(translation=S(x=x, y=0.), rotation=rotation))

    observer = S(tf=S(lookup_transform=lookup))
    tracked = {"x": 1.4, "y": 0., "yaw": 0., "odom_x": .4, "odom_y": 0., "odom_yaw": 0.}
    layout = board.semantic_layout_sample(observer, grid, 10_000_000_000, tracked)
    assert layout["geometry"]["x"] == 1. and layout["body_xy"] == (1.2, 0.)
    assert board.semantic_layout_sample(observer, grid, 10_000_000_000, {**tracked, "x": 3.}) is None


def test_workbench_live_layout_writes_and_reopens_before_localization(tmp_path):
    import base64
    from types import SimpleNamespace as S
    from lumina.t1_semantic_costmap import MOVABLE, STRUCTURE, semantic_cells
    from t1_map_workbench import MapWorkbench

    metadata, _, cells = artifact()
    cells[2, 1] = 100
    path = tmp_path / "maps.sqlite3"
    db = MapWorkspace(path)
    metadata, native = native_bundle(metadata)
    row = db.read(db.create("实验室", "11", "测试", metadata, render_grid(cells), native))
    with db.db(write=True) as connection:
        connection.execute("CREATE TABLE observed_layout (artifact TEXT PRIMARY KEY, cells TEXT NOT NULL)")
        connection.execute("INSERT INTO observed_layout VALUES (?,?)", (row["artifact"], '[[[5,0],0]]'))
    ui = MapWorkbench.__new__(MapWorkbench)
    ui.navigation_only = True
    ui.db, ui.row, ui.watched = db, row, row
    ui.layout_artifact = ui.layout_extension = ui.layout_image = None
    ui.keepout_footprint_m = .25
    ui.boot_id, ui.layout_reference, ui.layout_pose = "boot", None, None
    ui.layout_detail = ui.status = S(set=lambda text: None)
    ui.layout_button = S(configure=lambda **kwargs: None)
    ui.pose = ui.build = ui.live_obstacles = None
    ui.resuming_layout = ui.check_connection = False
    ui.gate = PoseGate()
    ui.last_blue_point = ui.last_pose_state = ui.last_diagnostic_ns = None
    ui.link_log = tmp_path / "link.jsonl"
    ui.draw = ui.draw_obstacles = lambda: None
    moved = cells.copy()
    geometry = Geometry.factory(metadata)
    labels = np.where(moved == -1, 255, np.where(moved == 100, 16, 26))
    labels[2, 1] = 29
    sources = np.where(moved == -1, 0, 3)

    def revisit(start, frames=3):
        factory = S(width=geometry.width, height=geometry.height, occupancy=moved.flatten(),
                    semantic_class=labels.flatten(), semantic_source=sources.flatten())
        payload = base64.b64encode(semantic_cells(factory)).decode()
        for index in range(frames):
            stamp = start + index*1_000_000_000
            now = stamp+400_000_000
            result = {"status": "tracking", "boot_id": "boot", "now_ns": now,
                      "pose": vars(PoseSample(now, .1, .1, 0., .1, .1, 0.)),
                      "layout": {"stamp_ns": stamp, "geometry": vars(geometry), "cells": payload}}
            ui.receive_pose(result)

    revisit(1_000_000_000)
    assert db.read_layout_state(row["artifact"]) == ({}, {})
    ui.toggle_layout()
    assert ui.layout_reference is not None
    revisit(4_000_000_000)
    assert db.read_layout_state(row["artifact"])[1][(1, 2)] == MOVABLE
    assert db.read_layout_state(row["artifact"])[1][(5, 0)] == STRUCTURE

    # The native occupancy refers to empty space even when the old semantic label remains.
    moved[2, 1], moved[0, 5], moved[4, 5] = 0, 0, -1
    sources[2, 1] = 2
    object_points = ((3, 2), (3, 1), (4, 1))
    for x, y in object_points:
        moved[y, x], labels[y, x] = 100, 24
    revisit(7_000_000_000)
    assert db.read_layout(row["artifact"]) == {(1, 2): 0, **{point: 100 for point in object_points}}
    assert archived_cells(ui.layout_image)[2, 3] == 100

    moved[2, 1] = -1  # An unobserved obstacle keeps its saved state.
    for x, y in object_points:
        moved[y, x], labels[y, x], sources[y, x] = -1, 255, 0
    revisit(10_000_000_000)
    assert archived_cells(ui.layout_image)[2, 3] == 100

    for x, y in object_points:
        moved[y, x] = 0
    ui.toggle_layout()
    revisit(13_000_000_000)
    assert archived_cells(ui.layout_image)[2, 3] == 100
    ui.toggle_layout()
    revisit(16_000_000_000, frames=2)
    assert archived_cells(ui.layout_image)[2, 3] == 100
    revisit(18_000_000_000, frames=1)
    assert archived_cells(ui.layout_image)[2, 3] == 0
    assert db.read_layout(row["artifact"]) == {(1, 2): 0}
    with db.db() as connection:
        assert connection.execute("SELECT cells FROM observed_layout").fetchone()[0] == '[[[5,0],0]]'

    reopened = MapWorkbench.__new__(MapWorkbench)
    reopened.db, reopened.row = MapWorkspace(path), row
    reopened.layout_artifact = None
    reopened.render_layout()
    expected = cells.copy()
    expected[2, 1] = 0
    np.testing.assert_array_equal(archived_cells(reopened.layout_image), expected)


@pytest.mark.parametrize("navigation_only", [False, True])
def test_workbench_following_pose_and_saving_beyond_original_bounds(tmp_path, monkeypatch, navigation_only):
    import base64
    from types import SimpleNamespace as S
    import t1_map_workbench as workbench

    metadata, png, _ = artifact()
    metadata, native = native_bundle(metadata)
    path = tmp_path / "maps.sqlite3"
    db = MapWorkspace(path)
    row = db.read(db.create("实验室", "11", "测试", metadata, png, native))
    ui = workbench.MapWorkbench.__new__(workbench.MapWorkbench)
    ui.navigation_only = navigation_only
    ui.db, ui.row, ui.watched = db, row, row
    ui.layout_artifact = ui.layout_extension = ui.map_render = ui.point = ui.build = None
    ui.live_obstacles = None
    ui.layout_detail = ui.status = S(set=lambda message: None)
    ui.layout_button = S(configure=lambda **kwargs: None)
    ui.landmark_index = []
    ui.boot_id, ui.layout_reference, ui.check_connection = "boot", None, False
    ui.resuming_layout = False
    ui.gate = PoseGate()
    ui.last_blue_point = ui.last_pose_state = ui.last_diagnostic_ns = None
    ui.link_log = tmp_path / "link.jsonl"
    ui.online, ui.nav_run = True, None
    ui.can_start_navigation = lambda: True
    ui.keepout_footprint_m = .25
    arrows = []
    ui.draw_arrow = lambda x, y, *args: arrows.append((x, y))
    ui.canvas = S(delete=lambda item: None, create_image=lambda *args, **kw: None,
                  winfo_width=lambda: 400, winfo_height=lambda: 250)
    monkeypatch.setattr(workbench.ImageTk, "PhotoImage", lambda raster: raster)
    ui.render_layout()

    def frame(stamp, x, *, odom_offset=0., **layout):
        ui.receive_pose({"status": "tracking", "boot_id": "boot", "now_ns": stamp,
                         "pose": vars(PoseSample(stamp, x, .12, 0., x-odom_offset, .12, 0.)), **layout})

    frame(1_000_000_000, .20)
    frame(1_500_000_000, .25)
    frame(2_000_000_000, .315)
    assert arrows and 0 <= arrows[-1][0] <= 400
    assert ui.display[0].contains(.315, .12)
    assert not ui.layout_geometry.contains(.315, .12)

    def scan(start, x, geometry, cells, *, odom_offset=0.):
        payload = base64.b64encode(cells.tobytes()).decode()
        for stamp in (start, start+1_000_000_000, start+2_000_000_000):
            frame(stamp, x, odom_offset=odom_offset, layout={"stamp_ns": stamp,
                  "geometry": vars(geometry), "cells": payload, "body_xy": (x, .12)})

    # Connect a rolling window to known space, expanding on both sides.
    first = np.ones((3, 13), dtype=np.uint8)
    first[0, 0] = 0
    first[0, 10:12] = 2
    first[1, 11] = 2
    scan(2_500_000_000, .38, Geometry(13, 3, .05, -.10, .05, 0.), first)
    assert not db.read_layout(row["artifact"])
    ui.toggle_layout()
    assert json.loads(db.read(row["id"])["evidence"])["verified_by"] == "operator"
    if navigation_only:
        selected = ui.teaching_identity(row["id"])
        assert selected["version"] == row["id"] and selected["boot_id"] == "boot"
        ui.can_start_navigation = lambda: False  # Recording disables navigation and map loading.
    scan(5_000_000_000, .38, Geometry(13, 3, .05, -.10, .05, 0.), first)
    assert ui.layout_geometry.x == pytest.approx(-.10)
    assert ui.layout_geometry.width == 13
    # Reproduce the 0.54 m cumulative map/odom disagreement observed after
    # leaving the old map. Each step remains continuous in the tracking stream.
    frame(7_500_000_000, .42, odom_offset=.18)
    frame(8_000_000_000, .48, odom_offset=.36)
    frame(8_500_000_000, .55, odom_offset=.54)
    assert ui.layout_reference is not None
    # The current window now only overlaps previously saved expansion.
    next_window = np.ones((3, 8), dtype=np.uint8)
    next_window[:, -1] = 2
    scan(9_000_000_000, .62, Geometry(8, 3, .05, .30, .05, 0.), next_window, odom_offset=.54)
    assert ui.pose and ui.layout_geometry.contains(ui.pose.x, ui.pose.y)
    saved = db.read_layout(row["artifact"])
    assert saved[(13, 2)] == 100 and saved[(9, 2)] == 100
    assert saved[(11, 2)] == 0

    refresh = ui.map_refresh
    ui.receive_pose({"status": "waiting", "boot_id": "boot", "detail": "原厂地图到机身的 TF 已过期"})
    assert ui.pose is None and ui.map_refresh is refresh and refresh.observations == 0
    scan(11_500_000_000, .72, Geometry(8, 3, .05, .40, .05, 0.), np.ones((3, 8), dtype=np.uint8),
         odom_offset=.54)
    assert ui.pose and ui.map_refresh is refresh and refresh.observations == 1
    ui.toggle_layout()
    assert (15, 2) not in db.read_layout(row["artifact"])
    reopened = workbench.MapWorkbench.__new__(workbench.MapWorkbench)
    reopened.db, reopened.row, reopened.layout_artifact = MapWorkspace(path), row, None
    reopened.render_layout()
    cells = archived_cells(reopened.layout_image)
    assert reopened.layout_geometry == ui.layout_geometry
    assert reopened.layout_geometry.world(2, 0) == pytest.approx((0., 0.))
    assert cells[2, 15] == 100 and cells[1, 0] == -1
    assert reopened.db.read(row["id"])["png"] == png

    # The body stays still when the map pose jumps. Distinguish that
    # incoming discontinuity from a previous canvas refit during expansion.
    frame(14_000_000_000, 1.22, odom_offset=1.04)
    assert ui.pose is None
    events = [json.loads(line) for line in ui.link_log.with_name("blue-point.jsonl").read_text(
        encoding="utf-8").splitlines()]
    assert any(item["kind"] == "display_changed"
               and item["before"]["display_geometry"] != item["after"]["display_geometry"]
               and item["before"]["canvas_xy"] != item["after"]["canvas_xy"]
               and item["before"]["pose"]["x"] == item["after"]["pose"]["x"]
               and item["before"]["pose"]["odom_x"] == item["after"]["pose"]["odom_x"] for item in events)
    fault = next(item for item in events if item["kind"] == "incoming_jump")
    assert fault["before"]["odom_x"] == pytest.approx(fault["after"]["odom_x"])
    assert fault["after"]["x"] - fault["before"]["x"] == pytest.approx(.50)


def test_live_extension_does_not_connect_new_floor_through_a_factory_wall():
    geometry = Geometry(7, 5, .05, 0., 0., 0.)
    base = np.zeros((5, 7), dtype=np.int8)
    base[:, 3] = 100
    base[:, 4:] = -1
    ext = GridExtension(geometry, base, interval_ns=0, update_layout=True)
    scan = np.zeros_like(base)
    kinds = np.ones_like(base)
    for stamp in (1, 2, 3):
        assert ext.observe(geometry, scan, kinds, stamp_ns=stamp, pose_stamp_ns=stamp,
                           trusted=True, extend_from=(.275, .125)) == "overlap_rejected"
    assert not ext.confirmed



def test_pose_stream_returns_on_change_without_sending_duplicate_samples(monkeypatch):
    from types import SimpleNamespace as S
    from lumina import t1_map_board as board

    clock = [0.]
    report = {"status": "tracking", "pose": {"stamp_ns": 1}}
    pending = {"status": "tracking", "pose": {"stamp_ns": 2}}
    monkeypatch.setattr(board, "time", S(monotonic=lambda: clock[0]))

    def spin(node, *, timeout_sec):
        clock[0] += timeout_sec
        if pending:
            report.update(pending)
            pending.clear()

    backend = S(node=None, ros=S(spin_once=spin))
    observer = S(backend=backend, sample=lambda: {**report, "now_ns": int(clock[0]*1e9)})
    first, previous = board.next_saved_pose(observer, None)
    assert first["pose"]["stamp_ns"] == 1 and clock[0] == 0
    second, previous = board.next_saved_pose(observer, previous)
    assert second["pose"]["stamp_ns"] == 2 and clock[0] == pytest.approx(.03)

    duplicate, current = board.next_saved_pose(observer, previous)
    assert duplicate == {"status": "unchanged"} and current == previous
    assert clock[0] == pytest.approx(.28)

    report["status"] = "lost"
    lost, _ = board.next_saved_pose(observer, previous)
    assert lost["status"] == "lost" and clock[0] == pytest.approx(.28)


def test_navigation_page_adds_selected_pose_and_deletes_landmark(tmp_path, monkeypatch):
    import tkinter as tk
    from tkinter import ttk
    import t1_map_workbench as ui

    monkeypatch.setattr(ui, "ACTIVE_NAVIGATION", tmp_path / "active-navigation.json")
    monkeypatch.setattr(tk.Toplevel, "grab_set", lambda self: None)
    store = MapWorkspace(tmp_path / "maps.sqlite3")
    metadata, png, _ = artifact()
    original = store.create("实验室", "一层", "测试", metadata, png)
    root = create_root()
    root.withdraw()

    def widgets(parent, kind):
        for child in parent.winfo_children():
            if isinstance(child, kind):
                yield child
            yield from widgets(child, kind)

    try:
        page = ttk.Frame(root)
        view = ui.MapWorkbench(page, store, can_start_navigation=lambda: True,
                               navigation_changed=lambda: None)
        buttons = {b.cget("text"): b for b in widgets(page, ttk.Button)}
        assert view.landmarks.bind("<Double-Button-1>")
        buttons["添加地标"].invoke()
        assert view.nav_status.get() == "先在地图上选好位置和停靠朝向"
        buttons["删除地标"].invoke()
        assert view.nav_status.get() == "请先在列表中选择地标"
        pose = (.12, .08, 1.2)
        view.nav_goal = pose
        view.busy = view.background = True  # Pose polling is read-only.
        buttons["添加地标"].invoke()
        dialog = next(widgets(page, tk.Toplevel))
        assert str(dialog.transient()) == str(root)
        next(widgets(dialog, ttk.Entry)).insert(0, "门口")
        image = tmp_path / "landmark.png"
        Image.new("RGB", (5, 3), "green").save(image)
        monkeypatch.setattr(ui.filedialog, "askopenfilenames", lambda **_: (str(image),))
        next(b for b in widgets(dialog, ttk.Button) if b.cget("text") == "上传照片").invoke()
        assert next(widgets(dialog, tk.Listbox)).get(0) == "照片 1"
        next(b for b in widgets(dialog, ttk.Button) if b.cget("text") == "保存地标").invoke()

        reopened = MapWorkspace(tmp_path / "maps.sqlite3")
        saved = reopened.read(view.row["id"])
        item = saved["visual"]["landmarks"][0]
        assert item["name"] == "门口"
        assert item["photos"] == [digest(image.read_bytes())]
        assert reopened.photo(item["photos"][0]) == image.read_bytes()
        saved_pose = item["pose"]
        assert tuple(saved_pose[k] for k in ("x_m", "y_m", "yaw_rad")) == pytest.approx(pose)
        assert store.read(original)["visual"]["landmarks"] == []

        view.landmarks.selection_set(0)
        monkeypatch.setattr(ui.messagebox, "askyesno", lambda *_, **__: False)
        buttons["删除地标"].invoke()
        assert view.row["id"] == saved["id"]
        monkeypatch.setattr(ui.messagebox, "askyesno", lambda *_, **__: True)
        buttons["删除地标"].invoke()
        assert store.read(view.row["id"])["visual"]["landmarks"] == []
        assert store.read(saved["id"])["visual"]["landmarks"][0]["name"] == "门口"
        assert reopened.photo(item["photos"][0]) == image.read_bytes()
    finally:
        root.destroy()
