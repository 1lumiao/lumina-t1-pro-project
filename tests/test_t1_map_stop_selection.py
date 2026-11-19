import math
import sys
from types import SimpleNamespace as S

import numpy as np
import pytest

from lumina import t1_map_navigation as navigation
from lumina.t1_map_stop_selection import same_open_area, stop_candidates, stop_cost
from lumina.t1_map_workspace import Geometry


def options(rasters, anchor):
    return stop_candidates(*rasters, anchor, footprint_m=.25, search_m=.60, heading_tolerance_rad=.25)


def test_selects_stand_and_recomputes_heading_with_rotated_local_obstacles():
    geometry = Geometry(80, 80, .05, -2., -2., 0.)
    local_geometry = Geometry(40, 40, .05, 1., -1., math.pi/2)
    empty = (geometry, np.zeros((80, 80), np.int8))
    local = (local_geometry, np.zeros((40, 40), np.int8))
    anchor = {'x_m': .12, 'y_m': .11, 'yaw_rad': .65}
    assert options((empty, empty, local), anchor)[0]['offset_m'] == 0
    x, y = map(math.floor, local_geometry.pixel(anchor['x_m'], anchor['y_m']))
    local[1][y-2:y+3, x-2:x+3] = 100
    choice = options((empty, empty, local), anchor)[0]
    point = (choice['x_m'], choice['y_m'])
    assert 0 < choice['offset_m'] <= .6 and choice['yaw_rad'] != anchor['yaw_rad']
    assert abs(math.remainder(choice['yaw_rad']-anchor['yaw_rad'], math.tau)) <= .25
    assert stop_cost(empty, empty, local, point, .25) == 0
    assert stop_cost(empty, empty, local, (anchor['x_m'], anchor['y_m']), .25) is None


def test_nearby_candidates_cannot_jump_wall_and_far_stops_use_global_coverage():
    geometry = Geometry(80, 80, .05, -2., -2., 0.)
    cells = np.zeros((80, 80), np.int8)
    cells[:, 40] = 100
    same_map = (geometry, cells)
    distant_local = (Geometry(20, 20, .05, -4., -4., 0.), np.zeros((20, 20), np.int8))
    anchor = {'x_m': -.08, 'y_m': .12, 'yaw_rad': 0.}
    assert not same_open_area(same_map, (-.08, .12), (.30, .12))
    candidates = options((same_map, same_map, distant_local), anchor)
    assert candidates and all(row['x_m'] < -.25 for row in candidates)
    occupied = (geometry, np.full_like(cells, 100))
    assert not options((same_map, occupied, distant_local), anchor)


def test_real_selector_retries_only_definite_factory_path_rejections(monkeypatch):
    geometry = Geometry(40, 40, .10, -2., -2., 0.)
    empty = (geometry, np.zeros((40, 40), np.int8))
    nav = navigation.MapNavigation.__new__(navigation.MapNavigation)
    nav.read_stop_costmaps = lambda: ([empty]*3, {'local': 42, 'global': 42})
    anchor = {'id': 'S1W1', 'x_m': .15, 'y_m': .15, 'yaw_rad': .3}
    tried = []

    def planner(goal, *, exact_stop):
        assert exact_stop
        tried.append(goal)
        if len(tried) == 1:
            raise navigation.FactoryPathUnavailable('原厂无路径')

    nav.verify_factory_path = planner
    report = {}
    selected = nav.select_learned_stop(anchor, report)
    assert selected == tried[-1] and len(tried) == 2
    assert selected['anchor_id'] == anchor['id'] and selected['id'] != tried[0]['id']
    assert report['planner_rejections'][0]['offset_m'] == 0
    assert report['selected']['offset_m'] > 0

    def planner_timeout(*args, **kwargs):
        raise RuntimeError('原厂规划超时')

    nav.verify_factory_path = planner_timeout
    with pytest.raises(RuntimeError, match='原厂规划超时'):
        nav.select_learned_stop(anchor, {})

    full = (geometry, np.full((40, 40), 100, np.int8))
    nav.read_stop_costmaps = lambda: ([empty, empty, full], {'local': 43, 'global': 43})
    with pytest.raises(navigation.LearnedStopOccupied):
        nav.require_clear_learned_stop(selected)
    report = {}
    with pytest.raises(RuntimeError, match='没有经当前障碍和原厂路径确认的可用站位'):
        nav.select_learned_stop(anchor, report)
    assert report['eligible'] == 0 and not report['planner_rejections']


def test_semantic_stop_plans_once_and_never_substitutes_a_required_passage():
    geometry = Geometry(40, 40, .10, -2., -2., 0.)
    empty = (geometry, np.zeros((40, 40), np.int8))
    local = (geometry, empty[1].copy())
    nav = navigation.MapNavigation.__new__(navigation.MapNavigation)
    nav.read_stop_costmaps = lambda: ([empty, empty, local], {'local': 42, 'global': 42})
    checked = []
    nav.verify_factory_path = lambda goal, *, exact_stop: checked.append(goal)
    anchor = {'id': 'S1W1', 'x_m': .15, 'y_m': .15, 'yaw_rad': .3}
    report = {}
    assert nav.select_learned_stop(anchor, report, preflight_nominal=False) == anchor
    assert report['planner'] == 'factory_navigation_task' and not checked

    x, y = map(math.floor, geometry.pixel(anchor['x_m'], anchor['y_m']))
    local[1][y, x] = 100
    required = {**anchor, 'required_passage': True}
    with pytest.raises(navigation.LearnedStopOccupied, match='必经点'):
        nav.select_learned_stop(required, {}, preflight_nominal=False)
    assert not checked
    substitute = nav.select_learned_stop(anchor, {}, preflight_nominal=False)
    assert checked == [substitute] and substitute['anchor_id'] == anchor['id']


def test_reads_current_factory_costmap_service_and_decodes_raw_obstacles(monkeypatch):
    monkeypatch.setitem(sys.modules, 'nav2_msgs.srv', S(GetCostmap=S(Request=S)))
    nav = navigation.MapNavigation.__new__(navigation.MapNavigation)
    origin = S(position=S(x=0., y=0.), orientation=S(x=0., y=0., z=0., w=1.))
    header = S(frame_id='map', stamp=S(sec=2, nanosec=0))
    original = S(header=header, info=S(width=4, height=1, resolution=.1, origin=origin), data=[0]*4)
    raw = S(header=header, metadata=S(size_x=4, size_y=1, resolution=.1, origin=origin), data=[3, 253, 254, 255])
    now = S(nanoseconds=2_100_000_000)
    nav.expected = {'width': 4, 'height': 1, 'resolution': .1, 'origin': [0., 0., 0.]}
    nav.robot = S(latest={navigation.GLOBAL_MAP: (original, 0.)}, node=S(get_clock=lambda: S(now=lambda: now)))
    services = []

    def read(kind, service, request):
        services.append(service)
        return S(map=raw)

    nav.costmap_request = read
    grids, stamps = nav.read_stop_costmaps()
    assert services == ['/global_costmap/get_costmap', '/local_costmap/get_costmap']
    assert stamps == {'global': 2_000_000_000, 'local': 2_000_000_000}
    assert grids[1][1].tolist() == [[1, 99, 100, -1]]
    now.nanoseconds = 3_000_000_001
    with pytest.raises(RuntimeError, match='快照过期'):
        nav.read_stop_costmaps()
