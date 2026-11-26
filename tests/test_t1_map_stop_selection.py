import math
import sys
from types import SimpleNamespace as S

import numpy as np
import pytest

from lumina import t1_map_navigation as navigation
from lumina.t1_map_stop_selection import (
    cell_cost, path_footprint_collision, plan_clearance_route, plan_footprint_route, same_open_area, stop_candidates, stop_cost,
)
from lumina.t1_map_workspace import Geometry


def options(rasters, anchor):
    return stop_candidates(*rasters, anchor, footprint_m=.25, search_m=.60, heading_tolerance_rad=.25)


def test_footprint_route_can_choose_open_space_over_a_short_clear_pass_by_an_obstacle():
    geometry = Geometry(56, 32, .1, 0., 0., 0.)
    costs = np.zeros((32, 56), np.uint8)
    costs[9:15, 10:45] = 240
    costs[8, 10:45] = 254
    raster = geometry, costs
    start, goal = (.55, 1.19), (5.05, 1.19)
    assert path_footprint_collision(raster, [start, goal], .25) is None

    route = plan_footprint_route(raster, start, goal, .25)

    assert route[0] == start and route[-1] == goal
    assert path_footprint_collision(raster, route, .25) is None
    assert all(cell_cost(raster, point) < 240 for point in route if 2. <= point[0] <= 3.5)


def test_search_uses_wider_opening_and_still_routes_when_only_narrow_opening_exists():
    geometry = Geometry(46, 41, .1, -2., -1., 0.)
    costs = np.zeros((41, 46), np.uint8)
    costs[:, 22:24] = 254
    costs[9:15, 22:24] = 0
    costs[24:37, 22:24] = 0
    raster = geometry, costs
    local = geometry, np.zeros_like(costs)
    start, goal = (-1.35, .19), (1.95, .19)
    factory = [start, goal]
    route, clearance = plan_clearance_route(raster, start, goal, .25, local=local,
                                            factory_path=factory, cancelled=lambda: False)
    assert route[0] == start and route[-1] == goal and clearance == .5
    assert path_footprint_collision(raster, route, .5) is None

    local[1][24:37, 22:24] = 254
    route, clearance = plan_clearance_route(raster, start, goal, .25, local=local,
                                            factory_path=factory, cancelled=lambda: False)
    assert route == [] and clearance == .25  # The native narrow route is still usable.
    fallback, clearance = plan_clearance_route(raster, start, goal, .25, local=local, cancelled=lambda: False)
    assert fallback[0] == start and fallback[-1] == goal and clearance == .25
    assert path_footprint_collision(raster, fallback, .25) is None
    assert path_footprint_collision(local, fallback, .25, require_coverage=False) is None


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


def test_clearance_reuses_a_safe_route_candidate_and_rejects_it_when_locally_blocked():
    geometry = Geometry(56, 42, .1, 0., 0., 0.)
    raw = np.zeros((42, 56), np.uint8)
    raw[16:27, 23:27] = 254
    local = np.zeros_like(raw)
    start, goal = (.75, 2.1), (4.75, 2.1)
    previous = [start, (1.5, 3.5), (3.8, 3.5), goal]
    options = dict(local=(geometry, local), reference_path=previous, cancelled=lambda: False)
    route, width = plan_clearance_route((geometry, raw), start, goal, .25, **options)
    assert width == .5 and (1.5, 3.5) in route and (3.8, 3.5) in route
    local[28:, 23:27] = 254
    route, width = plan_clearance_route((geometry, raw), start, goal, .25, **options)
    assert width == .5 and min(y for _, y in route) < 1.6
    assert path_footprint_collision((geometry, local), route, .25) is None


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


def test_saved_neighborhood_finds_a_nearby_stop_when_factory_anchor_cell_is_occupied():
    geometry = Geometry(80, 80, .05, -2., -2., 0.)
    saved = np.zeros((80, 80), np.int8)
    saved[:, 40] = 100
    anchor = {'x_m': -.08, 'y_m': .12, 'yaw_rad': 0.}
    point = anchor['x_m'], anchor['y_m']
    x, y = map(math.floor, geometry.pixel(*point))
    current = saved.copy()
    current[y, x] = 100
    base = (geometry, current)
    global_costs = (geometry, current.copy())
    local = (geometry, np.zeros_like(saved))
    assert not options((base, global_costs, local), anchor)

    candidates = stop_candidates(base, global_costs, local, anchor, footprint_m=.25,
                                 search_m=.60, heading_tolerance_rad=.25, taught_area=(geometry, saved))

    assert candidates and all(row['x_m'] < -.25 for row in candidates)
    candidate = candidates[0]
    assert .25 < candidate['offset_m'] <= .60
    assert stop_cost(base, global_costs, local, (candidate['x_m'], candidate['y_m']), .25) == 0


def test_mapped_stop_passes_nearby_candidate_to_factory_and_keeps_required_goal(monkeypatch):
    geometry = Geometry(40, 40, .10, -2., -2., 0.)
    saved = (geometry, np.zeros((40, 40), np.int8))
    live = (geometry, saved[1].copy())
    anchor = {'id': 'S1W1', 'x_m': .15, 'y_m': .15, 'yaw_rad': .3}
    x, y = map(math.floor, geometry.pixel(anchor['x_m'], anchor['y_m']))
    live[1][y, x] = 100
    nav = navigation.MapNavigation.__new__(navigation.MapNavigation)
    nav.read_stop_costmaps = lambda: ([live, live, saved], {'local': 42, 'global': 42})
    tried = []
    nav.verify_factory_path = lambda goal, *, exact_stop: tried.append(goal)

    goal = nav.select_learned_stop(anchor, {}, preflight_nominal=False, taught_area=saved)

    assert tried == [goal] and goal['anchor_id'] == anchor['id']
    assert (goal['x_m'], goal['y_m']) != (anchor['x_m'], anchor['y_m'])
    with pytest.raises(navigation.LearnedStopOccupied, match='必经点'):
        nav.select_learned_stop({**anchor, 'required_passage': True}, {}, preflight_nominal=False, taught_area=saved)


def test_dialogue_picks_a_valid_nearby_stop_before_the_factory_plans():
    geometry = Geometry(40, 40, .10, -2., -2., 0.)
    free = (geometry, np.zeros((40, 40), np.int8))
    live = (geometry, free[1].copy())
    anchor = {'id': 'S1W1', 'x_m': .15, 'y_m': .15, 'yaw_rad': .3}
    x, y = map(math.floor, geometry.pixel(anchor['x_m'], anchor['y_m']))
    nav = navigation.MapNavigation.__new__(navigation.MapNavigation)
    nav.read_stop_costmaps = lambda: ([live, live, free], {'local': 42, 'global': 42})
    picks, planned = [], []

    def choose(candidates):
        assert not planned
        assert all(stop_cost(live, live, free, (row['x_m'], row['y_m']), .25) is not None for row in candidates)
        picks.append(candidates[1])
        return {'candidate_id': candidates[1]['candidate_id'], 'reason': 'Keep the side facing the handoff'}

    nav.verify_factory_path = lambda goal, *, exact_stop: planned.append(goal)
    assert nav.select_learned_stop(anchor, {}, preflight_nominal=False, taught_area=free, choose_stop=choose) == anchor
    assert not picks and not planned
    live[1][y, x] = 100

    report = {}
    selected = nav.select_learned_stop(anchor, report, preflight_nominal=False, taught_area=free, choose_stop=choose)

    assert planned == [selected] and len(picks) == 1
    assert report['codex_choice']['candidate_id'] == picks[0]['candidate_id']
    assert all(selected[key] == picks[0][key] for key in ('x_m', 'y_m', 'yaw_rad'))
    again = nav.select_learned_stop(anchor, report, preflight_nominal=False, taught_area=free, choose_stop=choose)
    assert len(picks) == 1 and all(again[key] == selected[key] for key in ('x_m', 'y_m', 'yaw_rad'))


@pytest.mark.parametrize('error', [navigation.FactoryPathUnavailable, navigation.FactoryPathClearanceUnavailable])
def test_factory_rejection_distinguishes_no_path_from_insufficient_clearance(error):
    geometry = Geometry(40, 40, .10, -2., -2., 0.)
    free = (geometry, np.zeros((40, 40), np.int8))
    local = (geometry, free[1].copy())
    anchor = {'id': 'W1', 'x_m': .15, 'y_m': .15, 'yaw_rad': .3}
    x, y = map(math.floor, geometry.pixel(anchor['x_m'], anchor['y_m']))
    local[1][y, x] = 100
    nav = navigation.MapNavigation.__new__(navigation.MapNavigation)
    nav.read_stop_costmaps = lambda: ([free, free, local], {'local': 42, 'global': 42})
    picks, planned = [], []

    def choose(options):
        picks.append(options[1])
        return {'candidate_id': options[1]['candidate_id'], 'reason': 'Nearby space on same side'}

    def planner(goal, *, exact_stop):
        planned.append(goal)
        if len(planned) == 1:
            raise error('原厂路径未通过')

    nav.verify_factory_path = planner
    result = nav.select_learned_stop(anchor, {}, preflight_nominal=False, choose_stop=choose)

    assert len(picks) == 1
    assert all(planned[0][key] == picks[0][key] for key in ('x_m', 'y_m', 'yaw_rad'))
    assert len(planned) == 2
    assert result == planned[1]


def test_ordinary_passage_tries_reachable_candidate_when_widest_stop_has_no_path():
    geometry = Geometry(40, 40, .10, -2., -2., 0.)
    empty = (geometry, np.zeros((40, 40), np.int8))
    nav = navigation.MapNavigation.__new__(navigation.MapNavigation)
    nav.read_stop_costmaps = lambda: ([empty] * 3, {'global': 42, 'local': 42})
    anchor = {'id': 'P2', 'role': 'passage', 'x_m': .15, 'y_m': .15, 'yaw_rad': .3}
    tried = []

    def plan(goal, *, exact_stop):
        assert not exact_stop
        tried.append(goal)
        if len(tried) == 1:
            raise navigation.FactoryPathUnavailable('原厂从本段起点到首选站位无路径')

    nav.verify_factory_path = plan
    report = {}
    goal = nav.select_learned_stop(anchor, report, preflight_nominal=False)
    assert len(tried) == 2 and goal == tried[1]
    assert goal['id'] != anchor['id'] and goal['anchor_id'] == anchor['id']
    assert report['passage_clearance_m'] >= .25


def test_bound_flexible_destination_checks_local_alternatives_after_no_nominal_path():
    geometry = Geometry(40, 40, .10, -2., -2., 0.)
    empty = (geometry, np.zeros((40, 40), np.int8))
    snapshots = {'global': (empty, 42), 'local': (empty, 42)}
    nav = navigation.MapNavigation.__new__(navigation.MapNavigation)
    nav.identity = {'native_files': {}}
    nav.read_stop_costmaps = lambda *, include_snapshots: ([empty] * 3, snapshots)
    nav.wait_localized_pose = lambda: {'x': -.5, 'y': .15}
    nav.robot = S(cancelled=lambda: False)
    anchor = {'id': 'P2', 'role': 'destination', 'x_m': .15, 'y_m': .15, 'yaw_rad': .3}
    tried = []

    def plan(goal, *, exact_stop, snapshots):
        tried.append((goal['x_m'], goal['y_m']))
        if len(tried) == 1:
            raise navigation.FactoryPathUnavailable('原厂从本段起点到首选站位无路径')
        return [(-.5, .15), tried[-1]]

    nav.verify_factory_path = plan
    goal = nav.select_learned_stop(anchor, {}, preflight_nominal=False)
    assert len(tried) == 2 and tried[0] == (anchor['x_m'], anchor['y_m'])
    assert goal['factory_preflight_path'][-1] == tried[-1]
    assert goal['anchor_id'] == anchor['id']
    precise = {**anchor, 'exact_station': True}
    assert nav.select_learned_stop(precise, {}, preflight_nominal=False) is precise
    assert len(tried) == 2


def test_checked_route_takes_first_station_with_a_safe_footprint_path():
    geometry = Geometry(40, 40, .10, -2., -2., 0.)
    empty = (geometry, np.zeros((40, 40), np.int8))
    snapshots = {'global': (empty, 42), 'local': (empty, 42)}
    nav = navigation.MapNavigation.__new__(navigation.MapNavigation)
    nav.identity = {'native_files': {}}
    nav.read_stop_costmaps = lambda *, include_snapshots: ([empty] * 3, snapshots)
    nav.wait_localized_pose = lambda: {'x': -.5, 'y': .15}
    nav.robot = S(cancelled=lambda: False)
    anchor = {'id': 'P2', 'role': 'destination', 'x_m': .15, 'y_m': .15, 'yaw_rad': .3}
    tried = []

    def reject_factory(goal, *, exact_stop, snapshots):
        tried.append(goal)
        raise navigation.FactoryPathClearanceUnavailable('原厂首线机身净空不足')

    nav.verify_factory_path = reject_factory
    report = {}
    selected = nav.select_learned_stop(anchor, report, preflight_nominal=False, accept_footprint_path=True)
    assert report['eligible'] > 1 and len(tried) == 1
    checked = selected.pop('footprint_preflight_path')
    assert selected == {**tried[0], 'anchor_id': anchor['id'], 'footprint_replan': True}
    assert checked[0] == (-.5, .15) and checked[-1] == (.15, .15)
    assert report['selected']['offset_m'] == 0.0


def test_learned_station_nearby_search_respects_the_learned_shift_limit():
    geometry = Geometry(40, 40, .10, -2., -2., 0.)
    empty = (geometry, np.zeros((40, 40), np.int8))
    local = (geometry, empty[1].copy())
    nav = navigation.MapNavigation.__new__(navigation.MapNavigation)
    nav.read_stop_costmaps = lambda: ([empty, empty, local], {'local': 42, 'global': 42})
    nav.verify_factory_path = lambda goal, *, exact_stop: None
    policy = {'mode': 'adaptive', 'max_shift_m': .15, 'reason': '在同一递交范围内'}
    anchor = {'id': 'pickup', 'role': 'destination', 'x_m': .15, 'y_m': .15, 'yaw_rad': .3,
              'station_policy': policy}
    x, y = map(math.floor, geometry.pixel(.39, .15))
    local[1][y, x] = 100
    report = {}
    chosen = nav.select_learned_stop(anchor, report, preflight_nominal=False)
    assert chosen['anchor_id'] == 'pickup'
    assert 0 < report['selected']['offset_m'] <= policy['max_shift_m']
    assert report['search_radius_m'] == policy['max_shift_m']
    zone_only = {k: v for k, v in policy.items() if k != 'max_shift_m'}
    assert nav.select_learned_stop({**anchor, 'station_policy': zone_only}, {},
                                   preflight_nominal=False)['anchor_id'] == 'pickup'
    with pytest.raises(navigation.MapCostmapUnavailable, match='没有经当前障碍'):
        nav.select_learned_stop({**anchor, 'station_policy': {**policy, 'max_shift_m': .01}}, {},
                                preflight_nominal=False)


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
    with pytest.raises(navigation.LearnedStopOccupied, match='必经点'):
        nav.select_learned_stop(required, {}, preflight_nominal=True)
    assert not checked
    substitute = nav.select_learned_stop(anchor, {}, preflight_nominal=False)
    assert checked == [substitute] and substitute['anchor_id'] == anchor['id']


def test_clear_stop_keeps_original_position_when_factory_route_lacks_footprint_clearance():
    geometry = Geometry(40, 40, .10, -2., -2., 0.)
    empty = (geometry, np.zeros((40, 40), np.int8))
    nav = navigation.MapNavigation.__new__(navigation.MapNavigation)
    nav.read_stop_costmaps = lambda: ([empty]*3, {'local': 42, 'global': 42})
    tried = []

    def reject_path(goal, *, exact_stop):
        tried.append(goal)
        raise navigation.FactoryPathClearanceUnavailable('足迹重叠')

    nav.verify_factory_path = reject_path
    anchor = {'id': 'W1', 'x_m': .15, 'y_m': .15, 'yaw_rad': .3, 'required_passage': True}
    report = {}
    goal = nav.select_learned_stop(anchor, report)
    assert len(tried) == 1 and goal == {**tried[0], 'footprint_replan': True}
    assert all(goal[key] == anchor[key] for key in ('x_m', 'y_m', 'yaw_rad', 'required_passage'))
    assert report['selected']['offset_m'] == 0.


def test_reads_current_factory_costmap_service_and_decodes_raw_obstacles(monkeypatch):
    monkeypatch.setitem(sys.modules, 'nav2_msgs.srv', S(GetCostmap=S(Request=S)))
    nav = navigation.MapNavigation.__new__(navigation.MapNavigation)
    origin = S(position=S(x=0., y=0.), orientation=S(x=0., y=0., z=0., w=1.))
    header = S(frame_id='map', stamp=S(sec=2, nanosec=0))
    original = S(header=header, info=S(width=4, height=1, resolution=.1, origin=origin), data=[100, 0, 100, -1])
    raw = S(header=header, metadata=S(size_x=4, size_y=1, resolution=.1, origin=origin), data=[3, 253, 254, 255])
    now = S(nanoseconds=2_100_000_000)
    nav.expected = {'width': 4, 'height': 1, 'resolution': .1, 'origin': [0., 0., 0.]}
    nav.identity = {'map_id': '3'}
    nav.robot = S(latest={navigation.GLOBAL_MAP: (original, 0.)}, node=S(get_clock=lambda: S(now=lambda: now)))
    services = []

    def read(kind, service, request):
        services.append(service)
        return S(map=raw)

    nav.costmap_request = read
    grids, stamps = nav.read_stop_costmaps()
    assert services == ['/global_costmap/get_costmap', '/local_costmap/get_costmap']
    assert stamps == {'global': 2_000_000_000, 'local': 2_000_000_000}
    assert grids[0][1].tolist() == [[0, 0, 100, -1]]
    assert grids[1][1].tolist() == [[1, 99, 100, -1]]
    now.nanoseconds = 3_000_000_001
    with pytest.raises(RuntimeError, match='快照过期'):
        nav.read_stop_costmaps()
