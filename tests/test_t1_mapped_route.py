import math
from copy import deepcopy
import pytest
from lumina.t1_mapped_route import (rigid_alignment, transform_pose, build_map_route,
                                   compile_recorded_map_route, simplify_route, MapRouteProgress)
from lumina.teaching_session import write_json


def example():
    positions=[(0,0,0),(1,0,0),(2,0,0),(2,0,-math.pi/4),(2,0,-math.pi/2),(2,-1,-math.pi/2)]
    samples=[{'source_ns':(i+1)*10**9,'frame':'odom','child_frame':'base_link','xyz':[x,y,0],
              'quaternion_xyzw':[0,0,math.sin(yaw/2),math.cos(yaw/2)]} for i,(x,y,yaw) in enumerate(positions)]
    session={'recording_start_ns':10**9,'frames':[{'id':'F01','offset_ms':0},{'id':'F02','offset_ms':5000}]}
    task={'steps':[{'kind':'navigation','evidence':['F01','F02'],'route':[{'evidence':['F01','F02']}]}]}
    mapping={'status':'saved','map':{'map_id':'new-map','revision':'a'*64},
             'alignment':{'map_id':'new-map','source':'factory_localization_and_same_stamp_odometry',
                          'map_from_odom':{'x_m':10.,'y_m':20.,'yaw_rad':math.pi/2}}}
    return session,task,samples,mapping


def test_right_turn_preserved_in_saved_map_coordinates():
    route=build_map_route(*example())
    goals=route['stages'][0]['goals']
    assert any(g['x_m']==pytest.approx(10) and g['y_m']==pytest.approx(22) and g['yaw_rad']==pytest.approx(0) for g in goals)
    assert goals[-1]['x_m']==pytest.approx(11) and goals[-1]['y_m']==pytest.approx(22)
    assert goals[-1]['yaw_rad']==pytest.approx(0)
    assert len(goals)<len(example()[2])+1


def test_alignment_uses_same_stamp_factory_pose_pair_and_wraps_heading():
    odom=[4.,2.,math.radians(179)]
    mapped=[-3.,5.,math.radians(-179)]
    alignment=rigid_alignment(mapped,odom)
    assert alignment['yaw_rad']==pytest.approx(math.radians(2))
    assert transform_pose(odom,alignment)==pytest.approx(mapped)


@pytest.mark.parametrize('kind',['wrong_map','unproven_alignment','wrong_frame','nan_pose','reverse_steps'])
def test_unusable_mapping_evidence_is_not_made_into_navigation(kind):
    session,task,samples,mapping=example()
    if kind=='wrong_map':mapping['alignment']['map_id']='old'
    elif kind=='unproven_alignment':mapping['alignment']['source']='model_estimate'
    elif kind=='wrong_frame':samples[0]['frame']='camera'
    elif kind=='nan_pose':samples[1]['xyz'][0]=float('nan')
    else:task['steps'].append({'kind':'navigation','evidence':['F01'],'route':[]})
    with pytest.raises(ValueError):build_map_route(session,task,samples,mapping)


def test_loop_geometry_is_not_collapsed_to_same_start_and_end():
    samples=[{'pose':[x,y,0]} for x,y in [(0,0),(2,0),(2,2),(0,2),(0,0)]]
    assert simplify_route(samples)==list(range(5))


def test_new_teaching_keeps_required_passage_and_uses_stage_exit_not_late_context(tmp_path):
    session, _, samples, mapping = example()
    session['teaching_map'] = mapping
    session['frames'].extend([{'id': 'F03', 'offset_ms': 1000}, {'id': 'F04', 'offset_ms': 3000}])
    task = {'steps': [
        {'kind': 'navigation', 'target': '必经门洞', 'required_passage': True,
         'evidence': ['F01', 'F03'], 'stage': {'exit_evidence': ['F03']}},
        {'kind': 'navigation', 'target': '桌边', 'evidence': ['F03', 'F04', 'F02'],
         'stage': {'exit_evidence': ['F04']}},
        {'kind': 'operation', 'target': '物品', 'evidence': ['F04']},
        {'kind': 'navigation', 'target': '门口', 'evidence': ['F04', 'F02'],
         'stage': {'exit_evidence': ['F02']}},
    ]}
    write_json(tmp_path / 'demonstration-odom.json', samples)
    route = compile_recorded_map_route(tmp_path, session, task)
    assert route['schema_version'] == 2
    assert [stage['step'] for stage in route['stages']] == [1, 2, 4]
    passage, table, door = [stage['goals'][0] for stage in route['stages']]
    assert [len(stage['goals']) for stage in route['stages']] == [1, 1, 1]
    assert [goal['reference_frame'] for goal in (passage, table, door)] == ['F03', 'F04', 'F02']
    assert passage['required_passage'] is True and 'required_passage' not in table
    assert table['yaw_rad'] == pytest.approx(math.pi / 4)


def test_tracked_teaching_keeps_only_task_goals_and_uses_learned_station_policy(tmp_path):
    session = {'recording_start_ns': 10**9, 'frames': [
        {'id': f'F{i}', 'offset_ms': i * 700} for i in range(5)],
        'teaching_map': {'source': 'selected_site_map', 'map': {'map_id': 'site', 'version': 'v1'}}}
    write_json(tmp_path / 'demonstration-map-poses.json', [
        {'source_ns': 10**9 + i * 700_000_000, 'segment': int(i > 1),
         'pose': {'x': x, 'y': y, 'yaw': 0.}}
        for i, (x, y) in enumerate([(0., 0.), (1., 0.), (1., 1.), (2., 1.), (2., 2.)])])
    adaptive = {'mode': 'adaptive', 'max_shift_m': .20, 'reason': '交接人可在近处移动'}
    fixed = {'mode': 'fixed', 'basis': 'task_alignment', 'reason': '对准固定工装'}
    task = {'steps': [
        {'kind': 'navigation', 'target': '递交区', 'evidence': ['F0', 'F1', 'F2'],
         'map_waypoint_evidence': ['F1'], 'station_policy': adaptive},
        {'kind': 'interaction', 'handoff_kind': 'pickup', 'evidence': ['F2']},
        {'kind': 'navigation', 'target': '工装', 'evidence': ['F3', 'F4'], 'station_policy': fixed},
        {'kind': 'operation', 'evidence': ['F4'], 'action_block': {'trigger': 'verified_map_stop'}},
    ]}
    route = compile_recorded_map_route(tmp_path, session, task)
    pickup, fixture = route['stages']
    assert route['path_policy'] == 'live_footprint_path'
    assert len(pickup['goals']) == len(fixture['goals']) == 1
    assert pickup['goals'][0]['reference_frame'] == 'F2'
    assert pickup['goals'][0]['station_policy'] == adaptive and not pickup['goals'][0].get('exact_station')
    assert fixture['goals'][0]['station_policy'] == fixed and fixture['goals'][0]['exact_station']


def test_failed_wrong_and_old_receipts_never_skip_turn_or_complete():
    progress=MapRouteProgress(build_map_route(*example()))
    first=progress.next(1)
    good={'verified':True,'map_id':'new-map','waypoint_id':first['id'],'observe_after_ns':100,'action_id':'A1',
          'stop_confirmed':True,'position_error_m':.1,'heading_error_rad':.05}
    assert not progress.accept(1,first,{**good,'verified':False})
    assert not progress.accept(1,first,{**good,'map_id':'old'})
    assert not progress.accept(1,first,{**good,'waypoint_id':'wrong'})
    assert progress.accept(1,first,good)
    assert not progress.accept(1,first,good)
    assert not progress.complete(1)
    while progress.next(1):
        goal=progress.next(1)
        goal_map = {key: goal[key] for key in ('x_m', 'y_m', 'yaw_rad')}
        assert progress.accept(1,goal,{**good,'waypoint_id':goal['id'],'goal_map':goal_map})
    assert progress.complete(1)
    definition={'route':[{},{}]}
    arrival = progress.assess(1, definition, 100)
    assert arrival['exit_confirmed'] and arrival['stop_pose_map'] == goal_map
    assert '位置误差 0.10 m，朝向误差 0.05 rad' in arrival['reason']


def test_two_distinct_stops_cannot_share_the_same_arrival_pose():
    first = {'id': 'via', 'role': 'passage', 'x_m': 0., 'y_m': 0., 'yaw_rad': 0.}
    second = {**first, 'id': 'station', 'role': 'destination', 'x_m': .06}
    progress = MapRouteProgress({'schema_version': 2, 'map': {'map_id': '3'},
                                 'stages': [{'step': 1, 'goals': [first, second]}]})
    pose = lambda goal: {k: goal[k] for k in ('x_m', 'y_m', 'yaw_rad')}
    receipt = {'verified': True, 'stop_confirmed': True, 'factory_state': 'arrived', 'map_id': '3',
               'waypoint_id': 'via', 'goal_map': pose(first), 'arrival_pose_map': pose(first), 'arrival_stamp_ns': 10}
    assert progress.accept(1, first, receipt)
    next_receipt = {**receipt, 'waypoint_id': 'station', 'goal_map': pose(second), 'arrival_stamp_ns': 20}
    assert not progress.accept(1, second, next_receipt)
    assert progress.next(1) == second
    assert not progress.accept(1, second, {**next_receipt, 'arrival_pose_map': pose(second), 'arrival_stamp_ns': 10})
    assert progress.accept(1, second, {**next_receipt, 'arrival_pose_map': pose(second)})
