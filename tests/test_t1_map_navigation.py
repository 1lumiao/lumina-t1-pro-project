"""Factory map navigation request/feedback and localization contracts, offline."""
import math
from types import SimpleNamespace as S
import pytest
from lumina import t1_map_navigation as module


def stamped_pose(x=0.,y=0.,yaw=0.):
    return S(header=S(frame_id='map',stamp=S(sec=1,nanosec=0)),
             pose=S(position=S(x=x,y=y),orientation=S(x=0.,y=0.,z=math.sin(yaw/2),w=math.cos(yaw/2))))


@pytest.fixture
def controller(monkeypatch):
    clock=[0.]
    monkeypatch.setattr(module.time,'monotonic',lambda:clock[0])
    nav=module.MapNavigation.__new__(module.MapNavigation)
    nav.map_id='owned-map'
    nav.identity={'map_id': nav.map_id}
    nav.current_map=lambda:'owned-map'
    nav.localized_pose=lambda:None
    requests=[]
    stopped=[]
    cancellation=[False]
    native=S(state_type=S(NAVI_STATE_IDLE=0,NAVI_STATE_NAVIGATING=2,NAVI_STATE_ARRIVED=4,
                         NAVI_STATE_FAILED=5,NAVI_STATE_CANCELED=6), latest=None)
    def request(command):
        requests.append(command)
        if command.action==0:
            native.latest=(S(goal=command.goal,state=2,description='active'),clock[0])
        else:
            native.latest=(S(goal=native.latest[0].goal,state=6,description='cancelled'),clock[0])
        return True,'accepted'
    def spin(duration):
        clock[0]+=duration
        if native.latest:
            state=native.latest[0]
            native.latest=(S(goal=state.goal,state=4 if state.state==2 else state.state,description='terminal'),clock[0])
    robot=S(motion_frames=0,cancelled=lambda:cancellation[0],spin=spin,
            node=S(get_clock=lambda:S(now=lambda:S(to_msg=lambda:S(sec=1,nanosec=0)))),
            wait_until_still=lambda **kw:(stopped.append(kw),2_000_000_000))
    native.request=request
    native.task_type=S(Request=lambda:S(ACTION_START=0,ACTION_CANCEL=3))
    native.pose_type=stamped_pose
    native.record_actual_pose=lambda feedback,origin:feedback.update(position_error_m=0.,heading_error_rad=0.)
    nav.native,nav.robot=native,robot
    return nav,requests,stopped,cancellation


def test_global_service_receives_saved_xy_and_right_turn(controller):
    nav,requests,stopped,_=controller
    goal={'id':'S1W2','x_m':3.,'y_m':-4.,'yaw_rad':-math.pi/2}
    result=nav.navigate(goal,object())
    assert len(requests)==1 and requests[0].action==0
    assert requests[0].goal.header.frame_id=='map'
    assert requests[0].goal.pose.position.x==3. and requests[0].goal.pose.position.y==-4.
    assert module.yaw_of(requests[0].goal.pose.orientation)==pytest.approx(-math.pi/2)
    assert result['verified'] and result['map_id']=='owned-map' and result['waypoint_id']=='S1W2'
    assert nav.robot.motion_frames==1 and stopped


def test_wrong_loaded_map_cannot_receive_saved_goal(controller):
    nav,requests,_,_=controller
    nav.current_map=lambda:'another-map'
    with pytest.raises(RuntimeError,match='地图已改变'):
        nav.navigate({'id':'S1W1','x_m':0.,'y_m':0.,'yaw_rad':0.},object())
    assert not requests and nav.robot.motion_frames==0


def test_cancel_before_dispatch_sends_nothing(controller):
    nav,requests,_,cancel=controller;cancel[0]=True
    with pytest.raises(InterruptedError):nav.navigate({},object())
    assert not requests


@pytest.mark.parametrize("recovers", [True, False])
def test_site_dispatch_spins_for_fresh_pose_after_current_map_reply(controller, recovers):
    nav, requests, _, _ = controller
    goal = {'id':'site', 'x_m':1., 'y_m':2., 'yaw_rad':.4}
    spins = []
    original_spin = nav.robot.spin

    def spin(duration):
        spins.append(duration)
        original_spin(duration)

    def pose():
        if not recovers or not spins:
            raise RuntimeError('TF 已过期')
        return {'stamp_ns': 2_000_000_000, 'x': 1., 'y': 2., 'yaw': .4}

    nav.robot.spin = spin
    nav.localized_pose = pose
    if recovers:
        assert nav.navigate(goal)['verified']
        assert [request.action for request in requests] == [0]
    else:
        with pytest.raises(RuntimeError, match='TF 已过期'):
            nav.navigate(goal)
        assert not requests and nav.robot.motion_frames == 0
    assert spins


@pytest.mark.parametrize('fresh_stamp', [None, 101])
def test_map_observation_requires_pose_after_receipt(controller, fresh_stamp):
    nav, _, _, _ = controller
    stamps = iter((99, 100))
    nav.localized_pose = lambda: {'stamp_ns': next(stamps, fresh_stamp or 100)}

    if fresh_stamp is None:
        with pytest.raises(RuntimeError, match='回执之后的新鲜同图位姿'):
            nav.wait_localized_pose(after_ns=100, timeout=.3)
    else:
        assert nav.wait_localized_pose(after_ns=100)['stamp_ns'] == 101


def test_cancel_owned_waits_for_terminal_and_still(controller):
    nav,requests,stopped,cancel=controller
    goal={'id':'S1W1','x_m':1.,'y_m':2.,'yaw_rad':-.8}
    nav.native.latest=(S(goal=stamped_pose(1.,2.,-.8),state=2),0.)
    cancel[0]=True
    nav.cancel_owned(goal)
    assert [r.action for r in requests]==[3]
    assert stopped==[{'factory_terminal':True,'confirm_cancel':True}]


def test_cancel_does_not_cancel_someone_elses_goal(controller):
    nav,requests,stopped,_=controller
    nav.native.latest=(S(goal=stamped_pose(9.,9.,0.),state=2,description='foreign'),0.)
    with pytest.raises(RuntimeError,match='归属'):
        nav.cancel_owned({'id':'ours','x_m':1.,'y_m':2.,'yaw_rad':0.})
    assert not requests and not stopped


def test_factory_arrived_without_heading_is_not_verified(controller):
    nav,_,_,_=controller
    nav.native.record_actual_pose=lambda feedback,origin:feedback.update(position_error_m=0.,heading_error_rad=1.)
    result=nav.navigate({'id':'turn','x_m':1.,'y_m':2.,'yaw_rad':-1.},object())
    assert result['factory_state']=='arrived' and not result['verified']


def test_map_geometry_includes_origin_and_orientation():
    expected={'width':10,'height':20,'resolution':.05,'origin':[1.,2.,.3]}
    grid=S(header=S(frame_id='map'),info=S(width=10,height=20,resolution=.05,
        origin=stamped_pose(1.,2.,.3).pose))
    assert module.geometry_matches(grid,expected)
    grid.info.origin.position.x=5.
    assert not module.geometry_matches(grid,expected)


def test_site_goal_requires_free_cell_in_rotated_factory_grid():
    expected = {'width': 3, 'height': 1, 'resolution': .1, 'origin': [2., 3., math.pi/2]}
    grid = S(header=S(frame_id='map'), data=[0, 100, -1], info=S(width=3, height=1, resolution=.1,
             origin=stamped_pose(2., 3., math.pi/2).pose))
    def goal(y):
        return {'x_m': 1.95, 'y_m': y}
    module.require_free_goal(grid, expected, goal(3.05))
    for y in (3.15, 3.25):
        with pytest.raises(ValueError, match='已知空地'):
            module.require_free_goal(grid, expected, goal(y))
    with pytest.raises(ValueError, match='范围'):
        module.require_free_goal(grid, expected, goal(3.35))


def test_site_arrival_requires_post_stop_map_pose_and_checks_yaw(controller):
    nav, _, stopped, _ = controller
    goal = {'id':'site-turn', 'x_m':1., 'y_m':2., 'yaw_rad':-math.pi/2}
    samples = iter((1, 2, 3, 2_000_000_000))
    nav.localized_pose = lambda: {'stamp_ns': next(samples), 'x': 1.03, 'y': 1.96, 'yaw': -1.6}
    events = []
    result = nav.navigate(goal, on_feedback=events.append)
    assert stopped == [{'factory_terminal': False, 'confirm_cancel': True}]
    assert result['verified'] and result['arrival_stamp_ns'] == result['stopped_ns']
    assert result['position_error_m'] == pytest.approx(.05)
    assert result['heading_error_rad'] == pytest.approx(-1.6 + math.pi/2)
    assert events[0]['navigation_receipt'] == 'accepted'


def test_site_preflight_calls_factory_planner_without_starting_motion(controller, monkeypatch):
    import sys
    from lumina import t1_visual_runtime as runtime

    nav, requests, _, _ = controller
    nav.expected = {'width': 3, 'height': 1, 'resolution': 1., 'origin': [0., 0., 0.]}
    nav.robot.latest = {module.GLOBAL_MAP: (S(header=S(frame_id='map'), data=[0, 0, 0],
        info=S(width=3, height=1, resolution=1., origin=stamped_pose().pose)), 0.)}
    nav.native.goal_status = S(STATUS_SUCCEEDED=4)
    sent, destroyed = [], []
    end = stamped_pose(1.1, .5)
    reply = S(status=4, result=S(path=S(header=S(frame_id='map'), poses=[end])))
    def send(request):
        sent.append(request)
        return S(done=lambda: True, result=lambda: S(accepted=True,
                 get_result_async=lambda: S(done=lambda: True, result=lambda: reply)))
    planner = S(wait_for_server=lambda **kw: True, send_goal_async=send, destroy=lambda: destroyed.append(True))
    monkeypatch.setitem(sys.modules, 'rclpy.action', S(ActionClient=lambda *args: planner))
    monkeypatch.setitem(sys.modules, 'nav2_msgs.action', S(ComputePathToPose=S(Goal=S)))
    monkeypatch.setattr(runtime, 'wait_for_future', lambda *args: None)
    goal = {'id':'site', 'x_m':1.1, 'y_m':.5, 'yaw_rad':.8}
    nav.verify_factory_path(goal)
    assert sent[0].goal.pose.position.x == 1.1 and not sent[0].use_start
    end.pose.position.x = 2.
    with pytest.raises(RuntimeError, match='容差'):
        nav.verify_factory_path(goal)
    assert destroyed == [True, True] and not requests and nav.robot.motion_frames == 0


@pytest.mark.parametrize("navigation_state,moving,reject_local", [(8, False, False), (0, False, True),
                                                                    (2, False, False), (0, True, False)])
def test_configured_radius_updates_both_costmaps_and_restores_partial_changes(
        monkeypatch, navigation_state, moving, reject_local):
    import sys
    import time

    monkeypatch.setitem(sys.modules, "rcl_interfaces.msg", S(Parameter=S, ParameterValue=S,
                        ParameterType=S(PARAMETER_DOUBLE=3, PARAMETER_STRING=4)))
    get = S(Request=S)
    set_atomic = S(Request=S)
    monkeypatch.setitem(sys.modules, "rcl_interfaces.srv", S(GetParameters=get, SetParametersAtomically=set_atomic))
    nav = module.MapNavigation.__new__(module.MapNavigation)
    nav.robot = S(fresh=lambda topic, age: S(is_moving=moving, is_fallen=False),
                  cancelled=lambda: False, spin=lambda *_: None)
    nav.native = S(state_type=S(NAVI_STATE_IDLE=0, NAVI_STATE_ARRIVED=4, NAVI_STATE_FAILED=5,
                                NAVI_STATE_CANCELED=6, NAVI_STATE_LOW_POWER=7, NAVI_STATE_INIT_FAIL=8),
                   latest=(S(state=navigation_state), time.monotonic()))
    nav.verify_radius_footprints = lambda radius: dict(verified_radius=radius)
    global_node, local_node = module.COSTMAP_NODES
    inflation = "inflation_layer.inflation_radius"
    original = {global_node: {"robot_radius": .2, "footprint_padding": .01, inflation: .35},
                local_node: {"robot_radius": .2, "footprint_padding": .01, inflation: .25}}
    values = {node: initial.copy() for node, initial in original.items()}
    writes = []

    def request(kind, service, request):
        node = service.rsplit("/", 1)[0]
        if kind is get:
            return S(values=[S(type=4, string_value="[]") if key == "footprint"
                             else S(type=3, double_value=values[node][key]) for key in request.names])
        update = {param.name: param.value.double_value for param in request.parameters}
        writes.append((node, update))
        if reject_local and node == local_node and update["robot_radius"] == .25:
            return S(result=S(successful=False, reason="rejected"))
        values[node].update(update)
        return S(result=S(successful=True))

    nav.costmap_request = request
    if navigation_state == 2 or moving:
        with pytest.raises(RuntimeError, match="停稳"):
            nav.configure_radius()
        assert not writes and values == original
    elif reject_local:
        with pytest.raises(RuntimeError, match="rejected"):
            nav.configure_radius()
        assert values == original
    else:
        result = nav.configure_radius()
        assert result["after"][global_node] == {**original[global_node], "robot_radius": .25, "footprint_padding": 0.}
        assert result["after"][local_node] == {**original[local_node], "robot_radius": .25, "footprint_padding": 0.}
        assert result["published_footprints"]["verified_radius"] == .25
        assert len(writes) == 2 and not nav.configure_radius()["changed"]
        assert len(writes) == 2


@pytest.mark.parametrize("scenario", ["arrived", "moving", "jump"])
def test_board_site_navigation_checks_body_state_before_factory_executor(tmp_path, monkeypatch, scenario):
    import json
    import sys
    from contextlib import nullcontext
    from lumina import t1_map_board as board
    from lumina.t1_visual_runtime import STATE

    run = tmp_path / 'runs/site'
    run.mkdir(parents=True)
    pose = dict(stamp_ns=1, x=.1, y=.1, yaw=0., odom_x=0., odom_y=0., odom_yaw=0.)
    target = dict(x_m=1.2, y_m=.5, yaw_rad=-1.)
    payload = dict(frame='map', version='ab'*16, map_id='3', boot_id='boot',
                   native_files={}, reference_pose=pose, goal=target)
    calls = []
    monkeypatch.setitem(sys.modules, 'fcntl', S(LOCK_EX=1, LOCK_NB=2, flock=lambda *args: None))
    monkeypatch.setattr(board, 'FactoryMapBackend', lambda **kw: nullcontext(
                        S(boot_id=lambda: 'boot', observe=lambda: {})))
    monkeypatch.setattr(board, 'verify_identity', lambda *args: None)

    robot = S(spin=lambda duration: None, motion_frames=0, latest={
        module.GLOBAL_MAP: (S(header=S(frame_id='map'), data=[0, 0],
                            info=S(width=2, height=1, resolution=1., origin=stamped_pose().pose)), 0.)})
    def fresh(topic, limit):
        calls.append(topic)
        return S(is_fallen=False, is_moving=scenario == "moving")
    robot.fresh = fresh

    def navigate(goal, *, validate_pose, before_dispatch, on_feedback):
        assert goal == {'id': run.name, **target}
        validate_pose(pose)
        before_dispatch()
        calls.append('navigate')
        robot.motion_frames += 1
        if scenario == "jump":
            with pytest.raises(module.LocalizationUnavailable) as failure:
                validate_pose({**pose, "x": 1., "stamp_ns": 2})
            on_feedback({"localization_fault": str(failure.value), "stop_confirmed": True, "stopped_ns": 3})
            raise failure.value
        feedback = {'factory_state': 'arrived', 'verified': True}
        on_feedback(feedback)
        return feedback

    mapped = S(robot=robot, native=S(wait_idle=lambda **kw: None), map_id='3',
               current_map=lambda: '3', wait_localized_pose=lambda: pose, navigate=navigate,
               localization_snapshot=lambda pose=None: {'pose': pose},
               verify_factory_path=lambda goal: calls.append('plan'),
               configure_radius=lambda: {'radius_m': .25},
               expected={'width': 2, 'height': 1, 'resolution': 1., 'origin': [0., 0., 0.]})
    monkeypatch.setattr(board, 'localization', lambda *args, **kw: mapped)
    result = board.run_site_navigation(tmp_path, run, payload, {})
    if scenario == "moving":
        assert calls == ['plan', STATE]
        assert result['status'] == 'blocked' and not result['start_attempted']
        assert result['phase'] == 'checking_body_state'
    elif scenario == "jump":
        fault = result["localization_fault"]
        assert result["status"] == "blocked" and result["feedback"]["stop_confirmed"]
        assert fault["before"]["pose"] == pose
        assert fault["trigger"]["pose"]["stamp_ns"] == 2
        assert fault["trigger"]["map_to_odom"]["x_m"] == 1.
        assert "after_stop" in fault
    else:
        assert calls == ['plan', STATE, 'navigate']
        assert result['status'] == 'arrived' and result['start_attempted']
        assert result['phase'] == 'settling'
    assert json.loads((run / 'navigation-request.json').read_bytes())['goal'] == target


def test_site_cancel_reports_owned_cancel_receipt_and_stationary_confirmation(controller):
    nav, requests, stopped, cancellation = controller
    goal = {'id':'site-turn', 'x_m':1., 'y_m':2., 'yaw_rad':-math.pi/2}
    result = nav.navigate(goal, on_feedback=lambda _: cancellation.__setitem__(0, True))
    assert [request.action for request in requests] == [0, 3]
    assert result['factory_state'] == 'cancelled' and result['stop_confirmed']
    assert result['cancel_receipt'] == 'accepted'
    assert stopped == [{'factory_terminal': True, 'confirm_cancel': True}]


def test_prepare_loads_selected_map_then_localizes_and_reuses_it(controller,monkeypatch):
    nav,_,_,_=controller
    expected={'map_id':'owned-map','map_path':'/factory/owned-map','width':10,'height':20,
              'resolution':.05,'origin':[0.,0.,0.]}
    monkeypatch.setattr(module,'resolve_factory_map',lambda map_id:expected)
    nav.native.wait_idle=lambda:None
    nav.robot.latest={}
    active=['old-map']
    nav.current_map=lambda:active[0]
    calls=[]
    def request(kind,service,configure=None):
        value=S(LOAD_ALL=0)
        if configure:
            configure(value)
        calls.append((kind,service,value))
        if kind=='LoadNaviMap':
            nav.robot.latest[module.GLOBAL_MAP]=(S(header=S(frame_id='map'),info=S(
                width=10,height=20,resolution=.05,origin=stamped_pose().pose)),0.)
        elif kind == 'MMStopLocalization':
            nav.robot.latest[module.SLAM]=(S(state_msg='kDefault'),0.)
        else:
            active[0]=value.map_id
            nav.robot.latest[module.SLAM]=(S(state_msg='kLoc:kTracking'),0.)
        return S(rlt_code=1,msg='ok')
    nav.request=request
    assert nav.prepare()['status']=='localized'
    assert [(c[0],c[1]) for c in calls]==[('LoadNaviMap','/navi/loadmap'),
        ('MMStartLocalization','/aimdk_5Fmsgs/srv/MMStartLocalization')]
    assert calls[0][2].map_path=='/factory/owned-map'
    assert calls[1][2].map_id=='owned-map'
    nav.prepare()
    assert len(calls)==2

    nav.robot.latest[module.SLAM]=(S(state_msg='kLoc:kInitializing'),0.)
    nav.load_selected(verify_previous=True, restart_untracked=True)
    assert [call[0] for call in calls[2:]] == ['MMStopLocalization', 'MMStartLocalization']
    nav.load_selected(verify_previous=True, restart_untracked=True)
    assert len(calls)==4


def test_site_task_preparation_checks_bound_revision_and_radius(controller, monkeypatch):
    from lumina import t1_map_workspace as workspace

    nav, requests, _, _ = controller
    nav.identity = {'map_id': 'owned-map', 'version': 'a'*32, 'native_files': {'grid': 'a'}}
    expected = {'map_path': '/factory/owned-map', 'width': 10, 'height': 20, 'resolution': .05,
                'origin': [0., 0., 0.]}
    monkeypatch.setattr(module, 'resolve_factory_map', lambda _: expected)
    files = {'grid': 'b'}
    monkeypatch.setattr(workspace, 'native_inventory', lambda _: (files, {}))
    actions = []
    nav.native.wait_idle = lambda **options: actions.append(options)
    nav.load_selected = lambda **options: actions.append(options)
    nav.configure_radius = lambda: {'after': .25}
    nav.robot.latest = {module.GLOBAL_MAP: (S(header=S(frame_id='map'), info=S(
        width=10, height=20, resolution=.05, origin=stamped_pose().pose)), 0.)}
    with pytest.raises(ValueError, match='哈希不同'):
        nav.prepare()
    assert not actions and not requests
    files['grid'] = 'a'
    result = nav.prepare()
    assert result['version'] == 'a'*32 and result['costmap_radius']['after'] == .25
    assert actions == [{'require_odom': True}, {'verify_previous': True, 'restart_untracked': True}]
    assert not requests


@pytest.mark.parametrize("boot", [True, False])
def test_site_map_retries_explicit_boot_rejection_only_after_fresh_slam(boot, monkeypatch):
    from lumina import t1_map_board as board

    clock = [0.]
    monkeypatch.setattr(board.time, 'monotonic', lambda: clock[0])
    identity = {'map_id': '3'}
    calls = []
    robot = S(latest={module.SLAM: (S(state_msg='kDefault'), 0.)})

    def spin(duration):
        clock[0] += duration
        if clock[0] >= 2.:
            robot.latest[module.SLAM] = S(state_msg='kDefault'), clock[0]

    def load(**options):
        calls.append(options)
        if len(calls) == 1:
            raise module.FactoryMapRequestRejected('MMStartLocalization', 'StartLocalization service failed')
        assert robot.latest[module.SLAM][1] > .4

    robot.spin = spin
    mapped = S(robot=robot, native=S(wait_idle=lambda **kwargs: None), load_selected=load)
    monkeypatch.setattr(board, 'localization', lambda *args: mapped)
    monkeypatch.setattr(board, 'verify_identity', lambda *args: None)
    backend = S(boot_id=lambda: 'boot')
    if boot:
        assert board.localize(backend, identity, {}, boot=True)['status'] == 'localizing'
        assert len(calls) == 2
    else:
        with pytest.raises(module.FactoryMapRequestRejected):
            board.localize(backend, identity, {})
        assert len(calls) == 1
    assert all(call == {'verify_previous': True, 'restart_untracked': True} for call in calls)


def test_localization_fault_reports_before_and_after_factory_cancellation(controller):
    nav, requests, stopped, _ = controller
    goal = {"id": "site-turn", "x_m": 1., "y_m": 2., "yaw_rad": -math.pi/2}
    events = []

    def localize():
        if requests:
            raise module.LocalizationUnavailable("TF unavailable")
        return {"stamp_ns": 1}

    nav.localized_pose = localize
    original_spin = nav.robot.spin

    def spin_while_active(duration):
        if len(requests) != 1:
            original_spin(duration)

    nav.robot.spin = spin_while_active
    with pytest.raises(module.LocalizationUnavailable, match="TF unavailable"):
        nav.navigate(goal, on_feedback=lambda value: events.append(value.copy()))
    assert [request.action for request in requests] == [0, 3]
    assert events[-2]["localization_fault"] == "TF unavailable"
    assert not events[-2].get("stop_confirmed")
    assert events[-1]["stop_confirmed"] and events[-1]["stopped_ns"] == 2_000_000_000
    assert len(stopped) == 1
