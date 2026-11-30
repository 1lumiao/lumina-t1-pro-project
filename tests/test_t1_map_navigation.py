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
    nav.expected=None
    nav.current_map=lambda:'owned-map'
    nav.localized_pose=lambda **_:{'stamp_ns': 1_000_000_000}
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


def test_global_start_reply_loss_is_recovered_from_the_same_goal_without_cancelling(controller):
    nav, requests, stopped, _ = controller
    goal = {'id':'same-start', 'x_m':1., 'y_m':2., 'yaw_rad':0.}
    request = nav.native.request

    def send(command):
        reply = request(command)
        if command.action == command.ACTION_START:
            raise OSError('start acknowledgement lost')
        return reply

    nav.native.request = send
    result = nav.navigate(goal, object())
    assert result['verified'] and len(stopped) == 1
    assert len(requests) == nav.robot.motion_frames == 1
    assert result['start_response_error'] == 'start acknowledgement lost'
    assert result['navigation_receipt'] == 'recovered_from_owned_factory_state'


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


def test_ordered_point_recovers_from_settled_native_abort_even_if_path_is_clear(controller, monkeypatch):
    nav, _, _, _ = controller
    nav.identity['native_files'] = {}
    goal = {'id': 'S4V1', 'x_m': 1., 'y_m': 2., 'yaw_rad': 0., 'role': 'passage', 'required_passage': True}
    calls = []
    monkeypatch.setattr(nav, 'verify_factory_path', lambda *_args, **_opts: [(0., 0.), (1., 2.)])

    def native(actual, _origin, **_options):
        calls.append(('native', actual))
        return {'factory_state': 'failed', 'stop_confirmed': True, 'stopped_ns': 100}

    def recovered(actual, _origin, **_options):
        calls.append(('recover', actual))
        return {'factory_state': 'arrived', 'stop_confirmed': True, 'verified': True}

    monkeypatch.setattr(nav, 'navigate_factory', native)
    monkeypatch.setattr(nav, 'navigate_with_footprint', recovered)
    assert nav.navigate(goal, learned_stop=True)['verified']
    assert calls == [('native', goal), ('recover', goal)]


def test_factory_navigation_tf_limits_only_dynamic_subscription_backlog(monkeypatch):
    import sys
    from lumina import t1_native_navigation as native

    best_effort = object()
    node = S(destroy_node=lambda: None)
    buffer = object()
    listeners = []
    executor = S(add_node=lambda _: None, spin=lambda: None, shutdown=lambda: None)
    monkeypatch.setitem(sys.modules, 'rclpy', S(create_node=lambda *_, **__: node))
    monkeypatch.setitem(sys.modules, 'rclpy.executors', S(SingleThreadedExecutor=lambda **_: executor))
    monkeypatch.setitem(sys.modules, 'rclpy.qos', S(QoSProfile=S, ReliabilityPolicy=S(BEST_EFFORT=best_effort)))
    monkeypatch.setitem(sys.modules, 'tf2_ros', S(Buffer=lambda: buffer,
                        TransformListener=lambda *_args, **qos: listeners.append(qos)))

    with native.factory_navigation_tf(S(context=None)) as actual:
        assert actual is buffer

    assert list(listeners[0]) == ['qos']
    assert listeners[0]['qos'].depth == 12
    assert listeners[0]['qos'].reliability is best_effort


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


def test_owned_global_cancel_recovers_lost_reply_from_real_terminal(controller):
    nav, requests, stopped, _ = controller
    goal = {'id':'cancel-reply-lost', 'x_m':1., 'y_m':2., 'yaw_rad':0.}
    nav.native.latest = (S(goal=stamped_pose(1., 2.), state=2, description='active'), 0.)
    request = nav.native.request

    def send(command):
        request(command)
        raise OSError('cancel acknowledgement lost')

    nav.native.request = send
    result = nav.cancel_owned(goal)
    assert result['stop_confirmed'] and result['cancel_response_error'] == 'cancel acknowledgement lost'
    assert len(requests) == len(stopped) == 1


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
    grid = (module.Geometry(3, 1, .1, 2., 3., math.pi/2), module.np.array([[253, 254, 255]]))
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
    nav.localized_pose = lambda **_: {'stamp_ns': next(samples), 'x': 1.03, 'y': 1.96, 'yaw': -1.6}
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
    nav.robot.latest = {module.GLOBAL_MAP: (S(header=S(frame_id='map'), data=[0, 100, 0],
        info=S(width=3, height=1, resolution=1., origin=stamped_pose().pose)), 0.)}
    nav.native.goal_status = S(STATUS_SUCCEEDED=4)
    sent, destroyed = [], []
    end = stamped_pose(1.1, .5)
    path = S(header=S(frame_id='map'), poses=[stamped_pose(.4, .5), end])
    reply = S(status=4, result=S(path=path))
    def send(request):
        sent.append(request)
        return S(done=lambda: True, result=lambda: S(accepted=True,
                 get_result_async=lambda: S(done=lambda: True, result=lambda: reply)))
    planner = S(wait_for_server=lambda **kw: True, send_goal_async=send, destroy=lambda: destroyed.append(True))
    monkeypatch.setitem(sys.modules, 'rclpy.action', S(ActionClient=lambda *args: planner))
    monkeypatch.setitem(sys.modules, 'nav2_msgs.action', S(ComputePathToPose=S(Goal=S)))
    validity_service = S(Request=S)
    monkeypatch.setitem(sys.modules, 'nav2_msgs.srv', S(IsPathValid=validity_service))
    monkeypatch.setattr(runtime, 'wait_for_future', lambda *args: None)
    validity = S(is_valid=True, invalid_pose_indices=[])
    checks = []

    def check_path(service_type, service, request):
        assert service_type is validity_service and service == '/is_path_valid'
        checks.append(request.path)
        return validity

    nav.costmap_request = check_path
    snapshots = []

    def read_costmap(scope):
        snapshots.append(scope)
        return ((module.Geometry(3, 1, 1., 0., 0., 0.), module.np.zeros((1, 3), dtype=module.np.uint8)), 1)

    nav.read_costmap = read_costmap
    goal = {'id':'site', 'x_m':1.1, 'y_m':.5, 'yaw_rad':.8}
    nav.verify_factory_path(goal)
    assert snapshots == ['global']
    assert sent[0].goal.pose.position.x == 1.1 and not sent[0].use_start
    assert checks == [path]
    validity.is_valid = False
    validity.invalid_pose_indices = [0]
    with pytest.raises(module.FactoryPathUnavailable, match=r'x=0\.40.*y=0\.50'):
        nav.verify_factory_path(goal)
    end.pose.position.x = 2.
    with pytest.raises(RuntimeError, match='容差'):
        nav.verify_factory_path(goal)
    assert destroyed == [True, True, True] and len(checks) == 2 and not requests and nav.robot.motion_frames == 0
    nav.read_costmap = lambda _: ((module.Geometry(3, 1, 1., 0., 0., 0.),
                                  module.np.array([[0, 254, 0]], dtype=module.np.uint8)), 2)
    with pytest.raises(ValueError, match='已知空地'):
        nav.verify_factory_path(goal)
    assert len(sent) == 3

    nav.read_costmap = read_costmap
    end.pose.position.x = goal['x_m']
    validity.is_valid = True
    waits = []
    planner.wait_for_server = lambda **_: bool(waits)
    assert nav.wait_for_navigation_data(lambda: nav.verify_factory_path(goal), waits.append)[-1] == (1.1, .5)
    assert len(waits) == 1 and len(sent) == 4 and not requests and nav.robot.motion_frames == 0


def test_preflight_rejects_footprint_overlap_between_clear_factory_poses(controller, monkeypatch):
    import sys
    from lumina import t1_visual_runtime as runtime

    nav, requests, _, _ = controller
    nav.expected = {'width': 10, 'height': 10, 'resolution': .1, 'origin': [0., 0., 0.]}
    grid = S(header=S(frame_id='map'), data=[0] * 100, info=S(width=10, height=10,
             resolution=.1, origin=stamped_pose().pose))
    nav.robot.latest = {module.GLOBAL_MAP: (grid, 0.)}
    nav.robot.node.get_clock = lambda: S(now=lambda: S(nanoseconds=1_000_000_001,
                                                     to_msg=lambda: S(sec=1, nanosec=1)))
    nav.native.goal_status = S(STATUS_SUCCEEDED=4)
    path = S(header=S(frame_id='map'), poses=[stamped_pose(.3, .35), stamped_pose(.7, .35)])
    result = S(done=lambda: True, result=lambda: S(status=4, result=S(path=path)))
    accepted = S(done=lambda: True, result=lambda: S(accepted=True, get_result_async=lambda: result))
    planner = S(wait_for_server=lambda **kw: True, send_goal_async=lambda request: accepted, destroy=lambda: None)
    monkeypatch.setitem(sys.modules, 'rclpy.action', S(ActionClient=lambda *args: planner))
    monkeypatch.setattr(runtime, 'wait_for_future', lambda *args: None)
    monkeypatch.setitem(sys.modules, 'nav2_msgs.action', S(ComputePathToPose=S(Goal=S)))
    monkeypatch.setitem(sys.modules, 'nav2_msgs.srv', S(IsPathValid=S(Request=S), GetCostmap=S(Request=S)))
    costmap = S(header=stamped_pose().header, metadata=S(size_x=10, size_y=10,
                resolution=.1, origin=stamped_pose().pose), data=[0] * 100)
    replies = {'/is_path_valid': S(is_valid=True), '/global_costmap/get_costmap': S(map=costmap)}
    nav.costmap_request = lambda _type, name, _request: replies[name]
    goal = {'id': 'doorway', 'x_m': .7, 'y_m': .35, 'yaw_rad': 0.}

    costmap.data[5 * 10 + 4] = 254  # Off the centerline at y=0.50 m.
    with pytest.raises(module.FactoryPathUnavailable, match=r'足迹.*第 1 段.*254'):
        nav.verify_factory_path(goal)
    assert not requests and nav.robot.motion_frames == 0

    costmap.data[5 * 10 + 4] = 253  # Inflation beside the route and on its centerline both allow passage.
    nav.verify_factory_path(goal)
    costmap.data[3 * 10 + 4] = 253  # Between the reported poses, directly on the centerline.
    nav.verify_factory_path(goal)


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
    from contextlib import nullcontext

    nav.watch_radius_footprints = lambda radius: nullcontext({})
    nav.verify_radius_footprints = lambda _: dict(verified_radius=.25)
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
    nav.costmap_requests = lambda kind, requests: {name: request(kind, name, value)
                                                   for name, value in requests.items()}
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


@pytest.mark.parametrize("scenario", ["arrived", "moving", "jump", "replan", "stale", "stale_cancel", "tf_stale"])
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
                        S(boot_id=lambda: 'boot', observe=lambda **_: {})))
    monkeypatch.setattr(board, 'verify_identity', lambda *args: None)

    robot = S(spin=lambda duration: None, motion_frames=0, latest={
        module.GLOBAL_MAP: (S(header=S(frame_id='map'), data=[0, 0],
                            info=S(width=2, height=1, resolution=1., origin=stamped_pose().pose)), 0.)})
    def fresh(topic, limit):
        calls.append(topic)
        if scenario.startswith('stale'):
            raise RuntimeError('原厂反馈过期或缺失')
        return S(is_fallen=False, is_moving=scenario == "moving")
    robot.fresh = fresh

    def wait_for_still(**kwargs):
        calls.append('fresh_stop')
        assert kwargs == {'factory_terminal': True, 'timeout': None}
        progress = json.loads((run / 'navigation-progress.json').read_bytes())
        assert progress['phase'] == 'waiting_for_body_state' and not progress['start_attempted']
        assert progress['goal'] == target
        if scenario == 'stale_cancel':
            raise InterruptedError('导航已取消')

    robot.wait_until_still = wait_for_still

    def navigate(goal, *, validate_pose, before_dispatch, on_feedback, preflight_path=None):
        assert goal == {'id': run.name, **target}
        if scenario == 'tf_stale':
            assert validate_pose is None
        else:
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

    def plan(goal):
        calls.append('plan')
        if scenario == 'replan':
            raise module.FactoryPathUnavailable('圆形足迹与障碍重叠')

    def replan(goal, **kwargs):
        calls.append('replan')
        kwargs['on_feedback']({'navigation_phase': 'waiting_for_clear_path', 'verified': False})
        progress = json.loads((run / 'navigation-progress.json').read_bytes())
        assert progress['phase'] == 'waiting_for_clear_path' and not progress['start_attempted']
        return navigate(goal, **kwargs)

    def read_start_pose(**_):
        if scenario == 'tf_stale':
            raise module.LocalizationUnavailable('应用侧 TF 已过期')
        return pose

    mapped = S(robot=robot, native=S(wait_idle=lambda **kw: None), map_id='3',
               current_map=lambda: '3', require_bound_base=lambda: None, wait_localized_pose=read_start_pose, navigate=navigate,
               navigate_with_footprint=replan,
               localization_snapshot=lambda pose=None: {'pose': pose},
               verify_factory_path=plan, wait_for_navigation_data=lambda operation, *_: operation(),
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
    elif scenario == 'stale_cancel':
        assert calls == ['plan', STATE, 'fresh_stop']
        assert result['status'] == 'cancelled' and not result['start_attempted']
    elif scenario == 'stale':
        assert calls == ['plan', STATE, 'fresh_stop', 'navigate']
        assert result['status'] == 'arrived' and 'path_wait' not in result
    else:
        assert calls == (['plan', 'replan', STATE, 'navigate'] if scenario == 'replan' else ['plan', STATE, 'navigate'])
        assert result['status'] == 'arrived' and result['start_attempted']
        assert result['phase'] == 'settling'
    assert json.loads((run / 'navigation-request.json').read_bytes())['goal'] == target


def test_footprint_planner_routes_around_obstacle_and_smooths_to_exact_goal():
    from lumina import t1_map_stop_selection as planning

    geometry = module.Geometry(30, 30, .1, 0., 0., 0.)
    raw = module.np.zeros((30, 30), dtype=module.np.uint8)
    raw[:19, 13:17] = 254
    start, target = (.55, .75), (2.45, .77)
    radius = .25
    assert planning.path_footprint_collision((geometry, raw), [start, target], radius)
    points = planning.plan_footprint_route((geometry, raw), start, target, radius)
    assert points[0] == start and points[-1] == target
    assert max(y for _, y in points) > 2.15
    assert any(abs((x / .1) % 1 - .5) > .05 for x, _ in points[1:-1])
    assert max(math.dist(a, b) for a, b in zip(points, points[1:])) <= .1 + 1e-9
    assert planning.path_footprint_collision((geometry, raw), points, radius) is None
    raw[:, 13:17] = 254
    assert planning.plan_footprint_route((geometry, raw), start, target, radius) == []


def test_straight_line_through_free_cells_still_requires_side_clearance():
    from lumina.t1_map_stop_selection import path_footprint_collision, plan_footprint_route

    geometry = module.Geometry(30, 20, .1, 0., 0., 0.)
    raw = module.np.zeros((20, 30), dtype=module.np.uint8)
    raw[6:8, 10:20] = 254
    raster = geometry, raw
    start, target, radius = (.55, .95), (2.45, .95), .25
    assert not raw[9].any()  # The entire original straight centerline is free.
    assert path_footprint_collision(raster, [start, target], radius)
    points = plan_footprint_route(raster, start, target, radius)
    assert points[0] == start and points[-1] == target
    assert max(y for _, y in points) > 1.05
    assert path_footprint_collision(raster, points, radius) is None
    raw.fill(0)
    assert all(y == start[1] for _, y in plan_footprint_route(raster, start, target, radius))


def test_footprint_route_accepts_inflated_centers_when_real_footprint_fits():
    from lumina.t1_map_stop_selection import path_footprint_collision, plan_clearance_route

    geometry = module.Geometry(28, 20, .05, 0., 0., 0.)
    raw = module.np.full((20, 28), 253, dtype=module.np.uint8)
    raw[:4] = 254
    raw[16:] = 254
    raster = geometry, raw
    start, target = (.3, .5), (1.1, .5)
    assert path_footprint_collision(raster, [start, target], .25) is None
    points, clearance = plan_clearance_route(raster, start, target, .25, local=raster,
                                               cancelled=lambda: False)
    assert points[0] == start and points[-1] == target
    assert .25 <= clearance <= .30
    raw[14, 14] = 254
    assert path_footprint_collision(raster, [start, target], .25)[2] == 254


def test_checked_path_requires_current_local_grid_even_with_a_legacy_map_identity():
    nav = module.MapNavigation.__new__(module.MapNavigation)
    nav.identity = {}
    nav.expected = {'width': 40, 'height': 40, 'resolution': .1, 'origin': [0., 0., 0.]}
    geometry = module.Geometry(40, 40, .1, 0., 0., 0.)
    empty = module.np.zeros((40, 40), dtype=module.np.uint8)
    occupied = empty.copy()
    occupied[9, 15] = 254
    reads = []

    def maps(*, local=False):
        reads.append(local)
        result = {'global': ((geometry, empty), 1)}
        if local:
            result['local'] = ((geometry, occupied), 2)
        return result

    nav.read_navigation_costmaps = maps
    end = (2.5, .95)
    goal = {'x_m': end[0], 'y_m': end[1], 'follow_checked_path': True}
    with pytest.raises(module.FactoryPathClearanceUnavailable, match='足迹净空不足'):
        nav.verify_path_clearance(goal, [(.55, .95), end])
    assert reads == [True]


@pytest.mark.parametrize('near_wall', [True, False])
@pytest.mark.parametrize('follow_checked_path', [True, False])
def test_dispatch_uses_checked_path_when_required_or_when_a_wider_route_is_selected(
        controller, near_wall, follow_checked_path):
    nav, requests, stopped, _ = controller
    geometry = module.Geometry(56, 30, .1, 0., 0., 0.)
    raw = module.np.zeros((30, 56), dtype=module.np.uint8)
    if near_wall:
        raw[15:, 10:45] = 254
    start, target = (.55, 1.19), (5.05, 1.19)
    goal = {'id': 'same-goal', 'x_m': target[0], 'y_m': target[1], 'yaw_rad': .4}
    if follow_checked_path:
        goal['follow_checked_path'] = True
    pose = dict(x=start[0], y=start[1], yaw=0., stamp_ns=1)
    nav.wait_localized_pose = nav.localized_pose = lambda **_: pose.copy()
    nav.verify_path_clearance = lambda *args, **kwargs: {'global': ((geometry, raw), 1),
                                                        'local': ((geometry, raw), 1)}
    nav.native.wait_idle = lambda **kw: None
    nav.native.goal_status = S(STATUS_SUCCEEDED=4, STATUS_CANCELED=5, STATUS_ABORTED=6)
    nav.native.controller = S(wait_for_server=lambda **kw: True)
    nav.native.path_request = lambda goal, points, yaw: (goal, points, yaw)
    nav.native.last_follow_detail = {'accepted': True}
    followed, body_checks = [], []

    def follow(request, **_):
        followed.append(request)
        nav.robot.motion_frames += 1
        pose.update(x=target[0], y=target[1], yaw=.4, stamp_ns=2_000_000_001)
        return nav.native.goal_status.STATUS_SUCCEEDED

    original_request = nav.native.request

    def request(command):
        reply = original_request(command)
        pose.update(x=target[0], y=target[1], yaw=.4, stamp_ns=2_000_000_001)
        return reply

    nav.native.request = request
    nav.native.follow = follow
    result = nav.navigate(goal, preflight_path=[start, target], before_dispatch=lambda: body_checks.append(True))
    assert body_checks == [True] and nav.robot.motion_frames == 1 and stopped
    if near_wall or follow_checked_path:
        assert not requests
        _, points, yaw = followed[0]
        assert points[0] == start and points[-1] == target and yaw == .4
        assert module.path_footprint_collision((geometry, raw), points, .49) is None
        assert result['verified']
    else:
        assert not followed and len(requests) == 1


@pytest.mark.parametrize('cancel_wait', [False, True])
def test_footprint_navigation_keeps_goal_while_blocked_and_can_resume_or_cancel(controller, cancel_wait):
    nav, requests, stopped, cancellation = controller
    geo = module.Geometry(24, 24, .1, 0., 0., 0.)
    blocked = module.np.zeros((24, 24), dtype=module.np.uint8)
    blocked[:, 10:14] = 254
    clear = module.np.zeros_like(blocked)
    goal = {'id': 'original', 'x_m': 1.85, 'y_m': .9, 'yaw_rad': -.7}
    pose = dict(x=.55, y=.9, yaw=0., stamp_ns=1)
    nav.wait_localized_pose = nav.localized_pose = lambda **_: pose.copy()
    ticks, followed, feedback = [], [], []
    nav.read_costmap = lambda scope: ((geo, clear if len(ticks) > 1 else blocked), len(ticks) + 1)
    nav.native.wait_idle = lambda **kw: None
    nav.native.goal_status = S(STATUS_SUCCEEDED=4, STATUS_CANCELED=5, STATUS_ABORTED=6)
    nav.native.controller = S(wait_for_server=lambda **kw: True)
    nav.native.path_request = lambda target, points, yaw: (target, points, yaw)

    def spin(duration):
        ticks.append(duration)
        if cancel_wait:
            cancellation[0] = True

    nav.robot.spin = spin

    def follow(request, *, on_state):
        followed.append(request)
        nav.robot.motion_frames += 1
        on_state('executing')
        pose.update(x=goal['x_m'], y=goal['y_m'], yaw=goal['yaw_rad'], stamp_ns=2_000_000_001)
        return nav.native.goal_status.STATUS_SUCCEEDED

    nav.native.follow = follow
    nav.native.last_follow_detail = {'accepted': True}
    result = nav.navigate_with_footprint(goal, on_feedback=feedback.append)
    assert [row['navigation_phase'] for row in feedback][:2] == ['planning_with_footprint', 'waiting_for_clear_path']
    assert not requests
    if cancel_wait:
        assert result['factory_state'] == 'cancelled' and not followed and not stopped
        assert nav.robot.motion_frames == 0
    else:
        assert ticks[:2] == [.3, .3] and len(followed) == 1
        target, points, yaw = followed[0]
        assert target.pose.position.x == goal['x_m'] and points[-1] == (goal['x_m'], goal['y_m'])
        assert yaw == goal['yaw_rad'] and result['verified'] and result['stop_confirmed']
        assert len(stopped) == 1 and callable(stopped[0].pop('on_wait'))
        assert stopped == [{'factory_terminal': True, 'confirm_cancel': True, 'timeout': None}]


def test_no_route_can_explain_an_obstacle_next_to_the_exact_goal():
    geo = module.Geometry(24, 24, .1, 0., 0., 0.)
    raw = module.np.zeros((24, 24), dtype=module.np.uint8)
    raw[13, 16] = 254
    result = module.MapNavigation.endpoint_obstruction({'global': ((geo, raw), 1)}, (.55, .9), (1.5, 1.1), .25)
    assert result == '原目标的 25 cm 足迹扫到代价 254 的格 (1.65, 1.35) m，等待代价图变化'


def test_site_cancel_reports_owned_cancel_receipt_and_stationary_confirmation(controller):
    nav, requests, stopped, cancellation = controller
    goal = {'id':'site-turn', 'x_m':1., 'y_m':2., 'yaw_rad':-math.pi/2}
    result = nav.navigate(goal, on_feedback=lambda _: cancellation.__setitem__(0, True))
    assert [request.action for request in requests] == [0, 3]
    assert result['factory_state'] == 'cancelled' and result['stop_confirmed']
    assert result['cancel_receipt'] == 'accepted'
    assert stopped == [{'factory_terminal': True, 'confirm_cancel': True}]


def test_footprint_follow_uses_factory_receipt_during_application_tf_gap(controller):
    nav, _, stopped, _ = controller
    geometry = module.Geometry(24, 24, .1, 0., 0., 0.)
    costs = module.np.zeros((24, 24), dtype=module.np.uint8)
    goal = {'id': 'same-goal', 'x_m': 1.85, 'y_m': .9, 'yaw_rad': 0.}
    nav.wait_localized_pose = lambda: dict(x=.55, y=.9, yaw=0., stamp_ns=1)
    nav.read_costmap = lambda _: ((geometry, costs), 1)
    nav.native.wait_idle = lambda **kwargs: None
    nav.native.controller = S(wait_for_server=lambda **kwargs: True)
    nav.native.path_request = lambda *args: args
    nav.native.last_follow_detail = {'accepted': True}
    nav.native.goal_status = S(STATUS_SUCCEEDED=4, STATUS_CANCELED=5, STATUS_ABORTED=6)
    nav.confirm_arrival = lambda goal, feedback, *_: feedback

    def failing_pose(*, compare_loc_pose=True):
        raise module.LocalizationUnavailable('TF expired')

    def follow(request, *, monitor=None, on_state):
        nav.localized_pose = failing_pose
        if monitor:
            monitor()
        return nav.native.goal_status.STATUS_SUCCEEDED

    nav.native.follow = follow
    result = nav.navigate_with_footprint(goal)
    assert result['factory_state'] == 'arrived' and result['stop_confirmed']
    assert len(stopped) == 1


def test_progress_write_error_never_bypasses_footprint_settle(controller):
    nav, _, stopped, _ = controller
    geo = module.Geometry(24, 24, .1, 0., 0., 0.)
    raw = module.np.zeros((24, 24), dtype=module.np.uint8)
    goal = {'id': 'progress-error', 'x_m': 1.85, 'y_m': .9, 'yaw_rad': 0.}
    nav.wait_localized_pose = lambda: dict(x=.55, y=.9, yaw=0., stamp_ns=1)
    nav.read_costmap = lambda _: ((geo, raw), 1)
    nav.native.wait_idle = lambda **kwargs: None
    nav.native.controller = S(wait_for_server=lambda **kwargs: True)
    nav.native.path_request = lambda *args: args
    nav.native.last_follow_detail = {'accepted': True}
    nav.native.goal_status = S(STATUS_SUCCEEDED=4, STATUS_CANCELED=5, STATUS_ABORTED=6)
    nav.native.follow = lambda *args, **kwargs: 4
    nav.confirm_arrival = lambda goal, feedback, *_: feedback
    progress = []

    def report(feedback):
        progress.append(feedback)
        if feedback['navigation_phase'] == 'settling' and not stopped:
            raise OSError('progress file busy')

    result = nav.navigate_with_footprint(goal, on_feedback=report)
    assert result['factory_state'] == 'arrived' and result['stop_confirmed']
    assert len(stopped) == 1 and progress[-1]['stop_confirmed']
    assert result['progress_error'] == 'progress file busy'


@pytest.mark.parametrize('lost', ['goal_response', 'action_result'])
def test_follow_recovers_owned_action_by_uuid_without_a_second_send(lost, monkeypatch):
    from concurrent.futures import Future
    from lumina.t1_native_navigation import FactoryNavigation

    nav = FactoryNavigation.__new__(FactoryNavigation)
    nav.goal_status = S(STATUS_UNKNOWN=0, STATUS_ACCEPTED=1, STATUS_EXECUTING=2,
                        STATUS_CANCELING=3, STATUS_SUCCEEDED=4, STATUS_CANCELED=5, STATUS_ABORTED=6)
    owned = S(uuid=list(range(16)))
    foreign = S(goal_info=S(goal_id=S(uuid=list(range(1, 17)))), status=4)
    send, result = Future(), Future()
    submitted, targeted, phases = [], [], []
    tick = 0

    def spin(_):
        nonlocal tick
        tick += 1
        assert tick < 15, 'same action must recover even without the lost reply'
        nav.receive_follow_status(S(status_list=[foreign, S(goal_info=S(goal_id=owned), status=2 if tick < 8 else 5)]))

    def cancel(uuid):
        targeted.append(uuid)
        response = Future()
        response.set_result(S(goals_canceling=[S(goal_id=uuid)], return_code=0))
        return response

    def dispatch(request, **kwargs):
        assert phases[-1] == 'submitting'
        assert nav.last_follow_detail['goal_uuid'] == bytes(owned.uuid).hex()
        submitted.append((request, kwargs['goal_uuid']))
        return send

    if lost == 'action_result':
        send.set_result(S(accepted=True, get_result_async=lambda: result,
                          cancel_goal_async=lambda: cancel(owned)))
    nav.make_follow_goal_id = lambda: owned
    nav.cancel_follow_goal = cancel
    nav.controller = S(send_goal_async=dispatch)
    nav.robot = S(cancelled=lambda: tick >= 4, motion_frames=0, spin=spin)
    request = object()
    assert nav.follow(request, on_state=phases.append) == 5
    assert submitted == [(request, owned)] and targeted == [owned] and nav.robot.motion_frames == 1
    assert nav.last_follow_detail['goal_uuid'] == bytes(owned.uuid).hex()
    assert nav.last_follow_detail['cancel_accepted'] is True
    assert nav.last_follow_detail['terminal_receipt_source'] == 'factory_action_status'


def test_receive_follow_status_matches_numpy_uint8_uuid():
    from lumina.t1_native_navigation import FactoryNavigation

    nav = FactoryNavigation.__new__(FactoryNavigation)
    nav.follow_goal_id = S(uuid=module.np.arange(16, dtype=module.np.uint8))
    nav.follow_goal_status = None
    foreign = S(goal_info=S(goal_id=S(uuid=module.np.arange(1, 17, dtype=module.np.uint8))), status=4)
    owned = S(goal_info=S(goal_id=S(uuid=module.np.arange(16, dtype=module.np.uint8))), status=2)
    nav.receive_follow_status(S(status_list=[foreign, owned]))
    assert nav.follow_goal_status == 2


def test_follow_retries_lost_cancel_reply_only_for_the_same_action_uuid(monkeypatch):
    import sys
    from concurrent.futures import Future
    from lumina import t1_native_navigation as native

    nav = native.FactoryNavigation.__new__(native.FactoryNavigation)
    nav.goal_status = S(STATUS_UNKNOWN=0, STATUS_CANCELING=3, STATUS_SUCCEEDED=4, STATUS_CANCELED=5, STATUS_ABORTED=6)
    owned = S(uuid=list(range(16)))
    pending, result, missing_cancel = Future(), Future(), Future()
    elapsed = 0.
    submits, cancels = [], []

    def spin(seconds):
        nonlocal elapsed
        elapsed += seconds
        assert elapsed < 11., 'one lost cancel reply should not block cancellation of the owned goal'

    def cancel_via_handle():
        cancels.append(owned)
        return missing_cancel

    def cancel_by_uuid(goal):
        cancels.append(goal)
        result.set_result(S(status=5, result={}))
        response = Future()
        response.set_result(S(return_code=0, goals_canceling=[goal]))
        return response

    pending.set_result(S(accepted=True, get_result_async=lambda: result, cancel_goal_async=cancel_via_handle))
    nav.make_follow_goal_id, nav.cancel_follow_goal = lambda: owned, cancel_by_uuid
    nav.controller = S(send_goal_async=lambda request, **kwargs: submits.append(kwargs['goal_uuid']) or pending)
    nav.robot = S(cancelled=lambda: elapsed >= .1, motion_frames=0, spin=spin)
    monkeypatch.setattr(native.time, 'monotonic', lambda: elapsed)
    monkeypatch.setitem(sys.modules, 'rosidl_runtime_py.convert', S(message_to_ordereddict=dict))
    assert nav.follow(object()) == 5
    assert submits == [owned] and cancels == [owned, owned]
    assert nav.last_follow_detail['cancel_accepted'] is True


def test_nonfinite_factory_path_progress_can_be_sent_as_json(monkeypatch):
    import json
    import sys
    from lumina.t1_native_navigation import FactoryNavigation

    nav = FactoryNavigation.__new__(FactoryNavigation)
    nav.goal_status = S(STATUS_SUCCEEDED=4, STATUS_CANCELED=5, STATUS_ABORTED=6)
    nav.robot = S(cancelled=lambda: False, motion_frames=0)
    result = S(done=lambda: True, result=lambda: S(status=4, result={}))
    goal = S(accepted=True, get_result_async=lambda: result)

    def send(request, *, feedback_callback):
        feedback_callback(S(feedback=S(distance_to_goal=float('nan'), speed=float('inf'))))
        return S(done=lambda: True, result=lambda: goal)

    nav.controller = S(send_goal_async=send)
    monkeypatch.setitem(sys.modules, 'rosidl_runtime_py.convert', S(message_to_ordereddict=dict))
    assert nav.follow(object()) == 4
    assert nav.last_follow_detail['last_progress'] == {'distance_to_goal_m': None, 'speed_m_s': None}
    json.dumps(nav.last_follow_detail, allow_nan=False)


@pytest.mark.parametrize('expired', [False, True])
def test_recovery_after_process_exit_uses_only_recorded_goal_and_requires_real_stop(expired):
    from concurrent.futures import Future
    from lumina.t1_native_navigation import FactoryNavigation

    nav = FactoryNavigation.__new__(FactoryNavigation)
    nav.make_follow_goal_id = lambda: S(uuid=None)
    nav.goal_status = S(STATUS_UNKNOWN=0, STATUS_SUCCEEDED=4, STATUS_CANCELED=5, STATUS_ABORTED=6)
    nav.follow_cancel_type = S(Response=S(ERROR_UNKNOWN_GOAL_ID=2))
    owned = bytes(range(16)).hex()
    original_result = Future()
    goals, stops, progress = [], [], []

    def cancel(goal):
        assert bytes(goal.uuid).hex() == owned
        goals.append(goal)
        response = Future()
        response.set_result(S(return_code=2 if expired else 0, goals_canceling=[] if expired else [goal]))
        return response

    def result(goal):
        assert bytes(goal.uuid).hex() == owned
        return original_result

    def spin(_):
        original_result.set_result(S(status=0 if expired else 5))

    def still(*, on_wait, **kwargs):
        on_wait('odometry unavailable')
        stops.append(kwargs)
        assert not progress[-1]['stop_confirmed']
        return None, 13

    nav.cancel_follow_goal, nav.read_follow_result = cancel, result
    nav.robot = S(spin=spin, wait_until_still=still)
    feedback = nav.stop_follow_goal(owned, on_state=progress.append)
    assert len(goals) == 1 and feedback['goal_uuid'] == owned
    if expired:
        assert not feedback['stop_confirmed'] and feedback['reason'] == 'owned_goal_unknown' and not stops
    else:
        assert feedback['stop_confirmed'] and feedback['action_status'] == 5 and feedback['stopped_ns'] == 13
        assert stops == [{'factory_terminal': True, 'confirm_cancel': True, 'timeout': None}]
        assert any(event['navigation_phase'] == 'waiting_for_stop_feedback' for event in progress)


def test_second_footprint_dispatch_clears_prior_stop_before_waiting_for_acceptance(controller):
    nav, _, _, _ = controller
    geo = module.Geometry(24, 24, .1, 0., 0., 0.)
    raw = module.np.zeros((24, 24), dtype=module.np.uint8)
    goal = {'id': 'same-goal', 'x_m': 1.85, 'y_m': .9, 'yaw_rad': -.7}
    nav.wait_localized_pose = lambda: dict(x=.55, y=.9, yaw=0., stamp_ns=1)
    nav.read_costmap = lambda _: ((geo, raw.copy()), 1)
    nav.native.wait_idle = lambda **kw: None
    nav.native.controller = S(wait_for_server=lambda **kw: True)
    nav.native.path_request = lambda target, points, yaw: (target, points, yaw)
    nav.native.goal_status = S(STATUS_SUCCEEDED=4, STATUS_CANCELED=5, STATUS_ABORTED=6)
    nav.native.last_follow_detail = {}
    nav.robot.spin = lambda _: raw.__setitem__((20, 20), 1)
    dispatched, receipts = [], []

    def follow(request, **kwargs):
        dispatched.append(request)
        if len(dispatched) == 1:
            return 6
        assert receipts[-1]['navigation_phase'] == 'submitting'
        assert receipts[-1]['stop_confirmed'] is False and 'stopped_ns' not in receipts[-1]
        raise RuntimeError('indeterminate result of second send')

    nav.native.follow = follow
    with pytest.raises(RuntimeError, match='indeterminate result of second send'):
        nav.navigate_with_footprint(goal, on_feedback=receipts.append)
    assert len(dispatched) == 2
    assert dispatched[0][1][-1] == dispatched[1][1][-1] == (goal['x_m'], goal['y_m'])


@pytest.mark.parametrize('follow_checked_path', (False, True))
def test_follow_abort_replans_after_real_stop_and_holds_repeated_unchanged_attempts(controller, follow_checked_path):
    nav, _, stopped, _ = controller
    geo = module.Geometry(24, 24, .1, 0., 0., 0.)
    raw = module.np.zeros((24, 24), dtype=module.np.uint8)
    goal = {'id': 'retry-same', 'role': 'passage', 'x_m': 1.85, 'y_m': .9, 'yaw_rad': -.7}
    if follow_checked_path:
        goal['follow_checked_path'] = True
    pose = dict(x=.55, y=.9, yaw=0., stamp_ns=1)
    nav.wait_localized_pose = nav.localized_pose = lambda: pose.copy()
    nav.read_costmap = lambda _: ((geo, raw.copy()), 1)
    nav.native.wait_idle = lambda **kw: None
    nav.native.controller = S(wait_for_server=lambda **kw: True)
    nav.native.path_request = lambda target, points, yaw: (target, points, yaw)
    nav.native.goal_status = S(STATUS_SUCCEEDED=4, STATUS_CANCELED=5, STATUS_ABORTED=6)
    nav.native.last_follow_detail = {}
    waits, followed = [], []

    def spin(seconds):
        if seconds == .3:
            waits.append(seconds)
            if follow_checked_path and len(waits) == 3:
                raw[20, 20] = 1
            assert len(waits) <= (3 if follow_checked_path else 2)

    def follow(request, **kwargs):
        assert len(stopped) == len(followed)
        followed.append(request)
        if len(followed) <= 2:
            return 6
        assert len(waits) == (3 if follow_checked_path else 2)
        pose.update(x=goal['x_m'], y=goal['y_m'], yaw=goal['yaw_rad'], stamp_ns=2_000_000_001)
        return 4

    nav.robot.spin, nav.native.follow = spin, follow
    result = nav.navigate_with_footprint(goal)
    assert result['verified'] and len(followed) == len(stopped) == 3
    assert all(command[1][-1] == (goal['x_m'], goal['y_m']) for command in followed)


@pytest.mark.parametrize(('terminal', 'expected_state'), [(4, 'arrived'), (5, 'cancelled'), (6, 'failed')])
def test_footprint_navigation_preserves_terminal_after_operator_requests_stop(controller, terminal, expected_state):
    nav, _, stopped, cancellation = controller
    geo = module.Geometry(24, 24, .1, 0., 0., 0.)
    raw = module.np.zeros((24, 24), dtype=module.np.uint8)
    goal = {'id': 'late-result', 'x_m': 1.85, 'y_m': .9, 'yaw_rad': -.7}
    nav.wait_localized_pose = lambda: dict(x=.55, y=.9, yaw=0., stamp_ns=1)
    nav.read_costmap = lambda _: ((geo, raw), 1)
    nav.native.wait_idle = lambda **kw: None
    nav.native.controller = S(wait_for_server=lambda **kw: True)
    nav.native.path_request = lambda *args: args
    nav.native.goal_status = S(STATUS_SUCCEEDED=4, STATUS_CANCELED=5, STATUS_ABORTED=6)
    sent = []

    def follow(request, **kwargs):
        sent.append(request)
        cancellation[0] = True
        nav.native.last_follow_detail = dict(cancel_requested=True, cancel_accepted=terminal == 5, action_status=terminal)
        return terminal

    nav.native.follow = follow
    result = nav.navigate_with_footprint(goal, observation_origin=object())
    assert result['factory_state'] == expected_state and result['verified'] is (terminal == 4)
    assert result['stop_confirmed'] and result['controller_result']['action_status'] == terminal
    assert len(sent) == len(stopped) == 1


@pytest.mark.parametrize('after_abort', [False, True])
def test_footprint_navigation_resumes_when_only_local_obstacle_clears(controller, after_abort):
    nav, _, _, _ = controller
    global_geo = module.Geometry(24, 24, .1, 0., 0., 0.)
    local_geo = module.Geometry(12, 24, .1, .4, 0., 0.)
    global_raw = module.np.zeros((24, 24), dtype=module.np.uint8)
    local_raw = module.np.zeros((24, 12), dtype=module.np.uint8)
    local_raw[:2 if after_abort else 24, 5] = 254
    goal = {'id': 'unchanged', 'x_m': 1.85, 'y_m': .9, 'yaw_rad': -.7}
    reads, followed, waits = [], [], []
    pose = dict(x=.55, y=.9, yaw=0., stamp_ns=1)
    nav.wait_localized_pose = nav.localized_pose = lambda: pose.copy()
    nav.native.wait_idle = lambda **kw: None
    nav.native.controller = S(wait_for_server=lambda **kw: True)
    nav.native.path_request = lambda target, points, yaw: (target, points, yaw)
    nav.native.goal_status = S(STATUS_SUCCEEDED=4, STATUS_CANCELED=5, STATUS_ABORTED=6)
    nav.native.last_follow_detail = {}

    def read(scope):
        reads.append(scope)
        return ((global_geo, global_raw) if scope == 'global' else (local_geo, local_raw)), len(reads)

    def wait(delay):
        if delay == .3:
            waits.append(delay)
            local_raw.fill(0)

    def follow(request, **kw):
        followed.append(request)
        if not waits:
            return 6
        pose.update(x=goal['x_m'], y=goal['y_m'], yaw=goal['yaw_rad'], stamp_ns=2_000_000_001)
        return 4

    nav.read_costmap, nav.robot.spin, nav.native.follow = read, wait, follow
    nav.robot.cancelled = lambda: len(waits) >= 3
    result = nav.navigate_with_footprint(goal)
    assert result['verified'] and set(reads) == {'global', 'local'}
    assert len(waits) == 1 and len(followed) == (2 if after_abort else 1)
    assert followed[0][1][-1] == (goal['x_m'], goal['y_m']) and followed[0][2] == goal['yaw_rad']


@pytest.mark.parametrize('change', ['other_id', 'foreign_base', 'old_master', 'stale_sample'])
def test_goal_preflight_rejects_unbound_effective_costmap(controller, change):
    nav, _, _, _ = controller
    geo = module.Geometry(8, 8, .1, 0., 0., 0.)
    cells = module.np.zeros((8, 8), dtype=module.np.uint8)
    nav.identity['native_files'] = {}
    nav.expected = {'width': 8, 'height': 8, 'resolution': .1, 'origin': [0., 0., 0.]}
    nav._navigation_base_cells = cells.ravel()
    base = S(header=stamped_pose().header, data=cells.ravel().tolist(), info=S(
        width=8, height=8, resolution=.1, origin=stamped_pose().pose))
    nav.robot.latest = {module.GLOBAL_MAP: (base, 0.)}
    nav.base_sample = base, 32
    nav.robot.node.get_clock = lambda: S(now=lambda: S(nanoseconds=1_100_000_000))
    nav.current_map = lambda: 'other' if change == 'other_id' else nav.map_id
    if change == 'foreign_base':
        base.data[0] = 100
    stamp = 10_000_000 if change == 'stale_sample' else 1_050_000_000
    applied = 31 if change == 'old_master' else 32
    nav.read_costmap = lambda scope, *, bound: ((geo, cells), stamp, applied)

    with pytest.raises(RuntimeError, match='地图|底图|代价图'):
        nav.verify_effective_goal({'x_m': .35, 'y_m': .35})


def test_fine_local_cell_blocks_route_between_global_centers():
    from lumina.t1_map_stop_selection import plan_footprint_route

    global_geo = module.Geometry(24, 24, .1, 0., 0., 0.)
    local_geo = module.Geometry(100, 100, .02, .4, .3, 0.)
    global_raw = module.np.zeros((24, 24), dtype=module.np.uint8)
    local_raw = module.np.zeros((100, 100), dtype=module.np.uint8)
    start, goal = (.55, .9), (1.85, .9)
    local_raw[37, 35] = 254  # [1.10, 1.12] x [1.04, 1.06], missed by center sampling.
    local = local_geo, local_raw
    points = plan_footprint_route((global_geo, global_raw), start, goal, .25, local=local)
    assert points[0] == start and points[-1] == goal
    assert any(y != start[1] for _, y in points)
    assert module.path_footprint_collision(local, points, .25, require_coverage=False) is None
    local_raw[37, 35] = 253
    points = plan_footprint_route((global_geo, global_raw), start, goal, .25, local=local)
    assert points and all(y == start[1] for _, y in points)


@pytest.mark.parametrize(('case', 'clear', 'reason'), [
    ('clear', True, 'clear'),
    ('obstacle', False, 'lethal_cell'),
    ('unknown_cell', None, 'unknown_cell'),
    ('outside', None, 'outside_local_costmap'),
    ('assumed_free', None, 'unknown_space_not_tracked'),
    ('old_update_but_new_reply', None, 'costmap_unavailable'),
    ('different_bound_map', None, 'costmap_unavailable'),
])
def test_passage_evidence_checks_post_action_cells_on_the_same_local_map(
        controller, monkeypatch, case, clear, reason):
    import sys

    nav, requests, _, _ = controller
    nav.identity.update(native_files={}, version='saved-version')
    grid = module.np.zeros((30, 30), dtype=module.np.uint8)
    if case == 'obstacle':
        grid[12, 12] = 254  # An off-center cell within the 25 cm swept footprint.
    if case == 'unknown_cell':
        grid[12, 12] = 255
    base = object(), 100
    current_base = iter([base, (object(), 101) if case == 'different_bound_map' else base])
    nav.require_bound_base = lambda: next(current_base)
    nav.robot.node.get_clock = lambda: S(now=lambda: S(nanoseconds=2_000_000_000))
    nav.local_costmap_tracks_unknown = lambda: case != 'assumed_free'
    update = 1_500_000_000 if case == 'old_update_but_new_reply' else 1_800_000_000
    clock_stamp = lambda value: S(sec=value // 1_000_000_000, nanosec=value % 1_000_000_000)
    calls = []

    def read(_service_type, service, _request):
        calls.append(service)
        return S(map=S(header=S(frame_id='map', stamp=clock_stamp(2_000_000_000)),
                       metadata=S(size_x=30, size_y=30, resolution=.05, origin=stamped_pose().pose,
                                  map_load_time=clock_stamp(100), update_time=clock_stamp(update)),
                       data=grid.ravel()))

    nav.costmap_request = read
    monkeypatch.setitem(sys.modules, 'nav2_msgs.srv', S(GetCostmap=S(Request=S)))
    points = [(0.1 if case == 'outside' else 0.35, .55), (1.1, .55)]
    result = nav.passage_evidence(points, after_ns=1_600_000_000)

    assert result['passage_clear'] is clear and result['details']['reason'] == reason
    assert result['capture_ns'] == (None if reason == 'costmap_unavailable' else update)
    assert calls == [module.bound_costmap_service('local')]
    assert not requests and nav.robot.motion_frames == 0 and 'door_open' not in result


def test_departure_sampling_keeps_real_grid_updates_and_closes_on_cancel(controller, monkeypatch):
    from concurrent.futures import Future
    import sys

    nav, requests, _, cancellation = controller
    nav.identity.update(native_files={}, version='saved-version')
    base = object(), 100
    nav.require_bound_base = nav.poll_base = lambda: base
    nav.local_costmap_tracks_unknown = lambda: True
    nav.robot.node.get_clock = lambda: S(now=lambda: S(nanoseconds=2_000_000_000))
    clock_stamp = lambda value: S(sec=value // 1_000_000_000, nanosec=value % 1_000_000_000)
    calls, replies = [], []

    def call_async(_):
        replies.append(Future())
        return replies[-1]

    def create_client(_type, service):
        calls.append(service)
        return S(call_async=call_async, service_is_ready=lambda: True)

    def publish(update, *, source=100, blocked=False):
        grid = module.np.zeros((30, 30), dtype=module.np.uint8)
        if blocked:
            grid[12, 12] = 254
        metadata = S(size_x=30, size_y=30, resolution=.05, origin=stamped_pose().pose,
                     map_load_time=clock_stamp(source), update_time=clock_stamp(update))
        replies[-1].set_result(S(map=S(header=S(frame_id='map', stamp=clock_stamp(2_000_000_000)),
                                       metadata=metadata, data=grid.ravel())))
        nav.robot.spin(.11)

    nav.robot.node.create_client = create_client
    nav.robot.node.destroy_client = lambda _: calls.append('closed')
    monkeypatch.setitem(sys.modules, 'nav2_msgs.srv', S(GetCostmap=S(Request=S)))
    with nav.departure_passage_samples([(.35, .55), (1.1, .55)], 1_600_000_000) as poll:
        poll()
        publish(1_500_000_000)  # New service reply and old grid update.
        poll()
        publish(1_700_000_000, source=99)  # Fresh update applied to the wrong map release.
        poll()
        publish(1_800_000_000)
        poll()
        publish(1_800_000_000)  # Duplicate read of the same actual update.
        poll()
        publish(1_950_000_000, blocked=True)
        samples = poll(final=True)
        assert [(row['capture_ns'], row['passage_clear']) for row in samples] == [
            (1_800_000_000, True), (1_950_000_000, False)]
        poll()
        cancellation[0] = True
        with pytest.raises(InterruptedError):
            poll()
    assert replies[-1].cancelled()
    assert calls == [module.bound_costmap_service('local'), 'closed'] and not requests


@pytest.fixture
def cross_map(controller, tmp_path):
    nav, *_ = controller
    nav.map_id = '3'
    nav.identity = {'map_id': '3', 'native_files': {}, 'version': 'saved'}
    nav.expected = {'map_path': str(tmp_path / '3'), 'width': 2, 'height': 1,
                    'resolution': .05, 'origin': [0., 0., 0.]}
    nav.binding = module.MapLoadBinding(tmp_path, 'boot')
    nav.binding.record({'map_id': '4', 'native_files': {}}, 1, 10)
    nav._navigation_base_cells = module.np.array([100, 0])
    grid = S(header=S(frame_id='map', stamp=S(sec=0, nanosec=0)), data=[100, 0],
             info=S(width=2, height=1, resolution=.05, origin=stamped_pose().pose))
    nav.base_sample = grid, 10
    nav.robot.latest = {module.GLOBAL_MAP: (grid, 0.), module.SLAM: (S(state_msg='kLoc:kTracking'), 0.)}
    current = ['4']
    nav.current_map = lambda: current[0]
    return nav, current, grid


@pytest.mark.parametrize('initial_slam', ['kLoc:kTracking', 'kDefault'])
@pytest.mark.parametrize('id_first', [False, True])
@pytest.mark.parametrize('delay', [0.1, 13.0])
def test_factory_load_receipt_binds_identical_base_only_after_both_arrive(cross_map, monkeypatch, initial_slam, id_first, delay):
    nav, current, grid = cross_map
    nav.robot.latest[module.SLAM] = S(state_msg=initial_slam), 0.
    monkeypatch.setattr(module.time, 'time_ns', lambda: 15)
    factory_calls, phases = [], []
    elapsed = 0.

    def receive_base():
        nav.base_sample = grid, 20
        nav.robot.latest[module.GLOBAL_MAP] = grid, 0.

    def request(kind, service, configure=None):
        factory_calls.append(kind)
        assert not nav.binding.accepts(nav.identity, nav.expected, grid, nav.base_sample[1])
        if kind in ('SwitchCurMap', 'MMStartLocalization'):
            assert service == '/aimdk_5Fmsgs/srv/' + kind
            value = S()
            configure(value)
            assert value.map_id == '3'
        if kind == 'SwitchCurMap':
            assert nav.robot.latest[module.SLAM][0].state_msg == 'kDefault'
            if id_first:
                current[0] = '3'
            return S(header=S())
        if kind == 'LoadNaviMap' and not id_first:
            receive_base()
        return S(rlt_code=1, msg='ok')

    def spin(duration):
        nonlocal elapsed
        elapsed += duration
        if factory_calls == ['MMStopLocalization']:
            nav.robot.latest[module.SLAM] = S(state_msg='kDefault'), elapsed
        if 'MMStartLocalization' in factory_calls:
            phases.append(duration)
            assert nav.binding.read()['source_ns'] == 0
            nav.robot.latest[module.SLAM] = S(state_msg='kLoc:kInitializing'), elapsed
            if 'LoadNaviMap' in factory_calls and elapsed >= delay:
                if id_first:
                    receive_base()
                else:
                    current[0] = '3'

    nav.request, nav.robot.spin = request, spin
    nav.retire_corrections = lambda source: factory_calls.append(('retire', source))
    monkeypatch.setattr(module.time, 'monotonic', lambda: elapsed)
    nav.load_selected(verify_previous=True, await_binding=delay > 12.)
    stop = ['MMStopLocalization'] if initial_slam.startswith('kLoc:') else []
    assert factory_calls == stop + ['SwitchCurMap', 'MMStartLocalization', 'LoadNaviMap', ('retire', 10)]
    assert phases and elapsed >= delay
    assert nav.require_bound_base() == (grid, 20) and nav.robot.motion_frames == 0


@pytest.mark.parametrize('current_after_rejection, recovered_slam', [
    ('3', 'kDefault'), ('4', 'kDefault'), ('3', 'kLoc:kTracking'),
])
def test_boot_localize_loads_once_after_start_retry(cross_map, monkeypatch, current_after_rejection, recovered_slam):
    from lumina import t1_map_board as board

    nav, current, grid = cross_map
    monkeypatch.setattr(board, 'localization', lambda *args, **kwargs: nav)
    monkeypatch.setattr(board, 'verify_identity', lambda *args: None)
    nav.native.wait_idle = lambda **kwargs: None
    nav.robot.latest[module.SLAM] = S(state_msg='kDefault'), 0.
    calls = []
    spin = nav.robot.spin

    def fresh_slam(duration):
        spin(duration)
        mode = recovered_slam if 'MMStartLocalization' in calls else 'kDefault'
        nav.robot.latest[module.SLAM] = S(state_msg=mode), module.time.monotonic()

    def request(kind, service, configure):
        value = S(LOAD_ALL=1)
        configure(value)
        calls.append(kind)
        if kind == 'SwitchCurMap':
            current[0] = value.map_id
            return S(header=S())
        if kind == 'LoadNaviMap':
            if calls.count(kind) == 1:
                nav.base_sample = grid, 20
        elif kind == 'MMStartLocalization':
            if calls.count(kind) == 1:
                assert nav.binding.read()['source_ns'] == 0
                current[0] = current_after_rejection
                raise module.FactoryMapRequestRejected(kind, 'StartLocalization service failed')
            nav.robot.latest[module.SLAM] = S(state_msg='kLoc:kInitializing'), module.time.monotonic()
        return S(rlt_code=1, msg='ok')

    monkeypatch.setattr(module.time, 'time_ns', lambda: 30 if 'LoadNaviMap' in calls else 15)
    nav.robot.spin, nav.request = fresh_slam, request
    retired = []
    nav.retire_corrections = retired.append
    receipt = board.localize(S(boot_id=lambda: 'boot'), nav.identity, {}, boot=True)
    assert receipt == {'status': 'localizing', 'boot_id': 'boot', 'map_id': '3'}
    retry_switch = ['SwitchCurMap'] if current_after_rejection == '4' else []
    retry_start = ['MMStartLocalization'] if recovered_slam == 'kDefault' else []
    assert calls == ['SwitchCurMap', 'MMStartLocalization', *retry_switch, *retry_start, 'LoadNaviMap']
    assert retired == [10]
    assert nav.binding.read() == {'boot_id': 'boot', 'identity': {'map_id': '3', 'native_files': {}},
                                  'started_ns': 15, 'source_ns': 20}
    assert nav.require_bound_base() == (grid, 20)


def test_rejected_map_switch_preserves_previous_binding(cross_map):
    nav, current, _ = cross_map
    original = nav.binding.read()
    nav.robot.latest[module.SLAM] = S(state_msg='kDefault'), 0.
    calls = []

    def reject(kind, service, configure):
        value = S(LOAD_ALL=1)
        configure(value)
        calls.append((service, value.map_id))
        raise module.FactoryMapRequestRejected(kind, 'switch refused')

    nav.request = reject
    with pytest.raises(module.FactoryMapRequestRejected, match='switch refused') as error:
        nav.load_selected(verify_previous=True, restart_untracked=True)
    assert error.value.kind == 'SwitchCurMap'
    assert calls == [('/aimdk_5Fmsgs/srv/SwitchCurMap', '3')]
    assert current == ['4'] and nav.binding.read() == original


@pytest.mark.parametrize('mismatch', ['none', 'boot', 'map_id', 'native_files', 'timestamp', 'cells'])
def test_cross_map_never_commits_a_pre_start_pending_sample(cross_map, tmp_path, monkeypatch, mismatch):
    nav, current, grid = cross_map
    boot = 'previous-boot' if mismatch == 'boot' else 'boot'
    old_identity = dict(nav.identity)
    if mismatch == 'map_id':
        old_identity['map_id'] = '4'
    if mismatch == 'native_files':
        old_identity['native_files'] = {'grid': 'old-hash'}
    module.MapLoadBinding(tmp_path, boot).record(old_identity, 15)
    old_grid = S(**{**vars(grid), 'data': [0, 100]}) if mismatch == 'cells' else grid
    nav.base_sample = old_grid, 15 if mismatch == 'timestamp' else 20
    nav.robot.latest[module.SLAM] = S(state_msg='kDefault'), 0.
    monkeypatch.setattr(module.time, 'time_ns', lambda: 30)
    nav.retire_corrections = lambda source: None
    calls = []

    def request(kind, service, configure):
        value = S(LOAD_ALL=1)
        configure(value)
        calls.append(kind)
        if kind == 'SwitchCurMap':
            current[0] = value.map_id
            return S(header=S())
        if kind == 'LoadNaviMap':
            nav.base_sample = grid, 40
        if kind == 'MMStartLocalization':
            nav.robot.latest[module.SLAM] = S(state_msg='kLoc:kInitializing'), module.time.monotonic()
        return S(rlt_code=1, msg='ok')

    nav.request = request
    nav.load_selected()
    assert calls == ['SwitchCurMap', 'MMStartLocalization', 'LoadNaviMap']
    assert nav.binding.read()['started_ns'] == 30
    assert nav.require_bound_base() == (grid, 40)


@pytest.mark.parametrize('switching, auto_start, initial_slam', [
    (True, True, 'kLoc:kTracking'), (True, False, 'kDefault'),
    (False, False, 'kDefault'), (False, False, 'kLoc:kInitializing'),
])
def test_vslam_delayed_publication_precedes_final_navigation_base(
        cross_map, monkeypatch, switching, auto_start, initial_slam):
    nav, current, grid = cross_map
    if not switching:
        current[0] = '3'
        nav.binding.record(nav.identity, 1, 10)
    nav.robot.latest[module.SLAM] = S(state_msg=initial_slam), 0.
    clock = 0
    startup = None
    calls, publications, retired = [], [], []
    monkeypatch.setattr(module.time, 'time_ns', lambda: clock + 100)
    monkeypatch.setattr(module.time, 'monotonic', lambda: clock / 1e9)

    def publish(writer, source_ns):
        nav.base_sample = grid, source_ns
        publications.append((writer, nav.base_sample[1]))

    def spin(duration):
        nonlocal clock
        clock += round(duration * 1e9)
        if startup is not None:
            if clock >= startup + 843_000_000 and not any(w == 'aimrt_vslam' for w, _ in publications):
                publish('aimrt_vslam', startup + 843_000_000 + 100)
            if clock >= startup + 931_000_000:
                nav.robot.latest[module.SLAM] = S(state_msg='kLoc:kInitializing'), module.time.monotonic()

    def request(kind, service, configure=None):
        nonlocal clock, startup
        calls.append(kind)
        if kind == 'MMStopLocalization':
            nav.robot.latest[module.SLAM] = S(state_msg='kDefault'), module.time.monotonic()
        elif kind == 'SwitchCurMap':
            current[0] = '3'
            if auto_start:
                startup = clock
        elif kind == 'MMStartLocalization' and startup is None:
            startup = clock
        elif kind == 'LoadNaviMap':
            assert nav.robot.latest[module.SLAM][0].state_msg == 'kLoc:kInitializing'
            assert nav.binding.read()['source_ns'] == 0
            clock += 64_000_000
            publish('map_server', module.time.time_ns())
        return S(rlt_code=1, msg='ok')

    nav.robot.spin, nav.request, nav.retire_corrections = spin, request, retired.append
    nav.load_selected(restart_untracked=True)
    spin(1.)  # Both retained writers have finished even if the loader returned early.
    stop = ['MMStopLocalization'] if initial_slam.startswith('kLoc:') else []
    switch = ['SwitchCurMap'] if switching else []
    assert calls == stop + switch + ['MMStartLocalization', 'LoadNaviMap']
    assert [writer for writer, _ in publications] == ['aimrt_vslam', 'map_server']
    vslam, final = [stamp for _, stamp in publications]
    record = nav.binding.read()
    assert vslam < record['started_ns'] < final == record['source_ns']
    assert nav.require_bound_base() == (grid, final) and retired == [vslam]

    # Each Nav2 master acknowledges the grid only after applying it.
    raster = module.Geometry(2, 1, .05, 0., 0., 0.), module.np.zeros((1, 2), dtype=module.np.uint8)
    applied = {'global': vslam, 'local': vslam}
    nav.robot.node.get_clock = lambda: S(now=lambda: S(nanoseconds=final))
    nav.read_costmap = lambda scope, *, bound: (raster, final, applied[scope])
    for scope in ('global', 'local'):
        with pytest.raises(module.MapCostmapUnavailable, match=scope):
            nav.read_navigation_costmaps(local=True)
        applied[scope] = final
    assert set(nav.read_navigation_costmaps(local=True)) == {'global', 'local'}
    assert nav.robot.motion_frames == 0


@pytest.mark.parametrize('visible', ['map_server', 'aimrt_vslam'])
def test_explicit_same_map_load_repairs_old_binding_without_restarting(cross_map, monkeypatch, visible):
    from lumina import t1_map_board as board

    nav, current, grid = cross_map
    current[0] = '3'
    old, vslam = 1795941799827749965, 1795941800670745639
    started = vslam + 4 * 60 * 10**9
    final = started + 64_000_000
    nav.binding.record(nav.identity, 1795941799763466719, old)
    nav.base_sample = grid, old if visible == 'map_server' else vslam
    monkeypatch.setattr(module.time, 'time_ns', lambda: started)
    monkeypatch.setattr(board, 'localization', lambda *args, **kw: nav)
    monkeypatch.setattr(board, 'verify_identity', lambda *args: None)
    nav.native.wait_idle = lambda **kw: None
    nav.retire_corrections = lambda _: None
    calls = []

    def load(kind, service, configure):
        calls.append(kind)
        assert kind == 'LoadNaviMap'
        assert not nav.binding.accepts(nav.identity, nav.expected, grid, old)
        nav.base_sample = grid, final
        return S(rlt_code=1)

    nav.request = load
    assert board.localize(S(boot_id=lambda: 'boot'), nav.identity, {})['status'] == 'localizing'
    nav.load_selected()  # Normal navigation may reuse the newly confirmed generation.
    assert calls == ['LoadNaviMap'] and nav.require_bound_base() == (grid, final)
    assert nav.binding.read()['started_ns'] == started and nav.robot.motion_frames == 0


@pytest.mark.parametrize('missing', ['kLoc', 'map_server'])
@pytest.mark.parametrize('cancel', [True, False])
def test_incomplete_start_never_binds_vslam_publication(cross_map, monkeypatch, missing, cancel):
    nav, current, grid = cross_map
    current[0] = '3'
    nav.robot.latest[module.SLAM] = S(state_msg='kDefault'), 0.
    clock, calls = 1., []
    monkeypatch.setattr(module.time, 'time_ns', lambda: int(clock * 1e9))
    monkeypatch.setattr(module.time, 'monotonic', lambda: clock)
    nav.robot.cancelled = lambda: cancel and clock >= 3.
    nav.retire_corrections = lambda _: None

    def spin(duration):
        nonlocal clock
        clock += duration
        if clock >= 1.843:
            nav.base_sample = grid, 1_843_000_000
        if missing != 'kLoc' and clock >= 1.931:
            nav.robot.latest[module.SLAM] = S(state_msg='kLoc:kInitializing'), clock
        elif missing == 'kLoc':
            nav.robot.latest[module.SLAM] = S(state_msg='kLoc:kTracking'), 0.  # Pre-start state.

    def request(kind, service, configure):
        calls.append(kind)
        return S(rlt_code=1)

    nav.robot.spin, nav.request = spin, request
    error = InterruptedError if cancel else (RuntimeError if missing == 'kLoc' else module.MapCostmapUnavailable)
    with pytest.raises(error):
        nav.load_selected(await_binding=cancel)
    assert calls == ['MMStartLocalization'] + (['LoadNaviMap'] if missing == 'map_server' else [])
    assert nav.binding.read()['source_ns'] == nav.robot.motion_frames == 0


def test_board_can_retire_previous_map_without_preview_stream(controller, monkeypatch):
    import sys

    nav, _, _, _ = controller
    calls = []
    monkeypatch.setitem(sys.modules, 'nav_msgs.msg', S(OccupancyGrid=lambda: S(
        header=S(stamp=S()), info=S(width=0, height=0, map_load_time=S()), data=[])))
    monkeypatch.setitem(sys.modules, 'rclpy.duration', S(Duration=S))
    publisher = S(get_subscription_count=lambda: 1, publish=lambda packet: calls.append(packet),
                  wait_for_all_acked=lambda duration: calls.append(duration.seconds))
    node = nav.robot.node
    node.get_subscriptions_info_by_topic = lambda topic: [
        S(node_namespace='/local_costmap', node_name='local_costmap')]
    monkeypatch.setattr(module, 'keepout_publisher', lambda owner: publisher)
    nav.retire_corrections(23)
    packet, timeout = calls
    assert packet.header.frame_id == 'map'
    assert packet.info.map_load_time.nanosec == 23 and packet.info.width == 0 and not packet.data
    assert timeout > 0 and nav.retirement_publisher is publisher


def test_bootstrap_accepts_zero_stamped_unique_base_but_rejects_ambiguous_base(tmp_path, monkeypatch):
    saved = tmp_path / '3'
    other = tmp_path / '4'
    for root in (saved, other):
        root.mkdir()
        (root / 'metadata.json').write_text('{}')
    expected = {'map_path': str(saved), 'width': 2, 'height': 1, 'resolution': .05, 'origin': [0., 0., 0.]}
    identity = {'map_id': '3', 'native_files': {}}
    base = S(header=S(frame_id='map', stamp=S(sec=0, nanosec=0)), data=[100, 0],
             info=S(width=2, height=1, resolution=.05, origin=stamped_pose().pose))
    different = [0, 100]
    monkeypatch.setattr(module, 'read_factory_navigation_grid',
                        lambda path, **kw: {**expected, 'cells': different})
    binding = module.MapLoadBinding(tmp_path / 'board', 'boot')
    assert binding.accepts(identity, expected, base, 20)
    different[:] = base.data
    assert not binding.accepts(identity, expected, S(**vars(base)), 30)


@pytest.mark.parametrize('entry, scenario', [
    ('point', 'clear'), ('place', 'clear'), ('teaching', 'clear'),
    ('point', 'occupied'), ('place', 'reoccupied'), ('teaching', 'reoccupied'),
    ('point', 'unknown'), ('place', 'outside'), ('point', 'stale_then_clear'),
    ('point', 'cancel_during_stale'), ('place', 'local_clears'),
    ('point', 'old_master'), ('place', 'base_first'), ('teaching', 'id_first'),
    ('place', 'fallback_old_master'),
])
def test_effective_doorway_goal_through_normal_entries(tmp_path, monkeypatch, controller, entry, scenario):
    import json
    import sys
    from contextlib import nullcontext
    from pathlib import Path

    import t1_map_workbench as ui
    from t1_chat_task import ChatTask, LiveRobot
    from lumina import t1_map_board as board
    from lumina.t1_map_extension import PoseSample

    nav, requests, _, cancel = controller
    nav.map_id = '3'
    nav.current_map = lambda: nav.map_id
    archives = Path(__file__).resolve().parents[1] / 'data/maps/workbench/native'
    root = archives / '7ee6bfc3d854c2718549b198b41e4b2f620fb619407e79c5ef4fcfe0def62e54'
    if not root.is_dir():
        pytest.skip('requires the archived factory map 3')
    archived = module.read_factory_navigation_grid(root, include_cells=True)
    base_cells = archived.pop('cells')
    nav.expected = {**archived, 'map_path': str(root)}
    native_files = board.native_inventory(root)[0]
    nav.identity = {'map_id': '3', 'native_files': native_files}
    w, h, res = archived['width'], archived['height'], archived['resolution']
    gx, gy, _ = archived['origin']
    geometry = module.Geometry(w, h, res, *archived['origin'])
    origin = stamped_pose(gx, gy).pose
    base = S(header=S(frame_id='map', stamp=S(sec=0, nanosec=0)),
             info=S(width=w, height=h, resolution=res, origin=origin), data=base_cells.tolist())
    nav.robot.latest = {module.GLOBAL_MAP: (base, 0.)}
    nav.base_sample = base, 20
    nav.binding = module.MapLoadBinding(tmp_path / 'board', 'boot')
    nav.binding.record(nav.identity, 19, 20)
    if scenario == 'base_first':
        nav.binding.record(nav.identity, 9, 10)
    if scenario == 'id_first':
        nav.base_sample = base, 10
    assert base.data[261*w+200] == 100
    raw = module.np.zeros((h, w), dtype=module.np.uint8)
    local = raw.copy()
    raw[261, 200] = {'occupied': 254, 'unknown': 255}.get(scenario, 0)
    if scenario in ('local_clears', 'fallback_old_master'):
        local[:, 195] = 254
    local_reply_missing = [scenario == 'local_clears']
    stale = [scenario in ('stale_then_clear', 'cancel_during_stale')]
    target = {'x_m': gx-1. if scenario == 'outside' else .625, 'y_m': 3.375, 'yaw_rad': 0.6}
    pose = dict(stamp_ns=2_000_000_001, x=.1, y=3.375, yaw=.6, odom_x=.1, odom_y=3.375, odom_yaw=.6)
    nav.robot.node.get_clock = lambda: S(now=lambda: S(nanoseconds=2_100_000_000,
                                                     to_msg=lambda: S(sec=2, nanosec=100_000_000)))
    nav.localized_pose = lambda *, compare_loc_pose=True: pose.copy()
    nav.localization_snapshot = lambda sample=None: {'pose': sample}
    nav.configure_radius = lambda: {'radius_m': .25}
    nav.native.wait_idle = lambda **kw: None
    nav.native.goal_status = S(STATUS_SUCCEEDED=4, STATUS_ABORTED=6, STATUS_CANCELED=5)
    nav.native.controller = S(wait_for_server=lambda **kw: True)
    nav.native.path_request = lambda target, points, yaw: (target, points, yaw)
    nav.native.last_follow_detail = {}
    spin = nav.robot.spin
    waits, follows, planned = [], [], []

    def arrive():
        for key, value in zip(('x', 'y', 'yaw'), target.values()):
            pose[key] = pose['odom_'+key] = value
        pose['stamp_ns'] += 1

    def step(duration):
        spin(duration)
        if requests:
            arrive()
        if duration == .3:
            waits.append(duration)
            assert len(waits) <= 2
            if scenario in ('old_master', 'base_first', 'id_first', 'fallback_old_master'):
                assert not requests and not follows
            cancel[0] = scenario == 'cancel_during_stale'
            stale[0] = False
            nav.base_sample = base, 20
            nav.binding.record(nav.identity, 19, 20)
            if scenario != 'fallback_old_master' or len(waits) > 1:
                local.fill(0)

    def follow(request, **kwargs):
        follows.append(request)
        nav.robot.motion_frames += 1
        arrive()
        return 4

    def read(_service, name, _request):
        if name == '/is_path_valid':
            return S(is_valid=True)
        is_local = name.startswith('/local_')
        if is_local and waits and local_reply_missing[0]:
            local_reply_missing[0] = False
            assert not requests and not follows
            raise TimeoutError('local costmap reply delayed')
        assert name == module.bound_costmap_service('local' if is_local else 'global')
        data = local if is_local else raw
        applied = 20
        if (scenario == 'old_master' and not waits
                or scenario == 'fallback_old_master' and is_local and len(waits) == 1):
            applied = 10
            assert not requests and not follows
        header = S(frame_id='map', stamp=S(sec=1 if stale[0] else 2, nanosec=0))
        return S(map=S(header=header, metadata=S(size_x=w, size_y=h, resolution=res, origin=origin,
                       map_load_time=S(sec=0, nanosec=applied), update_time=S(sec=2, nanosec=0)),
                       data=data.ravel()))

    def send(request):
        planned.append(request.goal)
        path = S(header=S(frame_id='map'), poses=[stamped_pose(pose['x'], pose['y']), request.goal])
        result = S(done=lambda: True, result=lambda: S(status=4, result=S(path=path)))
        return S(done=lambda: True, result=lambda: S(accepted=True, get_result_async=lambda: result))

    def body(*_):
        if scenario == 'reoccupied':
            assert planned and not requests
            raw[261, 200] = 254
        return S(is_fallen=False, is_moving=False)

    nav.robot.spin, nav.native.follow, nav.costmap_request, nav.robot.fresh = step, follow, read, body
    planner = S(wait_for_server=lambda **kw: True, send_goal_async=send, destroy=lambda: None)
    monkeypatch.setitem(sys.modules, 'rclpy.action', S(ActionClient=lambda *args: planner))
    monkeypatch.setitem(sys.modules, 'nav2_msgs.action', S(ComputePathToPose=S(Goal=S)))
    monkeypatch.setitem(sys.modules, 'nav2_msgs.srv', S(IsPathValid=S(Request=S), GetCostmap=S(Request=S)))
    monkeypatch.setitem(sys.modules, 'rclpy', S(spin_until_future_complete=lambda *a, **kw: None))

    if entry == 'teaching':
        goal = nav.wait_for_navigation_data(lambda: nav.select_learned_stop(
            {'id': 'S1W1', 'required_passage': True, **target}, {}, preflight_nominal=False))
        assert goal == {'id': 'S1W1', 'required_passage': True, **target}

        def before_dispatch():
            body()
            nav.require_clear_learned_stop(goal)

        if scenario == 'reoccupied':
            with pytest.raises(module.LearnedStopOccupied):
                nav.navigate(goal, object(), before_dispatch=before_dispatch)
            assert not requests
        else:
            assert nav.navigate(goal, object(), before_dispatch=before_dispatch)['verified']
            if scenario == 'id_first':
                assert len(waits) == 1 and len(requests) == 1
    else:
        monkeypatch.setitem(sys.modules, 'fcntl', S(LOCK_EX=1, LOCK_NB=2, flock=lambda *args: None))
        monkeypatch.setattr(board, 'FactoryMapBackend', lambda **kw: nullcontext(S(boot_id=lambda: 'boot', observe=dict)))
        monkeypatch.setattr(board, 'localization', lambda *args, **kw: nav)
        commands, receipts = [], []

        def worker(command, **kwargs):
            commands.append(command[0])
            run = tmp_path / 'runs' / command[1]
            run.mkdir(parents=True)
            receipts.append(board.run_site_navigation(tmp_path, run, json.loads(command[-1]), {}))
            return {'status': 'launched'}

        link = ui.MapConnection()
        link.connection = S(brain=S(run=worker))
        row = {'id': 'ab'*16, 'artifact': 'map3', 'native_ready': True, 'experiment': False,
               'metadata': nav.identity}
        if entry == 'place':
            live = LiveRobot.__new__(LiveRobot)
            live.link = link
            link.connect = lambda: link.connection.brain
            live.pose = lambda *_: {'status': 'tracking', 'map_id': '3', 'boot_id': 'boot', 'pose': pose.copy()}
            state = {'goal': target, 'mode': 'live', 'status': 'ready'}
            ChatTask(state, row, live, tmp_path).dispatch()
        else:
            monkeypatch.setattr(ui, 'ACTIVE_NAVIGATION', tmp_path / 'active-navigation.json')
            view = ui.MapWorkbench.__new__(ui.MapWorkbench)
            view.row = view.watched = row
            view.build = None
            view.navigation_only = view.online = True
            view.grid_tool = S(get=lambda: "查看 / 导航")
            view.nav_run = view.check_connection = None
            view.pose, view.pose_at, view.boot_id = PoseSample(**pose), 0., 'boot'
            view.can_start_navigation = lambda: True
            view.draw = view.navigation_changed = view.update_navigation_controls = lambda: None
            view.nav_status = S(set=lambda _: None)
            view.display = geometry, 0., 0., 2., 2.
            u, v = geometry.pixel(target['x_m'], target['y_m'])
            view.pick(S(x=u*2, y=(h-v)*2))
            view.release_heading(S(x=u*2, y=(h-v)*2))
            view.run_navigation = lambda action, session, **kw: link.navigation_request(action, session=session, **kw)
            view.start_navigation()

        receipt, = receipts
        assert commands == ['site-navigate'] and receipt['goal'] == pytest.approx(target)
        if scenario in ('occupied', 'reoccupied', 'unknown', 'outside', 'cancel_during_stale'):
            expected = 'cancelled' if scenario == 'cancel_during_stale' else 'blocked'
            assert receipt['status'] == expected and not receipt['start_attempted']
            assert not requests and not follows
            assert len(planned) == int(scenario == 'reoccupied')
        else:
            assert receipt['status'] == 'arrived' and receipt['feedback']['goal_map'] == pytest.approx(target)
            assert len(requests) + len(follows) == 1
        if scenario == 'local_clears':
            assert follows and len(waits) == 2 and not raw.any()
            assert follows[0][1][-1] == pytest.approx((target['x_m'], target['y_m']))
            assert follows[0][2] == pytest.approx(target['yaw_rad'])


def test_prepare_loads_selected_map_then_localizes_and_reuses_it(controller,monkeypatch):
    nav,_,_,_=controller
    expected={'map_id':'owned-map','map_path':'/factory/owned-map','width':10,'height':20,
              'resolution':.05,'origin':[0.,0.,0.]}
    monkeypatch.setattr(module,'resolve_factory_map',lambda map_id:expected)
    nav.native.wait_idle=lambda:None
    nav.robot.latest={}
    active=['old-map']
    map_reads=[]
    nav.current_map=lambda: (map_reads.append(active[0]) or active[0])
    calls=[]
    def request(kind,service,configure=None):
        value=S(LOAD_ALL=0)
        if configure:
            configure(value)
        calls.append((kind,service,value))
        if kind=='LoadNaviMap':
            nav.robot.latest[module.GLOBAL_MAP]=(S(header=S(frame_id='map'),info=S(
                width=10,height=20,resolution=.05,origin=stamped_pose().pose)),0.)
        elif kind == 'SwitchCurMap':
            active[0]=value.map_id
            return S(header=S())
        elif kind == 'MMStopLocalization':
            nav.robot.latest[module.SLAM]=(S(state_msg='kDefault'), module.time.monotonic())
        elif kind == 'MMStartLocalization':
            nav.robot.latest[module.SLAM]=(S(state_msg='kLoc:kTracking'), module.time.monotonic())
        return S(rlt_code=1,msg='ok')
    nav.request=request
    assert nav.prepare()['status']=='localized'
    assert [(c[0],c[1]) for c in calls]==[('SwitchCurMap','/aimdk_5Fmsgs/srv/SwitchCurMap'),
        ('MMStartLocalization','/aimdk_5Fmsgs/srv/MMStartLocalization'),
        ('LoadNaviMap','/navi/loadmap')]
    assert calls[2][2].map_path=='/factory/owned-map'
    assert calls[0][2].map_id==calls[1][2].map_id=='owned-map'
    nav.prepare()
    assert len(calls)==3

    nav.robot.latest[module.SLAM]=(S(state_msg='kLoc:kInitializing'),0.)
    nav.load_selected(verify_previous=True, restart_untracked=True)
    assert [call[0] for call in calls[3:]] == ['MMStopLocalization', 'MMStartLocalization', 'LoadNaviMap']
    map_reads.clear()
    started=module.time.monotonic()
    nav.load_selected(verify_previous=True, restart_untracked=True)
    assert len(calls)==6
    assert map_reads==['owned-map']
    assert module.time.monotonic()==started


@pytest.mark.parametrize(('map_xy', 'age_ns', 'restart'), [
    ((90_088_007.56, 301_157_048.06), 10_000_000, True),
    ((90_088_007.56, 301_157_048.06), 2_000_000_000, False),
    ((12., 0.), 10_000_000, False),
])
def test_load_and_localize_restarts_only_fresh_unindexable_tracking(controller, monkeypatch, map_xy, age_ns, restart):
    import sys
    from lumina import t1_map_board as board

    nav, motion, *_ = controller
    nav.expected = {'map_path': '/factory/owned-map', 'width': 10, 'height': 20,
                    'resolution': .05, 'origin': [0., 0., 0.]}
    grid = S(header=S(frame_id='map'), info=S(width=10, height=20, resolution=.05, origin=stamped_pose().pose))
    nav.robot.latest = {module.GLOBAL_MAP: (grid, 0.), module.SLAM: (S(state_msg='kLoc:kTracking'), 0.)}
    nav.robot.node.get_clock = lambda: S(now=lambda: S(nanoseconds=1_000_000_000 + age_ns))
    nav.native.wait_idle = lambda **_: None
    del nav.localized_pose
    monkeypatch.setitem(sys.modules, 'rclpy.time', S(Time=lambda **_: None))
    monkeypatch.setitem(sys.modules, 'tf2_ros', S(TransformException=type('TransformException', (Exception,), {})))
    map_pose = stamped_pose(*map_xy)
    odom = stamped_pose(.04, -1.10)
    nav.native.tf = S(lookup_transform=lambda parent, child, stamp: S(
        header=map_pose.header,
        transform=S(translation=(map_pose if parent == 'map' else odom).pose.position,
                    rotation=map_pose.pose.orientation)))
    monkeypatch.setattr(board, 'localization', lambda *args, **kwargs: nav)
    monkeypatch.setattr(board, 'verify_identity', lambda *args: None)
    calls = []

    def request(kind, service, configure=None):
        value = S(LOAD_ALL=1)
        if configure is not None:
            configure(value)
        calls.append((kind, getattr(value, 'map_id', None)))
        if kind == 'MMStopLocalization':
            nav.robot.latest[module.SLAM] = S(state_msg='kDefault'), module.time.monotonic()
        if kind == 'MMStartLocalization':
            nav.robot.latest[module.SLAM] = S(state_msg='kLoc:kInitializing'), module.time.monotonic()
        return S(rlt_code=1, msg='ok')

    nav.request = request
    assert board.localize(S(boot_id=lambda: 'boot'), nav.identity, {})['status'] == 'localizing'
    expected = [('MMStopLocalization', None), ('MMStartLocalization', nav.map_id)] if restart else []
    assert calls == expected + [('LoadNaviMap', None)] and not motion


def test_site_task_preparation_checks_bound_revision_and_radius(controller, monkeypatch):
    nav, requests, _, _ = controller
    nav.identity = {'map_id': 'owned-map', 'version': 'a'*32, 'native_files': {'grid': 'a'}}
    expected = {'map_path': '/factory/owned-map', 'width': 10, 'height': 20, 'resolution': .05,
                'origin': [0., 0., 0.]}
    monkeypatch.setattr(module, 'resolve_factory_map', lambda _: expected)
    files = {'grid': 'b'}
    monkeypatch.setattr(module, 'native_inventory', lambda _: (files, {}))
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


@pytest.mark.parametrize(('boot', 'state_name', 'description', 'can_localize'), [
    (False, 'NAVI_STATE_INIT_FAIL', 'Initialization failed: missing map tf', True),
    (True, 'NAVI_STATE_INIT_FAIL', 'Initialization failed: missing map tf', True),
    (False, 'NAVI_STATE_INIT_FAIL', 'Initialization failed: missing odom', False),
    (False, 'NAVI_STATE_NAVIGATING', 'Initialization failed: missing map tf', False),
])
def test_site_map_can_start_unlocalized_saved_map(controller, monkeypatch, boot, state_name, description, can_localize):
    from lumina import t1_map_board as board
    from lumina.t1_native_navigation import FactoryNavigation

    nav, *_ = controller
    nav.expected = {'map_path': '/factory/owned-map', 'width': 10, 'height': 20,
                    'resolution': .05, 'origin': [0., 0., 0.]}
    odom = S(header=S(frame_id='odom', stamp=S(sec=1, nanosec=0)), child_frame_id='base_link')
    grid = S(header=S(frame_id='map'), info=S(width=10, height=20, resolution=.05, origin=stamped_pose().pose))
    nav.robot.latest = {module.SLAM: (S(state_msg='kDefault'), 0.), '/odom': (odom, 0.),
                        module.GLOBAL_MAP: (grid, 0.)}
    nav.robot.node.get_clock = lambda: S(now=lambda: S(nanoseconds=1_000_000_000))
    native = FactoryNavigation.__new__(FactoryNavigation)
    native.robot, native.state_type = nav.robot, nav.native.state_type
    native.state_type.NAVI_STATE_INIT_FAIL = 8
    native.state_type.NAVI_STATE_INITING = 1
    native.state_type.NAVI_STATE_LOW_POWER = 7
    native.latest = (S(state=getattr(native.state_type, state_name), description=description), 0.)
    nav.native = native
    native.request = lambda _: pytest.fail('unexpected navigation request')
    monkeypatch.setattr(board, 'localization', lambda *args, **options: nav)
    monkeypatch.setattr(board, 'verify_identity', lambda *args: None)
    requests = []

    def request(kind, service, configure):
        value = S(LOAD_ALL=1)
        configure(value)
        requests.append((kind, service, getattr(value, 'map_id', None)))
        if kind == 'MMStartLocalization':
            nav.robot.latest[module.SLAM] = S(state_msg='kLoc:kInitializing'), module.time.monotonic()
        return S(rlt_code=1, msg='ok')

    nav.request = request
    backend = S(boot_id=lambda: 'boot')
    with pytest.raises(RuntimeError, match=description):
        native.wait_idle()
    if can_localize:
        assert board.localize(backend, nav.identity, {}, boot=boot)['status'] == 'localizing'
        assert requests == [('MMStartLocalization', '/aimdk_5Fmsgs/srv/MMStartLocalization', nav.map_id),
                            ('LoadNaviMap', '/navi/loadmap', None)]
    else:
        with pytest.raises(RuntimeError, match=description):
            board.localize(backend, nav.identity, {}, boot=boot)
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
    monkeypatch.setattr(board, 'localization', lambda *args, **kw: mapped)
    monkeypatch.setattr(board, 'verify_identity', lambda *args: None)
    backend = S(boot_id=lambda: 'boot')
    if boot:
        assert board.localize(backend, identity, {}, boot=True)['status'] == 'localizing'
        assert len(calls) == 2
    else:
        with pytest.raises(module.FactoryMapRequestRejected):
            board.localize(backend, identity, {})
        assert len(calls) == 1
    assert all(call == {'verify_previous': True, 'restart_untracked': True, 'reload_base': True} for call in calls)


def test_global_navigation_uses_factory_receipt_during_application_tf_gap(controller):
    nav, requests, stopped, _ = controller
    goal = {"id": "site-turn", "x_m": 1., "y_m": 2., "yaw_rad": -math.pi/2}
    def localize(*, compare_loc_pose=True):
        if requests:
            raise module.LocalizationUnavailable("TF unavailable")
        return {"stamp_ns": 1}

    nav.localized_pose = localize
    result = nav.navigate(goal, object())
    assert [request.action for request in requests] == [0]
    assert result['factory_state'] == 'arrived' and result['stop_confirmed']
    assert len(stopped) == 1


def test_prepared_saved_route_uses_factory_start_without_application_tf(controller, monkeypatch):
    nav, _, _, _ = controller
    goal = {'id': 'door', 'x_m': 1.8, 'y_m': .9, 'yaw_rad': .4}
    path = [(.55, .9), (1.8, .9)]
    grid = module.Geometry(30, 30, .1, 0., 0., 0.)
    raster = grid, module.np.zeros((30, 30), dtype=module.np.uint8)
    snapshots = {'global': (raster, 1), 'local': (raster, 1)}
    nav.identity['native_files'] = {}
    nav.verify_factory_path = lambda *_args, **_kwargs: path
    nav.verify_path_clearance = lambda *_args, **_kwargs: snapshots
    monkeypatch.setattr(module, 'plan_clearance_route', lambda _grid, start, target, *_args, **_kwargs:
                        ([start, target], .5))
    nav.wait_localized_pose = lambda: pytest.fail('The factory-provided start already matches the absolute route')
    nav.native.wait_idle = lambda **_: None
    nav.native.controller = S(wait_for_server=lambda **_: True)
    nav.native.goal_status = S(STATUS_SUCCEEDED=4, STATUS_CANCELED=5, STATUS_ABORTED=6)
    nav.native.last_follow_detail = {}
    nav.native.path_request = lambda target, points, yaw: (points, yaw)
    sent = []
    nav.native.follow = lambda request, **_: sent.append(request) or 4
    nav.confirm_arrival = lambda _goal, feedback, *_: feedback
    result = nav.navigate(goal, learned_stop=True)
    points, yaw = sent[0]
    assert points[0] == path[0] and points[-1] == path[-1] and yaw == goal['yaw_rad']
    assert result['factory_state'] == 'arrived' and result['stop_confirmed']


@pytest.mark.parametrize('obstructed', [False, True])
def test_saved_checked_route_replans_only_when_current_grid_rejects_it(controller, monkeypatch, obstructed):
    nav, _, stopped, _ = controller
    start, target = (.55, .95), (1.85, .95)
    checked = [start, target]
    goal = {'id': 'door', 'x_m': target[0], 'y_m': target[1], 'yaw_rad': .4,
            'footprint_replan': True, 'footprint_preflight_path': checked}
    grid = module.Geometry(30, 30, .1, 0., 0., 0.)
    raw = module.np.zeros((30, 30), dtype=module.np.uint8)
    if obstructed:
        raw[9, 12] = 254
    raster = grid, raw
    snapshots = {'global': (raster, 1), 'local': (raster, 1)}
    nav.wait_localized_pose = lambda: {'x': start[0], 'y': start[1]}
    nav.read_navigation_costmaps = lambda **_: snapshots
    nav.native.wait_idle = lambda **_: None
    nav.native.controller = S(wait_for_server=lambda **_: True)
    nav.native.goal_status = S(STATUS_SUCCEEDED=4, STATUS_CANCELED=5, STATUS_ABORTED=6)
    nav.native.last_follow_detail = {}
    nav.native.path_request = lambda _target, points, _yaw: points
    sent = []
    nav.native.follow = lambda request, **_: sent.append(request) or 4
    nav.confirm_arrival = lambda _goal, feedback, *_: feedback
    planner = module.plan_clearance_route
    planned = []

    def record_plan(*args, **kwargs):
        planned.append(args[:3])
        return planner(*args, **kwargs)

    monkeypatch.setattr(module, 'plan_clearance_route', record_plan)
    result = nav.navigate(goal)
    (points,) = sent
    assert len(planned) == int(obstructed)
    assert (points != checked) == obstructed
    assert points[0] == start and points[-1] == target
    assert module.path_footprint_collision(raster, points, .25) is None
    assert result['factory_state'] == 'arrived' and len(stopped) == 1


def test_delayed_arrival_pose_keeps_the_confirmed_native_stop(controller):
    nav, requests, stopped, _ = controller
    goal = {'id': 'door', 'x_m': 1.8, 'y_m': .9, 'yaw_rad': .4}

    def pose():
        if module.time.monotonic() < 2.5:
            raise module.LocalizationUnavailable('application TF expired')
        return {'x': 1.8, 'y': .9, 'yaw': .4, 'stamp_ns': 3_000_000_000}

    nav.localized_pose = pose
    result = nav.navigate(goal)
    assert [request.action for request in requests] == [0]
    assert len(stopped) == 1 and result['stop_confirmed'] and result['verified']


def test_navigation_build_state_returns_on_first_latched_message(monkeypatch):
    from lumina.t1_teaching_map import FactoryMapBackend

    backend = FactoryMapBackend(latched_build_state=True)
    backend.node = object()
    backend.state = {}
    elapsed = [0.]
    monkeypatch.setattr(module.time, "monotonic", lambda: elapsed[0])

    def spin_once(node, *, timeout_sec):
        elapsed[0] += .01
        backend.state = {"stage": 1, "state": 1}

    backend.ros = S(spin_once=spin_once)
    assert backend.observe(until_state=True) == {"stage": 1, "state": 1}
    assert elapsed[0] == .01


def test_idle_checks_ready_state_without_spinning(controller):
    from lumina.t1_native_navigation import FactoryNavigation

    mapped, *_ = controller
    native = FactoryNavigation.__new__(FactoryNavigation)
    native.robot = mapped.robot
    native.state_type = mapped.native.state_type
    native.latest = (S(state=native.state_type.NAVI_STATE_IDLE), module.time.monotonic())
    native.robot.spin = lambda _: pytest.fail("added a fixed wait after a fresh factory idle state")
    native.wait_idle()


@pytest.mark.parametrize("reoccupied", [False, True])
def test_dispatch_checks_learned_stop_and_route_with_one_fresh_costmap_pair(controller, reoccupied):
    nav, *_ = controller
    nav.identity["native_files"] = {"test": "identity"}
    grid = module.Geometry(30, 30, .05, 0., 0., 0.)
    nav.expected = {"width": 30, "height": 30, "resolution": .05, "origin": [0., 0., 0.]}
    calls = []
    raw = module.np.zeros((30, 30), dtype=module.np.uint8)
    local = raw.copy()
    if reoccupied:
        local[20, 20] = 254
    nav.base_sample = (S(header=S(frame_id="map"),
                         info=S(width=30, height=30, resolution=.05, origin=stamped_pose().pose),
                         data=raw.flatten()), 1)
    snapshots = {"global": ((grid, raw), 2), "local": ((grid, local), 2)}
    nav.read_navigation_costmaps = lambda *, local: calls.append(local) or snapshots
    goal = {"x_m": 1.01, "y_m": 1.01}
    path = [(.5, .5), (goal["x_m"], goal["y_m"])]
    if reoccupied:
        with pytest.raises(module.LearnedStopOccupied):
            nav.verify_path_clearance(goal, path, learned_stop=True)
    else:
        assert nav.verify_path_clearance(goal, path, learned_stop=True) is snapshots
    assert calls == [True]


def test_dispatch_waits_for_new_still_feedback_only_when_the_original_sample_is_stale():
    from lumina.t1_visual_runtime import STATE, wait_for_navigation_body

    waits = []

    def fresh(topic, age):
        assert (topic, age) == (STATE, .35)
        raise RuntimeError('原厂反馈过期或缺失')

    robot = S(fresh=fresh, wait_until_still=lambda **options: waits.append(options))
    notes = []
    wait_for_navigation_body(robot, notes.append)
    assert waits == [{'factory_terminal': True, 'timeout': None}] and len(notes) == 1
    robot.fresh = lambda *_: S(is_fallen=False, is_moving=False)
    wait_for_navigation_body(robot, notes.append)
    assert len(waits) == 1
    robot.fresh = lambda *_: S(is_fallen=True, is_moving=False)
    with pytest.raises(RuntimeError, match='未停稳或姿态异常'):
        wait_for_navigation_body(robot, notes.append)
