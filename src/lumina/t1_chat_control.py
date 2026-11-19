"""Observe and execute one chat-selected waypoint, without calling a task model."""
import json
import math
import time
from pathlib import Path
from types import SimpleNamespace

import numpy as np

from .board_agent import _save_observation
from .teaching_session import write_json
from .t1_teaching_capture import session_path, cancellation_file
from .t1_native_navigation import FactoryNavigation, yaw_of
from .t1_local_grid import save_local_grid_view
from .t1_visual_runtime import Robot, STATE


def restore_origin(observation, boot_id):
    if observation.get('boot_id') != boot_id:
        raise ValueError('这张观察来自机器人上次启动，请重新观察')
    origin = observation.get('navigation_origin')
    if not isinstance(origin, dict) or origin.get('frame') != 'map':
        raise ValueError('这张观察没有对应的原厂导航位姿')
    translation, rotation = origin.get('translation'), origin.get('rotation')
    for values, fields in ((translation, {'x', 'y', 'z'}), (rotation, {'x', 'y', 'z', 'w'})):
        if (not isinstance(values, dict) or set(values) != fields
                or any(type(v) not in (int, float) or not math.isfinite(v) for v in values.values())):
            raise ValueError('观察位姿格式无效')
    return SimpleNamespace(translation=SimpleNamespace(**translation), rotation=SimpleNamespace(**rotation))


def capture_view(robot, navigation, run, boot_id, *, after_ns=0):
    path = run / 'rgbd.npz'
    robot.observe(path, after_ns=after_ns)
    with np.load(path, allow_pickle=False) as value:
        capture_ns = int(value['capture_ns'])
    _save_observation(path, run)
    origin = navigation.capture_origin(capture_ns, wait_seconds=1.)
    value = {'observation_id': run.name, 'capture_ns': capture_ns, 'boot_id': boot_id,
             'rgb': 'current-rgb.png', 'depth': 'current-depth.png', 'navigation_origin': None}
    if origin is not None:
        value['navigation_origin'] = {'frame': 'map',
            'translation': {key: float(getattr(origin.translation, key)) for key in ('x', 'y', 'z')},
            'rotation': {key: float(getattr(origin.rotation, key)) for key in ('x', 'y', 'z', 'w')}}
        value['pose_at_image'] = {'x_m': origin.translation.x, 'y_m': origin.translation.y,
                                  'yaw_rad': yaw_of(origin.rotation)}
    grid = navigation.decision_grid(capture_ns, origin)
    if grid:
        costs, pose, offset = grid
        value['local_grid'] = save_local_grid_view(run / 'current-local-grid.png', costs, pose)
        value['local_grid']['time_offset_from_rgb_ms'] = offset
    value['robot_state'] = None
    deadline = time.monotonic() + 1.
    while time.monotonic() < deadline:
        # Image encoding can age the last state callback. Receive the current
        # state instead of treating a serialization pause as missing telemetry.
        robot.spin(.02)
        try:
            state = robot.fresh(STATE)
        except RuntimeError:
            continue
        value['robot_state'] = {'moving': state.is_moving, 'fallen': state.is_fallen,
            'form': state.form_state.current_form, 'action': state.action_info.action_desc}
        break
    write_json(run / 'chat-observation.json', value)
    return value


def run_chat_command(workspace, run_id, intrinsics, *, source_id=None, parameters=None, reason=''):
    """A run ID is a once-only command ID. A lost reply never resends movement."""
    moving = parameters is not None
    if moving:
        if (set(parameters) != {'forward_m', 'left_m', 'yaw_rad'}
                or any(type(v) not in (int, float) or not math.isfinite(v) for v in parameters.values())):
            raise ValueError('移动目标需要有限的 forward_m、left_m、yaw_rad')
        if not source_id or not isinstance(reason, str) or not reason.strip():
            raise ValueError('移动目标必须绑定观察编号并记录本次目的')
    run = session_path(workspace, run_id)
    source = session_path(workspace, source_id) if moving else None
    run.parent.mkdir(parents=True, exist_ok=True)
    request = {'source_id': source_id, 'parameters': parameters, 'reason': reason,
               'decision_source': 'codex_chat', 'model_calls': 0}
    try:
        run.mkdir(exist_ok=False)
    except FileExistsError:
        prior = run / 'chat-request.json'
        if not prior.is_file() or json.loads(prior.read_bytes()) != request:
            raise ValueError('该命令编号已被使用，不能覆盖或改发动作')
        result = run / 'result.json'
        return json.loads(result.read_bytes()) if result.is_file() else {
            'status': 'running_or_outcome_unknown', 'run': str(run), 'motion_not_resent': True}
    write_json(run / 'chat-request.json', request)
    result = {'status': 'blocked', 'run': str(run), 'decision_source': 'codex_chat',
              'model_calls': 0, 'motion_commands_sent': False}
    robot = node = None
    lock = None
    initialized = False
    try:
        from fcntl import LOCK_EX, LOCK_NB, flock
        import rclpy
        boot_id = Path('/proc/sys/kernel/random/boot_id').read_text().strip()
        if moving:
            lock = (workspace / 'runs' / '.motion.lock').open('a')
            try:
                flock(lock, LOCK_EX | LOCK_NB)
            except BlockingIOError:
                raise RuntimeError('另一趟任务仍在运行，先停止该任务再由对话接管')
            observation = json.loads((source / 'chat-observation.json').read_bytes())
            if observation.get('observation_id') != source_id:
                raise ValueError('观察编号不匹配')
            origin = restore_origin(observation, boot_id)
            consumed = source / 'chat-observation-used.json'
            with consumed.open('x', encoding='utf-8') as stream:
                json.dump({'command_id': run_id}, stream)
        rclpy.init()
        initialized = True
        node = rclpy.create_node('lumina_chat_control', enable_rosout=False, start_parameter_services=False)
        robot = Robot(node, json.loads(Path(intrinsics).read_bytes()), moving, cancellation_file(run).exists)
        navigation = FactoryNavigation(robot)
        robot.spin(.4)
        if moving:
            before = run / 'before'
            before.mkdir()
            result['before'] = capture_view(robot, navigation, before, boot_id)
            state = result['before']['robot_state']
            if not state or state['fallen'] or state['moving']:
                raise RuntimeError('当前机身未停稳或姿态异常，没有发送本次移动')
            print(json.dumps({'event': 'chat_move', **request}, ensure_ascii=False), flush=True)
            feedback = navigation.navigate(parameters, observation['capture_ns'], origin)
            result['feedback'] = feedback
            write_json(run / 'motion-feedback.json', feedback)
            result['status'] = 'controller_finished' if feedback.get('verified') else 'waypoint_not_reached'
            result['task_completion'] = 'not_evaluated_chat_must_check_feedback_and_new_image'
            _, settled_ns = robot.wait_until_still()
            result['settled_ns'] = settled_ns
            result['observation'] = capture_view(robot, navigation, run, boot_id,
                after_ns=max(feedback.get('stopped_ns', 0), settled_ns))
        else:
            result['observation'] = capture_view(robot, navigation, run, boot_id)
            result['status'] = 'observed'
    except InterruptedError:
        result['status'] = 'cancelled'
        if robot:
            try:
                robot.wait_until_still(confirm_cancel=True)
                result['stop_confirmed'] = True
            except RuntimeError as error:
                result['stop_error'] = str(error)
    except (OSError, ValueError, RuntimeError, KeyError) as error:
        result.update(status='blocked', error=str(error))
    finally:
        if robot:
            result['motion_commands_sent'] = robot.motion_frames > 0
        if node:
            node.destroy_node()
        if initialized:
            rclpy.shutdown()
        if lock:
            lock.close()
    write_json(run / 'result.json', result)
    return result
