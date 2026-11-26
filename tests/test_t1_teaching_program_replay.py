"""Replay archived teaching through the workbench relay and board command without ROS."""
import json
import hashlib
from pathlib import Path
import queue
import shutil
import subprocess
import sys
import threading
import time
from types import SimpleNamespace
from zipfile import ZipFile

import pytest
import numpy as np
from PIL import Image

import teach_t1_board
import t1_agent
import t1_agent_remote
import t1_dialogue_relay
from learning_fixtures import learning_response
from test_t1_teaching_workflow import record_fixture
from t1_dialogue_remote import LiveRunBridge, LocalRun
from t1_workbench_status import view
from lumina import t1_camera_health, t1_map_navigation, t1_upper_peer, t1_visual_runtime
from lumina.t1_mapped_route import route_stages
from lumina.teaching_memory import export_memory, save_memory
from lumina.teaching_session import write_json


ROOT = Path(__file__).resolve().parents[1]
TAKEOUT = '20261122_171418_teaching_75f11e3d'
ELEVATOR = '20261111_142030_teaching_fadd0bac'
WOOD_CABINET = '20261124_210001_teaching_abcd1234'
RUN = '20261124_210000_teaching_abcd1234'
POSE = ('x_m', 'y_m', 'yaw_rad')
OPERATION_VIDEO = ROOT / 'runs' / '20261125_p2_p3_p5_operation_verification_001' / 'visual-inputs'
DOOR_RECORDING = (ROOT / 'runs' / '20261124_p2_p5_program_learning_001' / 'runs'
                  / '20261124_203500_teaching_6b82edc0')
OFFICE_CAPTURE = ROOT / 'runs' / '20261124_p1_p2_p3_p5_pyrua_office_001' / 'isaac72'
GENERATED = '20261124_205900_teaching_abcd1234'


def archived_visual_check(scenario):
    if scenario.startswith('operation_video_'):
        references = {'F90': DOOR_RECORDING / 'F10.png', 'F91': DOOR_RECORDING / 'F07.png',
                      'F92': DOOR_RECORDING / 'F09.png'}
        settings = {'region': [.43, .30, .90, .80], 'positive': ['F90'], 'negative': ['F91', 'F92']}
        frame = OPERATION_VIDEO / ('door-wider-video-frame.png' if scenario.endswith('open')
                                   else 'door-narrow-arm-extended.png')
        return references, settings, frame, 'door_open'
    references = {'F90': OFFICE_CAPTURE / 'arm-open-016/observation-02/onboard.png',
                  'F91': OFFICE_CAPTURE / 'arm-missing-001/observation-02/onboard.png'}
    settings = {'region': [.70, .49, .98, .70], 'positive': ['F90'], 'negative': ['F91'], 'color': True}
    frame = (OFFICE_CAPTURE / 'arm-closed-001/observation-02/onboard.png' if scenario.endswith('present')
             else OPERATION_VIDEO / 'printer-empty-video-frame.png')
    return references, settings, frame, 'blue_box_present'


def save_cabinet_demonstration(workspace, package):
    """Adapt measured Isaac teaching poses and images to the common replay envelope."""
    archive = ROOT / 'runs' / '20261124_p1_teaching_rgb_replay_001'
    receipt_path = archive / 'navdp-teach-door-001' / 'receipt.json'
    if not receipt_path.is_file():
        pytest.skip(f'缺少本机归档回执：{receipt_path.relative_to(ROOT)}')
    source = json.loads(receipt_path.read_bytes())
    stages = json.loads((archive / 'memory' / 'memory.json').read_bytes())['stages']
    frames, steps = [], []
    for index, stage in enumerate(stages, 1):
        frame = f'F{index:02d}'
        name = f'{frame}.png'
        with Image.open(archive / 'memory' / stage['image']) as image:
            image.save(package.parent / name)
        frames.append({'id': frame, 'file': name, 'offset_ms': round(stage['source_sim_s'] * 1000)})
        steps.append({'kind': 'navigation', 'action': stage['name'], 'target': stage['name'], 'evidence': [frame],
                      'success_condition': '实际同图导航回执确认到点', 'arrival_heading': '示教实测朝向',
                      'vln_instruction': stage['instruction'], 'factory_binding': None})
    samples = [{'pose': [x, y, yaw], 'offset_ms': round(seconds * 1000), 'segment': 0,
                'source_ns': round(seconds * 1e9) + 1}
               for seconds, x, y, _, yaw in source['base_samples_t_xyz_yaw']
               if seconds <= stages[-1]['source_sim_s']]
    identity = {'map_id': 'scene-n1-scene4-replay', 'frame': 'map',
                'version': hashlib.sha256(receipt_path.read_bytes()).hexdigest()}
    session = {'session_id': package.parent.name, 'frames': frames, 'navigation_mode': 'mapped',
               'teaching_map': {'map': identity, 'navigation_ready': True, 'source': 'selected_site_map'}}
    task = {'title': '穿过窄门到木柜旁', 'goal': steps[-1]['target'], 'steps': steps, 'uncertainties': []}
    route = {'schema_version': 2, 'map': identity, 'source': 'archived_isaac_measured_world_poses',
             'stages': route_stages(session, task, samples, tracked=True, semantic_stops=True)}
    (package.parent / 'session.json').write_text(json.dumps(session), encoding='utf-8')
    (package.parent / 'mapped-route.json').write_text(json.dumps(route), encoding='utf-8')
    program = {'schema_version': 1, 'cells': ['robo.navigate()' for _ in steps]}
    draft = {'schema_version': 1, 'session_id': package.parent.name, 'task': task, 'pyrua_program': program}
    cue = task['title']
    save_memory(workspace / 'data' / 'teaching' / 'memory.sqlite3', cue, draft,
                prepare=lambda version: export_memory(package, package.parent, cue, version, draft))
    return route


def learn_handoff_demonstration(workspace, package, monkeypatch):
    from lumina import t1_dialogue_model

    source = package.parent
    record_fixture(source)
    status = source / 'capture-status.json'
    write_json(status, {**json.loads(status.read_bytes()), 'status': 'captured'})
    sidecar = source / 'joint-sidecar.jsonl'
    sidecar.write_text(sidecar.read_text().replace('test_shoulder', 'FR_KNEE_Joint'), encoding='utf-8')
    site = {'map_id': 'generated-demo', 'frame': 'map', 'version': 'a' * 32,
            'native_files': {'grid.png': 'b' * 64}}
    write_json(source / 'teaching-site-map.json', {**site, 'boot_id': 'sample-boot'})
    start = (source / 'teaching-start').stat().st_mtime_ns
    with (source / 'timeline.jsonl').open('a', encoding='utf-8') as stream:
        for index in range(11):
            sample = {'stream': 'map_pose', 'source_ns': start + index * 300_000_000,
                      'segment': 0, 'pose': {'x': index / 10, 'y': 0., 'yaw': 0.}}
            stream.write(json.dumps(sample) + '\n')
    registry = workspace / 'data' / 'perception-models.json'
    registry.parent.mkdir()
    names = ('bag_supported', 'giver_released', 'departure_clear', 'bag_transferred')
    write_json(registry, {'handoff-fixture': {'port': 9000, 'timeout_s': 1, 'facts': dict(zip(names, names))}})
    cue = '交接巡检样本'

    def answer(stage, prompt, images, output, audit):
        packet = json.loads(prompt.task)
        assert stage == 'learning' and packet['site_map']['map_id'] == site['map_id']
        assert not packet['reusable_skill_examples']
        frames = packet['telemetry']['frames']
        arm_frame = next(row['id'] for row in frames[1:-2] if row['mc']['moving'] is False
                         and 'FR_KNEE_Joint' in row['joint_change']['ordered_joint_samples'])
        station = {'mode': 'adaptive', 'reason': '两次均由交接人靠近'}

        def step(kind, target, reference, **fields):
            return {'kind': kind, 'action': target, 'target': target, 'evidence': [reference],
                    'success_condition': f'已核验{target}', 'capability_id': None,
                    'vln_instruction': target if kind == 'navigation' else '',
                    'arrival_heading': '面向交接人' if kind == 'navigation' else None, **fields}

        def handoff(kind, target, reference, facts):
            return step('interaction', target, reference, handoff_kind=kind,
                        evidence_checks=[{'model': 'handoff-fixture', 'facts': dict.fromkeys(facts, True)}])

        return learning_response({'title': cue, 'goal': '到两处分别接袋和交付',
            'uncertainties': [], 'steps': [
                step('navigation', '到第一处', arm_frame, station_policy=station),
                step('operation', '伸臂到位', arm_frame, action_completion='tool_receipt',
                     action_block={'trigger': 'verified_map_stop', 'evidence': [arm_frame], 'actions': [
                         {'action': 'upper_pose', 'reason': '采用本次样本中的关节位置',
                          'parameters': {'targets': {'left_elbow': {'position_rad': .3}},
                                         'max_velocity_rad_s': .31}}]}),
                handoff('pickup', '接袋', frames[-2]['id'], names[:3]),
                step('navigation', '到第二处', frames[-1]['id'], station_policy=station),
                handoff('delivery', '交付', frames[-1]['id'], names[3:]),
            ], 'pyrua_program': {'schema_version': 1, 'cells': [
                'robo.navigate()', 'robo.learned_action()', 'robo.verify_evidence()',
                'robo.navigate()', 'robo.verify_evidence()']}}, prompt)

    run_id = '20261124_205800_teaching_abcd1234'
    started = []
    folder = workspace / 'runs' / f'dialogue_{run_id}'
    folder.mkdir()
    relay = LiveRunBridge(folder, run_id)
    brain = SimpleNamespace(run=lambda argv, **_: started.extend(argv) or {'status': 'launched'})
    relay._start(SimpleNamespace(brain=brain), {'operation': 'learn-session', 'run_id': run_id,
                'source_session_id': source.name, 'cue': cue, 'notes': ''})
    with monkeypatch.context() as patch:
        patch.setattr(t1_dialogue_model, 'DialogueModel', lambda _: answer)
        patch.setitem(sys.modules, 'fcntl', SimpleNamespace(LOCK_EX=1, LOCK_NB=2, flock=lambda *_: None))
        patch.setattr(sys, 'argv', ['t1_agent.py', '--workdir', str(workspace),
                                    *(arg for arg in started if arg != '--detach')])
        assert t1_agent.main() == 0
    learned = workspace / 'runs' / run_id
    result = json.loads((learned / 'result.json').read_bytes())
    assert result['status'] == 'learned'
    probe = subprocess.run([sys.executable, '-X', 'utf8', str(ROOT / 'tools' / 't1_agent.py'),
                            '--workdir', str(workspace), 'recall', cue], check=True,
                           capture_output=True, encoding='utf-8', timeout=10)
    recalled = json.loads(probe.stdout)
    assert recalled['version'] == result['version'] == 1
    assert recalled['draft']['pyrua_program'] == result['pyrua_program']
    return learned / 'task.zip', result


@pytest.mark.parametrize('scenario', ['takeout', 'reroute', 'cancel_at_pickup', 'cancel_at_delivery',
                                     'unverified_arm', 'hold_fault_return', 'operation_last', 'elevator', 'cabinet',
                                     'cancel_with_journal_error', 'hold_fault_pickup', 'delivery_stop_unconfirmed',
                                     'handoff_transient_moving', 'hold_fault_before_prompt', 'unverified_scene_outcome',
                                     'exact_station_occupied', 'board_perception', 'board_perception_exception',
                                     'board_perception_cleanup_error', 'board_perception_write_error',
                                     'board_perception_transport_retry', 'board_perception_known_branch',
                                     'confirmed_handoff_feedback_gap', 'action_evidence_write_error',
                                     'operation_feedback_open', 'operation_feedback_closed',
                                     'operation_feedback_unknown_then_open', 'operation_feedback_closed_branch',
                                     'operation_video_open', 'operation_video_narrow',
                                     'inspection_video_present', 'inspection_video_missing',
                                     'generated_ready', 'generated_unknown_then_ready', 'generated_unknown',
                                     'generated_delivery_mismatch', 'generated_arm_unverified'])
def test_archived_task_through_normal_workbench_entry(tmp_path, monkeypatch, scenario):
    session = {'elevator': ELEVATOR, 'cabinet': WOOD_CABINET}.get(scenario, TAKEOUT)
    generated = scenario.startswith('generated_')
    if generated:
        session = GENERATED
    original = ROOT / 'runs' / f'board_{session}' / 'task.zip'
    if not generated and scenario != 'cabinet' and not original.is_file():
        pytest.skip(f'缺少本机归档任务包：{original.relative_to(ROOT)}')
    package = tmp_path / 'runs' / session / 'task.zip'
    package.parent.mkdir(parents=True)
    video_scenario = scenario.startswith(('operation_video_', 'inspection_video_'))
    if video_scenario:
        references, settings, live_frame, fact = archived_visual_check(scenario)
        for frame in (*references.values(), live_frame):
            if not frame.is_file():
                pytest.skip(f'缺少本机归档画面：{frame.relative_to(ROOT)}')
    if generated:
        package, learning_result = learn_handoff_demonstration(tmp_path, package, monkeypatch)
        session = package.parent.name
    elif scenario == 'cabinet':
        save_cabinet_demonstration(tmp_path, package)
    elif (scenario in ('elevator', 'operation_last', 'unverified_scene_outcome') or video_scenario
          or scenario.startswith('operation_feedback_')
          or scenario.startswith('board_perception') and scenario != 'board_perception_transport_retry'):
        with ZipFile(original) as archive, ZipFile(package, 'w') as derived:
            task = json.loads(archive.read('task.json'))
            if scenario == 'elevator':
                cells = ["robo.pause('原示教没有可信同图定位，无法自主到电梯门。')" for _ in task['task']['steps']]
            elif scenario.startswith('board_perception'):
                cells = ['robo.navigate()', 'robo.learned_action()', 'robo.verify_evidence()',
                         'robo.navigate()', 'robo.verify_evidence()']
                task['task']['steps'][2]['evidence_checks'] = [
                    {'model': 'handoff-s-v1', 'facts': {'bag_supported': True, 'giver_released': True}},
                    {'model': 'departure-region-v1', 'facts': {'departure_clear': True}},
                ]
                task['task']['steps'][4]['evidence_checks'] = [
                    {'model': 'receiver-transfer-v1', 'facts': {'bag_transferred': True}},
                ]
                if scenario == 'board_perception_known_branch':
                    task['task']['steps'].insert(3, {
                        'kind': 'interaction', 'action': '核对会议室是否开门', 'target': '会议室门',
                        'success_condition': '已判明门的状态，关门时沿后续路线带袋返回',
                        'evidence_checks': [{'model': 'door-v1', 'facts': {'door_open': True}}],
                    })
                    task['mapped_route']['stages'][1]['step'] = 5
                    cells.insert(3, "door_open = robo.fact('door_open')\nif door_open == False:\n"
                                    "    robo.advance('门已关，按保存的路线带袋返回')\n"
                                    "else:\n    robo.verify_evidence()")
            else:
                task['task']['steps'] = task['task']['steps'][:2]
                task['mapped_route']['stages'] = task['mapped_route']['stages'][:1]
                cells = ['robo.navigate()', 'robo.learned_action()']
                if scenario == 'unverified_scene_outcome':
                    task['task']['steps'][1]['success_condition'] = '门已推开且可通过'
                if scenario.startswith('operation_feedback_'):
                    task['task']['steps'][1].update(target='会议室门', success_condition='门已打开',
                        after_action={'evidence_checks': [{'model': 'door-v1', 'facts': {'door_open': True}}]})
                    if scenario == 'operation_feedback_closed_branch':
                        task['task']['steps'][1]['after_action']['cell'] = (
                            "opened = robo.fact('door_open')\n"
                            "if opened == False:\n    robo.pause('门仍关闭，终止过门步骤')\n"
                            "else:\n    robo.verify_evidence()")
                if video_scenario:
                    check = {'model': 'visual-reference', 'facts': {fact: True}, 'settings': settings}
                    if scenario.startswith('operation_video_'):
                        task['task']['steps'][1].update(target='示教门扇',
                            success_condition='门扇打开至示教开口', after_action={'evidence_checks': [check]})
                    else:
                        task['task']['steps'][1] = {'kind': 'interaction', 'action': '检查蓝盒',
                            'target': '打印机顶部的蓝盒', 'success_condition': '已核对盒子是否在打印机顶',
                            'evidence_checks': [check]}
                        cells[1] = ("present = robo.fact('blue_box_present')\n"
                                    "if present == False:\n    robo.advance('打印机顶部未见蓝盒')\n"
                                    "else:\n    robo.verify_evidence()")
            task['pyrua_program'] = {'schema_version': 1, 'cells': cells}
            for name in archive.namelist():
                derived.writestr(name, json.dumps(task, ensure_ascii=False) if name == 'task.json' else archive.read(name))
            if video_scenario:
                for reference, frame_path in references.items():
                    derived.write(frame_path, f'frames/{reference}.png')
    else:
        shutil.copyfile(original, package)
    with ZipFile(package) as archive:
        task = json.loads(archive.read('task.json'))
    run = tmp_path / 'runs' / RUN
    source = LocalRun(run)
    issued, navigation, confirmations, spoken, upper = [], [], [], [], []
    holding = False
    run_ready = threading.Event()
    occupied_once = False
    temporary_moving = False
    model_requests = []
    perception_steps = []
    upper_dispatch_ns = None
    report_hold_fault = None

    class Brain:
        release = str(ROOT)

        def run(self, argv, **_):
            issued.extend(argv)
            return {'status': 'launched'}

    source.brain = Brain()
    windows = tmp_path / 'runs' / f'dialogue_{RUN}'
    bridge = LiveRunBridge(windows, RUN)
    monkeypatch.setattr(bridge, '_board', lambda: source)

    def launch(folder, run_id, command, entry):
        assert (folder, run_id) == (windows, RUN)
        return bridge.run(command)

    monkeypatch.setattr(t1_dialogue_relay, 'relay_request', launch)
    monkeypatch.setattr(t1_agent_remote, 'ROOT', tmp_path)
    active = tmp_path / 'active.json'
    monkeypatch.setattr(t1_agent_remote, 'ACTIVE', active)
    monkeypatch.setattr(teach_t1_board, 'ACTIVE', active)
    monkeypatch.setattr(teach_t1_board, 'RESTORE', tmp_path / 'restore.json')
    monkeypatch.setattr(teach_t1_board, 'new_session_id', lambda: RUN)
    monkeypatch.setattr(teach_t1_board.messagebox, 'askokcancel', lambda *_: True)
    workbench = teach_t1_board.BoardWorkbench.__new__(teach_t1_board.BoardWorkbench)
    workbench.restored = (None if scenario == 'cabinet' else
                          {'task_session': session, 'result': learning_result if generated else task})
    if scenario == 'reroute':
        identity = {key: task['mapped_route']['map'][key] for key in ('map_id', 'version')}
        via = {'name': '返程门外', 'map_point_id': 'outside-replay', 'x_m': .368323, 'y_m': 3.190524,
               'yaw_rad': -2.410628}
        via2 = {'name': '返程室内通道', 'map_point_id': 'inner-replay', 'x_m': -.325, 'y_m': 1.425, 'yaw_rad': -1.6}
        room = {'name': '会议室（离线样本）', 'landmark_id': 'meeting-replay', 'x_m': -.7, 'y_m': .66, 'yaw_rad': -.6}
        workbench.route_options = (session, {'map': identity, 'stages': {
            '4': {'via': [via, via2], 'destination': room}}})
    workbench.status = SimpleNamespace(set=lambda _: None)
    workbench.listen = SimpleNamespace(get=lambda: False)
    workbench.need_cue = lambda: task['cue']
    workbench.events = queue.Queue()
    launches = []
    workbench.launch = lambda job, callback, **options: launches.append(callback())

    class Upper:
        started = False

        def __init__(self, *_):
            pass

        def warmup(self):
            pass

        def watch_hold(self, on_fault):
            nonlocal report_hold_fault
            report_hold_fault = on_fault
            return lambda: None

        def exchange(self, operation, **data):
            nonlocal holding, upper_dispatch_ns
            upper.append(operation)
            if operation == 'dispatch':
                assert data['tool'] == 'upper_pose'
                assert data['parameters'] == task['task']['steps'][1]['action_block']['actions'][0]['parameters']
                holding = self.started = True
                upper_dispatch_ns = time.time_ns()
                verified = scenario not in ('unverified_arm', 'generated_arm_unverified')
                return {'verified': verified, 'holding': True, 'target_reached': verified, 'hold_verified': verified,
                        'control_status': 'verified' if verified else 'unverified', 'motion_frames': 285}
            if operation == 'observe':
                if scenario == 'hold_fault_before_prompt' and holding:
                    holding = False
                    return {'upper_hold': {'holding': False, 'fault': '运控首笔读回报告持位中断'}}
                return {'upper_hold': {'holding': holding}}
            holding = False
            stopped = scenario != 'delivery_stop_unconfirmed'
            return {'status': 'cancelled' if stopped else 'stop_unconfirmed', 'stop_confirmed': stopped, 'motion_frames': 285,
                    'stopped_ns': time.time_ns(), 'upper_release': {'released': True, 'mode': 'BIPED_LOCOMOTION_WBC'}}

    class Robot:
        def __init__(self, node, profile, execute, cancelled):
            assert execute
            self.cancelled = cancelled
            self.motion_frames = 0
            run_ready.set()

        def spin(self, seconds):
            time.sleep(min(seconds, .005))

        def subscribe(self, *args, **kwargs):
            pass

        def fresh(self, *args, **kwargs):
            nonlocal temporary_moving
            moving = ((scenario == 'handoff_transient_moving' and holding
                       or scenario == 'confirmed_handoff_feedback_gap' and bool(confirmations) and holding)
                      and not temporary_moving)
            temporary_moving |= moving
            return SimpleNamespace(is_moving=moving, is_fallen=False, form_state=SimpleNamespace(current_form=2),
                                   action_info=SimpleNamespace(action_desc='BIPED_CUSTOM_UPPER'))

        def pose(self):
            return 0., 0., 0.

        def observe(self, path, *, after_ns, **_):
            np.savez(path, rgb=np.zeros((60, 80, 3), np.uint8), depth_m=np.ones((60, 80), np.float32),
                     capture_ns=max(time.time_ns(), after_ns + 1))

        def wait_until_still(self, **_):
            return (0., 0., 0.), time.time_ns()

        def handoff_camera(self, output, capture_ns):
            return None

        def observe_operation_rgb(self, after_ns):
            assert video_scenario
            if scenario.startswith('operation_video_'):
                assert upper.count('dispatch') == 1 and upper_dispatch_ns < after_ns
            else:
                assert upper.count('dispatch') == 0
            with Image.open(live_frame) as frame:
                return np.asarray(frame.convert('RGB')), time.time_ns()

        def close_background_feedback(self):
            if scenario == 'board_perception_cleanup_error':
                raise RuntimeError('回放注入：原厂反馈线程关闭失败')

    class FactoryNavigation:
        def __init__(self, robot, **_):
            self.robot = robot

        def wait_idle(self, **_):
            pass

        def capture_origin(self, *_args, **_kwargs):
            return None

        decision_grid = capture_origin

        def decision_radius(self):
            return .25

    class MapNavigation:
        wait_for_navigation_data = t1_map_navigation.MapNavigation.wait_for_navigation_data

        def __init__(self, native, identity, **_):
            self.map_id = identity['map_id']
            self.robot = native.robot

        def prepare(self, *, absolute_goal=False):
            assert absolute_goal is (scenario != 'cabinet')
            return {'map_id': self.map_id, 'status': 'localized'}

        def current_map(self):
            return self.map_id

        def localized_pose(self):
            return {'x': 0., 'y': 0., 'yaw': 0., 'stamp_ns': time.time_ns()}

        def wait_localized_pose(self, *, after_ns):
            data = self.localized_pose()
            return {**data, 'stamp_ns': max(data['stamp_ns'], after_ns + 1)}

        def require_bound_base(self):
            pass

        def select_learned_stop(self, goal, *_args, **options):
            nonlocal occupied_once
            if generated:
                assert options['accept_footprint_path'] and options['choose_stop'] is None
                assert not options['preflight_nominal'] and not goal.get('exact_station')
            if scenario == 'exact_station_occupied' and goal['id'] == 'S1W1' and not occupied_once:
                assert goal['exact_station'] is True
                occupied_once = True
                raise t1_map_navigation.LearnedStopOccupied('门外原交接站位暂时占用')
            if scenario == 'reroute' and goal['id'] == 'S4V1' and not occupied_once:
                occupied_once = True
                raise t1_map_navigation.LearnedStopOccupied('必经点暂时挡路')
            return goal

        def navigate(self, goal, _origin, *, before_dispatch=None, **_):
            nonlocal holding
            if generated:
                assert goal['follow_checked_path'] is True
            if before_dispatch:
                before_dispatch()
            navigation.append({'id': goal['id'], 'holding': holding, 'pose': {key: goal[key] for key in POSE}})
            self.robot.motion_frames += 1
            if scenario == 'hold_fault_return' and goal['id'] == 'S4T1':
                holding = False
                report_hold_fault('运控已确认持位发帧故障')
                assert self.robot.cancelled()
                return {'tool': 'navigate_to_stop', 'verified': False, 'stop_confirmed': True,
                        'factory_state': 'cancelled', 'map_id': self.map_id, 'waypoint_id': goal['id'],
                        'stopped_ns': time.time_ns()}
            return {'tool': 'navigate_to_stop', 'verified': True, 'stop_confirmed': True,
                    'factory_state': 'arrived', 'map_id': self.map_id, 'waypoint_id': goal['id'],
                    'goal_map': navigation[-1]['pose'], 'stopped_ns': time.time_ns(),
                    'position_error_m': .025, 'heading_error_rad': .015}

    def speak(_self, text, *, wait_for_completion):
        assert not wait_for_completion and holding
        spoken.append(text)
        return {'accepted': True, 'verified': False}

    rclpy = SimpleNamespace(init=lambda: None, shutdown=lambda: None,
        create_node=lambda *a, **kw: SimpleNamespace(
            destroy_node=lambda: None, get_service_names_and_types=dict, get_topic_names_and_types=dict,
            get_clock=lambda: SimpleNamespace(now=lambda: SimpleNamespace(nanoseconds=time.time_ns()))))
    monkeypatch.setitem(sys.modules, 'rclpy', rclpy)
    monkeypatch.setitem(sys.modules, 'rclpy.qos', SimpleNamespace(qos_profile_sensor_data=None))
    monkeypatch.setitem(sys.modules, 'fcntl', SimpleNamespace(LOCK_EX=1, LOCK_NB=2, flock=lambda *_: None))
    monkeypatch.setattr(t1_camera_health, 'ensure_camera', lambda *a, **kw: {'status': 'ready'})
    monkeypatch.setattr(t1_visual_runtime, 'Robot', Robot)
    monkeypatch.setattr(t1_visual_runtime, 'FactoryNavigation', FactoryNavigation)
    monkeypatch.setattr(t1_visual_runtime.FactoryTools, 'speak', speak)
    monkeypatch.setattr(t1_map_navigation, 'MapNavigation', MapNavigation)
    monkeypatch.setattr(t1_upper_peer, 'UpperPeer', Upper)
    if generated:
        def observe_handoff(_port, request, _timeout):
            step = request['step']
            assert step in (3, 5) and holding and upper.count('dispatch') == 1
            stamp = time.time_ns()
            if perception_steps:
                assert request['after_ns'] > perception_steps[-1][1]
            perception_steps.append((step, stamp))
            values = dict.fromkeys(request['facts'], True)
            if step == 3 and (scenario == 'generated_unknown' or
                              scenario == 'generated_unknown_then_ready' and len(perception_steps) == 1):
                values['bag_supported'] = None
            if step == 5 and scenario == 'generated_delivery_mismatch':
                values['bag_transferred'] = False
            return {'request_id': request['request_id'], 'model': request['model'],
                    'capture_ns': stamp, 'facts': values}

        provider = t1_visual_runtime.ProgramPerception
        monkeypatch.setattr(t1_visual_runtime, 'ProgramPerception',
                            lambda workspace: provider(workspace, endpoint=observe_handoff))
    if scenario.startswith('operation_feedback_'):
        def observe_result(_self, checks, *, run_id, step, target, after_ns, now_ns, cancelled,
                           coherent, retry_transient):
            assert target == '会议室门' and checks[0]['facts'] == {'door_open': True}
            assert upper.count('dispatch') == 1 and upper_dispatch_ns <= after_ns <= now_ns()
            assert run_id == RUN and step == 2 and not cancelled() and retry_transient
            perception_steps.append(step)
            if scenario == 'operation_feedback_unknown_then_open' and len(perception_steps) == 1:
                return {'verified': False, 'status': 'unknown', 'facts': {'door_open': None}, 'receipts': []}
            opened = not scenario.startswith('operation_feedback_closed')
            return {'verified': opened, 'status': 'verified' if opened else 'mismatch',
                    'facts': {'door_open': opened}, 'evidence_ns': now_ns(), 'receipts': []}

        monkeypatch.setattr(t1_visual_runtime.ProgramPerception, 'check', observe_result)
    if scenario == 'board_perception_transport_retry':
        registry = tmp_path / 'data' / 'perception-models.json'
        registry.parent.mkdir(parents=True, exist_ok=True)
        registry.write_text(json.dumps({model: {'port': 35115, 'timeout_s': 2} for model in
            ('handoff-s-v1', 'departure-region-v1', 'receiver-transfer-v1')}), encoding='utf-8')
    if scenario == 'board_perception_known_branch':
        from lumina.teaching_session import write_json
        config = json.loads(t1_visual_runtime.TASK_EXECUTION_CONFIG.read_bytes())
        config[TAKEOUT]['handoff_kinds'] = {'3': 'pickup', '6': 'delivery'}
        settings = tmp_path / 'task-execution.json'
        write_json(settings, config)
        monkeypatch.setattr(t1_visual_runtime, 'TASK_EXECUTION_CONFIG', settings)
    if scenario.startswith('board_perception'):
        original_check = t1_visual_runtime.ProgramPerception.check

        def perception_check(_self, checks, *, run_id, step, target, after_ns, now_ns, cancelled,
                             coherent, retry_transient):
            assert run_id == RUN and holding and after_ns <= now_ns() and not cancelled()
            assert coherent is (not (scenario == 'board_perception_known_branch' and step == 4))
            assert retry_transient
            perception_steps.append(step)
            if scenario == 'board_perception_known_branch' and step == 4:
                return {'verified': False, 'status': 'mismatch', 'facts': {'door_open': False}, 'receipts': []}
            if scenario == 'board_perception_transport_retry':
                from http.server import BaseHTTPRequestHandler, HTTPServer

                requests = []

                class Handler(BaseHTTPRequestHandler):
                    def do_POST(self):
                        packet = json.loads(self.rfile.read(int(self.headers['Content-Length'])))
                        requests.append(packet)
                        facts = next(check['facts'] for check in checks if check['model'] == packet['model'])
                        response = json.dumps({'request_id': packet['request_id'], 'model': packet['model'],
                                               'capture_ns': after_ns, 'facts': facts}).encode()
                        self.send_response(200)
                        self.send_header('Content-Length', str(len(response)))
                        self.end_headers()
                        self.wfile.write(response[:6] if step == 3 and len(requests) == 1 else response)
                        self.close_connection = True

                    def log_message(self, *_):
                        pass

                with HTTPServer(('127.0.0.1', 0), Handler) as server:
                    _self.installed.parent.mkdir(parents=True, exist_ok=True)
                    _self.installed.write_text(json.dumps({
                        check['model']: {'port': server.server_port, 'timeout_s': 2} for check in checks
                    }), encoding='utf-8')
                    serving = threading.Thread(target=lambda: [server.handle_request()
                        for _ in range(len(checks) + int(step == 3))], daemon=True)
                    serving.start()
                    result = original_check(_self, checks, run_id=run_id, step=step, target=target,
                                            after_ns=after_ns, now_ns=now_ns, cancelled=cancelled,
                                            coherent=coherent, retry_transient=retry_transient)
                    serving.join(2)
                if step == 3:
                    assert len(requests) == 3 and requests[0] == requests[2]
                    assert result['receipts'][0]['previous_error']['retryable']
                return result
            ok = scenario != 'board_perception_exception' or step != 3
            return {'verified': ok, 'receipts': [
                {'model': check['model'], 'facts': check['facts'] if ok else {}, 'verified': ok} for check in checks]}

        monkeypatch.setattr(t1_visual_runtime.ProgramPerception, 'check', perception_check)
    if scenario == 'board_perception_write_error':
        original = t1_visual_runtime.write_json

        def fail_evidence(path, value):
            if path.name == 'perception-evidence.json' and len(perception_steps) == 1:
                raise OSError('回放注入：单次视觉回执写入失败')
            return original(path, value)

        monkeypatch.setattr(t1_visual_runtime, 'write_json', fail_evidence)
    if scenario == 'action_evidence_write_error':
        from lumina import t1_execution_evidence

        save_evidence = t1_execution_evidence.write_json
        injected = False

        def fail_action_receipt(path, value):
            nonlocal injected
            if path.name == 'execution-evidence.json' and not injected and any(
                    row['action'] == 'upper_pose' and row['status'] == 'receipt_received'
                    for row in value['executed']):
                injected = True
                raise OSError('回放注入：动作回执首次写入失败')
            save_evidence(path, value)

        monkeypatch.setattr(t1_execution_evidence, 'write_json', fail_action_receipt)
    if scenario == 'cancel_with_journal_error':
        from lumina import t1_execution_evidence
        from lumina.t1_teaching_capture import cancellation_file

        original_write = t1_execution_evidence.write_json

        def unavailable_journal(path, value):
            if path.name == 'working-memory.json' and cancellation_file(run).is_file():
                raise PermissionError('回放注入：工作记忆文件无法写入')
            original_write(path, value)

        monkeypatch.setattr(t1_execution_evidence, 'write_json', unavailable_journal)

    workbench.run(execute=True)
    assert launches[0]['status'] == 'program_started'
    monkeypatch.setattr(sys, 'argv', ['t1_agent.py', '--workdir', str(tmp_path), *(
        arg for arg in issued if arg != '--detach')])
    worker = threading.Thread(target=t1_agent.main, daemon=True)
    worker.start()
    assert run_ready.wait(2)

    deadline = time.monotonic() + 6
    while worker.is_alive() and time.monotonic() < deadline:
        progress = view(windows)
        if progress['status'] == '等待对话判断':
            model_requests.append(progress)
            if scenario == 'operation_feedback_unknown_then_open' and len(model_requests) == 1:
                packet = json.loads((windows / 'dialogue-progress.json').read_bytes())
                assert packet['stage'] == 'perception-exception' and upper.count('dispatch') == 1
                assert bridge.run({'action': 'reply', 'request_id': packet['request_id'],
                                   'response': {'action': 'observe_again', 'reason': '同一站位补取门状态'}})['status'] == 'submitted'
                continue
            if scenario == 'board_perception_exception':
                packet = json.loads((windows / 'dialogue-progress.json').read_bytes())
                assert packet['stage'] == 'perception-exception' and not confirmations
                assert [row['id'] for row in navigation] == ['S1T1', 'S1T2', 'S1T3', 'S1W1']
                assert bridge.run({'action': 'reply', 'request_id': packet['request_id'],
                                   'response': {'action': 'ask_human', 'reason': '接袋视野不足'}})['status'] == 'submitted'
                continue
            bridge.run({'action': 'stop'})
            break
        if not (request_id := progress['handoff_confirmation_request_id']):
            time.sleep(.005)
            continue
        kind = progress['operator_confirmation']
        assert holding
        if scenario == 'hold_fault_pickup':
            assert report_hold_fault is not None, '等待现场挂稳期间没有挂接持位故障监听'
            holding = False
            report_hold_fault('运控已确认等待交接期间持位故障')
            break
        if scenario == f'cancel_at_{kind}' or (scenario == 'cancel_with_journal_error' and kind == 'pickup'):
            assert bridge.run({'action': 'stop'})['status'] == 'cancel_requested'
            break
        with pytest.raises(ValueError, match='现场确认'):
            bridge.run({'action': 'reply', 'request_id': request_id, 'response': {'operator_confirmation': kind}})
        result = bridge.run({'action': 'confirm_handoff', 'request_id': request_id})
        confirmations.append((kind, request_id))
        assert result['status'] == 'submitted'
    worker.join(timeout=3)
    bridge.run({'action': 'status'})
    assert not worker.is_alive()

    actual = json.loads((run / 'result.json').read_bytes())
    receipts = json.loads((run / 'execution-evidence.json').read_bytes())
    recovered = view(windows)
    assert actual['decision_source'] == 'learned_program'
    assert actual['codex_decisions'] == len(model_requests) == (
        1 if scenario in ('unverified_arm', 'unverified_scene_outcome', 'board_perception_exception',
                          'operation_feedback_unknown_then_open') else 0)
    if generated:
        assert task['execution_policy'] == 'board_receipts'
        assert not confirmations and not spoken
        assert upper.count('dispatch') == upper.count('stop') == 1
        assert actual['stop_confirmed'] and actual['upper_release']['released']
        assert json.loads((run / 'task-source.json').read_bytes())['session_id'] == session
        assert json.loads((run / 'pyrua-program.json').read_bytes()) == task['pyrua_program']
        expected = {'generated_ready': [3, 5], 'generated_unknown_then_ready': [3, 3, 5],
                    'generated_unknown': [3, 3], 'generated_delivery_mismatch': [3, 5],
                    'generated_arm_unverified': []}
        assert [step for step, _ in perception_steps] == expected[scenario]
        pickups = [row for row in receipts['scene_confirmed'] if row['step'] == 3]
        deliveries = [row for row in receipts['scene_confirmed'] if row['step'] == 5]
        if scenario in ('generated_ready', 'generated_unknown_then_ready'):
            assert actual['status'] == 'completed_by_stage_confirmation'
            assert [row['step'] for row in actual['confirmed_steps']] == [1, 2, 3, 4, 5]
            assert len(deliveries) == 1 and deliveries[0]['evidence']['facts'] == {'bag_transferred': True}
            assert len(navigation) == 2 and [row['holding'] for row in navigation] == [False, True]
        else:
            assert actual['status'] == 'blocked' and not deliveries
            assert len(navigation) == (2 if scenario == 'generated_delivery_mismatch' else 1)
        if scenario not in ('generated_unknown', 'generated_arm_unverified'):
            assert len(pickups) == 1 and all(pickups[0]['evidence']['facts'].values())
        else:
            assert not pickups
    elif scenario == 'elevator':
        assert actual['status'] == 'blocked' and '同图定位' in actual['error']
        assert not navigation and not upper and not actual['motion_commands_sent']
    elif scenario == 'cabinet':
        expected = [goal['id'] for stage in task['mapped_route']['stages'] for goal in stage['goals']]
        assert len(expected) >= 3 and [row['id'] for row in navigation] == expected
        assert actual['status'] == 'completed_by_stage_confirmation'
        assert [row['step'] for row in actual['confirmed_steps']] == [1, 2, 3]
        assert '已停稳' in recovered['stop']
        assert not upper and not confirmations
    elif scenario == 'operation_last':
        assert actual['status'] == 'completed_by_stage_confirmation'
        assert [row['step'] for row in actual['confirmed_steps']] == [1, 2]
        assert upper.count('dispatch') == upper.count('stop') == 1
        assert not confirmations
    elif scenario.startswith(('operation_feedback_', 'operation_video_')):
        expected_open = not (scenario.startswith('operation_feedback_closed') or scenario.endswith('_narrow'))
        assert actual['status'] == ('completed_by_stage_confirmation' if expected_open else 'failed')
        observed = next(row for row in receipts['scene_confirmed'] if row['step'] == 2)
        assert observed['exit_confirmed'] is expected_open
        assert observed['source'] == 'board_operation_evidence'
        assert observed['evidence']['facts'] == {'door_open': expected_open}
        assert actual['operation_verification']['evidence'] == observed['evidence']
        assert observed['receipt_action_id'] == next(row['id'] for row in receipts['executed']
                                                    if row['action'] == 'upper_pose')
        assert actual['stop_confirmed'] and upper.count('dispatch') == upper.count('stop') == 1
        assert not confirmations
        if scenario.startswith('operation_video_'):
            details = observed['evidence']['receipts'][0]['details']
            assert details['matched_view'] and Path(details['image']).is_file()
        else:
            assert perception_steps == ([2, 2] if scenario.endswith('unknown_then_open') else [2])
        if scenario == 'operation_feedback_closed_branch':
            assert actual['error'] == '门仍关闭，终止过门步骤'
    elif scenario.startswith('inspection_video_'):
        observed = next(row for row in receipts['scene_confirmed'] if row['step'] == 2)
        assert observed['evidence']['facts'] == {'blue_box_present': scenario.endswith('present')}
        assert observed['evidence']['receipts'][0]['details']['matched_view']
        assert actual['status'] == 'completed_by_stage_confirmation' and not upper and not confirmations
    elif scenario == 'hold_fault_return':
        assert actual['status'] == 'blocked' and actual['stop_confirmed'] is True
        assert actual['upper_control_fault'] == '运控已确认持位发帧故障'
        assert [row['id'] for row in navigation] == ['S1T1', 'S1T2', 'S1T3', 'S1W1', 'S4T1']
        assert [kind for kind, _ in confirmations] == ['pickup']
    elif scenario == 'hold_fault_pickup':
        assert actual['status'] == 'blocked' and actual['stop_confirmed'] is True
        assert actual['upper_control_fault'] == '运控已确认等待交接期间持位故障'
        assert [row['id'] for row in navigation] == ['S1T1', 'S1T2', 'S1T3', 'S1W1'] and not confirmations
    elif scenario == 'hold_fault_before_prompt':
        assert actual['status'] == 'blocked' and actual['stop_confirmed'] is True
        assert actual['upper_control_fault'] == '运控首笔读回报告持位中断'
        assert not spoken and not confirmations and upper.count('stop') == 1
    elif scenario == 'unverified_scene_outcome':
        assert actual['status'] == 'cancelled' and actual['stop_confirmed'] is True
        assert all(row['step'] != 2 for row in receipts['scene_confirmed'] if row['exit_confirmed'])
        assert not confirmations and upper.count('dispatch') == 1
    elif scenario == 'delivery_stop_unconfirmed':
        assert actual['status'] == 'upper_stop_unconfirmed'
        assert actual['brain_stop_confirmed'] is True and actual['stop_confirmed'] is False
        assert '停稳未确认' in recovered['stop']
    elif scenario.startswith('board_perception'):
        assert actual['status'] == 'completed_by_stage_confirmation'
        known_branch = scenario == 'board_perception_known_branch'
        expected_evidence = [3, 6] if known_branch else [3, 5]
        assert perception_steps == ([3, 4, 6] if known_branch else expected_evidence)
        assert [entry['step'] for entry in actual['confirmed_steps']] == list(range(1, 7 if known_branch else 6))
        if scenario != 'board_perception_exception':
            assert not confirmations
            assert [entry['step'] for entry in receipts['scene_confirmed']
                    if entry.get('source') == 'board_perception'] == expected_evidence
        else:
            assert [kind for kind, _ in confirmations] == ['pickup']
            assert len(spoken) == 1 and '接袋视野不足' in spoken[0]
        expected_return = ['S5T1', 'S5T2', 'S4W1'] if known_branch else ['S4T1', 'S4T2', 'S4W1']
        assert [row['id'] for row in navigation] == ['S1T1', 'S1T2', 'S1T3', 'S1W1', *expected_return]
        if known_branch:
            branch = next(entry for entry in receipts['scene_confirmed'] if entry['step'] == 4)
            assert branch['source'] == 'board_perception_branch' and branch['evidence']['facts'] == {'door_open': False}
            assert all(row['holding'] for row in navigation[4:])
        if scenario == 'board_perception_cleanup_error':
            assert '原厂反馈线程关闭失败' in actual['cleanup_errors']['feedback']
            assert actual['upper_stop']['stop_confirmed'] and actual['upper_release']['released']
        if scenario == 'board_perception_write_error':
            assert any('单次视觉回执写入失败' in error for error in actual['evidence_errors'].values())
    elif scenario.startswith('cancel') or scenario == 'unverified_arm':
        assert actual['status'] == 'cancelled' and actual['stop_confirmed'] is True
        if scenario == 'cancel_with_journal_error':
            assert upper.count('stop') == 1 and actual['upper_release']['released'] is True
            assert '工作记忆文件无法写入' in actual['evidence_errors']['working-memory.json']
        assert '已停稳' in recovered['stop']
        outbound = ['S1T1', 'S1T2', 'S1T3', 'S1W1']
        assert [row['id'] for row in navigation] == (outbound if scenario != 'cancel_at_delivery' else [
            *outbound, 'S4T1', 'S4T2', 'S4W1'])
        if scenario == 'unverified_arm':
            assert not confirmations and not spoken and actual['step'] == 2
    else:
        outbound = ['S1T1', 'S1T2', 'S1T3', 'S1W1']
        expected = [*outbound, *(['S4V1', 'S4V2', 'S4D'] if scenario == 'reroute' else ['S4T1', 'S4T2', 'S4W1'])]
        assert [row['id'] for row in navigation] == expected
        assert actual['status'] == 'completed_by_stage_confirmation'
        assert [kind for kind, _ in confirmations] == ['pickup', 'delivery']
        assert [row['step'] for row in actual['confirmed_steps']] == [1, 2, 3, 4, 5]
        assert recovered['status'] == '任务完成'
        assert upper.count('dispatch') == upper.count('stop') == 1
        if scenario == 'reroute':
            assert occupied_once and navigation[-1]['pose']['yaw_rad'] == -.6
            assert '会议室（离线样本）' in spoken[-1]
        if scenario == 'exact_station_occupied':
            assert occupied_once
        if scenario in ('handoff_transient_moving', 'confirmed_handoff_feedback_gap'):
            assert temporary_moving
        if scenario == 'action_evidence_write_error':
            assert '动作回执首次写入失败' in actual['evidence_errors']['execution-evidence.json']
            assert sum(row['action'] == 'upper_pose' and row['status'] == 'receipt_received'
                       for row in receipts['executed']) == 1
        assert all(row['holding'] == row['id'].startswith('S4') for row in navigation)
    (run / 'replay-summary.json').write_text(json.dumps(
        {'scenario': scenario, 'hardware_connected': False, 'source_archive': session,
         'navigation': navigation, 'operator_confirmations': confirmations, 'temporary_obstruction': occupied_once,
         'spoken': spoken, 'terminal': actual, 'workbench_status': recovered['status'],
         'workbench_stop': recovered['stop'], 'confirmed_evidence': receipts['scene_confirmed']},
        ensure_ascii=False, indent=2), encoding='utf-8')
