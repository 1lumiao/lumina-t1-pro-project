"""Check that recorded joint evidence informs learning without becoming a command."""

import json
import io
import math
import os
import subprocess
import sys
import tempfile
import time
from pathlib import Path
from types import SimpleNamespace
from zipfile import ZipFile

import numpy as np
import pytest
from PIL import Image

from lumina import t1_visual_runtime
from lumina import t1_camera_health
from lumina.grounding import GroundingAssistant
from lumina.t1_factory_tools import FactoryTools, validate_parameters
from lumina.t1_factory_map import archive_map, map_archive_path
from lumina.t1_native_navigation import FactoryNavigation, set_map_goal, yaw_of
from lumina.t1_local_grid import plan_local_path, save_local_grid_view
from lumina.teaching_memory import export_memory, save_memory
from lumina.teaching_session import learn_evidence, new_run, turn_conflict, write_json
from lumina.t1_teaching_evidence import extract_recording


ROOT = Path(__file__).resolve().parents[1]


def scene_reply(request):
    rows = (request.get('execution_evidence') or {}).get('executed', [])
    done = len(rows) >= (2 if request['stage_number'] == 1 else 1)
    def check():
        return {'status': 'satisfied', 'observation_id': request['observation_id'],
                'execution_ids': [row['id'] for row in rows], 'evidence': 'Simulated current scene evidence'}
    return json.dumps({'current_description': 'Simulated current scene', 'matched_reference': None,
        'entry_met': True, 'exit_met': done, 'completed_route_items': 0,
        'visible_evidence': ['Simulated landmark and effect'], 'conflicts': [], 'reason': 'Checked simulated scene',
        'grounding_objects': [{'label': '左侧完整窗户', 'found': True, 'bbox_2d': [100, 100, 800, 900]}],
        'scene_anchor': {'label': '左侧完整窗户', 'association': 'same'},
        'checks': {'entry': check(), 'exit': check(), 'route': [],
                   'criteria': [{'name': key, **check()} for key in ('target', 'success', 'heading', 'next_skill')]}})


@pytest.fixture
def workspace():
    with tempfile.TemporaryDirectory(prefix="lumina-teach-") as directory:
        yield Path(directory)


def test_factory_map_archive_deduplicates_and_keeps_changed_revisions(workspace):
    root = workspace / "data" / "maps" / "factory"
    output = io.BytesIO()
    Image.new("L", (7, 9)).save(output, format="PNG")
    metadata = {"map_id": "2", "map_name": "走廊", "map_info": {"width": 7, "height": 9}}
    first = archive_map(root, metadata, output.getvalue())
    assert archive_map(root, metadata, output.getvalue()) == first
    location = map_archive_path(root, first["map_id"], first["revision"])
    assert (location / "factory-map.png").read_bytes() == output.getvalue()
    second = archive_map(root, {**metadata, "map_name": "同一地图的新名称"}, output.getvalue())
    assert second["revision"] != first["revision"] and location.is_dir()
    with pytest.raises(ValueError, match="PNG 校验失败"):
        archive_map(root, {**metadata, "png_sha256": "invalid"}, output.getvalue())


def record_fixture(run, *, gap=False):
    rgbd = run / "rgbd"
    rgbd.mkdir()
    start = time.time_ns()
    offset = 80_000_000
    marker = run / "teaching-start"
    marker.touch()
    os.utime(marker, ns=(start, start))
    rows, joints = [], []
    for index in range(11):
        stamp = start + index * 300_000_000
        body = {"source_ns": stamp, "received_ns": stamp}
        name = f"{index:05d}"
        Image.new("RGB", (80, 60), (index * 16, 30, 50)).save(rgbd / (name + ".jpg"))
        np.savez_compressed(rgbd / (name + ".npz"), depth_m=np.full((60, 80), 1.5, np.float32))
        rows.extend([
            {"stream": "rgbd", **body, "file_id": name},
            {"stream": "mc", **body, "form": 2, "action": "BIPED_LOCOMOTION_WBC",
             "action_status": 100, "moving": bool(index % 2), "fallen": False},
            {"stream": "odom", **body, "frame": "odom", "child_frame": "base_link", "xyz": [0., 0., 0.],
             "quaternion_xyzw": [0., 0., math.sin(-.1 * index), math.cos(-.1 * index)]},
        ])
        if not gap or index < 5:
            for delta in (0, 50_000_000, 100_000_000):
                joint_ns = stamp + offset + delta
                joints.append({"stream": "joint", "source_ns": joint_ns, "received_ns": joint_ns,
                               "source": "factory_aimrt_iceoryx",
                               "joints": {"test_shoulder": {"position": index / 10 + delta / 10**9}}})
    for path, items in ((run / "timeline.jsonl", rows), (run / "joint-sidecar.jsonl", joints)):
        path.write_text("".join(json.dumps(row) + "\n" for row in items), encoding="utf-8")
    write_json(run / "capture-status.json", {"stopped_ns": start + 3_100_000_000})
    clock = {"mc_minus_brain_ns": offset, "uncertainty_ns": 20_000_000}
    write_json(run / "joint-sync.json", {"start": clock, "end": clock})


def test_multistream_learning_restart_and_execution(workspace, monkeypatch):
    run = new_run(workspace / "runs")
    record_fixture(run)
    session = extract_recording(run, "走到窗边")
    assert session["telemetry"]["joint_sources"] == ["factory_aimrt_iceoryx"]
    assert session["telemetry"]["time_alignment"]["offset_ns"] == 80_000_000
    assert any(row["joint_change"]["largest_joint_changes_rad"] for row in session["telemetry"]["frames"])

    decisions = iter(("move_base", "move_base", "preset_motion"))

    def model(stage, prompt, images, output, record):
        request = json.loads(prompt.task)
        if stage in ('stage-check', 'decision') and request.get('scene_memory', {}).get('images'):
            for row in request['scene_memory']['images']:
                assert output / row['file'] in images
                assert row['file'].startswith('history-')
            assert '只有 current-rgb 是当前画面' in prompt.instructions
        if stage == 'stage-check':
            return scene_reply(request)
        if stage == "decision":
            assert "telemetry" not in request  # Summaries may inform checks; raw trajectories are not commands.
            assert request["current_robot_state"]["form"] == 2
            action = next(decisions)
            assert request['working_memory']['current_step'] == request['step_number']
            if request['step_number'] == 2:
                assert request['working_memory']['completed_steps'] == [{'step': 1, 'action': 'Approach'}]
            if request["step_number"] == 1 and action == "move_base" and request["last_tool_feedback"]:
                assert request['scene_memory']['anchor_label'] == '左侧完整窗户'
                assert request['scene_memory']['images']
                assert request["last_tool_feedback"]["distance_m"] == .32
                assert request["last_tool_feedback"]["stop_reason"] == "reobserve"
            if request["step_number"] == 2 and action == "confirm_step":
                assert request["last_tool_feedback"]["motion_id"] == 2015
            parameters = {"move_base": {"forward_m_s": .4, "lateral_m_s": 0, "yaw_rad_s": 0,
                                         "distance_m": 3, "reobserve_after_s": .8},
                          "preset_motion": {"motion_id": 2015}}
            return json.dumps({"action": action, "reason": "simulated visual decision",
                               "stage_purpose": "prepare",  # Stale model label cannot override confirmed runtime stage.
                               "parameters": parameters.get(action, {})})
        assert request["telemetry"]["joint_sources"] == ["factory_aimrt_iceoryx"]
        assert request["telemetry"]["frames"][1]["odom"]["heading_change_deg"] == pytest.approx(-11.46)
        assert {path.name.split("-", 1)[1] for path in images} == ({"evidence.png", "evidence-depth.png"}
                                                | {f"{frame['id']}.png" for frame in session["frames"]})
        return json.dumps({
            "title": "Window", "goal": "Reach the window and raise both arms", "uncertainties": [],
            "steps": [{"kind": "navigation", "action": "Approach", "target": "window",
                       "success_condition": "Window is in front at the stopping point",
                       "vln_instruction": "Continue to the window", "evidence": ["F03"],
                       "capability_id": "visual_navigation"},
                      {"kind": "operation", "action": "Raise both arms", "target": "both arms",
                       "success_condition": "Both arms are raised", "vln_instruction": "",
                       "evidence": ["F04"], "capability_id": "preset_motion"}],
        })

    # First learning uses the same observation/request/reply path as execution.
    from lumina.t1_dialogue_model import DialogueModel
    from t1_dialogue_remote import LocalRun, next_step, offer_reply
    learner = DialogueModel(run)
    learning_requests = []

    def answer_learning(_):
        packet = next_step(LocalRun(run), workspace / "learning-chat", 0., None)["request"]
        learning_requests.append(packet["request_id"])
        response = model(packet["stage"], SimpleNamespace(instructions=packet["instructions"],
                         task=packet["task"]), [Path(row["path"]) for row in packet["attachments"]], run, {})
        offer_reply(LocalRun(run), packet["request_id"], json.loads(response))

    learner.idle = answer_learning
    draft = learn_evidence(session, run, "", "codex_dialogue", model_call=learner)
    assert len(learning_requests) == 1
    assert (run / "dialogue" / learning_requests[0] / "accepted.json").is_file()
    memory = workspace / "data" / "teaching" / "memory.sqlite3"
    cue = "window"
    package = run / "task.zip"
    assert save_memory(memory, cue, draft, prepare=lambda v: export_memory(package, run, cue, v, draft)) == 1
    assert save_memory(memory, cue, draft, prepare=lambda _: pytest.fail("retry should reuse saved package")) == 1
    with ZipFile(package) as archive:
        assert set(archive.namelist()) == {"task.json", "frames/F03.png", "frames/F04.png"}
        assert json.loads(archive.read('task.json'))['demonstration_telemetry'] == session['telemetry']['frames']
        assert 'test_shoulder' not in json.dumps(json.loads(archive.read('task.json'))['task'])
    recall = subprocess.check_output(
        [sys.executable, str(ROOT / "tools" / "t1_agent.py"), "--workdir", str(workspace), "recall", cue],
    )
    assert json.loads(recall)["draft"]["session_id"] == run.name

    monkeypatch.setitem(sys.modules, "rclpy", SimpleNamespace(
        init=lambda: None, shutdown=lambda: None,
        create_node=lambda *args, **kwargs: SimpleNamespace(
            get_clock=lambda: SimpleNamespace(now=lambda: SimpleNamespace(nanoseconds=time.time_ns())),
            destroy_node=lambda: None, get_service_names_and_types=lambda: [],
            get_topic_names_and_types=lambda: [],
        ),
    ))
    monkeypatch.setattr(t1_camera_health, "ensure_camera", lambda *args, **kwargs: {"status": "ready"})

    class SimRobot:
        def __init__(self, node, profile, execute, cancelled):
            self.cancelled = cancelled
            self.motion_frames = self.observations = 0

        def state(self):
            return SimpleNamespace(form_state=SimpleNamespace(current_form=2),
                                   action_info=SimpleNamespace(action_desc="BIPED_LOCOMOTION_WBC"),
                                   is_moving=False, is_fallen=False)

        def spin(self, duration):
            pass

        def fresh(self, topic, limit=.5):
            if topic != t1_visual_runtime.STATE:
                raise RuntimeError("No simulated feedback on this topic")
            return self.state()

        def observe(self, path, *, after_ns=0):
            self.observations = max(self.observations, after_ns, time.time_ns()) + 1
            rgb = np.zeros((60, 80, 3), np.uint8)
            np.savez(path, rgb=rgb, depth_m=np.ones((60, 80), np.float32), capture_ns=self.observations)
            return rgb

        def pose(self):
            return 0., 0., 0.

        def move_base(self, **parameters):
            assert parameters["distance_m"] == 3
            self.motion_frames += 1
            return {"verified": False, "distance_m": .32, "stop_reason": "reobserve",
                    "forward_distance_m": .32, "lateral_distance_m": 0., "yaw_delta_rad": 0.,
                    "stopped_ns": self.observations + 10}

    monkeypatch.setattr(t1_visual_runtime, "Robot", SimRobot)
    def preset(skills, motion_id):
        skills.robot.motion_frames += 1
        return {"verified": True, "motion_id": motion_id}

    monkeypatch.setattr(FactoryTools, "preset_motion", preset)
    execution = new_run(workspace / "runs")
    from lumina.t1_dialogue_model import DialogueModel
    monkeypatch.syspath_prepend(str(ROOT / "tools"))
    from t1_dialogue_remote import LocalRun, offer_reply, pending, request_packet

    visual_peer = LocalRun(execution)
    exchanged = []

    def reply_to_visual_request(robot, duration):
        request_id = pending(visual_peer)
        if not request_id or request_id in exchanged:
            return
        packet = request_packet(visual_peer, execution / "transferred", request_id)
        current = sorted(execution.glob("decision-*"))[-1]
        images = [current / attachment["label"] for attachment in packet["attachments"]]
        assert all(image.is_file() for image in images)
        reply = model(packet["stage"], SimpleNamespace(task=packet["task"], instructions=packet["instructions"]),
                      images, current, {})
        offer_reply(visual_peer, request_id, json.loads(reply))
        exchanged.append(request_id)

    with monkeypatch.context() as visual:
        visual.setattr(SimRobot, "spin", reply_to_visual_request)
        result = t1_visual_runtime.execute_task(
            package, ROOT / "configs" / "t1_agent_rgbd.json", execution, DialogueModel(execution), True, 7,
        )
    assert result["status"] == "completed_by_stage_confirmation"
    assert result["decision_source"] == "codex_dialogue" and result["board_model_calls"] == 0
    assert len(exchanged) > 3
    assert all((execution / "dialogue" / request / "accepted.json").is_file() for request in exchanged)
    assert result["motion_commands_sent"] is True  # Fake adapter only.
    feedback = json.loads((execution / "decision-001" / "motion-feedback.json").read_bytes())
    next_decision = json.loads((execution / "decision-002" / "decision.json").read_bytes())
    assert next_decision["capture_ns"] > feedback["stopped_ns"]
    assert json.loads((execution / "decision-004" / "motion-feedback.json").read_bytes())["motion_id"] == 2015
    short_term = json.loads((execution / 'working-memory.json').read_bytes())
    assert len(short_term['completed_steps']) == 2 and short_term['pending_steps'] == []
    assert len(short_term['executed']) == 3
    assert 'stopped_ns' not in short_term['executed'][-1]['feedback']
    assert short_term['latest_observation']['capture_ns'] > short_term['executed'][-1]['ended_ns']

    def native_model(stage, prompt, images, output, record):
        request = json.loads(prompt.task)
        if stage == 'stage-check':
            return scene_reply(request)
        assert stage in ('decision', 'goal-check')  # No additional DS visibility selection.
        grounded = request['current_image_grounding']
        assert grounded['visibility_source'] == 'same_frame_stage_check'
        assert grounded['capture_ns'] == request['stage_context']['capture_ns']
        assert grounded['objects'][0]['source'] == 'ace'
        assert grounded['objects'][0]['depth_evidence']['optical_z_m']['median'] == 1.
        if stage == 'goal-check':
            assert request['binding']['grounded_landmark']['label'] == '左侧完整窗户'
            return json.dumps({'target_matches_task': True, 'landmark_supported': True,
                'pose_supported': True, 'next_skill_supported': True, 'evidence': ['Simulated matching pose'], 'conflicts': []})
        assert "move_base" in request["allowed_actions"]
        assert "navigate_to_stop" in request["allowed_actions"]
        assert request["depth_metrics"]["measured_cells"] > 0
        assert request["local_grid"]["center_rays"]["front"]["event"] == "window_edge"
        assert any(path.name == "current-local-grid.png" for path in images)
        return json.dumps({"action": "navigate_to_stop", "reason": "visible parking point",
                           "navigation_goal": {'role': 'final_stop', 'landmark': 'window', 'grounding_id': 'G1',
                               'reference_frames': ['F03'], 'observed_evidence': 'Simulated window and free grid',
                               'position_tolerance_m': .1, 'heading_tolerance_rad': .1,
                               'look_at_body': {'forward_m': 1.5 + math.cos(-.7), 'left_m': -.2 + math.sin(-.7)},
                               'distance_range_m': [.8, 1.2], 'next_skill_condition': 'Space to raise arms'},
                           "parameters": {"forward_m": 1.5, "left_m": -.2, "yaw_rad": 0.}})

    def ace_boxes(stage, prompt, images, output, record):
        assert stage == 'grounding-boxes' and '左侧完整窗户' in prompt.task
        return json.dumps([{'label': '左侧完整窗户', 'bbox_2d': [200, 100, 700, 900]}])

    native_model.grounder = GroundingAssistant(native_model, ace_boxes)

    class SimNavigation:
        def __init__(self, robot):
            self.robot = robot

        def capture_origin(self, capture_ns, **kwargs):
            return local_origin(0.)

        def decision_radius(self):
            return .21

        def decision_grid(self, capture_ns, origin):
            return local_grid(-1.5, capture_ns), (0., 0., 0.), 0

        def navigate(self, parameters, capture_ns, origin):
            assert parameters == pytest.approx({"forward_m": 1.5, "left_m": -.2, "yaw_rad": -.7})
            assert capture_ns == self.robot.observations
            self.robot.motion_frames += 1
            return {"tool": "navigate_to_stop", "verified": True, "stopped_ns": capture_ns + 1,
                    "factory_state": "arrived"}

    monkeypatch.setattr(t1_visual_runtime, "FactoryNavigation", SimNavigation)
    target_run = new_run(workspace / "runs")
    target = t1_visual_runtime.execute_task(package, ROOT / "configs" / "t1_agent_rgbd.json",
                                            target_run, native_model, True, 1, native_waypoints=True)
    assert target["parameters"] == pytest.approx({"forward_m": 1.5, "left_m": -.2, "yaw_rad": -.7})
    assert target["status"] == "decision_budget_exhausted" and target["motion_commands_sent"]
    native_feedback = json.loads((target_run / "decision-001" / "motion-feedback.json").read_bytes())
    assert native_feedback["factory_state"] == "arrived"
    assert native_feedback['parking_check']['status'] == 'unknown'
    target_memory = json.loads((target_run / 'working-memory.json').read_bytes())
    assert target_memory['completed_steps'] == []
    landmark = target_memory['planned'][0]['navigation_binding']['grounded_landmark']
    heading = target_memory['planned'][0]['navigation_binding']['heading_resolution']
    assert heading['requested_pose_body']['yaw_rad'] == 0.
    assert heading['resolved_pose_body']['yaw_rad'] == pytest.approx(-.7)
    assert landmark['label'] == '左侧完整窗户' and landmark['source'] == 'ace'
    assert landmark['capture_ns'] == target_memory['planned'][0]['capture_ns']
    assert landmark['depth_evidence']['optical_z_m']['median'] == 1.

    def wrong_goal(stage, prompt, images, output, record):
        if stage == 'goal-check':
            return json.dumps({'target_matches_task': False, 'landmark_supported': False,
                'pose_supported': True, 'next_skill_supported': False,
                'evidence': ['Free space alone does not identify the window'], 'conflicts': ['Wrong destination']})
        if stage == 'decision' and json.loads(prompt.task)['working_memory']['planned']:
            assert json.loads(prompt.task)['working_memory']['planned'][-1]['dispatch_status'] == 'goal_needs_revision'
        return native_model(stage, prompt, images, output, record)

    wrong_goal.grounder = native_model.grounder

    rejected_run = new_run(workspace / 'runs')
    rejected = t1_visual_runtime.execute_task(package, ROOT / 'configs/t1_agent_rgbd.json',
                                             rejected_run, wrong_goal, True, 2, native_waypoints=True)
    assert not rejected['motion_commands_sent']
    rejected_memory = json.loads((rejected_run / 'working-memory.json').read_bytes())
    assert rejected_memory['executed'] == [] and rejected_memory['completed_steps'] == []
    assert len(rejected_memory['planned']) == 2

    revised_checks = []
    def revised_goal(stage, prompt, images, output, record):
        if stage == 'goal-check':
            revised_checks.append(stage)
            if len(revised_checks) == 1:
                return wrong_goal(stage, prompt, images, output, record)
        if stage == 'decision' and revised_checks:
            memory = json.loads(prompt.task)['working_memory']
            assert memory['executed'] == [] and memory['completed_steps'] == []
            assert memory['planned'][-1]['dispatch_status'] == 'goal_needs_revision'
        return native_model(stage, prompt, images, output, record)

    revised_goal.grounder = native_model.grounder
    revised_run = new_run(workspace / 'runs')
    revised = t1_visual_runtime.execute_task(package, ROOT / 'configs/t1_agent_rgbd.json',
                                            revised_run, revised_goal, True, 2, native_waypoints=True)
    revised_memory = json.loads((revised_run / 'working-memory.json').read_bytes())
    assert revised['motion_commands_sent'] and len(revised_memory['executed']) == 1
    assert len(revised_memory['planned']) == 2 and revised_memory['completed_steps'] == []
    assert revised_memory['planned'][1]['capture_ns'] > revised_memory['planned'][0]['capture_ns']

    def interrupted(self, *args):
        self.robot.motion_frames += 1
        raise RuntimeError('Simulated lost controller receipt')

    monkeypatch.setattr(SimNavigation, 'navigate', interrupted)
    unknown_run = new_run(workspace / 'runs')
    unknown = t1_visual_runtime.execute_task(package, ROOT / 'configs/t1_agent_rgbd.json',
                                            unknown_run, native_model, True, 1, native_waypoints=True)
    assert unknown['status'] == 'blocked' and unknown['motion_commands_sent']
    unknown_memory = json.loads((unknown_run / 'working-memory.json').read_bytes())
    assert unknown_memory['completed_steps'] == []
    assert unknown_memory['executed'][0]['status'] == 'interrupted_outcome_unknown'

    # This is the normal selected-map task entry, with the entire RGB-D path unavailable.
    from lumina import t1_map_navigation
    from lumina.t1_map_workspace import Geometry
    pose = [0.,0.,0.]
    def no_image(*args, **kwargs):
        pytest.fail('二维地图导航不应请求相机、RGB-D 或基于图像的候选路径')

    observe_rgbd = SimRobot.observe
    monkeypatch.setattr(t1_camera_health, 'ensure_camera', no_image)
    monkeypatch.setattr(SimRobot, 'observe', no_image)
    monkeypatch.setattr(SimNavigation, 'capture_origin', no_image)
    monkeypatch.setattr(SimNavigation, 'decision_grid', no_image)
    monkeypatch.setattr(SimNavigation, 'wait_idle', lambda self, *, require_odom: None, raising=False)
    sent, checked, boundaries = [], [], []
    geometry = Geometry(80, 80, .05, -2., -2., 0.)
    static = np.zeros((80, 80), dtype=np.int8)
    obstacle = static.copy()
    x, y = map(math.floor, geometry.pixel(1., -1.))
    obstacle[y-3:y+4, x-3:x+4] = 100
    dynamic = static.copy()

    class SimMappedNavigation:
        select_learned_stop = t1_map_navigation.MapNavigation.select_learned_stop
        require_clear_learned_stop = t1_map_navigation.MapNavigation.require_clear_learned_stop

        def __init__(self,native,identity):self.native=native
        def prepare(self):return {'map_id':'demo-map','status':'localized'}
        def current_map(self):return 'demo-map'
        def wait_localized_pose(self, *, after_ns=None):
            if after_ns is not None:
                boundaries.append(after_ns)
            return dict(zip(('x','y','yaw', 'odom_x','odom_y','odom_yaw'), pose + pose),
                        stamp_ns=max(time.time_ns(), (after_ns or 0) + 1))
        def read_stop_costmaps(self):
            return [(geometry, static), (geometry, static), (geometry, dynamic)], {'local': time.time_ns()}
        def verify_factory_path(self,goal,*,exact_stop):
            assert exact_stop
            checked.append(goal.copy())
            if (goal['x_m'], goal['y_m']) == (1., -1.):
                # Simulate an obstacle arriving after planning but before the start request.
                dynamic[:] = obstacle
        def navigate(self,goal,origin,*,before_dispatch,validate_pose=None):
            assert origin is None
            if validate_pose:
                validate_pose(self.wait_localized_pose())
            before_dispatch()
            sent.append(goal.copy());self.native.robot.motion_frames+=1
            pose[:]=[goal[k] for k in ('x_m','y_m','yaw_rad')]
            return {'tool':'navigate_to_stop','verified':True,'map_id':'demo-map','waypoint_id':goal['id'],
                    'goal_map':dict(zip(('x_m','y_m','yaw_rad'),pose)), 'factory_state':'arrived',
                    'position_error_m':0.,'heading_error_rad':0.,'stopped_ns':time.time_ns()}
    monkeypatch.setattr(t1_map_navigation,'MapNavigation',SimMappedNavigation)
    mapped_package=workspace/'mapped-task.zip'
    with ZipFile(package) as source, ZipFile(mapped_package,'w') as target_zip:
        content=json.loads(source.read('task.json'))
        content['task']['steps']=content['task']['steps'][:1]
        identity = {'map_id':'demo-map', 'version':'a'*32}
        content['teaching_map']={'map':identity,'source':'selected_site_map','navigation_ready':True}
        goals=[{'id':f'S1W{i+1}','x_m':x,'y_m':y,'yaw_rad':yaw,'reference_frame':'F03'}
               for i,(x,y,yaw) in enumerate([(1.,0.,0.),(1.,0.,-math.pi/2),(1.,-1.,-math.pi/2)])]
        content['mapped_route']={'map':identity,'stages':[{'step':1,'goals':goals}]}
        target_zip.writestr('task.json',json.dumps(content))
        for name in source.namelist():
            if name!='task.json':target_zip.writestr(name,source.read(name))
    mapped_run=new_run(workspace/'runs')
    completed=t1_visual_runtime.execute_task(mapped_package,ROOT/'configs/t1_agent_rgbd.json',mapped_run,
        lambda *args:pytest.fail('Map navigation must use the saved map coordinates'),True,8,native_waypoints=True)
    assert completed['status']=='completed_by_stage_confirmation'
    assert [g['yaw_rad'] for g in sent[:2]]==[0.,-math.pi/2]
    assert .35 < math.dist((sent[-1]['x_m'], sent[-1]['y_m']), (1., -1.)) <= .60
    assert abs(sent[-1]['yaw_rad'] + math.pi/2) <= .25
    journal=json.loads((mapped_run/'execution-evidence.json').read_bytes())
    receipts = [row for row in journal['executed'] if row['status'] == 'receipt_received']
    rejected, = [row for row in journal['executed'] if row['status'] == 'not_dispatched']
    assert rejected['parameters']['y_m'] == -1. and not rejected['feedback']['dispatched']
    assert len(receipts)==3 and journal['scene_confirmed'][-1]['exit_confirmed']
    assert sent == [*checked[:2], checked[-1]] and len(checked) == 4
    assert [goal['anchor_id'] for goal in sent] == [goal['id'] for goal in goals]
    assert [row['parameters'] for row in receipts] == [
        {key: goal[key] for key in ('x_m', 'y_m', 'yaw_rad')} for goal in sent]
    assert journal['scene_confirmed'][-1]['stop_pose_map'] == journal['executed'][-1]['feedback']['goal_map']
    assert boundaries[1:] == [row['feedback']['observe_after_ns'] for row in journal['executed']]
    assert journal['scene_confirmed'][-1]['capture_ns'] > boundaries[-1]
    assert len(list(mapped_run.glob('decision-*/map-pose.json'))) == 5
    assert not list(mapped_run.glob('decision-*/*.npz'))

    dynamic.fill(100)
    blocked_run = new_run(workspace/'runs')
    blocked = t1_visual_runtime.execute_task(mapped_package, ROOT/'configs/t1_agent_rgbd.json', blocked_run,
                                             no_image, True, 8, native_waypoints=True)
    assert blocked['status'] == 'blocked' and not blocked['motion_commands_sent']
    report = json.loads((blocked_run/'decision-001/map-stop-selection.json').read_bytes())
    assert report['eligible'] == 0

    # The real board CLI uses the full executor through its dialogue mode.
    # Only ROS/robot adapters are simulated; the peer uses the normal mailboxes.
    monkeypatch.syspath_prepend(str(ROOT / "tools"))
    import t1_agent
    from t1_dialogue_remote import LocalRun, next_step, offer_reply, pending

    run_id = "20261118_170000_teaching_01234567"
    dialogue_run = workspace / "runs" / run_id
    peer = LocalRun(dialogue_run)
    replies = []
    def pump(robot, duration):
        request_id = pending(peer)
        if not request_id or request_id in replies:
            return
        packet = next_step(peer, dialogue_run, 0, None)["request"]
        request = json.loads(packet["task"])
        assert packet["stage"] == "map-navigation"
        if replies:
            receipt = request["previous_receipt"]
            assert request["current_map_pose"]["map_pose"]["stamp_ns"] > receipt["observe_after_ns"]
        decision = {"action": "proceed", "reason": "核对模拟同图位姿与执行回执"}
        offer_reply(peer, request_id, decision)
        replies.append(request_id)

    monkeypatch.setattr(SimRobot, "spin", pump)
    monkeypatch.setattr(t1_agent, "VisionModel", lambda *a, **k: pytest.fail("Unexpected board inference"))
    monkeypatch.setattr(t1_agent, "select_run_task", lambda *a: (mapped_package, 1))
    monkeypatch.setitem(sys.modules, "fcntl", SimpleNamespace(LOCK_EX=1, LOCK_NB=2, flock=lambda *a: None))
    monkeypatch.setattr(sys, "argv", ["t1_agent.py", "--workdir", str(workspace), "run", cue,
                                   "--intrinsics", str(ROOT / "configs" / "t1_agent_rgbd.json"),
                                   "--run-id", run_id, "--dialogue-model", "--execute", "--native-waypoints"])
    dynamic.fill(0)
    pose[:] = [0., 0., 0.]
    assert t1_agent.main() == 0
    terminal = json.loads((dialogue_run / "result.json").read_bytes())
    assert terminal["status"] == "completed_by_stage_confirmation"
    assert terminal["decision_source"] == "codex_dialogue" and terminal["board_model_calls"] == 0
    assert len(replies) >= 4
    assert all((dialogue_run / "dialogue" / request / "accepted.json").is_file() for request in replies)

    # A newly learned map task asks Codex about the operation only. Each
    # walking stage uses a single native navigation goal.
    semantic_package = workspace / "semantic-task.zip"
    with ZipFile(package) as source, ZipFile(semantic_package, "w") as target:
        task_data = json.loads(source.read("task.json"))
        approach, operation = task_data['task']['steps']
        approach['target'] = '桌边'
        door = {**approach, 'action': '去门口', 'target': '门口'}
        for definition in (approach, operation, door):
            definition['stage'] = {'entry_condition': '确认当前阶段', 'entry_evidence': definition['evidence'],
                                   'exit_evidence': definition['evidence'], 'execution_instruction': definition['action']}
        task_data['task']['steps'] = [approach, operation, door]
        task_data['teaching_map'] = {'map': identity, 'source': 'selected_site_map', 'navigation_ready': True}
        task_data['mapped_route'] = {'schema_version': 2, 'map': identity, 'stages': [
            {'step': 1, 'goals': [goals[0]]},
            {'step': 3, 'goals': [goals[-1]]},
        ]}
        target.writestr("task.json", json.dumps(task_data))
        for name in source.namelist():
            if name != "task.json":
                target.writestr(name, source.read(name))

    semantic_run = new_run(workspace / "runs")
    semantic_peer = LocalRun(semantic_run)
    stages_requested = []
    sent.clear()
    checked.clear()
    dynamic.fill(0)
    pose[:] = [0., 0., 0.]

    def reply_to_operation(robot, duration):
        request_id = pending(semantic_peer)
        if not request_id:
            return
        packet = next_step(semantic_peer, semantic_run, 0., None)["request"]
        assert packet['stage'] == 'decision'
        request = json.loads(packet['task'])
        assert request['step_number'] == 2 and len(sent) == 1
        receipt = request['last_tool_feedback']
        stages_requested.append(packet['stage'])
        if receipt is None:
            decision = {'action': 'preset_motion', 'reason': '在桌边完成示教动作', 'parameters': {'motion_id': 2015}}
        else:
            assert receipt['verified'] and receipt['motion_id'] == 2015
            assert request['stage_context']['capture_ns'] > receipt['observe_after_ns']
            decision = {'action': 'confirm_step', 'reason': '实景及本次回执确认动作完成', 'parameters': {}}
        offer_reply(semantic_peer, request_id, decision)

    monkeypatch.setattr(SimRobot, "spin", reply_to_operation)
    monkeypatch.setattr(SimRobot, "observe", observe_rgbd)
    monkeypatch.setattr(t1_camera_health, "ensure_camera", lambda *a, **k: {"status": "ready"})
    monkeypatch.setattr(SimNavigation, "capture_origin", lambda *a, **k: None)
    monkeypatch.setattr(SimNavigation, "decision_grid", lambda *a, **k: None)
    terminal = t1_visual_runtime.execute_task(
        semantic_package, ROOT / "configs" / "t1_agent_rgbd.json", semantic_run, DialogueModel(semantic_run),
        True, 8, native_waypoints=True, stage_check_enabled=False, goal_check_enabled=False,
    )
    assert terminal['status'] == 'completed_by_stage_confirmation'
    assert len(stages_requested) == 2 and not checked
    assert [goal['id'] for goal in sent] == [goals[0]['id'], goals[-1]['id']]
    journal = json.loads((semantic_run / 'execution-evidence.json').read_bytes())
    assert [row['action'] for row in journal['executed']] == ['navigate_to_stop', 'preset_motion', 'navigate_to_stop']
    confirmed = [row for row in journal['scene_confirmed'] if row['exit_confirmed']]
    assert [row['step'] for row in confirmed] == [1, 2, 3]
    assert confirmed[1]['capture_ns'] < journal['executed'][-1]['started_ns']


def test_native_goal_transforms_both_position_and_yaw():
    origin = SimpleNamespace(translation=SimpleNamespace(x=3., y=4.),
                             rotation=SimpleNamespace(x=0., y=0., z=math.sin(math.pi / 4), w=math.cos(math.pi / 4)))
    goal = SimpleNamespace(header=SimpleNamespace(), pose=SimpleNamespace(
        position=SimpleNamespace(), orientation=SimpleNamespace(x=0., y=0.)))
    set_map_goal(goal, origin, forward_m=2., left_m=.5, yaw_rad=-.7)
    assert goal.header.frame_id == "map"
    assert (goal.pose.position.x, goal.pose.position.y) == pytest.approx((2.5, 6.))
    assert yaw_of(goal.pose.orientation) == pytest.approx(math.pi / 2 - .7)


def local_grid(x, stamp):
    return SimpleNamespace(header=SimpleNamespace(frame_id="map", stamp=SimpleNamespace(sec=0, nanosec=stamp)),
                           info=SimpleNamespace(width=60, height=60, resolution=.05,
                                                origin=SimpleNamespace(position=SimpleNamespace(x=x, y=-1.5))),
                           data=[0] * 3600)


def local_origin(x):
    return SimpleNamespace(translation=SimpleNamespace(x=x, y=0.),
                           rotation=SimpleNamespace(x=0., y=0., z=0., w=1.))


def test_navigation_grid_distinguishes_right_obstacle_from_left_window_edge(workspace):
    grid = local_grid(-1.5, 10)
    for row in (19, 20):
        for column in (29, 30):
            grid.data[row * 60 + column] = 100
    image = workspace / "current-local-grid.png"
    rays = save_local_grid_view(image, grid, (0., 0., 0.))["center_rays"]
    assert image.is_file()
    assert rays["right"]["event"] == "high_cost_cell"
    assert rays["left"]["event"] == "window_edge"


def test_local_grid_routes_around_occupied_cells_and_keeps_exact_position():
    grid = local_grid(-1.5, 10)
    for row in range(27, 33):
        grid.data[row * 60 + 40] = 100
    points, final = plan_local_path(grid, (0., 0.), (1., 0.), .2)
    assert final and points[-1] == (1., 0.)
    assert max(abs(y) for _, y in points) > .25


def test_native_waypoint_replans_after_first_segment_and_passes_final_yaw():
    navigation = FactoryNavigation.__new__(FactoryNavigation)
    navigation.wait_idle = lambda: None
    navigation.controller = SimpleNamespace(wait_for_server=lambda **_: True)
    navigation.goal_status = SimpleNamespace(STATUS_SUCCEEDED=4)
    navigation.pose_type = lambda: SimpleNamespace(header=SimpleNamespace(), pose=SimpleNamespace(
        position=SimpleNamespace(), orientation=SimpleNamespace(x=0., y=0.)))
    navigation.path_type = SimpleNamespace(Goal=lambda: SimpleNamespace(path=SimpleNamespace(poses=[])))
    stops = iter([12, 15])
    navigation.robot = SimpleNamespace(wait_until_still=lambda **_: (None, next(stops)))
    navigation.capture_origin = lambda _: local_origin(2.)
    snapshots = {0: (local_grid(-1.5, 10), local_origin(0.), .21),
                 12: (local_grid(-.3, 14), local_origin(1.2), .21)}
    navigation.snapshot = snapshots.__getitem__
    requests = []

    def follow(request):
        requests.append(request)
        return 4

    navigation.follow = follow
    feedback = navigation.navigate({"forward_m": 2., "left_m": 0., "yaw_rad": -.7}, 9, local_origin(0.))
    assert feedback["verified"] and feedback["stopped_ns"] == 15
    assert len(requests) == 2 and requests[0].path.poses[-1].pose.position.x < 1.5
    intermediate = requests[0].path.poses[-1].pose
    assert yaw_of(intermediate.orientation) == pytest.approx(
        math.atan2(-intermediate.position.y, 2. - intermediate.position.x))
    final = requests[-1].path.poses[-1].pose
    assert (final.position.x, final.position.y) == (2., 0.)
    assert yaw_of(final.orientation) == pytest.approx(-.7)


def test_follow_path_cancellation_targets_only_the_owned_goal():
    from concurrent.futures import Future

    def ready(value):
        future = Future()
        future.set_result(value)
        return future

    navigation = FactoryNavigation.__new__(FactoryNavigation)
    navigation.goal_status = SimpleNamespace(STATUS_CANCELED=5, STATUS_SUCCEEDED=4, STATUS_ABORTED=6)
    navigation.robot = SimpleNamespace(motion_frames=0, cancelled=lambda: navigation.robot.motion_frames > 0)
    result = Future()
    cancelled = []

    def cancel():
        cancelled.append(True)
        result.set_result(SimpleNamespace(status=5))
        return ready(SimpleNamespace(goals_canceling=[1]))

    goal = SimpleNamespace(accepted=True, get_result_async=lambda: result, cancel_goal_async=cancel)
    navigation.controller = SimpleNamespace(send_goal_async=lambda _, **kwargs: ready(goal))
    with pytest.raises(InterruptedError):
        navigation.follow(object())
    assert cancelled == [True]


def test_relearn_extracts_new_evidence_without_modifying_source(workspace):
    source = new_run(workspace / "runs")
    record_fixture(source)
    mapping = {'status': 'saved', 'map': {'map_id': 'recorded-map'}, 'navigation_ready': False}
    write_json(source / 'teaching-map.json', mapping)
    Image.new('L', (10, 12)).save(source / 'teaching-map.png')
    extract_recording(source, "original note")
    original = (source / "session.json").read_bytes()
    output = new_run(workspace / "runs")
    session = extract_recording(source, "original note", output=output)
    assert session["source_session_id"] == source.name and session["session_id"] == output.name
    assert (source / "session.json").read_bytes() == original
    assert (output / "F01.png").is_file()
    assert session['archived_teaching_map'] == mapping
    assert (output / 'teaching-map.png').read_bytes() == (source / 'teaching-map.png').read_bytes()


def test_mapped_learning_compiles_only_the_destination_with_measured_heading(workspace):
    run=new_run(workspace/'runs')
    record_fixture(run)
    identity={'map_id':'new-demo','revision':'a'*64}
    write_json(run/'teaching-map.json',{'status':'saved','map':identity,'navigation_ready':False,
        'alignment':{'map_id':'new-demo','source':'factory_localization_and_same_stamp_odometry',
                     'map_from_odom':{'x_m':10.,'y_m':20.,'yaw_rad':.3}}})
    session=extract_recording(run,'turn right', navigation_mode='mapped')
    refs=[session['frames'][0]['id'],session['frames'][-1]['id']]
    def model(*args):
        return json.dumps({'title':'Turn','goal':'Turn toward the corridor','uncertainties':[],
            'steps':[{'kind':'navigation','action':'Turn right','target':'corridor',
                'success_condition':'Face corridor','vln_instruction':'Turn right at the corner',
                'evidence':refs,'capability_id':'visual_navigation',
                'route':[{'direction':'右转','landmark':'corner','instruction':'Turn right','evidence':refs}]}]})
    draft=learn_evidence(session,run,'','test',model_call=model)
    package=run/'task.zip'
    export_memory(package,run,'turn',1,draft)
    with ZipFile(package) as archive:
        task=json.loads(archive.read('task.json'))
    assert task['teaching_map']['navigation_ready']
    assert task['mapped_route']['map']==identity
    goals=task['mapped_route']['stages'][0]['goals']
    assert task['mapped_route']['schema_version'] == 2
    assert len(goals) == 1
    assert goals[-1]['yaw_rad']==pytest.approx(-1.7)
    assert all(g['x_m']==10. and g['y_m']==20. for g in goals)
    assert 'joint' not in json.dumps(task['mapped_route'])


def test_selected_map_learning_packs_layout_and_uses_recorded_map_poses(workspace):
    from lumina.t1_map_workspace import digest
    from lumina.t1_mapped_route import compile_recorded_map_route

    run = new_run(workspace / 'runs')
    record_fixture(run)
    site = {'map_id': '3', 'version': 'a'*32, 'frame': 'map', 'native_files': {'grid.png': 'b'*64}}
    write_json(run / 'teaching-site-map.json', {**site, 'boot_id': 'recording-boot'})
    Image.new('L', (12, 13), color=255).save(run / 'teaching-map.png')
    write_json(run / 'teaching-map-metadata.json', {**site, 'layout_sha256': digest((run/'teaching-map.png').read_bytes()),
        'layout_geometry': {'width': 12, 'height': 13, 'resolution': .5, 'x': 0, 'y': 0, 'yaw': 0},
        'observed_cells': 7, 'landmarks': [], 'connections': []})
    start = (run / 'teaching-start').stat().st_mtime_ns
    with (run / 'timeline.jsonl').open('a', encoding='utf-8') as stream:
        for index in range(11):
            stamp = start + index * 300_000_000
            row = {'stream': 'map_pose', 'source_ns': stamp, 'segment': 0,
                   'pose': {'x': 1. + index/10, 'y': 2., 'yaw': -index/10}}
            stream.write(json.dumps(row) + '\n')
    session = extract_recording(run, '必经走廊并停下，面对走廊')
    assert session['navigation_mode'] == 'mapped'
    assert session['telemetry']['frames'][-1]['map_pose']['x'] == 2.
    refs = [session['frames'][0]['id'], session['frames'][-1]['id']]

    def model(stage, prompt, images, output, record):
        context = json.loads(prompt.task)
        assert context['site_map']['layout']['observed_cells'] == 7
        assert run/'teaching-map.png' in images
        assert '连续行走写成一个 navigation 步骤' in prompt.instructions
        assert '把明确的路线转弯拆为' not in prompt.instructions
        return json.dumps({'title': '走到走廊', 'goal': '面对走廊', 'uncertainties': [],
            'steps': [{'kind': 'navigation', 'action': '走到走廊', 'target': '走廊',
                'success_condition': '面向走廊', 'vln_instruction': '停在走廊并面向前方',
                'evidence': refs, 'arrival_heading': '走廊前方', 'required_passage': True,
                'stage': {'entry_condition': '从起点出发', 'entry_evidence': refs[:1],
                          'exit_evidence': refs[-1:], 'execution_instruction': '走到走廊并停稳'},
                'capability_id': None}]})

    draft = learn_evidence(session, run, '', 'test', model_call=model,
                           require_heading=True, require_stages=True)
    package = run/'task.zip'
    export_memory(package, run, '到走廊', 1, draft)
    with ZipFile(package) as archive:
        task = json.loads(archive.read('task.json'))
        assert archive.read('map/teaching-map.png') == (run/'teaching-map.png').read_bytes()
    assert task['mapped_route']['map'] == site
    assert task['mapped_route']['source'] == 'demonstration_tracked_in_selected_site_map'
    assert task['mapped_route']['stages'][0]['destination']['target'] == draft['task']['steps'][0]['target']
    last, = task['mapped_route']['stages'][0]['goals']
    assert last['required_passage'] is True
    assert (last['x_m'], last['y_m'], last['yaw_rad']) == (2., 2., -1.)
    poses = json.loads((run/'demonstration-map-poses.json').read_bytes())
    poses[-1]['segment'] = 1
    write_json(run/'demonstration-map-poses.json', poses)
    with pytest.raises(ValueError, match='连续的同图定位'):
        compile_recorded_map_route(run, session, draft['task'])


def test_relearn_reports_missing_or_reversed_demonstrated_turn():
    changes = [{"from_frame": "F03", "to_frame": "F04", "heading_change_deg": -35.},
               {"from_frame": "F04", "to_frame": "F05", "heading_change_deg": -40.}]
    step = {"kind": "navigation", "action": "进入下一段走廊", "evidence": ["F03", "F04", "F05"]}
    task = {"steps": [step]}
    for instruction in ("继续直行", "在转角向左转"):
        step["vln_instruction"] = instruction
        assert "实测为右转" in turn_conflict(task, changes)
    step["vln_instruction"] = "在转角向右转，面向下一段走廊"
    assert not turn_conflict(task, changes)


def test_rejects_joint_stream_that_ended_before_teaching_stopped(workspace):
    run = new_run(workspace / "runs")
    record_fixture(run, gap=True)
    with pytest.raises(ValueError, match="结束附近缺少必要反馈"):
        extract_recording(run)


def test_upper_joint_tool_accepts_typed_targets_and_rejects_raw_ros():
    parameters = {"joint": "FL_KNEE_Joint", "delta_rad": -.12, "max_velocity_rad_s": .08}
    validate_parameters("upper_joint", parameters)
    with pytest.raises(ValueError):
        validate_parameters("upper_joint", {**parameters, "delta_rad": float("nan")})
    with pytest.raises(ValueError):
        validate_parameters("upper_joint", {**parameters, "effort": 20})


def test_first_robot_capture_clock_estimates_are_kept_as_coarse_evidence(workspace):
    run = new_run(workspace / "runs")
    record_fixture(run)
    write_json(run / "joint-sync.json", {
        "start": {"mc_minus_brain_ns": 31_827_964, "uncertainty_ns": 184_364_950},
        "end": {"mc_minus_brain_ns": 34_793_270, "uncertainty_ns": 147_114_400},
    })
    session = extract_recording(run)
    alignment = session["telemetry"]["time_alignment"]
    assert alignment["quality"] == "segment_only"
    assert alignment["uncertainty_ns"] == 187_330_256
    summaries = session["telemetry"]["frames"]
    assert any(row["joint_change"] and row["joint_change"]["samples"] >= 2 for row in summaries)


def test_detached_board_run_has_persistent_terminal_result_after_client_exits(workspace):
    session = "20261110_174447_teaching_01234567"
    cli = [sys.executable, str(ROOT / "tools" / "t1_agent.py"), "--workdir", str(workspace)]
    start = subprocess.run(cli + ["run", "absent-cue", "--intrinsics", "unused.json", "--run-id", session, "--detach"],
                           input=b"\n", capture_output=True, check=True)
    assert json.loads(start.stdout)["status"] == "launched"
    result = workspace / "runs" / session / "result.json"
    deadline = time.monotonic() + 5
    while not result.is_file() and time.monotonic() < deadline:
        time.sleep(.05)
    reply = subprocess.check_output(cli + ["run-status", session])
    terminal = json.loads(reply)
    assert terminal["status"] == "blocked"
    assert "任务记忆" in terminal["error"]


def test_run_event_reader_retains_offset_across_interrupted_reads(monkeypatch):
    monkeypatch.syspath_prepend(str(ROOT / "tools"))
    from t1_agent_remote import read_run_events

    first = b'{"event":"voice_armed"}\n'
    second = b'{"event":"decision"}\n'
    buffer = first + second[:8]
    sftp = SimpleNamespace(open=lambda *args: io.BytesIO(buffer))
    events = []
    offset = read_run_events(sftp, "/run", 0, events.append)
    assert offset == len(first) and events == [{"event": "voice_armed"}]
    buffer = first + second
    assert read_run_events(sftp, "/run", offset, events.append) == len(buffer)
    assert events == [{"event": "voice_armed"}, {"event": "decision"}]


def test_clock_probe_uses_high_resolution_round_trip_and_ignores_zero_ticks(monkeypatch):
    monkeypatch.syspath_prepend(str(ROOT / "tools"))
    import t1_agent_remote as remote

    samples = [(1000 * i, 1000 * i + (20 if i % 7 else 0)) for i in range(14)]
    ticks = iter(tick for window in samples for tick in window)
    monkeypatch.setattr(remote, "time", SimpleNamespace(perf_counter_ns=lambda: next(ticks)))
    closed = []

    def board(rows, offset):
        replies = iter(["ready\n", *(f"{(before + after) // 2 + offset}\n" for before, after in rows)])
        stdin = SimpleNamespace(write=lambda request: None, flush=lambda: None)
        stdout = SimpleNamespace(readline=lambda: next(replies), channel=SimpleNamespace(close=lambda: closed.append(offset)))
        return SimpleNamespace(client=SimpleNamespace(exec_command=lambda *args, **kwargs: (stdin, stdout, None)))

    result = remote.measure_clock_pair(board(samples[:7], 10_000), board(samples[7:], 10_030))
    assert result["mc_minus_brain_ns"] == 30
    assert result["uncertainty_ns"] == 20
    assert closed == [10_000, 10_030]
