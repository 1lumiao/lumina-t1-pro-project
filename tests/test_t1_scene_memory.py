import json
import math
from pathlib import Path
from tempfile import TemporaryDirectory

import pytest
from PIL import Image

from lumina.t1_scene_memory import SceneMemory, attach_scene_images


@pytest.fixture
def workspace():
    with TemporaryDirectory(prefix='lumina-scene-') as directory:
        yield Path(directory)


def pose(x=0., y=0., yaw=0.):
    return {'navigation_at_image': {'pose_at_image_map': {'x_m': x, 'y_m': y, 'yaw_rad': yaw}}}


def observation(workspace, stamp, label='红门帘', found=True, association='same'):
    image = workspace / (str(stamp) + '.png')
    Image.new('RGB', (24, 24), (stamp, 10, 20)).save(image)
    return image, {'scene_anchor': {'label': label, 'association': association},
        'grounding_seed': {'objects': [{'label': label, 'found': found,
                                        'bbox_2d': [100, 100, 900, 900] if found else None}]}}


def test_loss_and_similar_background_preserve_first_identity_and_real_images(workspace):
    memory = SceneMemory(workspace)
    step = {'target': '走廊', 'route': [{'landmark': '红门帘'}, {'landmark': '电梯'}]}
    memory.begin(1, 0, step)
    image, assessment = observation(workspace, 10)
    memory.observe(image, 10, pose(), assessment)
    plan = {'navigation_binding': {'status': 'ready', 'landmark': '红门帘',
            'look_at_body': {'forward_m': 2., 'left_m': 0.}},
            'navigation_intent': {'expected_view': '右侧通道居中'}, 'parameters': {'yaw_rad': -1.57}}
    memory.record_plan(plan, pose())
    image, assessment = observation(workspace, 20, '蓝色背景', association='uncertain')
    memory.observe(image, 20, pose(1., 0., -math.pi / 2), assessment)
    context = memory.context(pose(1., 0., -math.pi / 2), 20)
    assert context['anchor_label'] == '红门帘'
    assert context['association'] == 'lost_or_uncertain_identity_preserved'
    assert context['estimated_target']['current_body']['left_m'] == pytest.approx(1.)
    assert context['estimated_target']['current_body']['forward_m'] == pytest.approx(0., abs=1e-9)
    assert context['images'][0]['capture_ns'] == 10
    assert context['images'][0]['actual_motion_to_current']['yaw_rad'] == -math.pi / 2
    assert context['last_plan']['state'] == 'planned_not_executed'
    images = [image]
    attached = attach_scene_images(context, workspace, images)
    assert len(images) == 2 and images[-1].read_bytes() == (workspace / '10.png').read_bytes()
    assert attached['images'][0]['file'].startswith('history-anchor-')
    assert 'path' not in attached['images'][0]
    assert memory.begin(1, 1, step)
    context = memory.context(pose(), 30)
    assert context['anchor_label'] is None and context['estimated_target'] is None
    assert context['active_route_item']['landmark'] == '电梯'
    assert context['images'][-1]['capture_ns'] == 20  # Transition view is retained, old target is not.
    memory.begin(2, 0, {'target': '办公室', 'route': []})
    assert memory.context(pose(), 30)['stage_target'] == '办公室'


def test_unseen_or_unconfirmed_model_label_cannot_create_an_anchor(workspace):
    memory = SceneMemory(workspace)
    memory.begin(1, 0, {'target': '门洞'})
    image, assessment = observation(workspace, 10, found=False)
    memory.observe(image, 10, pose(), assessment)
    assert memory.anchor is None
    image, assessment = observation(workspace, 15, association='uncertain')
    memory.observe(image, 15, pose(), assessment)
    assert memory.anchor is None
    image, assessment = observation(workspace, 20)
    assessment['scene_anchor']['label'] = '模型另猜的门'
    memory.observe(image, 20, pose(), assessment)
    assert memory.anchor is None


def test_no_camera_pose_does_not_invent_spatial_tracking(workspace):
    memory = SceneMemory(workspace)
    memory.begin(1, 0, {'target': '门洞'})
    image, assessment = observation(workspace, 10)
    memory.observe(image, 10, {'odometry': {'x_m': 8, 'y_m': 8, 'yaw_rad': 0}}, assessment)
    memory.record_plan({'navigation_binding': {'status': 'ready', 'landmark': '红门帘',
        'look_at_body': {'forward_m': 2, 'left_m': 0}}}, {})
    context = memory.context({}, 20)
    assert context['estimated_target'] is None
    assert context['images'][0]['actual_motion_to_current'] is None


@pytest.mark.parametrize('map_status', ['building', 'cancelled', 'saved'])
def test_scene_learning_preserves_old_map_evidence_without_requiring_map_alignment(workspace, map_status):
    from test_t1_teaching_workflow import record_fixture
    from lumina.t1_teaching_evidence import extract_recording
    from lumina.teaching_memory import export_memory
    from zipfile import ZipFile
    record_fixture(workspace)
    identity = {'status': map_status, 'task_id': 'old-session', 'navigation_ready': False}
    mapping = workspace / 'teaching-map.json'
    original = json.dumps(identity).encode()
    mapping.write_bytes(original)
    session = extract_recording(workspace)
    assert session['navigation_mode'] == 'scene'
    assert session['archived_teaching_map'] == identity and 'teaching_map' not in session
    assert mapping.read_bytes() == original
    package = workspace / 'task.zip'
    export_memory(package, workspace, '场景任务', 1, {'session_id': workspace.name,
        'task': {'steps': [{'evidence': ['F01']}]}})
    with ZipFile(package) as archive:
        data = json.loads(archive.read('task.json'))
    assert data['navigation_mode'] == 'scene'
    assert data['archived_teaching_map'] == identity
    assert 'mapped_route' not in data and 'teaching_map' not in data


def test_empty_model_annotation_does_not_reject_complete_stage():
    from test_teaching_session import model_plan
    from lumina.teaching_session import parse_proposal
    plan = model_plan()
    stage = {'entry_condition': 'At doorway', 'entry_evidence': ['F01'], 'exit_evidence': ['F01'],
             'execution_instruction': 'Approach the visible doorway', 'execution_instruction_note': None}
    plan['steps'][0]['stage'] = stage
    session = {'frames': [{'id': 'F01', 'offset_ms': 0}], 'notes': ''}
    parsed = parse_proposal(json.dumps(plan), session, {}, require_stages=True)
    assert 'execution_instruction_note' not in parsed['steps'][0]['stage']
    assert parsed['steps'][0]['stage']['execution_instruction'] == stage['execution_instruction']
    del stage['entry_condition']
    with pytest.raises(ValueError, match='阶段需要'):
        parse_proposal(json.dumps(plan), session, {}, require_stages=True)
