"""A recording owns exactly one new map, including lost replies and retries."""
import io
import json
from pathlib import Path
from tempfile import TemporaryDirectory

import pytest
from PIL import Image
from lumina.t1_teaching_map import TeachingMap, FactoryMapBackend, FactoryRequestRejected


@pytest.fixture
def workspace():
    with TemporaryDirectory(prefix='lumina-map-') as directory:
        yield Path(directory)


class Backend:
    def wait_start_ready(self):
        pass

    def boot_id(self):
        return 'recording-boot'

    def start_modules(self):
        pass

    def __init__(self):
        self.state = {}
        self.catalog = [{'map_id': 'old', 'map_name': 'old_map'}]
        self.calls = []
        self.lose = None
        self.data_id = 'new'

    def observe(self):
        return self.state

    def maps(self):
        return self.catalog

    def command(self, action, ident, name):
        self.calls.append((action, ident))
        if action == 'start':
            self.state = {'task_id': ident, 'stage': 1, 'state': 1}
        elif action == 'save':
            self.catalog.append({'map_id': 'new', 'map_name': name})
        elif action == 'cancel':
            self.state['state'] = 2
        if action == self.lose:
            raise RuntimeError('reply lost')
        return {'task_id': ident, 'map_name': name, 'save_time': 1}

    def wait_for(self, predicate):
        assert predicate(self.state)
        return self.state

    def wait_saved(self, predicate):
        assert predicate()

    def data(self, ident):
        image = io.BytesIO()
        Image.new('L', (10, 12), 255).save(image, format='PNG')
        return {'map_id': self.data_id, 'map_name': self.catalog[-1]['map_name'],
                'map_info': {'width': 10, 'height': 12}}, image.getvalue()

    def alignment(self, identity):
        return {'map_id':identity['map_id'],'source':'factory_localization_and_same_stamp_odometry',
                'map_from_odom':{'x_m':0.,'y_m':0.,'yaw_rad':0.},'source_ns':1}


def test_start_save_and_retries_keep_same_map_and_old_maps(workspace):
    run = workspace / 'recording'; run.mkdir()
    backend = Backend()
    def session():
        return TeachingMap(run, backend, workspace / 'maps')
    initial = session().command('start')
    assert session().command('start')['task_id'] == initial['task_id']
    result = session().command('save')
    assert result['status'] == 'saved' and result['map']['map_id'] == 'new'
    assert result['navigation_ready'] is False
    assert session().command('save') == result
    assert session().command('cancel') == result
    assert [c[0] for c in backend.calls] == ['start', 'save']
    assert backend.catalog[0]['map_id'] == 'old'
    assert (run / 'teaching-map.png').is_file()
    with pytest.raises(RuntimeError):
        session().command('start')


@pytest.mark.parametrize('aligned_before_reboot', [False, True])
def test_reboot_cannot_realign_old_odometry_but_keeps_finished_alignment(workspace, aligned_before_reboot):
    backend = Backend()
    owner = TeachingMap(workspace, backend, workspace / 'maps')
    owner.command('start')
    owner.command('save')
    if not aligned_before_reboot:
        owner.value.pop('alignment')
        owner.persist()
    backend.boot_id = lambda: 'next-boot'
    restored = TeachingMap(workspace, backend, workspace / 'maps')
    if aligned_before_reboot:
        assert restored.command('save')['alignment'] == owner.value['alignment']
    else:
        with pytest.raises(RuntimeError, match='旧里程计'):
            restored.command('save')
    assert [c[0] for c in backend.calls] == ['start', 'save']


@pytest.mark.parametrize('action', ['start', 'save'])
def test_lost_reply_is_reconciled_without_resending(workspace, action):
    backend = Backend()
    def session():
        return TeachingMap(workspace, backend, workspace / 'maps')
    if action == 'save':
        session().command('start')
    backend.lose = action
    with pytest.raises(RuntimeError, match='reply lost'):
        session().command(action)
    result = session().command(action)
    assert result['status'] == ('building' if action == 'start' else 'saved')
    assert [c[0] for c in backend.calls].count(action) == 1


def test_foreign_mapping_is_never_started_saved_or_cancelled(workspace):
    backend = Backend()
    backend.state = {'task_id': 'foreign', 'stage': 1, 'state': 1}
    with pytest.raises(RuntimeError):
        TeachingMap(workspace, backend, workspace / 'maps').command('start')
    assert not backend.calls
    backend.state = {}
    owner = TeachingMap(workspace, backend, workspace / 'maps')
    owner.command('start')
    backend.state['task_id'] = 'foreign'
    for action in ('save', 'cancel'):
        with pytest.raises(RuntimeError):
            owner.command(action)
    assert len(backend.calls) == 1


def test_wrong_saved_map_not_bound_to_recording(workspace):
    backend = Backend()
    owner = TeachingMap(workspace, backend, workspace / 'maps')
    owner.command('start')
    backend.data_id = 'old'
    with pytest.raises(RuntimeError):
        owner.command('save')
    assert json.loads((workspace / 'teaching-map.json').read_bytes())['status'] == 'save_requested'


def test_legacy_recording_does_not_create_map_on_save(workspace):
    backend = Backend()
    assert TeachingMap(workspace, backend, workspace / 'maps').command('save')['status'] == 'not_requested'
    assert not backend.calls


@pytest.mark.parametrize('matching_task', [True, False])
def test_captured_cancellation_is_reconciled_without_restarting_or_cancelling_again(workspace, matching_task):
    backend = Backend()
    owner = TeachingMap(workspace, backend, workspace / 'maps')
    owner.command('start')
    snapshot = {'task_id':owner.value['task_id'] if matching_task else 'another-task',
                'stage':3,'state':2,'received_ns':123,'mapping_type':0}
    (workspace/'mapping-trajectory.json').write_text(json.dumps(snapshot),encoding='utf-8')
    if matching_task:
        with pytest.raises(RuntimeError, match='App 断连 120 秒'):
            owner.command('start')
        assert owner.value['status']=='cancelled'
        assert owner.command('cancel')['status']=='cancelled'
        with pytest.raises(RuntimeError, match='原厂已结束'):
            owner.command('save')
    else:
        assert owner.command('start')['status']=='building'
    assert [c[0] for c in backend.calls]==['start']


def test_cold_start_waits_for_downstream_before_recording_request(workspace):
    backend = Backend()
    def not_ready():
        raise RuntimeError('SLAM not ready')
    backend.wait_start_ready = not_ready
    owner = TeachingMap(workspace, backend, workspace / 'maps')
    with pytest.raises(RuntimeError, match='not ready'):
        owner.command('start')
    assert not backend.calls and not owner.file.exists()
    backend.wait_start_ready = lambda: None
    assert owner.command('start')['status'] == 'building'


@pytest.mark.parametrize('running_owner', [None, 'same', 'foreign'])
def test_explicit_rejection_retries_same_task_and_reconciles_running_owner(workspace, running_owner):
    backend = Backend()
    original = backend.command
    def rejected(action, task_id, name):
        raise FactoryRequestRejected({'service':'MapCommand','code':2002,'status':2,'message':'not ready'})
    backend.command = rejected
    owner = TeachingMap(workspace, backend, workspace / 'maps')
    with pytest.raises(FactoryRequestRejected):
        owner.command('start')
    recorded = json.loads(owner.file.read_bytes())
    assert recorded['status'] == 'start_rejected'
    assert recorded['request_failures'][0]['code'] == 2002
    backend.command = original
    if running_owner:
        backend.state = {'task_id':recorded['task_id'] if running_owner=='same' else 'foreign', 'stage':1,'state':1}
    restored = TeachingMap(workspace, backend, workspace / 'maps')
    if running_owner == 'foreign':
        with pytest.raises(RuntimeError, match='已有正在进行'):
            restored.command('start')
        assert not backend.calls
    else:
        assert restored.command('start')['task_id'] == recorded['task_id']
        assert len(backend.calls) == (0 if running_owner == 'same' else 1)


@pytest.mark.parametrize('slam_ready_at', [.5, 10.])
def test_service_readiness_waits_for_slam_not_just_map_manager(monkeypatch, slam_ready_at):
    import sys
    from types import SimpleNamespace as S
    from lumina import t1_teaching_map as module
    clock = [0.]
    monkeypatch.setattr(module, 'time', S(monotonic=lambda:clock[0]))
    monkeypatch.setitem(sys.modules, 'rosidl_runtime_py.utilities', S(get_service=lambda name:name))
    created, destroyed = [], []
    def client(kind, name):
        value = S(service_is_ready=lambda: not name.startswith('/slam/') or clock[0]>=slam_ready_at)
        created.append(value)
        return value
    def spin(node, timeout_sec):
        clock[0] += timeout_sec
    backend = FactoryMapBackend()
    backend.node = S(create_client=client,destroy_client=destroyed.append)
    backend.ros = S(spin_once=spin)
    if slam_ready_at > 1.:
        with pytest.raises(RuntimeError, match='尚未发送'):
            backend.wait_start_ready(timeout=1.)
    else:
        backend.wait_start_ready(timeout=1.)
        assert clock[0]>=slam_ready_at
    assert destroyed == created and len(created)==3


def test_memory_package_preserves_map_identity_and_assets(workspace):
    from zipfile import ZipFile
    from lumina.teaching_memory import export_memory
    backend = Backend()
    owner = TeachingMap(workspace, backend, workspace / 'maps')
    owner.command('start'); mapping = owner.command('save')
    Image.new('RGB', (8, 8)).save(workspace / 'F01.png')
    session = {'session_id': workspace.name, 'frames': [{'id': 'F01', 'offset_ms': 0}], 'teaching_map': mapping}
    (workspace / 'session.json').write_text(json.dumps(session), encoding='utf-8')
    draft = {'session_id': workspace.name, 'task': {'steps': [{'evidence': ['F01']}]}}
    package = workspace / 'task.zip'
    export_memory(package, workspace, 'test', 1, draft)
    with ZipFile(package) as archive:
        assert json.loads(archive.read('task.json'))['teaching_map'] == mapping
        assert archive.read('map/teaching-map.png') == (workspace / 'teaching-map.png').read_bytes()


def test_mapped_recording_cannot_silently_execute_old_visual_pipeline(workspace, monkeypatch):
    import sys
    from zipfile import ZipFile
    from types import SimpleNamespace
    from lumina.t1_visual_runtime import execute_task
    monkeypatch.setitem(sys.modules, 'rclpy', SimpleNamespace())
    package = workspace / 'task.zip'
    with ZipFile(package, 'w') as archive:
        archive.writestr('task.json', json.dumps({'task': {'steps': []},
            'teaching_map': {'status': 'saved', 'navigation_ready': False}}))
    profile = workspace / 'profile.json'; profile.write_text('{}')
    with pytest.raises(ValueError, match='定位与路线锚点'):
        execute_task(package, profile, workspace, None, True, 1, navigation_mode='mapped')
