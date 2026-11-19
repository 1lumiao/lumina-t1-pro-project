"""One owned factory MANUAL map per recording; persistent receipts prevent replay."""
import json
import time
from uuid import uuid4

from .teaching_session import write_json
from .t1_factory_map import archive_map


class FactoryRequestRejected(RuntimeError):
    """A received negative reply, distinct from an unknown/timeout outcome."""
    def __init__(self, detail):
        self.detail = detail
        super().__init__('原厂建图请求失败：' + detail['message'])


class TeachingMap:
    def __init__(self, run, backend, archive):
        self.run, self.backend, self.archive = run, backend, archive
        self.file = run / 'teaching-map.json'
        self.value = json.loads(self.file.read_bytes()) if self.file.is_file() else None

    def persist(self):
        temporary = self.file.with_suffix('.tmp')
        write_json(temporary, self.value)
        temporary.replace(self.file)

    def saved(self):
        if self.value['status'] == 'saved':
            return True
        candidates = [m for m in self.backend.maps() if m['map_name'] == self.value['map_name']
                      and m['map_id'] not in self.value['baseline_map_ids']]
        if not candidates:
            return False
        if len(candidates) != 1:
            raise RuntimeError('本次地图名称对应多个新 ID，保留记录等待核对')
        metadata, png = self.backend.data(candidates[0]['map_id'])
        if metadata['map_id'] != candidates[0]['map_id'] or metadata['map_name'] != self.value['map_name']:
            raise RuntimeError('原厂保存地图身份与本次示教不一致')
        identity = archive_map(self.archive, metadata, png)
        (self.run / 'teaching-map.png').write_bytes(png)
        write_json(self.run / 'teaching-map-metadata.json', metadata)
        self.value.update(status='saved', map=identity, navigation_ready=False,
                          navigation_status='map_saved_localization_and_route_alignment_pending')
        self.persist()
        return True

    def command(self, action):
        if action != 'start' and self.value is None:
            return {'status': 'not_requested'}  # Old recordings remain intact.
        self.reconcile_terminal()
        if self.value and self.value['status'] in ('cancelled', 'failed') and action != 'cancel':
            raise RuntimeError('原厂已结束本次建图，不能继续使用旧图轨迹；请保持原厂手机 App 连接，结束并保留记录后重新开始示教（App 断连 120 秒会取消建图）')
        if action == 'start':
            if self.value is None or self.value['status'] == 'start_rejected':
                if self.value and self.value['recording_boot_id'] != self.backend.boot_id():
                    raise RuntimeError('本次录制后机器人已重启，请开始新的示教')
                self.backend.start_modules()
                self.backend.wait_start_ready()
                current = self.backend.observe()
                if current.get('stage') == 1 and current.get('state') == 1:
                    if self.value and current.get('task_id') == self.value['task_id']:
                        self.value.update(status='building', factory_state=current)
                        self.persist()
                        return self.value
                    raise RuntimeError('原厂已有正在进行的建图任务，未接管或覆盖')
                if self.value is None:
                    self.value = {'schema_version': 1, 'session_id': self.run.name,
                        'task_id': uuid4().hex, 'map_name': 'teaching_' + self.run.name,
                        'recording_boot_id': self.backend.boot_id(),
                        'baseline_map_ids': [m['map_id'] for m in self.backend.maps()],
                        'mapping_type': 'manual', 'navigation_ready': False}
                self.value['status'] = 'start_requested'
                self.persist()  # Persist intent before the external mutation.
                self.send('start')
            elif self.value['status'] not in ('start_requested', 'building'):
                raise RuntimeError('本次示教建图已结束；新录制会自动建立另一张地图')
            state = self.backend.wait_for(lambda s: s.get('task_id') == self.value['task_id']
                and s.get('stage') == 1 and s.get('state') == 1)
            self.value.update(status='building', factory_state=state)
            self.persist()
        elif action == 'save':
            if self.value['status'] == 'saved':
                return self.finish_alignment()
            if self.value['status'] not in ('building', 'save_requested'):
                raise RuntimeError('本次示教没有可保存的建图会话')
            if self.value['status'] == 'building':
                state = self.backend.observe()
                self.require_owner(state)
                self.value.update(status='save_requested', factory_state=state)
                self.persist()
                self.send('save')
            # A retry checks the saved map and never resends an uncertain SAVE.
            self.backend.wait_saved(self.saved)
            return self.finish_alignment()
        elif action == 'cancel':
            if self.value['status'] in ('saved', 'cancelled'):
                return self.value
            if self.value['status'] == 'cancel_requested':
                raise RuntimeError('取消回执尚未确认，未重复发送')
            self.require_owner(self.backend.observe())
            self.value['status'] = 'cancel_requested'
            self.persist()
            self.send('cancel')
            self.value['status'] = 'cancelled'
            self.persist()
        else:
            raise ValueError('未知建图操作')
        return self.value

    def reconcile_terminal(self):
        """Capture persists terminal messages even when a short-lived client missed them."""
        if not self.value or self.value['status'] not in ('building', 'start_requested', 'cancel_requested', 'save_requested'):
            return
        snapshot = self.run / 'mapping-trajectory.json'
        try:
            state = json.loads(snapshot.read_bytes())
        except FileNotFoundError:
            return
        if state.get('task_id') != self.value['task_id']:
            return
        terminal = ('cancelled' if state.get('stage') == 3 and state.get('state') == 2 else
                    'failed' if state.get('stage') == 1 and state.get('state') == 3 else None)
        if terminal:
            self.value.update(status=terminal, factory_state={k:state.get(k) for k in ('task_id','stage','state','mapping_type')},
                              terminal_received_ns=state.get('received_ns'), navigation_ready=False)
            self.persist()

    def finish_alignment(self):
        if not self.value.get('alignment'):
            if self.value.get('recording_boot_id') != self.backend.boot_id():
                raise RuntimeError('示教后机器人已重启，旧里程计不能与当前定位直接对齐；地图和录像已保留，需要重新示教')
            self.backend.start_modules()
            self.value['alignment'] = self.backend.alignment(self.value['map'])
            self.value['navigation_status'] = 'aligned_waiting_for_learned_route'
            self.persist()
        return self.value

    def require_owner(self, state):
        if state.get('task_id') != self.value['task_id'] or state.get('stage') != 1 or state.get('state') != 1:
            raise RuntimeError('当前建图任务不属于本次示教，未保存或取消其他任务')

    def send(self, action):
        try:
            receipt = self.backend.command(action, self.value['task_id'], self.value['map_name'])
        except FactoryRequestRejected as error:
            self.value.setdefault('request_failures', []).append({'action': action, **error.detail})
            if action == 'start':
                self.value['status'] = 'start_rejected'
            self.persist()
            raise
        self.value[action + '_receipt'] = receipt
        self.persist()
        if receipt.get('task_id') not in ('', self.value['task_id']):
            raise RuntimeError('原厂建图回执任务编号不一致')


class FactoryMapBackend:
    def __init__(self, *, latched_build_state=False):
        self.latched_build_state = latched_build_state

    def wait_start_ready(self, timeout=35.):
        """YAMO start returns before SLAM exposes its downstream services."""
        from rosidl_runtime_py.utilities import get_service
        dependencies = {
            '/slam/mapping/start': 'aimdk_msgs/srv/StartMapping',
            '/slam/localization/stop': 'aimdk_msgs/srv/StopLocalization',
            '/aimdk_5Fmsgs/srv/MapCommand': 'aimdk_msgs/srv/MapCommand',
        }
        clients = {}
        try:
            for service, kind in dependencies.items():
                clients[service] = self.node.create_client(get_service(kind), service)
            deadline = time.monotonic() + timeout
            while True:
                missing = [name for name, client in clients.items() if not client.service_is_ready()]
                if not missing:
                    return
                if time.monotonic() >= deadline:
                    raise RuntimeError('正在等待原厂建图启动：' + '、'.join(missing) + '；尚未发送建图请求，可重试开始示教')
                self.ros.spin_once(self.node, timeout_sec=.1)
        finally:
            for client in clients.values():
                self.node.destroy_client(client)

    def boot_id(self):
        from pathlib import Path
        return Path('/proc/sys/kernel/random/boot_id').read_text().strip()

    def start_modules(self):
        """Start missing factory applications only on explicit new teaching."""
        from pathlib import Path
        import subprocess
        for app, folder, binary in (('slam','/robot/software/aimrt_slam/bin','aimrt_main'),
                                    ('map_manager','/robot/software/map_manager/bin','map_manager')):
            running=False
            for process in Path('/proc').iterdir():
                if not process.name.isdecimal():continue
                try:
                    command=(process/'cmdline').read_bytes().split(b'\0')[0].decode()
                    if Path(command).name==binary and (process/'cwd').resolve()==Path(folder):
                        running=True;break
                except (OSError,UnicodeError):continue
            if not running:
                try:
                    subprocess.run(['yamo','em','start-app',app],check=True,capture_output=True,timeout=20)
                except (OSError,subprocess.SubprocessError) as error:
                    raise RuntimeError('原厂应用启动未完成：'+app) from error

    def __enter__(self):
        import rclpy
        rclpy.init()
        node = rclpy.create_node('lumina_teaching_map', enable_rosout=False, start_parameter_services=False)
        return self.attach(node)

    def attach(self, node):
        import rclpy
        from aimdk_msgs.msg import MapBuildState
        self.ros, self.node = rclpy, node
        self.state = {}
        self.clients = {}
        def receive(msg):
            self.state = {k: getattr(msg, k) for k in ('task_id', 'stage', 'state', 'mapping_type')}
        qos = 10
        if self.latched_build_state:
            from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
            qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.subscription = self.node.create_subscription(MapBuildState, '/aima/map/build_state', receive, qos)
        return self

    def __exit__(self, *args):
        self.node.destroy_node()
        self.ros.shutdown()

    def request(self, name, configure=None):
        from rosidl_runtime_py.utilities import get_service
        if name not in self.clients:
            kind = get_service('aimdk_msgs/srv/' + name)
            self.clients[name] = (kind, self.node.create_client(kind, '/aimdk_5Fmsgs/srv/' + name))
        kind, client = self.clients[name]
        if not client.wait_for_service(timeout_sec=5):
            raise RuntimeError('原厂建图服务未就绪：' + name)
        request = kind.Request()
        request.header.header.stamp = self.node.get_clock().now().to_msg()
        if configure:
            configure(request)
        future = client.call_async(request)
        self.ros.spin_until_future_complete(self.node, future, timeout_sec=12)
        result = future.result() if future.done() else None
        if result is None:
            raise RuntimeError('原厂建图回执未返回，保留会话且不自动重发：' + name)
        if result.header.header.code != 0 or result.header.status.value not in (0, 1):
            raise FactoryRequestRejected({'service': name, 'code': result.header.header.code,
                'status': result.header.status.value, 'message': result.header.message})
        return result

    def observe(self):
        end = time.monotonic() + 1.
        while time.monotonic() < end:
            self.ros.spin_once(self.node, timeout_sec=.1)
        return self.state

    def wait_for(self, predicate):
        end = time.monotonic() + 30
        while time.monotonic() < end:
            self.ros.spin_once(self.node, timeout_sec=.1)
            if predicate(self.state):
                return self.state
        raise RuntimeError('原厂尚未确认本次建图已开始；保留会话，重试只查询状态')

    def wait_saved(self, predicate):
        end = time.monotonic() + 45
        while time.monotonic() < end:
            if predicate():
                return
            self.ros.spin_once(self.node, timeout_sec=.2)
        raise RuntimeError('地图保存尚未完成，录像已保留；重试仅查询本次新地图')

    def command(self, action, task_id, name):
        def configure(request):
            request.command = {'start': request.COMMAND_START, 'save': request.COMMAND_SAVE,
                               'cancel': request.COMMAND_CANCEL}[action]
            request.mapping_type = request.MAPPING_TYPE_MANUAL
            request.task_id, request.map_name = task_id, name
        result = self.request('MapCommand', configure)
        return {k: getattr(result, k) for k in ('task_id', 'map_name', 'save_time')}

    def maps(self):
        return [{k: getattr(row, k) for k in ('map_id', 'map_name', 'create_utc_time')}
                for row in self.request('GetMapList').map_meta_infos]

    def data(self, map_id):
        from rosidl_runtime_py.convert import message_to_ordereddict
        result = self.request('GetMapData', lambda r: setattr(r, 'map_id', map_id))
        metadata = {k: getattr(result.map_meta_info, k) for k in ('map_id', 'map_name', 'create_utc_time')}
        metadata['map_info'] = message_to_ordereddict(result.map_info)
        return metadata, bytes(result.png_data)

    def alignment(self, identity):
        from pathlib import Path
        from .t1_visual_runtime import Robot
        from .t1_native_navigation import FactoryNavigation
        from .t1_map_navigation import MapNavigation
        root=Path(__file__).resolve().parents[2]
        robot=Robot(self.node,json.loads((root/'configs/t1_agent_rgbd.json').read_bytes()),False)
        native=FactoryNavigation(robot)
        mapped=MapNavigation(native,identity)
        robot.spin(.4)
        mapped.prepare()
        return mapped.alignment()


def teaching_map_command(workspace, run, action):
    from fcntl import LOCK_EX, LOCK_NB, flock
    if not (run / 'capture-status.json').is_file():
        raise ValueError('先启动本次示教录制')
    with (workspace / 'runs/.mapping.lock').open('a') as lock:
        flock(lock, LOCK_EX | LOCK_NB)
        with FactoryMapBackend() as backend:
            return TeachingMap(run, backend, workspace / 'data/maps/factory').command(action)
