import base64
from contextlib import contextmanager
from http.client import HTTPResponse
import json
from pathlib import Path
from queue import Queue
import socket
import subprocess
import sys
from threading import Event, Thread
from time import monotonic, sleep
from urllib.request import urlopen

import numpy as np
import pytest

from lumina.t1_handoff_observation import BAG_TRANSFER_READY, MODEL, FrameQueue
from lumina.t1_program_perception import ProgramPerception
from lumina.t1_remote_handoff import RemoteHandoffEngine, RemoteHandoffObserver
from t1_handoff_observe import HandoffServer
from t1_windows_vision_server import ReverseBridge, VisionRequest, VisionServer
from test_t1_handoff_observation import CARRY, delivery_scene, scene


ROOT = Path(__file__).resolve().parents[1]
FRAME = 100_000_000


@contextmanager
def serving(server):
    with server:
        worker = Thread(target=server.serve_forever, kwargs={'poll_interval': .01})
        worker.start()
        try:
            yield f'http://127.0.0.1:{server.server_port}'
        finally:
            server.shutdown()
            worker.join()


def packet(names, index=1, step=3, **overrides):
    return {'model': MODEL, 'run_id': 'demo', 'step': step, 'request_id': f'{step}-{index}',
            'facts': names, 'after_ns': index * FRAME, **overrides}


class Vision:
    def __init__(self):
        self.stages, self.stamps = [], []

    def start(self, *, track_bag=False):
        self.stages.append(track_bag)

        def infer(rgb, stamp):
            self.stamps.append(stamp)
            assert rgb.shape == (480, 640, 3) and rgb.dtype == np.uint8
            index = stamp // FRAME
            assert np.allclose(rgb[0, 0], [index, 51, 200], atol=3)
            if track_bag:
                sequence = [(0, None)] * 3 + [(0, 0)] + CARRY
                return delivery_scene(*sequence[index - 6])
            return scene(held=index == 1)
        return infer


def publish(frames, *indices):
    for index in indices:
        frames.publish(index * FRAME, np.full((480, 640, 3), [index, 51, 200], dtype=np.uint8))


def test_camera_proxy_pickup_delivery_and_stage_reset_before_deadline():
    frames, vision = FrameQueue(), Vision()
    engine = RemoteHandoffEngine(vision)
    now = 4 * FRAME
    with serving(VisionServer(('127.0.0.1', 0), engine)) as url:
        with urlopen(url + '/health', timeout=2) as response:
            assert json.load(response) == {'status': 'ok', 'model': MODEL}
        proxy = RemoteHandoffObserver(frames, url, clock_ns=lambda: now, timeout_s=18)
        try:
            publish(frames, 1, 2, 3, 4, 5)
            pickup = packet(['bag_supported', 'giver_released'])
            began = monotonic()
            receipt = proxy.observe(pickup)
            assert monotonic() - began < 2
            assert receipt['facts'] == dict.fromkeys(pickup['facts'], True)
            assert receipt['valid_from_ns'] == 2 * FRAME
            assert receipt['capture_ns'] == receipt['valid_through_ns'] == now
            assert proxy.observe(pickup) == receipt
            with pytest.raises(ValueError, match='编号'):
                proxy.observe({**pickup, 'step': 4})
            assert vision.stamps == [i * FRAME for i in range(1, 5)]

            publish(frames, *range(6, 14))
            now = 13 * FRAME
            ready = proxy.observe(packet([BAG_TRANSFER_READY], 6))
            assert (ready['valid_from_ns'], ready['valid_through_ns']) == (6 * FRAME, 8 * FRAME)
            delivered = proxy.observe(packet(['bag_transferred'], 8))
            assert delivered['facts'] == {'bag_transferred': True}
            assert (delivered['valid_from_ns'], delivered['valid_through_ns']) == (11 * FRAME, now)
            assert vision.stages == [False, True]

            frames.close()
            for run_id, step in [('demo', 4), ('next', 4)]:
                fresh_stage = proxy.observe(packet(['bag_transferred'], 13, step, run_id=run_id,
                                                   request_id=run_id))
                assert fresh_stage['facts'] == {'bag_transferred': None}
                assert 'valid_from_ns' not in fresh_stage
            assert vision.stages == [False, True, True, True]
        finally:
            proxy.close()


def test_proxy_skips_stale_future_frames_and_expires_cached_readiness():
    frames, vision = FrameQueue(), Vision()
    publish(frames, 1, 6, 7, 8, 20)
    frames.close()
    now = 15 * FRAME
    with serving(VisionServer(('127.0.0.1', 0), RemoteHandoffEngine(vision))) as url:
        proxy = RemoteHandoffObserver(frames, url, clock_ns=lambda: now, timeout_s=2)
        try:
            request = packet([BAG_TRANSFER_READY])
            assert proxy.observe(request)['facts'] == {BAG_TRANSFER_READY: True}
            assert vision.stamps == [i * FRAME for i in (6, 7, 8)]
            now = 19 * FRAME
            retry = proxy.observe(request)
            assert retry['capture_ns'] is None and retry['facts'] == {BAG_TRANSFER_READY: None}
            assert len(vision.stamps) == 3
        finally:
            proxy.close()


def test_workbench_archives_the_inference_jpeg_once_and_links_the_receipt(tmp_path, monkeypatch):
    from io import BytesIO
    from PIL import Image
    import t1_windows_vision_server as server

    monkeypatch.setattr(server, 'ROOT', tmp_path)
    run_id = '20261129_220658_teaching_f01b61f7'
    run = tmp_path / 'runs' / f'dialogue_{run_id}'
    run.mkdir(parents=True)
    (run / 'request.json').write_text('{}', encoding='utf-8')
    jpeg = BytesIO()
    Image.new('RGB', (640, 480), (1, 51, 200)).save(jpeg, 'JPEG', quality=90)
    payload = dict(run_id=run_id, step=3, stamp_ns=FRAME, after_ns=FRAME, transfer=False,
                   names=['bag_supported'], image_jpeg_b64=base64.b64encode(jpeg.getvalue()).decode())
    engine = RemoteHandoffEngine(Vision(), record_frame=server.record_workbench_frame)
    receipt = engine.process_frame(payload)
    assert engine.process_frame(payload) == receipt
    path = run / receipt['details']['right_camera_frame']
    assert path.read_bytes() == jpeg.getvalue()
    row = json.loads((path.parent / 'frames.jsonl').read_text(encoding='utf-8'))
    assert (row['frame'], row['stamp_ns'], row['facts']['bag_supported']) == (path.name, FRAME, None)
    assert server.record_workbench_frame('../demo', 3, b'', receipt) is None


@pytest.mark.parametrize('failure', ['unreachable', '503', 'lost_reply'])
def test_remote_failures_return_retryable_503_and_keep_frame_for_retry(tmp_path, failure):
    frames, vision = FrameQueue(), Vision()
    publish(frames, 1)
    frames.close()
    engine = RemoteHandoffEngine(vision)
    server = VisionServer(('127.0.0.1', 0), engine)
    process = engine.process_frame
    payloads = []
    disconnected = failure == 'lost_reply'

    class Reply(VisionRequest):
        def reply(self, code, payload):
            if disconnected:
                self.close_connection = True
                self.connection.shutdown(socket.SHUT_RDWR)
            else:
                super().reply(code, payload)

    server.RequestHandlerClass = Reply

    def unavailable(payload):
        payloads.append(payload)
        if failure == 'lost_reply':
            return process(payload)
        raise OSError('remote inference interrupted')

    engine.process_frame = unavailable
    with serving(server) as live_url:
        # A bound, non-listening socket refuses connections without a port race.
        with socket.socket() as offline:
            offline.bind(('127.0.0.1', 0))
            url = f'http://127.0.0.1:{offline.getsockname()[1]}' if failure == 'unreachable' else live_url
            proxy = RemoteHandoffObserver(frames, url, clock_ns=lambda: FRAME, timeout_s=2)
            request = packet(['giver_released'])
            try:
                with pytest.raises(OSError):
                    proxy.observe(request)
                with serving(HandoffServer(0, proxy)) as board:
                    registry = tmp_path / 'data/perception-models.json'
                    registry.parent.mkdir()
                    registry.write_text(json.dumps({MODEL: {'port': int(board.rsplit(':', 1)[1]),
                                                             'timeout_s': 3}}), encoding='utf-8')
                    result = ProgramPerception(tmp_path).check(
                        [{'model': MODEL, 'facts': {'giver_released': True}}], run_id='demo', step=3,
                        target='pickup', after_ns=FRAME, now_ns=lambda: FRAME, cancelled=lambda: False)
                    assert result['receipts'][0]['retryable'] is True
                    assert '503' in result['receipts'][0]['error']
                if failure != 'unreachable':
                    disconnected = False
                    engine.process_frame = process
                    assert proxy.observe(request)['facts'] == {'giver_released': False}
                    assert vision.stamps == [FRAME]
                    assert base64.b64decode(payloads[0]['image_jpeg_b64']).startswith(b'\xff\xd8')
            finally:
                proxy.close()


def test_trickling_http_headers_share_one_deadline():
    from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

    class Slow(BaseHTTPRequestHandler):
        def do_POST(self):
            self.rfile.read(int(self.headers['Content-Length']))
            try:
                for byte in b'HTTP/1.1 200 OK\r\nContent-Length: 2\r\n\r\n{}':
                    self.wfile.write(bytes([byte]))
                    sleep(.035)
            except OSError:
                pass

    with serving(ThreadingHTTPServer(('127.0.0.1', 0), Slow)) as url:
        frames = FrameQueue()
        publish(frames, 1)
        proxy = RemoteHandoffObserver(frames, url, clock_ns=lambda: FRAME, timeout_s=.20)
        began = monotonic()
        try:
            with pytest.raises(TimeoutError):
                proxy.observe(packet(['bag_supported']))
        finally:
            proxy.close()
        assert monotonic() - began < .8


def test_deadline_expiry_after_processed_frame_returns_latest_receipt():
    frames = FrameQueue()
    publish(frames, 1)
    publish(frames, 2)
    frames.close()
    engine = RemoteHandoffEngine(Vision())
    process = engine.process_frame
    calls = 0

    def slow_second(payload):
        nonlocal calls
        calls += 1
        if calls == 2:
            sleep(.35)
        return process(payload)

    engine.process_frame = slow_second
    with serving(VisionServer(('127.0.0.1', 0), engine)) as url:
        proxy = RemoteHandoffObserver(frames, url, clock_ns=lambda: FRAME, timeout_s=.18)
        try:
            receipt = proxy.observe(packet(['bag_supported']))
        finally:
            proxy.close()
    assert receipt['capture_ns'] == FRAME
    assert receipt['facts'] == {'bag_supported': None}


def test_dns_timeout_is_recoverable_without_replaying_the_frame(monkeypatch):
    frames, vision = FrameQueue(), Vision()
    publish(frames, 1)
    frames.close()
    with serving(VisionServer(('127.0.0.1', 0), RemoteHandoffEngine(vision))) as url:
        proxy = RemoteHandoffObserver(frames, url, clock_ns=lambda: FRAME, timeout_s=.12)
        resolve = socket.getaddrinfo
        release, entered = Event(), Event()
        calls = []
        def lookup(*args, **kwargs):
            calls.append(args)
            entered.set()
            release.wait(2)
            return resolve(*args, **kwargs)
        monkeypatch.setattr(socket, 'getaddrinfo', lookup)
        request = packet(['giver_released'])
        try:
            with pytest.raises(TimeoutError):
                proxy.observe(request)
            assert entered.is_set() and not vision.stamps
            release.set()
            proxy.timeout_s = 2
            assert proxy.observe(request)['facts'] == {'giver_released': False}
            assert len(calls) == 1 and vision.stamps == [FRAME]
        finally:
            release.set()
            proxy.close()


def test_board_remote_cli_needs_no_model_imports_or_assets():
    code = """
import sys
from contextlib import nullcontext
sys.path.insert(0, 'tools')
class BlockModels:
    def find_spec(self, fullname, *args):
        if fullname.split('.')[0] in ('torch', 'mediapipe', 'cv2'):
            raise AssertionError(fullname)
sys.meta_path.insert(0, BlockModels())
import t1_handoff_observe as board
board.load_vision = lambda *a: sys.exit('unexpected model load')
board.factory_frames = lambda *_: nullcontext((board.FrameQueue(), lambda: 1))
class Server:
    def __init__(self, port, observer):
        assert type(observer).__name__ == 'RemoteHandoffObserver'
    def serve_forever(self): pass
board.HandoffServer = lambda *args: nullcontext(Server(*args))
board.main(['--remote-url', 'http://127.0.0.1:35117', '--port', '8001', '--observe-seconds', '1'])
"""
    subprocess.run([sys.executable, '-c', code], cwd=ROOT, check=True, timeout=10)


@pytest.mark.parametrize('extra', [[], ['--remote-url', 'https://localhost:35117'],
                                   ['--remote-url', 'http://:35117'], ['--remote-url', 'http://localhost'],
                                   ['--remote-url', 'http://localhost:65536']])
def test_board_cli_rejects_invalid_local_or_remote_configuration(extra):
    from t1_handoff_observe import main
    with pytest.raises(SystemExit) as exc:
        main(['--port', '8001', '--observe-seconds', '1', *extra])
    assert exc.value.code == 2


def test_reverse_bridge_forwards_reconnects_and_closes_live_channels():
    import paramiko
    from types import SimpleNamespace

    forwards, ready = [], Queue()
    host_key = paramiko.RSAKey.generate(2048)

    class LoopbackPeer(paramiko.ServerInterface):
        def check_auth_none(self, username):
            return paramiko.AUTH_SUCCESSFUL

        def check_port_forward_request(self, address, port):
            forwards.append((address, port))
            return port

    def connect():
        left, right = socket.socketpair()
        client, peer = paramiko.Transport(left), paramiko.Transport(right)
        peer.add_server_key(host_key)
        peer.start_server(event=Event(), server=LoopbackPeer())
        client.start_client(timeout=3)
        client.auth_none('local-test')
        # Signal only after the client's forward handler is installed.
        accept = client.accept
        def first_accept(timeout):
            client.accept = accept
            ready.put(peer)
            return accept(timeout)
        client.accept = first_accept
        return SimpleNamespace(get_transport=lambda: client, close=client.close), None

    with serving(VisionServer(('127.0.0.1', 0), RemoteHandoffEngine(Vision()))) as url:
        bridge = ReverseBridge(connect, int(url.rsplit(':', 1)[1]), 35117)
        bridge.thread.start()
        peers = []
        try:
            for _ in range(2):
                peer = ready.get(timeout=5)
                peers.append(peer)
                channel = peer.open_forwarded_tcpip_channel(('127.0.0.1', 2345), ('127.0.0.1', 35117))
                channel.settimeout(3)
                channel.sendall(b'GET /health HTTP/1.1\r\nHost: localhost\r\n\r\n')
                with HTTPResponse(channel) as response:
                    response.begin()
                    assert response.status == 200 and json.load(response)['model'] == MODEL
                if len(peers) == 1:
                    peer.close()
            assert forwards == [('127.0.0.1', 35117)] * 2
        finally:
            bridge.close()
            for peer in peers:
                peer.close()
        assert not bridge.thread.is_alive()
