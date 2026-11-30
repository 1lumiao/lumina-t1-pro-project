"""Serve the T1 handoff tracker on the Windows GPU, optionally through reverse SSH."""

import argparse
from concurrent.futures import ThreadPoolExecutor
from contextlib import ExitStack
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import logging
from pathlib import Path
from select import select
import socket
import sys
from threading import Event, Thread


ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'src'))

from lumina.t1_handoff_observation import MODEL
from lumina.t1_remote_handoff import RemoteHandoffEngine
from lumina.t1_teaching_capture import SESSION_ID
from t1_handoff_observe import asset_paths, load_vision


def default_assets():
    cache = ROOT / '.cache'
    return {'efficienttam_root': cache / 'takeout-cv/efficienttam',
            'efficienttam_checkpoint': cache / 'takeout-cv/weights/efficienttam_s_512x512.pt',
            'groundingdino_root': cache / 'grounded-sam-126abe6/GroundingDINO',
            'groundingdino_assets': cache / 'gsam-assets',
            'hand_checkpoint': cache / 'vision-models/hand_landmarker.task'}


def record_workbench_frame(run_id, step, jpeg, result):
    if not isinstance(run_id, str) or not SESSION_ID.fullmatch(run_id) or type(step) is not int or step < 1:
        return None
    run = ROOT / 'runs' / f'dialogue_{run_id}'
    if not (run / 'request.json').is_file():
        return None
    folder = run / 'handoff-frames' / f'step-{step}'
    folder.mkdir(parents=True, exist_ok=True)
    frame = folder / f"{result['stamp_ns']}.jpg"
    frame.write_bytes(jpeg)
    with (folder / 'frames.jsonl').open('a', encoding='utf-8') as stream:
        row = {'frame': frame.name, 'stamp_ns': result['stamp_ns'], 'facts': result['facts'],
               'details': result['details']}
        stream.write(json.dumps(row, ensure_ascii=False) + '\n')
    return frame.relative_to(run).as_posix()


class VisionRequest(BaseHTTPRequestHandler):
    protocol_version = 'HTTP/1.1'
    disable_nagle_algorithm = True

    def reply(self, code, payload):
        data = json.dumps(payload, separators=(',', ':'), ensure_ascii=False).encode('utf-8')
        self.send_response(code)
        self.send_header('Content-Type', 'application/json')
        self.send_header('Content-Length', str(len(data)))
        self.end_headers()
        self.wfile.write(data)

    def do_GET(self):
        if self.path == '/health':
            self.reply(200, {'status': 'ok', 'model': MODEL})
        else:
            self.send_error(404)

    def do_POST(self):
        if self.path != '/handoff/frame':
            self.send_error(404)
            return
        try:
            length = int(self.headers.get('Content-Length', 0))
            if not 0 < length <= 2 * 1024 * 1024:
                self.close_connection = True
                raise ValueError('无效的交接帧大小')
            payload = json.loads(self.rfile.read(length))
            result = self.server.engine.process_frame(payload)
        except (KeyError, ValueError, TypeError) as error:
            self.reply(400, {'error': str(error)})
        except (RuntimeError, OSError) as error:
            self.reply(503, {'error': str(error)})
        else:
            self.reply(200, result)

    def log_request(self, code='-', size='-'):
        if code != 200:
            super().log_request(code, size)


class VisionServer(ThreadingHTTPServer):
    def __init__(self, address, engine):
        self.engine = engine
        super().__init__(address, VisionRequest)


class ReverseBridge:
    def __init__(self, connect, local_port, remote_port):
        self.connect = connect
        self.local_port, self.remote_port = local_port, remote_port
        self.stopped = Event()
        self.client = None
        self.thread = Thread(target=self._run, name='handoff-reverse-ssh')

    def _relay(self, channel):
        try:
            with channel, socket.create_connection(('127.0.0.1', self.local_port), timeout=5) as local:
                local.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
                while not self.stopped.is_set():
                    readable, _, _ = select((channel, local), (), ())
                    for source in readable:
                        data = source.recv(65536)
                        if not data:
                            return
                        (local if source is channel else channel).sendall(data)
        except (EOFError, OSError) as error:
            if not self.stopped.is_set():
                logging.warning('交接反向通道中断：%s', error)

    def _run(self):
        while not self.stopped.is_set():
            try:
                with ThreadPoolExecutor(thread_name_prefix='handoff-relay') as relays, ExitStack() as ssh:
                    client, gateway = self.connect()
                    if gateway is not None:
                        ssh.callback(gateway.close)
                    ssh.callback(client.close)
                    self.client = client
                    if self.stopped.is_set():
                        return
                    transport = client.get_transport()
                    transport.set_keepalive(10)
                    transport.request_port_forward('127.0.0.1', self.remote_port)
                    while transport.is_active() and not self.stopped.is_set():
                        channel = transport.accept(timeout=.5)
                        if channel is not None:
                            relays.submit(self._relay, channel)
            except Exception as error:
                if not self.stopped.is_set():
                    logging.warning('交接 SSH 桥中断：%s', error)
            finally:
                self.client = None
            self.stopped.wait(1)

    def close(self):
        self.stopped.set()
        client = self.client
        if client is not None:
            client.close()  # Releases the reverse listener and wakes all channel readers.
        self.thread.join()


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--assets', type=Path, help='JSON manifest overriding the cached model paths')
    parser.add_argument('--host', default='127.0.0.1')
    parser.add_argument('--port', type=int, default=35117)
    parser.add_argument('--device', default='cuda')
    parser.add_argument('--grounding-size', type=int, default=480)
    parser.add_argument('--grounding-half', action=argparse.BooleanOptionalAction, default=True)
    parser.add_argument('--bridge', action='store_true')
    parser.add_argument('--remote-port', type=int, default=35117)
    args = parser.parse_args(argv)
    if not all(0 < port <= 65535 for port in (args.port, args.remote_port)):
        parser.error('需要有效的监听端口')
    if args.grounding_size < 32 or args.grounding_half and not args.device.startswith('cuda'):
        parser.error('定位短边至少 32 像素；CPU 推理请指定 --no-grounding-half')
    if args.bridge:
        from t1_agent_remote import brain_connection

    deps = ROOT / '.cache/takeout-cv'
    sys.path[:0] = [str(path) for path in (deps / 'live-deps', deps / 'deps') if path.is_dir()]
    paths = asset_paths(args.assets) if args.assets else default_assets()
    with ExitStack() as resources:
        vision = load_vision(paths, args.device, grounding_size=args.grounding_size, grounding_half=args.grounding_half)
        engine = RemoteHandoffEngine(vision, record_frame=record_workbench_frame)
        resources.callback(engine.close)
        server = resources.enter_context(VisionServer((args.host, args.port), engine))
        if args.bridge:
            bridge = ReverseBridge(brain_connection, server.server_port, args.remote_port)
            bridge.thread.start()
            resources.callback(bridge.close)
        print(json.dumps({'status': 'ready', 'host': args.host, 'port': server.server_port, 'model': MODEL}), flush=True)
        try:
            server.serve_forever()
        except KeyboardInterrupt:
            pass


if __name__ == '__main__':
    main()
