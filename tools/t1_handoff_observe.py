"""Serve EfficientTAM-S handoff evidence from the T1 brain board's right camera."""

import argparse
from contextlib import contextmanager
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import os
from pathlib import Path
import sys
from threading import Thread


ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'src'))
from lumina.t1_handoff_observation import FrameQueue, HandoffObserver, MODEL
from lumina.t1_rgbd import decode_image


class HandoffServer(ThreadingHTTPServer):
    def __init__(self, port, observer):
        self.observer = observer
        super().__init__(('127.0.0.1', port), HandoffRequest)


class HandoffRequest(BaseHTTPRequestHandler):
    def do_POST(self):
        if self.path != '/observe':
            self.send_error(404)
            return
        try:
            length = int(self.headers.get('Content-Length', '0'))
            if not 0 < length <= 8192:
                raise ValueError('交接请求大小无效')
            packet = json.loads(self.rfile.read(length))
            result = self.server.observer.observe(packet)
            self.write_result(200, result)
        except (KeyError, TypeError, ValueError) as error:
            self.write_result(400, {'error': str(error)})
        except (RuntimeError, OSError) as error:
            self.log_error('%s', error)
            self.write_result(503, {'error': str(error)})

    def write_result(self, status, payload):
        try:
            body = json.dumps(payload, ensure_ascii=False).encode('utf-8')
            self.send_response(status)
            self.send_header('Content-Type', 'application/json')
            self.send_header('Content-Length', str(len(body)))
            self.end_headers()
            self.wfile.write(body)
        except (ConnectionError, OSError):
            pass  # The program can cancel or recover the same observation request.


@contextmanager
def factory_frames(profile):
    import rclpy
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import Image

    rclpy.init()
    node = rclpy.create_node('lumina_handoff_observer')
    frames = FrameQueue()

    def receive(message):
        if message.header.frame_id != profile['frame'] or [message.width, message.height] != profile['image_wh']:
            return
        stamp = message.header.stamp.sec * 1_000_000_000 + message.header.stamp.nanosec
        metadata = {key: getattr(message, key) for key in ('height', 'width', 'step', 'encoding')}
        try:
            rgb = decode_image(bytes(message.data), metadata, profile['channel_order'])
        except ValueError:
            return
        frames.publish(stamp, rgb)

    node.create_subscription(Image, '/percep/stereo/right', receive, qos_profile_sensor_data)
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    worker = Thread(target=executor.spin, name='t1-handoff-camera', daemon=True)
    worker.start()
    try:
        yield frames, lambda: node.get_clock().now().nanoseconds
    finally:
        frames.close()
        executor.shutdown()
        worker.join()
        node.destroy_node()
        rclpy.shutdown()


def load_vision(assets, device, grounding_device=None, grounding_size=800, grounding_half=False):
    os.environ['HF_HUB_OFFLINE'] = '1'
    os.environ['TRANSFORMERS_OFFLINE'] = '1'
    os.environ['USE_TF'] = '0'
    from lumina.t1_handoff_vision import HandoffVision

    return HandoffVision(assets['efficienttam_root'], assets['efficienttam_checkpoint'],
                         assets['groundingdino_root'], assets['groundingdino_assets'],
                         assets['hand_checkpoint'], device=device, grounding_device=grounding_device,
                         grounding_size=grounding_size, grounding_half=grounding_half)


def asset_paths(manifest):
    paths = json.loads(manifest.read_text(encoding='utf-8'))
    return {key: (manifest.resolve().parent / path).resolve() for key, path in paths.items()}


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--remote-url', help='Windows inference endpoint, e.g. http://127.0.0.1:35117')
    parser.add_argument('--assets', type=Path,
                        help='JSON manifest containing the local model paths')
    parser.add_argument('--profile', type=Path, default=ROOT / 'configs/t1_agent_rgbd.json')
    parser.add_argument('--port', type=int, required=True)
    parser.add_argument('--observe-seconds', type=float, required=True,
                        help='Observation budget, shorter than the registry client deadline')
    parser.add_argument('--device', default='cuda')
    parser.add_argument('--grounding-device', choices=['cpu', 'cuda'],
                        help='Device for initial object grounding; defaults to the tracker device')
    parser.add_argument('--grounding-size', type=int, default=800,
                        help='Short image edge for the initial GroundingDINO model')
    parser.add_argument('--grounding-half', action='store_true', help='Use FP16 GroundingDINO weights on CUDA')
    args = parser.parse_args(argv)
    if not 0 < args.port <= 65535 or not 0 < args.observe_seconds < float('inf'):
        parser.error('需要有效的本地端口和观测限时')
    if args.grounding_size < 32:
        parser.error('初始定位图片的短边需至少 32 像素')
    if args.grounding_half and not (args.grounding_device or args.device).startswith('cuda'):
        parser.error('GroundingDINO 的半精度权重需要 CUDA')
    vision = observer = None
    if args.remote_url is not None:
        from lumina.t1_remote_handoff import RemoteHandoffObserver, remote_address
        try:
            remote_address(args.remote_url)
        except ValueError as error:
            parser.error(str(error))
    else:
        if args.assets is None:
            parser.error('本地推理需要 --assets')
        vision = load_vision(asset_paths(args.assets), args.device, args.grounding_device,
                             args.grounding_size, args.grounding_half)
    try:
        with factory_frames(json.loads(args.profile.read_text(encoding='utf-8'))) as (frames, clock_ns):
            if args.remote_url is not None:
                observer = RemoteHandoffObserver(frames, args.remote_url, clock_ns=clock_ns,
                                                 timeout_s=args.observe_seconds)
            else:
                observer = HandoffObserver(frames, vision.start, clock_ns=clock_ns, timeout_s=args.observe_seconds)
            with HandoffServer(args.port, observer) as server:
                print(json.dumps({'status': 'ready', 'model': MODEL, 'port': args.port}), flush=True)
                server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        if vision is not None:
            vision.close()
        elif observer is not None:
            observer.close()


if __name__ == '__main__':
    main()
