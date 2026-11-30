"""Frame protocol between the T1 camera proxy and the Windows handoff tracker."""

import base64
from concurrent.futures import Future, TimeoutError as FutureTimeout
from http.client import HTTPConnection, HTTPException, HTTPResponse
from io import BytesIO
import json
import logging
import socket
from threading import Lock, Thread
from time import monotonic
from urllib.parse import urlsplit

import numpy as np
from PIL import Image

from .t1_handoff_observation import BAG_TRANSFER_READY, FACTS, FrameObserver, HandoffFrameInference
from .t1_program_perception import ObservationStream


WINDOW_START = {'bag_supported': 'support_since_ns', BAG_TRANSFER_READY: 'transfer_support_since_ns',
                'bag_transferred': 'transfer_carry_since_ns'}


def remote_address(url):
    parsed = urlsplit(url)
    if (parsed.scheme != 'http' or not parsed.hostname or not parsed.port or parsed.username is not None
            or parsed.path not in ('', '/') or parsed.query or parsed.fragment or any(c.isspace() for c in url)):
        raise ValueError('--remote-url 需要包含主机和端口的 HTTP 地址')
    return parsed.hostname, parsed.port


class RemoteHandoffEngine:
    def __init__(self, vision, *, record_frame=None):
        self.vision = vision
        self.record_frame = record_frame
        self.lock = Lock()
        self.stage = self.inference = self.last_result = None
        self.closed = False

    def close(self):
        with self.lock:
            self.closed = True
            self.vision.close()

    def process_frame(self, payload):
        stamp, after, names = payload['stamp_ns'], payload['after_ns'], payload['names']
        transfer = payload['transfer']
        if (type(stamp) is not int or type(after) is not int or not 0 < after <= stamp
                or type(transfer) is not bool or not isinstance(names, list) or not names
                or any(name not in FACTS and name != BAG_TRANSFER_READY for name in names)
                or transfer != any(name in (BAG_TRANSFER_READY, 'bag_transferred') for name in names)):
            raise ValueError('无效的交接帧请求')
        stage = payload['run_id'], payload['step'], transfer, tuple(n for n in names if n.endswith('_forearm_receive_ready'))
        encoded = base64.b64decode(payload['image_jpeg_b64'], validate=True)
        try:
            with Image.open(BytesIO(encoded), formats=['JPEG']) as image:
                if image.size != (640, 480):
                    raise ValueError('交接帧需要 640×480 JPEG')
                rgb = np.asarray(image.convert('RGB'))
        except OSError as error:
            raise ValueError('无法解码交接 JPEG') from error
        with self.lock:
            if self.closed:
                raise RuntimeError('推理服务已停止')
            if stage != self.stage:
                self.inference = HandoffFrameInference(self.vision.start(track_bag=transfer), transfer)
                self.stage, self.last_result = stage, None
            if self.last_result and stamp < self.last_result['stamp_ns']:
                raise ValueError('交接帧时间戳倒退')
            # Recover a lost HTTP reply without advancing the tracker twice.
            if self.last_result is None or self.last_result['stamp_ns'] != stamp:
                try:
                    self.last_result = self.inference.process(rgb, stamp, names)
                except Exception:
                    self.stage = None  # Inference may have partially updated the tracker.
                    raise
                if self.record_frame:
                    try:
                        path = self.record_frame(payload['run_id'], payload['step'], encoded, self.last_result)
                        if path:
                            self.last_result['details']['right_camera_frame'] = path
                    except OSError as error:
                        logging.warning('交接画面保存失败：%s', error)
            return {**self.last_result, 'facts': {name: self.last_result['facts'][name] for name in names}}


class _FrameConnection(HTTPConnection):
    """Reuse the TCP stream while bounding each socket operation by the observation deadline."""

    def __init__(self, host, port):
        super().__init__(host, port)
        self.lookup = None

    def _resolve(self, result):
        try:
            addresses = socket.getaddrinfo(self.host, self.port, type=socket.SOCK_STREAM)
        except (OSError, ValueError) as error:
            result.set_exception(error)
        else:
            result.set_result(addresses)

    def connect(self):
        # System DNS/mDNS can outlast a short observation. Share an unfinished
        # lookup with the retry instead of starting another resolver thread.
        if self.lookup is None:
            self.lookup = Future()
            Thread(target=self._resolve, args=(self.lookup,), name='handoff-resolver', daemon=True).start()
        try:
            addresses = self.lookup.result(timeout=self.remaining())
        except FutureTimeout as error:
            raise TimeoutError('远端交接地址解析已超时') from error
        finally:
            if self.lookup.done():
                self.lookup = None
        failure = OSError('无法解析远端交接地址')
        for family, kind, proto, _, address in addresses:
            transport = socket.socket(family, kind, proto)
            try:
                transport.settimeout(self.remaining())
                transport.connect(address)
                transport.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            except OSError as error:
                transport.close()
                failure = error
            else:
                self.sock = transport
                return
        raise failure

    def remaining(self):
        remaining = self.deadline - monotonic()
        if remaining <= 0:
            raise TimeoutError('远端交接观测已超时')
        return remaining

    def send(self, data):
        if self.sock is None:
            self.connect()
        self.sock.settimeout(self.remaining())
        super().send(data)

    def response_class(self, sock, **kwargs):
        return HTTPResponse(ObservationStream(sock, self.deadline), **kwargs)


class RemoteHandoffObserver(FrameObserver):
    fresh_input_only = True

    def __init__(self, frames, remote_url, *, clock_ns, timeout_s):
        super().__init__(frames, clock_ns=clock_ns, timeout_s=timeout_s)
        self.connection = _FrameConnection(*remote_address(remote_url))

    def close(self):
        self.connection.close()

    def _process_frame(self, packet, stamp, rgb, deadline):
        if rgb.shape != (480, 640, 3) or rgb.dtype != np.uint8:
            raise ValueError('交接帧需要 640×480 uint8 RGB')
        encoded = BytesIO()
        Image.fromarray(rgb).save(encoded, format='JPEG', quality=90)
        run_id, step, transfer = self.stage
        names = packet['facts']
        payload = {'run_id': run_id, 'step': step, 'transfer': transfer, 'after_ns': packet['after_ns'],
                   'stamp_ns': stamp, 'names': names,
                   'image_jpeg_b64': base64.b64encode(encoded.getbuffer()).decode('ascii')}
        connection = self.connection
        connection.deadline = deadline
        try:
            connection.request('POST', '/handoff/frame', json.dumps(payload).encode('utf-8'),
                               headers={'Content-Type': 'application/json'})
            with connection.getresponse() as response:
                if response.status != 200:
                    raise OSError(f'远端交接服务返回 HTTP {response.status}')
                result = json.loads(response.read())
            connection.remaining()
            if (result['stamp_ns'] != stamp or not isinstance(result['details'], dict)
                    or any(result['facts'][key] is not None and type(result['facts'][key]) is not bool
                           for key in names)):
                raise ValueError('帧号或证据字段无效')
            for name in names:
                if name in WINDOW_START and result['facts'][name] is True:
                    since = result[WINDOW_START[name]]
                    if type(since) is not int or not 0 < since <= stamp:
                        raise ValueError('证据起始时间无效')
            return result
        except OSError:
            connection.close()
            raise
        except (HTTPException, KeyError, ValueError, TypeError) as error:
            connection.close()
            raise RuntimeError(f'远端交接回执无效：{error}') from error
