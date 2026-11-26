"""Turn fresh T1 wrist-area camera observations into timed handoff facts."""

from collections import deque
from threading import Condition, Lock
from time import monotonic

import numpy as np


MODEL = 'efficienttam-s-handoff'
FACTS = {
    'bag_supported': '提手可见并稳定接触元仔前臂，递袋手已离开且未见辅助托举',
    'giver_released': '已观察到人握住提手或袋子后，其手指离开仍可见的提手',
}
# The source camera is 10 Hz. One missed frame is compatible with the
# validated sequence; a longer interruption starts a new evidence window.
MAX_FRAME_GAP_NS = 250_000_000
MAX_FRAME_AGE_NS = 1_000_000_000


class FrameQueue:
    def __init__(self):
        self.frames = deque(maxlen=48)
        self.changed = Condition()
        self.closed = False

    def publish(self, stamp, rgb):
        with self.changed:
            if self.frames and stamp <= self.frames[-1][0]:
                return
            self.frames.append((stamp, rgb))
            self.changed.notify()

    def next_frame(self, after_ns, deadline):
        with self.changed:
            while (remaining := deadline - monotonic()) > 0:
                for stamp, rgb in self.frames:
                    if stamp > after_ns:
                        return stamp, rgb
                if self.closed:
                    break
                self.changed.wait(remaining)
        return None

    def close(self):
        with self.changed:
            self.closed = True
            self.changed.notify_all()


def upper_center(mask):
    y, x = np.nonzero(mask)
    return np.array([np.median(x[y <= y.min() + 6]), y.min()])


class HandoffEvidence:
    """The established 640×480 handoff geometry and 3-frame, 200 ms rule."""

    def __init__(self):
        self.relative = None
        self.previous_ns = None
        self.support_since_ns = None
        self.support_frames = 0
        self.saw_held = False
        self.details = {}

    def update(self, stamp, hands, masks, helper_observed):
        import cv2

        bag, arm, handle, helper = (masks[name] for name in ('bag', 'forearm', 'handle', 'helper_hand'))
        target = handle if handle.any() else bag
        gap = None
        if hands and target.any():
            corners = np.vstack([np.asarray(hand)[[4, 8, 12, 16, 20]] for hand in hands])
            height, width = target.shape
            xy = np.clip(np.rint(corners).astype(int), [0, 0], [width - 1, height - 1])
            y, x = np.nonzero(target)
            distance_squared = (xy[:, 0, None] - x) ** 2 + (xy[:, 1, None] - y) ** 2
            gap = float(np.sqrt(distance_squared.min()))
        fresh = self.previous_ns is not None and 0 < stamp - self.previous_ns <= MAX_FRAME_GAP_NS
        self.previous_ns = stamp
        if not fresh:
            self.relative = None
            self.saw_held = False
        held = gap is not None and gap <= 8
        arm_border = cv2.dilate(arm.astype(np.uint8), np.ones((5, 5), np.uint8)).astype(bool)
        seen = int(handle.sum()) >= 1000 and cv2.boundingRect(handle.astype(np.uint8))[3] >= 24 and arm.any()
        if held and (seen or not arm.any() or handle.any()):
            self.saw_held = True
        away = self.saw_held and seen and gap is not None and gap >= 16
        contact = int(np.count_nonzero(handle & arm_border))
        helper_contact = int(np.count_nonzero(helper & arm_border))
        relative = upper_center(handle) - upper_center(arm) if seen else None
        motion = (float(np.linalg.norm(relative - self.relative))
                  if relative is not None and self.relative is not None else None)
        self.relative = relative
        supported = (away and helper_observed and helper_contact < 20
                     and motion is not None and motion <= 12 and contact >= 100)
        if supported:
            if self.support_since_ns is None:
                self.support_since_ns = stamp
            self.support_frames += 1
        else:
            self.support_since_ns = None
            self.support_frames = 0
        duration_ns = stamp - self.support_since_ns if self.support_since_ns is not None else 0
        verified = self.support_frames >= 3 and duration_ns >= 200_000_000
        self.details = {'saw_held': self.saw_held, 'handle_visible': bool(seen),
                        'helper_checked': helper_observed, 'helper_contact_px': helper_contact,
                        'fingertip_gap_px': gap, 'handle_forearm_contact_px': contact,
                        'relative_step_px': motion, 'support_frames': self.support_frames,
                        'support_duration_ns': duration_ns}
        return {'bag_supported': True if verified else None,
                'giver_released': True if away else False if held and seen else None}


class HandoffObserver:
    def __init__(self, frames, start_vision, *, clock_ns, timeout_s):
        self.frames, self.start_vision = frames, start_vision
        self.clock_ns, self.timeout_s = clock_ns, timeout_s
        self.lock = Lock()
        self.response = None
        self.stage = None

    def observe(self, packet):
        names = packet['facts']
        after_ns = packet['after_ns']
        if (packet['model'] != MODEL or not isinstance(names, list) or not names
                or any(name not in FACTS for name in names) or type(after_ns) is not int or after_ns <= 0):
            raise ValueError('不支持的交接观测请求')
        stage = (packet['run_id'], packet['step'])
        deadline = monotonic() + self.timeout_s
        with self.lock:
            if self.response and self.response[0] == packet:
                return self.response[1]
            if self.response and self.response[0]['request_id'] == packet['request_id']:
                raise ValueError('请求编号已绑定另一项观测')
            if self.stage != stage:
                self.stage = stage
                self.vision, self.evidence, self.cursor = self.start_vision(), HandoffEvidence(), 0
            self.cursor = max(self.cursor, after_ns - 1)
            observed = dict.fromkeys(names)
            capture = None
            for_details = {}
            while frame := self.frames.next_frame(self.cursor, deadline):
                stamp, rgb = frame
                self.cursor = stamp
                if stamp > self.clock_ns():
                    continue
                values = self.evidence.update(stamp, *self.vision(rgb, stamp))
                for_details = self.evidence.details
                if self.clock_ns() - stamp <= MAX_FRAME_AGE_NS:
                    capture, observed = stamp, {key: values[key] for key in names}
                    if all(value is True for value in observed.values()):
                        break
            if capture is not None and self.clock_ns() - capture > MAX_FRAME_AGE_NS:
                capture, observed = None, dict.fromkeys(names)
            grounding_stamp = getattr(self.vision, 'grounding_capture_ns', None)
            if grounding_stamp is not None:
                for_details = {**for_details, 'grounding_capture_ns': grounding_stamp,
                               'grounding_updates': self.vision.grounding_updates}
            response = {'request_id': packet['request_id'], 'model': MODEL, 'capture_ns': capture,
                        'facts': observed, 'details': for_details}
            if capture is not None and all(value is True for value in observed.values()) and 'bag_supported' in names:
                response['valid_from_ns'] = max(after_ns, self.evidence.support_since_ns)
                response['valid_through_ns'] = capture
            self.response = packet, response
            return response
