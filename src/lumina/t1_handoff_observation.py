"""Turn fresh T1 wrist-area camera observations into timed handoff facts."""

from collections import deque
from dataclasses import dataclass
from threading import Condition, Lock
from time import monotonic

import numpy as np


MODEL = 'efficienttam-s-handoff'
BAG_TRANSFER_READY = 'bag_ready_for_transfer'
FACTS = {
    'left_forearm_receive_ready': '右目连续看见机身左侧伸出的可承接前臂，前端清晰且稳定',
    'right_forearm_receive_ready': '右目连续看见机身右侧伸出的可承接前臂，前端清晰且稳定',
    'bag_supported': '提手可见并稳定接触元仔前臂，递袋手已离开且未见辅助托举',
    'giver_released': '已观察到人握住提手或袋子后，其手指离开仍可见的提手',
    'bag_transferred': '连续观察到袋子挂在前臂、接收人握住提手并带着可见的袋子离开前臂',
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


class BagTransferEvidence:
    """Track support, grasp and carry in one visible 640×480 sequence."""

    def __init__(self):
        self.reset()

    def reset(self):
        self.offsets = None
        self.support_since_ns = None
        self.support_frames = 0
        self.support_offsets = None
        self.wrist_offset = None
        self.carry_since_ns = None
        self.carry_frames = 0

    def update(self, stamp, fresh, bag, arm, handle_center, arm_center, wrist_offsets, fingertip_gaps,
               contact, helper_clear):
        import cv2

        if not fresh:
            self.reset()
        if handle_center is None or np.count_nonzero(bag) < 1000:
            self.reset()
            return None
        bag_x, bag_y, bag_width, bag_height = cv2.boundingRect(bag.astype(np.uint8))
        hx, hy = handle_center
        if not (bag_x - .18 * bag_width <= hx <= bag_x + 1.18 * bag_width
                and bag_y - .43 * bag_height <= hy <= bag_y + .3 * bag_height):
            self.reset()
            return None

        offsets = np.array([handle_center, upper_center(bag)]) - arm_center
        motion = (np.linalg.norm(offsets - self.offsets, axis=1).max()
                  if self.offsets is not None else 0)
        if motion > 48:
            self.reset()
        self.offsets = offsets

        if contact >= 100 and helper_clear and not np.any(fingertip_gaps < 16):
            if self.wrist_offset is not None or motion > 12 or self.support_since_ns is None:
                self.reset()
                self.offsets = offsets
                self.support_since_ns = stamp
            self.support_frames += 1
            if self.support_frames >= 3 and stamp - self.support_since_ns >= 200_000_000:
                self.support_offsets = offsets
            return None

        touching = fingertip_gaps <= 8
        if self.wrist_offset is not None:
            touching &= np.linalg.norm(wrist_offsets - self.wrist_offset, axis=1) <= 24
        if self.support_offsets is None or not touching.any() or (self.wrist_offset is None and contact < 100):
            self.reset()
            return None
        self.wrist_offset = wrist_offsets[np.argmin(np.where(touching, fingertip_gaps, np.inf))]

        off_arm = (contact < 20 and not (bag & arm).any()
                   and np.all(np.linalg.norm(offsets - self.support_offsets, axis=1) >= 16))
        if not off_arm:
            self.carry_since_ns = None
            self.carry_frames = 0
            return None
        if self.carry_since_ns is None:
            self.carry_since_ns = stamp
        self.carry_frames += 1
        if self.carry_frames >= 3 and stamp - self.carry_since_ns >= 200_000_000:
            return True
        return None


class HandoffEvidence:
    """The established 640×480 handoff geometry and 3-frame, 200 ms rule."""

    def __init__(self, *, track_transfer=False):
        self.relative = None
        self.previous_ns = None
        self.support_since_ns = None
        self.support_frames = 0
        self.saw_held = False
        self.details = {}
        self.transfer = BagTransferEvidence() if track_transfer else None

    def update(self, stamp, hands, masks, helper_observed):
        import cv2

        bag, arm, handle, helper = (masks[name] for name in ('bag', 'forearm', 'handle', 'helper_hand'))
        target = handle if handle.any() else bag
        gap = None
        fingertip_gaps = np.empty(0) if self.transfer else None
        if hands and target.any():
            corners = np.vstack([np.asarray(hand)[[4, 8, 12, 16, 20]] for hand in hands])
            height, width = target.shape
            xy = np.clip(np.rint(corners).astype(int), [0, 0], [width - 1, height - 1])
            y, x = np.nonzero(target)
            distance_squared = (xy[:, 0, None] - x) ** 2 + (xy[:, 1, None] - y) ** 2
            gap = float(np.sqrt(distance_squared.min()))
            if self.transfer:
                fingertip_gaps = np.sqrt(distance_squared.reshape(len(hands), 5, -1).min(axis=(1, 2)))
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
        handle_center, arm_center = (upper_center(handle), upper_center(arm)) if seen else (None, None)
        relative = handle_center - arm_center if seen else None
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
        facts = {'bag_supported': True if verified else None,
                 'giver_released': True if away else False if held and seen else None}
        if self.transfer:
            wrists = (np.asarray(hands)[:, 0] - handle_center
                      if hands and handle_center is not None else np.empty((0, 2)))
            facts['bag_transferred'] = self.transfer.update(
                stamp, fresh, bag, arm, handle_center, arm_center, wrists, fingertip_gaps, contact,
                helper_observed and helper_contact < 20)
            if self.transfer.support_offsets is not None and self.transfer.wrist_offset is None:
                facts[BAG_TRANSFER_READY] = True
            else:
                facts[BAG_TRANSFER_READY] = None
            self.details['transfer_support_frames'] = self.transfer.support_frames
            self.details['transfer_carry_frames'] = self.transfer.carry_frames
        return facts


@dataclass
class ForearmWindow:
    value: bool
    tip: tuple
    start_ns: int
    last_ns: int
    frames: int = 0


class HandoffFrameInference:
    """One tracker and its evidence window for a single task stage."""

    def __init__(self, vision, transfer):
        self.vision = vision
        self.evidence = HandoffEvidence(track_transfer=transfer)
        self.forearm_windows = {}

    def receiving_pose(self, name, stamp, masks, helper_checked):
        import cv2
        from .t1_handoff_prompts import in_receiving_view

        arm = masks['forearm'].astype(np.uint8)
        contours, _ = cv2.findContours(arm, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        height, width = arm.shape
        value = None
        tip = None
        if contours and helper_checked:
            contour = max(contours, key=cv2.contourArea)
            x, y, w, h = cv2.boundingRect(contour)
            tip_x = int(np.median(contour[:, 0, 0][contour[:, 0, 1] <= y + 6]))
            tip = (tip_x, y)
            on_side = x + w < width / 2 if name.startswith('left_') else x > width / 2
            # A hand covering the tip, an ambiguous side, or a sliver at the image edge is unknown.
            visible_tip = arm[y:y + 7, x:x + w].astype(bool)
            helper = masks['helper_hand'][y:y + h, x:x + w]
            arm_patch = arm[y:y + h, x:x + w]
            if (on_side and np.count_nonzero(visible_tip) >= 20 and cv2.contourArea(contour) >= 1000
                    and np.count_nonzero(helper & cv2.dilate(arm_patch, np.ones((5, 5), np.uint8))) < 20
                    and y + h > .96 * height):
                if in_receiving_view((x, y, x + w, y + h), width, height):
                    value = True
                elif h < .14 * height:
                    value = False
        if value is None:
            self.forearm_windows.pop(name, None)
            return None
        window = self.forearm_windows.get(name)
        if (window is None or window.value != value or not 0 < stamp - window.last_ns <= MAX_FRAME_GAP_NS
                or np.linalg.norm(np.subtract(tip, window.tip)) > 12):
            self.forearm_windows[name] = window = ForearmWindow(value, tip, stamp, stamp)
        window.frames += 1
        window.tip = tip
        window.last_ns = stamp
        return value if window.frames >= 3 and stamp - window.start_ns >= 200_000_000 else None

    def grounding_details(self):
        stamp = getattr(self.vision, 'grounding_capture_ns', None)
        if stamp is None:
            return {}
        return {'grounding_capture_ns': stamp, 'grounding_updates': self.vision.grounding_updates}

    def process(self, rgb, stamp, names=()):
        evidence = self.evidence
        hands, masks, helper_checked = self.vision(rgb, stamp)
        receiving = [name for name in names if name.endswith('_forearm_receive_ready')]
        if receiving and len(receiving) == len(names):
            facts, details = {}, {}
        else:
            facts = evidence.update(stamp, hands, masks, helper_checked)
            details = dict(evidence.details)
        for name in receiving:
            facts[name] = self.receiving_pose(name, stamp, masks, helper_checked)
            window = self.forearm_windows.get(name)
            details[name] = {'frames': window.frames, 'tip_xy': window.tip,
                             'window_start_ns': window.start_ns} if window else {'frames': 0}
        transfer = evidence.transfer
        return {'stamp_ns': stamp, 'facts': facts, 'details': {**details, **self.grounding_details()},
                'support_since_ns': evidence.support_since_ns,
                'transfer_support_since_ns': transfer.support_since_ns if transfer else None,
                'transfer_carry_since_ns': transfer.carry_since_ns if transfer else None}


class FrameObserver:
    """Common /observe contract for board-local and remotely processed frames."""

    fresh_input_only = False

    def __init__(self, frames, *, clock_ns, timeout_s):
        self.frames = frames
        self.clock_ns, self.timeout_s = clock_ns, timeout_s
        self.lock = Lock()
        self.request = self.response = None
        self.stage = None

    def observe(self, packet):
        names = packet['facts']
        after_ns = packet['after_ns']
        if (packet['model'] != MODEL or not isinstance(names, list) or not names
                or any(name not in FACTS and name != BAG_TRANSFER_READY for name in names)
                or type(after_ns) is not int or after_ns <= 0):
            raise ValueError('不支持的交接观测请求')
        readiness = BAG_TRANSFER_READY in names
        receiving = len(names) == 1 and names[0].endswith('_forearm_receive_ready')
        transfer = readiness or 'bag_transferred' in names
        stage = (packet['run_id'], packet['step'], transfer)
        deadline = monotonic() + self.timeout_s
        if not self.lock.acquire(timeout=self.timeout_s):
            raise TimeoutError('等待前一项交接观测时超时')
        try:
            if self.response and self.request == packet:
                cached = self.response
                if (not (readiness or receiving) or cached.get('capture_ns') is None
                        or self.clock_ns() - cached['capture_ns'] <= MAX_FRAME_AGE_NS):
                    return cached
            elif self.request and self.request != packet and self.request['request_id'] == packet['request_id']:
                raise ValueError('请求编号已绑定另一项观测')
            self.request, self.response = packet, None
            if self.stage != stage:
                self._start_stage(transfer)
                self.stage = stage
                self.cursor = 0
            self.cursor = max(self.cursor, after_ns - 1)
            observed = dict.fromkeys(names)
            capture = None
            latest = None
            while frame := self.frames.next_frame(self.cursor, deadline):
                stamp, rgb = frame
                age = self.clock_ns() - stamp
                if age < 0 or self.fresh_input_only and age > MAX_FRAME_AGE_NS:
                    self.cursor = stamp
                    continue
                try:
                    latest = self._process_frame(packet, stamp, rgb, deadline)
                except TimeoutError:
                    if latest is not None and monotonic() >= deadline:
                        break
                    raise
                self.cursor = stamp
                if self.clock_ns() - stamp <= MAX_FRAME_AGE_NS:
                    capture, observed = stamp, {key: latest['facts'][key] for key in names}
                    if all(value is True for value in observed.values()) or (receiving and observed[names[0]] is False):
                        break
            if capture is not None and self.clock_ns() - capture > MAX_FRAME_AGE_NS:
                capture, observed = None, dict.fromkeys(names)
            response = {'request_id': packet['request_id'], 'model': MODEL, 'capture_ns': capture,
                        'facts': observed, 'details': latest['details'] if latest else self._empty_details()}
            if capture is not None and all(value is True for value in observed.values()):
                starts = []
                if 'bag_supported' in names:
                    starts.append(latest['support_since_ns'])
                if readiness:
                    starts.append(latest['transfer_support_since_ns'])
                if 'bag_transferred' in names:
                    starts.append(latest['transfer_carry_since_ns'])
                if starts:
                    response['valid_from_ns'] = max(after_ns, *starts)
                    response['valid_through_ns'] = capture
            self.response = response
            return response
        finally:
            self.lock.release()

    def _start_stage(self, transfer):
        pass

    def _empty_details(self):
        return {}


class HandoffObserver(FrameObserver):
    def __init__(self, frames, start_vision, *, clock_ns, timeout_s):
        super().__init__(frames, clock_ns=clock_ns, timeout_s=timeout_s)
        self.start_vision = start_vision

    def _start_stage(self, transfer):
        vision = self.start_vision(track_bag=True) if transfer else self.start_vision()
        self.inference = HandoffFrameInference(vision, transfer)

    def _empty_details(self):
        return self.inference.grounding_details()

    def _process_frame(self, packet, stamp, rgb, deadline):
        return self.inference.process(rgb, stamp, packet['facts'])
