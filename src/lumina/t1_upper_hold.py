"""Continuous MC upper targets while the task thread observes or calls a model."""
import copy
import threading
import time

from .t1_upper_compensation import UpperCompensation


class HoldCompletion:
    def __init__(self, hold_id):
        self.id = hold_id
        self.ended = threading.Event()
        self.fault = None

    def wait(self, disconnected=None):
        if disconnected is None:
            self.ended.wait()
        else:
            while not self.ended.wait(.25):
                if disconnected():
                    raise InterruptedError('持位监听已关闭')
        return self.fault


class UpperHold:
    def __init__(self, publish, check, cancelled, *, reset=None, compensation=None):
        self.publish, self.check, self.cancelled = publish, check, cancelled
        self.reset = reset
        self.compensation = compensation or UpperCompensation()
        self.applied = None
        self.lock = threading.RLock()
        self.stop_event = threading.Event()
        self.target = None
        self.hold = None
        self.error = None
        self.frames = 0
        self.max_gap_s = 0.
        self.events = []
        self.thread = threading.Thread(target=self._run, name='lumina-upper-hold', daemon=True)
        self.thread.start()

    def set_target(self, positions, efforts):
        with self.lock:
            self.require_healthy()
            hold_id = self.hold.id + 1 if self.hold else 1
            self._end_target()
            self.hold = HoldCompletion(hold_id)
            self.target = (dict(positions), dict(efforts))
            self.applied = self.compensation.efforts(efforts)
            self.events.append({'event': 'hold', 'time_ns': time.time_ns(),
                                'positions_rad': dict(positions), 'efforts_nm': dict(self.applied)})

    def pause(self):
        # Serializes with publishing, so no obsolete hold frame follows a new trajectory.
        with self.lock:
            self._end_target()
            self.events.append({'event': 'trajectory_handoff', 'time_ns': time.time_ns()})

    def _end_target(self, fault=None):
        if self.reset is not None:
            self.reset()
        if self.target is not None:
            self.target = None
            self.hold.fault = fault
            self.hold.ended.set()

    def completion(self, hold_id):
        with self.lock:
            return self.hold if self.hold and self.hold.id == hold_id else None

    def require_healthy(self):
        if self.error:
            raise RuntimeError('上肢持续控制已停止：' + self.error)
        if self.stop_event.is_set():
            raise RuntimeError('上肢持续控制会话已结束')

    def snapshot(self):
        with self.lock:
            return {'holding': self.target is not None, 'fault': self.error, 'published_frames': self.frames,
                    'max_publish_gap_s': self.max_gap_s,
                    'hold_id': self.hold.id if self.hold else None,
                    'hold_fault': self.hold.fault if self.hold else None,
                    'target_positions_rad': dict(self.target[0]) if self.target else None,
                    'requested_effort_nm': dict(self.target[1]) if self.target else None,
                    'feedforward_effort_nm': dict(self.applied) if self.target else None}

    def _run(self):
        previous = None
        while not self.stop_event.is_set():
            began = time.monotonic()
            with self.lock:
                if self.target is not None:
                    try:
                        measured = self.check()
                        if self.stop_event.is_set():
                            return
                        if self.cancelled():
                            self.events.append({'event': 'cancelled', 'time_ns': time.time_ns()})
                            self._end_target()
                            self.stop_event.set()
                            return
                        sending = time.monotonic()
                        if previous is not None:
                            self.max_gap_s = max(self.max_gap_s, sending - previous)
                        positions, base = self.target
                        efforts = self.compensation.update(base, positions, measured, sending)
                        self.publish(positions, efforts)
                        self.applied = efforts
                        self.frames += 1
                        previous = sending
                    except Exception as error:
                        self.error = type(error).__name__ + ': ' + str(error)
                        self.events.append({'event': 'fault', 'time_ns': time.time_ns(), 'error': self.error})
                        self._end_target(self.error)
                        return
                else:
                    previous = None
            self.stop_event.wait(max(0., .01 - (time.monotonic() - began)))

    def close(self):
        self.stop_event.set()
        self.thread.join(timeout=2)
        if self.thread.is_alive():
            raise RuntimeError('上肢发布线程未退出')
        with self.lock:
            self._end_target()
            self.events.append({'event': 'stream_stopped', 'time_ns': time.time_ns(),
                                'meaning': 'No automatic retraction or mode switch'})

    def audit(self):
        with self.lock:
            return {**self.snapshot(), 'events': copy.deepcopy(self.events)}
