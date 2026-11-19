"""Continuous MC upper targets while the task thread observes or calls a model."""
import copy
import threading
import time


class UpperHold:
    def __init__(self, publish, check, cancelled):
        self.publish, self.check, self.cancelled = publish, check, cancelled
        self.lock = threading.RLock()
        self.stop_event = threading.Event()
        self.target = None
        self.error = None
        self.frames = 0
        self.max_gap_s = 0.
        self.events = []
        self.thread = threading.Thread(target=self._run, name='lumina-upper-hold', daemon=True)
        self.thread.start()

    def set_target(self, positions, efforts):
        with self.lock:
            self.require_healthy()
            self.target = (dict(positions), dict(efforts))
            self.events.append({'event': 'hold', 'time_ns': time.time_ns(),
                                'positions_rad': dict(positions), 'efforts_nm': dict(efforts)})

    def pause(self):
        # Serializes with publishing, so no obsolete hold frame follows a new trajectory.
        with self.lock:
            self.target = None
            self.events.append({'event': 'trajectory_handoff', 'time_ns': time.time_ns()})

    def require_healthy(self):
        if self.error:
            raise RuntimeError('上肢持续控制已停止：' + self.error)
        if self.stop_event.is_set():
            raise RuntimeError('上肢持续控制会话已结束')

    def snapshot(self):
        with self.lock:
            return {'holding': self.target is not None, 'fault': self.error, 'published_frames': self.frames,
                    'max_publish_gap_s': self.max_gap_s,
                    'target_positions_rad': dict(self.target[0]) if self.target else None,
                    'feedforward_effort_nm': dict(self.target[1]) if self.target else None}

    def _run(self):
        previous = None
        try:
            while not self.stop_event.is_set():
                began = time.monotonic()
                with self.lock:
                    if self.target is not None:
                        if self.cancelled():
                            raise InterruptedError('取消或外部接管')
                        if previous is not None:
                            gap = began - previous
                            self.max_gap_s = max(self.max_gap_s, gap)
                            # Original application 100 ms deadline; factory watchdog is 200 ms.
                            if gap > .10:
                                raise RuntimeError('上肢发帧延迟超限')
                        self.check()
                        if time.monotonic() - began > .10:
                            raise RuntimeError('上肢反馈检查延迟超限')
                        self.publish(*self.target)
                        self.frames += 1
                        previous = time.monotonic()
                    else:
                        previous = None
                self.stop_event.wait(max(0., .01 - (time.monotonic() - began)))
        except Exception as error:
            with self.lock:
                self.error = type(error).__name__ + ': ' + str(error)
                self.target = None
                self.events.append({'event': 'fault', 'time_ns': time.time_ns(), 'error': self.error})

    def close(self):
        self.stop_event.set()
        self.thread.join(timeout=2)
        if self.thread.is_alive():
            raise RuntimeError('上肢发布线程未退出')
        with self.lock:
            self.target = None
            self.events.append({'event': 'stream_stopped', 'time_ns': time.time_ns(),
                                'meaning': 'No automatic retraction or mode switch'})

    def audit(self):
        with self.lock:
            return {**self.snapshot(), 'events': copy.deepcopy(self.events)}
