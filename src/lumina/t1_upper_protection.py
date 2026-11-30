"""Monitor measured upper joint torque and trajectory tracking."""

import json
from math import isfinite
from pathlib import Path


SDK_MAX_JOINT_TORQUE_NM = 60.0
CONFIG = Path(__file__).resolve().parents[2] / 'configs/t1_upper_protection.json'
LIMIT_FIELDS = ('peak_effort_nm', 'sustained_effort_nm', 'sustained_effort_s',
                'max_tracking_error_rad', 'tracking_fault_s')


def _finite(value):
    try:
        return type(value) in (float, int) and isfinite(value)
    except OverflowError:
        return False


def _validate(config):
    if not isinstance(config, dict) or type(config.get('enabled')) is not bool:
        raise ValueError('上肢保护配置需要布尔值 enabled')
    for name in LIMIT_FIELDS:
        value = config.get(name)
        if not _finite(value) or value <= 0:
            raise ValueError(f'上肢保护参数 {name} 需要有限正数')
    if not config['sustained_effort_nm'] <= config['peak_effort_nm'] < SDK_MAX_JOINT_TORQUE_NM:
        raise ValueError('持续力矩阈值须不超过尖峰阈值，两者均须低于 SDK 力矩上限')
    return dict(config)


def load_upper_protection_config(path=None):
    return _validate(json.loads((CONFIG if path is None else Path(path)).read_text(encoding='utf-8')))


class UpperProtectionError(RuntimeError):
    def __init__(self, kind, joint, target, actual, error, effort, duration, limit):
        self.detail = dict(kind=kind, joint=joint, target_rad=target, actual_rad=actual,
                           error_rad=error, effort_nm=effort, duration_s=duration, limit=limit)
        super().__init__(json.dumps(self.detail, ensure_ascii=False, allow_nan=False))


class MeasuredUpperJoints(dict):
    """Joint readings and the monotonic arrival time of this exact feedback frame."""

    def __init__(self, rows, received_monotonic_ns):
        super().__init__(rows)
        self.received_s = received_monotonic_ns / 1e9


class UpperProtectionMonitor:
    def __init__(self, config=None):
        self.config = load_upper_protection_config() if config is None else _validate(config)
        self._effort_since = {}
        self._error_since = {}

    def reset(self):
        self._effort_since.clear()
        self._error_since.clear()

    @staticmethod
    def _duration(timers, joint, value, limit, now):
        if value is None or abs(value) < limit:
            timers.pop(joint, None)
            return 0.
        start = timers.setdefault(joint, now)
        if start > now:
            timers[joint] = now
            return 0.
        return now - start

    def check(self, targets_rad, measured_joints, now_s):
        config = self.config
        if not config['enabled'] or not _finite(now_s) or not measured_joints:
            self.reset()
            return
        # A repeated read of one cached measurement is not sustained evidence.
        now_s = min(now_s, getattr(measured_joints, 'received_s', now_s))
        for timers in (self._effort_since, self._error_since):
            for joint in timers.keys() - targets_rad.keys():
                del timers[joint]
        for joint, target in targets_rad.items():
            row = measured_joints.get(joint, {})
            position, effort = row.get('position'), row.get('effort')
            target = target if _finite(target) else None
            position = position if _finite(position) else None
            effort = effort if _finite(effort) else None
            error = abs(position - target) if position is not None and target is not None else None
            if error is not None and not isfinite(error):
                error = None
            if effort is not None and abs(effort) >= config['peak_effort_nm']:
                raise UpperProtectionError('peak_effort', joint, target, position, error, effort,
                                           0., config['peak_effort_nm'])
            duration = self._duration(self._effort_since, joint, effort, config['sustained_effort_nm'], now_s)
            if duration >= config['sustained_effort_s']:
                raise UpperProtectionError('sustained_effort', joint, target, position, error, effort,
                                           duration, config['sustained_effort_nm'])
            duration = self._duration(self._error_since, joint, error, config['max_tracking_error_rad'], now_s)
            if duration >= config['tracking_fault_s']:
                raise UpperProtectionError('tracking_stall', joint, target, position, error, effort,
                                           duration, config['max_tracking_error_rad'])
