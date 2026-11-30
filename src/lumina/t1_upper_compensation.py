"""Bounded integral effort trim outside the factory 20 Nm/rad position servo."""

from .t1_upper_protection import SDK_MAX_JOINT_TORQUE_NM


DEADBAND_RAD = .004
FREEZE_ERROR_RAD = .22
TRACK_SPEED_RAD_S = .12
TRIM_LIMIT_NM = 6.
POSE_KI, HOLD_KI = 40., 20.  # Nm / (rad s)
POSE_SLEW, HOLD_SLEW = 4., 2.5  # Nm/s


def _clamp(value, lower, upper):
    return max(lower, min(upper, value))


class UpperCompensation:
    def __init__(self):
        self.reset()

    def reset(self):
        self.trim = {}
        self.wanted = {}
        self.last_sample = None
        self.last_tick = None

    def efforts(self, base):
        return {n: value + self.trim.get(n, 0.) for n, value in base.items()}

    def update(self, base, reference, measured, now, *, velocities=None, deadbands=None, commanded=None):
        """Integrate once per measured frame, against the reference already sent."""
        stamp = getattr(measured, 'received_s', now) if measured else None
        sample_dt = 0.
        if stamp is None:
            self.last_sample = None
        elif self.last_sample is None or stamp > self.last_sample:
            if self.last_sample is not None:
                sample_dt = min(.18, stamp - self.last_sample)  # Factory joint freshness window.
            self.last_sample = stamp
        ki, slew = (HOLD_KI, HOLD_SLEW) if velocities is None else (POSE_KI, POSE_SLEW)
        tick_dt = 0. if self.last_tick is None else _clamp(now - self.last_tick, 0., .04)
        self.last_tick = now
        step = slew * tick_dt
        for name, explicit in base.items():
            trim = self.trim.get(name, 0.)
            position = measured[name]['position'] if measured else reference[name]
            error = reference[name] - position
            quiet = deadbands[name] if deadbands is not None else DEADBAND_RAD
            tracking = quiet < abs(error) < FREEZE_ERROR_RAD
            if velocities is not None:
                tracking = tracking and abs(velocities[name]) <= TRACK_SPEED_RAD_S
            if tracking and commanded is not None:
                # A new command may cross the measurement or move beyond the integration envelope.
                next_error = commanded[name] - position
                tracking = quiet < abs(next_error) < FREEZE_ERROR_RAD and error * next_error > 0.
            if not tracking:
                wanted = trim
            elif sample_dt:
                # Each new sample grants one increment. Discard any unapplied old increment.
                wanted = trim + _clamp(ki * error, -slew, slew) * sample_dt
            else:
                wanted = self.wanted.get(name, trim)
            lower = max(-TRIM_LIMIT_NM, -SDK_MAX_JOINT_TORQUE_NM - explicit)
            upper = min(TRIM_LIMIT_NM, SDK_MAX_JOINT_TORQUE_NM - explicit)
            self.wanted[name] = _clamp(wanted, lower, upper)
            self.trim[name] = _clamp(trim + _clamp(self.wanted[name] - trim, -step, step), lower, upper)
        return self.efforts(base)
