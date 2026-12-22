"""PID controller and small numeric helpers shared by every controller.

API summary
-----------
    pid = PID(kp, ki, kd, out_min, out_max, i_limit=None)
    out = pid.update(setpoint, measurement, dt)      # derivative on MEASUREMENT (no setpoint kick)
    out = pid.update_error(error, dt, rate=None)     # when you already have an error
    pid.reset()

Conventions
  * error = setpoint - measurement.
  * ``update_error(error, dt, rate)``: ``rate`` is the time derivative of the ERROR
    supplied by the caller (e.g. -pitch_rate for a pitch hold, because error = target - pitch).
    If omitted the derivative is the finite difference of the error (skipped on the first call).
  * ``update``'s derivative is -d(measurement)/dt, i.e. setpoint steps never kick the output.
  * Anti-windup: the integral state is clamped to +/- i_limit (default: the part of the output
    range, ``max(|out_min|, |out_max|)/ki``-equivalent, i.e. integral *contribution* is bounded
    by the output range) and integration is frozen while the output is saturated in the
    direction of the error (conditional integration).
  * dt <= 0 (or non-finite) returns the previous output untouched.
"""
from __future__ import annotations

import math
from typing import Optional, Sequence, Tuple


def clamp(x: float, lo: float, hi: float) -> float:
    if lo > hi:
        lo, hi = hi, lo
    return lo if x < lo else hi if x > hi else x


def slew(prev: float, target: float, max_rate: float, dt: float) -> float:
    """Move ``prev`` toward ``target`` by at most ``max_rate * dt`` (max_rate in units/s)."""
    step = abs(max_rate) * max(dt, 0.0)
    d = target - prev
    if d > step:
        return prev + step
    if d < -step:
        return prev - step
    return target


def lerp_table(x: float, table: Sequence[Tuple[float, float]]) -> float:
    """Piecewise-linear interpolation over [(x0,y0),(x1,y1),...] (x ascending); clamps at ends."""
    if not table:
        raise ValueError("empty table")
    if x <= table[0][0]:
        return table[0][1]
    if x >= table[-1][0]:
        return table[-1][1]
    for (x0, y0), (x1, y1) in zip(table, table[1:]):
        if x <= x1:
            if x1 == x0:
                return y1
            return y0 + (y1 - y0) * (x - x0) / (x1 - x0)
    return table[-1][1]


class PID:
    def __init__(self, kp: float, ki: float, kd: float, out_min: float, out_max: float,
                 i_limit: Optional[float] = None):
        self.kp, self.ki, self.kd = kp, ki, kd
        self.out_min, self.out_max = out_min, out_max
        # i_limit bounds the integral *contribution* (ki * integral) to +/- i_limit.
        self.i_limit = i_limit if i_limit is not None else max(abs(out_min), abs(out_max))
        self.reset()

    def reset(self, integral: float = 0.0) -> None:
        """Clear state. ``integral`` pre-loads the integral contribution (bumpless transfer)."""
        self._i = clamp(integral, -self.i_limit, self.i_limit)  # contribution (already * ki)
        self._prev_meas: Optional[float] = None
        self._prev_err: Optional[float] = None
        self.last_output = 0.0
        self.last_error = 0.0

    @property
    def integral(self) -> float:
        return self._i

    def update(self, setpoint: float, measurement: float, dt: float) -> float:
        if not (dt > 0.0) or not math.isfinite(dt):
            return self.last_output
        err = setpoint - measurement
        rate = None
        if self._prev_meas is not None:
            rate = -(measurement - self._prev_meas) / dt   # d(error)/dt with a fixed setpoint
        self._prev_meas = measurement
        return self._step(err, dt, rate)

    def update_error(self, error: float, dt: float, rate: Optional[float] = None) -> float:
        if not (dt > 0.0) or not math.isfinite(dt):
            return self.last_output
        if rate is None and self._prev_err is not None:
            rate = (error - self._prev_err) / dt
        self._prev_err = error
        return self._step(error, dt, rate)

    def _step(self, err: float, dt: float, rate: Optional[float]) -> float:
        p = self.kp * err
        d = self.kd * rate if rate is not None else 0.0
        unsat = p + self._i + d
        sat_hi = unsat >= self.out_max and err > 0
        sat_lo = unsat <= self.out_min and err < 0
        if not (sat_hi or sat_lo):
            self._i = clamp(self._i + self.ki * err * dt, -self.i_limit, self.i_limit)
        out = clamp(p + self._i + d, self.out_min, self.out_max)
        self.last_output = out
        self.last_error = err
        return out
