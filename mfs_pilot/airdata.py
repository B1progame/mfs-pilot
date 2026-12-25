"""Airspeed sanity check: an iced pitot tube freezes the indication.

A frozen 95 kt made the speed hold close the throttle and the aircraft stalled. When the value
stands still although the flight plainly changes, ``State.ias_kt`` is replaced by an estimate from
ground speed and the wind learned while the indication was still good."""
from __future__ import annotations

import math

from .types import State

SAME_KT = 1e-4            # a live airspeed never repeats this exactly while the flight changes
FROZEN_S = 20.0
WIND_TAU_S = 60.0


def _vec(speed: float, deg: float) -> tuple:
    return speed * math.sin(math.radians(deg)), speed * math.cos(math.radians(deg))


def _sqrt_sigma(alt_ft: float) -> float:
    return max(1.0 - 6.8756e-6 * max(alt_ft, 0.0), 0.5) ** 2.128


class AirspeedCheck:
    def __init__(self):
        self.bad = False
        self._ref = None          # (ias, t, gs, alt, throttle) when the value last changed
        self._wind = (0.0, 0.0)
        self._t = None

    def update(self, st: State) -> bool:
        """Call once per airborne tick. Corrects ``st.ias_kt``; True while it is not to be trusted."""
        dt = 0.0 if self._t is None else max(st.t - self._t, 0.0)
        self._t = st.t
        if st.on_ground:
            self._ref, self.bad = None, False
            return False
        ref = self._ref
        if ref is None or abs(st.ias_kt - ref[0]) > SAME_KT:
            self._ref = (st.ias_kt, st.t, st.gs_kt, st.alt_msl_ft, st.throttle)
            self.bad = False
        elif st.t - ref[1] >= FROZEN_S and (abs(st.gs_kt - ref[2]) > 6.0 or abs(st.alt_msl_ft - ref[3]) > 200.0
                                            or abs(st.throttle - ref[4]) > 0.25):
            self.bad = True
        gx, gy = _vec(st.gs_kt, st.track_true)
        k = _sqrt_sigma(st.alt_msl_ft)
        if self.bad:
            st.ias_kt = math.hypot(gx - self._wind[0], gy - self._wind[1]) * k
        elif st.t - self._ref[1] < 2.0 and dt > 0.0:       # only learn from a value that is alive
            ax, ay = _vec(st.ias_kt / k, st.heading_true)
            a = 1.0 - math.exp(-dt / WIND_TAU_S)
            self._wind = (self._wind[0] + a * (gx - ax - self._wind[0]),
                          self._wind[1] + a * (gy - ay - self._wind[1]))
        return self.bad
