"""Ground (taxi) controller: path following + speed control with smooth stopping.

Per-aircraft tuning (all optional, read from ``aircraft.extra`` so types.py stays untouched):
  turn_radius_m        fillet radius to use when generating waypoints (default 15) -> also caps
                       corner speed via the lateral-acceleration limit
  wheelbase_m          nose-gear to main-gear distance (default 3.0)
  nose_offset_m        distance from the reported position to the steered nose wheel (default 0);
                       cross-track is measured there (Stanley front-axle point)
  nose_wheel_max_deg   steering angle at command +/-1 (default 60)
  taxi_a_lat           max lateral accel m/s^2 (default 1.0)
  taxi_decel           comfortable decel m/s^2 (default 0.6)
  taxi_throttle_max    throttle ceiling while taxiing (default 0.45)
  corner_lag_m         cut-corner avoidance: feed-forward curvature is taken this far BEHIND the
                       current position along the path so a long-wheelbase aircraft keeps turning
                       until its main gear clears the corner (default 0.6 * wheelbase_m)
  steer_rate           command slew, 1/s (default 2.5)
Speeds come from ``aircraft.v_taxi_kt`` (never exceeded). Control signs (steering_sign etc.) are
NOT applied here; the adapter/profile layer owns them.

Everything here is pure math; tuning on real aircraft is LIVE-ONLY (unverified).
"""
from __future__ import annotations

import math
from dataclasses import dataclass
from typing import List, Optional, Sequence, Tuple

from ..geo import KT_TO_MS, to_local, wrap180
from ..types import Aircraft, Controls, State
from .pid import PID, clamp, slew


@dataclass
class TaxiStatus:
    active: bool = False
    done: bool = False
    held: bool = False
    progress: float = 0.0          # 0..1 along the route
    remaining_m: float = 0.0       # to the final stop point
    xtk_m: float = 0.0             # + = right of path
    heading_err_deg: float = 0.0
    target_kt: float = 0.0


class TaxiController:
    def __init__(self, aircraft: Aircraft):
        self.ac = aircraft
        x = aircraft.extra
        self.v_max = max(0.5, aircraft.v_taxi_kt) * KT_TO_MS
        self.turn_radius = float(x.get("turn_radius_m", 15.0))
        self.wheelbase = float(x.get("wheelbase_m", 3.0))
        self.nose_offset = float(x.get("nose_offset_m", 0.0))
        self.nw_max = float(x.get("nose_wheel_max_deg", 60.0))
        self.a_lat = float(x.get("taxi_a_lat", 1.0))
        self.a_dec = float(x.get("taxi_decel", 0.6))
        self.thr_max = float(x.get("taxi_throttle_max", 0.45))
        self.corner_lag = float(x.get("corner_lag_m", 0.6 * self.wheelbase))
        self.steer_rate = float(x.get("steer_rate", 2.5))
        self.yaw_damp = float(x.get("taxi_yaw_damp", 1.2))     # s: counter a turn that is already under way
        self.steer_gain = float(x.get("taxi_steer_gain", 1.0))
        self.k_xtk = float(x.get("stanley_k", 1.0))
        self.speed_pid = PID(0.10, 0.04, 0.0, -1.0, 1.0, i_limit=0.4)
        self._clear()

    # ---- route management ------------------------------------------------------------------
    def _clear(self) -> None:
        self._xy: List[Tuple[float, float]] = []
        self._s: List[float] = []
        self._psi: List[float] = []
        self._kappa: List[float] = []
        self._origin = (0.0, 0.0)
        self._holds: List[float] = []      # s positions of hold-short stops (ascending)
        self._v: List[float] = []
        self._idx = 0
        self._first = True
        self._hold_now = False
        self._done = False
        self._hdg_prev: Optional[float] = None
        self._yaw = 0.0
        self._thr = self._brk = self._steer = 0.0
        self._held = False
        self._drift = 0.0                  # integrated cross-track (removes a steady drift)
        self._turn = 0                     # latched turn direction while the path is behind us
        self._status = TaxiStatus()
        self.speed_pid.reset()

    def set_route(self, waypoints: Sequence[Tuple[float, float]], hold_short: Optional[Sequence[int]] = None,
                  hold_points: Optional[Sequence[Tuple[float, float]]] = None) -> None:
        """Load a densified (lat, lon) route. ``hold_short``: indices into ``waypoints`` where the
        aircraft must stop until ``release_hold()``; ``hold_points``: lat/lon alternatives
        (snapped to the nearest waypoint). The last waypoint is always a full stop."""
        self._clear()
        if len(waypoints) < 2:
            return
        lat0, lon0 = waypoints[0]
        self._origin = (lat0, lon0)
        raw = [to_local(lat0, lon0, la, lo) for la, lo in waypoints]
        xy = [raw[0]]
        keep = {0: 0}
        for i in range(1, len(raw)):
            if math.hypot(raw[i][0] - xy[-1][0], raw[i][1] - xy[-1][1]) > 0.05:
                xy.append(raw[i])
            keep[i] = len(xy) - 1
        # densify to <= 2 m
        dense, orig_idx = [xy[0]], {0: 0}
        for j in range(1, len(xy)):
            a, b = xy[j - 1], xy[j]
            L = math.hypot(b[0] - a[0], b[1] - a[1])
            k = max(1, int(math.ceil(L / 2.0)))
            for m in range(1, k + 1):
                dense.append((a[0] + (b[0] - a[0]) * m / k, a[1] + (b[1] - a[1]) * m / k))
            orig_idx[j] = len(dense) - 1
        self._xy = dense
        s = [0.0]
        for a, b in zip(dense, dense[1:]):
            s.append(s[-1] + math.hypot(b[0] - a[0], b[1] - a[1]))
        self._s = s
        psi = [math.degrees(math.atan2(b[0] - a[0], b[1] - a[1])) % 360.0 for a, b in zip(dense, dense[1:])]
        psi.append(psi[-1])
        self._psi = psi
        # signed curvature (+ = right turn) over a +/-6 m window
        w, n = 6.0, len(dense)
        kap = []
        for i in range(n):
            i0, i1 = self._at(s[i] - w), self._at(s[i] + w)
            ds = s[i1] - s[i0]
            kap.append(math.radians(wrap180(psi[i1] - psi[i0])) / ds if ds > 1.0 else 0.0)
        self._kappa = kap
        holds = []
        for h in (hold_short or []):
            if 0 <= h < len(waypoints):
                holds.append(s[orig_idx[keep[h]]])
        for lat, lon in (hold_points or []):
            e, nn = to_local(lat0, lon0, lat, lon)
            j = min(range(n), key=lambda q: (dense[q][0] - e) ** 2 + (dense[q][1] - nn) ** 2)
            holds.append(s[j])
        self._holds = sorted(h for h in holds if 0 < h < s[-1] - 1.0)
        self._build_profile()

    def _at(self, sv: float) -> int:
        """index of the dense point nearest to path distance sv"""
        s = self._s
        if sv <= 0:
            return 0
        if sv >= s[-1]:
            return len(s) - 1
        lo, hi = 0, len(s) - 1
        while hi - lo > 1:
            mid = (lo + hi) // 2
            if s[mid] <= sv:
                lo = mid
            else:
                hi = mid
        return lo

    def _build_profile(self) -> None:
        """Speed limit per dense point: curvature limit, stop distances, backward decel smoothing."""
        n, s = len(self._s), self._s
        creep = 1.5 * KT_TO_MS
        stops = self._holds + [s[-1]]
        v = []
        for i in range(n):
            k = abs(self._kappa[i])
            vc = self.v_max if k < 1e-4 else clamp(math.sqrt(self.a_lat / k), 1.5, self.v_max)
            for st in stops:
                if s[i] <= st:
                    d = st - s[i]
                    vs = math.sqrt(2 * self.a_dec * d)
                    vs = max(vs, creep) if d > 1.0 else 0.0
                    vc = min(vc, vs)
                    break
            v.append(vc)
        for i in range(n - 2, -1, -1):
            ds = s[i + 1] - s[i]
            v[i] = min(v[i], math.sqrt(v[i + 1] ** 2 + 2 * self.a_dec * ds))
        self._v = v

    def release_hold(self) -> None:
        """Continue past the current hold-short point."""
        if self._holds:
            self._holds.pop(0)
            self._build_profile()
        self._held = False

    def stop_hold(self) -> None:
        """Controlled stop right here, brakes held until ``resume()``."""
        self._hold_now = True

    def resume(self) -> None:
        self._hold_now = False
        self._held = False

    @property
    def done(self) -> bool:
        return self._done

    def status(self) -> TaxiStatus:
        return self._status

    # ---- control loop ----------------------------------------------------------------------
    def update(self, st: State, dt: float) -> Controls:
        c = Controls()
        if not self._xy:
            c.throttle, c.brake_left, c.brake_right = 0.0, 1.0, 1.0
            return c
        gs = st.gs_kt * KT_TO_MS
        hdg = st.heading_true
        h = math.radians(hdg)
        e, n = to_local(*self._origin, st.lat, st.lon)
        e += math.sin(h) * self.nose_offset
        n += math.cos(h) * self.nose_offset
        s_pos, xtk, i = self._locate(e, n)
        total = self._s[-1]
        remaining = max(0.0, total - s_pos)
        psi = self._psi[i]
        herr = wrap180(psi - hdg)
        # path behind the aircraft: the error flips between +180 and -180 and would slam the nose
        # wheel left/right. Pick one side and keep it until the error is small again.
        if abs(herr) > 120.0:
            self._turn = self._turn or (1 if herr >= 0 else -1)
        elif abs(herr) < 90.0:
            self._turn = 0
        if self._turn:
            herr = abs(herr) * self._turn

        # ---- speed target
        target = self._v[i] if i < len(self._v) else 0.0
        if self._hold_now or self._done or self._held:
            target = 0.0
        if abs(xtk) > 25.0:                      # badly off path: stop, never drive blind
            target = 0.0
        target = min(target, self.v_max)
        stop_here = target <= 0.0
        next_hold = self._holds[0] if self._holds else None
        if next_hold is not None and not self._hold_now and next_hold - s_pos < 1.0 and gs < 0.4:
            self._held = True
            target = 0.0
        if remaining < 1.0 or (remaining < 4.0 and s_pos >= total - 0.5):
            target = 0.0
        if remaining < 4.0 and gs < 0.25 and not self._hold_now:
            self._done = True

        # ---- steering (Stanley + curvature feed-forward + yaw damping)
        i_ff = self._at(s_pos - self.corner_lag)
        kappa = self._kappa[i_ff]
        ff = math.degrees(math.atan(self.wheelbase * kappa))
        cte = math.degrees(math.atan2(self.k_xtk * xtk, gs + 1.0))
        # a steady drift (crosswind, propeller torque, uneven brakes) is integrated out
        if gs > 0.5 and abs(xtk) < 8.0 and abs(herr) < 30.0:
            self._drift = clamp(self._drift + xtk * dt, -12.0, 12.0)
        else:
            self._drift *= max(0.0, 1.0 - dt)
        delta = herr - cte + ff - 0.8 * self._drift
        # the game answers late: without damping the full deflection swings the nose further each time
        if self._hdg_prev is not None and dt > 0.0:
            self._yaw += (wrap180(hdg - self._hdg_prev) / dt - self._yaw) * min(1.0, dt / 0.3)
        self._hdg_prev = hdg
        delta -= self.yaw_damp * (self._yaw - math.degrees(self._kappa[i] * gs))
        steer_cmd = clamp(self.steer_gain * delta / self.nw_max, -1.0, 1.0)
        if gs < 0.1 and target <= 0.0:
            steer_cmd = self._steer                # do not wiggle the nose wheel while stopped
        self._steer = slew(self._steer, steer_cmd, self.steer_rate, dt)
        c.steering = self._steer
        c.rudder = self._steer

        # ---- speed control
        gs_kt, tgt_kt = st.gs_kt, target / KT_TO_MS
        if target <= 0.05:
            self.speed_pid.reset()
            thr_t = 0.0
            if gs < 0.15 or self._done or self._held or self._hold_now and gs < 0.3:
                brk_t = 1.0 if (self._done or self._held or self._hold_now) else 0.6
            else:
                brk_t = clamp(0.25 + 0.12 * gs_kt, 0.25, 0.9)
        else:
            u = self.speed_pid.update(tgt_kt, gs_kt, dt)
            thr_t = clamp(u, 0.0, 1.0) * self.thr_max
            over = gs_kt - tgt_kt - 0.7
            brk_t = clamp(0.2 + 0.25 * over, 0.0, 0.8) if over > 0 else 0.0
            if brk_t > 0:
                thr_t = 0.0
                self.speed_pid.reset()
            if gs_kt > self.ac.v_taxi_kt * 1.05:    # hard cap
                thr_t, brk_t = 0.0, max(brk_t, 0.4)
        self._thr = slew(self._thr, thr_t, 0.25 if thr_t > self._thr else 1.5, dt)
        self._brk = slew(self._brk, brk_t, 1.0, dt) if brk_t > self._brk else slew(self._brk, brk_t, 2.0, dt)
        c.throttle = clamp(self._thr, 0.0, self.thr_max)
        c.brake_left = c.brake_right = clamp(self._brk, 0.0, 1.0)
        stationary_stop = (self._done or self._held or self._hold_now) and gs < 0.3
        c.parking_brake = True if (self._done and stationary_stop) else False

        self._status = TaxiStatus(active=True, done=self._done, held=self._held or self._hold_now and gs < 0.3,
                                  progress=clamp(s_pos / total if total else 1.0, 0, 1),
                                  remaining_m=remaining, xtk_m=xtk, heading_err_deg=herr, target_kt=tgt_kt)
        return c

    def _locate(self, e: float, n: float) -> Tuple[float, float, int]:
        """Nearest point on the path (windowed after the first call) -> (s, signed xtk, index)."""
        pts = self._xy
        lo, hi = (0, len(pts) - 1) if self._first else (max(0, self._idx - 5), min(len(pts) - 1, self._idx + 25))
        self._first = False
        bi, bd = lo, 1e18
        for j in range(lo, hi + 1):
            d = (pts[j][0] - e) ** 2 + (pts[j][1] - n) ** 2
            if d < bd:
                bi, bd = j, d
        # project onto the neighbouring segment(s) for a smooth s
        best = None
        for j in (bi - 1, bi):
            if j < 0 or j + 1 >= len(pts):
                continue
            ax, ay = pts[j]
            bx, by = pts[j + 1]
            dx, dy = bx - ax, by - ay
            L2 = dx * dx + dy * dy
            t = clamp(((e - ax) * dx + (n - ay) * dy) / L2, 0.0, 1.0) if L2 > 0 else 0.0
            px, py = ax + dx * t, ay + dy * t
            d = math.hypot(e - px, n - py)
            if best is None or d < best[0]:
                L = math.sqrt(L2)
                cross = ((e - px) * dy - (n - py) * dx) / L if L > 0 else 0.0   # + = right of travel
                best = (d, self._s[j] + t * L, cross, j)
        if best is None:
            return self._s[bi], 0.0, bi
        _, s_pos, cross, j = best
        # beyond the end of the path the projection clamps; keep signed distance sensible
        self._idx = max(self._idx, bi) if bd < 400 else bi
        return s_pos, cross, min(max(j, 0), len(pts) - 1)
