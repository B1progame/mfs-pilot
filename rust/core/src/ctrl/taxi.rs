//! Ground (taxi) controller: path following + speed control with smooth stopping
//! (port of `mfs_pilot/ctrl/taxi.py`).
//!
//! Optional tuning from `aircraft.extra`: `turn_radius_m`, `wheelbase_m`, `nose_offset_m`,
//! `nose_wheel_max_deg`, `taxi_a_lat`, `taxi_decel`, `taxi_throttle_max`, `corner_lag_m`,
//! `steer_rate`, `stanley_k`. Speeds come from `aircraft.v_taxi_kt` (never exceeded). Control
//! signs are NOT applied here; the adapter/profile layer owns them.

use crate::ctrl::common::extra_f64;
use crate::geo::{to_local, wrap180, KT_TO_MS};
use crate::pid::{clamp, slew, Pid};
use crate::types::{Aircraft, Controls, State};

#[derive(Debug, Clone, Default, PartialEq, serde::Serialize)]
pub struct TaxiStatus {
    pub active: bool,
    pub done: bool,
    pub held: bool,
    /// 0..1 along the route.
    pub progress: f64,
    /// To the final stop point.
    pub remaining_m: f64,
    /// + = right of path.
    pub xtk_m: f64,
    pub heading_err_deg: f64,
    pub target_kt: f64,
}

pub struct TaxiController {
    v_taxi_kt: f64,
    v_max: f64,
    /// Fillet radius for generating waypoints.
    pub turn_radius: f64,
    wheelbase: f64,
    nose_offset: f64,
    nw_max: f64,
    a_lat: f64,
    a_dec: f64,
    thr_max: f64,
    corner_lag: f64,
    steer_rate: f64,
    yaw_damp: f64,
    steer_gain: f64,
    hdg_prev: Option<f64>,
    yaw: f64,
    k_xtk: f64,
    speed_pid: Pid,

    xy: Vec<(f64, f64)>,
    s: Vec<f64>,
    psi: Vec<f64>,
    kappa: Vec<f64>,
    origin: (f64, f64),
    /// s positions of hold-short stops (ascending).
    holds: Vec<f64>,
    v: Vec<f64>,
    idx: usize,
    first: bool,
    hold_now: bool,
    done: bool,
    thr: f64,
    brk: f64,
    steer: f64,
    held: bool,
    /// Integrated cross-track (removes a steady drift).
    drift: f64,
    /// Latched turn direction while the path is behind us.
    turn: i32,
    status: TaxiStatus,
}

impl TaxiController {
    pub fn new(aircraft: &Aircraft) -> Self {
        let x = |key, default| extra_f64(aircraft, key, default);
        let wheelbase = x("wheelbase_m", 3.0);
        TaxiController {
            v_taxi_kt: aircraft.v_taxi_kt,
            v_max: aircraft.v_taxi_kt.max(0.5) * KT_TO_MS,
            turn_radius: x("turn_radius_m", 15.0),
            wheelbase,
            nose_offset: x("nose_offset_m", 0.0),
            nw_max: x("nose_wheel_max_deg", 60.0),
            a_lat: x("taxi_a_lat", 1.0),
            a_dec: x("taxi_decel", 0.6),
            thr_max: x("taxi_throttle_max", 0.45),
            corner_lag: x("corner_lag_m", 0.6 * wheelbase),
            steer_rate: x("steer_rate", 2.5),
            yaw_damp: x("taxi_yaw_damp", 1.2),
            steer_gain: x("taxi_steer_gain", 1.0),
            hdg_prev: None,
            yaw: 0.0,
            k_xtk: x("stanley_k", 1.0),
            speed_pid: Pid::new(0.10, 0.04, 0.0, -1.0, 1.0).with_i_limit(0.4),
            xy: Vec::new(),
            s: Vec::new(),
            psi: Vec::new(),
            kappa: Vec::new(),
            origin: (0.0, 0.0),
            holds: Vec::new(),
            v: Vec::new(),
            idx: 0,
            first: true,
            hold_now: false,
            done: false,
            thr: 0.0,
            brk: 0.0,
            steer: 0.0,
            held: false,
            drift: 0.0,
            turn: 0,
            status: TaxiStatus::default(),
        }
    }

    fn clear(&mut self) {
        self.xy.clear();
        self.s.clear();
        self.psi.clear();
        self.kappa.clear();
        self.origin = (0.0, 0.0);
        self.holds.clear();
        self.v.clear();
        self.idx = 0;
        self.first = true;
        self.hold_now = false;
        self.done = false;
        self.thr = 0.0;
        self.brk = 0.0;
        self.steer = 0.0;
        self.held = false;
        self.drift = 0.0;
        self.hdg_prev = None;
        self.yaw = 0.0;
        self.turn = 0;
        self.status = TaxiStatus::default();
        self.speed_pid.reset(0.0);
    }

    /// Load a densified (lat, lon) route. `hold_short`: indices into `waypoints` where the
    /// aircraft must stop until `release_hold()`; `hold_points`: lat/lon alternatives (snapped to
    /// the nearest waypoint). The last waypoint is always a full stop.
    pub fn set_route(&mut self, waypoints: &[(f64, f64)], hold_short: &[usize], hold_points: &[(f64, f64)]) {
        self.clear();
        if waypoints.len() < 2 {
            return;
        }
        let (lat0, lon0) = waypoints[0];
        self.origin = (lat0, lon0);
        let raw: Vec<_> = waypoints.iter().map(|&(la, lo)| to_local(lat0, lon0, la, lo)).collect();
        let mut xy = vec![raw[0]];
        let mut keep = vec![0usize];
        for &p in &raw[1..] {
            let last = xy[xy.len() - 1];
            if (p.0 - last.0).hypot(p.1 - last.1) > 0.05 {
                xy.push(p);
            }
            keep.push(xy.len() - 1);
        }
        if xy.len() < 2 {
            return; // all waypoints coincide: no route
        }
        // densify to <= 2 m
        let mut dense = vec![xy[0]];
        let mut orig_idx = vec![0usize];
        for w in xy.windows(2) {
            let (a, b) = (w[0], w[1]);
            let len = (b.0 - a.0).hypot(b.1 - a.1);
            let k = ((len / 2.0).ceil() as usize).max(1);
            for m in 1..=k {
                let m = m as f64;
                dense.push((a.0 + (b.0 - a.0) * m / k as f64, a.1 + (b.1 - a.1) * m / k as f64));
            }
            orig_idx.push(dense.len() - 1);
        }
        let mut s = vec![0.0];
        let mut psi = Vec::with_capacity(dense.len());
        for w in dense.windows(2) {
            let (a, b) = (w[0], w[1]);
            s.push(s[s.len() - 1] + (b.0 - a.0).hypot(b.1 - a.1));
            psi.push((b.0 - a.0).atan2(b.1 - a.1).to_degrees().rem_euclid(360.0));
        }
        psi.push(psi[psi.len() - 1]);
        self.xy = dense;
        self.s = s;
        self.psi = psi;
        // signed curvature (+ = right turn) over a +/-6 m window
        let (w, n) = (6.0, self.xy.len());
        let kappa: Vec<f64> = (0..n)
            .map(|i| {
                let (i0, i1) = (self.at(self.s[i] - w), self.at(self.s[i] + w));
                let ds = self.s[i1] - self.s[i0];
                if ds > 1.0 {
                    wrap180(self.psi[i1] - self.psi[i0]).to_radians() / ds
                } else {
                    0.0
                }
            })
            .collect();
        self.kappa = kappa;
        let mut holds: Vec<f64> = hold_short
            .iter()
            .filter(|&&h| h < waypoints.len())
            .map(|&h| self.s[orig_idx[keep[h]]])
            .collect();
        for &(lat, lon) in hold_points {
            let (e, nn) = to_local(lat0, lon0, lat, lon);
            let mut best = (0, f64::INFINITY);
            for (q, p) in self.xy.iter().enumerate() {
                let d = (p.0 - e).powi(2) + (p.1 - nn).powi(2);
                if d < best.1 {
                    best = (q, d);
                }
            }
            holds.push(self.s[best.0]);
        }
        let end = self.s[self.s.len() - 1] - 1.0;
        holds.retain(|&h| 0.0 < h && h < end);
        holds.sort_by(f64::total_cmp);
        self.holds = holds;
        self.build_profile();
    }

    /// Index of the dense point at or before path distance `sv`.
    fn at(&self, sv: f64) -> usize {
        let s = &self.s;
        if sv <= 0.0 {
            return 0;
        }
        if sv >= s[s.len() - 1] {
            return s.len() - 1;
        }
        let (mut lo, mut hi) = (0, s.len() - 1);
        while hi - lo > 1 {
            let mid = (lo + hi) / 2;
            if s[mid] <= sv {
                lo = mid;
            } else {
                hi = mid;
            }
        }
        lo
    }

    /// Speed limit per dense point: curvature limit, stop distances, backward decel smoothing.
    fn build_profile(&mut self) {
        let n = self.s.len();
        if n == 0 {
            return;
        }
        let creep = 1.5 * KT_TO_MS;
        let last = self.s[n - 1];
        let mut v = Vec::with_capacity(n);
        for i in 0..n {
            let (s, k) = (self.s[i], self.kappa[i].abs());
            let mut vc = if k < 1e-4 { self.v_max } else { clamp((self.a_lat / k).sqrt(), 1.5, self.v_max) };
            if let Some(&st) = self.holds.iter().chain(std::iter::once(&last)).find(|&&st| s <= st) {
                let d = st - s;
                let vs = (2.0 * self.a_dec * d).sqrt();
                vc = vc.min(if d > 1.0 { vs.max(creep) } else { 0.0 });
            }
            v.push(vc);
        }
        for i in (0..n.saturating_sub(1)).rev() {
            let ds = self.s[i + 1] - self.s[i];
            v[i] = v[i].min((v[i + 1] * v[i + 1] + 2.0 * self.a_dec * ds).sqrt());
        }
        self.v = v;
    }

    /// Continue past the current hold-short point.
    pub fn release_hold(&mut self) {
        if !self.holds.is_empty() {
            self.holds.remove(0);
            self.build_profile();
        }
        self.held = false;
    }

    /// Controlled stop right here, brakes held until `resume()`.
    pub fn stop_hold(&mut self) {
        self.hold_now = true;
    }

    pub fn resume(&mut self) {
        self.hold_now = false;
        self.held = false;
    }

    pub fn done(&self) -> bool {
        self.done
    }

    pub fn status(&self) -> &TaxiStatus {
        &self.status
    }

    pub fn update(&mut self, st: &State, dt: f64) -> Controls {
        let mut c = Controls::default();
        if self.xy.is_empty() {
            c.throttle = Some(0.0);
            c.brake_left = Some(1.0);
            c.brake_right = Some(1.0);
            return c;
        }
        let gs = st.gs_kt * KT_TO_MS;
        let hdg = st.heading_true;
        let h = hdg.to_radians();
        let (mut e, mut n) = to_local(self.origin.0, self.origin.1, st.lat, st.lon);
        e += h.sin() * self.nose_offset;
        n += h.cos() * self.nose_offset;
        let (s_pos, xtk, i) = self.locate(e, n);
        let total = self.s[self.s.len() - 1];
        let remaining = (total - s_pos).max(0.0);
        let mut herr = wrap180(self.psi[i] - hdg);
        // path behind the aircraft: the error flips between +180 and -180 and would slam the nose
        // wheel left/right. Pick one side and keep it until the error is small again.
        if herr.abs() > 120.0 {
            if self.turn == 0 {
                self.turn = if herr >= 0.0 { 1 } else { -1 };
            }
        } else if herr.abs() < 90.0 {
            self.turn = 0;
        }
        if self.turn != 0 {
            herr = herr.abs() * f64::from(self.turn);
        }

        // ---- speed target
        let mut target = self.v.get(i).copied().unwrap_or(0.0);
        if self.hold_now || self.done || self.held {
            target = 0.0;
        }
        if xtk.abs() > 25.0 {
            target = 0.0; // badly off path: stop, never drive blind
        }
        target = target.min(self.v_max);
        if let Some(&next_hold) = self.holds.first() {
            if !self.hold_now && next_hold - s_pos < 1.0 && gs < 0.4 {
                self.held = true;
                target = 0.0;
            }
        }
        if remaining < 1.0 || (remaining < 4.0 && s_pos >= total - 0.5) {
            target = 0.0;
        }
        if remaining < 4.0 && gs < 0.25 && !self.hold_now {
            self.done = true;
        }

        // ---- steering (Stanley + curvature feed-forward + yaw damping)
        let kappa = self.kappa[self.at(s_pos - self.corner_lag)];
        let ff = (self.wheelbase * kappa).atan().to_degrees();
        let cte = (self.k_xtk * xtk).atan2(gs + 1.0).to_degrees();
        // a steady drift (crosswind, propeller torque, uneven brakes) is integrated out
        if gs > 0.5 && xtk.abs() < 8.0 && herr.abs() < 30.0 {
            self.drift = clamp(self.drift + xtk * dt, -12.0, 12.0);
        } else {
            self.drift *= (1.0 - dt).max(0.0);
        }
        let mut delta = herr - cte + ff - 0.8 * self.drift;
        if let (Some(prev), true) = (self.hdg_prev, dt > 0.0) {
            self.yaw += (wrap180(hdg - prev) / dt - self.yaw) * (dt / 0.3).min(1.0);
        }
        self.hdg_prev = Some(hdg);
        delta -= self.yaw_damp * (self.yaw - (self.kappa[i] * gs).to_degrees());
        let mut steer_cmd = clamp(self.steer_gain * delta / self.nw_max, -1.0, 1.0);
        if gs < 0.1 && target <= 0.0 {
            steer_cmd = self.steer; // do not wiggle the nose wheel while stopped
        }
        self.steer = slew(self.steer, steer_cmd, self.steer_rate, dt);
        c.steering = Some(self.steer);
        c.rudder = Some(self.steer);

        // ---- speed control
        let (gs_kt, tgt_kt) = (st.gs_kt, target / KT_TO_MS);
        let (mut thr_t, mut brk_t);
        if target <= 0.05 {
            self.speed_pid.reset(0.0);
            thr_t = 0.0;
            let stopping = self.done || self.held || self.hold_now;
            if gs < 0.15 || self.done || self.held || (self.hold_now && gs < 0.3) {
                brk_t = if stopping { 1.0 } else { 0.6 };
            } else {
                brk_t = clamp(0.25 + 0.12 * gs_kt, 0.25, 0.9);
            }
        } else {
            let u = self.speed_pid.update(tgt_kt, gs_kt, dt);
            thr_t = clamp(u, 0.0, 1.0) * self.thr_max;
            let over = gs_kt - tgt_kt - 0.7;
            brk_t = if over > 0.0 { clamp(0.2 + 0.25 * over, 0.0, 0.8) } else { 0.0 };
            if brk_t > 0.0 {
                thr_t = 0.0;
                self.speed_pid.reset(0.0);
            }
            if gs_kt > self.v_taxi_kt * 1.05 {
                // hard cap
                thr_t = 0.0;
                brk_t = brk_t.max(0.4);
            }
        }
        self.thr = slew(self.thr, thr_t, if thr_t > self.thr { 0.25 } else { 1.5 }, dt);
        self.brk = slew(self.brk, brk_t, if brk_t > self.brk { 1.0 } else { 2.0 }, dt);
        c.throttle = Some(clamp(self.thr, 0.0, self.thr_max));
        c.brake_left = Some(clamp(self.brk, 0.0, 1.0));
        c.brake_right = c.brake_left;
        let stationary_stop = (self.done || self.held || self.hold_now) && gs < 0.3;
        c.parking_brake = Some(self.done && stationary_stop);

        self.status = TaxiStatus {
            active: true,
            done: self.done,
            held: self.held || (self.hold_now && gs < 0.3),
            progress: clamp(if total != 0.0 { s_pos / total } else { 1.0 }, 0.0, 1.0),
            remaining_m: remaining,
            xtk_m: xtk,
            heading_err_deg: herr,
            target_kt: tgt_kt,
        };
        c
    }

    /// Nearest point on the path (windowed after the first call) -> (s, signed xtk, index).
    fn locate(&mut self, e: f64, n: f64) -> (f64, f64, usize) {
        let last = self.xy.len() - 1;
        let (lo, hi) = if self.first {
            (0, last)
        } else {
            (self.idx.saturating_sub(5), last.min(self.idx + 80))
        };
        self.first = false;
        let (mut bi, mut bd) = (lo, 1e18);
        for j in lo..=hi {
            let d = (self.xy[j].0 - e).powi(2) + (self.xy[j].1 - n).powi(2);
            if d < bd {
                bi = j;
                bd = d;
            }
        }
        // project onto the neighbouring segment(s) for a smooth s
        let mut best: Option<(f64, f64, f64, usize)> = None;
        for j in bi.saturating_sub(1)..=bi {
            if j + 1 > last {
                continue;
            }
            let (ax, ay) = self.xy[j];
            let (bx, by) = self.xy[j + 1];
            let (dx, dy) = (bx - ax, by - ay);
            let l2 = dx * dx + dy * dy;
            let t = if l2 > 0.0 { clamp(((e - ax) * dx + (n - ay) * dy) / l2, 0.0, 1.0) } else { 0.0 };
            let (px, py) = (ax + dx * t, ay + dy * t);
            let d = (e - px).hypot(n - py);
            if best.map_or(true, |b| d < b.0) {
                let len = l2.sqrt();
                let cross = if len > 0.0 { ((e - px) * dy - (n - py) * dx) / len } else { 0.0 }; // + = right
                best = Some((d, self.s[j] + t * len, cross, j));
            }
        }
        let Some((_, s_pos, cross, j)) = best else {
            return (self.s[bi], 0.0, bi);
        };
        // beyond the end of the path the projection clamps; keep signed distance sensible
        self.idx = if bd < 400.0 { self.idx.max(bi) } else { bi };
        (s_pos, cross, j.min(last))
    }
}
