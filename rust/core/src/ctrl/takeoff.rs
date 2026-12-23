//! Takeoff controller: line-up check, power ramp, centreline roll, rotation, initial climb
//! (port of `mfs_pilot/ctrl/takeoff.py`).
//!
//! `done` is true when the aircraft passed the handover height, when a rejected takeoff has
//! stopped, or when the line-up check refused to go (`failed`). `rejected` tells a rejected takeoff.

use crate::ctrl::common::{
    ap_off, bank_for_track, extra_f64, intercept_track, put, track_for_state, AttitudeHold, GroundTrack, RunwayFrame,
    SpeedPitch, Status,
};
use crate::geo;
use crate::pid::{clamp, slew};
use crate::types::{Aircraft, Controls, Runway, Sim, State};

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum TakeoffPhase {
    Lineup,
    Roll,
    Rotate,
    Climb,
    Reject,
}

impl TakeoffPhase {
    pub fn as_str(self) -> &'static str {
        match self {
            TakeoffPhase::Lineup => "lineup",
            TakeoffPhase::Roll => "roll",
            TakeoffPhase::Rotate => "rotate",
            TakeoffPhase::Climb => "climb",
            TakeoffPhase::Reject => "reject",
        }
    }
}

pub struct Takeoff {
    ac: Aircraft,
    frame: RunwayFrame,
    pub handover_agl: f64,
    pub rot_pitch: f64,
    pub to_throttle: f64,
    att: AttitudeHold,
    ground: GroundTrack,
    spd_pitch: SpeedPitch,
    pub phase: TakeoffPhase,
    pub done: bool,
    pub failed: bool,
    pub rejected: bool,
    pub status: Status,
    thr: f64,
    pitch_cmd: f64,
    t0: Option<f64>,
    gear_up_sent: bool,
    flaps_cmd: Option<f64>,
    first: bool,
    rot_rate: f64,
    /// Safe climb-out speed derived from the aircraft's own numbers.
    pub v2: f64,
    pos_rate_t: Option<f64>,
}

impl Takeoff {
    pub fn new(aircraft: &Aircraft, runway: &Runway) -> Self {
        let mut status = Status::new();
        put(&mut status, "phase", "lineup");
        Takeoff {
            ac: aircraft.clone(),
            frame: RunwayFrame::new(runway.clone()),
            handover_agl: 500.0,
            rot_pitch: extra_f64(aircraft, "takeoff_pitch_deg", 9.0),
            to_throttle: 1.0,
            att: AttitudeHold::new(aircraft),
            ground: GroundTrack::new(aircraft),
            spd_pitch: SpeedPitch::new(aircraft),
            phase: TakeoffPhase::Lineup,
            done: false,
            failed: false,
            rejected: false,
            status,
            thr: 0.0,
            pitch_cmd: 0.0,
            t0: None,
            gear_up_sent: false,
            flaps_cmd: None,
            first: true,
            // rotation rate (deg/s): lighter aircraft rotate a little faster
            rot_rate: if aircraft.vr < 80.0 {
                3.0
            } else if aircraft.vr < 130.0 {
                2.5
            } else {
                2.0
            },
            v2: (aircraft.vr + 5.0).max(aircraft.v_climb.min(aircraft.vr + 12.0)),
            pos_rate_t: None,
        }
    }

    fn stopped_controls() -> Controls {
        Controls { throttle: Some(0.0), brake_left: Some(1.0), brake_right: Some(1.0), ..Controls::default() }
    }

    fn fail(&mut self, reason: &str) -> Controls {
        self.failed = true;
        self.done = true;
        put(&mut self.status, "phase", "failed");
        put(&mut self.status, "failed", true);
        put(&mut self.status, "reason", reason);
        Self::stopped_controls()
    }

    fn reject(&mut self, st: &State, reason: &str) {
        self.phase = TakeoffPhase::Reject;
        self.rejected = true;
        put(&mut self.status, "rejected", true);
        put(&mut self.status, "reason", reason);
        put(&mut self.status, "reject_ias", st.ias_kt);
    }

    fn centreline_cmd(&self, cross: f64) -> f64 {
        geo::wrap360(self.frame.heading() - clamp(0.6 * cross, -5.0, 5.0))
    }

    /// Seconds since the first step (Python's `st.t - (t0 or st.t)`, so a start at t=0 reads 0).
    fn elapsed(&self, t: f64) -> f64 {
        t - self.t0.filter(|&x| x != 0.0).unwrap_or(t)
    }

    fn ground_steer(&self, c: &mut Controls, st: &State, cross: f64) {
        let (rud, steer) = self.ground.update(self.centreline_cmd(cross), st, 0.03, 0.02);
        c.rudder = Some(rud);
        c.steering = Some(steer);
    }

    pub fn step(&mut self, st: &State, dt: f64, sim: Option<&mut dyn Sim>) -> Controls {
        if self.done {
            return if self.rejected { Self::stopped_controls() } else { Controls::default() };
        }
        if st.crashed {
            return self.fail("crashed");
        }
        let (along, cross) = self.frame.locate(st.lat, st.lon);
        let herr = geo::wrap180(self.frame.heading() - st.heading_true);
        let mut c = Controls::default();
        if self.first {
            self.first = false;
            self.t0 = Some(st.t);
            ap_off(sim, st);
            self.thr = if st.on_ground { 0.0 } else { st.throttle };
            if st.on_ground {
                let half = self.frame.rw.width_m / 2.0;
                let ok = cross.abs() <= half && herr.abs() <= 20.0 && along >= -50.0 && st.engine_running;
                let remaining = self.frame.rw.length_m - along;
                put(&mut self.status, "lineup_ok", ok);
                put(&mut self.status, "lineup_cross_m", cross);
                put(&mut self.status, "lineup_hdg_err", herr);
                put(&mut self.status, "remaining_m", remaining);
                if !ok {
                    return self.fail(if st.engine_running { "not aligned with runway" } else { "engine not running" });
                }
            }
            c.flaps = Some(self.ac.flaps_takeoff);
            c.mixture = Some(1.0);
            c.prop = Some(1.0);
            c.parking_brake = Some(false);
            self.phase = if st.on_ground { TakeoffPhase::Roll } else { TakeoffPhase::Climb };
            if !st.on_ground {
                self.spd_pitch.reset(Some(st));
            }
        }

        let (ias, agl) = (st.ias_kt, st.alt_agl_ft);
        let t = self.elapsed(st.t);
        put(&mut self.status, "phase", self.phase.as_str());
        put(&mut self.status, "ias", ias);
        put(&mut self.status, "along_m", along);
        put(&mut self.status, "cross_m", cross);
        put(&mut self.status, "agl_ft", agl);
        put(&mut self.status, "t", t);

        // reject checks
        if matches!(self.phase, TakeoffPhase::Roll | TakeoffPhase::Rotate) && st.on_ground && ias < 0.7 * self.ac.vr {
            if !st.engine_running && t > 1.0 {
                self.reject(st, "engine failure");
            } else if cross.abs() > 0.6 * self.frame.rw.width_m / 2.0 + 1.0 {
                self.reject(st, "off centreline");
            } else if herr.abs() > 25.0 {
                self.reject(st, "heading deviation");
            } else if t > 14.0 && ias < 0.25 * self.ac.vr {
                self.reject(st, "no acceleration");
            }
        }

        match self.phase {
            TakeoffPhase::Reject => {
                self.thr = slew(self.thr, 0.0, 1.5, dt);
                c.throttle = Some(self.thr);
                c.brake_left = Some(1.0);
                c.brake_right = Some(1.0);
                c.elevator = Some(0.0);
                c.aileron = Some(0.0);
                self.ground_steer(&mut c, st, cross);
                if st.gs_kt < 2.0 && ias < 3.0 {
                    self.done = true;
                }
                put(&mut self.status, "phase", "reject");
            }
            TakeoffPhase::Roll => {
                self.thr = slew(self.thr, self.to_throttle, 0.3, dt);
                c.throttle = Some(self.thr);
                let brake = if self.thr < 0.5 && st.gs_kt < 3.0 { 1.0 } else { 0.0 };
                c.brake_left = Some(brake);
                c.brake_right = Some(brake);
                self.ground_steer(&mut c, st, cross);
                c.aileron = Some(0.0);
                c.elevator = Some(0.0);
                if ias >= self.ac.vr {
                    self.phase = TakeoffPhase::Rotate;
                    self.pitch_cmd = st.pitch_deg.max(0.0);
                    self.att.reset();
                    put(&mut self.status, "rotate_ias", ias);
                    put(&mut self.status, "rotate_along_m", along);
                } else if !st.on_ground {
                    self.phase = TakeoffPhase::Climb;
                    self.spd_pitch.reset(Some(st));
                }
            }
            TakeoffPhase::Rotate => {
                self.thr = slew(self.thr, self.to_throttle, 0.3, dt);
                c.throttle = Some(self.thr);
                c.brake_left = Some(0.0);
                c.brake_right = Some(0.0);
                self.pitch_cmd = slew(self.pitch_cmd, self.rot_pitch, self.rot_rate, dt);
                c.elevator = Some(self.att.elevator(self.pitch_cmd, st, dt));
                if st.on_ground {
                    self.ground_steer(&mut c, st, cross);
                    c.aileron = Some(0.0);
                } else {
                    c.rudder = Some(0.0);
                    c.aileron = Some(self.att.aileron(0.0, st));
                    self.phase = TakeoffPhase::Climb;
                    put(&mut self.status, "liftoff_ias", ias);
                    put(&mut self.status, "liftoff_along_m", along);
                    self.spd_pitch.reset(Some(st));
                    self.pos_rate_t = None;
                }
            }
            TakeoffPhase::Climb => self.climb(&mut c, st, dt, cross),
            TakeoffPhase::Lineup => {}
        }
        c
    }

    fn climb(&mut self, c: &mut Controls, st: &State, dt: f64, cross: f64) {
        let (ias, agl) = (st.ias_kt, st.alt_agl_ft);
        self.thr = slew(self.thr, self.to_throttle, 0.3, dt);
        c.throttle = Some(self.thr);
        if st.on_ground && agl < 1.0 && ias < self.ac.vr - 5.0 {
            // settled back onto the runway: keep it simple and fly the ground roll again
            self.phase = TakeoffPhase::Roll;
            return;
        }
        // pitch: speed hold around v2, but never less than a safe minimum climb attitude
        let pmin = if agl < 150.0 { 4.0 } else { 2.0 };
        let pmax = self.rot_pitch + 6.0;
        let mut pc = self.spd_pitch.update(self.v2, st, dt, pmin, pmax);
        if st.vs_fpm < 0.0 && agl < 200.0 {
            pc = pc.max(st.pitch_deg + 1.0);
        }
        self.pitch_cmd = slew(self.pitch_cmd, pc, 4.0, dt);
        c.elevator = Some(self.att.elevator(self.pitch_cmd, st, dt));
        // lateral: hold runway track
        let tcmd = intercept_track(self.frame.heading(), cross, st.gs_kt, 18.0, 15.0, 700.0);
        let terr = geo::wrap180(tcmd - track_for_state(st));
        let mut bank = bank_for_track(terr, ias, self.ac.max_bank_deg.min(10.0), 0.2, 2.0);
        if agl < 50.0 {
            bank = clamp(bank, -4.0, 4.0);
        }
        c.aileron = Some(self.att.aileron(bank, st));
        c.rudder = Some(0.0);
        c.steering = Some(0.0);
        c.brake_left = Some(0.0);
        c.brake_right = Some(0.0);
        // positive rate -> gear up
        if st.vs_fpm > 150.0 && agl > 30.0 && self.pos_rate_t.is_none() {
            self.pos_rate_t = Some(st.t);
        }
        if let Some(t) = self.pos_rate_t {
            if st.t - t > 0.5 && self.ac.retractable_gear && !self.gear_up_sent {
                c.gear = Some(false);
                self.gear_up_sent = true;
                put(&mut self.status, "gear_up_agl", agl);
            }
        }
        // flaps: retract on schedule once high and fast enough
        if agl >= 400.0 && ias >= (self.v2 + 3.0).max(1.25 * self.ac.v_stall_clean) && st.vs_fpm > 200.0 {
            let from = self.flaps_cmd.unwrap_or_else(|| st.flaps.max(self.ac.flaps_takeoff));
            let flaps = slew(from, 0.0, 0.05, dt);
            self.flaps_cmd = Some(flaps);
            c.flaps = Some(flaps);
        }
        if let Some(trim) = self.att.trim {
            c.trim = Some(trim);
        }
        if agl >= self.handover_agl {
            self.done = true;
            put(&mut self.status, "phase", "done");
            put(&mut self.status, "handover", true);
        }
        let phase = if self.done { "done" } else { self.phase.as_str() };
        put(&mut self.status, "phase", phase);
        put(&mut self.status, "v2", self.v2);
    }
}
