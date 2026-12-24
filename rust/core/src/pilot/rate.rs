//! Sim-rate management (`RatePolicy` of `mfs_pilot/pilot.py`).

use crate::types::{Phase, State};

pub(super) const GROUND_PHASES: [Phase; 6] =
    [Phase::Preflight, Phase::EngineStart, Phase::TaxiOut, Phase::Takeoff, Phase::TaxiIn, Phase::Shutdown];
pub(super) const AIR_PHASES: [Phase; 5] =
    [Phase::Climb, Phase::Cruise, Phase::Descent, Phase::Approach, Phase::Landing];

const RATES: [f64; 5] = [1.0, 2.0, 4.0, 8.0, 16.0];
const ALL_RATES: [f64; 7] = [0.25, 0.5, 1.0, 2.0, 4.0, 8.0, 16.0];

/// What [`RatePolicy::safety_cap`] needs besides the state.
#[derive(Debug, Clone, Copy, Default)]
pub struct RateCtx {
    pub ap_engaged: bool,
    pub hand_fly: bool,
    pub turn_pending: bool,
    pub time_to_tod_s: Option<f64>,
    pub time_to_final_s: Option<f64>,
    pub atc_pending: bool,
    pub recent_go_around: bool,
    pub engine_out: bool,
    pub taxi_fast: bool,
    pub diverting: bool,
}

/// 1x on the ground, low, in the approach, near the top of descent or in a turn; `max_rate` only in
/// straight, level autopilot cruise. Hand-flying is capped at `hand_fly_max`.
#[derive(Debug, Clone, PartialEq)]
pub struct RatePolicy {
    pub max_rate: f64,
    pub hand_fly_max: f64,
    /// Autopilot cruise: small bumps and turns do not go below this.
    pub cruise_min_rate: f64,
    pub low_agl_ft: f64,
    /// Wall-equivalent seconds wanted before the top of descent.
    pub tod_margin_s: f64,
    pub tod_lead_s: Option<f64>,
    pub turn_lookahead_s: f64,
    pub turn_deg: f64,
    pub max_turn_rate_dps: f64,
    /// Between increases.
    pub min_dwell_s: f64,
    /// "auto", "manual" or "unlocked".
    pub mode: String,
    pub user_rate: f64,
    pub final_lead_nm: f64,
    pub(super) last_change: f64,
    pub(super) current: f64,
}

impl Default for RatePolicy {
    fn default() -> Self {
        RatePolicy {
            max_rate: 4.0,
            hand_fly_max: 2.0,
            cruise_min_rate: 1.0,
            low_agl_ft: 3000.0,
            tod_margin_s: 150.0,
            tod_lead_s: None,
            turn_lookahead_s: 120.0,
            turn_deg: 8.0,
            max_turn_rate_dps: 1.0,
            min_dwell_s: 10.0,
            mode: "auto".into(),
            user_rate: 1.0,
            final_lead_nm: 8.0,
            last_change: -1e9,
            current: 1.0,
        }
    }
}

impl RatePolicy {
    pub fn snap(r: f64) -> f64 {
        ALL_RATES.iter().copied().min_by(|a, b| (a - r).abs().total_cmp(&(b - r).abs())).unwrap_or(1.0)
    }

    /// Largest allowed rate that does not exceed `cap` (never below 0.25).
    pub fn floor(cap: f64) -> f64 {
        ALL_RATES.iter().copied().filter(|r| *r <= cap + 1e-9).last().unwrap_or(ALL_RATES[0])
    }

    /// Highest rate that is safe right now: (cap, reason).
    pub fn safety_cap(&self, st: &State, phase: Phase, x: &RateCtx) -> (f64, String) {
        fn lim(cap: &mut f64, why: &mut String, c: f64, reason: &str) {
            if c < *cap {
                *cap = c;
                *why = reason.to_string();
            }
        }
        let (mut cap, mut why) = (16.0, String::new());
        let ap = x.ap_engaged;
        if x.engine_out {
            lim(&mut cap, &mut why, 1.0, "engine failure");
        }
        if x.diverting {
            lim(&mut cap, &mut why, 1.0, "emergency landing");
        }
        if x.recent_go_around {
            lim(&mut cap, &mut why, 1.0, "go-around");
        }
        if x.atc_pending {
            lim(&mut cap, &mut why, 1.0, "waiting for ATC");
        }
        if x.taxi_fast && matches!(phase, Phase::TaxiOut | Phase::TaxiIn) {
            lim(&mut cap, &mut why, 4.0, "taxiing");
        } else if GROUND_PHASES.contains(&phase)
            || matches!(phase, Phase::Rollout | Phase::Done | Phase::Abort)
            || st.on_ground
        {
            lim(&mut cap, &mut why, 1.0, "ground operations");
        } else if matches!(phase, Phase::Approach | Phase::Landing) {
            lim(&mut cap, &mut why, 1.0, "approach and landing");
        } else {
            if st.alt_agl_ft < self.low_agl_ft {
                lim(&mut cap, &mut why, 1.0, "low altitude");
            }
            let ap_cap = if ap { 4.0 } else { 1.0 };
            if phase == Phase::Climb {
                lim(&mut cap, &mut why, ap_cap, if ap { "climb" } else { "hand-flown" });
            } else if phase == Phase::Descent {
                lim(&mut cap, &mut why, ap_cap, if ap { "descent" } else { "hand-flown" });
            } else if phase == Phase::Cruise && !ap {
                let c = if x.hand_fly { self.hand_fly_max.min(2.0) } else { 1.0 };
                lim(&mut cap, &mut why, c, "hand-flown");
            }
            // The autopilot's small course corrections are not a reason to slow down.
            let (bank_lim, yaw_lim) = if ap { (15.0, 3.0) } else { (5.0, self.max_turn_rate_dps) };
            if st.bank_deg.abs() >= bank_lim || st.r_rate.abs() >= yaw_lim || x.turn_pending {
                lim(&mut cap, &mut why, 1.0, "turning");
            }
            let (p_lim, q_lim) = if ap { (30.0, 20.0) } else { (12.0, 8.0) };
            if st.p_rate.abs() > p_lim || st.q_rate.abs() > q_lim {
                lim(&mut cap, &mut why, 1.0, "turbulence");
            }
            if st.vs_fpm.abs() >= 1000.0 && phase == Phase::Cruise {
                lim(&mut cap, &mut why, 1.0, "large vertical speed");
            }
            if matches!(phase, Phase::Climb | Phase::Cruise | Phase::Descent)
                && ap
                && cap < self.cruise_min_rate
                && st.alt_agl_ft >= 1500.0
                && ["turning", "turbulence", "large vertical speed", "low altitude"].contains(&why.as_str())
            {
                cap = self.cruise_min_rate;
            }
            for (t, label, tod) in
                [(x.time_to_tod_s, "top of descent", true), (x.time_to_final_s, "the final approach", false)]
            {
                let Some(t) = t else { continue };
                let margin = if tod { self.tod_s() } else { self.tod_margin_s };
                let mut best = ALL_RATES.iter().copied().filter(|r| *r >= 1.0 && t >= margin * r).last().unwrap_or(1.0);
                if tod && ap {
                    best = f64::max(best, self.cruise_min_rate);
                }
                lim(&mut cap, &mut why, best, &format!("{label} in {:.1} min", t.max(0.0) / 60.0));
            }
        }
        (cap, why)
    }

    fn tod_s(&self) -> f64 {
        self.tod_lead_s.unwrap_or(self.tod_margin_s)
    }

    /// Non-empty when the current `rate` will have to be lowered soon.
    pub fn lead_warning(&self, rate: f64, tod: Option<f64>, fin: Option<f64>) -> String {
        if rate <= 1.0 {
            return String::new();
        }
        for (t, label) in [(tod, "top of descent"), (fin, "the final approach")] {
            if let Some(t) = t {
                if t < 2.0 * self.tod_margin_s * rate && t >= 0.0 {
                    return format!("{label} in about {:.1} min of flight, the rate will be lowered to 1x", t / 60.0);
                }
            }
        }
        String::new()
    }

    /// The automatic rate (uses `ap_engaged`, `hand_fly`, `turn_pending`, `time_to_tod_s`).
    pub fn target(&mut self, st: &State, phase: Phase, x: &RateCtx, urgent: bool) -> f64 {
        let ap = x.ap_engaged;
        let mut want = 1.0;
        let (bank_lim, yaw_lim) = if ap { (15.0, 3.0) } else { (5.0, self.max_turn_rate_dps) };
        let sinking = matches!(phase, Phase::Climb | Phase::Descent) && ap;
        let ok = (phase == Phase::Cruise || sinking)
            && !urgent
            && !st.on_ground
            && st.alt_agl_ft >= self.low_agl_ft
            && st.bank_deg.abs() < bank_lim
            && st.vs_fpm.abs() < if sinking { 1800.0 } else { 1000.0 }
            && !x.turn_pending
            && st.r_rate.abs() < yaw_lim;
        let cap = if ok && x.hand_fly && !ap {
            self.max_rate.min(self.hand_fly_max)
        } else if ok && ap {
            if sinking {
                self.max_rate.min(4.0)
            } else {
                self.max_rate
            }
        } else if phase == Phase::Cruise && ap && !urgent && st.alt_agl_ft >= 1500.0 {
            self.cruise_min_rate
        } else {
            1.0
        };
        for r in RATES {
            if r > cap || x.time_to_tod_s.is_some_and(|t| t < self.tod_s() * r) {
                break;
            }
            want = r;
        }
        // Never below the minimum on the autopilot until the approach.
        if ap
            && !urgent
            && !st.on_ground
            && st.alt_agl_ft >= 1500.0
            && matches!(phase, Phase::Climb | Phase::Cruise | Phase::Descent)
        {
            want = f64::max(want, self.cruise_min_rate.min(self.max_rate));
        }
        if want > self.current && st.t - self.last_change < self.min_dwell_s {
            return self.current;
        }
        if want != self.current {
            self.last_change = st.t;
            self.current = want;
        }
        want
    }

    pub fn force_one(&mut self, t: f64) {
        self.current = 1.0;
        self.last_change = t;
    }
}
