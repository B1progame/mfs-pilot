//! Always-on independent watchdog (port of `mfs_pilot/safety.py`). Runs every tick next to the
//! active controller: vetoes dangerous commands, reports alerts, can demand a go-around.

use std::collections::HashMap;

use crate::types::{Aircraft, Controls, Phase, State};

#[derive(Debug, Clone, PartialEq)]
pub struct SafetyConfig {
    /// 0 -> derive from the profile.
    pub vne_kt: f64,
    pub flap_overspeed_margin: f64,
    pub stall_margin: f64,
    pub stall_min_agl_ft: f64,
    pub stall_hold_s: f64,
    pub max_bank_margin_deg: f64,
    pub hard_bank_deg: f64,
    pub max_pitch_deg: f64,
    pub min_pitch_deg: f64,
    pub terrain_agl_ft: f64,
    pub terrain_vs_fpm: f64,
    pub gear_down_agl_ft: f64,
}

impl Default for SafetyConfig {
    fn default() -> Self {
        SafetyConfig {
            vne_kt: 0.0,
            flap_overspeed_margin: 1.15,
            stall_margin: 1.06,
            stall_min_agl_ft: 40.0,
            stall_hold_s: 0.6,
            max_bank_margin_deg: 20.0,
            hard_bank_deg: 60.0,
            max_pitch_deg: 28.0,
            min_pitch_deg: -22.0,
            terrain_agl_ft: 400.0,
            terrain_vs_fpm: -1800.0,
            gear_down_agl_ft: 350.0,
        }
    }
}

impl SafetyConfig {
    fn set(&mut self, key: &str, v: f64) {
        let field = match key {
            "vne_kt" => &mut self.vne_kt,
            "flap_overspeed_margin" => &mut self.flap_overspeed_margin,
            "stall_margin" => &mut self.stall_margin,
            "stall_min_agl_ft" => &mut self.stall_min_agl_ft,
            "stall_hold_s" => &mut self.stall_hold_s,
            "max_bank_margin_deg" => &mut self.max_bank_margin_deg,
            "hard_bank_deg" => &mut self.hard_bank_deg,
            "max_pitch_deg" => &mut self.max_pitch_deg,
            "min_pitch_deg" => &mut self.min_pitch_deg,
            "terrain_agl_ft" => &mut self.terrain_agl_ft,
            "terrain_vs_fpm" => &mut self.terrain_vs_fpm,
            "gear_down_agl_ft" => &mut self.gear_down_agl_ft,
            _ => return,
        };
        *field = v;
    }
}

#[derive(Debug, Clone, Default, PartialEq)]
pub struct SafetyResult {
    /// Merge on top of the controller output.
    pub controls: Controls,
    pub alerts: Vec<String>,
    pub go_around: bool,
    pub overrides: bool,
}

impl SafetyResult {
    /// Python's `bool(result)`.
    pub fn active(&self) -> bool {
        self.overrides || !self.alerts.is_empty() || self.go_around
    }
}

pub struct SafetyMonitor {
    ac: Aircraft,
    pub cfg: SafetyConfig,
    pub vne: f64,
    stall_since: Option<f64>,
    recovering: bool,
    last_alert: HashMap<&'static str, f64>,
    /// (sim time, key, text)
    pub history: Vec<(f64, &'static str, String)>,
}

impl SafetyMonitor {
    pub fn new(aircraft: &Aircraft) -> Self {
        Self::with_config(aircraft, SafetyConfig::default())
    }

    pub fn with_config(aircraft: &Aircraft, mut cfg: SafetyConfig) -> Self {
        if let Some(over) = aircraft.extra.get("safety").and_then(|v| v.as_object()) {
            for (k, v) in over {
                if let Some(x) = v.as_f64() {
                    cfg.set(k, x);
                }
            }
        }
        let mut vne = cfg.vne_kt;
        if vne == 0.0 {
            vne = aircraft.extra.get("vne_kt").and_then(|v| v.as_f64()).unwrap_or(0.0);
        }
        if vne == 0.0 {
            vne = (1.2 * aircraft.v_cruise).max(aircraft.v_flap_extend + 40.0);
        }
        SafetyMonitor {
            ac: aircraft.clone(),
            cfg,
            vne,
            stall_since: None,
            recovering: false,
            last_alert: HashMap::new(),
            history: Vec::new(),
        }
    }

    pub fn reset(&mut self) {
        self.stall_since = None;
        self.recovering = false;
    }

    pub fn stall_speed(&self, st: &State) -> f64 {
        self.ac.v_stall_clean * (1.0 - 0.15 * st.flaps.max(0.0).min(1.0))
    }

    fn alert(&mut self, r: &mut SafetyResult, t: f64, key: &'static str, text: String) {
        if t - self.last_alert.get(key).copied().unwrap_or(-1e18) > 5.0 {
            self.last_alert.insert(key, t);
            r.alerts.push(text.clone());
            self.history.push((t, key, text));
        }
    }

    /// Evaluate one tick. `cmd` is the controller output of this tick.
    pub fn check(&mut self, st: &State, phase: Phase, cmd: Option<&Controls>, hand_flying: bool) -> SafetyResult {
        use Phase::*;
        let mut r = SafetyResult::default();
        let cfg = self.cfg.clone();
        let t = st.t;
        let airborne = !st.on_ground && st.alt_agl_ft > 5.0;
        let landing = matches!(phase, Approach | Landing);

        if !airborne || matches!(phase, Preflight | EngineStart | TaxiOut | TaxiIn | Shutdown | Done) {
            self.reset();
            if st.on_ground && matches!(phase, TaxiOut | TaxiIn) && st.gs_kt > 40.0 {
                self.alert(&mut r, t, "taxi_speed", format!("taxi speed {:.0} kt", st.gs_kt));
                r.controls.throttle = Some(0.0);
                r.controls.brake_left = Some(0.5);
                r.controls.brake_right = Some(0.5);
                r.overrides = true;
            }
            return r;
        }

        // overspeed
        if st.ias_kt > self.vne {
            let text = format!("overspeed {:.0} kt (limit {:.0})", st.ias_kt, self.vne);
            self.alert(&mut r, t, "vne", text);
            r.controls.throttle = Some(0.0);
            r.controls.elevator = if hand_flying { Some(0.15) } else { None };
            r.overrides = true;
        } else if st.flaps > 0.1 && st.ias_kt > self.ac.v_flap_extend * cfg.flap_overspeed_margin {
            self.alert(&mut r, t, "flap_over", format!("flap overspeed {:.0} kt", st.ias_kt));
            r.controls.throttle = Some(cmd.and_then(|c| c.throttle).map_or(0.2, |x| x.min(0.2)));
            r.overrides = true;
        }

        // stall (hysteresis, only above the flare height)
        let vs = self.stall_speed(st);
        if st.alt_agl_ft > cfg.stall_min_agl_ft && st.ias_kt < vs * cfg.stall_margin {
            let since = *self.stall_since.get_or_insert(t);
            if t - since >= cfg.stall_hold_s {
                self.recovering = true;
            }
        } else {
            self.stall_since = None;
            if self.recovering && st.ias_kt > vs * (cfg.stall_margin + 0.12) {
                self.recovering = false;
            }
        }
        if self.recovering {
            let text = format!("stall margin lost ({:.0} kt < {:.0})", st.ias_kt, vs * cfg.stall_margin);
            self.alert(&mut r, t, "stall", text);
            r.controls.elevator = Some(if st.pitch_deg > -5.0 { -0.35 } else { 0.0 });
            r.controls.throttle = Some(1.0);
            r.controls.aileron = Some((-0.06 * st.bank_deg).min(0.5).max(-0.5));
            r.controls.rudder = Some(0.0);
            r.overrides = true;
            if landing && st.alt_agl_ft > 100.0 {
                r.go_around = true;
            }
        }

        // attitude limits
        let margin = if hand_flying { cfg.max_bank_margin_deg } else { 0.5 * cfg.max_bank_margin_deg };
        let lim = (self.ac.max_bank_deg + margin).min(cfg.hard_bank_deg);
        if st.bank_deg.abs() > lim.max(1.0) && st.alt_agl_ft > 30.0 {
            self.alert(&mut r, t, "bank", format!("bank {:.0} deg exceeds {:.0}", st.bank_deg, lim));
            r.controls.aileron = Some((-0.04 * st.bank_deg - 0.02 * st.p_rate).min(0.8).max(-0.8));
            r.overrides = true;
        }
        if st.alt_agl_ft > 50.0 {
            if st.pitch_deg > cfg.max_pitch_deg {
                self.alert(&mut r, t, "pitch_hi", format!("pitch {:.0} deg", st.pitch_deg));
                r.controls.elevator = Some(-0.3);
                r.controls.throttle = Some(1.0);
                r.overrides = true;
            } else if st.pitch_deg < cfg.min_pitch_deg {
                self.alert(&mut r, t, "pitch_lo", format!("pitch {:.0} deg", st.pitch_deg));
                r.controls.elevator = Some(0.35);
                r.controls.throttle = if st.ias_kt > 0.9 * self.vne { Some(0.3) } else { None };
                r.overrides = true;
            }
        }

        // terrain proximity while descending
        if st.alt_agl_ft < cfg.terrain_agl_ft && st.vs_fpm < cfg.terrain_vs_fpm {
            if landing {
                self.alert(&mut r, t, "sink_low", format!("sink {:.0} fpm at {:.0} ft AGL", st.vs_fpm, st.alt_agl_ft));
                r.go_around = true;
            } else if matches!(phase, Climb | Cruise | Descent) {
                let text = format!("terrain: {:.0} ft AGL sinking {:.0}", st.alt_agl_ft, st.vs_fpm);
                self.alert(&mut r, t, "terrain", text);
                r.controls.elevator = Some(0.3);
                r.controls.throttle = Some(1.0);
                r.controls.aileron = Some((-0.05 * st.bank_deg).min(0.5).max(-0.5));
                r.overrides = true;
            }
        }

        // configuration
        if self.ac.retractable_gear && !st.gear_down && landing && st.alt_agl_ft < cfg.gear_down_agl_ft {
            self.alert(&mut r, t, "gear", format!("gear up below {:.0} ft on approach", cfg.gear_down_agl_ft));
            r.controls.gear = Some(true);
            r.overrides = true;
        }
        if self.ac.retractable_gear
            && st.gear_down
            && matches!(phase, Climb | Cruise)
            && st.ias_kt > self.ac.v_flap_extend * 1.6
        {
            self.alert(&mut r, t, "gear_speed", "gear down at high speed".to_string());
            r.controls.gear = Some(false);
            r.overrides = true;
        }
        r
    }
}
