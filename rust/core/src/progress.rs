//! Flight progress for the dashboard: per-phase and overall percentage plus ETA (Python: progress.py).
//! Values never go backwards, so the bars only move forward, even across a go-around.

use serde_json::{json, Map, Value};

use crate::geo;
use crate::types::{Phase, Plan, Runway, State};

/// Share of the whole flight (sums to 100) and nominal seconds for phases without a natural measure.
const PHASES: [(&str, f64, f64); 12] = [
    ("preflight", 3.0, 20.0),
    ("engine_start", 4.0, 60.0),
    ("taxi_out", 6.0, 240.0),
    ("takeoff", 3.0, 40.0),
    ("climb", 12.0, 0.0),
    ("cruise", 30.0, 0.0),
    ("descent", 14.0, 0.0),
    ("approach", 10.0, 0.0),
    ("landing", 4.0, 0.0),
    ("rollout", 2.0, 30.0),
    ("taxi_in", 8.0, 240.0),
    ("shutdown", 4.0, 25.0),
];
const GROUND_TAIL_S: f64 = 300.0;

pub struct FlightProgress {
    pub arr_rw: Runway,
    cruise_ft: f64,
    route_m: f64,
    phase: &'static str,
    phase_t0: f64,
    /// (altitude, distance to destination, height) when the phase began.
    entry: (f64, f64, f64),
    pct: [f64; 12],
    overall: f64,
}

fn index(name: &str) -> Option<usize> {
    PHASES.iter().position(|p| p.0 == name)
}

fn round1(v: f64) -> f64 {
    (v * 10.0).round() / 10.0
}

impl FlightProgress {
    pub fn new(plan: &Plan, arr_rw: &Runway, dep_rw: &Runway) -> Self {
        let mut pts = vec![(dep_rw.threshold_lat, dep_rw.threshold_lon)];
        pts.extend(plan.waypoints.iter().map(|w| (w.lat, w.lon)));
        pts.push((arr_rw.threshold_lat, arr_rw.threshold_lon));
        let route: f64 = pts.windows(2).map(|w| geo::distance_m(w[0].0, w[0].1, w[1].0, w[1].1)).sum();
        FlightProgress {
            arr_rw: arr_rw.clone(),
            cruise_ft: if plan.cruise_alt_ft != 0.0 { plan.cruise_alt_ft } else { 1.0 },
            route_m: route.max(1.0),
            phase: "",
            phase_t0: 0.0,
            entry: (0.0, 0.0, 0.0),
            pct: [0.0; 12],
            overall: 0.0,
        }
    }

    fn to_go(&self, st: &State) -> f64 {
        geo::distance_m(st.lat, st.lon, self.arr_rw.threshold_lat, self.arr_rw.threshold_lon)
    }

    fn fraction(&self, i: usize, st: &State, t_in_phase: f64) -> f64 {
        let (name, _, nominal) = PHASES[i];
        if nominal > 0.0 {
            return (t_in_phase / nominal).clamp(0.0, 0.95);
        }
        let d = self.to_go(st);
        let (a0, d0, h0) = self.entry;
        let d0 = if d0 != 0.0 { d0 } else { d };
        match name {
            "climb" => (st.alt_msl_ft - a0) / (self.cruise_ft - a0).max(200.0),
            "cruise" => (d0 - d) / (d0 - (d0 * 0.9).min(18.0 * 1852.0)).max(1.0),
            "descent" => (a0 - st.alt_msl_ft) / (a0 - self.arr_rw.elevation_ft - 1500.0).max(200.0),
            "approach" => (d0 - d) / (d0 - 1500.0).max(1.0),
            "landing" if st.on_ground => 0.9,
            "landing" => 1.0 - st.alt_agl_ft / (if h0 != 0.0 { h0 } else { st.alt_agl_ft }).max(1.0),
            _ => 0.0,
        }
        .clamp(0.0, 1.0)
    }

    pub fn update(&mut self, st: &State, phase: Phase, sim_rate: f64) -> Value {
        let ph = phase.as_str();
        let i = index(ph);
        if ph != self.phase {
            if let (Some(old), Some(new)) = (index(self.phase), i) {
                if new > old {
                    self.pct[old] = 1.0;
                }
            }
            self.phase = ph;
            self.phase_t0 = st.t;
            self.entry = (st.alt_msl_ft, self.to_go(st), st.alt_agl_ft);
        }
        if ph == "done" {
            self.pct = [1.0; 12];
            self.overall = 100.0;
        } else if let Some(i) = i {
            let f = self.fraction(i, st, (st.t - self.phase_t0).max(0.0));
            self.pct[i] = self.pct[i].max(f);
            self.pct[..i].fill(1.0); // skipped phases (airborne start) count as done
            let total: f64 = PHASES.iter().zip(self.pct).map(|(p, f)| p.1 * f).sum();
            self.overall = self.overall.max(total.min(99.0));
        }
        let d = self.to_go(st);
        let here = i.map_or(0.0, |i| self.pct[i]);
        let eta = match ph {
            "climb" | "cruise" | "descent" | "approach" | "landing" if !st.on_ground => {
                Some(d / (st.gs_kt * geo::KT_TO_MS).max(20.0 * geo::KT_TO_MS) + GROUND_TAIL_S)
            }
            "rollout" | "taxi_in" => Some(GROUND_TAIL_S * (1.0 - here)),
            "shutdown" => Some(25.0 * (1.0 - here)),
            _ => None,
        };
        let phases: Map<String, Value> =
            PHASES.iter().zip(self.pct).map(|(p, f)| (p.0.to_string(), json!(round1(f * 100.0)))).collect();
        json!({
            "overall_pct": round1(self.overall),
            "phase": ph,
            "phase_pct": round1(here * 100.0),
            "phases": phases,
            "route_pct": round1((1.0 - d / self.route_m).clamp(0.0, 1.0) * 100.0),
            "dist_to_go_nm": round1(d / 1852.0),
            "eta_sim_s": eta.map(f64::round),
            "eta_wall_s": eta.map(|e| (e / sim_rate.max(0.0625)).round()),
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn bars_never_go_back() {
        let dep = Runway::new("A", "09", 47.0, 11.0, 90.0, 1400.0);
        let arr = Runway::new("B", "09", 47.0, 11.5, 90.0, 1400.0);
        let plan = Plan {
            origin: "A".into(),
            destination: "B".into(),
            dep_runway: dep.clone(),
            arr_runway: arr.clone(),
            cruise_alt_ft: 4000.0,
            waypoints: Vec::new(),
            parking_lat: 0.0,
            parking_lon: 0.0,
        };
        let mut p = FlightProgress::new(&plan, &arr, &dep);
        let st = State { lat: 47.0, lon: 11.3, alt_msl_ft: 4000.0, gs_kt: 100.0, ..State::default() };
        let a = p.update(&st, Phase::Approach, 1.0);
        let b = p.update(&State { t: 10.0, ..st.clone() }, Phase::Climb, 1.0);
        assert!(b["overall_pct"].as_f64() >= a["overall_pct"].as_f64());
        assert_eq!(a["phases"]["cruise"], 100.0);
        assert_eq!(p.update(&st, Phase::Done, 1.0)["overall_pct"], 100.0);
    }
}
