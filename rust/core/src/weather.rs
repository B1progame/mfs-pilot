//! Weather reading and the go / caution / no-go decision (Python: weather.py).
//! Knots, metres, feet, degC, hPa; wind direction is where it blows FROM, degrees true.

use serde_json::Value;

use crate::geo;
use crate::pilot::services::{Go, PilotSim, Weather, WeatherReport, WeatherRules};
use crate::sim::WeatherReadout;
use crate::types::{Aircraft, Plan, Runway};

#[derive(Debug, Clone, PartialEq, Default)]
pub struct Observation {
    pub wind_dir: f64,
    pub wind_kt: f64,
    /// Peak wind including gusts.
    pub gust_kt: f64,
    pub visibility_m: Option<f64>,
    pub ceiling_ft: Option<f64>,
    pub precip: i64,
    pub temperature_c: Option<f64>,
    pub qnh_hpa: Option<f64>,
    pub turbulence_kt: f64,
    pub thunderstorm: bool,
    /// False when the sim gave no weather data at all.
    pub valid: bool,
}

pub fn observe(raw: &WeatherReadout) -> Observation {
    let f = |k: &str| raw.get(k).and_then(Value::as_f64).filter(|v| !v.is_nan());
    let wind = f("AMBIENT WIND VELOCITY");
    if wind.is_none() && raw.keys().all(|k| f(k).is_none()) {
        return Observation::default();
    }
    let wind = wind.unwrap_or(0.0);
    let turb = f("TURBULENCE KT").unwrap_or(0.0);
    let gust = wind.max(wind + f("GUST KT").unwrap_or(0.0));
    Observation {
        wind_dir: geo::wrap360(f("AMBIENT WIND DIRECTION").unwrap_or(0.0)),
        wind_kt: wind,
        gust_kt: gust.max(wind + 0.5 * turb),
        visibility_m: f("AMBIENT VISIBILITY"),
        ceiling_ft: f("CEILING"),
        precip: f("AMBIENT PRECIP STATE").map_or(2, |p| p as i64),
        temperature_c: f("AMBIENT TEMPERATURE"),
        qnh_hpa: f("SEA LEVEL PRESSURE").filter(|&v| v != 0.0).or(f("BAROMETER PRESSURE")),
        turbulence_kt: turb,
        thunderstorm: f("THUNDERSTORM").is_some_and(|v| v != 0.0),
        valid: true,
    }
}

/// (headwind, crosswind): headwind negative = tailwind, crosswind positive = from the right.
pub fn components(wind_dir: f64, wind_kt: f64, runway_heading: f64) -> (f64, f64) {
    let a = geo::wrap180(wind_dir - runway_heading).to_radians();
    (wind_kt * a.cos(), wind_kt * a.sin())
}

pub fn density_altitude_ft(elev_ft: f64, temp_c: Option<f64>, qnh_hpa: Option<f64>) -> f64 {
    let pa = elev_ft + (1013.25 - qnh_hpa.filter(|&q| q != 0.0).unwrap_or(1013.25)) * 27.0;
    temp_c.map_or(pa, |t| pa + 118.8 * (t - (15.0 - 1.98 * pa / 1000.0)))
}

struct Limits {
    crosswind: f64,
    gust: f64,
    tailwind: f64,
    visibility: f64,
    ceiling: f64,
    takeoff_m: f64,
    landing_m: f64,
    turbulence: f64,
}

fn limits(ac: &Aircraft) -> Limits {
    let vs0 = 0.85 * ac.v_stall_clean;
    let class = match ac.extra.get("class").and_then(Value::as_str) {
        Some("piston") => 0,
        Some("turboprop") => 1,
        Some("jet") => 2,
        _ if vs0 < 60.0 => 0,
        _ if vs0 < 80.0 => 1,
        _ => 2,
    };
    let (xw, gust, to_m, ldg_m) =
        [(15.0, 30.0, 600.0, 500.0), (25.0, 40.0, 1000.0, 800.0), (30.0, 45.0, 1400.0, 1100.0)][class];
    let scale = (ac.v_stall_clean * 0.85 / [45.0, 65.0, 90.0][class]).clamp(0.6, 1.4);
    let get = |k: &str, d: f64| ac.extra.get(k).and_then(Value::as_f64).unwrap_or(d);
    Limits {
        crosswind: get("max_crosswind_kt", (xw * scale.sqrt().min(1.0) * 10.0_f64).round() / 10.0),
        gust: get("max_gust_kt", gust),
        tailwind: get("max_tailwind_kt", 10.0),
        visibility: get("min_visibility_m", 5000.0),
        ceiling: get("min_ceiling_ft", 1000.0),
        takeoff_m: get("takeoff_m", to_m),
        landing_m: get("landing_m", ldg_m),
        turbulence: get("max_turbulence_kt", if class == 0 { 12.0 } else { 18.0 }),
    }
}

pub fn assess(w: &Observation, ac: &Aircraft, dep: &Runway, arr: &Runway, require_weather: bool) -> WeatherReport {
    let mut out = WeatherReport {
        valid: w.valid,
        wind_dir: w.wind_dir,
        wind_kt: w.wind_kt,
        visibility_m: w.visibility_m.unwrap_or(10000.0),
        go: Go::Yes,
        reasons: Vec::new(),
        v_app_add: 0.0,
    };
    if !w.valid {
        out.reasons.push("no weather data from the sim, checks skipped".into());
        if require_weather {
            out.go = Go::Caution;
        }
        return out;
    }
    let lim = limits(ac);
    let (mut bad, mut warn) = (Vec::new(), Vec::new());
    let mut arr_head = 0.0;
    for (tag, rw, is_dep) in [("departure", dep, true), ("arrival", arr, false)] {
        let (head, cross) = components(w.wind_dir, w.wind_kt, rw.heading_true);
        let (head_g, cross_g) = components(w.wind_dir, w.gust_kt, rw.heading_true);
        if !is_dep {
            arr_head = head;
        }
        let xw = cross.abs().max(cross_g.abs());
        if xw > lim.crosswind {
            bad.push(format!(
                "{tag} runway {}: crosswind {xw:.0} kt over the limit of {:.0} kt",
                rw.ident, lim.crosswind
            ));
        } else if xw > 0.8 * lim.crosswind {
            warn.push(format!("{tag} runway {}: crosswind {xw:.0} kt near the limit", rw.ident));
        }
        let tail = (-head.min(head_g)).max(0.0);
        if tail > lim.tailwind {
            bad.push(format!("{tag} runway {}: tailwind {tail:.0} kt", rw.ident));
        }
        let da = density_altitude_ft(rw.elevation_ft, w.temperature_c, w.qnh_hpa);
        let need = if is_dep { lim.takeoff_m } else { lim.landing_m };
        let need = need * (1.0 + 0.10 * da.max(0.0) / 1000.0 + 0.05 * tail);
        if rw.length_m != 0.0 && rw.length_m < 0.9 * need {
            bad.push(format!(
                "{tag} runway {}: {:.0} m is short, need about {need:.0} m (density altitude {da:.0} ft)",
                rw.ident, rw.length_m
            ));
        } else if rw.length_m != 0.0 && rw.length_m < 1.3 * need {
            warn.push(format!("{tag} runway {}: little margin, {:.0} m vs about {need:.0} m", rw.ident, rw.length_m));
        }
    }
    let spread = (w.gust_kt - w.wind_kt).max(0.0);
    if w.gust_kt > lim.gust {
        bad.push(format!("gusts {:.0} kt over the limit of {:.0} kt", w.gust_kt, lim.gust));
    } else if spread >= 10.0 {
        warn.push(format!("gusty: spread {spread:.0} kt"));
    }
    if w.turbulence_kt > lim.turbulence {
        bad.push(format!("turbulence {:.0} kt over the limit", w.turbulence_kt));
    }
    if let Some(vis) = w.visibility_m {
        if vis < lim.visibility {
            bad.push(format!(
                "visibility {:.1} km below the minimum {:.1} km",
                vis / 1000.0,
                lim.visibility / 1000.0
            ));
        } else if vis < 8000.0 {
            warn.push(format!("reduced visibility {:.1} km", vis / 1000.0));
        }
    }
    if let Some(c) = w.ceiling_ft.filter(|&c| c < lim.ceiling) {
        bad.push(format!("ceiling {c:.0} ft below the minimum {:.0} ft", lim.ceiling));
    }
    if w.thunderstorm {
        bad.push("thunderstorm reported".into());
    }
    if w.precip == 4 || w.precip == 8 {
        if w.precip == 8 && w.visibility_m.is_some_and(|v| v < 8000.0) {
            bad.push("snow with reduced visibility".into());
        } else {
            warn.push(format!("precipitation: {}", if w.precip == 8 { "snow" } else { "rain" }));
        }
    }
    out.v_app_add = ((0.5 * arr_head.max(0.0) + 0.5 * spread).clamp(0.0, 15.0) * 10.0).round() / 10.0;
    out.go = match (bad.is_empty(), warn.is_empty()) {
        (false, _) => Go::No,
        (true, false) => Go::Caution,
        _ => Go::Yes,
    };
    out.reasons = bad.into_iter().chain(warn).collect();
    if out.reasons.is_empty() {
        out.reasons.push("weather within limits".into());
    }
    out
}

/// The pilot's weather check: reads the sim and judges both runways.
#[derive(Default)]
pub struct SimWeather;

impl Weather for SimWeather {
    fn assess(&mut self, sim: &mut dyn PilotSim, ac: &Aircraft, plan: &Plan, _rules: &WeatherRules) -> WeatherReport {
        let seen = sim.weather_vars().map(|raw| observe(&raw)).unwrap_or_default();
        assess(&seen, ac, &plan.dep_runway, &plan.arr_runway, false)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use serde_json::json;

    fn raw(v: serde_json::Value) -> WeatherReadout {
        v.as_object().unwrap().clone()
    }

    #[test]
    fn crosswind_stops_the_flight_and_calm_does_not() {
        let ac = crate::sim::fake::FakeSim::new(47.0, 11.0, 90.0, Default::default()).ac.clone();
        let rw = Runway::new("DEMA", "09", 47.0, 11.0, 90.0, 1400.0);
        let windy = observe(&raw(json!({"AMBIENT WIND DIRECTION": 180.0, "AMBIENT WIND VELOCITY": 30.0})));
        let r = assess(&windy, &ac, &rw, &rw, false);
        assert_eq!(r.go, Go::No);
        assert!(r.reasons[0].contains("crosswind 30 kt"), "{:?}", r.reasons);
        let calm = observe(&raw(json!({"AMBIENT WIND DIRECTION": 90.0, "AMBIENT WIND VELOCITY": 6.0})));
        let r = assess(&calm, &ac, &rw, &rw, false);
        assert_eq!((r.go, r.v_app_add), (Go::Yes, 3.0));
        assert!(!observe(&raw(json!({"AMBIENT WIND VELOCITY": null}))).valid);
    }
}
