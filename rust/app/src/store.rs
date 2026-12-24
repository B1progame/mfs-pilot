//! What the dashboard shows: the Rust counterpart of `web/bus.py`, as far as the demo needs it.

use mfs_core::types::{Plan, Runway, State, Waypoint};
use serde_json::{json, Map, Value};
use std::collections::VecDeque;
use std::sync::{Arc, Mutex, MutexGuard};
use std::time::{Instant, SystemTime, UNIX_EPOCH};

/// Commands of the page that the pilot (or this store) understands.
pub const COMMANDS: &[&str] = &[
    "pause", "resume", "stop", "kill", "set_sim_rate_max", "set_sim_rate", "rate_mode", "start_flight",
    "ack_alarm", "skip_to_phase", "go_around", "divert", "rescan", "takeover", "hand_over",
];

pub type Shared = Arc<Mutex<Store>>;

pub fn lock(s: &Shared) -> MutexGuard<'_, Store> {
    s.lock().unwrap_or_else(|e| e.into_inner())
}

pub fn now() -> f64 {
    SystemTime::now().duration_since(UNIX_EPOCH).map_or(0.0, |d| d.as_secs_f64())
}

fn push<T>(q: &mut VecDeque<T>, cap: usize, v: T) {
    if q.len() >= cap {
        q.pop_front();
    }
    q.push_back(v);
}

fn newer(q: &VecDeque<Value>, seq: u64) -> Vec<Value> {
    q.iter().filter(|v| v["seq"].as_u64().unwrap_or(0) > seq).cloned().collect()
}

#[derive(Default)]
pub struct Store {
    state: Value,
    phase: Value,
    controller: Value,
    extra: Value,
    plan: Value,
    route: Value,
    pub plan_rev: u64,
    pub route_rev: u64,
    rate: Map<String, Value>,
    alarms: Vec<Value>,
    alarm_seq: u64,
    pub setup: Map<String, Value>,
    pub session: Value,
    pub mind: Value,
    pub progress: Value,
    pub scan: Value,
    pub profile: Value,
    pub flights: Vec<Value>,
    events: VecDeque<Value>,
    pub event_seq: u64,
    samples: VecDeque<Value>,
    pub sample_seq: u64,
    track: VecDeque<Value>,
    pub track_seq: u64,
    commands: VecDeque<(String, Value)>,
    paused: bool,
    published: Option<Instant>,
    sampled: Option<Instant>,
    tracked: Option<Instant>,
}

impl Store {
    pub fn shared() -> Shared {
        let mut s = Store {
            controller: json!({}),
            extra: json!({}),
            mind: json!({"decision_seq": 0, "decisions": []}),
            progress: json!({}),
            scan: json!({}),
            ..Store::default()
        };
        s.rate.insert("mode".into(), json!("auto"));
        s.rate.insert("user_rate".into(), json!(1.0));
        Arc::new(Mutex::new(s))
    }

    /// A new demo flight: forget the last track and alarms.
    pub fn new_flight(&mut self) {
        self.track.clear();
        self.track_seq = 0;
        self.mind = json!({"decision_seq": 0, "decisions": []});
        self.progress = json!({});
        self.alarms.clear();
        self.paused = false;
        self.commands.clear();
    }

    pub fn push_event(&mut self, level: &str, text: &str) {
        self.event_seq += 1;
        let e = json!({"seq": self.event_seq, "ts": now(), "level": level, "text": text});
        push(&mut self.events, 200, e);
    }

    pub fn raise_alarm(&mut self, key: &str, level: &str, text: &str, sound: bool) {
        if self.alarms.iter().any(|a| a["key"] == key && a["text"] == text && a["level"] == level) {
            return;
        }
        self.alarms.retain(|a| a["key"] != key);
        self.alarm_seq += 1;
        self.alarms.push(json!({"key": key, "level": level, "text": text, "sound": sound,
            "seq": self.alarm_seq, "ts": now(), "acked": false}));
        let ev = match level {
            "critical" => "error",
            "warn" => "warn",
            _ => "info",
        };
        self.push_event(ev, &format!("Alarm: {text}"));
    }

    pub fn clear_alarm(&mut self, key: &str) {
        self.alarms.retain(|a| a["key"] != key);
    }

    pub fn push_command(&mut self, name: &str, value: Value) -> Result<(), String> {
        if !COMMANDS.contains(&name) {
            return Err(format!("unknown command: {name}"));
        }
        match name {
            "ack_alarm" => {
                for a in &mut self.alarms {
                    if value.is_null() || value == "all" || a["key"] == value {
                        a["acked"] = json!(true);
                    }
                }
                return Ok(());
            }
            "pause" => self.paused = true,
            "resume" | "stop" | "kill" => self.paused = false,
            "set_sim_rate" => {
                let v = value.as_f64().or_else(|| value.as_str()?.parse().ok());
                let v = v.filter(|v| (0.25..=128.0).contains(v)).ok_or("sim rate out of range")?;
                self.rate.insert("user_rate".into(), json!(v));
                if self.rate["mode"] != "unlocked" {
                    self.rate.insert("mode".into(), json!("manual"));
                }
            }
            "rate_mode" => {
                self.rate.insert("mode".into(), value.clone());
            }
            _ => {}
        }
        let text = if value.is_null() { format!("Command: {name}") } else { format!("Command: {name} {value}") };
        self.push_event("info", &text);
        push(&mut self.commands, 64, (name.to_string(), value));
        Ok(())
    }

    pub fn pop_commands(&mut self) -> Vec<(String, Value)> {
        self.commands.drain(..).collect()
    }

    pub fn set_rate_state(&mut self, state: Value) {
        if let Value::Object(m) = state {
            self.rate.extend(m);
        }
    }

    pub fn set_plan(&mut self, p: &Plan) {
        let rw = |r: &Runway| {
            // far end of the runway on a flat earth: good enough for a map line
            let h = r.heading_true.to_radians();
            let far_lat = r.threshold_lat + h.cos() * r.length_m / 111_320.0;
            let far_lon = r.threshold_lon + h.sin() * r.length_m / (111_320.0 * r.threshold_lat.to_radians().cos());
            json!({"icao": r.icao, "ident": r.ident, "lat": r.threshold_lat, "lon": r.threshold_lon,
                "far_lat": far_lat, "far_lon": far_lon, "heading": r.heading_true, "length_m": r.length_m})
        };
        let (dep, arr) = (rw(&p.dep_runway), rw(&p.arr_runway));
        let wps: Vec<Value> =
            p.waypoints.iter().map(|w| json!({"lat": w.lat, "lon": w.lon, "alt_ft": w.alt_ft, "name": w.name})).collect();
        let parking = json!({"lat": p.parking_lat, "lon": p.parking_lon});
        self.plan = json!({"origin": p.origin, "destination": p.destination, "cruise_alt_ft": p.cruise_alt_ft,
            "dep_runway": dep, "arr_runway": arr, "waypoints": wps, "parking": parking});
        self.plan_rev += 1;
        self.set_route(&[]);
    }

    pub fn set_route(&mut self, fixes: &[Waypoint]) {
        if self.plan.is_null() {
            return;
        }
        let mid = |role: &str, rw: &Value| {
            let m = |a: &str, b: &str| (rw[a].as_f64().unwrap_or(0.0) + rw[b].as_f64().unwrap_or(0.0)) / 2.0;
            json!({"role": role, "icao": rw["icao"], "lat": m("lat", "far_lat"), "lon": m("lon", "far_lon")})
        };
        let mut route = self.plan.clone();
        route["airports"] =
            json!([mid("departure", &self.plan["dep_runway"]), mid("arrival", &self.plan["arr_runway"])]);
        route["fixes"] = fixes
            .iter()
            .take(40)
            .map(|w| json!({"lat": w.lat, "lon": w.lon, "alt_ft": w.alt_ft.unwrap_or(0.0), "name": w.name}))
            .collect();
        self.route = route;
        self.route_rev += 1;
    }

    pub fn publish(&mut self, st: &State, phase: Value, status: Option<&Map<String, Value>>, extra: Value) {
        let mut sd = serde_json::to_value(st).unwrap_or_default();
        if let Some(m) = sd.as_object_mut() {
            m.remove("raw");
        }
        self.phase = phase;
        self.controller = status.cloned().map_or_else(|| json!({}), Value::Object);
        if extra.is_object() {
            self.extra = extra;
        }
        let t = Instant::now();
        self.published = Some(t);
        if self.sampled.is_none_or(|l| (t - l).as_secs_f64() >= 0.5) {
            self.sampled = Some(t);
            self.sample_seq += 1;
            let s = json!({"seq": self.sample_seq, "ts": now(), "phase": self.phase, "lat": st.lat, "lon": st.lon,
                "alt": st.alt_msl_ft, "agl": st.alt_agl_ft, "ias": st.ias_kt, "gs": st.gs_kt, "vs": st.vs_fpm,
                "hdg": st.heading_mag});
            push(&mut self.samples, 600, s);
        }
        if self.tracked.is_none_or(|l| (t - l).as_secs_f64() >= 2.0) {
            self.tracked = Some(t);
            self.track_seq += 1;
            let p = json!([self.track_seq, st.lat, st.lon, st.alt_msl_ft.round(), st.ias_kt.round()]);
            push(&mut self.track, 600, p);
        }
        self.state = sd;
    }

    pub fn snapshot(&self, history: bool) -> Value {
        let age = self.published.map(|t| t.elapsed().as_secs_f64());
        let paused = self.paused || self.state["paused"] == true;
        let mut snap = json!({
            "ts": now(), "connected": age.is_some_and(|a| a < 5.0), "age_s": age, "phase": self.phase,
            "paused": paused, "state": self.state, "controller": self.controller, "extra": self.extra,
            "setup": self.setup, "career": {}, "career_rev": 0, "plan_rev": self.plan_rev, "sim_rate_max": 1.0,
            "rate": self.rate, "alarms": self.alarms, "alarm_seq": self.alarm_seq, "session": self.session,
            "scan": self.scan, "progress": self.progress, "mind": self.mind, "track_seq": self.track_seq,
            "route_rev": self.route_rev, "event_seq": self.event_seq, "sample_seq": self.sample_seq,
            "pending_commands": self.commands.len(),
        });
        if history {
            snap["track"] = self.track.iter().cloned().collect();
            snap["route"] = self.route.clone();
            snap["plan"] = self.plan.clone();
            snap["events"] = self.events.iter().cloned().collect();
            snap["samples"] = self.samples.iter().cloned().collect();
        }
        snap
    }

    pub fn events_since(&self, seq: u64) -> Vec<Value> {
        newer(&self.events, seq)
    }

    pub fn samples_since(&self, seq: u64) -> Vec<Value> {
        newer(&self.samples, seq)
    }

    pub fn track_since(&self, seq: u64) -> Vec<Value> {
        self.track.iter().filter(|p| p[0].as_u64().unwrap_or(0) > seq).cloned().collect()
    }

    pub fn route(&self) -> Value {
        self.route.clone()
    }

    pub fn plan(&self) -> Value {
        self.plan.clone()
    }
}
