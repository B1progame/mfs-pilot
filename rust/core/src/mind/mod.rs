//! The pilot's mind: what the AI is doing, why, and what comes next, in plain words for the dashboard
//! (Python: mind.py). Pure computation; all text comes from [`strings`].

mod strings;

use std::collections::{HashMap, VecDeque};
use std::time::{Duration, Instant};

use serde_json::{json, Map, Value};

use crate::types::{Aircraft, Phase, Plan, Runway, State};


/// What the pilot knows beyond the sim state.
pub struct Ctx<'a> {
    pub ac: &'a Aircraft,
    pub plan: &'a Plan,
    pub dep_rw: &'a Runway,
    pub arr_rw: &'a Runway,
    pub sub: &'a str,
    /// `None` until the preflight looked.
    pub ap_ok: Option<bool>,
    pub engine_out: bool,
    /// The user flies.
    pub manual: bool,
    pub go_arounds: u32,
    pub rate: &'a Value,
    pub safety_alerts: &'a [String],
    pub paused_reason: &'a str,
    pub start_attempt: u32,
    pub reason: &'a str,
    /// (from, knots) of the weather check.
    pub wind: Option<(f64, f64)>,
}

/// Fills `{name}`, `{name:.0f}`, `{name:.1f}`, `{name:g}`.
fn fill(template: &str, args: &[(&str, Value)]) -> String {
    let mut out = String::new();
    let mut rest = template;
    while let Some(a) = rest.find('{') {
        let Some(b) = rest[a..].find('}') else { break };
        out.push_str(&rest[..a]);
        let spec = &rest[a + 1..a + b];
        let (name, format) = spec.split_once(':').unwrap_or((spec, ""));
        match args.iter().find(|x| x.0 == name) {
            Some((_, v)) => match (v.as_f64(), format) {
                (Some(n), ".0f") => out.push_str(&format!("{n:.0}")),
                (Some(n), ".1f") => out.push_str(&format!("{n:.1}")),
                (Some(n), _) => out.push_str(&format!("{n}")),
                _ => out.push_str(&v.as_str().map_or_else(|| v.to_string(), str::to_string)),
            },
            None => out.push_str(&rest[a..=a + b]),
        }
        rest = &rest[a + b + 1..];
    }
    out.push_str(rest);
    out
}

fn num(m: &Map<String, Value>, k: &str) -> Option<f64> {
    m.get(k).and_then(Value::as_f64).filter(|v| v.is_finite())
}

fn text<'a>(m: &'a Map<String, Value>, k: &str) -> &'a str {
    m.get(k).and_then(Value::as_str).unwrap_or("")
}

fn cut(s: &str, n: usize) -> String {
    s.chars().take(n).collect()
}

pub struct Mind {
    english: bool,
    pub min_interval: Duration,
    decisions: VecDeque<Value>,
    seq: u64,
    atc: VecDeque<Value>,
    last_calc: Option<Instant>,
    phase: &'static str,
    mode: &'static str,
    seen: HashMap<String, f64>,
    preflight: Vec<(&'static str, &'static str, String)>,
    ga_reason: String,
    /// Sim time of the last state.
    t: f64,
    snap: Value,
    born: Instant,
}

impl Default for Mind {
    fn default() -> Self {
        Mind::new("de")
    }
}

impl Mind {
    pub fn new(lang: &str) -> Self {
        let mut m = Mind {
            english: lang == "en",
            min_interval: Duration::from_millis(200),
            decisions: VecDeque::new(),
            seq: 0,
            atc: VecDeque::new(),
            last_calc: None,
            phase: "",
            mode: "",
            seen: HashMap::new(),
            preflight: Vec::new(),
            ga_reason: String::new(),
            t: 0.0,
            snap: Value::Null,
            born: Instant::now(),
        };
        m.snap = json!({"lang": if m.english {"en"} else {"de"}, "ts": 0.0, "phase": "", "sub": "",
            "now": m.s("now.idle"), "why": "", "next": [], "focus": [], "checks": [], "stabilised": null,
            "mode": "hand", "mode_text": m.s("m.hand"), "confidence": 1.0, "alerts": [], "engine": {},
            "wind": {}, "sim_rate": {}});
        m
    }

    fn s(&self, key: &str) -> String {
        strings::STRINGS
            .iter()
            .find(|x| x.0 == key)
            .map_or_else(|| key.to_string(), |x| if self.english { x.2 } else { x.1 }.to_string())
    }

    pub fn t(&self, key: &str, args: &[(&str, Value)]) -> String {
        fill(&self.s(key), args)
    }

    pub fn set_preflight(&mut self, items: &[(&'static str, &'static str, String)]) {
        self.preflight = items.to_vec();
    }

    /// Append a decision. The same kind and key within 5 s of sim time is dropped.
    pub fn decide(&mut self, kind: &str, text: &str, why: &str, key: &str) {
        let sig = format!("{kind}/{}", if key.is_empty() { text } else { key });
        if self.seen.get(&sig).is_some_and(|&at| (0.0..5.0).contains(&(self.t - at))) {
            return;
        }
        if self.seen.len() > 400 {
            self.seen.clear();
        }
        self.seen.insert(sig, self.t);
        self.seq += 1;
        self.decisions.push_back(json!({"seq": self.seq, "t": (self.t * 10.0).round() / 10.0, "kind": kind,
            "text": cut(text, 200), "why": cut(why, 200), "phase": self.phase}));
        if self.decisions.len() > 200 {
            self.decisions.pop_front();
        }
    }

    pub fn attach(&mut self, plan: &Plan) {
        let dest = if plan.destination.is_empty() { &plan.arr_runway.icao } else { &plan.destination };
        let line = self.t("d.runways", &[
            ("dep", json!(plan.dep_runway.ident)),
            ("arr", json!(plan.arr_runway.ident)),
            ("dest", json!(dest)),
        ]);
        self.decide("info", &line, "", "runways");
    }

    pub fn on_atc(&mut self, goal: &str, heard: Option<&str>) {
        let t = (self.t * 10.0).round() / 10.0;
        self.atc.push_back(json!({"t": t, "dir": "pilot", "goal": goal, "text": goal}));
        let mut line = self.t("d.atc", &[("goal", json!(goal))]);
        if let Some(h) = heard.filter(|h| !h.is_empty()) {
            self.atc.push_back(json!({"t": t, "dir": "atc", "goal": goal, "text": cut(h, 200)}));
            line = format!("{line}: {h}");
        }
        while self.atc.len() > 12 {
            self.atc.pop_front();
        }
        self.decide("atc", &line, "", &format!("atc:{goal}"));
    }

    /// A pilot event as a human-readable decision; unknown ones are ignored.
    pub fn on_event(&mut self, name: &str, kw: &Value) {
        let empty = Map::new();
        let kw = kw.as_object().unwrap_or(&empty);
        let get = |k: &str| kw.get(k).cloned().unwrap_or_else(|| json!("?"));
        let (kind, key, line): (&str, String, String) = match name {
            "weather" => {
                let (kind, id) = match text(kw, "go") {
                    "True" | "go" => ("go", "d.weather_go"),
                    "caution" => ("go", "d.weather_caution"),
                    "no-go" => ("warn", "d.weather_nogo"),
                    _ => ("warn", "d.weather_unknown"),
                };
                (kind, "weather".into(), self.s(id))
            }
            "preflight" => {
                let ap = kw.get("ap").and_then(Value::as_bool).unwrap_or(false);
                let line = self.t("d.preflight", &[
                    ("fuel", json!(num(kw, "fuel").unwrap_or(0.0))),
                    ("ap", json!(self.s(if ap { "ja" } else { "nein" }))),
                ]);
                self.decide("info", &line, "", "preflight");
                let id = if ap { "d.ap_on" } else { "d.ap_hand" };
                ("mode", id[2..].into(), self.s(id))
            }
            "rate" => (
                "rate",
                "rate".into(),
                self.t("d.rate", &[("rate", json!(num(kw, "rate").unwrap_or(1.0))), ("why", get("why"))]),
            ),
            "go_around" => {
                self.ga_reason = text(kw, "reason").to_string();
                ("warn", "ga".into(), self.t("d.go_around", &[("n", get("n")), ("reason", get("reason"))]))
            }
            "divert" => ("warn", "divert".into(), self.t("d.divert", &[("to", get("to")), ("icao", get("icao"))])),
            "safety" => (
                "safety",
                format!("safety:{}", text(kw, "alert")),
                self.t("d.safety", &[("alert", get("alert"))]),
            ),
            "emergency" => (
                "emergency",
                format!("emg:{}", text(kw, "key")),
                self.t("d.emergency", &[("text", get("text"))]),
            ),
            "engine_failure" => ("emergency", "engfail".into(), self.s("d.engine_failure")),
            "takeover" | "takeover_end" => ("mode", name.into(), self.s(&format!("d.{name}"))),
            "pattern" | "reapproach" => ("info", name.into(), self.t(&format!("d.{name}"), &[("n", get("n"))])),
            "approach_speed" => (
                "info",
                "vapp".into(),
                self.t("d.approach_speed", &[("add", json!(num(kw, "add_kt").unwrap_or(0.0)))]),
            ),
            "retry" | "taxi_fallback" | "taxi_stuck" | "timeout" | "no_taxi_in" | "stage_complete"
            | "engine_running" | "crash" => (
                if matches!(name, "retry" | "taxi_stuck" | "timeout" | "crash") { "warn" } else { "info" },
                name.into(),
                self.t(&format!("d.{name}"), &[("what", get("what"))]),
            ),
            "abort" => ("emergency", "abort".into(), self.t("d.abort", &[("reason", get("reason"))])),
            _ => return,
        };
        let why = if name == "weather" { text(kw, "reasons").to_string() } else { String::new() };
        self.decide(kind, &line, &why, &key);
    }

    /// Call every tick; recomputes only after `min_interval` or on a new phase.
    pub fn update(&mut self, st: &State, phase: Phase, ctl: &Map<String, Value>, ctx: &Ctx) {
        self.t = st.t;
        let ph = phase.as_str();
        if ph == self.phase && self.last_calc.is_some_and(|c| c.elapsed() < self.min_interval) {
            return;
        }
        if ph != self.phase {
            self.phase = ph;
            let line = self.t("d.phase", &[("phase", json!(ph))]);
            self.decide("phase", &line, "", &format!("phase:{ph}"));
        }
        self.last_calc = Some(Instant::now());
        self.snap = self.compute(st, ph, ctl, ctx);
    }

    pub fn snapshot(&self) -> Value {
        let mut s = self.snap.clone();
        s["decisions"] = json!(self.decisions);
        s["decision_seq"] = json!(self.seq);
        s["atc"] = json!(self.atc);
        s
    }

    fn compute(&mut self, st: &State, ph: &'static str, ctl: &Map<String, Value>, c: &Ctx) -> Value {
        let mode = if c.manual {
            "manual"
        } else if text(ctl, "mode") == "ap" && st.ap_master {
            "autopilot"
        } else {
            "hand"
        };
        self.track_mode(mode, ctl);
        let paused = !c.paused_reason.is_empty() || st.paused;
        let (now, why) = self.now_why(st, ph, ctl, c, mode, paused);
        let (checks, stabilised) = self.checks(st, ph, ctl, c, mode);
        let rw = match ph {
            "cruise" | "descent" | "approach" | "landing" | "rollout" => c.arr_rw,
            _ => c.dep_rw,
        };
        let wind = c.wind.map_or_else(
            || json!({}),
            |(dir, kt)| {
                let rel = (dir - rw.heading_true).to_radians();
                json!({"dir": dir.round(), "kt": (kt * 10.0).round() / 10.0, "gust_kt": null,
                    "head_kt": (kt * rel.cos() * 10.0).round() / 10.0,
                    "cross_kt": (kt * rel.sin() * 10.0).round() / 10.0, "source": "weather"})
            },
        );
        let mut confidence = 1.0;
        for ch in &checks {
            confidence -= match ch["state"].as_str() {
                Some("fail") => 0.25,
                Some("warn") => 0.08,
                _ => 0.0,
            };
        }
        confidence -= 0.1 * c.go_arounds.min(3) as f64;
        if mode == "hand" && matches!(ph, "cruise" | "climb" | "descent") {
            confidence -= 0.05;
        }
        if c.engine_out {
            confidence -= 0.2;
        }
        json!({
            "lang": if self.english { "en" } else { "de" },
            "ts": self.born.elapsed().as_secs_f64(), "phase": ph, "sub": c.sub, "now": now, "why": why,
            "next": self.next(st, ph, ctl, c), "focus": self.focus(st, ph, ctl),
            "checks": checks, "stabilised": stabilised, "mode": mode, "mode_text": self.s(&format!("m.{mode}")),
            "confidence": (f64::clamp(confidence, 0.05, 1.0) * 100.0).round() / 100.0, "alerts": [],
            "engine": {"running": st.engine_running, "rpm": st.rpm.round(),
                "throttle": (st.throttle * 100.0).round() / 100.0,
                "fuel_gal": (st.fuel_gal * 10.0).round() / 10.0, "fuel_flow_gph": null, "endurance_min": null},
            "wind": wind,
            "sim_rate": {"actual": st.sim_rate, "target": c.rate["target"], "mode": c.rate["mode"],
                "cap": c.rate["cap"], "cap_reason": c.rate["cap_reason"]},
        })
    }

    fn track_mode(&mut self, mode: &'static str, ctl: &Map<String, Value>) {
        let prev = std::mem::replace(&mut self.mode, mode);
        if prev.is_empty() || prev == mode {
            return;
        }
        let fail = text(ctl, "ap_fail");
        let (key, line) = if mode == "autopilot" {
            ("ap_on", self.s("d.ap_on"))
        } else if mode == "manual" {
            ("takeover", self.s("d.takeover"))
        } else if prev == "autopilot" && !fail.is_empty() {
            ("ap_fail", self.t("d.ap_fail", &[("why", json!(fail))]))
        } else if prev == "manual" {
            ("takeover_end", self.s("d.takeover_end"))
        } else {
            return;
        };
        self.decide("mode", &line, "", key);
    }

    fn now_why(
        &self,
        st: &State,
        ph: &str,
        ctl: &Map<String, Value>,
        c: &Ctx,
        mode: &str,
        paused: bool,
    ) -> (String, String) {
        let pair = |now: &str, args: &[(&str, Value)], why: &str, wargs: &[(&str, Value)]| {
            (self.t(now, args), self.t(why, wargs))
        };
        let plain = |id: &str| (self.s(&format!("now.{id}")), self.s(&format!("why.{id}")));
        if paused {
            let reason = match c.paused_reason {
                "" => self.s(if st.paused { "pause.cmd" } else { "pause.none" }),
                r if r.starts_with("pause.") => self.s(r),
                r => r.to_string(),
            };
            return pair("now.paused", &[("reason", json!(reason))], "why.paused", &[]);
        }
        if mode == "manual" {
            return plain("takeover");
        }
        let (ias, vs, alt) = (st.ias_kt, st.vs_fpm, st.alt_msl_ft);
        let (dep, arr) = (&c.dep_rw.ident, &c.arr_rw.ident);
        let cruise = c.plan.cruise_alt_ft;
        let lp = text(ctl, "phase");
        match ph {
            "preflight" if self.preflight.iter().any(|p| p.0 == "weather" && p.1 == "fail") => plain("preflight_wait"),
            "preflight" => plain("preflight"),
            "engine_start" => pair("now.engine_start", &[("n", json!(c.start_attempt.max(1)))], "why.engine_start", &[]),
            "taxi_out" if ctl.get("held").and_then(Value::as_bool) == Some(true) => plain("taxi_hold"),
            "taxi_out" => pair(
                "now.taxi_out",
                &[("gs", json!(st.gs_kt)), ("rw", json!(dep)), ("rem", json!(num(ctl, "remaining_m").unwrap_or(0.0)))],
                "why.taxi_out",
                &[],
            ),
            "takeoff" if matches!(lp, "lineup" | "") && ias < 5.0 => {
                pair("now.lineup", &[("rw", json!(dep))], "why.lineup", &[])
            }
            "takeoff" => pair(
                "now.takeoff",
                &[("rw", json!(dep)), ("ias", json!(ias)), ("vr", json!(c.ac.vr))],
                "why.takeoff",
                &[],
            ),
            "climb" => {
                let tgt = if cruise != 0.0 { cruise } else { num(ctl, "alt_tgt").unwrap_or(0.0) };
                pair(
                    "now.climb",
                    &[("ias", json!(ias)), ("vs", json!(vs)), ("tgt", json!(tgt))],
                    "why.climb",
                    &[("v", json!(c.ac.v_climb))],
                )
            }
            "cruise" => pair(
                "now.cruise",
                &[("alt", json!(alt)), ("ias", json!(ias))],
                if mode == "autopilot" { "why.cruise" } else { "why.cruise_hand" },
                &[("alt", json!(cruise))],
            ),
            "descent" => {
                let dest = if c.plan.destination.is_empty() { arr } else { &c.plan.destination };
                pair(
                    "now.descent",
                    &[("vs", json!(vs.abs())), ("ias", json!(ias)), ("dest", json!(dest))],
                    "why.descent",
                    &[],
                )
            }
            "approach" | "landing" => match c.sub {
                "goaround" => pair(
                    "now.goaround",
                    &[("tgt", json!(c.arr_rw.elevation_ft + 2000.0))],
                    "why.goaround",
                    &[("reason", json!(if self.ga_reason.is_empty() { "?" } else { &self.ga_reason }))],
                ),
                "pattern" => plain("pattern"),
                "glide" => pair("now.glide", &[("rw", json!(arr))], "why.glide", &[]),
                _ if ph == "landing" => {
                    let flare = lp == "flare" || st.alt_agl_ft <= c.ac.flare_height_ft + 5.0;
                    pair(
                        if flare { "now.flare" } else { "now.landing" },
                        &[("agl", json!(st.alt_agl_ft))],
                        "why.landing",
                        &[],
                    )
                }
                _ if lp == "final" => pair(
                    "now.final",
                    &[("rw", json!(arr)), ("ias", json!(ias)), ("sink", json!((-vs).max(0.0)))],
                    "why.final",
                    &[],
                ),
                _ => pair(
                    "now.approach",
                    &[("rw", json!(arr)), ("stage", json!(num(ctl, "stage").unwrap_or(0.0) as i64))],
                    "why.approach",
                    &[],
                ),
            },
            "rollout" => pair("now.rollout", &[("ias", json!(ias))], "why.rollout", &[]),
            "taxi_in" if ctl.get("held").and_then(Value::as_bool) == Some(true) || c.sub == "wait" => {
                (self.s("now.taxi_wait"), self.s("why.taxi_in"))
            }
            "taxi_in" => pair("now.taxi_in", &[("gs", json!(st.gs_kt))], "why.taxi_in", &[]),
            "shutdown" => plain("shutdown"),
            "done" => plain("done"),
            "abort" => pair("now.abort", &[("reason", json!(c.reason))], "why.abort", &[]),
            _ => (self.s("now.idle"), String::new()),
        }
    }

    fn step(&self, id: &str, dist_nm: Option<f64>, eta_s: Option<f64>, args: &[(&str, Value)]) -> Value {
        let mut d = json!({"id": id, "text": self.t(&format!("n.{id}"), args),
            "trigger": self.t(&format!("t.{id}"), args),
            "dist_nm": dist_nm.map(|d| (d.max(0.0) * 10.0).round() / 10.0),
            "eta_s": eta_s.map(|e| e.max(0.0) as i64)});
        if let Some(e) = eta_s.map(|e| e.max(0.0).floor()) {
            d["eta"] = json!(if e < 90.0 {
                self.t("eta.s", &[("s", json!(e))])
            } else {
                self.t("eta.min", &[("m", json!(e / 60.0))])
            });
        }
        d
    }

    fn next(&self, st: &State, ph: &str, ctl: &Map<String, Value>, c: &Ctx) -> Vec<Value> {
        let gs = st.gs_kt.max(20.0);
        let (agl, vs, alt) = (st.alt_agl_ft, st.vs_fpm, st.alt_msl_ft);
        let eta_nm = |nm: Option<f64>| nm.map(|n| n / gs * 3600.0);
        let eta_ft = |ft: f64, rate: f64| (rate.abs() > 30.0).then(|| ft.abs() / rate.abs() * 60.0);
        let s = |id: &str| self.step(id, None, None, &[]);
        let rw = |id: &str, ident: &str| self.step(id, None, None, &[("rw", json!(ident))]);
        let down = |id: &str, d: f64, eta: Option<f64>| self.step(id, None, eta, &[("d", json!(d))]);
        let flare = |d: f64, eta: Option<f64>| {
            self.step("flare", None, eta, &[("h", json!(c.ac.flare_height_ft)), ("d", json!(d))])
        };
        let gate = || down("gate", (agl - 1000.0).max(0.0), eta_ft(agl - 1000.0, vs.abs().max(300.0)));
        let gear_up = c.ac.retractable_gear && !st.gear_down;
        let cruise = c.plan.cruise_alt_ft;
        let to_go = num(ctl, "dist_to_go_nm");
        let tod = to_go.zip(num(ctl, "tod_nm")).map(|(d, t)| (d - t).max(0.0));
        let tod_step = |t: f64| self.step("tod", Some(t), eta_nm(Some(t)), &[("d", json!(t))]);
        let fix = || self.step("final_fix", to_go, eta_nm(to_go), &[("d", json!(to_go.unwrap_or(0.0)))]);
        let top = |eta: Option<f64>| {
            self.step("top_of_climb", None, eta, &[("tgt", json!(cruise)), ("d", json!((cruise - alt).max(0.0)))])
        };
        let rem = num(ctl, "remaining_m").unwrap_or(0.0);
        let dep = &c.dep_rw.ident;
        let mut out = match ph {
            "preflight" => vec![s("wx_check"), s("engine_start"), s("taxi_clearance")],
            "engine_start" => vec![s("engine_running"), s("taxi_clearance"), rw("lineup", dep)],
            "taxi_out" => vec![down("hold_short", rem, None), rw("lineup", dep), s("takeoff_clr")],
            "takeoff" => vec![
                self.step("rotate", None, None, &[("vr", json!(c.ac.vr))]),
                self.step("initial_climb", None, eta_ft(500.0 - agl, vs.abs().max(500.0)), &[]),
                top(None),
            ],
            "climb" => {
                let mut v = vec![top(eta_ft((cruise - alt).max(0.0), vs))];
                v.push(tod.map_or_else(|| s("approach_brief"), tod_step));
                v.push(s("approach_brief"));
                v
            }
            "cruise" => tod.map(tod_step).into_iter().chain([s("approach_brief"), fix()]).collect(),
            "descent" => {
                let mut v = vec![fix(), self.step("configure", None, None, &[("stage", json!(1)), ("d", json!(11.0))])];
                if gear_up {
                    v.push(s("gear_down"));
                }
                v.push(gate());
                v
            }
            "approach" => match c.sub {
                "goaround" => {
                    let tgt = c.arr_rw.elevation_ft + 2000.0;
                    vec![
                        self.step(
                            "altitude_goaround",
                            None,
                            eta_ft(tgt - alt, vs),
                            &[("tgt", json!(tgt)), ("d", json!((tgt - alt).max(0.0)))],
                        ),
                        s("reapproach"),
                        s("touchdown"),
                    ]
                }
                "pattern" | "glide" => vec![gate(), flare((agl - 20.0).max(0.0), None), s("touchdown")],
                _ => {
                    let stage = num(ctl, "stage").unwrap_or(0.0).max(0.0) as usize;
                    let rate = vs.abs().max(300.0);
                    let mut v = Vec::new();
                    if stage < 4 {
                        let d = [11.0, 8.5, 6.5, 5.0][stage.min(3)];
                        v.push(self.step("configure", None, None, &[("stage", json!(stage + 1)), ("d", json!(d))]));
                    }
                    if gear_up {
                        v.push(s("gear_down"));
                    }
                    if agl > 1000.0 {
                        v.push(gate());
                    }
                    v.push(down("handover", (agl - 500.0).max(0.0), eta_ft(agl - 500.0, rate)));
                    v.push(flare((agl - 20.0).max(0.0), eta_ft(agl - 20.0, rate)));
                    v
                }
            },
            "landing" => {
                let h = c.ac.flare_height_ft;
                vec![flare((agl - h).max(0.0), eta_ft(agl - h, vs.abs().max(200.0))), s("touchdown"), s("rollout")]
            }
            "rollout" => vec![s("rollout"), s("vacate"), s("taxi_in")],
            "taxi_in" => vec![down("parking", rem, None), s("shutdown"), s("done")],
            "shutdown" => vec![s("shutdown"), s("done"), s("next_flight")],
            "done" => vec![s("next_flight")],
            _ => Vec::new(),
        };
        out.truncate(5);
        out
    }

    fn focus(&self, st: &State, ph: &str, ctl: &Map<String, Value>) -> Vec<Value> {
        let mut out = Vec::new();
        let mut add = |id: &str, value: String, state: &str| {
            out.push(json!({"id": id, "label": self.s(&format!("f.{id}")), "value": value, "state": state}));
        };
        let side = |v: f64, pos: &str, neg: &str| self.s(if v >= 0.0 { pos } else { neg });
        let grade = |v: f64, ok: f64, warn: f64| {
            if v < ok { "ok" } else if v < warn { "warn" } else { "fail" }
        };
        let close = matches!(ph, "approach" | "landing");
        if let (true, Some(x)) = (close || matches!(ph, "rollout" | "takeoff"), num(ctl, "cross_m")) {
            add("cross", format!("{:.1} m {}", x.abs(), side(x, "f.right", "f.left")), grade(x.abs(), 10.0, 30.0));
        }
        if let (true, Some(d)) = (close, num(ctl, "dev_ft")) {
            add("dev", format!("{:.0} ft {}", d.abs(), side(d, "f.high", "f.low")), grade(d.abs(), 75.0, 150.0));
        }
        if close || ph == "descent" {
            let sink = (-st.vs_fpm).max(0.0);
            add("sink", format!("{sink:.0} ft/min"), grade(sink, 700.0, 1000.0));
        }
        if matches!(ph, "climb" | "cruise" | "descent") {
            if let Some(e) = num(ctl, "alt_err_ft") {
                add("alt_err", format!("{:.0} ft", e.abs()), if e.abs() < 150.0 { "ok" } else { "warn" });
            }
            if let Some(x) = num(ctl, "xtk_m") {
                let v = format!("{:.0} m {}", x.abs(), side(x, "f.right", "f.left"));
                add("xtk", v, if x.abs() < 500.0 { "ok" } else { "warn" });
            }
        }
        if matches!(ph, "taxi_out" | "taxi_in") {
            add("gs", format!("{:.0} kt", st.gs_kt), "ok");
            if let Some(r) = num(ctl, "remaining_m") {
                add("rem", format!("{r:.0} m"), "ok");
            }
            if let Some(x) = num(ctl, "xtk_m") {
                add("xtk", format!("{:.1} m", x.abs()), "ok");
            }
        }
        if matches!(ph, "takeoff" | "climb" | "cruise" | "descent" | "approach" | "landing" | "rollout") {
            let word = if self.english { "target" } else { "Ziel" };
            let tgt = num(ctl, "speed_tgt").filter(|&t| t != 0.0);
            let tail = tgt.map_or_else(String::new, |t| format!(" ({word} {t:.0})"));
            add("ias", format!("{:.0} kt{tail}", st.ias_kt), "ok");
        }
        if !st.on_ground {
            add("agl", format!("{:.0} ft", st.alt_agl_ft), "ok");
        }
        let a = st.sim_rate;
        let state = if a <= 1.0 {
            "ok"
        } else if a <= 4.0 {
            "warn"
        } else if close {
            "fail"
        } else {
            "ok"
        };
        add("rate", format!("{a}x"), state);
        out.truncate(7);
        out
    }

    fn checks(&self, st: &State, ph: &str, ctl: &Map<String, Value>, c: &Ctx, mode: &str) -> (Vec<Value>, Value) {
        let mut out = Vec::new();
        let mut add = |id: &str, state: &str, detail: String| {
            out.push(json!({"id": id, "name": self.s(&format!("c.{id}")), "state": state, "detail": detail}));
        };
        let item = |id: &str| self.preflight.iter().find(|p| p.0 == id);
        match item("weather") {
            Some(p) => add("weather", if matches!(p.1, "warn" | "fail") { p.1 } else { "ok" }, p.2.clone()),
            None => add("weather", "pending", self.s("c.pending")),
        }
        let x = num(ctl, "xtk_m").unwrap_or(0.0).abs();
        let route = match item("route").filter(|_| ph == "preflight") {
            Some(p) => p.2.clone(),
            None => self.t("c.route_val", &[
                ("o", json!(c.plan.origin)),
                ("d", json!(c.plan.destination)),
                ("x", json!(x)),
            ]),
        };
        add("route", if x < 800.0 { "ok" } else { "warn" }, route);
        let fuel = st.fuel_gal;
        add(
            "fuel",
            if fuel <= 0.01 && !st.engine_running { "fail" } else { "ok" },
            self.t("c.fuel_val", &[("g", json!(fuel))]),
        );
        if c.engine_out {
            add("engine", "fail", self.s("c.engine_fail"));
        } else if st.engine_running {
            add("engine", "ok", self.t("c.engine_run", &[("rpm", json!(st.rpm))]));
        } else {
            let idle = matches!(ph, "preflight" | "engine_start" | "shutdown" | "done");
            add("engine", if idle { "ok" } else { "warn" }, self.s("c.engine_off"));
        }
        let fail = text(ctl, "ap_fail");
        if !fail.is_empty() {
            add("autopilot", "fail", self.t("c.ap_fail", &[("why", json!(fail))]));
        } else {
            match c.ap_ok {
                Some(false) => add("autopilot", "warn", self.s("c.ap_hand")),
                None => add("autopilot", "pending", self.s("c.ap_pending")),
                Some(true) => {
                    add("autopilot", "ok", format!("{} ({})", self.s("c.ap_ok"), self.s(&format!("m.{mode}"))))
                }
            }
        }
        let forced = c.rate["forced"].as_bool() == Some(true);
        let target = c.rate["target"].as_f64().unwrap_or(st.sim_rate);
        let mut rate = self.t("c.simrate_val", &[("a", json!(st.sim_rate)), ("t", json!(target))]);
        if forced {
            rate = format!("{rate}, {}", c.rate["cap_reason"].as_str().unwrap_or(""));
        }
        add("simrate", if forced { "warn" } else { "ok" }, rate);
        let alerts = c.safety_alerts[c.safety_alerts.len().saturating_sub(2)..].join("; ");
        if alerts.is_empty() {
            add("safety", "ok", self.s("c.safety_ok"));
        } else {
            add("safety", "warn", alerts);
        }
        let mut stabilised = Value::Null;
        if matches!(ph, "approach" | "landing") && matches!(text(ctl, "phase"), "final" | "flare") {
            if let Some(along) = num(ctl, "along_m") {
                let (items, ok) = self.stabilised(st, ctl, c.ac, along);
                out.extend(items);
                stabilised = json!(ok);
            }
        }
        (out, stabilised)
    }

    fn stabilised(&self, st: &State, ctl: &Map<String, Value>, ac: &Aircraft, along: f64) -> (Vec<Value>, bool) {
        let tol = 20.0 + 0.0087 * (-along).max(0.0);
        let level = |v: f64, lim: f64| if v > lim { "fail" } else if v > lim * 0.8 { "warn" } else { "ok" };
        let mut out = Vec::new();
        let mut add = |id: &str, state: &str, value: String, limit: String| {
            out.push(json!({"id": format!("stab_{id}"), "name": self.s(&format!("c.stab_{id}")), "state": state,
                "detail": value, "value": value, "limit": limit}));
        };
        let (ias, v) = (st.ias_kt, ac.v_app);
        let dv = ias - v;
        let speed = if !(-5.0..=10.0).contains(&dv) {
            "fail"
        } else if !(-3.0..=6.0).contains(&dv) {
            "warn"
        } else {
            "ok"
        };
        add("speed", speed, format!("{ias:.0} kt"), format!("{:.0}..{:.0} kt", v - 5.0, v + 10.0));
        let sink = (-st.vs_fpm).max(0.0);
        add("sink", level(sink, 1000.0), format!("{sink:.0} ft/min"), "<= 1000 ft/min".into());
        let cross = num(ctl, "cross_m").unwrap_or(0.0).abs();
        add("line", level(cross, tol), format!("{cross:.0} m"), format!("<= {tol:.0} m"));
        let dev = num(ctl, "dev_ft").unwrap_or(0.0).abs();
        add("glide", level(dev, 150.0), format!("{dev:.0} ft"), "<= 150 ft".into());
        if ac.retractable_gear {
            let word = self.s(if st.gear_down { "c.down" } else { "c.not_down" });
            add("gear", if st.gear_down { "ok" } else { "fail" }, word, self.s("c.down"));
        }
        let set = st.flaps >= ac.flaps_landing - 0.12;
        let state = if set { "ok" } else if st.alt_agl_ft < 1100.0 { "fail" } else { "warn" };
        add("flaps", state, self.s(if set { "c.set" } else { "c.not_set" }), self.s("c.set"));
        let ok = out.iter().all(|i| i["state"] != "fail");
        (out, ok)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn templates_and_decisions() {
        assert_eq!(fill("a {x:.0f} b {y} {z}", &[("x", json!(2.6)), ("y", json!("u"))]), "a 3 b u {z}");
        let mut m = Mind::new("en");
        m.on_event("go_around", &json!({"n": 1, "reason": "too fast"}));
        m.on_event("go_around", &json!({"n": 1, "reason": "too fast"}));
        let s = m.snapshot();
        assert_eq!(s["decision_seq"], 1);
        assert_eq!(s["decisions"][0]["text"], "Go-around #1: too fast");
        assert_eq!(s["now"], "Waiting for the start");
    }
}
