//! JSONL flight logs plus text summary and flight notes (port of `mfs_pilot/logbook.py`).
//!
//! Differences from Python: there is no built-in default `runs/` directory (the caller passes one),
//! and the JSON lines are written without the spaces `json.dumps` adds.

use std::collections::HashMap;
use std::fs::{self, File};
use std::io::{self, Write};
use std::path::{Path, PathBuf};
use std::time::{SystemTime, UNIX_EPOCH};

use serde_json::{json, Map, Value};

use crate::types::{Controls, Phase, State};

/// Round floats to 5 decimals like Python's `_clean` (NaN/inf are already null in a [`Value`]).
fn clean(v: &mut Value) {
    match v {
        Value::Number(n) if n.is_f64() => {
            let x = n.as_f64().unwrap_or(0.0);
            *v = json!(round_to(x, 5));
        }
        Value::Object(m) => m.values_mut().for_each(clean),
        Value::Array(a) => a.iter_mut().for_each(clean),
        _ => {}
    }
}

/// Python's `round(x, digits)` (correctly rounded from the exact binary value).
pub fn round_to(x: f64, digits: usize) -> f64 {
    format!("{x:.digits$}").parse().unwrap_or(x)
}

/// A local calendar time (year, month, day, hour, minute, second).
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct LocalTime {
    pub year: u16,
    pub month: u16,
    pub day: u16,
    pub hour: u16,
    pub minute: u16,
    pub second: u16,
}

#[cfg(windows)]
pub fn local_time(unix: f64) -> LocalTime {
    #[repr(C)]
    #[derive(Default)]
    struct SystemTimeW {
        year: u16,
        month: u16,
        day_of_week: u16,
        day: u16,
        hour: u16,
        minute: u16,
        second: u16,
        ms: u16,
    }
    #[link(name = "kernel32")]
    extern "system" {
        fn FileTimeToSystemTime(file_time: *const u64, system_time: *mut SystemTimeW) -> i32;
        fn SystemTimeToTzSpecificLocalTime(zone: *const u8, utc: *const SystemTimeW, local: *mut SystemTimeW) -> i32;
    }
    // FILETIME: 100 ns ticks since 1601-01-01.
    let ticks = ((unix.max(0.0) + 11_644_473_600.0) * 1e7) as u64;
    let (mut utc, mut local) = (SystemTimeW::default(), SystemTimeW::default());
    // SAFETY: plain out-parameters of the documented size; a null zone means the current one.
    unsafe {
        FileTimeToSystemTime(&ticks, &mut utc);
        SystemTimeToTzSpecificLocalTime(std::ptr::null(), &utc, &mut local);
    }
    LocalTime {
        year: local.year,
        month: local.month,
        day: local.day,
        hour: local.hour,
        minute: local.minute,
        second: local.second,
    }
}

/// Without Windows: UTC.
#[cfg(not(windows))]
pub fn local_time(unix: f64) -> LocalTime {
    let secs = unix.max(0.0) as i64;
    let (days, rest) = (secs / 86_400, secs % 86_400);
    let z = days + 719_468;
    let era = z / 146_097;
    let doe = z - era * 146_097;
    let yoe = (doe - doe / 1460 + doe / 36_524 - doe / 146_096) / 365;
    let doy = doe - (365 * yoe + yoe / 4 - yoe / 100);
    let mp = (5 * doy + 2) / 153;
    let month = if mp < 10 { mp + 3 } else { mp - 9 };
    LocalTime {
        year: (yoe + era * 400 + i64::from(month <= 2)) as u16,
        month: month as u16,
        day: (doy - (153 * mp + 2) / 5 + 1) as u16,
        hour: (rest / 3600) as u16,
        minute: (rest % 3600 / 60) as u16,
        second: (rest % 60) as u16,
    }
}

fn unix_now() -> f64 {
    SystemTime::now().duration_since(UNIX_EPOCH).map_or(0.0, |d| d.as_secs_f64())
}

pub struct Logbook {
    pub enabled: bool,
    pub sample_period: f64,
    pub status_period: f64,
    last_sample: f64,
    last_status: HashMap<String, f64>,
    last_cmd_t: f64,
    pub path: Option<PathBuf>,
    file: Option<File>,
    /// In-memory mirror of the non-sample records (also when disabled).
    pub events: Vec<Value>,
}

impl Logbook {
    pub fn disabled() -> Self {
        Logbook {
            enabled: false,
            sample_period: 1.0,
            status_period: 5.0,
            last_sample: -1e18,
            last_status: HashMap::new(),
            last_cmd_t: -1e18,
            path: None,
            file: None,
            events: Vec::new(),
        }
    }

    /// Creates `directory/<name or flight_DATE_TIME>.jsonl`, never overwriting an older log.
    pub fn create(directory: impl AsRef<Path>, name: Option<&str>) -> io::Result<Self> {
        let d = directory.as_ref();
        fs::create_dir_all(d)?;
        let stem = name.map(str::to_string).unwrap_or_else(|| {
            let t = local_time(unix_now());
            format!("flight_{:04}{:02}{:02}_{:02}{:02}{:02}", t.year, t.month, t.day, t.hour, t.minute, t.second)
        });
        let mut p = d.join(format!("{stem}.jsonl"));
        let mut n = 1;
        while p.exists() {
            p = d.join(format!("{stem}_{n}.jsonl"));
            n += 1;
        }
        let file = File::create(&p)?;
        Ok(Logbook { enabled: true, path: Some(p), file: Some(file), ..Self::disabled() })
    }

    fn file_line(&mut self, rec: &Value) {
        // A log that cannot be written must not end the flight.
        if let Some(f) = self.file.as_mut() {
            let _ = writeln!(f, "{rec}");
            let _ = f.flush();
        }
    }

    /// `head` plus the fields of the object `kw`.
    fn write(&mut self, mut head: Value, kw: Value) {
        if let (Some(h), Value::Object(extra)) = (head.as_object_mut(), kw) {
            h.extend(extra);
        }
        clean(&mut head);
        if head["k"] != "sample" {
            self.events.push(head.clone());
        }
        self.file_line(&head);
    }

    pub fn meta(&mut self, kw: Value) {
        self.write(json!({"k": "meta", "wall": unix_now()}), kw);
    }

    pub fn sample(&mut self, st: &State, phase: Phase, force: bool) {
        if !force && st.t - self.last_sample < self.sample_period {
            return;
        }
        self.last_sample = st.t;
        let rec = json!({
            "k": "sample", "t": st.t, "phase": phase.as_str(),
            "lat": st.lat, "lon": st.lon, "alt_msl_ft": st.alt_msl_ft, "alt_agl_ft": st.alt_agl_ft,
            "ias_kt": st.ias_kt, "gs_kt": st.gs_kt, "vs_fpm": st.vs_fpm, "pitch_deg": st.pitch_deg,
            "bank_deg": st.bank_deg, "heading_true": st.heading_true, "heading_mag": st.heading_mag,
            "on_ground": st.on_ground, "gear_down": st.gear_down, "flaps": st.flaps,
            "throttle": st.throttle, "engine_running": st.engine_running, "fuel_gal": st.fuel_gal,
            "ap_master": st.ap_master, "sim_rate": st.sim_rate,
        });
        self.write(rec, Value::Null);
    }

    pub fn phase(&mut self, t: f64, old: Phase, new: Phase, reason: &str) {
        let rec = json!({"k": "phase", "t": t, "from": old.as_str(), "to": new.as_str(), "reason": reason});
        self.write(rec, Value::Null);
    }

    pub fn status(&mut self, t: f64, phase: Phase, status: &Map<String, Value>) {
        let key = phase.as_str();
        if t - self.last_status.get(key).copied().unwrap_or(-1e18) < self.status_period {
            return;
        }
        self.last_status.insert(key.to_string(), t);
        self.write(json!({"k": "status", "t": t, "phase": key, "status": status}), Value::Null);
    }

    /// What was commanded and what the aircraft did, 4x per second. File only.
    pub fn command(&mut self, t: f64, phase: Phase, st: &State, cmd: &Controls, ctl: &Map<String, Value>) {
        if (0.0..0.25).contains(&(t - self.last_cmd_t)) {
            return;
        }
        self.last_cmd_t = t;
        let mut rec = json!({
            "k": "cmd", "t": t, "phase": phase.as_str(),
            "lat": st.lat, "lon": st.lon, "heading_true": st.heading_true, "gs_kt": st.gs_kt,
            "ias_kt": st.ias_kt, "pitch_deg": st.pitch_deg, "bank_deg": st.bank_deg,
            "vs_fpm": st.vs_fpm, "on_ground": st.on_ground,
        });
        for (name, v) in [
            ("c_steering", cmd.steering),
            ("c_rudder", cmd.rudder),
            ("c_elevator", cmd.elevator),
            ("c_aileron", cmd.aileron),
            ("c_throttle", cmd.throttle),
            ("c_brake_left", cmd.brake_left),
            ("c_brake_right", cmd.brake_right),
        ] {
            if let Some(x) = v {
                rec[name] = json!(round_to(x, 3));
            }
        }
        for name in ["xtk_m", "heading_err_deg", "target_kt", "remaining_m"] {
            if let Some(x) = ctl.get(name) {
                rec[name] = x.clone();
            }
        }
        clean(&mut rec);
        self.file_line(&rec);
    }

    pub fn touchdown(&mut self, t: f64, stats: Value) {
        self.write(json!({"k": "touchdown", "t": t}), stats);
    }

    pub fn event(&mut self, t: f64, name: &str, kw: Value) {
        self.write(json!({"k": "event", "t": t, "name": name}), kw);
    }

    pub fn error(&mut self, t: f64, msg: &str, trace: &str) {
        self.write(json!({"k": "error", "t": t, "msg": msg, "tb": trace}), Value::Null);
    }

    pub fn end(&mut self, t: f64, result: &str, kw: Value) {
        self.write(json!({"k": "end", "t": t, "result": result}), kw);
    }

    pub fn close(&mut self) {
        self.file = None;
    }
}

/// All records of a log; a truncated last line (after a crash) is skipped.
pub fn read(path: impl AsRef<Path>) -> io::Result<Vec<Value>> {
    Ok(fs::read_to_string(path)?.lines().filter_map(|l| serde_json::from_str(l.trim()).ok()).collect())
}

pub fn grade_touchdown(sink_fpm: f64, cross_m: Option<f64>, bounced: bool) -> &'static str {
    let s = sink_fpm.abs();
    let g = if s < 150.0 {
        "A"
    } else if s < 250.0 {
        "B"
    } else if s < 400.0 {
        "C"
    } else if s < 600.0 {
        "D"
    } else {
        "F"
    };
    let good = g == "A" || g == "B";
    if good && (cross_m.is_some_and(|c| c.abs() > 12.0) || bounced) {
        "C"
    } else {
        g
    }
}

/// Python's `str(value)`.
fn py_str(v: &Value) -> String {
    match v {
        Value::String(s) => s.clone(),
        _ => py_repr(v),
    }
}

fn py_repr(v: &Value) -> String {
    match v {
        Value::Null => "None".into(),
        Value::Bool(b) => if *b { "True" } else { "False" }.into(),
        Value::Number(n) if n.is_f64() => format!("{:?}", n.as_f64().unwrap_or(0.0)),
        Value::Number(n) => n.to_string(),
        Value::String(s) => format!("'{s}'"),
        Value::Array(a) => format!("[{}]", a.iter().map(py_repr).collect::<Vec<_>>().join(", ")),
        Value::Object(m) => {
            format!("{{{}}}", m.iter().map(|(k, v)| format!("'{k}': {}", py_repr(v))).collect::<Vec<_>>().join(", "))
        }
    }
}

fn truthy(v: Option<&Value>) -> bool {
    match v {
        None | Some(Value::Null) => false,
        Some(Value::Bool(b)) => *b,
        Some(Value::Number(n)) => n.as_f64() != Some(0.0),
        Some(Value::String(s)) => !s.is_empty(),
        Some(Value::Array(a)) => !a.is_empty(),
        Some(Value::Object(m)) => !m.is_empty(),
    }
}

fn num(v: &Value, key: &str) -> f64 {
    v[key].as_f64().unwrap_or(0.0)
}

fn text(v: &Value, key: &str) -> String {
    v.get(key).map_or_else(|| "?".into(), py_str)
}

fn of_kind<'a>(recs: &'a [Value], kind: &str) -> Vec<&'a Value> {
    recs.iter().filter(|r| r["k"] == kind).collect()
}

fn file_name(p: &Path) -> String {
    p.file_name().map_or_else(String::new, |n| n.to_string_lossy().into_owned())
}

/// First sample time and last time of the flight.
fn span(samples: &[&Value], end: Option<&Value>) -> (f64, f64) {
    let t0 = samples.first().map_or(0.0, |s| num(s, "t"));
    let t1 = samples.last().map_or(0.0, |s| num(s, "t"));
    (t0, t1.max(end.map_or(0.0, |e| num(e, "t"))))
}

/// Human-readable report: duration, phase timeline, touchdown and grade, anomalies.
pub fn summarize(path: impl AsRef<Path>) -> io::Result<String> {
    let path = path.as_ref();
    let recs = read(path)?;
    if recs.is_empty() {
        return Ok(format!("{}: empty log", path.display()));
    }
    let samples = of_kind(&recs, "sample");
    let phases = of_kind(&recs, "phase");
    let tds = of_kind(&recs, "touchdown");
    let end = recs.iter().rev().find(|r| r["k"] == "end");
    let mut lines = vec![format!("Flight log {}", file_name(path))];
    if let Some(m) = recs.iter().find(|r| r["k"] == "meta") {
        let get = |k: &str| py_str(&m[k]);
        lines.push(format!("  aircraft: {}   route: {} -> {}", get("aircraft"), get("origin"), get("destination")));
    }
    let (t0, t1) = span(&samples, end);
    lines.push(format!(
        "  sim time: {:.1} min   samples: {}   result: {}",
        (t1 - t0) / 60.0,
        samples.len(),
        end.map_or_else(|| "NO END RECORD (crash/kill?)".into(), |e| py_str(&e["result"]))
    ));
    if !phases.is_empty() {
        lines.push("  phases:".into());
        for (i, p) in phases.iter().enumerate() {
            let next = phases.get(i + 1).map_or(t1, |n| num(n, "t"));
            let why = if truthy(p.get("reason")) { format!("  ({})", py_str(&p["reason"])) } else { String::new() };
            lines.push(format!(
                "    {:<12} t={:7.0}s  dur={:6.0}s{why}",
                py_str(&p["to"]),
                num(p, "t") - t0,
                next - num(p, "t")
            ));
        }
    }
    if !samples.is_empty() {
        let max = |k: &str| samples.iter().map(|s| num(s, k)).fold(f64::MIN, f64::max);
        let fuel = samples.iter().map(|s| num(s, "fuel_gal")).fold(f64::MAX, f64::min);
        lines.push(format!(
            "  max alt {:.0} ft, max ias {:.0} kt, min fuel {fuel:.1} gal",
            max("alt_msl_ft"),
            max("ias_kt")
        ));
    }
    let mut anomalies = Vec::new();
    for td in &tds {
        let Some(sink) = td.get("sink_fpm").or_else(|| td.get("vs_fpm")).and_then(Value::as_f64) else {
            continue;
        };
        let cross = td["cross_m"].as_f64();
        let g = grade_touchdown(sink, cross, truthy(td.get("bounced")));
        lines.push(format!(
            "  touchdown: sink {:.0} fpm  ias {} kt  cross {} m  -> grade {g}",
            sink.abs(),
            td["ias_kt"].as_f64().map_or_else(|| "nan".into(), |v| format!("{v:.0}")),
            cross.map_or_else(|| "?".into(), |c| format!("{c:.1}"))
        ));
        if g == "D" || g == "F" {
            anomalies.push(format!("hard landing ({:.0} fpm)", sink.abs()));
        }
    }
    if tds.is_empty() {
        lines.push("  touchdown: none recorded".into());
    }
    const NOTABLE: [&str; 8] =
        ["go_around", "safety", "takeover", "engine_failure", "crash", "rate", "timeout", "retry"];
    for e in of_kind(&recs, "event") {
        let name = py_str(&e["name"]);
        if NOTABLE.contains(&name.as_str()) {
            let fields: Vec<String> = e.as_object().map_or_else(Vec::new, |m| {
                m.iter()
                    .filter(|(k, _)| !matches!(k.as_str(), "k" | "t" | "name"))
                    .map(|(k, v)| format!("{k}={}", py_str(v)))
                    .collect()
            });
            anomalies.push(format!("{name} @ {:.0}s {}", num(e, "t") - t0, fields.join(" ")));
        }
    }
    for e in of_kind(&recs, "error") {
        anomalies.push(format!("error @ {:.0}s: {}", num(e, "t") - t0, py_str(&e["msg"])));
    }
    lines.push(format!("  anomalies: {}", if anomalies.is_empty() { "none" } else { "" }));
    lines.extend(anomalies.iter().take(40).map(|a| format!("    - {a}")));
    if anomalies.len() > 40 {
        lines.push(format!("    ... {} more", anomalies.len() - 40));
    }
    Ok(lines.join("\n"))
}

fn dur(sec: f64) -> String {
    let s = (sec as i64).max(0);
    if s >= 3600 {
        format!("{}h {:02}m", s / 3600, s % 3600 / 60)
    } else {
        format!("{}m {:02}s", s / 60, s % 60)
    }
}

/// Header data of a flight note, used for the index line.
#[derive(Debug, Clone, PartialEq)]
pub struct NoteInfo {
    pub verdict: String,
    pub grade: &'static str,
    pub ok: bool,
    pub origin: String,
    pub destination: String,
    pub aircraft: String,
    pub when: LocalTime,
    pub duration: String,
    pub ingame: String,
}

/// Markdown note from a run log. `extra`: career data (credits, hourly_rate, ingame_grade, career).
pub fn build_flight_note(path: impl AsRef<Path>, extra: &Map<String, Value>) -> io::Result<(String, NoteInfo)> {
    let recs = read(path)?;
    let none = json!({});
    let meta = recs.iter().find(|r| r["k"] == "meta").unwrap_or(&none);
    let samples = of_kind(&recs, "sample");
    let phases = of_kind(&recs, "phase");
    let events = of_kind(&recs, "event");
    let errors = of_kind(&recs, "error");
    let stat = of_kind(&recs, "status");
    let td = recs.iter().find(|r| r["k"] == "touchdown");
    let end = recs.iter().rev().find(|r| r["k"] == "end");
    let (t0, t1) = span(&samples, end);
    let ok = end.is_some_and(|e| e["result"] == "ok");
    let reason = match end {
        Some(e) => e.get("reason").map_or_else(String::new, py_str),
        None => "no end record (crash/kill?)".into(),
    };
    let named = |n: &str| events.iter().filter(|e| e["name"] == n).copied().collect::<Vec<_>>();
    let gas = named("go_around");
    let safety = named("safety");
    let crashed = !named("crash").is_empty() || reason.contains("crash");
    let sink = td.and_then(|t| t["sink_fpm"].as_f64());
    let bounced = td.is_some_and(|t| truthy(t.get("bounced")));
    let grade = match (td, sink) {
        (Some(t), Some(s)) => grade_touchdown(s, t["cross_m"].as_f64(), bounced),
        _ => "-",
    };
    let verdict = if crashed {
        "Crashed".to_string()
    } else if !ok {
        format!("Aborted: {}", if reason.is_empty() { "unknown" } else { &reason })
    } else if !gas.is_empty() {
        format!("Go-around x{}", gas.len())
    } else if grade == "D" || grade == "F" {
        "Rough landing".into()
    } else if !safety.is_empty() || !errors.is_empty() {
        "Flight OK with warnings".into()
    } else {
        "Smooth flight".into()
    };
    let ingame = if truthy(extra.get("ingame_grade")) {
        py_str(&extra["ingame_grade"]).to_uppercase()
    } else {
        "unknown".into()
    };
    let when = local_time(meta["wall"].as_f64().unwrap_or_else(unix_now));
    let date = format!("{:04}-{:02}-{:02} {:02}:{:02}", when.year, when.month, when.day, when.hour, when.minute);
    let mut lines = vec![
        format!("# Flight note: {} -> {}", text(meta, "origin"), text(meta, "destination")),
        String::new(),
        format!("- Date: {date}"),
        format!("- Aircraft: {}", text(meta, "aircraft")),
        format!("- Duration (sim): {}", dur(t1 - t0)),
        format!("- Result: {} ({})", if ok { "OK" } else { "FAILED" }, if reason.is_empty() { "ok" } else { &reason }),
        format!("- **Verdict: {verdict}**"),
        format!("- In-game grade: {ingame}   |   our landing grade: {grade}"),
    ];
    if extra.contains_key("credits") || extra.contains_key("hourly_rate") {
        let get = |k: &str| extra.get(k).map_or_else(|| "unknown".into(), py_str);
        lines.push(format!("- Credits earned: {}   per hour: {}", get("credits"), get("hourly_rate")));
    } else if truthy(extra.get("career")) {
        lines.push("- Credits earned: unknown".into());
    }
    lines.extend(["", "## Phases", "", "| Phase | Start | Duration |", "|---|---|---|"].map(String::from));
    for (i, p) in phases.iter().enumerate() {
        let next = phases.get(i + 1).map_or(t1, |n| num(n, "t"));
        lines.push(format!("| {} | {} | {} |", py_str(&p["to"]), dur(num(p, "t") - t0), dur(next - num(p, "t"))));
    }
    lines.extend(["", "## Details", ""].map(String::from));
    let air =
        samples.iter().find(|s| (s["phase"] == "takeoff" || s["phase"] == "climb") && !truthy(s.get("on_ground")));
    let takeoff_cross =
        stat.iter().filter(|r| r["phase"] == "takeoff").map(|r| num(&r["status"], "cross_m").abs()).reduce(f64::max);
    lines.push(match air {
        Some(a) => format!(
            "- Takeoff: liftoff at {:.0} kt{}",
            num(a, "ias_kt"),
            takeoff_cross.map_or_else(String::new, |c| format!(", max centreline error {c:.1} m"))
        ),
        None => "- Takeoff: not reached".into(),
    });
    let cruise: Vec<&&Value> = samples.iter().filter(|s| s["phase"] == "cruise").collect();
    let mut spread = 0.0;
    if cruise.is_empty() {
        lines.push("- Cruise: none (short flight)".into());
    } else {
        let low = cruise.iter().map(|s| num(s, "alt_msl_ft")).fold(f64::MAX, f64::min);
        let high = cruise.iter().map(|s| num(s, "alt_msl_ft")).fold(f64::MIN, f64::max);
        spread = high - low;
        let n = cruise.len() as f64;
        let ap = cruise.iter().filter(|s| truthy(s.get("ap_master"))).count() as f64 / n;
        let speed = cruise.iter().map(|s| num(s, "ias_kt")).sum::<f64>() / n;
        let mut rates: Vec<f64> = cruise.iter().map(|s| num(s, "sim_rate")).collect();
        rates.sort_by(f64::total_cmp);
        rates.dedup();
        let rates: Vec<String> = rates.iter().map(|r| format!("{r}x")).collect();
        lines.push(format!(
            "- Cruise: alt {low:.0}-{high:.0} ft (spread {spread:.0} ft), speed {speed:.0} kt avg, {} ({:.0}% AP), sim rate {}",
            if ap > 0.5 { "autopilot" } else { "hand-flown" },
            ap * 100.0,
            rates.join("/")
        ));
    }
    let gated = stat.iter().filter(|r| r["phase"] == "approach").map(|r| &r["status"]).find(|s| truthy(s.get("gate")));
    let gate = gated.map(|s| py_str(&s["gate"]));
    let gate_agl = gated.and_then(|s| s["agl_ft"].as_f64()).filter(|a| *a != 0.0);
    let stable = gate.as_deref().map(|g| g == "stable");
    lines.push(format!(
        "- Approach stabilised: {}{}",
        match (&gate, stable) {
            (Some(_), Some(true)) => "yes".to_string(),
            (Some(g), _) => format!("NO ({g})"),
            _ => "unknown".to_string(),
        },
        gate_agl.map_or_else(String::new, |a| format!(" (gate checked at ~{a:.0} ft AGL)"))
    ));
    if !gas.is_empty() {
        let list: Vec<String> =
            gas.iter().map(|e| format!("{} @ {:.0}s", text(e, "reason"), num(e, "t") - t0)).collect();
        lines.push(format!("- Go-arounds: {}", list.join("; ")));
    }
    let along = td.and_then(|t| t["along_m"].as_f64());
    let cross = td.and_then(|t| t["cross_m"].as_f64());
    match td {
        Some(t) => {
            let get = |k: &str| t.get(k).filter(|v| !v.is_null()).map_or_else(|| "?".into(), py_str);
            lines.push(format!(
                "- Landing: sink {:.0} fpm, centreline {} m, {} m past threshold, bounce {}, grade **{grade}**",
                sink.unwrap_or(0.0).abs(),
                get("cross_m"),
                get("along_m"),
                if bounced { "yes" } else { "no" }
            ));
        }
        None => lines.push("- Landing: no touchdown recorded".into()),
    }
    let reached = |p: &str| phases.iter().any(|r| r["to"] == p);
    lines.push(format!(
        "- Taxi out: {}; taxi in/shutdown: {}",
        if reached("takeoff") { "ok" } else { "not completed" },
        if reached("done") && ok { "ok" } else { "not completed" }
    ));
    let mut alerts: Vec<String> = safety.iter().map(|e| e.get("alert").map_or_else(String::new, py_str)).collect();
    alerts.sort();
    alerts.dedup();
    lines.push(format!(
        "- Safety watchdog interventions: {}{}",
        safety.len(),
        if safety.is_empty() {
            String::new()
        } else {
            format!(" ({})", alerts.join("; ").chars().take(200).collect::<String>())
        }
    ));
    const BAD: [&str; 7] = ["timeout", "taxi_stuck", "retry", "takeover", "engine_failure", "divert", "disconnect"];
    let mut anomalies: Vec<String> = events
        .iter()
        .filter(|e| e["name"].as_str().is_some_and(|n| BAD.contains(&n)))
        .map(|e| format!("{} @ {:.0}s", py_str(&e["name"]), num(e, "t") - t0))
        .collect();
    anomalies.extend(errors.iter().map(|e| format!("error: {}", py_str(&e["msg"]))));
    anomalies.truncate(10);
    lines.push(format!(
        "- Anomalies/errors: {}",
        if anomalies.is_empty() { "none".into() } else { anomalies.join("; ") }
    ));

    let mut tips: Vec<String> = Vec::new();
    let mut tip = |yes: bool, s: &str| {
        if yes {
            tips.push(s.to_string());
        }
    };
    tip(spread > 300.0, "Cruise altitude wandered >300 ft: tune VS/altitude capture gains.");
    tip(!gas.is_empty(), "Go-around flown: check approach speed/path gate tolerances for this aircraft.");
    tip(along.is_some_and(|a| a > 700.0), "Touchdown long: raise flare height or reduce approach speed margin.");
    tip(along.is_some_and(|a| a < 50.0), "Touchdown short: lower flare height / check glidepath aim point.");
    tip(
        sink.is_some_and(|s| s.abs() > 300.0),
        "Firm landing: lengthen the flare (raise flare_height_ft / flare pitch).",
    );
    tip(cross.is_some_and(|c| c.abs() > 8.0), "Off centreline at touchdown: tune decrab or localizer tracking.");
    tip(bounced, "Bounce: reduce touchdown speed or flare pitch rate.");
    tip(!safety.is_empty(), "Safety watchdog fired: review the alerts above before the next flight.");
    tip(!ok, &format!("Flight did not finish: read the log's error records first ({reason})."));
    if ingame != "S" && ingame != "UNKNOWN" {
        let mut cost: Vec<String> = Vec::new();
        if let Some(s) = sink.filter(|s| s.abs() > 200.0) {
            cost.push(format!("landing sink rate ({:.0} fpm)", s.abs()));
        }
        if let Some(c) = cross.filter(|c| c.abs() > 5.0) {
            cost.push(format!("centreline offset ({c:.1} m)"));
        }
        if stable == Some(false) || !gas.is_empty() {
            cost.push("approach stability / go-around".into());
        }
        if !safety.is_empty() {
            cost.push("hard manoeuvres (watchdog fired)".into());
        }
        if spread > 300.0 {
            cost.push("off-altitude / off-route cruise".into());
        }
        let cost = if cost.is_empty() { "none of our metrics stands out".into() } else { cost.join(", ") };
        tips.insert(0, format!(
            "In-game grade {ingame}, below S. Likely cost: {cost}. The exact in-game scoring formula is not public; these are guesses."
        ));
    }
    lines.extend(["", "## To improve", ""].map(String::from));
    if tips.is_empty() {
        lines.push("1. Nothing obvious; keep these settings.".into());
    } else {
        lines.extend(tips.iter().take(3).enumerate().map(|(i, t)| format!("{}. {t}", i + 1)));
    }
    let info = NoteInfo {
        verdict,
        grade,
        ok,
        origin: text(meta, "origin"),
        destination: text(meta, "destination"),
        aircraft: text(meta, "aircraft"),
        when,
        duration: dur(t1 - t0),
        ingame,
    };
    Ok((lines.join("\n") + "\n", info))
}

fn safe_name(s: &str) -> String {
    let parts: Vec<&str> = s.split(|c: char| !c.is_ascii_alphanumeric()).filter(|p| !p.is_empty()).collect();
    let name: String = parts.join("_").chars().take(30).collect();
    if name.is_empty() {
        "aircraft".into()
    } else {
        name
    }
}

/// Writes `notes/<date>_<origin>-<dest>_<aircraft>.md` and prepends a line to `INDEX.md`.
/// Never fails: a note must not break a flight.
pub fn write_flight_note(
    run_path: impl AsRef<Path>,
    notes_dir: Option<&Path>,
    extra: &Map<String, Value>,
    rewrite: Option<&Path>,
) -> Option<PathBuf> {
    let run_path = run_path.as_ref();
    let (body, i) = build_flight_note(run_path, extra).ok()?;
    let d = notes_dir.map(Path::to_path_buf).or_else(|| Some(run_path.parent()?.join("notes")))?;
    fs::create_dir_all(&d).ok()?;
    let w = i.when;
    let stem = format!(
        "{:04}-{:02}-{:02}_{:02}{:02}_{}-{}_{}",
        w.year,
        w.month,
        w.day,
        w.hour,
        w.minute,
        i.origin,
        i.destination,
        safe_name(&i.aircraft)
    );
    let mut p = d.join(format!("{stem}.md"));
    if let Some(old) = rewrite.filter(|r| r.exists()) {
        p = old.to_path_buf();
    }
    let mut n = 1;
    while rewrite.is_none() && p.exists() {
        p = d.join(format!("{stem}_{n}.md"));
        n += 1;
    }
    fs::write(&p, body).ok()?;
    let name = file_name(&p);
    let line = format!(
        "- {:04}-{:02}-{:02} {:02}:{:02} | {}->{} | {} | {} | {} | landing {} | in-game {} | [{name}]({name})",
        w.year,
        w.month,
        w.day,
        w.hour,
        w.minute,
        i.origin,
        i.destination,
        i.aircraft,
        i.duration,
        i.verdict,
        i.grade,
        i.ingame
    );
    let index = d.join("INDEX.md");
    let old = if index.exists() { fs::read_to_string(&index).ok()? } else { String::new() };
    let tag = format!("[{name}]");
    let mut rows = vec![line];
    rows.extend(old.lines().filter(|l| l.starts_with("- ") && !l.contains(&tag)).map(String::from));
    let trend: Vec<&str> = rows
        .iter()
        .take(10)
        .map(|r| r.split_once("in-game ").and_then(|(_, rest)| rest.split_whitespace().next()).unwrap_or("?"))
        .collect();
    let all = format!(
        "# Flight notes (newest first)\n\nIn-game grade trend (last 10, newest first): {}\n\n{}\n",
        trend.join(" "),
        rows.join("\n")
    );
    fs::write(&index, all).ok()?;
    Some(p)
}

pub fn recent_notes(notes_dir: impl AsRef<Path>, n: usize) -> Vec<String> {
    fs::read_to_string(notes_dir.as_ref().join("INDEX.md"))
        .map(|s| s.lines().filter_map(|l| l.strip_prefix("- ")).take(n).map(String::from).collect())
        .unwrap_or_default()
}
