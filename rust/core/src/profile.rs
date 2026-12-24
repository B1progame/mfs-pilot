//! Aircraft profile loading, matching, validation and saving (port of `mfs_pilot/profile.py`).
//!
//! A profile is a JSON file whose keys are the fields of [`Aircraft`]. Keys starting with `_`
//! (e.g. `"_comment"`) are ignored.
//!
//! `start_sequence` / `shutdown_sequence` entries (executed in order by the engine-start phase):
//! - `{"event": "MIXTURE_RICH", "value": null, "wait": 0.5}` key event
//! - `{"var": "GENERAL ENG THROTTLE LEVER POSITION:1", "unit": "percent", "value": 10, "wait": 0.2}`
//! - `{"input_event": "name", "value": 1, "wait": 0.5}` MSFS 2024 input event (best effort)
//!
//! Optional on any entry: `"skip_if": {"var": .., "unit": "bool", "gte": 0.5}` (also `lte`/`eq`)
//! and `"note"` (free text).

use std::fmt;
use std::fs;
use std::path::{Path, PathBuf};

use serde_json::{json, Map, Value};

use crate::types::Aircraft;

#[derive(Debug)]
pub enum ProfileError {
    /// Bad JSON, unknown keys, wrong types or inconsistent values.
    Invalid(String),
    /// The file could not be read or written.
    Io(std::io::Error),
}

impl fmt::Display for ProfileError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            ProfileError::Invalid(m) => f.write_str(m),
            ProfileError::Io(e) => e.fmt(f),
        }
    }
}

impl std::error::Error for ProfileError {}

impl From<std::io::Error> for ProfileError {
    fn from(e: std::io::Error) -> Self {
        ProfileError::Io(e)
    }
}

fn invalid(m: impl Into<String>) -> ProfileError {
    ProfileError::Invalid(m.into())
}

/// Fails if the profile is inconsistent.
pub fn validate(ac: &Aircraft) -> Result<(), ProfileError> {
    let mut errs: Vec<String> = Vec::new();
    if ac.name.is_empty() {
        errs.push("name is empty".into());
    }
    if ac.engines < 1 {
        errs.push("engines must be >= 1".into());
    }
    for (n, v) in [
        ("vr", ac.vr),
        ("v_climb", ac.v_climb),
        ("v_cruise", ac.v_cruise),
        ("v_app", ac.v_app),
        ("v_ref", ac.v_ref),
        ("v_flap_extend", ac.v_flap_extend),
        ("v_taxi_kt", ac.v_taxi_kt),
        ("v_stall_clean", ac.v_stall_clean),
        ("max_bank_deg", ac.max_bank_deg),
        ("glide_deg", ac.glide_deg),
    ] {
        if v <= 0.0 {
            errs.push(format!("{n} must be > 0 (got {v:?})"));
        }
    }
    for (n, v) in [
        ("flaps_takeoff", ac.flaps_takeoff),
        ("flaps_approach", ac.flaps_approach),
        ("flaps_landing", ac.flaps_landing),
        ("climb_throttle", ac.climb_throttle),
        ("cruise_throttle", ac.cruise_throttle),
        ("mixture_cruise", ac.mixture_cruise),
    ] {
        if !(0.0..=1.0).contains(&v) {
            errs.push(format!("{n} must be within 0..1 (got {v:?})"));
        }
    }
    for (n, v) in [
        ("elevator_sign", ac.elevator_sign),
        ("aileron_sign", ac.aileron_sign),
        ("rudder_sign", ac.rudder_sign),
        ("steering_sign", ac.steering_sign),
    ] {
        if v != -1 && v != 1 {
            errs.push(format!("{n} must be -1 or 1"));
        }
    }
    if !(ac.v_stall_clean < ac.v_ref && ac.v_ref <= ac.v_app) {
        errs.push("expected v_stall_clean < v_ref <= v_app".into());
    }
    if !(ac.vr < ac.v_climb) {
        errs.push("expected vr < v_climb".into());
    }
    for (seq_name, seq) in [
        ("start_sequence", &ac.start_sequence),
        ("shutdown_sequence", &ac.shutdown_sequence),
    ] {
        for (i, step) in seq.iter().enumerate() {
            let ok = step
                .as_object()
                .is_some_and(|o| ["event", "var", "input_event"].iter().any(|k| o.contains_key(*k)));
            if !ok {
                errs.push(format!("{seq_name}[{i}] needs one of event/var/input_event"));
            }
        }
    }
    if errs.is_empty() {
        Ok(())
    } else {
        Err(invalid(format!("invalid profile {:?}: {}", ac.name, errs.join("; "))))
    }
}

/// Builds and validates a profile from a parsed JSON object.
pub fn from_dict(data: &Map<String, Value>) -> Result<Aircraft, ProfileError> {
    let clean: Map<String, Value> = data
        .iter()
        .filter(|(k, _)| !k.starts_with('_'))
        .map(|(k, v)| (k.clone(), v.clone()))
        .collect();
    let fields = to_dict(&Aircraft::default());
    let mut unknown: Vec<&str> =
        clean.keys().filter(|k| !fields.contains_key(*k)).map(String::as_str).collect();
    if !unknown.is_empty() {
        unknown.sort_unstable();
        return Err(invalid(format!("unknown profile keys: {unknown:?}")));
    }
    if !clean.contains_key("name") || !clean.contains_key("title_match") {
        return Err(invalid("profile needs 'name' and 'title_match'"));
    }
    // Deserialize key by key so that the error names the offending field.
    for (k, v) in &clean {
        let one: Map<String, Value> = [(k.clone(), v.clone())].into_iter().collect();
        if let Err(e) = serde_json::from_value::<Aircraft>(Value::Object(one)) {
            return Err(invalid(format!("invalid profile: {k}: {e}")));
        }
    }
    let ac: Aircraft = serde_json::from_value(Value::Object(clean))
        .map_err(|e| invalid(format!("invalid profile: {e}")))?;
    validate(&ac)?;
    Ok(ac)
}

pub fn to_dict(ac: &Aircraft) -> Map<String, Value> {
    match serde_json::to_value(ac) {
        Ok(Value::Object(m)) => m,
        _ => unreachable!("Aircraft always serializes to an object"),
    }
}

pub fn load(path: impl AsRef<Path>) -> Result<Aircraft, ProfileError> {
    let p = path.as_ref();
    let text = fs::read_to_string(p)?;
    let data: Value = serde_json::from_str(&text)
        .map_err(|e| invalid(format!("{}: bad JSON: {e}", p.display())))?;
    match data {
        Value::Object(m) => from_dict(&m),
        _ => Err(invalid(format!("{}: top level must be an object", p.display()))),
    }
}

pub fn save(ac: &Aircraft, path: impl AsRef<Path>) -> Result<PathBuf, ProfileError> {
    validate(ac)?;
    let p = path.as_ref();
    if let Some(dir) = p.parent().filter(|d| !d.as_os_str().is_empty()) {
        fs::create_dir_all(dir)?;
    }
    let text = serde_json::to_string_pretty(ac).map_err(|e| invalid(e.to_string()))?;
    fs::write(p, text + "\n")?;
    Ok(p.to_path_buf())
}

/// Conservative single-engine fallback (Aircraft defaults).
pub fn generic() -> Aircraft {
    Aircraft { name: "generic".into(), ..Aircraft::default() }
}

/// The `*.json` files directly in `directory`, sorted as Python sorts paths on Windows.
/// A missing directory gives an empty list.
fn profile_files(directory: &Path) -> Vec<PathBuf> {
    let mut files: Vec<PathBuf> = fs::read_dir(directory)
        .into_iter()
        .flatten()
        .flatten()
        .map(|e| e.path())
        .filter(|p| p.extension().is_some_and(|x| x.eq_ignore_ascii_case("json")))
        .collect();
    files.sort_by_key(|p| p.to_string_lossy().to_lowercase());
    files
}

pub fn load_all(directory: impl AsRef<Path>) -> Result<Vec<Aircraft>, ProfileError> {
    profile_files(directory.as_ref()).iter().map(load).collect()
}

/// Length in characters of the longest `title_match` substring found in `title`
/// (case-insensitive), else 0.
pub fn match_score(ac: &Aircraft, title: &str) -> usize {
    let t = title.to_lowercase();
    ac.title_match
        .iter()
        .map(|m| m.to_lowercase().trim().to_string())
        .filter(|m| !m.is_empty() && t.contains(m.as_str()))
        .map(|m| m.chars().count())
        .max()
        .unwrap_or(0)
}

/// Best hand-written match and the `generic.json` fallback, skipping broken files.
fn scan(directory: &Path, title: &str) -> (Option<Aircraft>, Option<Aircraft>) {
    let (mut best, mut best_score, mut fallback) = (None, 0, None);
    for f in profile_files(directory) {
        let Ok(ac) = load(&f) else { continue };
        if f.file_stem().is_some_and(|s| s == "generic") {
            fallback = Some(ac.clone());
        }
        let s = match_score(&ac, title);
        if s > best_score {
            (best, best_score) = (Some(ac), s);
        }
    }
    (best, fallback)
}

/// Picks the profile whose `title_match` substring appears in the aircraft title.
///
/// The longest matching substring wins. Falls back to `generic.json` in the directory if present,
/// else the built-in generic profile. Unlike Python there is no default directory.
pub fn load_for_title(title: &str, directory: impl AsRef<Path>) -> Aircraft {
    let (best, fallback) = scan(directory.as_ref(), title);
    best.or(fallback).unwrap_or_else(generic)
}

// ---------------------------------------------------------------------------------------------
// Auto-derived profiles (any aircraft)
// ---------------------------------------------------------------------------------------------

// SimVar ENGINE TYPE enum
pub const ENGINE_PISTON: i64 = 0;
pub const ENGINE_JET: i64 = 1;
pub const ENGINE_NONE: i64 = 2;
pub const ENGINE_HELO_TURBINE: i64 = 3;
pub const ENGINE_ROCKET: i64 = 4;
pub const ENGINE_TURBOPROP: i64 = 5;

fn engine_kind(engine_type: i64) -> &'static str {
    match engine_type {
        ENGINE_JET => "jet",
        ENGINE_TURBOPROP | ENGINE_HELO_TURBINE => "turboprop",
        _ => "piston",
    }
}

fn auto_start() -> Vec<Value> {
    vec![
        json!({"event": "TOGGLE_MASTER_BATTERY", "value": null, "wait": 0.5,
               "skip_if": {"var": "ELECTRICAL MASTER BATTERY", "unit": "bool", "gte": 0.5}}),
        json!({"event": "ENGINE_AUTO_START", "value": null, "wait": 12.0,
               "skip_if": {"var": "GENERAL ENG COMBUSTION:1", "unit": "bool", "gte": 0.5}}),
        json!({"event": "AVIONICS_MASTER_SET", "value": 1, "wait": 1.0}),
    ]
}

fn auto_shutdown() -> Vec<Value> {
    vec![
        json!({"event": "PARKING_BRAKE_SET", "value": 1, "wait": 0.3}),
        json!({"event": "ENGINE_AUTO_SHUTDOWN", "value": null, "wait": 5.0}),
    ]
}

/// File name stem for the cached profile of an aircraft title.
pub fn slugify(title: &str) -> String {
    let lower = if title.is_empty() { "unknown".to_string() } else { title.to_lowercase() };
    let joined = lower
        .split(|c: char| !(c.is_ascii_lowercase() || c.is_ascii_digit()))
        .filter(|s| !s.is_empty())
        .collect::<Vec<_>>()
        .join("_");
    let s: String = joined.chars().take(60).collect();
    if s.is_empty() {
        "unknown".into()
    } else {
        s
    }
}

/// Raw design data of an aircraft; 0 = unknown.
#[derive(Debug, Clone, PartialEq)]
pub struct DesignData {
    pub vs0: f64,
    pub vs1: f64,
    pub vc: f64,
    pub vto: f64,
    pub vminrot: f64,
    pub cruise_alt: f64,
    pub engines: i64,
    pub retractable: bool,
    pub flap_positions: i64,
    pub ap_available: bool,
    pub atc_model: String,
}

impl Default for DesignData {
    fn default() -> Self {
        DesignData {
            vs0: 0.0,
            vs1: 0.0,
            vc: 0.0,
            vto: 0.0,
            vminrot: 0.0,
            cruise_alt: 0.0,
            engines: 1,
            retractable: false,
            flap_positions: 0,
            ap_available: true,
            atc_model: String::new(),
        }
    }
}

/// Python's `round(x, 1)` (round-half-even on the exact binary value).
fn round1(x: f64) -> f64 {
    format!("{x:.1}").parse().unwrap_or(x)
}

/// Pure function: turns raw design data into a sane [`Aircraft`].
/// `kind` is "piston", "turboprop" or "jet"; anything else counts as "piston".
pub fn build_derived(title: &str, kind: &str, d: &DesignData) -> Result<Aircraft, ProfileError> {
    let kind = if matches!(kind, "turboprop" | "jet") { kind } else { "piston" };
    let piston = kind == "piston";
    let jet = kind == "jet";
    // default vs1, climb factor, approach margin, flare height, default cruise speed
    let (d_vs1, k_climb, k_app, k_flare, d_cruise) = match kind {
        "jet" => (115.0, 1.5, 10.0, 30.0, 280.0),
        "turboprop" => (75.0, 1.4, 10.0, 25.0, 220.0),
        _ => (50.0, 1.4, 8.0, 15.0, 110.0),
    };
    let vs1 = if d.vs1 > 20.0 { d.vs1 } else { d_vs1 };
    let vs0 = if 20.0 < d.vs0 && d.vs0 < vs1 { d.vs0 } else { 0.85 * vs1 };
    let mut vr = if vs1 < d.vto && d.vto < 2.0 * vs1 { d.vto } else { 1.2 * vs1 };
    if d.vminrot != 0.0 && d.vminrot < 2.0 * vs1 {
        vr = vr.max(d.vminrot);
    }
    let v_ref = 1.3 * vs0;
    let v_app = v_ref + k_app;
    let v_climb = f64::max(vr + 5.0, k_climb * vs1 * if piston { 1.0 } else { 1.1 });
    let v_cruise = if d.vc > v_app { d.vc } else { d_cruise };
    let fl = d.flap_positions;
    let name: String = format!("auto: {title}").chars().take(80).collect();
    let extra = json!({
        "derived": true, "verified": false, "kind": kind, "atc_model": d.atc_model,
        "design_cruise_alt_ft": d.cruise_alt, "flap_positions": fl,
        "inputs": {"vs0": d.vs0, "vs1": d.vs1, "vc": d.vc, "vto": d.vto, "vminrot": d.vminrot},
    });
    let mut ac = Aircraft {
        name,
        title_match: if title.is_empty() { Vec::new() } else { vec![title.to_string()] },
        engines: d.engines.max(1),
        vr: round1(vr),
        v_climb: round1(v_climb),
        v_cruise: round1(v_cruise),
        v_app: round1(v_app),
        v_ref: round1(v_ref),
        v_flap_extend: round1(f64::max(1.8 * vs0, v_app + 10.0)),
        v_taxi_kt: if piston { 8.0 } else { 10.0 },
        v_stall_clean: round1(vs1),
        flaps_takeoff: if piston || fl < 3 { 0.0 } else { 0.25 },
        flaps_approach: if fl >= 3 { 0.5 } else { 1.0 },
        flaps_landing: 1.0,
        retractable_gear: d.retractable,
        climb_throttle: if piston { 1.0 } else { 0.95 },
        cruise_throttle: if piston { 0.75 } else { 0.85 },
        mixture_cruise: 1.0,
        flare_height_ft: k_flare,
        flare_pitch_deg: if piston { 5.0 } else { 4.0 },
        approach_pitch_deg: if piston { -2.0 } else { -1.5 },
        max_bank_deg: if piston { 25.0 } else { 20.0 },
        glide_deg: 3.0,
        has_gps_ap: d.ap_available,
        has_autothrottle: jet,
        start_sequence: auto_start(),
        shutdown_sequence: auto_shutdown(),
        extra: extra.as_object().cloned().unwrap_or_default(),
        ..Aircraft::default()
    };
    // keep the validator's ordering invariants true even for odd sim data
    if !(ac.vr < ac.v_climb) {
        ac.v_climb = round1(ac.vr + 10.0);
    }
    if !(ac.v_stall_clean < ac.v_ref) {
        ac.v_ref = round1(ac.v_stall_clean * 1.15);
        ac.v_app = ac.v_app.max(ac.v_ref);
    }
    validate(&ac)?;
    Ok(ac)
}

/// What [`derive_profile`] needs from a simulator.
pub trait AircraftData {
    fn detect_aircraft_title(&mut self) -> String;
    /// `None` when the sim cannot answer.
    fn read_var(&mut self, name: &str, unit: &str) -> Option<f64>;
}

fn num<S: AircraftData + ?Sized>(sim: &mut S, name: &str, unit: &str) -> f64 {
    sim.read_var(name, unit).unwrap_or(0.0)
}

/// Profile for whatever aircraft is loaded in the sim.
///
/// Order: hand-written profile matching the title > cached `auto/<slug>.json` > freshly derived
/// from live SimVars (then cached). A hand-written profile wins as it is, unless it is marked
/// `extra.unverified`: then the speeds the sim can give replace the written ones.
pub fn derive_profile<S: AircraftData + ?Sized>(
    sim: &mut S,
    directory: impl AsRef<Path>,
    cache_result: bool,
    refresh: bool,
) -> Result<Aircraft, ProfileError> {
    let directory = directory.as_ref();
    let title = sim.detect_aircraft_title();
    if let (Some(best), _) = scan(directory, &title) {
        if best.extra.get("unverified").and_then(Value::as_bool) != Some(true) {
            return Ok(best);
        }
        let kind = best.extra.get("kind").and_then(Value::as_str).unwrap_or("piston").to_string();
        let (derived, data) = from_sim(sim, &title, &kind)?;
        return merge_unverified(&best, &derived, &data);
    }
    let cache = directory.join("auto").join(format!("{}.json", slugify(&title)));
    if cache.exists() && !refresh {
        if let Ok(ac) = load(&cache) {
            return Ok(ac);
        }
    }
    let (ac, data) = from_sim(sim, &title, "piston")?;
    if cache_result && !title.is_empty() && data.vs1 > 0.0 {
        // only cache when the sim actually answered
        save(&ac, &cache)?;
    }
    Ok(ac)
}

/// Sim-derived speeds over an unverified profile; the profile fills gaps and keeps the rest.
pub fn merge_unverified(
    written: &Aircraft,
    derived: &Aircraft,
    d: &DesignData,
) -> Result<Aircraft, ProfileError> {
    let mut ac = written.clone();
    let mut fields: Vec<&str> = Vec::new();
    if d.vs1 > 20.0 {
        (ac.v_stall_clean, ac.vr, ac.v_climb) =
            (derived.v_stall_clean, derived.vr, derived.v_climb);
        fields.extend(["v_stall_clean", "vr", "v_climb"]);
        if 20.0 < d.vs0 && d.vs0 < d.vs1 {
            (ac.v_ref, ac.v_app, ac.v_flap_extend) =
                (derived.v_ref, derived.v_app, derived.v_flap_extend);
            fields.extend(["v_ref", "v_app", "v_flap_extend"]);
        }
    }
    if d.vc > f64::max(ac.v_app, ac.v_climb) {
        ac.v_cruise = round1(d.vc);
        fields.push("v_cruise");
    }
    // written figures that do not fit the sim's stall speed give way too
    if !(ac.v_stall_clean < ac.v_ref) {
        ac.v_ref = derived.v_ref;
        fields.push("v_ref");
    }
    if !(ac.v_ref <= ac.v_app) {
        ac.v_app = derived.v_app;
        fields.push("v_app");
    }
    if ac.v_flap_extend <= ac.v_app {
        ac.v_flap_extend = derived.v_flap_extend;
        fields.push("v_flap_extend");
    }
    if !(ac.vr < ac.v_climb) {
        (ac.vr, ac.v_climb) = (derived.vr, derived.v_climb);
        fields.extend(["vr", "v_climb"]);
    }
    if ac.v_cruise <= f64::max(ac.v_app, ac.v_climb) {
        ac.v_cruise = round1(derived.v_cruise.max(ac.v_app + 20.0).max(ac.v_climb + 20.0));
        fields.push("v_cruise");
    }
    let vne = ac.extra.get("vne_kt").and_then(Value::as_f64).unwrap_or(0.0);
    if vne != 0.0 && vne <= f64::max(ac.v_cruise, ac.v_flap_extend) {
        ac.extra.remove("vne_kt");
    }
    fields.sort_unstable();
    fields.dedup();
    ac.extra.insert("speeds_from_sim".into(), json!(fields));
    validate(&ac)?;
    Ok(ac)
}

/// Derives an [`Aircraft`] from the live SimVars (unanswered ones count as unknown).
fn from_sim<S: AircraftData + ?Sized>(
    sim: &mut S,
    title: &str,
    default_kind: &str,
) -> Result<(Aircraft, DesignData), ProfileError> {
    let kind = match sim.read_var("ENGINE TYPE", "enum") {
        Some(t) => engine_kind(t as i64),
        None => default_kind,
    };
    let vs1 = num(sim, "DESIGN SPEED VS1", "knots");
    let engines = num(sim, "NUMBER OF ENGINES", "number") as i64;
    let data = DesignData {
        vs1,
        vs0: num(sim, "DESIGN SPEED VS0", "knots"),
        vc: num(sim, "DESIGN SPEED VC", "knots"),
        vto: num(sim, "DESIGN TAKEOFF SPEED", "knots"),
        vminrot: num(sim, "DESIGN SPEED MIN ROTATION", "knots"),
        cruise_alt: num(sim, "DESIGN CRUISE ALT", "feet"),
        engines: if engines == 0 { 1 } else { engines },
        retractable: num(sim, "IS GEAR RETRACTABLE", "bool") != 0.0,
        flap_positions: num(sim, "FLAPS NUM HANDLE POSITIONS", "number") as i64,
        ap_available: sim.read_var("AUTOPILOT AVAILABLE", "bool").is_none_or(|v| v != 0.0),
        atc_model: String::new(),
    };
    let ac = build_derived(title, kind, &data)?;
    Ok((ac, data))
}
