//! Forced / emergency landing: the nearest airport the aircraft can land on. Ported from
//! `mfs_pilot/divert.py`.
//!
//! UNVERIFIED live: the facility list packet, the separate runway-surface request and everything
//! that reads them. Without them the cached profiles (and the plan's runways) are still used.

use std::collections::{HashMap, HashSet};
use std::fs;
use std::path::PathBuf;
use std::sync::Arc;

use crate::geo;
use crate::nav::facility::{self, FacilityRead};
use crate::nav::taxi_graph::{RunwayEnd, TaxiGraph};
use crate::types::{Aircraft, Runway};

const NM: f64 = 1852.0;
const FT_PER_M: f64 = 3.28084;
/// SIMCONNECT surface numbers: concrete, asphalt, bituminous, brick, macadam, tarmac.
const PAVED: [i64; 6] = [0, 4, 17, 18, 19, 23];
const WATER: i64 = 2;
/// A paved runway may be this much further away.
const UNPAVED_PENALTY_NM: f64 = 10.0;
pub const MSG_AIRPORT_LIST: u32 = 18;
/// RECV(12) + request, array size, entry number, out of.
const LIST_HEADER: usize = 28;

#[derive(Debug, Clone)]
pub struct Candidate {
    pub icao: String,
    pub runway: Runway,
    pub dist_nm: f64,
    pub length_m: f64,
    /// `None` = surface unknown.
    pub paved: Option<bool>,
    pub headwind_kt: f64,
    pub too_short: bool,
    /// For taxi-in, if we have one.
    pub graph: Option<Arc<TaxiGraph>>,
}

impl Candidate {
    pub fn score(&self) -> f64 {
        self.dist_nm + if self.paved == Some(false) { UNPAVED_PENALTY_NM } else { 0.0 }
    }
}

/// Shortest runway the landing code should be sent to: grows with the square of the approach
/// speed (C172 about 600 m, a jet at 135 kt about 2200 m). A profile may set `min_runway_m`.
pub fn min_runway_m(ac: &Aircraft) -> f64 {
    ac.extra
        .get("min_runway_m")
        .and_then(|v| v.as_f64().or_else(|| v.as_str()?.parse().ok()))
        .unwrap_or_else(|| 600.0f64.max(0.12 * ac.v_ref.powi(2)))
}

/// Best runway end of one airport: long enough before short, paved before grass, then most
/// headwind, then longest, then nearest threshold. `wind` = (from_deg, kt).
pub fn pick_runway(
    icao: &str,
    ends: &[RunwayEnd],
    need_m: f64,
    wind: Option<(f64, f64)>,
    lat: f64,
    lon: f64,
    elev_ft: f64,
) -> Option<Candidate> {
    let mut best: Option<Candidate> = None;
    let mut best_key = None;
    for r in ends {
        let length = r.length_m;
        if length <= 0.0 || r.surface == Some(WATER) {
            continue;
        }
        let paved = r.surface.map(|s| PAVED.contains(&s));
        let mut head = 0.0;
        if let Some((from, kt)) = wind {
            if kt >= 3.0 {
                head = kt * (from - r.heading).to_radians().cos();
            }
        }
        let d = geo::distance_m(lat, lon, r.lat, r.lon);
        let key = (
            length >= need_m,
            paved != Some(false),
            head.round_ties_even(),
            if length < need_m { length } else { 0.0 },
            length.round_ties_even(),
            -d,
        );
        if best_key.map_or(true, |b| key > b) {
            best_key = Some(key);
            let mut runway = Runway::new(icao, r.ident.clone(), r.lat, r.lon, r.heading, length);
            runway.width_m = if r.width_m == 0.0 { 30.0 } else { r.width_m };
            runway.elevation_ft = r.alt_m.map_or(elev_ft, |a| a * FT_PER_M);
            best = Some(Candidate {
                icao: icao.to_string(),
                runway,
                dist_nm: d / NM,
                length_m: length,
                paved,
                headwind_kt: head,
                too_short: length < need_m,
                graph: None,
            });
        }
    }
    best
}

/// Long enough ones by distance (unpaved counts as further). Only when there is none: the longest
/// first, flagged `too_short`.
pub fn rank(mut cands: Vec<Candidate>) -> Vec<Candidate> {
    if cands.iter().any(|c| !c.too_short) {
        cands.retain(|c| !c.too_short);
        cands.sort_by(|a, b| a.score().total_cmp(&b.score()));
    } else {
        cands.sort_by(|a, b| b.length_m.total_cmp(&a.length_m).then(a.dist_nm.total_cmp(&b.dist_nm)));
    }
    cands
}

/// (icao, lat, lon, alt_m)
pub type AirportEntry = (String, f64, f64, f64);

/// SIMCONNECT_RECV_AIRPORT_LIST -> (entry number, out of, entries). The struct is packed; the
/// entry size comes from the packet, the position is its last 24 bytes.
pub fn parse_airport_list(raw: &[u8]) -> (u32, u32, Vec<AirportEntry>) {
    if raw.len() < LIST_HEADER {
        return (0, 1, Vec::new());
    }
    let u = |at: usize| u32::from_le_bytes(raw[at..at + 4].try_into().unwrap());
    let size = u(0) as usize;
    let (count, number, out_of) = (u(16) as usize, u(20), u(24));
    let end = if size == 0 { raw.len() } else { size.min(raw.len()) };
    let step = if count == 0 { 0 } else { end.saturating_sub(LIST_HEADER) / count };
    let mut out = Vec::new();
    if step >= 25 {
        for entry in raw[LIST_HEADER..].chunks_exact(step).take(count) {
            let name = entry.split(|&b| b == 0).next().unwrap_or(&[]);
            let icao: String = name.iter().filter(|b| b.is_ascii()).map(|&b| b as char).collect();
            let icao = icao.trim();
            let f = |at: usize| f64::from_le_bytes(entry[at..at + 8].try_into().unwrap());
            let (lat, lon, alt) = (f(step - 24), f(step - 16), f(step - 8));
            if !icao.is_empty() && facility::sane_pos(lat, lon) {
                out.push((icao.to_string(), lat, lon, alt));
            }
        }
    }
    (number, out_of, out)
}

/// All airports the sim currently knows around the aircraft. LIVE ONLY, unverified.
#[cfg(windows)]
pub fn read_airport_list(dll: &std::path::Path, timeout_s: f64) -> Result<Vec<AirportEntry>, facility::FacilityError> {
    const LIST_REQ: u32 = 0x4D46_5310;
    let mut found = Vec::new();
    let mut seen = HashSet::new();
    facility::session(
        dll,
        "mfs-pilot divert",
        timeout_s,
        |s| s.request_airport_list(LIST_REQ),
        |id, raw| {
            if id != MSG_AIRPORT_LIST {
                return false;
            }
            let (number, out_of, entries) = parse_airport_list(raw);
            found.extend(entries);
            seen.insert(number);
            seen.len() >= out_of as usize
        },
    )?;
    Ok(found)
}

type ListSource = Box<dyn Fn() -> Result<Vec<AirportEntry>, facility::FacilityError> + Send>;

/// Where candidates come from: the cache in `root`, the facility list and a reader for airports
/// that are not cached yet.
pub struct AirportSource {
    pub root: PathBuf,
    pub reader: Option<Box<dyn FacilityRead + Send>>,
    pub list: Option<ListSource>,
}

impl AirportSource {
    /// Cached profiles only.
    pub fn new(root: impl Into<PathBuf>) -> Self {
        AirportSource { root: root.into(), reader: None, list: None }
    }

    /// Also the facility list and reader of the real simulator, if the SDK DLL is there.
    #[cfg(windows)]
    pub fn live(root: impl Into<PathBuf>) -> Self {
        let mut source = AirportSource::new(root);
        if let Some(dll) = facility::find_sdk_dll() {
            source.reader = Some(Box::new(facility::FacilityReader { dll: dll.clone() }));
            source.list = Some(Box::new(move || read_airport_list(&dll, 10.0)));
        }
        source
    }

    fn cached(&self) -> HashMap<String, Arc<TaxiGraph>> {
        let mut out = HashMap::new();
        for entry in fs::read_dir(&self.root).into_iter().flatten().flatten() {
            let name = entry.file_name().to_string_lossy().into_owned();
            if !name.to_lowercase().ends_with(".json") {
                continue;
            }
            let icao = &name[..name.len() - 5];
            if let Some(g) = facility::load_cached(icao, &self.root) {
                if !g.runways.is_empty() {
                    out.insert(icao.to_uppercase(), Arc::new(g));
                }
            }
        }
        out
    }

    /// Reads an airport that is not cached, adds the surfaces and caches it.
    fn read(&self, reader: &dyn FacilityRead, icao: &str) -> Result<TaxiGraph, facility::FacilityError> {
        if let Some(g) = facility::load_cached(icao, &self.root) {
            return Ok(g);
        }
        let mut g = facility::build_graph(&reader.read_airport(icao, 8.0)?)?;
        g.icao = icao.to_uppercase();
        match reader.read_surfaces(&g.icao) {
            Ok(surf) => {
                for (i, r) in g.runways.iter_mut().enumerate() {
                    // two ends per facility runway, in order
                    if let Some(Some(s)) = surf.get(i / 2) {
                        r.surface = Some(*s as i64);
                    }
                }
            }
            Err(e) => eprintln!("runway surface of {icao}: {e}"),
        }
        facility::save_cached(&g, &self.root).map_err(|e| facility::FacilityError(e.to_string()))?;
        Ok(g)
    }

    /// Ranked landing candidates around (lat, lon). Python's defaults: `ground_ft` 0, `want` 4,
    /// `max_reads` 10.
    #[allow(clippy::too_many_arguments)]
    pub fn candidates(
        &self,
        ac: &Aircraft,
        lat: f64,
        lon: f64,
        wind: Option<(f64, f64)>,
        ground_ft: f64,
        extra_runways: &[Runway],
        want: usize,
        max_reads: usize,
    ) -> Vec<Candidate> {
        let cached = self.cached();
        let mut pos: HashMap<String, (f64, f64)> = cached.iter().map(|(i, g)| (i.clone(), g.reference)).collect();
        if let Some(list) = &self.list {
            match list() {
                Ok(entries) => {
                    for (icao, la, lo, _) in entries {
                        pos.insert(icao.to_uppercase(), (la, lo));
                    }
                }
                Err(e) => eprintln!("facility list: {e}"),
            }
        }
        let need = min_runway_m(ac);
        let mut order: Vec<(f64, &String)> = pos.iter().map(|(i, p)| (geo::distance_m(lat, lon, p.0, p.1), i)).collect();
        order.sort_by(|a, b| a.0.total_cmp(&b.0).then_with(|| a.1.cmp(b.1)));
        let mut out: Vec<Candidate> = Vec::new();
        let mut reads = 0;
        for (d, icao) in order {
            let good: Vec<f64> = out.iter().filter(|c| !c.too_short).map(Candidate::score).collect();
            if good.len() >= want && d / NM > good.iter().copied().fold(f64::INFINITY, f64::min) {
                break;
            }
            let graph = match cached.get(icao) {
                Some(g) => g.clone(),
                None => {
                    let Some(reader) = &self.reader else { continue };
                    if reads >= max_reads {
                        continue;
                    }
                    reads += 1;
                    match self.read(reader.as_ref(), icao) {
                        Ok(g) => Arc::new(g),
                        Err(e) => {
                            eprintln!("facility read {icao}: {e}");
                            continue;
                        }
                    }
                }
            };
            if let Some(mut c) = pick_runway(icao, &graph.runways, need, wind, lat, lon, ground_ft) {
                c.graph = Some(graph);
                out.push(c);
            }
        }
        let mut have: HashSet<String> = out.iter().map(|c| c.icao.clone()).collect();
        for rw in extra_runways {
            // the flight plan's own runways are always known
            let icao = rw.icao.to_uppercase();
            if !icao.is_empty() && have.insert(icao.clone()) {
                let d = geo::distance_m(lat, lon, rw.threshold_lat, rw.threshold_lon) / NM;
                out.push(Candidate {
                    icao,
                    runway: rw.clone(),
                    dist_nm: d,
                    length_m: rw.length_m,
                    paved: None,
                    headwind_kt: 0.0,
                    too_short: rw.length_m < need,
                    graph: None,
                });
            }
        }
        rank(out)
    }
}
