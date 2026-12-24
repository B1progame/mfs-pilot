//! Airport facility (taxi network) data of MSFS 2024, ported from `mfs_pilot/nav/facility.py`:
//! record decoding, graph building, the cache in `profiles/airports` and the live reader.
//!
//! [`FacilityReader`] is UNVERIFIED: it has never run against MSFS.

use std::collections::BTreeMap;
use std::io;
use std::path::{Path, PathBuf};

use serde::Serialize;

use super::taxi_graph::{Node, RunwayEnd, TaxiGraph};
use crate::geo::offset;

pub const FACILITY_PAYLOAD_OFFSET: usize = 40;
pub const MSG_FACILITY_DATA: u32 = 28;
pub const MSG_FACILITY_DATA_END: u32 = 29;

pub const T_AIRPORT: u32 = 0;
pub const T_RUNWAY: u32 = 1;
pub const T_TAXI_POINT: u32 = 14;
pub const T_TAXI_PARKING: u32 = 15;
pub const T_TAXI_PATH: u32 = 16;
pub const T_TAXI_NAME: u32 = 17;

// taxi path TYPE: 1 taxi, 2 runway, 3 parking, 4 path, 5 closed, 6 vehicle, 7 road, 8 painted
const PATH_RUNWAY: i32 = 2;
const PATH_PARKING: i32 = 3;
const PATH_PATH: i32 = 4;
const SKIP_PATH_TYPES: [i32; 5] = [0, 5, 6, 7, 8];

#[derive(Debug, Clone, PartialEq)]
pub struct FacilityError(pub String);

impl std::fmt::Display for FacilityError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str(&self.0)
    }
}
impl std::error::Error for FacilityError {}

#[derive(Debug, Clone, PartialEq, Default, Serialize)]
pub struct Airport {
    pub ident: String,
    pub region: String,
    pub lat: f64,
    pub lon: f64,
    pub alt_m: f64,
    pub n_taxi_points: i32,
    pub n_taxi_parkings: i32,
    pub n_taxi_paths: i32,
    pub n_taxi_names: i32,
    pub n_runways: i32,
    pub layout: &'static str,
}

#[derive(Debug, Clone, PartialEq, Default, Serialize)]
pub struct FacRunway {
    pub lat: f64,
    pub lon: f64,
    pub alt_m: f64,
    pub heading: f64,
    pub length_m: f64,
    pub width_m: f64,
    pub primary_number: i32,
    pub primary_designator: i32,
    pub secondary_number: i32,
    pub secondary_designator: i32,
    pub primary_closed: i32,
    pub secondary_closed: i32,
    pub primary_landing: i32,
    pub secondary_landing: i32,
}

#[derive(Debug, Clone, PartialEq, Default, Serialize)]
pub struct TaxiPoint {
    pub ptype: i32,
    pub orientation: i32,
    pub bias_x: f64,
    pub bias_z: f64,
}

#[derive(Debug, Clone, PartialEq, Default, Serialize)]
pub struct TaxiParking {
    pub ptype: i32,
    pub taxi_point_type: i32,
    pub name: i32,
    pub suffix: i32,
    pub number: u32,
    pub orientation: i32,
    pub heading: f64,
    pub radius: f64,
    pub bias_x: f64,
    pub bias_z: f64,
}

#[derive(Debug, Clone, PartialEq, Default, Serialize)]
pub struct TaxiPath {
    pub ptype: i32,
    pub width: f64,
    pub left_half_width: f64,
    pub right_half_width: f64,
    pub weight_lb: u32,
    pub runway_number: i32,
    pub runway_designator: i32,
    pub start: i32,
    pub end: i32,
    pub name_index: u32,
}

#[derive(Debug, Clone, PartialEq, Serialize)]
#[serde(tag = "type", rename_all = "snake_case")]
pub enum Record {
    Airport(Airport),
    Runway(FacRunway),
    TaxiPoint(TaxiPoint),
    TaxiParking(TaxiParking),
    TaxiPath(TaxiPath),
    TaxiName { name: String },
}

/// Little-endian values read one after the other. Callers check the length first.
struct Cursor<'a>(&'a [u8]);

impl<'a> Cursor<'a> {
    fn bytes(&mut self, n: usize) -> &'a [u8] {
        let (head, tail) = self.0.split_at(n);
        self.0 = tail;
        head
    }
    fn four(&mut self) -> [u8; 4] {
        self.bytes(4).try_into().unwrap()
    }
    fn i32(&mut self) -> i32 {
        i32::from_le_bytes(self.four())
    }
    fn u32(&mut self) -> u32 {
        u32::from_le_bytes(self.four())
    }
    fn f32(&mut self) -> f64 {
        f32::from_le_bytes(self.four()) as f64
    }
    fn f64(&mut self) -> f64 {
        f64::from_le_bytes(self.bytes(8).try_into().unwrap())
    }
    fn i8(&mut self) -> i32 {
        self.bytes(1)[0] as i8 as i32
    }
}

/// NUL-terminated ASCII, other bytes replaced, trimmed.
fn text(b: &[u8]) -> String {
    let s: String = b.iter().take_while(|&&c| c != 0).map(|&c| if c < 128 { c as char } else { '\u{fffd}' }).collect();
    s.trim().to_string()
}

pub(crate) fn sane_pos(lat: f64, lon: f64) -> bool {
    lat.is_finite() && lon.is_finite() && lat.abs() <= 90.0 && lon.abs() <= 180.0
}

fn need(n: usize, size: usize, what: &str) -> Result<(), FacilityError> {
    if n < size {
        return Err(FacilityError(format!(
            "{what} payload too short: {n} < {size} bytes (a 4-byte excess header offset gives exactly this symptom)"
        )));
    }
    Ok(())
}

/// Airport layout with ident/region strings in front of the doubles at byte `doubles`.
fn airport(data: &[u8], ident: usize, region: usize, doubles: usize, layout: &'static str) -> Option<Airport> {
    let mut c = Cursor(data);
    let (ident_b, region_b) = (c.bytes(ident), c.bytes(region));
    c.bytes(doubles - ident - region);
    let (lat, lon, alt_m) = (c.f64(), c.f64(), c.f64());
    sane_pos(lat, lon).then(|| Airport {
        ident: text(ident_b),
        region: text(region_b),
        lat,
        lon,
        alt_m,
        n_taxi_points: c.i32(),
        n_taxi_parkings: c.i32(),
        n_taxi_paths: c.i32(),
        n_taxi_names: c.i32(),
        n_runways: c.i32(),
        layout,
    })
}

/// Decodes one facility record payload (the bytes after the 40-byte prefix).
pub fn decode_facility_record(type_id: u32, data: &[u8]) -> Result<Record, FacilityError> {
    let n = data.len();
    let mut c = Cursor(data);
    match type_id {
        T_AIRPORT => {
            if n == 52 {
                // MSFS 2024 live: no IDENT field
                if let Some(a) = airport(data, 0, 8, 8, "<8s3d5i") {
                    return Ok(Record::Airport(a));
                }
            }
            // (ident, region, offset of the doubles, size, name); exact length first
            let mut cands = [
                (9, 3, 16, 64, "<9s3s4x3d5i4x"),
                (9, 3, 16, 60, "<9s3s4x3d5i"),
                (9, 3, 12, 56, "<9s3s3d5i"),
                (8, 4, 12, 56, "<8s4s3d5i"),
            ];
            cands.sort_by_key(|c| (c.3 != n, c.3));
            cands
                .iter()
                .filter(|c| n >= c.3)
                .find_map(|c| airport(data, c.0, c.1, c.2, c.4))
                .map(Record::Airport)
                .ok_or_else(|| FacilityError(format!("airport payload {n}B matches no known layout")))
        }
        T_RUNWAY => {
            // 56 B (MSFS 2024 live), 80 B (flags as sbyte) or longer. As in Python, a 92 B record
            // (flags as int32) is read with the 80 B layout, so its four flags are not usable.
            let error = || FacilityError(format!("runway payload {n}B too short/invalid (need 80)"));
            if n != 56 && n < 80 {
                return Err(error());
            }
            let (lat, lon, alt_m) = (c.f64(), c.f64(), c.f64());
            if !sane_pos(lat, lon) {
                return Err(error());
            }
            Ok(Record::Runway(FacRunway {
                lat,
                lon,
                alt_m,
                heading: c.f32(),
                length_m: c.f32(),
                width_m: c.f32(),
                primary_number: c.i32(),
                primary_designator: c.i32(),
                secondary_number: c.i32(),
                secondary_designator: c.i32(),
                primary_closed: c.i8(),
                secondary_closed: c.i8(),
                primary_landing: c.i8(),
                secondary_landing: c.i8(),
            }))
        }
        T_TAXI_POINT => {
            need(n, 16, "taxi point")?;
            Ok(Record::TaxiPoint(TaxiPoint { ptype: c.i32(), orientation: c.i32(), bias_x: c.f32(), bias_z: c.f32() }))
        }
        T_TAXI_PARKING => {
            need(n, 40, "taxi parking")?;
            Ok(Record::TaxiParking(TaxiParking {
                ptype: c.i32(),
                taxi_point_type: c.i32(),
                name: c.i32(),
                suffix: c.i32(),
                number: c.u32(),
                orientation: c.i32(),
                heading: c.f32(),
                radius: c.f32(),
                bias_x: c.f32(),
                bias_z: c.f32(),
            }))
        }
        T_TAXI_PATH => {
            need(n, 64, "taxi path")?;
            let (ptype, width, left_half_width, right_half_width) = (c.i32(), c.f32(), c.f32(), c.f32());
            let (weight_lb, runway_number, runway_designator) = (c.u32(), c.i32(), c.i32());
            c.bytes(24); // edge and centre line fields
            Ok(Record::TaxiPath(TaxiPath {
                ptype,
                width,
                left_half_width,
                right_half_width,
                weight_lb,
                runway_number,
                runway_designator,
                start: c.i32(),
                end: c.i32(),
                name_index: c.u32(),
            }))
        }
        T_TAXI_NAME => {
            need(n, 32, "taxi name")?;
            Ok(Record::TaxiName { name: text(c.bytes(32)) })
        }
        _ => Err(FacilityError(format!("unsupported facility type {type_id}"))),
    }
}

#[derive(Debug, Clone, PartialEq, Serialize)]
pub struct PacketHeader {
    pub msg_id: u32,
    pub user_request_id: u32,
    pub unique_id: u32,
    pub parent_id: u32,
    #[serde(rename = "type")]
    pub type_id: u32,
    pub is_list_item: bool,
    pub item_index: u32,
    pub list_size: u32,
}

/// Splits a SIMCONNECT_RECV_FACILITY_DATA message into header and payload.
pub fn parse_facility_packet(raw: &[u8]) -> Result<(PacketHeader, &[u8]), FacilityError> {
    let prefix = FACILITY_PAYLOAD_OFFSET;
    if raw.len() < prefix {
        return Err(FacilityError(format!("packet {}B shorter than header {prefix}B", raw.len())));
    }
    let mut c = Cursor(raw);
    let (size, _version, msg_id) = (c.u32() as usize, c.u32(), c.u32());
    let header = PacketHeader {
        msg_id,
        user_request_id: c.u32(),
        unique_id: c.u32(),
        parent_id: c.u32(),
        type_id: c.u32(),
        is_list_item: c.u32() != 0,
        item_index: c.u32(),
        list_size: c.u32(),
    };
    let end = if size == 0 { raw.len() } else { size.min(raw.len()) };
    Ok((header, raw.get(prefix..end).unwrap_or(&[])))
}

/// Records of one airport, in item order.
#[derive(Debug, Clone, Default, PartialEq, Serialize)]
pub struct Facility {
    pub airport: Option<Airport>,
    pub runways: Vec<FacRunway>,
    pub taxi_points: Vec<TaxiPoint>,
    pub taxi_parkings: Vec<TaxiParking>,
    pub taxi_paths: Vec<TaxiPath>,
    pub taxi_names: Vec<String>,
}

/// Assembles decoded records into a [`Facility`].
#[derive(Debug, Default)]
pub struct FacilityCollector {
    pub airport: Option<Airport>,
    runways: BTreeMap<u32, FacRunway>,
    taxi_points: BTreeMap<u32, TaxiPoint>,
    taxi_parkings: BTreeMap<u32, TaxiParking>,
    taxi_paths: BTreeMap<u32, TaxiPath>,
    taxi_names: BTreeMap<u32, String>,
    pub errors: Vec<String>,
}

impl FacilityCollector {
    pub fn add_packet(&mut self, raw: &[u8]) -> Result<(), FacilityError> {
        let (header, payload) = parse_facility_packet(raw)?;
        self.add(header.type_id, payload, header.item_index);
        Ok(())
    }

    pub fn add(&mut self, type_id: u32, payload: &[u8], item_index: u32) {
        if ![T_AIRPORT, T_RUNWAY, T_TAXI_POINT, T_TAXI_PARKING, T_TAXI_PATH, T_TAXI_NAME].contains(&type_id) {
            return;
        }
        match decode_facility_record(type_id, payload) {
            Err(e) => self.errors.push(e.0),
            Ok(Record::Airport(a)) => self.airport = Some(a),
            Ok(Record::Runway(r)) => {
                self.runways.insert(item_index, r);
            }
            Ok(Record::TaxiPoint(p)) => {
                self.taxi_points.insert(item_index, p);
            }
            Ok(Record::TaxiParking(p)) => {
                self.taxi_parkings.insert(item_index, p);
            }
            Ok(Record::TaxiPath(p)) => {
                self.taxi_paths.insert(item_index, p);
            }
            Ok(Record::TaxiName { name }) => {
                self.taxi_names.insert(item_index, name);
            }
        }
    }

    pub fn result(&self) -> Facility {
        Facility {
            airport: self.airport.clone(),
            runways: self.runways.values().cloned().collect(),
            taxi_points: self.taxi_points.values().cloned().collect(),
            taxi_parkings: self.taxi_parkings.values().cloned().collect(),
            taxi_paths: self.taxi_paths.values().cloned().collect(),
            taxi_names: self.taxi_names.values().cloned().collect(),
        }
    }

    pub fn complete(&self) -> bool {
        let Some(a) = &self.airport else { return false };
        let enough = |have: usize, want: i32| have as i64 >= want as i64;
        enough(self.taxi_points.len(), a.n_taxi_points)
            && enough(self.taxi_parkings.len(), a.n_taxi_parkings)
            && enough(self.taxi_paths.len(), a.n_taxi_paths)
            && enough(self.runways.len(), a.n_runways)
    }
}

fn runway_ident(number: i32, designator: i32) -> String {
    let d = match designator {
        1 => "L",
        2 => "R",
        3 => "C",
        4 => "W",
        5 => "A",
        6 => "B",
        _ => "",
    };
    format!("{number:02}{d}")
}

fn parking_name(name: i32) -> String {
    const NAMES: [&str; 12] = [
        "", "PARKING", "N_PARKING", "NE_PARKING", "E_PARKING", "SE_PARKING", "S_PARKING", "SW_PARKING",
        "W_PARKING", "NW_PARKING", "GATE", "DOCK",
    ];
    match name {
        0..=11 => NAMES[name as usize].to_string(),
        12..=37 => format!("GATE_{}", (b'A' + (name - 12) as u8) as char),
        _ => name.to_string(),
    }
}

/// Facility records -> [`TaxiGraph`]. BIAS_X is taken as metres east and BIAS_Z as metres north
/// of the airport reference point (assumed, not verified live). Fails without an airport record.
pub fn build_graph(fac: &Facility) -> Result<TaxiGraph, FacilityError> {
    let ap = fac.airport.as_ref().ok_or_else(|| FacilityError("no airport record".into()))?;
    let (lat0, lon0) = (ap.lat, ap.lon);
    let pos = |e: f64, n: f64| {
        let d = e.hypot(n);
        if d < 1e-6 {
            (lat0, lon0)
        } else {
            offset(lat0, lon0, e.atan2(n).to_degrees().rem_euclid(360.0), d)
        }
    };
    let mut g = TaxiGraph::new(ap.ident.clone(), lat0, lon0);
    let (pts, parks) = (&fac.taxi_points, &fac.taxi_parkings);
    let base = pts.len() as i64;
    for (i, p) in pts.iter().enumerate() {
        let (la, lo) = pos(p.bias_x, p.bias_z);
        g.add_node(Node { ptype: p.ptype as i64, ..Node::new(i as i64, la, lo) });
    }
    for (i, p) in parks.iter().enumerate() {
        let (la, lo) = pos(p.bias_x, p.bias_z);
        g.add_node(Node {
            kind: "parking".into(),
            label: format!("{} {}", parking_name(p.name), p.number).trim().to_string(),
            heading: p.heading,
            radius: p.radius,
            spot_type: p.ptype as i64,
            ..Node::new(base + i as i64, la, lo)
        });
    }
    let (n_pts, n_parks) = (base, parks.len() as i64);
    for p in &fac.taxi_paths {
        if SKIP_PATH_TYPES.contains(&p.ptype) {
            continue;
        }
        let (s, e) = (p.start as i64, p.end as i64);
        let below = |v: i64, limit: i64| (v < limit).then_some(v);
        let (a, b, kind) = if p.ptype == PATH_PARKING {
            // the order of the two ends is an assumption, so both are tried
            let cands = [
                (below(s, n_parks).map(|s| base + s), below(e, n_pts)),
                (below(s, n_pts), below(e, n_parks).map(|e| base + e)),
            ];
            let found = cands.iter().find_map(|&(a, b)| Some((a?, b?)));
            (found.map(|f| f.0), found.map(|f| f.1), "parking")
        } else {
            let kind = match p.ptype {
                PATH_RUNWAY => "runway",
                PATH_PATH => "path",
                _ => "taxi",
            };
            (below(s, n_pts), below(e, n_pts), kind)
        };
        let (Some(a), Some(b)) = (a, b) else { continue };
        let name = if kind == "runway" {
            format!("RW{}", runway_ident(p.runway_number, p.runway_designator))
        } else {
            fac.taxi_names.get(p.name_index as usize).cloned().unwrap_or_default()
        };
        g.add_edge(a, b, &name, p.width, kind);
    }
    // connect parkings that have no path to the nearest taxi point
    let spots: Vec<(i64, f64, f64)> = g.parking_spots().map(|n| (n.id, n.lat, n.lon)).collect();
    for (id, lat, lon) in spots {
        if g.degree(id) == 0 {
            if let Some((near, _)) = g.nearest_node(lat, lon, Some(250.0)) {
                g.add_edge(id, near, "", 10.0, "parking");
            }
        }
    }
    for rw in &fac.runways {
        let (hdg, half) = (rw.heading, rw.length_m / 2.0);
        let ends = [
            (rw.primary_number, rw.primary_designator, (hdg + 180.0).rem_euclid(360.0), hdg.rem_euclid(360.0)),
            (rw.secondary_number, rw.secondary_designator, hdg, (hdg + 180.0).rem_euclid(360.0)),
        ];
        for (number, designator, towards_threshold, heading) in ends {
            let (lat, lon) = offset(rw.lat, rw.lon, towards_threshold, half);
            g.add_runway(RunwayEnd {
                ident: runway_ident(number, designator),
                lat,
                lon,
                heading,
                length_m: rw.length_m,
                width_m: rw.width_m,
                alt_m: Some(rw.alt_m),
                surface: None,
                extra: Default::default(),
            });
        }
    }
    g.finalize();
    Ok(g)
}

pub fn cache_path(icao: &str, root: &Path) -> PathBuf {
    root.join(format!("{}.json", icao.to_uppercase()))
}

pub fn save_cached(graph: &TaxiGraph, root: &Path) -> io::Result<PathBuf> {
    let p = cache_path(&graph.icao, root);
    graph.save(&p)?;
    Ok(p)
}

/// Graph from `root/ICAO.json`, or `None` if missing or unreadable.
pub fn load_cached(icao: &str, root: &Path) -> Option<TaxiGraph> {
    TaxiGraph::load(&cache_path(icao, root)).ok()
}

/// Where facility data of airports that are not cached comes from.
pub trait FacilityRead {
    fn read_airport(&self, icao: &str, timeout_s: f64) -> Result<Facility, FacilityError>;
    /// SIMCONNECT surface number of every runway, in facility order.
    fn read_surfaces(&self, icao: &str) -> Result<Vec<Option<i32>>, FacilityError>;
}

/// Cache first; otherwise read through `reader` (if given) and cache the result.
pub fn get_graph(icao: &str, root: &Path, reader: Option<&dyn FacilityRead>, refresh: bool) -> Result<Option<TaxiGraph>, FacilityError> {
    if !refresh {
        if let Some(g) = load_cached(icao, root) {
            return Ok(Some(g));
        }
    }
    let Some(reader) = reader else { return Ok(None) };
    let mut g = build_graph(&reader.read_airport(icao, 30.0)?)?;
    g.icao = icao.to_uppercase();
    save_cached(&g, root).map_err(|e| FacilityError(format!("cannot cache {icao}: {e}")))?;
    Ok(Some(g))
}

#[cfg(windows)]
pub use live::{find_sdk_dll, FacilityReader};
#[cfg(windows)]
pub(crate) use live::session;

/// LIVE ONLY: everything here needs MSFS running and is UNVERIFIED.
#[cfg(windows)]
mod live {
    use std::ffi::{c_char, c_void, CString};
    use std::path::{Path, PathBuf};
    use std::ptr;
    use std::time::{Duration, Instant};

    use libloading::Library;

    use super::*;

    const DEF_ID: u32 = 0x4D46_5301;
    const REQ_ID: u32 = 0x4D46_5302;
    const SURF_DEF: u32 = 0x4D46_5311;
    const SURF_REQ: u32 = 0x4D46_5312;

    #[rustfmt::skip]
    const AIRPORT_DEFINITION: &[&str] = &[
        "OPEN AIRPORT", "REGION", "LATITUDE", "LONGITUDE", "ALTITUDE",
        "N_TAXI_POINTS", "N_TAXI_PARKINGS", "N_TAXI_PATHS", "N_TAXI_NAMES", "N_RUNWAYS",
        "OPEN RUNWAY", "LATITUDE", "LONGITUDE", "ALTITUDE", "HEADING", "LENGTH", "WIDTH",
        "PRIMARY_NUMBER", "PRIMARY_DESIGNATOR", "SECONDARY_NUMBER", "SECONDARY_DESIGNATOR",
        "PRIMARY_CLOSED", "SECONDARY_CLOSED", "PRIMARY_LANDING", "SECONDARY_LANDING",
        "CLOSE RUNWAY",
        "OPEN TAXI_POINT", "TYPE", "ORIENTATION", "BIAS_X", "BIAS_Z", "CLOSE TAXI_POINT",
        "OPEN TAXI_PARKING", "TYPE", "TAXI_POINT_TYPE", "NAME", "SUFFIX", "NUMBER",
        "ORIENTATION", "HEADING", "RADIUS", "BIAS_X", "BIAS_Z", "CLOSE TAXI_PARKING",
        "OPEN TAXI_PATH", "TYPE", "WIDTH", "LEFT_HALF_WIDTH", "RIGHT_HALF_WIDTH", "WEIGHT",
        "RUNWAY_NUMBER", "RUNWAY_DESIGNATOR", "LEFT_EDGE", "LEFT_EDGE_LIGHTED", "RIGHT_EDGE",
        "RIGHT_EDGE_LIGHTED", "CENTER_LINE", "CENTER_LINE_LIGHTED", "START", "END", "NAME_INDEX",
        "CLOSE TAXI_PATH", "OPEN TAXI_NAME", "NAME", "CLOSE TAXI_NAME", "CLOSE AIRPORT",
    ];

    type Handle = *mut c_void;
    type OpenFn = unsafe extern "system" fn(*mut Handle, *const c_char, *mut c_void, u32, Handle, u32) -> i32;
    type CloseFn = unsafe extern "system" fn(Handle) -> i32;
    type NextFn = unsafe extern "system" fn(Handle, *mut *const u8, *mut u32) -> i32;
    type AddFn = unsafe extern "system" fn(Handle, u32, *const c_char) -> i32;
    type RequestFn = unsafe extern "system" fn(Handle, u32, u32, *const c_char, *const c_char) -> i32;
    type ListFn = unsafe extern "system" fn(Handle, u32, u32) -> i32;

    /// MSFS_SIMCONNECT_DLL or the SDK's DLL (the older ones have no facility functions).
    pub fn find_sdk_dll() -> Option<PathBuf> {
        std::env::var_os("MSFS_SIMCONNECT_DLL")
            .map(PathBuf::from)
            .into_iter()
            .chain([PathBuf::from(r"C:\MSFS 2024 SDK\SimConnect SDK\lib\SimConnect.dll")])
            .find(|p| p.exists())
    }

    fn failed(what: impl std::fmt::Display) -> FacilityError {
        FacilityError(format!("{what} failed"))
    }

    /// An open connection of its own, so the main sim link is never disturbed.
    pub(crate) struct Session {
        lib: Library,
        handle: Handle,
    }

    impl Session {
        fn symbol<T: Copy>(&self, name: &str) -> Result<T, FacilityError> {
            // SAFETY: every caller names the type that SimConnect.h declares for the symbol.
            unsafe { self.lib.get::<T>(name.as_bytes()).map(|s| *s) }
                .map_err(|_| FacilityError(format!("SimConnect.dll does not export {name}")))
        }

        fn add(&self, def: u32, field: &str) -> Result<(), FacilityError> {
            let add: AddFn = self.symbol("SimConnect_AddToFacilityDefinition")?;
            let c = CString::new(field).map_err(|_| failed(field))?;
            // SAFETY: open handle, NUL-terminated string.
            if unsafe { add(self.handle, def, c.as_ptr()) } < 0 {
                return Err(failed(format!("AddToFacilityDefinition({field})")));
            }
            Ok(())
        }

        fn request(&self, def: u32, req: u32, icao: &str) -> Result<(), FacilityError> {
            let request: RequestFn = self.symbol("SimConnect_RequestFacilityData")?;
            let c = CString::new(icao).map_err(|_| failed("ICAO"))?;
            // SAFETY: open handle, NUL-terminated strings.
            if unsafe { request(self.handle, def, req, c.as_ptr(), c"".as_ptr()) } < 0 {
                return Err(failed("RequestFacilityData"));
            }
            Ok(())
        }

        pub(crate) fn request_airport_list(&self, req: u32) -> Result<(), FacilityError> {
            let list: ListFn = self.symbol("SimConnect_RequestFacilitiesList")?;
            // SAFETY: open handle; 0 = airports.
            if unsafe { list(self.handle, 0, req) } < 0 {
                return Err(failed("RequestFacilitiesList"));
            }
            Ok(())
        }
    }

    impl Drop for Session {
        fn drop(&mut self) {
            if let Ok(close) = self.symbol::<CloseFn>("SimConnect_Close") {
                // SAFETY: the handle is open and not used after this.
                unsafe { close(self.handle) };
            }
        }
    }

    /// Opens a short-lived connection, runs `setup`, then passes each message (id, bytes) to
    /// `packet` until it returns true. Returns whether it did before the timeout.
    pub(crate) fn session(
        dll: &Path,
        app: &str,
        timeout_s: f64,
        setup: impl FnOnce(&Session) -> Result<(), FacilityError>,
        mut packet: impl FnMut(u32, &[u8]) -> bool,
    ) -> Result<bool, FacilityError> {
        // SAFETY: SimConnect.dll has no load-time side effects we depend on.
        let lib = unsafe { Library::new(dll) }.map_err(|e| FacilityError(format!("{}: {e}", dll.display())))?;
        let mut s = Session { lib, handle: ptr::null_mut() };
        let open: OpenFn = s.symbol("SimConnect_Open")?;
        let next: NextFn = s.symbol("SimConnect_GetNextDispatch")?;
        let app = CString::new(app).map_err(|_| failed("app name"))?;
        // SAFETY: valid out pointer and NUL-terminated name.
        if unsafe { open(&mut s.handle, app.as_ptr(), ptr::null_mut(), 0, ptr::null_mut(), 0) } < 0 {
            return Err(FacilityError("SimConnect_Open failed (is MSFS running?)".into()));
        }
        setup(&s)?;
        let end = Instant::now() + Duration::from_secs_f64(timeout_s);
        while Instant::now() < end {
            let mut data: *const u8 = ptr::null();
            let mut len = 0u32;
            // SAFETY: on success `data` points to `len` bytes valid until the next call.
            if unsafe { next(s.handle, &mut data, &mut len) } < 0 || data.is_null() || len < 12 {
                std::thread::sleep(Duration::from_millis(2));
                continue;
            }
            let raw = unsafe { std::slice::from_raw_parts(data, len as usize) };
            let id = u32::from_le_bytes(raw[8..12].try_into().unwrap());
            if packet(id, raw) {
                return Ok(true);
            }
        }
        Ok(false)
    }

    /// Reads airports from the running simulator.
    pub struct FacilityReader {
        pub dll: PathBuf,
    }

    impl FacilityRead for FacilityReader {
        fn read_airport(&self, icao: &str, timeout_s: f64) -> Result<Facility, FacilityError> {
            let icao = icao.to_uppercase();
            let mut col = FacilityCollector::default();
            let done = session(
                &self.dll,
                "mfs-pilot facility",
                timeout_s,
                |s| {
                    for f in AIRPORT_DEFINITION {
                        s.add(DEF_ID, f)?;
                    }
                    s.request(DEF_ID, REQ_ID, &icao)
                },
                |id, raw| {
                    if id == MSG_FACILITY_DATA && parse_facility_packet(raw).is_ok_and(|p| p.0.user_request_id == REQ_ID) {
                        let _ = col.add_packet(raw); // header already checked
                    }
                    id == MSG_FACILITY_DATA_END
                },
            )?;
            if !done {
                return Err(FacilityError(format!("no FACILITY_DATA_END for {icao} in {timeout_s}s")));
            }
            if col.airport.is_none() || !col.errors.is_empty() {
                let first: Vec<_> = col.errors.iter().take(3).collect();
                return Err(FacilityError(format!("facility decode problems: {first:?}")));
            }
            Ok(col.result())
        }

        fn read_surfaces(&self, icao: &str) -> Result<Vec<Option<i32>>, FacilityError> {
            let mut found = BTreeMap::new();
            session(
                &self.dll,
                "mfs-pilot divert",
                8.0,
                |s| {
                    for f in ["OPEN AIRPORT", "OPEN RUNWAY", "SURFACE", "CLOSE RUNWAY", "CLOSE AIRPORT"] {
                        s.add(SURF_DEF, f)?;
                    }
                    s.request(SURF_DEF, SURF_REQ, icao)
                },
                |id, raw| {
                    if id == MSG_FACILITY_DATA {
                        if let Ok((header, payload)) = parse_facility_packet(raw) {
                            if header.type_id == T_RUNWAY && payload.len() >= 4 {
                                found.insert(header.item_index, i32::from_le_bytes(payload[..4].try_into().unwrap()));
                            }
                        }
                    }
                    id == MSG_FACILITY_DATA_END
                },
            )?;
            let n = found.keys().next_back().map_or(0, |&k| k + 1);
            Ok((0..n).map(|i| found.get(&i).copied()).collect())
        }
    }
}
