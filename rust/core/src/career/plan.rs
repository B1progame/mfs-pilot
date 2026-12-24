//! Build a `Plan` from the planner read-out and runway data (Python: `PlanBuilder` in career/loop.py).

use std::collections::HashMap;

use super::flightplan_ui::PlanInfo;
use crate::geo::{bearing_deg, offset};
use crate::nav::taxi_graph::TaxiGraph;
use crate::types::{Plan, Runway, State, Waypoint};

/// Runway data from a taxi graph (facility reader or profiles/airports cache).
pub fn runway_from_graph(graph: &TaxiGraph, ident: &str, icao: &str) -> Option<Runway> {
    let rw = graph.runway(ident)?;
    let far = offset(rw.lat, rw.lon, rw.heading, rw.length_m);
    let icao = if icao.is_empty() { graph.icao.as_str() } else { icao };
    let mut r = Runway::new(icao, ident, rw.lat, rw.lon, rw.heading, rw.length_m);
    r.width_m = rw.width_m;
    r.elevation_ft = rw.alt_m.unwrap_or(0.0) / 0.3048;
    (r.far_lat, r.far_lon) = far;
    Some(r)
}

/// Longest runway end, preferring the most headwind when the wind is known.
pub fn best_runway_for_wind(graph: &TaxiGraph, wind_from_deg: Option<f64>) -> Option<String> {
    let score = |i: usize| {
        let r = &graph.runways[i];
        r.length_m / 1000.0 + wind_from_deg.map_or(0.0, |w| 3.0 * (r.heading - w).to_radians().cos())
    };
    // the first of equal scores wins
    let mut best = None;
    for i in 0..graph.runways.len() {
        if best.map_or(true, |b| score(i) > score(b)) {
            best = Some(i);
        }
    }
    best.map(|i| graph.runways[i].ident.clone())
}

/// Runway source: taxi graph, then user supplied runways, then an estimate from the GPS flight plan.
pub struct PlanBuilder {
    pub graphs: HashMap<String, Option<TaxiGraph>>,
    pub runways: HashMap<String, Vec<Runway>>,
    /// Called lazily for an ICAO without a graph.
    pub graph_loader: Option<Box<dyn FnMut(&str) -> Result<Option<TaxiGraph>, String>>>,
    pub default_cruise_ft: f64,
}

impl Default for PlanBuilder {
    fn default() -> Self {
        PlanBuilder { graphs: HashMap::new(), runways: HashMap::new(), graph_loader: None, default_cruise_ft: 5500.0 }
    }
}

impl PlanBuilder {
    pub fn graph(&mut self, icao: &str) -> Option<&TaxiGraph> {
        let icao = icao.to_uppercase();
        if !self.graphs.contains_key(&icao) {
            if let Some(load) = &mut self.graph_loader {
                let graph = load(&icao).unwrap_or_else(|e| {
                    eprintln!("graph loader failed for {icao}: {e}");
                    None
                });
                self.graphs.insert(icao.clone(), graph);
            }
        }
        self.graphs.get(&icao).and_then(Option::as_ref)
    }

    fn runway(&mut self, icao: &str, ident: &str, wind_from: Option<f64>) -> Option<Runway> {
        let mut ident = ident.to_uppercase();
        if let Some(g) = self.graph(icao) {
            if ident.is_empty() || g.runway(&ident).is_none() {
                ident = best_runway_for_wind(g, wind_from).unwrap_or(ident);
            }
            if let Some(r) = runway_from_graph(g, &ident, icao) {
                return Some(r);
            }
        }
        let list = self.runways.get(&icao.to_uppercase())?;
        list.iter().find(|r| ident.is_empty() || r.ident.to_uppercase() == ident).cloned()
    }

    /// `read_var(name, unit)` reads a SimVar, `None` when it cannot.
    pub fn build(
        &mut self,
        info: &PlanInfo,
        st: &State,
        read_var: &mut dyn FnMut(&str, &str) -> Option<f64>,
    ) -> Result<Plan, String> {
        let wind_from = read_var("AMBIENT WIND DIRECTION", "degrees");
        let (origin, dest) = (info.origin.clone(), info.destination.clone());
        let dep = if origin.is_empty() { None } else { self.runway(&origin, &info.dep_runway, wind_from) };
        let arr = if dest.is_empty() { None } else { self.runway(&dest, &info.arr_runway, wind_from) };
        let mut waypoints = Vec::new();
        let mut dest_pos = None;
        if dep.is_none() || arr.is_none() {
            let gps = gps_route(read_var);
            if let Some((&last, rest)) = gps.split_last() {
                waypoints = rest
                    .iter()
                    .enumerate()
                    .map(|(i, &(lat, lon))| Waypoint { lat, lon, alt_ft: None, name: format!("WP{i}") })
                    .collect();
                dest_pos = Some(last);
            }
        }
        let or00 = |s: &str| if s.is_empty() { "00".to_string() } else { s.to_string() };
        let dep = dep.unwrap_or_else(|| {
            // we are standing on the departure runway or apron: use own position and heading
            eprintln!("no departure runway data for {origin}: using current position/heading");
            let mut r = Runway::new(origin.as_str(), or00(&info.dep_runway), st.lat, st.lon, st.heading_true, 1500.0);
            r.elevation_ft = st.alt_msl_ft;
            r
        });
        let arr = match arr {
            Some(a) => a,
            None => {
                let Some((lat, lon)) = dest_pos else {
                    return Err(format!("no runway data for destination '{dest}' and no GPS flight plan"));
                };
                let prev = waypoints.last().map_or((st.lat, st.lon), |w| (w.lat, w.lon));
                let heading = bearing_deg(prev.0, prev.1, lat, lon);
                let mut r = Runway::new(dest.as_str(), or00(&info.arr_runway), lat, lon, heading, 1500.0);
                r.elevation_ft = dep.elevation_ft;
                (r.far_lat, r.far_lon) = offset(lat, lon, heading, r.length_m);
                eprintln!("no arrival runway data for {dest}: SYNTHETIC runway from GPS destination");
                r
            }
        };
        let cruise = info.cruise_alt_ft.filter(|&a| a != 0).map_or(self.default_cruise_ft, |a| a as f64);
        let parking = if dest.is_empty() {
            None
        } else {
            self.graph(&dest).and_then(|g| g.parking_spots().next().map(|p| (p.lat, p.lon)))
        };
        let (parking_lat, parking_lon) = parking.unwrap_or((0.0, 0.0));
        Ok(Plan {
            origin,
            destination: dest,
            dep_runway: dep,
            arr_runway: arr,
            cruise_alt_ft: cruise,
            waypoints,
            parking_lat,
            parking_lon,
        })
    }
}

/// (lat, lon) of the next GPS waypoint and the final destination; unverified against the game.
fn gps_route(read_var: &mut dyn FnMut(&str, &str) -> Option<f64>) -> Vec<(f64, f64)> {
    let mut rv = |name: &str| read_var(name, "degrees").filter(|&v| v != 0.0);
    let mut out = Vec::new();
    if let (Some(lat), Some(lon)) = (rv("GPS WP NEXT LAT"), rv("GPS WP NEXT LON")) {
        out.push((lat, lon));
    }
    let lat = rv("GPS FLIGHT PLAN WP DEST LAT").or_else(|| rv("GPS WP NEXT LAT"));
    if let (Some(lat), Some(lon)) = (lat, rv("GPS FLIGHT PLAN WP DEST LON")) {
        if out.last() != Some(&(lat, lon)) {
            out.push((lat, lon));
        }
    }
    out
}
