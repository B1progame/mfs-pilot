//! Airport taxi network: graph, routing, clearance parsing, smooth waypoints.
//! Ported from `mfs_pilot/nav/taxi_graph.py`; the JSON format is the same.

use std::cmp::Ordering;
use std::collections::{BinaryHeap, HashMap, HashSet};
use std::fs;
use std::io;
use std::path::Path;

use serde::{Deserialize, Serialize};
use serde_json::{Map, Value};

use crate::geo::{along_cross, bearing_deg, distance_m, to_local, wrap180, R_EARTH_M};

/// SimConnect taxi point types: 1 normal, 2 hold short, 3 ILS hold short, 4/5 same but no-draw.
pub const HOLD_TYPES: [i64; 4] = [2, 3, 4, 5];

pub type LatLon = (f64, f64);

fn point_kind() -> String {
    "point".into()
}
fn taxi_kind() -> String {
    "taxi".into()
}
fn one() -> i64 {
    1
}
fn twenty() -> f64 {
    20.0
}
fn thirty() -> f64 {
    30.0
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct Node {
    pub id: i64,
    pub lat: f64,
    pub lon: f64,
    /// "point" | "parking"
    #[serde(default = "point_kind")]
    pub kind: String,
    /// Taxi point type (points only).
    #[serde(default = "one")]
    pub ptype: i64,
    /// Parking label, e.g. "GATE_A 12".
    #[serde(default)]
    pub label: String,
    /// Parking heading (degrees true).
    #[serde(default)]
    pub heading: f64,
    #[serde(default)]
    pub radius: f64,
    #[serde(default)]
    pub spot_type: i64,
}

impl Node {
    pub fn new(id: i64, lat: f64, lon: f64) -> Self {
        Node { id, lat, lon, kind: point_kind(), ptype: 1, label: String::new(), heading: 0.0, radius: 0.0, spot_type: 0 }
    }
    pub fn is_hold(&self) -> bool {
        self.kind == "point" && HOLD_TYPES.contains(&self.ptype)
    }
    pub fn latlon(&self) -> LatLon {
        (self.lat, self.lon)
    }
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct Edge {
    pub a: i64,
    pub b: i64,
    /// Taxiway letters, "" if unnamed, "RW09" style for runway edges.
    #[serde(default)]
    pub name: String,
    #[serde(default = "twenty")]
    pub width: f64,
    /// "taxi" | "runway" | "parking" | "path"
    #[serde(default = "taxi_kind")]
    pub kind: String,
    #[serde(skip)]
    pub length: f64,
}

impl Edge {
    pub fn other(&self, n: i64) -> i64 {
        if n == self.a {
            self.b
        } else {
            self.a
        }
    }
}

/// One runway end (threshold position and takeoff heading).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct RunwayEnd {
    pub ident: String,
    pub lat: f64,
    pub lon: f64,
    pub heading: f64,
    pub length_m: f64,
    #[serde(default = "thirty")]
    pub width_m: f64,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub alt_m: Option<f64>,
    /// SIMCONNECT surface number.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub surface: Option<i64>,
    #[serde(flatten)]
    pub extra: Map<String, Value>,
}

/// Start or end of a route: a node id, or the taxi point nearest to a position.
#[derive(Debug, Clone, Copy)]
pub enum Place {
    Node(i64),
    At(f64, f64),
}

impl From<i64> for Place {
    fn from(id: i64) -> Self {
        Place::Node(id)
    }
}
impl From<LatLon> for Place {
    fn from(p: LatLon) -> Self {
        Place::At(p.0, p.1)
    }
}

/// Min-heap entry: lowest cost first, then insertion order.
struct Entry<T> {
    cost: f64,
    tie: u64,
    item: T,
}
impl<T> PartialEq for Entry<T> {
    fn eq(&self, o: &Self) -> bool {
        self.tie == o.tie
    }
}
impl<T> Eq for Entry<T> {}
impl<T> PartialOrd for Entry<T> {
    fn partial_cmp(&self, o: &Self) -> Option<Ordering> {
        Some(self.cmp(o))
    }
}
impl<T> Ord for Entry<T> {
    fn cmp(&self, o: &Self) -> Ordering {
        o.cost.total_cmp(&self.cost).then(o.tie.cmp(&self.tie))
    }
}

#[derive(Debug, Clone, Default)]
pub struct TaxiGraph {
    pub icao: String,
    pub reference: LatLon,
    /// In insertion order.
    nodes: Vec<Node>,
    index: HashMap<i64, usize>,
    edges: Vec<Edge>,
    /// Per node id: (neighbour, edge index).
    adj: HashMap<i64, Vec<(i64, usize)>>,
    /// Runway ends in insertion order.
    pub runways: Vec<RunwayEnd>,
    /// Runway ident -> hold-short node ids.
    pub runway_holds: HashMap<String, Vec<i64>>,
}

impl TaxiGraph {
    pub fn new(icao: impl Into<String>, ref_lat: f64, ref_lon: f64) -> Self {
        TaxiGraph { icao: icao.into(), reference: (ref_lat, ref_lon), ..Default::default() }
    }

    pub fn nodes(&self) -> &[Node] {
        &self.nodes
    }
    pub fn edges(&self) -> &[Edge] {
        &self.edges
    }
    pub fn node(&self, id: i64) -> Option<&Node> {
        self.index.get(&id).map(|&i| &self.nodes[i])
    }
    pub fn degree(&self, id: i64) -> usize {
        self.adj.get(&id).map_or(0, Vec::len)
    }
    pub fn runway(&self, ident: &str) -> Option<&RunwayEnd> {
        self.runways.iter().find(|r| r.ident == ident)
    }

    // --- construction ------------------------------------------------------------------------

    /// Adds a node, or replaces the one with the same id.
    pub fn add_node(&mut self, node: Node) -> i64 {
        let id = node.id;
        match self.index.get(&id) {
            Some(&i) => self.nodes[i] = node,
            None => {
                self.index.insert(id, self.nodes.len());
                self.nodes.push(node);
            }
        }
        self.adj.entry(id).or_default();
        id
    }

    /// Returns the edge index; an existing edge of the same name is reused.
    pub fn add_edge(&mut self, a: i64, b: i64, name: &str, width: f64, kind: &str) -> Option<usize> {
        if a == b {
            return None;
        }
        let (na, nb) = (self.node(a)?, self.node(b)?);
        let length = distance_m(na.lat, na.lon, nb.lat, nb.lon);
        let name = norm_name(name);
        if let Some(&(_, e)) = self.adj[&a].iter().find(|&&(_, e)| self.edges[e].other(a) == b && self.edges[e].name == name) {
            return Some(e);
        }
        let e = self.edges.len();
        self.edges.push(Edge { a, b, name, width, kind: kind.to_string(), length });
        self.adj.entry(a).or_default().push((b, e));
        self.adj.entry(b).or_default().push((a, e));
        Some(e)
    }

    /// Registers one runway end, replacing one with the same ident.
    pub fn add_runway(&mut self, end: RunwayEnd) {
        match self.runways.iter_mut().find(|r| r.ident == end.ident) {
            Some(r) => *r = end,
            None => self.runways.push(end),
        }
    }

    /// Associates hold-short nodes with runway ends (call after nodes and runways are added).
    pub fn finalize(&mut self) {
        const LATERAL_M: f64 = 120.0;
        self.runway_holds = self.runways.iter().map(|r| (r.ident.clone(), Vec::new())).collect();
        for n in self.nodes.iter().filter(|n| n.is_hold()) {
            let mut best: Option<&str> = None;
            let mut best_d = 1e18;
            for rw in &self.runways {
                let (along, cross) = along_cross(rw.lat, rw.lon, rw.heading, n.lat, n.lon);
                if cross.abs() <= LATERAL_M && -LATERAL_M <= along && along <= rw.length_m + LATERAL_M {
                    // prefer the end whose threshold the node is nearer to
                    let d = along.hypot(cross);
                    if d < best_d {
                        best = Some(&rw.ident);
                        best_d = d;
                    }
                }
            }
            if let Some(holds) = best.and_then(|b| self.runway_holds.get_mut(b)) {
                holds.push(n.id);
            }
        }
    }

    // --- queries -----------------------------------------------------------------------------

    /// Nearest taxi point (not parking) as (id, distance).
    pub fn nearest_node(&self, lat: f64, lon: f64, max_m: Option<f64>) -> Option<(i64, f64)> {
        self.nearest_of(lat, lon, &["point"], max_m, &HashSet::new())
    }

    pub fn nearest_of(&self, lat: f64, lon: f64, kinds: &[&str], max_m: Option<f64>, exclude: &HashSet<i64>) -> Option<(i64, f64)> {
        let mut best = None;
        let mut bd = 1e18;
        for n in &self.nodes {
            if !kinds.contains(&n.kind.as_str()) || exclude.contains(&n.id) {
                continue;
            }
            let d = distance_m(lat, lon, n.lat, n.lon);
            if d < bd {
                best = Some(n.id);
                bd = d;
            }
        }
        match best {
            Some(id) if max_m.map_or(true, |m| bd <= m) => Some((id, bd)),
            _ => None,
        }
    }

    pub fn parking_spots(&self) -> impl Iterator<Item = &Node> {
        self.nodes.iter().filter(|n| n.kind == "parking")
    }

    /// Parking spot by label: exact match first, then substring.
    pub fn find_parking(&self, query: &str) -> Option<i64> {
        let q = norm_name(query);
        self.parking_spots()
            .find(|n| norm_name(&n.label) == q)
            .or_else(|| self.parking_spots().find(|n| !q.is_empty() && norm_name(&n.label).contains(&q)))
            .map(|n| n.id)
    }

    fn snap(&self, p: Place) -> Option<i64> {
        match p {
            Place::Node(id) => self.index.contains_key(&id).then_some(id),
            Place::At(lat, lon) => self.nearest_node(lat, lon, None).map(|r| r.0),
        }
    }

    // --- routing -----------------------------------------------------------------------------

    pub fn route(&self, start: impl Into<Place>, goal: impl Into<Place>) -> Vec<i64> {
        self.route_with(start, goal, 8.0)
    }

    /// Like [`route`](Self::route) with another cost factor for runway edges.
    pub fn route_with(&self, start: impl Into<Place>, goal: impl Into<Place>, runway_penalty: f64) -> Vec<i64> {
        match self.snap(goal.into()) {
            Some(g) => self.search(start.into(), &[g], runway_penalty),
            None => Vec::new(),
        }
    }

    /// Route to whichever of `goals` is cheapest to reach.
    pub fn route_to_any(&self, start: impl Into<Place>, goals: &[i64]) -> Vec<i64> {
        self.search(start.into(), goals, 8.0)
    }

    /// A* with turn penalties. Parking nodes are only used as start or goal. Empty if unreachable
    /// (also for an unknown node or a graph without taxi points, where Python raises).
    fn search(&self, start: Place, goals: &[i64], runway_penalty: f64) -> Vec<i64> {
        let Some(s) = self.snap(start) else { return Vec::new() };
        let goals: HashSet<i64> = goals.iter().copied().collect();
        if goals.contains(&s) {
            return vec![s];
        }
        let h_goal = if goals.len() == 1 { goals.iter().next().and_then(|&g| self.node(g)) } else { None };
        let allowed = |id: i64| id == s || goals.contains(&id);
        type State = (i64, i64); // node, previous node (-1 at the start)
        let mut tie = 0u64;
        let mut heap: BinaryHeap<Entry<(f64, State)>> = BinaryHeap::new();
        heap.push(Entry { cost: 0.0, tie, item: (0.0, (s, -1)) });
        let mut parent: HashMap<State, Option<State>> = HashMap::from([((s, -1), None)]);
        let mut best: HashMap<State, f64> = HashMap::from([((s, -1), 0.0)]);
        while let Some(Entry { item: (g, state), .. }) = heap.pop() {
            if best.get(&state).copied().unwrap_or(1e18) < g - 1e-9 {
                continue;
            }
            let (node, prev) = state;
            if goals.contains(&node) {
                return unwind(&parent, state, |st| st.0);
            }
            let nn = &self.nodes[self.index[&node]];
            for &(nbr, e) in &self.adj[&node] {
                let next = &self.nodes[self.index[&nbr]];
                if next.kind == "parking" && !allowed(nbr) {
                    continue;
                }
                if nn.kind == "parking" && !allowed(node) {
                    continue;
                }
                let e = &self.edges[e];
                let mut cost = e.length * if e.kind == "runway" { runway_penalty } else { 1.0 };
                if prev >= 0 && nbr != prev {
                    cost += self.turn_penalty(prev, node, nbr);
                } else if prev >= 0 {
                    cost += 600.0; // reversing direction
                }
                let ng = g + cost;
                let st = (nbr, node);
                if ng < best.get(&st).copied().unwrap_or(1e18) - 1e-9 {
                    best.insert(st, ng);
                    parent.insert(st, Some(state));
                    let h = h_goal.map_or(0.0, |t| distance_m(next.lat, next.lon, t.lat, t.lon));
                    tie += 1;
                    heap.push(Entry { cost: ng + h, tie, item: (ng, st) });
                }
            }
        }
        Vec::new()
    }

    fn turn_penalty(&self, prev: i64, node: i64, next: i64) -> f64 {
        let at = |id: i64| &self.nodes[self.index[&id]];
        let (p, n, x) = (at(prev), at(node), at(next));
        let d = wrap180(bearing_deg(n.lat, n.lon, x.lat, x.lon) - bearing_deg(p.lat, p.lon, n.lat, n.lon)).abs();
        if d < 100.0 {
            0.0
        } else if d < 150.0 {
            (d - 100.0) / 50.0 * 60.0
        } else {
            400.0
        }
    }

    /// Follows a clearance "A B C". Ends on the last taxiway at a node in `until` (e.g. a
    /// hold-short node), or without `until` where that taxiway ends.
    pub fn route_by_names<S: AsRef<str>>(&self, start: impl Into<Place>, names: &[S], until: Option<&[i64]>) -> Vec<i64> {
        let names: Vec<String> = names.iter().map(AsRef::as_ref).filter(|n| !n.is_empty()).map(norm_name).collect();
        if names.is_empty() {
            return Vec::new();
        }
        let Some(s) = self.snap(start.into()) else { return Vec::new() };
        let last = names.len() as i64 - 1;
        type State = (i64, i64, i64); // node, previous node, name index
        let start_state = (s, -1, -1);
        let mut tie = 0u64;
        let mut heap: BinaryHeap<Entry<State>> = BinaryHeap::new();
        heap.push(Entry { cost: 0.0, tie, item: start_state });
        let mut parent: HashMap<State, Option<State>> = HashMap::from([(start_state, None)]);
        let mut best: HashMap<State, f64> = HashMap::from([(start_state, 0.0)]);
        while let Some(Entry { cost: g, item: state, .. }) = heap.pop() {
            if best.get(&state).copied().unwrap_or(1e18) < g - 1e-9 {
                continue;
            }
            let (node, prev, i) = state;
            if i == last {
                let done = match until {
                    Some(u) => u.contains(&node),
                    None => !self.adj[&node].iter().any(|&(nbr, e)| self.edges[e].name == names[last as usize] && nbr != prev),
                };
                if done {
                    return unwind(&parent, state, |st| st.0);
                }
            }
            for &(nbr, e) in &self.adj[&node] {
                let e = &self.edges[e];
                if nbr == prev || e.kind == "parking" {
                    continue;
                }
                let ni = if i >= 0 && e.name == names[i as usize] {
                    i
                } else if i < last && e.name == names[(i + 1) as usize] {
                    i + 1
                } else {
                    continue;
                };
                let mut cost = e.length * if e.kind == "runway" { 8.0 } else { 1.0 };
                if prev >= 0 {
                    cost += self.turn_penalty(prev, node, nbr);
                }
                let ng = g + cost;
                let st = (nbr, node, ni);
                if ng < best.get(&st).copied().unwrap_or(1e18) - 1e-9 {
                    best.insert(st, ng);
                    parent.insert(st, Some(state));
                    tie += 1;
                    heap.push(Entry { cost: ng, tie, item: st });
                }
            }
        }
        Vec::new()
    }

    /// Taxi point closest to the runway threshold (where line-up starts).
    pub fn runway_entry(&self, ident: &str) -> Option<i64> {
        let rw = self.runway(ident)?;
        self.nearest_node(rw.lat, rw.lon, None).map(|r| r.0)
    }

    /// Route to the hold-short node of a runway end (the one at the threshold). With `line_up` it
    /// continues onto the runway entry node. Without hold-short nodes: the node nearest the
    /// threshold. Empty if unreachable or unknown.
    pub fn route_to_runway(&self, start: impl Into<Place>, ident: &str, line_up: bool) -> Vec<i64> {
        let start = start.into();
        let ident = norm_name(ident);
        let holds = self.runway_holds.get(&ident).map_or(&[][..], Vec::as_slice);
        let mut r = if !holds.is_empty() {
            // full length: the hold point at the runway end, not an intersection half way; any
            // other hold only if the end one cannot be reached
            let rw = self.runway(&ident);
            let dist = |id: i64| match (rw, self.node(id)) {
                (Some(rw), Some(n)) => distance_m(rw.lat, rw.lon, n.lat, n.lon),
                _ => f64::INFINITY,
            };
            let end = holds.iter().copied().min_by(|&a, &b| dist(a).total_cmp(&dist(b)));
            let r = end.map_or_else(Vec::new, |end| self.route_to_any(start, &[end]));
            if r.is_empty() {
                self.route_to_any(start, holds)
            } else {
                r
            }
        } else {
            self.runway_entry(&ident).map_or_else(Vec::new, |e| self.route(start, e))
        };
        if line_up {
            if let (Some(&from), Some(e)) = (r.last(), self.runway_entry(&ident)) {
                if e != from {
                    r.extend(self.route_with(from, e, 1.0).into_iter().skip(1));
                }
            }
        }
        r
    }

    /// Route to a parking spot by label; `None` = the nearest one by route cost.
    pub fn route_to_parking(&self, start: impl Into<Place>, spot: Option<&str>) -> Vec<i64> {
        match spot {
            None => {
                let goals: Vec<i64> = self.parking_spots().map(|n| n.id).collect();
                if goals.is_empty() {
                    Vec::new()
                } else {
                    self.route_to_any(start, &goals)
                }
            }
            Some(q) => self.find_parking(q).map_or_else(Vec::new, |p| self.route(start, p)),
        }
    }

    // --- waypoint generation -----------------------------------------------------------------

    pub fn route_latlon(&self, route: &[i64]) -> Vec<LatLon> {
        route.iter().filter_map(|&i| self.node(i)).map(Node::latlon).collect()
    }

    /// Node route -> densified waypoints with filleted corners. `start` (e.g. the aircraft
    /// position) is prepended and `end` appended if more than 3 m away.
    pub fn route_waypoints(&self, route: &[i64], radius_m: f64, step_m: f64, start: Option<LatLon>, end: Option<LatLon>) -> Vec<LatLon> {
        let mut pts = self.route_latlon(route);
        if let Some(s) = start {
            if pts.first().map_or(true, |p| distance_m(s.0, s.1, p.0, p.1) > 3.0) {
                pts.insert(0, s);
            }
        }
        if let Some(e) = end {
            if pts.last().map_or(true, |p| distance_m(e.0, e.1, p.0, p.1) > 3.0) {
                pts.push(e);
            }
        }
        fillet_latlon(&pts, radius_m, step_m)
    }

    // --- (de)serialisation -------------------------------------------------------------------

    pub fn to_value(&self) -> Value {
        serde_json::json!({
            "version": 1,
            "icao": self.icao,
            "ref": [self.reference.0, self.reference.1],
            "nodes": self.nodes,
            "edges": self.edges,
            "runways": self.runways,
        })
    }

    pub fn from_json(text: &str) -> Result<TaxiGraph, serde_json::Error> {
        #[derive(Deserialize)]
        struct Raw {
            #[serde(default)]
            icao: String,
            #[serde(default, rename = "ref")]
            reference: LatLon,
            nodes: Vec<Node>,
            edges: Vec<Edge>,
            #[serde(default)]
            runways: Vec<RunwayEnd>,
        }
        let raw: Raw = serde_json::from_str(text)?;
        let mut g = TaxiGraph::new(raw.icao, raw.reference.0, raw.reference.1);
        for n in raw.nodes {
            g.add_node(n);
        }
        for e in raw.edges {
            g.add_edge(e.a, e.b, &e.name, e.width, &e.kind);
        }
        for r in raw.runways {
            g.add_runway(r);
        }
        g.finalize();
        Ok(g)
    }

    pub fn save(&self, path: &Path) -> io::Result<()> {
        if let Some(dir) = path.parent() {
            fs::create_dir_all(dir)?;
        }
        let mut out = Vec::new();
        let mut ser = serde_json::Serializer::with_formatter(&mut out, serde_json::ser::PrettyFormatter::with_indent(b" "));
        self.to_value().serialize(&mut ser)?;
        let mut tmp = path.as_os_str().to_owned();
        tmp.push(".tmp");
        fs::write(&tmp, out)?;
        fs::rename(&tmp, path)
    }

    pub fn load(path: &Path) -> io::Result<TaxiGraph> {
        Ok(TaxiGraph::from_json(&fs::read_to_string(path)?)?)
    }
}

fn unwind<S: std::hash::Hash + Eq + Copy>(parent: &HashMap<S, Option<S>>, end: S, node: impl Fn(S) -> i64) -> Vec<i64> {
    let mut out = Vec::new();
    let mut st = Some(end);
    while let Some(s) = st {
        out.push(node(s));
        st = parent[&s];
    }
    out.reverse();
    out
}

// --- local-frame helpers and corner filleting ------------------------------------------------

pub fn from_local(lat0: f64, lon0: f64, e: f64, n: f64) -> LatLon {
    let lat = lat0 + (n / R_EARTH_M).to_degrees();
    let lon = lon0 + (e / (R_EARTH_M * lat0.to_radians().cos())).to_degrees();
    (lat, lon)
}

/// Rounds the corners of an (x=east, y=north) polyline with arcs tangent to both legs. The radius
/// is reduced where the legs are too short. Turns sharper than 150 degrees stay pointed.
/// The output is densified to roughly `step` metres.
pub fn fillet_path(pts: &[(f64, f64)], radius: f64, step: f64) -> Vec<(f64, f64)> {
    const MIN_TURN_DEG: f64 = 2.0;
    const MAX_TURN_DEG: f64 = 150.0;
    let pts = dedupe(pts);
    let n = pts.len();
    if n < 3 {
        return densify(&pts, step);
    }
    let mut seg_len = Vec::with_capacity(n - 1);
    let mut units = Vec::with_capacity(n - 1);
    for w in pts.windows(2) {
        let (dx, dy) = (w[1].0 - w[0].0, w[1].1 - w[0].1);
        let l = dx.hypot(dy);
        seg_len.push(l);
        units.push((dx / l, dy / l));
    }
    let mut defl = vec![0.0f64; n];
    let mut tan_len = vec![0.0f64; n];
    for i in 1..n - 1 {
        let ((ux1, uy1), (ux2, uy2)) = (units[i - 1], units[i]);
        let d = (ux1 * ux2 + uy1 * uy2).clamp(-1.0, 1.0).acos();
        defl[i] = d;
        if MIN_TURN_DEG.to_radians() <= d && d <= MAX_TURN_DEG.to_radians() {
            tan_len[i] = radius * (d / 2.0).tan();
        }
    }
    for i in 0..n - 1 {
        // share each leg between its two corners
        let s = tan_len[i] + tan_len[i + 1];
        if s > seg_len[i] * 0.999 {
            let f = seg_len[i] * 0.999 / s;
            tan_len[i] *= f;
            tan_len[i + 1] *= f;
        }
    }
    let mut out = vec![pts[0]];
    for i in 1..n - 1 {
        let t = tan_len[i];
        if t <= 1e-6 {
            out.push(pts[i]);
            continue;
        }
        let d = defl[i];
        let ((ux1, uy1), (ux2, uy2)) = (units[i - 1], units[i]);
        let r = t / (d / 2.0).tan();
        let (px, py) = pts[i];
        let (ax, ay) = (px - ux1 * t, py - uy1 * t);
        let (mx, my) = (ux2 - ux1, uy2 - uy1);
        let ml = mx.hypot(my);
        let dist_c = r / (d / 2.0).cos();
        let (cx, cy) = (px + mx / ml * dist_c, py + my / ml * dist_c);
        let sign = if ux1 * uy2 - uy1 * ux2 > 0.0 { 1.0 } else { -1.0 }; // +1 = left turn
        let a0 = (ay - cy).atan2(ax - cx);
        let n_arc = ((r * d / step.max(0.1)).ceil() as usize).max(2);
        for k in 0..=n_arc {
            let ang = a0 + sign * d * k as f64 / n_arc as f64;
            out.push((cx + r * ang.cos(), cy + r * ang.sin()));
        }
    }
    out.push(pts[n - 1]);
    densify(&dedupe(&out), step)
}

fn dedupe(pts: &[(f64, f64)]) -> Vec<(f64, f64)> {
    let mut out: Vec<(f64, f64)> = Vec::new();
    for &p in pts {
        if out.last().map_or(true, |l| (p.0 - l.0).hypot(p.1 - l.1) > 0.05) {
            out.push(p);
        }
    }
    out
}

fn densify(pts: &[(f64, f64)], step: f64) -> Vec<(f64, f64)> {
    if pts.len() < 2 {
        return pts.to_vec();
    }
    let mut out = vec![pts[0]];
    for w in pts.windows(2) {
        let (a, b) = (w[0], w[1]);
        let l = (b.0 - a.0).hypot(b.1 - a.1);
        let k = ((l - l % step) / step).round() as usize; // Python's `L // step`
        for j in 1..=k {
            let f = j as f64 * step / l;
            if f < 0.999 {
                out.push((a.0 + (b.0 - a.0) * f, a.1 + (b.1 - a.1) * f));
            }
        }
        out.push(b);
    }
    out
}

/// [`fillet_path`] for lat/lon (local frame at the first point).
pub fn fillet_latlon(pts: &[LatLon], radius_m: f64, step_m: f64) -> Vec<LatLon> {
    let Some(&(lat0, lon0)) = pts.first() else { return Vec::new() };
    let xy: Vec<_> = pts.iter().map(|&(la, lo)| to_local(lat0, lon0, la, lo)).collect();
    fillet_path(&xy, radius_m, step_m).into_iter().map(|(x, y)| from_local(lat0, lon0, x, y)).collect()
}

// --- clearance text --------------------------------------------------------------------------

/// Removes spaces, underscores and hyphens, upper case.
pub fn norm_name(s: &str) -> String {
    s.chars().filter(|&c| !c.is_whitespace() && c != '_' && c != '-').collect::<String>().to_uppercase()
}

fn nato(tok: &str) -> Option<&'static str> {
    Some(match tok {
        "alpha" | "alfa" => "A",
        "bravo" => "B",
        "charlie" => "C",
        "delta" => "D",
        "echo" => "E",
        "foxtrot" => "F",
        "golf" => "G",
        "hotel" => "H",
        "india" => "I",
        "juliet" | "juliett" => "J",
        "kilo" => "K",
        "lima" => "L",
        "mike" => "M",
        "november" => "N",
        "oscar" => "O",
        "papa" => "P",
        "quebec" => "Q",
        "romeo" => "R",
        "sierra" => "S",
        "tango" => "T",
        "uniform" => "U",
        "victor" => "V",
        "whiskey" => "W",
        "xray" | "x-ray" => "X",
        "yankee" => "Y",
        "zulu" => "Z",
        _ => return None,
    })
}

fn digit_word(tok: &str) -> Option<&'static str> {
    Some(match tok {
        "zero" => "0",
        "one" => "1",
        "two" => "2",
        "three" | "tree" => "3",
        "four" => "4",
        "five" | "fife" => "5",
        "six" => "6",
        "seven" => "7",
        "eight" => "8",
        "nine" | "niner" => "9",
        _ => return None,
    })
}

fn is_number(tok: &str) -> bool {
    !tok.is_empty() && tok.bytes().all(|b| b.is_ascii_digit())
}

/// Byte ranges and text of the words (letters, digits, underscore).
fn words(t: &str) -> impl Iterator<Item = (usize, &str)> {
    t.split(|c: char| !(c.is_alphanumeric() || c == '_'))
        .scan(0, |at, w| {
            let start = *at;
            *at += w.len() + t[start + w.len()..].chars().next().map_or(0, char::len_utf8);
            Some((start, w))
        })
}

/// (start of "hold", text after "short") of the first "hold(ing) short ...".
fn find_hold(t: &str) -> Option<(usize, &str)> {
    for (at, _) in t.match_indices("hold") {
        let rest = &t[at + 4..];
        let rest = rest.strip_prefix("ing").unwrap_or(rest);
        if !rest.starts_with(char::is_whitespace) {
            continue;
        }
        let Some(after) = rest.trim_start().strip_prefix("short") else { continue };
        if after.starts_with(char::is_whitespace) {
            return Some((at, after));
        }
    }
    None
}

/// "taxi via Alpha, B 3 and C, hold short runway two seven left" -> (["A","B3","C"], Some("27L")).
pub fn parse_taxi_clearance(text: &str) -> (Vec<String>, Option<String>) {
    let lower = text.to_lowercase().replace([',', '.'], " ");
    let mut t = lower.as_str();
    let mut hold = None;
    if let Some((at, rest)) = find_hold(t) {
        hold = runway_from_tokens(rest.split_whitespace());
        t = &t[..at];
    }
    if let Some((at, w)) = words(t).find(|(_, w)| matches!(*w, "via" | "taxiway" | "taxiways")) {
        t = &t[at + w.len()..];
    }
    let mut names: Vec<String> = Vec::new();
    for tok in t.split_whitespace() {
        if matches!(tok, "and" | "then" | "taxi" | "to" | "via" | "the" | "taxiway" | "taxiways") {
            continue;
        }
        let b = tok.as_bytes();
        let letters = |n: usize| {
            (b.len() == n || (b.len() == n + 1 && b[n].is_ascii_digit())) && b[..n].iter().all(u8::is_ascii_lowercase)
        };
        if let Some(l) = nato(tok) {
            names.push(l.to_string());
        } else if digit_word(tok).is_some() || is_number(tok) {
            let d = digit_word(tok).unwrap_or(tok);
            if let Some(last) = names.last_mut() {
                if last.chars().last().is_some_and(char::is_alphabetic) && last.chars().count() <= 2 {
                    last.push_str(d);
                }
            }
        } else if letters(1) || (letters(2) && !matches!(tok, "of" | "on" | "at" | "to" | "by")) {
            names.push(tok.to_uppercase());
        }
    }
    (names, hold)
}

fn runway_from_tokens<'a>(toks: impl Iterator<Item = &'a str>) -> Option<String> {
    let mut digits = String::new();
    let mut des = String::new();
    for tok in toks {
        if let Some(d) = digit_word(tok) {
            digits.push_str(d);
        } else if is_number(tok) {
            digits.push_str(tok);
        } else if matches!(tok, "left" | "l") {
            des = "L".into();
        } else if matches!(tok, "right" | "r") {
            des = "R".into();
        } else if matches!(tok, "center" | "centre" | "c") {
            des = "C".into();
        } else {
            let (num, suffix) = match tok.strip_suffix(['l', 'r', 'c']) {
                Some(num) => (num, &tok[num.len()..]),
                None => (tok, ""),
            };
            if is_number(num) && num.len() <= 2 {
                digits = num.to_string();
                des = suffix.to_uppercase();
            }
        }
    }
    let n: u32 = digits.get(..digits.len().min(2))?.parse().ok()?;
    Some(format!("{n:02}{des}"))
}
