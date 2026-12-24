//! Terrain ahead (Python: terrain.py). MSFS only reports the ground right below, so a public elevation
//! service (Open-Meteo) is asked for points along the path. Only simulator coordinates are sent.
//! No answer: the last floor stays, and the pilot says once that terrain is unknown.

use std::sync::{Arc, Mutex};

use crate::geo;
use crate::pilot::services::Terrain;

const NM: f64 = 1852.0;
const CLEARANCE_FT: f64 = 1000.0;

pub fn ahead_points(lat: f64, lon: f64, courses: &[f64]) -> Vec<(f64, f64)> {
    let mut pts = vec![(lat, lon)];
    for &c in courses {
        for d in 1..=12 {
            let p = geo::offset(lat, lon, c, d as f64 * NM);
            pts.extend([p, geo::offset(p.0, p.1, c - 90.0, NM), geo::offset(p.0, p.1, c + 90.0, NM)]);
        }
    }
    pts.truncate(100);
    pts
}

/// Elevations in metres for the points.
pub type Fetch = Arc<dyn Fn(&[(f64, f64)]) -> Result<Vec<f64>, String> + Send + Sync>;

#[derive(Default)]
struct Seen {
    safe_ft: f64,
    failed: bool,
    busy: bool,
}

pub struct TerrainWatch {
    fetch: Fetch,
    threaded: bool,
    /// (lat, lon, t) of the last request.
    at: Option<(f64, f64, f64)>,
    seen: Arc<Mutex<Seen>>,
}

fn run(fetch: &Fetch, seen: &Mutex<Seen>, points: &[(f64, f64)]) {
    let answer = fetch(points).ok().and_then(|v| v.into_iter().reduce(f64::max));
    let mut s = seen.lock().unwrap_or_else(|e| e.into_inner());
    s.busy = false;
    s.failed = answer.is_none();
    if let Some(top_m) = answer {
        s.safe_ft = 500.0 * ((top_m / geo::M_PER_FT + CLEARANCE_FT) / 500.0).ceil();
    }
}

impl TerrainWatch {
    pub fn new(fetch: Fetch, threaded: bool) -> Self {
        TerrainWatch { fetch, threaded, at: None, seen: Arc::default() }
    }

    /// The real service.
    #[cfg(windows)]
    pub fn online() -> Self {
        Self::new(Arc::new(open_meteo), true)
    }
}

impl Terrain for TerrainWatch {
    fn floor_ft(&mut self, lat: f64, lon: f64, t: f64, courses: &[f64]) -> f64 {
        let due = self
            .at
            .is_none_or(|a| t - a.2 >= 30.0 || geo::distance_m(lat, lon, a.0, a.1) > 2.0 * NM);
        if due && !self.seen.lock().unwrap_or_else(|e| e.into_inner()).busy {
            self.at = Some((lat, lon, t));
            let points = ahead_points(lat, lon, courses);
            self.seen.lock().unwrap_or_else(|e| e.into_inner()).busy = true;
            if self.threaded {
                let (fetch, seen) = (self.fetch.clone(), self.seen.clone());
                std::thread::spawn(move || run(&fetch, &seen, &points));
            } else {
                run(&self.fetch, &self.seen, &points);
            }
        }
        self.seen.lock().unwrap_or_else(|e| e.into_inner()).safe_ft
    }
    fn failed(&self) -> bool {
        self.seen.lock().unwrap_or_else(|e| e.into_inner()).failed
    }
}

#[cfg(windows)]
fn open_meteo(points: &[(f64, f64)]) -> Result<Vec<f64>, String> {
    use windows::core::HSTRING;
    use windows::Foundation::Uri;
    use windows::Web::Http::HttpClient;
    let list = |v: Vec<String>| v.join(",");
    let url = format!(
        "https://api.open-meteo.com/v1/elevation?latitude={}&longitude={}",
        list(points.iter().map(|p| format!("{:.4}", p.0)).collect()),
        list(points.iter().map(|p| format!("{:.4}", p.1)).collect()),
    );
    let get = || -> windows::core::Result<String> {
        let uri = Uri::CreateUri(&HSTRING::from(url.as_str()))?;
        Ok(HttpClient::new()?.GetStringAsync(&uri)?.join()?.to_string())
    };
    let body: serde_json::Value =
        serde_json::from_str(&get().map_err(|e| e.to_string())?).map_err(|e| e.to_string())?;
    let values = body["elevation"].as_array().ok_or("no elevation in the answer")?;
    Ok(values.iter().filter_map(serde_json::Value::as_f64).collect())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn floor_is_rounded_up_and_kept_when_offline() {
        let calls = Arc::new(Mutex::new(0));
        let n = calls.clone();
        let fetch: Fetch = Arc::new(move |_| {
            let mut n = n.lock().unwrap();
            *n += 1;
            if *n == 1 { Ok(vec![100.0, 1000.0]) } else { Err("offline".into()) }
        });
        let mut t = TerrainWatch::new(fetch, false);
        assert_eq!(t.floor_ft(47.0, 11.0, 0.0, &[90.0]), 4500.0);
        assert!(!t.failed());
        assert_eq!(t.floor_ft(47.0, 11.0, 10.0, &[90.0]), 4500.0);
        assert_eq!(*calls.lock().unwrap(), 1);
        assert_eq!(t.floor_ft(47.0, 11.0, 40.0, &[90.0]), 4500.0);
        assert!(t.failed());
    }
}
