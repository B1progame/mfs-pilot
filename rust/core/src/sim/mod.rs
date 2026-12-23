//! Simulator layer (port of `mfs_pilot/sim/`): the test simulator and the SimConnect adapter.

pub mod fake;
pub mod msfs;
#[cfg(windows)]
pub mod simconnect;
mod rng;

use serde_json::{Map, Value};

/// SimVars behind `read_weather_vars()` (port of `sim/weather_vars.py`).
pub const WEATHER_VARS: [(&str, &str); 9] = [
    ("AMBIENT WIND DIRECTION", "degrees"), // degrees true, the direction the wind blows FROM
    ("AMBIENT WIND VELOCITY", "knots"),
    ("AMBIENT VISIBILITY", "meters"),
    ("AMBIENT PRECIP STATE", "mask"), // 2 none, 4 rain, 8 snow
    ("AMBIENT TEMPERATURE", "celsius"),
    ("SEA LEVEL PRESSURE", "millibars"),
    ("AMBIENT PRESSURE", "millibars"),
    ("BAROMETER PRESSURE", "millibars"),
    ("AMBIENT IN CLOUD", "bool"),
];

/// `{SIMVAR NAME: number or null}`; null = unavailable.
pub type WeatherReadout = Map<String, Value>;

/// What the loaded aircraft supports (Python's `capabilities()` dict).
/// The fields the fake sim does not report are `None` there.
#[derive(Debug, Clone, PartialEq, serde::Serialize)]
pub struct Capabilities {
    #[serde(skip_serializing_if = "Option::is_none")]
    pub title: Option<String>,
    pub ap_available: bool,
    pub gps_nav: bool,
    pub apr: bool,
    pub autothrottle: bool,
    pub engines: i64,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub multi_engine: Option<bool>,
    pub retractable_gear: bool,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub fms_like: Option<bool>,
}
