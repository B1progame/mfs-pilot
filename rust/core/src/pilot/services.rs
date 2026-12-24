//! What the pilot needs from the outside: radio, dashboard, airport search, weather, terrain. Every
//! one is optional; the real ones live in atc/, weather.rs, terrain.rs.

use serde_json::{Map, Value};

pub use crate::divert::Candidate;
use crate::sim::fake::FakeSim;
use crate::sim::msfs::{Backend, MsfsSim};
use crate::sim::Capabilities;
use crate::types::{Aircraft, Phase, Plan, Runway, Sim, State, Waypoint};

/// The optional methods Python looks up with `getattr(sim, ...)`.
pub trait PilotSim: Sim {
    fn read_var(&mut self, _name: &str, _unit: &str) -> Option<f64> {
        None
    }
    fn input_event(&mut self, _name: &str, _value: f64) {}
    fn capabilities(&mut self) -> Option<Capabilities> {
        None
    }
    fn weather_vars(&mut self) -> Option<crate::sim::WeatherReadout> {
        None
    }
    fn reconnect(&mut self) -> Result<(), String> {
        self.connect().map_err(|e| e.to_string())
    }
}

impl PilotSim for FakeSim {
    fn capabilities(&mut self) -> Option<Capabilities> {
        Some(FakeSim::capabilities(self))
    }
    fn weather_vars(&mut self) -> Option<crate::sim::WeatherReadout> {
        Some(self.read_weather_vars())
    }
}

impl<B: Backend> PilotSim for MsfsSim<B>
where
    MsfsSim<B>: Sim,
{
    fn read_var(&mut self, name: &str, unit: &str) -> Option<f64> {
        crate::profile::AircraftData::read_var(self, name, unit)
    }
    fn input_event(&mut self, name: &str, value: f64) {
        MsfsSim::input_event(self, name, value);
    }
    fn capabilities(&mut self) -> Option<Capabilities> {
        Some(MsfsSim::capabilities(self))
    }
    fn weather_vars(&mut self) -> Option<crate::sim::WeatherReadout> {
        Some(MsfsSim::read_weather_vars(self))
    }
    fn reconnect(&mut self) -> Result<(), String> {
        MsfsSim::reconnect(self).map_err(|e| e.to_string())
    }
}

/// The parts of a heard ATC clearance the pilot acts on.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct Clearance {
    pub text: String,
    pub runway: Option<String>,
    pub taxiways: Vec<String>,
}

/// The radio. Calls block the flight loop (Python asks airborne requests on a thread).
pub trait Atc {
    /// Goals: clearance, taxi, lineup, takeoff, approach, landing, vacated, parking.
    fn request(&mut self, goal: &str) -> Result<Option<Clearance>, String>;
    /// May we land at `icao`? Status: approved, refused, not_listed, no_option, no_answer.
    fn ask_divert(
        &mut self,
        _icao: &str,
        _emergency: bool,
        _note: &mut dyn FnMut(&[String]),
    ) -> (String, Option<String>) {
        ("no_answer".into(), None)
    }
    /// Answer a radio handoff; false when nothing was chosen.
    fn acknowledge(&mut self, _note: &mut dyn FnMut(&str)) -> bool {
        false
    }
}

/// The game's mission panel.
pub trait Prompts {
    /// It still asks for Enter.
    fn pending(&mut self) -> bool;
    /// Altitude named by ATC / the mission steps.
    fn altitude_ft(&mut self) -> Option<f64> {
        None
    }
}

/// The dashboard. Only `pop_commands`, `push_event`, `raise_alarm` and `clear_alarm` are required.
pub trait Bus {
    /// (name, value)
    fn pop_commands(&mut self) -> Vec<(String, Value)>;
    fn push_event(&mut self, level: &str, text: &str);
    fn raise_alarm(&mut self, key: &str, level: &str, text: &str, sound: bool);
    fn clear_alarm(&mut self, key: &str);
    /// (mode, user_rate) stored from the last session.
    fn rate_settings(&mut self) -> (Option<String>, Option<f64>) {
        (None, None)
    }
    fn set_plan(&mut self, _plan: &Plan) {}
    fn set_route_fixes(&mut self, _fixes: &[Waypoint]) {}
    fn set_preflight(&mut self, _items: &[(&'static str, &'static str, String)]) {}
    fn publish(&mut self, _st: &State, _phase: Phase, _status: Option<&Map<String, Value>>, _extra: Value) {}
    fn set_rate_state(&mut self, _state: Value) {}
    /// What the AI thinks (`mind.rs`) and how far it is (`progress.rs`).
    fn set_mind(&mut self, _mind: Value) {}
    fn set_progress(&mut self, _progress: Value) {}
}

/// Where to look for diversion airports. [`crate::divert::AirportSource`] is the real one.
pub trait AirportSource {
    /// Best first.
    fn candidates(
        &mut self,
        ac: &Aircraft,
        lat: f64,
        lon: f64,
        wind: Option<(f64, f64)>,
        ground_ft: f64,
        extra_runways: &[Runway],
    ) -> Vec<Candidate>;
}

impl AirportSource for crate::divert::AirportSource {
    fn candidates(
        &mut self,
        ac: &Aircraft,
        lat: f64,
        lon: f64,
        wind: Option<(f64, f64)>,
        ground_ft: f64,
        extra_runways: &[Runway],
    ) -> Vec<Candidate> {
        // Python's defaults: want 4, max_reads 10.
        crate::divert::AirportSource::candidates(self, ac, lat, lon, wind, ground_ft, extra_runways, 4, 10)
    }
}

/// `weather_rules` of the Python pilot.
#[derive(Debug, Clone, PartialEq)]
pub struct WeatherRules {
    pub check: bool,
    pub wait_for_weather: bool,
    pub wait_max_s: f64,
    pub poll_s: f64,
    pub warn_only: bool,
}

impl Default for WeatherRules {
    fn default() -> Self {
        WeatherRules { check: true, wait_for_weather: false, wait_max_s: 1800.0, poll_s: 30.0, warn_only: false }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Go {
    Yes,
    Caution,
    No,
}

#[derive(Debug, Clone)]
pub struct WeatherReport {
    pub valid: bool,
    pub wind_dir: f64,
    pub wind_kt: f64,
    pub visibility_m: f64,
    pub go: Go,
    pub reasons: Vec<String>,
    pub v_app_add: f64,
}

/// `weather.py`: read and judge the weather.
pub trait Weather {
    fn assess(&mut self, sim: &mut dyn PilotSim, ac: &Aircraft, plan: &Plan, rules: &WeatherRules) -> WeatherReport;
}

/// `terrain.py`.
pub trait Terrain {
    fn floor_ft(&mut self, lat: f64, lon: f64, t: f64, courses: &[f64]) -> f64;
    fn failed(&self) -> bool;
}
