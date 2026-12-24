//! Watches the Career "Mission Steps" panel and presses Enter when the game asks for it
//! (Python: ui/mission.py). The caller runs `check` every few seconds on its own thread.

use std::sync::LazyLock;

use regex::Regex;

static WANTS: LazyLock<Regex> =
    LazyLock::new(|| Regex::new(r"(?i)welcome|announce|announcement|intercom|via\s*radio").unwrap());
static RADIO: LazyLock<Regex> =
    LazyLock::new(|| Regex::new(r"(?i)via\s*radio|hand\s*-?off|acknowledge|contact").unwrap());
static PRESS: LazyLock<Regex> = LazyLock::new(|| Regex::new(r"(?i)\bpress\b").unwrap());
static ALTITUDE: LazyLock<Regex> = LazyLock::new(|| {
    Regex::new(r"(?i)\b(?:climb|descend|maintain|reach)(?:\s+and\s+maintain)?(?:\s+to)?\s+(\d{1,2}[,.]?\d{3})\s*f(?:t|eet)")
        .unwrap()
});

const KEY_TRIES: u32 = 3;
const ATC_TRIES: u32 = 3;
const SLOW_REPEAT: f64 = 30.0;
pub const ALARM_TEXT: &str = "Das Spiel nimmt die Antwort nicht an. Bitte im Spiel selbst Enter dr\u{fc}cken (oder im ATC-Fenster best\u{e4}tigen).";

/// "Climb and maintain 8,000 ft" gives 8000.0; the last one wins.
pub fn assigned_altitude(text: &str) -> Option<f64> {
    ALTITUDE.captures_iter(text).last().and_then(|c| c[1].replace([',', '.'], "").parse().ok())
}

/// "Press [Enter] to announce takeoff via radio" and friends. "Hold ALT+N to skip" is not one.
pub fn wants_enter(text: &str) -> bool {
    PRESS.is_match(text) && WANTS.is_match(text)
}

pub trait MissionActions {
    /// Panel and subtitle text; `None` when MSFS is not visible.
    fn read(&mut self) -> Option<String>;
    fn enter(&mut self) -> Result<(), String>;
    /// The other Enter key, used every second try.
    fn other(&mut self) -> Result<(), String>;
    /// Answering through the ATC window is possible.
    fn has_fallback(&self) -> bool {
        false
    }
    fn fallback(&mut self) -> Result<(), String> {
        Ok(())
    }
    /// Raise (`Some`) or clear the app alarm.
    fn alarm(&mut self, _text: Option<&str>) -> Result<(), String> {
        Ok(())
    }
    fn note(&mut self, _text: &str) {}
}

pub struct MissionWatcher<A: MissionActions> {
    pub actions: A,
    pub repeat: f64,
    pub tries: u32,
    /// True while the panel still asks for Enter.
    pub pending: bool,
    /// Last altitude the game or ATC asked for.
    pub altitude_ft: Option<f64>,
    pub alarmed: bool,
    last: f64,
}

impl<A: MissionActions> MissionWatcher<A> {
    pub fn new(actions: A) -> Self {
        MissionWatcher { actions, repeat: 8.0, tries: 0, pending: false, altitude_ft: None, alarmed: false, last: 0.0 }
    }

    pub fn check(&mut self, now: f64) {
        let Some(text) = self.actions.read() else {
            self.pending = false;
            return;
        };
        self.altitude_ft = assigned_altitude(&text).filter(|&a| a != 0.0).or(self.altitude_ft);
        self.pending = wants_enter(&text);
        if !self.pending {
            if self.tries > 0 {
                self.actions.note(&format!("prompt gone after {} tries", self.tries));
            }
            self.tries = 0;
            if self.alarmed {
                self.alarmed = false;
                let done = self.actions.alarm(None);
                self.report(done);
            }
            return;
        }
        if now - self.last < if self.alarmed { SLOW_REPEAT } else { self.repeat } {
            return;
        }
        self.last = now;
        self.tries += 1;
        let short: String = text.chars().take(200).collect();
        self.actions.note(&format!("try {}, prompt still there: {short:?}", self.tries));
        let atc = if self.actions.has_fallback() && RADIO.is_match(&text) { ATC_TRIES } else { 0 };
        if KEY_TRIES < self.tries && self.tries <= KEY_TRIES + atc {
            let done = self.actions.fallback();
            self.report(done);
            return;
        }
        if self.tries > KEY_TRIES + atc && !self.alarmed {
            self.alarmed = true;
            self.actions.note("still unanswered, alarm raised");
            let done = self.actions.alarm(Some(ALARM_TEXT));
            self.report(done);
        }
        let done = if self.tries % 2 == 1 { self.actions.enter() } else { self.actions.other() };
        self.report(done);
    }

    fn report(&mut self, result: Result<(), String>) {
        if let Err(e) = result {
            self.actions.note(&format!("error: {e}"));
        }
    }
}

/// OCR of the top-right panel and the ATC subtitle, only while the game is in front and uncovered.
#[cfg(windows)]
pub fn read_panel(ocr: &mut dyn super::ocr::Ocr) -> Option<String> {
    use super::window::{capture, find_msfs_window, is_covered, is_foreground};
    let win = find_msfs_window().filter(|w| is_foreground(w) && !is_covered(w))?;
    let image = capture(&win)?;
    let (w, h) = (image.width as f64, image.height as i64);
    let at = |f: f64, size: f64| (size * f) as i64;
    let mut words = |x0, y0, x1, y1| {
        ocr.read(&image.crop(x0, y0, x1, y1)).iter().map(|i| i.text.clone()).collect::<Vec<_>>().join(" ")
    };
    let panel = words(at(0.68, w), 0, image.width as i64, h / 2);
    let subtitle = words(at(0.2, w), at(0.8, h as f64), at(0.8, w), at(0.93, h as f64));
    Some(format!("{panel} | {subtitle}"))
}
