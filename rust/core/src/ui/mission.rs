//! Watches the Career "Mission Steps" panel and presses Enter when the game asks for it
//! (Python: ui/mission.py). The caller runs `check` on its own thread, every `poll_period` seconds.

use std::sync::LazyLock;

use regex::Regex;

static WANTS: LazyLock<Regex> =
    LazyLock::new(|| Regex::new(r"viaradio|viaintercom|welcome|announce|intercom").unwrap()); // without spaces
static SPEAKING: LazyLock<Regex> = LazyLock::new(|| Regex::new(r"(?i)^\s*you\b").unwrap());
static CUT: LazyLock<Regex> = LazyLock::new(|| Regex::new(r"hold|stopbefore").unwrap());
static RADIO: LazyLock<Regex> =
    LazyLock::new(|| Regex::new(r"(?i)via\s*radio|hand\s*-?off|acknowledge|contact").unwrap());
// the OCR often drops the spaces ("Reach12000ft", "Climbto8000ft")
static ALTITUDE: LazyLock<Regex> = LazyLock::new(|| {
    Regex::new(concat!(
        r"(?i)(?:climb|descend|maintain|reach|steig(?:en|flug)|sink(?:en|flug)|erreichen|halten)",
        r"(?:\s*(?:and\s*maintain|to|sie|auf|cruise|cruising|reiseflughöhe|reisehöhe|altitude|höhe|von))*",
        r"\s*(\d{1,2}[,.]?\d{3})\s*(?:f(?:t|eet)|fu(?:ß|ss))",
    ))
    .unwrap()
});

const KEY_TRIES: u32 = 3;
const ATC_TRIES: u32 = 3;
const SLOW_REPEAT: f64 = 30.0;
const CONFIRM_QUIET: f64 = 2.0;
const SPEECH_MAX: f64 = 30.0;
pub const RADIO_PROMPT: u8 = 1;
pub const CABIN_PROMPT: u8 = 2;
pub const ALARM_TEXT: &str = "Das Spiel nimmt die Antwort nicht an. Bitte im Spiel selbst Enter dr\u{fc}cken (oder im ATC-Fenster best\u{e4}tigen).";

/// Every altitude the panel or the ATC subtitle asks for, in reading order.
pub fn assigned_altitudes(text: &str) -> Vec<f64> {
    let mut before = ' ';
    let fixed: String = text
        .chars()
        .map(|c| {
            // "8,0o0ft": a letter O right after a digit or separator is a zero
            let zero = matches!(c, 'o' | 'O') && (before.is_ascii_digit() || matches!(before, ',' | '.'));
            before = c;
            if zero { '0' } else { c }
        })
        .collect();
    ALTITUDE.captures_iter(&fixed).filter_map(|c| c[1].replace([',', '.'], "").parse().ok()).collect()
}

/// "Climb and maintain 8,000 ft" / "Reach8000ft" gives 8000.0; the last one wins.
pub fn assigned_altitude(text: &str) -> Option<f64> {
    assigned_altitudes(text).pop()
}

/// Which answers the panel asks for (`RADIO_PROMPT` | `CABIN_PROMPT`). The subtitle behind " | " is
/// spoken text, never a prompt. The OCR often drops spaces, so the match ignores them.
pub fn prompts(text: &str) -> u8 {
    let panel = text.split_once(" | ").map_or(text, |p| p.0).to_lowercase();
    let letters: String = panel.chars().filter(char::is_ascii_lowercase).collect();
    letters.split("press").skip(1).fold(0, |found, part| {
        let part = CUT.split(part).next().unwrap_or("");
        let part = &part[..part.len().min(90)];
        if part.starts_with("ctrl") || part.starts_with("alt") || !WANTS.is_match(part) {
            return found;
        }
        let cabin = part.contains("intercom") || (part.contains("welcome") && !part.contains("viaradio"));
        found | if cabin { CABIN_PROMPT } else { RADIO_PROMPT }
    })
}

/// "Press [Enter] to announce takeoff via radio" and friends. "Hold ALT+N to skip" is not one.
pub fn wants_enter(text: &str) -> bool {
    prompts(text) != 0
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
    /// `Ok(false)`: the ATC window is of no use, carry on with the keys.
    fn fallback(&mut self) -> Result<bool, String> {
        Ok(true)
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
    open: u8,     // prompts being answered
    misses: u32,  // reads in a row that no longer show one of them
    prefer: u32,  // which Enter key worked last
    used: u32,    // which one was pressed last
    speech_since: Option<f64>,
    no_atc: bool,
    seen: Vec<Vec<f64>>, // altitudes of the last few reads
}

impl<A: MissionActions> MissionWatcher<A> {
    pub fn new(actions: A) -> Self {
        MissionWatcher {
            actions,
            repeat: 6.0,
            tries: 0,
            pending: false,
            altitude_ft: None,
            alarmed: false,
            last: f64::NEG_INFINITY,
            open: 0,
            misses: 0,
            prefer: 0,
            used: 0,
            speech_since: None,
            no_atc: false,
            seen: Vec::new(),
        }
    }

    /// How long to wait before the next `check`.
    pub fn poll_period(&self) -> f64 {
        if self.open != 0 { 0.5 } else { 1.0 }
    }

    pub fn check(&mut self, now: f64) {
        let Some(text) = self.actions.read() else {
            self.pending = false;
            return;
        };
        // the newest instruction wins: an old step or subtitle still on screen must not take over again
        let read = assigned_altitudes(&text);
        if let Some(&new) = read.iter().rev().find(|&a| !self.seen.iter().any(|old| old.contains(a))) {
            self.altitude_ft = Some(new);
        }
        self.seen.push(read);
        if self.seen.len() > 3 {
            self.seen.remove(0);
        }
        let found = prompts(&text);
        self.pending = found != 0;
        if found & !self.open == 0 && found != self.open {
            // one (or all) answered; right after a key press one bad read must not count
            self.misses += 1;
            if self.misses < 2 && now - self.last < self.repeat {
                return;
            }
            self.answered(found, now);
        } else {
            self.misses = 0;
            if found & !self.open != 0 {
                // a new prompt: answer at once
                self.tries = 0;
                self.last = f64::NEG_INFINITY;
                self.no_atc = false;
                self.open = found;
            }
        }
        if found == 0 {
            return;
        }
        if SPEAKING.is_match(text.split_once(" | ").map_or("", |p| p.1)) {
            // our call is still running: wait for it
            let since = *self.speech_since.get_or_insert(now);
            if now - since < SPEECH_MAX {
                if self.tries > 0 {
                    self.last = self.last.max(now - self.repeat + CONFIRM_QUIET);
                }
                return;
            }
        } else {
            self.speech_since = None;
        }
        if now - self.last < if self.alarmed { SLOW_REPEAT } else { self.repeat } {
            return;
        }
        self.last = now;
        self.tries += 1;
        let short: String = text.chars().take(200).collect();
        self.actions.note(&format!("try {}, prompt still there: {short:?}", self.tries));
        let mut atc = if self.actions.has_fallback() && !self.no_atc && RADIO.is_match(&text) { ATC_TRIES } else { 0 };
        if KEY_TRIES < self.tries && self.tries <= KEY_TRIES + atc {
            match self.actions.fallback() {
                Ok(false) => {
                    self.no_atc = true;
                    atc = 0;
                }
                done => return self.report(done.map(|_| ())),
            }
        }
        if self.tries > KEY_TRIES + atc && !self.alarmed {
            self.alarmed = true;
            self.actions.note("still unanswered, alarm raised");
            let done = self.actions.alarm(Some(ALARM_TEXT));
            self.report(done);
        }
        self.used = (self.tries - 1 + self.prefer) % 2;
        let done = if self.used == 0 { self.actions.enter() } else { self.actions.other() };
        self.report(done);
    }

    fn answered(&mut self, left: u8, now: f64) {
        if self.tries > 0 {
            self.actions.note(&format!("prompt gone after {} tries", self.tries));
            self.prefer = self.used;
        }
        self.tries = 0;
        self.misses = 0;
        self.no_atc = false;
        self.open = left;
        // another prompt is still listed: give the game a moment, then answer it
        self.last = if left != 0 { now - self.repeat + CONFIRM_QUIET } else { f64::NEG_INFINITY };
        if self.alarmed {
            self.alarmed = false;
            let done = self.actions.alarm(None);
            self.report(done);
        }
    }

    fn report(&mut self, result: Result<(), String>) {
        if let Err(e) = result {
            self.actions.note(&format!("error: {e}"));
        }
    }
}

/// OCR of the top-right panel and the ATC subtitle, from the game window itself (also while covered).
#[cfg(windows)]
pub fn read_panel(ocr: &mut dyn super::ocr::Ocr) -> Option<String> {
    use super::window::{capture, capture_window, find_msfs_window, is_covered, is_foreground};
    let win = find_msfs_window()?;
    let image = capture_window(&win)
        .or_else(|| if is_foreground(&win) && !is_covered(&win) { capture(&win) } else { None })?;
    let (w, h) = (image.width as f64, image.height as i64);
    let at = |f: f64, size: f64| (size * f) as i64;
    let mut words = |x0, y0, x1, y1| {
        ocr.read(&image.crop(x0, y0, x1, y1)).iter().map(|i| i.text.clone()).collect::<Vec<_>>().join(" ")
    };
    let panel = words(at(0.72, w), 0, image.width as i64, h / 2);
    let subtitle = words(at(0.2, w), at(0.8, h as f64), at(0.8, w), at(0.93, h as f64));
    Some(format!("{panel} | {subtitle}"))
}
