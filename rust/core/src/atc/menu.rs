//! MSFS ATC menu: open, read (OCR), choose (Python: atc/menu.py). Never tried against the game.

use std::path::PathBuf;
use std::sync::LazyLock;

use regex::Regex;

use crate::ui::ocr::{group_rows, Ocr, OcrItem};
use crate::ui::Image;

static OPTION_RE: LazyLock<Regex> =
    LazyLock::new(|| Regex::new(r"^\s*(\d{1,2})\s*[.):\-]\s*(.+?)\s*$").unwrap());
static NUMBER_ONLY_RE: LazyLock<Regex> = LazyLock::new(|| Regex::new(r"^\s*(\d{1,2})\s*[.):]?\s*$").unwrap());
static ACK_PATTERNS: LazyLock<[Regex; 2]> = LazyLock::new(|| {
    [
        Regex::new(r"acknowledge|bestatig|\broger\b|\bwilco\b|verstanden|readback|read back").unwrap(),
        Regex::new(r"contact|kontakt|hand ?off|\btune\b|\bswitch\b").unwrap(),
    ]
});
static ACK_NOT: LazyLock<Regex> =
    LazyLock::new(|| Regex::new(r"say again|unable|negative|nochmal|wiederholen sie|atis").unwrap());

#[derive(Clone, Debug, PartialEq)]
pub struct AtcOption {
    /// The number shown in the menu (1..10).
    pub index: u32,
    pub text: String,
}

impl AtcOption {
    pub fn new(index: u32, text: &str) -> Self {
        AtcOption { index, text: text.to_string() }
    }
}

/// The "acknowledge / contact new center" line of the menu.
pub fn pick_ack_option<'a>(options: &'a [AtcOption], normalize: impl Fn(&str) -> String) -> Option<&'a AtcOption> {
    ACK_PATTERNS.iter().find_map(|p| {
        options.iter().find(|o| {
            let text = normalize(&o.text);
            p.is_match(&text) && !ACK_NOT.is_match(&text)
        })
    })
}

fn numbered(re: &Regex, text: &str) -> Option<(u32, String)> {
    let c = re.captures(text)?;
    let n: u32 = c[1].parse().ok()?;
    (1..=10).contains(&n).then(|| (n, c.get(2).map(|m| m.as_str().to_string()).unwrap_or_default()))
}

/// OCR items to menu lines: "1. Request Taxi", or a bare "1." with its text in the next box.
pub fn parse_options(items: &[OcrItem]) -> Vec<AtcOption> {
    let mut options = std::collections::BTreeMap::new();
    for (_, row) in group_rows(items, 0.6) {
        if let Some((n, t)) = numbered(&OPTION_RE, &row) {
            options.entry(n).or_insert(t);
        }
    }
    for it in items.iter().filter(|it| it.text.contains('\n')) {
        for line in it.text.lines() {
            if let Some((n, t)) = numbered(&OPTION_RE, line) {
                options.entry(n).or_insert(t);
            }
        }
    }
    options.into_iter().map(|(index, text)| AtcOption { index, text }).collect()
}

/// Bounding box (x0, y0, x1, y1) around numbered lines that form the menu column.
pub fn detect_region(items: &[OcrItem], margin: f64) -> Option<[i64; 4]> {
    let nums: Vec<(u32, &OcrItem)> = items
        .iter()
        .filter_map(|it| {
            numbered(&OPTION_RE, &it.text).or_else(|| numbered(&NUMBER_ONLY_RE, &it.text)).map(|(n, _)| (n, it))
        })
        .collect();
    if nums.len() < 2 {
        return None;
    }
    let one = nums.iter().find(|(n, _)| *n == 1)?.1;
    let col: Vec<&OcrItem> =
        nums.iter().map(|p| p.1).filter(|it| (it.bbox[0] - one.bbox[0]).abs() < 80.0).collect();
    if col.len() < 2 {
        return None;
    }
    let bottom = col.iter().map(|c| c.bbox[3]).fold(f64::MIN, f64::max) + 10.0;
    let rows: Vec<&OcrItem> = items
        .iter()
        .filter(|it| it.bbox[0] >= one.bbox[0] - 20.0 && it.bbox[1] >= one.bbox[1] - 40.0 && it.bbox[1] <= bottom)
        .collect();
    let min = |k: usize| rows.iter().map(|i| i.bbox[k]).fold(f64::MAX, f64::min) - margin;
    let max = |k: usize| rows.iter().map(|i| i.bbox[k]).fold(f64::MIN, f64::max) + margin;
    Some([(min(0) as i64).max(0), (min(1) as i64).max(0), max(2) as i64, max(3) as i64])
}

/// What the menu needs from the outside world; tests fake it.
pub trait MenuIo {
    fn grab(&mut self) -> Option<Image>;
    /// Send a key to the game. `Err` when no key sender is configured.
    fn press_key(&mut self, key: &str) -> Result<(), String>;
    /// Choose a line without a key (SimConnect). `false` = not available, use the digit key.
    fn sim_choose(&mut self, _index: u32) -> bool {
        false
    }
    fn sleep(&mut self, seconds: f64);
    /// Monotonic seconds.
    fn now(&mut self) -> f64;
}

// the ATC key is a user binding; when it does nothing, stop wasting seconds on it for a while
const DEAD_AFTER: u32 = 2;
const DEAD_FOR: f64 = 600.0;

pub struct AtcMenu<I: MenuIo, O: Ocr> {
    pub io: I,
    pub ocr: O,
    pub open_key: String,
    pub region: Option<[i64; 4]>,
    pub calibration_path: Option<PathBuf>,
    pub settle: f64,
    pub last_options: Vec<AtcOption>,
    opened: bool, // open() sent, the menu not yet seen
    saw_screen: bool,
    misses: u32,
    dead_until: f64,
}

impl<I: MenuIo, O: Ocr> AtcMenu<I, O> {
    pub fn new(io: I, ocr: O, calibration_path: Option<PathBuf>) -> Self {
        let mut menu = AtcMenu {
            io,
            ocr,
            open_key: "`".to_string(),
            region: None,
            calibration_path,
            settle: 0.35,
            last_options: Vec::new(),
            opened: false,
            saw_screen: false,
            misses: 0,
            dead_until: f64::NEG_INFINITY,
        };
        menu.load_calibration();
        menu
    }

    pub fn load_calibration(&mut self) {
        let Some(text) = self.calibration_path.as_ref().and_then(|p| std::fs::read_to_string(p).ok()) else {
            return;
        };
        let Ok(data) = serde_json::from_str::<serde_json::Value>(&text) else { return };
        let Some(r) = data["region"].as_array() else { return };
        let v: Vec<i64> = r.iter().filter_map(|x| x.as_f64()).map(|x| x as i64).collect();
        if r.len() == 4 && v.len() == 4 {
            self.region = Some([v[0], v[1], v[2], v[3]]);
        }
    }

    pub fn save_calibration(&self) {
        let (Some(path), Some(region)) = (&self.calibration_path, self.region) else { return };
        if let Some(dir) = path.parent() {
            let _ = std::fs::create_dir_all(dir);
        }
        if let Err(e) = std::fs::write(path, serde_json::json!({ "region": region }).to_string()) {
            eprintln!("atc calibration not saved: {e}");
        }
    }

    /// Autodetect the menu region from a screenshot with the menu open, then persist it.
    pub fn calibrate(&mut self, image: &Image) -> Option<[i64; 4]> {
        let r = detect_region(&self.ocr.read(image), 12.0);
        if r.is_some() {
            self.region = r;
            self.save_calibration();
        }
        r
    }

    /// True while the open key did not bring up a menu lately (most likely not bound in MSFS).
    pub fn unavailable(&mut self) -> bool {
        self.io.now() < self.dead_until
    }

    /// Press the ATC-menu key. Does not verify.
    pub fn open(&mut self) -> Result<(), String> {
        if self.unavailable() {
            return Ok(());
        }
        self.io.press_key(&self.open_key)?;
        self.opened = true;
        self.saw_screen = false;
        self.io.sleep(self.settle);
        Ok(())
    }

    pub fn read_options(&mut self) -> Vec<AtcOption> {
        let Some(image) = self.io.grab() else {
            self.last_options.clear();
            return Vec::new();
        };
        self.saw_screen = true;
        let items = match self.region {
            Some([x0, y0, x1, y1]) => self.ocr.read(&image.crop(x0, y0, x1, y1)),
            None => self.ocr.read(&image),
        };
        let mut opts = parse_options(&items);
        if opts.is_empty() && self.region.is_some() {
            // region stale: try the whole screen once
            let full = self.ocr.read(&image);
            opts = parse_options(&full);
            if !opts.is_empty() {
                if let Some(r) = detect_region(&full, 12.0) {
                    self.region = Some(r);
                    self.save_calibration();
                }
            }
        } else if !opts.is_empty() && self.region.is_none() {
            self.calibrate(&image);
        }
        self.last_options = opts.clone();
        opts
    }

    /// Select menu line 1..10 (10 is the "0" key).
    pub fn choose(&mut self, index: u32) -> Result<(), String> {
        if !(1..=10).contains(&index) {
            return Err("menu index must be 1..10".to_string());
        }
        if !self.io.sim_choose(index) {
            self.io.press_key(&(index % 10).to_string())?;
        }
        self.io.sleep(self.settle);
        Ok(())
    }

    /// The ATC key toggles; Esc would open the game's pause menu.
    pub fn close(&mut self) {
        self.opened = false;
        if !self.unavailable() {
            let _ = self.io.press_key(&self.open_key);
        }
    }

    /// Poll until the visible options differ from `previous` (default: last read).
    pub fn wait_for_menu_change(&mut self, timeout: f64, poll: f64, previous: Option<&[AtcOption]>) -> Option<Vec<AtcOption>> {
        let prev = previous.map(<[_]>::to_vec).unwrap_or_else(|| self.last_options.clone());
        let end = self.io.now() + timeout;
        loop {
            let opts = self.read_options();
            if !opts.is_empty() && opts != prev {
                return Some(opts);
            }
            if self.io.now() >= end {
                return None;
            }
            self.io.sleep(poll);
        }
    }

    /// Wait until any options are visible; empty on timeout, at once while unavailable.
    /// Python defaults: 3.0, 0.25.
    pub fn wait_for_menu(&mut self, timeout: f64, poll: f64) -> Vec<AtcOption> {
        if self.unavailable() {
            self.last_options.clear();
            return Vec::new();
        }
        let end = self.io.now() + timeout;
        let opts = loop {
            let opts = self.read_options();
            if !opts.is_empty() || self.io.now() >= end {
                break opts;
            }
            self.io.sleep(poll);
        };
        if !opts.is_empty() {
            self.misses = 0;
            self.opened = false;
        } else if self.opened && self.saw_screen {
            // not counted when MSFS could not be seen at all
            self.opened = false;
            self.misses += 1;
            if self.misses >= DEAD_AFTER {
                self.misses = 0;
                self.dead_until = self.io.now() + DEAD_FOR;
            }
        }
        opts
    }
}
