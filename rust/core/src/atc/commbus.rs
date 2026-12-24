//! ATC options from the in-sim companion panel over SimConnect CommBus (Python: atc/commbus.py).
//! The SimConnect subscription (`start`/`stop`) is not ported; feed `ingest`/`ingest_fragment`.

use serde_json::{json, Value};

use super::menu::AtcOption;

pub const EVENT_CHOOSE: &str = "MFS_PILOT.ATC.CHOOSE";
pub const MAX_PACKET_BYTES: usize = 8192;
pub const MAX_MESSAGE_BYTES: usize = 65536;
pub const SCHEMA: &str = "MFS_PILOT.ATC";

#[derive(Clone, Debug, PartialEq)]
pub struct AtcSnapshot {
    pub session: String,
    pub seq: u64,
    pub prompt: String,
    /// Selectable options only; index = menu number.
    pub options: Vec<AtcOption>,
    pub radio_on: Option<bool>,
    pub message_playing: Option<bool>,
    pub atis: String,
    pub received_at: f64,
}

/// Validate one message (kind "atc" or "choose_ack"). The error is Python's `PayloadError` text.
pub fn parse_payload(raw: &[u8]) -> Result<Value, &'static str> {
    if raw.len() > MAX_MESSAGE_BYTES {
        return Err("too_large");
    }
    let end = raw.iter().rposition(|&b| b != 0).map_or(0, |i| i + 1);
    let text = std::str::from_utf8(&raw[..end]).map_err(|_| "not_utf8")?;
    let v: Value = serde_json::from_str(text).map_err(|_| "bad_json")?;
    if !v.is_object() {
        return Err("not_object");
    }
    if v["schema"] != SCHEMA || v["v"].as_u64() != Some(1) {
        return Err("schema_or_version");
    }
    if v["seq"].as_u64().is_none() {
        return Err("bad_seq");
    }
    if !v["session"].is_string() {
        return Err("bad_session");
    }
    match v["kind"].as_str() {
        Some("choose_ack") => return Ok(v),
        Some("atc") => {}
        _ => return Err("unknown_kind"),
    }
    let options = v["options"].as_array().filter(|a| a.len() <= 32).ok_or("bad_options")?;
    for o in options {
        if !o.is_object() || !o["text"].is_string() || !o["active"].is_boolean() {
            return Err("bad_option_entry");
        }
        let n = &o["menu_number"];
        if !n.is_null() && !n.as_u64().is_some_and(|n| (1..=10).contains(&n)) {
            return Err("bad_menu_number");
        }
    }
    Ok(v)
}

/// Reassembles CommBus fragments (entry index / count) into one message.
#[derive(Default)]
pub struct FragmentAssembler {
    parts: Vec<Vec<u8>>,
    count: Option<usize>,
}

impl FragmentAssembler {
    pub fn add(&mut self, index: usize, count: usize, data: &[u8]) -> Result<Option<Vec<u8>>, &'static str> {
        if !(1..=64).contains(&count) || index >= count || data.is_empty() || data.len() > MAX_PACKET_BYTES {
            self.reset();
            return Err("fragment_bounds");
        }
        if index == 0 {
            self.parts.clear();
            self.count = Some(count);
        }
        if self.count != Some(count) || index != self.parts.len() {
            self.reset();
            return Err("fragment_sequence");
        }
        self.parts.push(data.to_vec());
        if self.parts.iter().map(Vec::len).sum::<usize>() > MAX_MESSAGE_BYTES {
            self.reset();
            return Err("too_large");
        }
        if self.parts.len() < count {
            return Ok(None);
        }
        let out = self.parts.concat();
        self.reset();
        Ok(Some(out))
    }

    pub fn reset(&mut self) {
        self.parts.clear();
        self.count = None;
    }
}

/// Where a chosen option goes.
#[derive(Clone, Debug, PartialEq)]
pub enum Choice {
    /// Send this `EVENT_CHOOSE` payload to the panel.
    Panel(String),
    /// No fresh panel data or no sender: use the fallback (e.g. SimConnect ATC_MENU_n).
    Fallback(u32),
}

/// The caller supplies the time (monotonic seconds) instead of a clock object.
#[derive(Default)]
pub struct CommBusAtcReader {
    pub stale_after: f64,
    snap: Option<AtcSnapshot>,
    asm: FragmentAssembler,
    pub error: Option<String>,
    pub accepted: u64,
    pub rejected: u64,
    pub stale_dropped: u64,
    pub last_ack: Option<Value>,
}

impl CommBusAtcReader {
    pub fn new() -> Self {
        CommBusAtcReader { stale_after: 5.0, ..Default::default() }
    }

    fn reject(&mut self, e: &str) -> bool {
        self.rejected += 1;
        self.error = Some(format!("payload:{e}"));
        false
    }

    /// Feed one complete message. True when it replaced the current snapshot.
    pub fn ingest(&mut self, raw: &[u8], now: f64) -> bool {
        let p = match parse_payload(raw) {
            Ok(p) => p,
            Err(e) => return self.reject(e),
        };
        if p["kind"] == "choose_ack" {
            self.last_ack = Some(p);
            return false;
        }
        let session = p["session"].as_str().unwrap_or_default();
        let seq = p["seq"].as_u64().unwrap_or_default();
        if self.snap.as_ref().is_some_and(|c| c.session == session && seq <= c.seq) {
            self.stale_dropped += 1; // duplicate or out of order within one JS session
            return false;
        }
        let options = p["options"]
            .as_array()
            .into_iter()
            .flatten()
            .filter(|o| o["active"] == json!(true))
            .filter_map(|o| {
                let text = o["text"].as_str().filter(|t| !t.is_empty())?;
                Some(AtcOption::new(o["menu_number"].as_u64()? as u32, text))
            })
            .collect();
        self.snap = Some(AtcSnapshot {
            session: session.to_string(),
            seq,
            prompt: p["prompt"].as_str().unwrap_or_default().to_string(),
            options,
            radio_on: p["radio_on"].as_bool(),
            message_playing: p["message_playing"].as_bool(),
            atis: p["atis"].as_str().unwrap_or_default().to_string(),
            received_at: now,
        });
        self.accepted += 1;
        self.error = None;
        true
    }

    pub fn ingest_fragment(&mut self, index: usize, count: usize, data: &[u8], now: f64) -> bool {
        match self.asm.add(index, count, data) {
            Err(e) => self.reject(e),
            Ok(None) => false,
            Ok(Some(whole)) => self.ingest(&whole, now),
        }
    }

    pub fn snapshot(&self) -> Option<&AtcSnapshot> {
        self.snap.as_ref()
    }

    pub fn fresh(&self, now: f64) -> bool {
        self.snap.as_ref().is_some_and(|s| now - s.received_at <= self.stale_after)
    }

    /// Fresh options, or `None` when the caller should use its fallback reader (OCR).
    pub fn options(&self, now: f64) -> Option<Vec<AtcOption>> {
        self.snap.as_ref().filter(|_| self.fresh(now)).map(|s| s.options.clone())
    }

    pub fn choose(&self, index: u32, now: f64) -> Choice {
        match &self.snap {
            Some(s) if self.fresh(now) => Choice::Panel(json!({ "seq": s.seq, "index": index }).to_string()),
            _ => Choice::Fallback(index),
        }
    }

    pub fn reset(&mut self) {
        self.snap = None;
        self.asm.reset();
    }
}
