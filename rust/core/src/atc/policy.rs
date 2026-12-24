//! Rule-based ATC menu policy and clearance parser, English and German (Python: atc/policy.py).
//! The keyword tables are guesses at the menu wording, generated from the Python tables.

use std::sync::LazyLock;

use regex::Regex;

use super::menu::AtcOption;
use crate::ui::ocr::{normalize, partial_similarity};

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum AtcGoal {
    RequestIfrClearance,
    RequestVfrClearance,
    AckAtis,
    RequestPushback,
    RequestTaxi,
    AckTaxi,
    RequestLineup,
    RequestTakeoff,
    AckTakeoff,
    DepartureFreq,
    RequestFlightFollowing,
    RequestApproach,
    RequestLanding,
    RequestIls,
    Ack,
    ExitRunway,
    TaxiToParking,
    NearestAirport,
    ChangeDestination,
    DeclareEmergency,
}

impl AtcGoal {
    pub const ALL: [AtcGoal; 20] = [
        AtcGoal::RequestIfrClearance,
        AtcGoal::RequestVfrClearance,
        AtcGoal::AckAtis,
        AtcGoal::RequestPushback,
        AtcGoal::RequestTaxi,
        AtcGoal::AckTaxi,
        AtcGoal::RequestLineup,
        AtcGoal::RequestTakeoff,
        AtcGoal::AckTakeoff,
        AtcGoal::DepartureFreq,
        AtcGoal::RequestFlightFollowing,
        AtcGoal::RequestApproach,
        AtcGoal::RequestLanding,
        AtcGoal::RequestIls,
        AtcGoal::Ack,
        AtcGoal::ExitRunway,
        AtcGoal::TaxiToParking,
        AtcGoal::NearestAirport,
        AtcGoal::ChangeDestination,
        AtcGoal::DeclareEmergency,
    ];

    /// The Python enum value.
    pub fn name(self) -> &'static str {
        match self {
            AtcGoal::RequestIfrClearance => "request_ifr_clearance",
            AtcGoal::RequestVfrClearance => "request_vfr_clearance",
            AtcGoal::AckAtis => "ack_atis",
            AtcGoal::RequestPushback => "request_pushback",
            AtcGoal::RequestTaxi => "request_taxi",
            AtcGoal::AckTaxi => "ack_taxi",
            AtcGoal::RequestLineup => "request_lineup",
            AtcGoal::RequestTakeoff => "request_takeoff",
            AtcGoal::AckTakeoff => "ack_takeoff",
            AtcGoal::DepartureFreq => "departure_freq",
            AtcGoal::RequestFlightFollowing => "request_flight_following",
            AtcGoal::RequestApproach => "request_approach",
            AtcGoal::RequestLanding => "request_landing",
            AtcGoal::RequestIls => "request_ils",
            AtcGoal::Ack => "ack",
            AtcGoal::ExitRunway => "exit_runway",
            AtcGoal::TaxiToParking => "taxi_to_parking",
            AtcGoal::NearestAirport => "nearest_airport",
            AtcGoal::ChangeDestination => "change_destination",
            AtcGoal::DeclareEmergency => "declare_emergency",
        }
    }

    /// Positive phrases and phrases that disqualify an option.
    pub fn keywords(self) -> (&'static [&'static str], &'static [&'static str]) {
        match self {
            AtcGoal::RequestIfrClearance => (
                &["request ifr clearance", "ifr clearance", "request clearance ifr", "ifr freigabe", "ifr streckenfreigabe", "streckenfreigabe anfordern", "ifr flugplan freigabe"],
                &["cancel", "stornieren"],
            ),
            AtcGoal::RequestVfrClearance => (
                &["request vfr clearance", "vfr clearance", "request departure information", "vfr freigabe", "vfr abflug anfordern", "abflugfreigabe vfr"],
                &["cancel", "stornieren"],
            ),
            AtcGoal::AckAtis => (
                &["acknowledge atis", "atis information", "have information", "received atis", "atis received", "atis bestatigen", "atis erhalten", "information erhalten", "atis empfangen"],
                &[],
            ),
            AtcGoal::RequestPushback => (
                &["request pushback", "pushback", "push back", "request push", "pushback anfordern", "zuruckschieben", "rollfreigabe zuruckschieben"],
                &["cancel", "stornieren"],
            ),
            AtcGoal::RequestTaxi => (
                &["request taxi", "ready to taxi", "request taxi clearance", "rollen anfordern", "rollfreigabe anfordern", "rollerlaubnis", "zum rollen bereit", "taxi anfordern"],
                &["parking", "gate", "ramp", "apron", "parkposition", "abstellposition", "vorfeld"],
            ),
            AtcGoal::AckTaxi => (
                &["readback taxi", "taxi to runway", "hold short", "taxi via", "read back", "readback", "roger", "wilco", "taxi bestatigen", "rollen bestatigen", "wiederholen", "verstanden"],
                &["request", "anfordern"],
            ),
            AtcGoal::RequestLineup => (
                &["line up and wait", "ready for departure", "request line up", "lineup", "line up", "ready for takeoff", "bereit zum abflug", "einrollen und warten", "abflugbereit", "auf der bahn warten"],
                &["cancel"],
            ),
            AtcGoal::RequestTakeoff => (
                &["request takeoff", "request take off", "request takeoff clearance", "ready for takeoff", "ready for departure", "request departure", "startfreigabe anfordern", "start anfordern", "startfreigabe", "bereit zum start"],
                &["cancel", "stornieren"],
            ),
            AtcGoal::AckTakeoff => (
                &["cleared for takeoff", "cleared for take off", "wilco", "readback takeoff", "roger", "startfreigabe bestatigen", "zum start freigegeben", "verstanden"],
                &["request", "anfordern"],
            ),
            AtcGoal::DepartureFreq => (
                &["contact departure", "switch to departure", "departure frequency", "contact tower", "frequency change", "request departure frequency", "departure kontaktieren", "abflugfrequenz", "frequenzwechsel", "kontakt departure"],
                &[],
            ),
            AtcGoal::RequestFlightFollowing => (
                &["request flight following", "flight following", "vfr flight following", "request radar service", "flugverfolgung", "radarbetreuung anfordern", "flugverkehrsdienst anfordern", "radar service"],
                &["cancel", "stornieren", "terminate", "beenden"],
            ),
            AtcGoal::RequestApproach => (
                &["request approach", "request approach clearance", "request vectors", "request descent", "anflug anfordern", "anflugfreigabe", "anflugverfahren anfordern", "sinkflug anfordern", "request visual approach"],
                &["cancel", "stornieren"],
            ),
            AtcGoal::RequestLanding => (
                &["request landing", "request landing clearance", "inbound for landing", "request full stop", "full stop", "landefreigabe anfordern", "landung anfordern", "landeerlaubnis", "landefreigabe", "request touch and go"],
                &["cancel", "stornieren", "touch and go"],
            ),
            AtcGoal::RequestIls => (
                &["request ils approach", "request ils", "ils approach", "ils anflug", "ils anflug anfordern", "request ils runway"],
                &["cancel", "stornieren"],
            ),
            AtcGoal::Ack => (
                &["roger", "wilco", "readback", "read back", "acknowledge", "affirm", "verstanden", "wiederholen", "bestatigen", "bestatigung", "ok", "understood", "copy"],
                &["say again", "unable", "negative", "nochmal", "wiederholen sie"],
            ),
            AtcGoal::ExitRunway => (
                &["runway vacated", "report runway vacated", "clear of runway", "vacated runway", "runway clear", "bahn verlassen", "bahn frei", "piste verlassen", "startbahn verlassen", "landebahn verlassen"],
                &[],
            ),
            AtcGoal::TaxiToParking => (
                &["taxi to parking", "request taxi to parking", "taxi to gate", "taxi to ramp", "request parking", "request taxi to gate", "rollen zur parkposition", "zur parkposition rollen", "rollen zum gate", "parkposition anfordern", "zum vorfeld rollen", "request taxi to apron"],
                &["cancel", "stornieren"],
            ),
            AtcGoal::NearestAirport => (
                &["nearest airport", "nearest airports", "request nearest airport", "nachster flughafen", "nachstgelegener flughafen", "nachstgelegenen flughafen", "flughafen in der nahe"],
                &[],
            ),
            AtcGoal::ChangeDestination => (
                &["change destination", "change destination airport", "request new destination", "divert to", "request diversion", "ziel andern", "zielflughafen andern", "ausweichflughafen"],
                &["cancel", "stornieren"],
            ),
            AtcGoal::DeclareEmergency => (
                &["declare emergency", "declare an emergency", "declaring emergency", "mayday", "notfall erklaren", "notfall melden", "luftnotlage erklaren", "luftnotlage melden"],
                &["cancel", "aufheben", "beenden"],
            ),
        }
    }

    /// Goals that may be taken when this one is not offered.
    pub fn fallbacks(self) -> &'static [AtcGoal] {
        match self {
            AtcGoal::RequestLineup => &[AtcGoal::RequestTakeoff],
            AtcGoal::AckTaxi => &[AtcGoal::Ack],
            AtcGoal::AckTakeoff => &[AtcGoal::Ack],
            AtcGoal::RequestLanding => &[AtcGoal::RequestIls],
            _ => &[],
        }
    }
}

/// Priority order for an autonomous flight.
pub const PRIORITY: [AtcGoal; 17] = [
    AtcGoal::AckTakeoff,
    AtcGoal::AckTaxi,
    AtcGoal::Ack,
    AtcGoal::ExitRunway,
    AtcGoal::AckAtis,
    AtcGoal::RequestIfrClearance,
    AtcGoal::RequestVfrClearance,
    AtcGoal::RequestPushback,
    AtcGoal::RequestTaxi,
    AtcGoal::RequestLineup,
    AtcGoal::RequestTakeoff,
    AtcGoal::DepartureFreq,
    AtcGoal::RequestFlightFollowing,
    AtcGoal::RequestApproach,
    AtcGoal::RequestIls,
    AtcGoal::RequestLanding,
    AtcGoal::TaxiToParking,
];

const NATO: [(&str, &str); 29] = [
    ("alpha", "A"),
    ("alfa", "A"),
    ("bravo", "B"),
    ("charlie", "C"),
    ("delta", "D"),
    ("echo", "E"),
    ("foxtrot", "F"),
    ("golf", "G"),
    ("hotel", "H"),
    ("india", "I"),
    ("juliet", "J"),
    ("juliett", "J"),
    ("kilo", "K"),
    ("lima", "L"),
    ("mike", "M"),
    ("november", "N"),
    ("oscar", "O"),
    ("papa", "P"),
    ("quebec", "Q"),
    ("romeo", "R"),
    ("sierra", "S"),
    ("tango", "T"),
    ("uniform", "U"),
    ("victor", "V"),
    ("whiskey", "W"),
    ("xray", "X"),
    ("x-ray", "X"),
    ("yankee", "Y"),
    ("zulu", "Z"),
];

const DIGIT_WORDS: [(&str, &str); 23] = [
    ("zero", "0"),
    ("one", "1"),
    ("two", "2"),
    ("three", "3"),
    ("tree", "3"),
    ("four", "4"),
    ("five", "5"),
    ("fife", "5"),
    ("six", "6"),
    ("seven", "7"),
    ("eight", "8"),
    ("nine", "9"),
    ("niner", "9"),
    ("null", "0"),
    ("eins", "1"),
    ("zwei", "2"),
    ("drei", "3"),
    ("vier", "4"),
    ("funf", "5"),
    ("sechs", "6"),
    ("sieben", "7"),
    ("acht", "8"),
    ("neun", "9"),
];

const SIDE_WORDS: [(&str, &str); 7] = [
    ("left", "L"),
    ("right", "R"),
    ("center", "C"),
    ("centre", "C"),
    ("links", "L"),
    ("rechts", "R"),
    ("mitte", "C"),
];

const STOP: [&str; 20] = ["and", "bahn", "cleared", "contact", "cross", "dann", "halten", "hold", "kontaktieren", "line", "queren", "runway", "rwy", "short", "startbahn", "then", "to", "und", "via", "wait"];

pub const MATCH_THRESHOLD: f64 = 0.82;

/// The goals a flight phase may ask for (`pilot.MenuAtc.GOALS` in Python).
pub fn goals_for(phase: &str) -> &'static [AtcGoal] {
    use AtcGoal::*;
    match phase {
        "clearance" => &[RequestIfrClearance, RequestVfrClearance, AckAtis],
        "taxi" => &[RequestTaxi, AckTaxi],
        "lineup" => &[RequestLineup, RequestTakeoff],
        "takeoff" => &[RequestTakeoff, AckTakeoff],
        "approach" => &[RequestApproach, RequestFlightFollowing],
        "landing" => &[RequestLanding, RequestIls],
        "vacated" => &[ExitRunway],
        "parking" => &[TaxiToParking],
        _ => &[],
    }
}

/// 0..1 how well the option fits the goal (0 if a negative phrase is present).
pub fn score_option(text: &str, goal: AtcGoal) -> f64 {
    let (pos, neg) = goal.keywords();
    let nt = normalize(text);
    if neg.iter().any(|n| partial_similarity(n, &nt) >= 0.9) {
        return 0.0;
    }
    let mut best = 0.0f64;
    for p in pos {
        let mut s = partial_similarity(p, &nt);
        if s >= 1.0 {
            // exact: prefer the more specific (longer) phrase and tighter options
            s = 1.0 + p.chars().count().min(30) as f64 / 300.0 - nt.chars().count().min(80) as f64 / 4000.0;
        }
        best = best.max(s);
    }
    best
}

/// Menu index best matching `goal`.
pub fn choose_option(options: &[AtcOption], goal: AtcGoal, fallback: bool) -> Option<u32> {
    let extra: &[AtcGoal] = if fallback { goal.fallbacks() } else { &[] };
    for &g in std::iter::once(&goal).chain(extra) {
        let (mut best, mut best_s) = (None, 0.0);
        for o in options {
            let s = score_option(&o.text, g);
            if s >= MATCH_THRESHOLD && s > best_s + 1e-9 {
                (best, best_s) = (Some(o.index), s);
            }
        }
        if best.is_some() {
            return best;
        }
    }
    None
}

/// First goal in order with a matching option.
pub fn choose_any(options: &[AtcOption], goals: &[AtcGoal]) -> Option<(AtcGoal, u32)> {
    goals.iter().find_map(|&g| choose_option(options, g, false).map(|i| (g, i)))
}

#[derive(Clone, Debug, Default, PartialEq)]
pub struct ParsedClearance {
    pub runway: Option<String>,
    pub taxiways: Vec<String>,
    pub hold_short: bool,
    /// Runway ident or taxiway to hold short of.
    pub hold_short_target: Option<String>,
    pub altitude_ft: Option<i64>,
    pub flight_level: Option<i64>,
    pub squawk: Option<String>,
    pub frequency_mhz: Option<f64>,
    pub heading: Option<i64>,
    pub cleared_takeoff: bool,
    pub cleared_land: bool,
    pub line_up_wait: bool,
    pub raw: String,
}

impl ParsedClearance {
    pub fn target_altitude_ft(&self) -> Option<i64> {
        self.altitude_ft.or(self.flight_level.map(|f| f * 100))
    }
}

fn lookup(table: &[(&str, &'static str)], key: &str) -> Option<&'static str> {
    table.iter().find(|(k, _)| *k == key).map(|(_, v)| *v)
}

macro_rules! re {
    ($name:ident, $pattern:expr) => {
        static $name: LazyLock<Regex> = LazyLock::new(|| Regex::new($pattern).unwrap());
    };
}

re!(TOKEN, r"[\w.,\-]+");
re!(SHORT_NUMBER, r"^\d{1,2}$");
re!(RWY, r"(?i)\b(?:runway|rwy|startbahn|landebahn|piste|bahn)\s+(\d{1,2}\s?[lrc]?)\b");
re!(TWY_TOKEN, r"(?i)^(?:[a-z]\d{0,2}|alpha|alfa|bravo|charlie|delta|echo|foxtrot|golf|hotel|india|juliet|juliett|kilo|lima|mike|november|oscar|papa|quebec|romeo|sierra|tango|uniform|victor|whiskey|xray|yankee|zulu)$");
re!(VIA, r"(?i)\b(?:via|uber|ueber)\s+([^.;]*)");
re!(SPLIT, r"[,\s]+");
re!(HOLD, r"(?i)\b(?:hold short|halten sie vor|halten vor|warten vor)(?: of| von)?\s*([^.;]*)");
re!(HOLD_RWY, r"(?i)(?:runway|rwy|startbahn|landebahn|piste|bahn)\s+(\d{1,2}[lrc]?)");
re!(LEVEL, r"(?i)\b(?:flight level|fl|flugflache)\s*(\d{2,3})\b");
re!(ALT, r"(?i)\b(?:maintain|climb(?: and maintain)?|descend(?: and maintain)?|altitude|hohe|steigen auf|sinken auf|auf)\s+(?:to\s+)?(\d{1,2}[,.]?\d{3})\s*(?:ft|feet|fuss)?\b");
re!(ALT_UNIT, r"(?i)\b(\d{1,2}[,.]?\d{3})\s*(?:ft|feet|fuss)\b");
re!(SQUAWK, r"(?i)\b(?:squawk|transponder(?: code)?|transponder code|code)\s*(?:is|auf)?\s*([0-7]{4})\b");
re!(FREQ, r"\b(1[0-3]\d)[.,](\d{1,3})\b");
re!(HEADING, r"(?i)\b(?:heading|fly heading|kurs|steuerkurs)\s+(\d{2,3})\b");
re!(TAKEOFF, r"cleared for (?:take ?off|departure)|startfreigabe erteilt|zum start freigegeben");
re!(LAND, r"cleared to land|cleared for (?:the )?(?:ils|visual|approach)|landefreigabe erteilt|zur landung freigegeben");
re!(LINE_UP, r"line up and wait|einrollen und warten");

/// "runway two six left" -> "runway 26L"; "squawk four five two one" -> "squawk 4521".
fn words_to_digits(text: &str) -> String {
    let norm = normalize(text).replace('-', " ");
    let toks: Vec<&str> = TOKEN.find_iter(&norm).map(|m| m.as_str()).collect();
    let mut out: Vec<String> = Vec::new();
    let mut i = 0;
    while i < toks.len() {
        if lookup(&DIGIT_WORDS, toks[i]).is_some() {
            let mut digits = String::new();
            while let Some(d) = toks.get(i).and_then(|t| lookup(&DIGIT_WORDS, t)) {
                digits.push_str(d);
                i += 1;
            }
            out.push(digits);
        } else {
            out.push(toks[i].to_string());
            i += 1;
        }
    }
    // join side words onto a preceding runway number
    let mut merged: Vec<String> = Vec::new();
    for t in out {
        match (lookup(&SIDE_WORDS, &t), merged.last_mut()) {
            (Some(side), Some(last)) if SHORT_NUMBER.is_match(last) => last.push_str(side),
            _ => merged.push(t),
        }
    }
    merged.join(" ")
}

fn taxiway_name(token: &str) -> String {
    lookup(&NATO, &token.to_lowercase()).map(str::to_string).unwrap_or_else(|| token.to_uppercase())
}

/// Runway, taxiways, altitude, squawk, frequency, heading from clearance text (EN or DE).
pub fn parse_clearance(text: &str) -> ParsedClearance {
    let low = text.to_lowercase();
    let mut res = ParsedClearance { raw: text.to_string(), ..Default::default() };
    let n = words_to_digits(text);
    let first = |re: &Regex| re.captures(&n).map(|c| c[1].to_string());
    let number = |s: String| s.replace([',', '.'], "").parse::<i64>().ok();

    res.runway = first(&RWY).map(|r| r.replace(' ', "").to_uppercase());

    for via in VIA.captures_iter(&n) {
        let toks: Vec<String> =
            SPLIT.split(&via[1]).map(|t| t.trim().to_lowercase()).filter(|t| !t.is_empty()).collect();
        let mut k = 0;
        while k < toks.len() {
            let t = toks[k].as_str();
            k += 1;
            if STOP.contains(&t) {
                break;
            }
            if TWY_TOKEN.is_match(t) {
                let mut name = taxiway_name(t);
                if lookup(&NATO, t).is_some() && toks.get(k).is_some_and(|x| SHORT_NUMBER.is_match(x)) {
                    name.push_str(&toks[k]);
                    k += 1;
                }
                res.taxiways.push(name);
            }
        }
        if !res.taxiways.is_empty() {
            break;
        }
    }

    if let Some(tail) = first(&HOLD) {
        res.hold_short = true;
        res.hold_short_target = match HOLD_RWY.captures(&tail) {
            Some(c) => Some(c[1].to_uppercase()),
            None => SPLIT.split(&tail).find(|t| TWY_TOKEN.is_match(&t.to_lowercase())).map(taxiway_name),
        };
    }

    res.flight_level = first(&LEVEL).and_then(number);
    res.altitude_ft = first(&ALT).or_else(|| first(&ALT_UNIT)).and_then(number);
    res.squawk = first(&SQUAWK);
    res.frequency_mhz = FREQ.captures(&n).and_then(|c| format!("{}.{}", &c[1], &c[2]).parse().ok());
    res.heading = first(&HEADING).and_then(number).map(|h| h % 360);
    res.cleared_takeoff = TAKEOFF.is_match(&low);
    res.cleared_land = LAND.is_match(&low);
    res.line_up_wait = LINE_UP.is_match(&low);
    res
}
