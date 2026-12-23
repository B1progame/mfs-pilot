"""Rule-based ATC menu policy and clearance parser (English + German).

HONEST STATUS: the keyword tables are educated guesses at MSFS 2024 menu wording (and its German
localisation). Validate against real menus and extend the tables; matching is fuzzy so small
wording changes survive, but new phrasing needs new keywords.
"""
from __future__ import annotations

import re
from dataclasses import dataclass, field
from enum import Enum
from typing import Iterable, Optional

from ..ui.ocr import normalize, partial_similarity
from .menu import AtcOption


class AtcGoal(str, Enum):
    REQUEST_IFR_CLEARANCE = "request_ifr_clearance"
    REQUEST_VFR_CLEARANCE = "request_vfr_clearance"
    ACK_ATIS = "ack_atis"
    REQUEST_PUSHBACK = "request_pushback"
    REQUEST_TAXI = "request_taxi"
    ACK_TAXI = "ack_taxi"                       # readback / acknowledge taxi instruction
    REQUEST_LINEUP = "request_lineup"           # ready for departure / line up
    REQUEST_TAKEOFF = "request_takeoff"
    ACK_TAKEOFF = "ack_takeoff"
    DEPARTURE_FREQ = "departure_freq"           # contact departure / acknowledge handoff
    REQUEST_FLIGHT_FOLLOWING = "request_flight_following"
    REQUEST_APPROACH = "request_approach"
    REQUEST_LANDING = "request_landing"
    REQUEST_ILS = "request_ils"
    ACK = "ack"                                 # roger / wilco / readback
    EXIT_RUNWAY = "exit_runway"                 # report runway vacated
    TAXI_TO_PARKING = "taxi_to_parking"
    NEAREST_AIRPORT = "nearest_airport"          # the next three are only used by a divert
    CHANGE_DESTINATION = "change_destination"
    DECLARE_EMERGENCY = "declare_emergency"


# goal -> (positive phrases EN+DE, negative phrases that disqualify an option)
KEYWORDS: dict = {
    AtcGoal.REQUEST_IFR_CLEARANCE: (
        ["request ifr clearance", "ifr clearance", "request clearance ifr", "ifr freigabe",
         "ifr streckenfreigabe", "streckenfreigabe anfordern", "ifr flugplan freigabe"],
        ["cancel", "stornieren"]),
    AtcGoal.REQUEST_VFR_CLEARANCE: (
        ["request vfr clearance", "vfr clearance", "request departure information", "vfr freigabe",
         "vfr abflug anfordern", "abflugfreigabe vfr"],
        ["cancel", "stornieren"]),
    AtcGoal.ACK_ATIS: (
        ["acknowledge atis", "atis information", "have information", "received atis", "atis received",
         "atis bestatigen", "atis erhalten", "information erhalten", "atis empfangen"],
        []),
    AtcGoal.REQUEST_PUSHBACK: (
        ["request pushback", "pushback", "push back", "request push", "pushback anfordern",
         "zuruckschieben", "rollfreigabe zuruckschieben"],
        ["cancel", "stornieren"]),
    AtcGoal.REQUEST_TAXI: (
        ["request taxi", "ready to taxi", "request taxi clearance", "rollen anfordern",
         "rollfreigabe anfordern", "rollerlaubnis", "zum rollen bereit", "taxi anfordern"],
        ["parking", "gate", "ramp", "apron", "parkposition", "abstellposition", "vorfeld"]),
    AtcGoal.ACK_TAXI: (
        ["readback taxi", "taxi to runway", "hold short", "taxi via", "read back", "readback",
         "roger", "wilco", "taxi bestatigen", "rollen bestatigen", "wiederholen", "verstanden"],
        ["request", "anfordern"]),
    AtcGoal.REQUEST_LINEUP: (
        ["line up and wait", "ready for departure", "request line up", "lineup", "line up",
         "ready for takeoff", "bereit zum abflug", "einrollen und warten", "abflugbereit",
         "auf der bahn warten"],
        ["cancel"]),
    AtcGoal.REQUEST_TAKEOFF: (
        ["request takeoff", "request take off", "request takeoff clearance", "ready for takeoff",
         "ready for departure", "request departure", "startfreigabe anfordern", "start anfordern",
         "startfreigabe", "bereit zum start"],
        ["cancel", "stornieren"]),
    AtcGoal.ACK_TAKEOFF: (
        ["cleared for takeoff", "cleared for take off", "wilco", "readback takeoff", "roger",
         "startfreigabe bestatigen", "zum start freigegeben", "verstanden"],
        ["request", "anfordern"]),
    AtcGoal.DEPARTURE_FREQ: (
        ["contact departure", "switch to departure", "departure frequency", "contact tower",
         "frequency change", "request departure frequency", "departure kontaktieren",
         "abflugfrequenz", "frequenzwechsel", "kontakt departure"],
        []),
    AtcGoal.REQUEST_FLIGHT_FOLLOWING: (
        ["request flight following", "flight following", "vfr flight following", "request radar service",
         "flugverfolgung", "radarbetreuung anfordern", "flugverkehrsdienst anfordern", "radar service"],
        ["cancel", "stornieren", "terminate", "beenden"]),
    AtcGoal.REQUEST_APPROACH: (
        ["request approach", "request approach clearance", "request vectors", "request descent",
         "anflug anfordern", "anflugfreigabe", "anflugverfahren anfordern", "sinkflug anfordern",
         "request visual approach"],
        ["cancel", "stornieren"]),
    AtcGoal.REQUEST_LANDING: (
        ["request landing", "request landing clearance", "inbound for landing", "request full stop",
         "full stop", "landefreigabe anfordern", "landung anfordern", "landeerlaubnis", "landefreigabe",
         "request touch and go"],
        ["cancel", "stornieren", "touch and go"]),
    AtcGoal.REQUEST_ILS: (
        ["request ils approach", "request ils", "ils approach", "ils anflug", "ils anflug anfordern",
         "request ils runway"],
        ["cancel", "stornieren"]),
    AtcGoal.ACK: (
        ["roger", "wilco", "readback", "read back", "acknowledge", "affirm", "verstanden",
         "wiederholen", "bestatigen", "bestatigung", "ok", "understood", "copy"],
        ["say again", "unable", "negative", "nochmal", "wiederholen sie"]),
    AtcGoal.EXIT_RUNWAY: (
        ["runway vacated", "report runway vacated", "clear of runway", "vacated runway", "runway clear",
         "bahn verlassen", "bahn frei", "piste verlassen", "startbahn verlassen", "landebahn verlassen"],
        []),
    AtcGoal.TAXI_TO_PARKING: (
        ["taxi to parking", "request taxi to parking", "taxi to gate", "taxi to ramp", "request parking",
         "request taxi to gate", "rollen zur parkposition", "zur parkposition rollen",
         "rollen zum gate", "parkposition anfordern", "zum vorfeld rollen", "request taxi to apron"],
        ["cancel", "stornieren"]),
    AtcGoal.NEAREST_AIRPORT: (
        ["nearest airport", "nearest airports", "request nearest airport", "nachster flughafen",
         "nachstgelegener flughafen", "nachstgelegenen flughafen", "flughafen in der nahe"],
        []),
    AtcGoal.CHANGE_DESTINATION: (
        ["change destination", "change destination airport", "request new destination", "divert to",
         "request diversion", "ziel andern", "zielflughafen andern", "ausweichflughafen"],
        ["cancel", "stornieren"]),
    AtcGoal.DECLARE_EMERGENCY: (
        ["declare emergency", "declare an emergency", "declaring emergency", "mayday", "notfall erklaren",
         "notfall melden", "luftnotlage erklaren", "luftnotlage melden"],
        ["cancel", "aufheben", "beenden"]),
}

# when a goal is not directly available, these may be taken instead (in order)
FALLBACK_GOALS: dict = {
    AtcGoal.REQUEST_LINEUP: [AtcGoal.REQUEST_TAKEOFF],
    AtcGoal.ACK_TAXI: [AtcGoal.ACK],
    AtcGoal.ACK_TAKEOFF: [AtcGoal.ACK],
    AtcGoal.REQUEST_LANDING: [AtcGoal.REQUEST_ILS],
}

#: natural priority order for an autonomous flight (used by choose_any when several goals are open)
PRIORITY: list = [
    AtcGoal.ACK_TAKEOFF, AtcGoal.ACK_TAXI, AtcGoal.ACK, AtcGoal.EXIT_RUNWAY, AtcGoal.ACK_ATIS,
    AtcGoal.REQUEST_IFR_CLEARANCE, AtcGoal.REQUEST_VFR_CLEARANCE, AtcGoal.REQUEST_PUSHBACK,
    AtcGoal.REQUEST_TAXI, AtcGoal.REQUEST_LINEUP, AtcGoal.REQUEST_TAKEOFF, AtcGoal.DEPARTURE_FREQ,
    AtcGoal.REQUEST_FLIGHT_FOLLOWING, AtcGoal.REQUEST_APPROACH, AtcGoal.REQUEST_ILS,
    AtcGoal.REQUEST_LANDING, AtcGoal.TAXI_TO_PARKING,
]

MATCH_THRESHOLD = 0.82


def score_option(text: str, goal: AtcGoal) -> float:
    """0..1 how well option text fits the goal (0 if a negative phrase is present)."""
    pos, neg = KEYWORDS[goal]
    nt = normalize(text)
    for n in neg:
        if partial_similarity(n, nt) >= 0.9:
            return 0.0
    best = 0.0
    for p in pos:
        s = partial_similarity(p, nt)
        if s >= 1.0:
            # exact: prefer the more specific (longer) phrase and tighter options
            s = 1.0 + min(len(p), 30) / 300.0 - min(len(nt), 80) / 4000.0
        best = max(best, s)
    return best


def choose_option(options: list, goal: AtcGoal, fallback: bool = True) -> Optional[int]:
    """Return the menu index (AtcOption.index) best matching ``goal`` or None if nothing fits."""
    goals = [goal] + (FALLBACK_GOALS.get(goal, []) if fallback else [])
    for g in goals:
        best, best_s = None, 0.0
        for o in options:
            s = score_option(o.text, g)
            if s >= MATCH_THRESHOLD and (s > best_s + 1e-9):
                best, best_s = o, s
        if best is not None:
            return best.index
    return None


def choose_any(options: list, goals: Iterable = PRIORITY) -> Optional[tuple]:
    """First goal (in priority order) with a matching option. Returns (goal, index) or None."""
    for g in goals:
        idx = choose_option(options, g, fallback=False)
        if idx is not None:
            return g, idx
    return None


# ---------------------------------------------------------------------------------------------
# Clearance parser
# ---------------------------------------------------------------------------------------------
NATO = {"alpha": "A", "alfa": "A", "bravo": "B", "charlie": "C", "delta": "D", "echo": "E", "foxtrot": "F",
        "golf": "G", "hotel": "H", "india": "I", "juliet": "J", "juliett": "J", "kilo": "K", "lima": "L",
        "mike": "M", "november": "N", "oscar": "O", "papa": "P", "quebec": "Q", "romeo": "R",
        "sierra": "S", "tango": "T", "uniform": "U", "victor": "V", "whiskey": "W", "xray": "X",
        "x-ray": "X", "yankee": "Y", "zulu": "Z"}
DIGIT_WORDS = {"zero": "0", "one": "1", "two": "2", "three": "3", "tree": "3", "four": "4", "five": "5",
               "fife": "5", "six": "6", "seven": "7", "eight": "8", "nine": "9", "niner": "9",
               "null": "0", "eins": "1", "zwei": "2", "drei": "3", "vier": "4", "funf": "5",
               "sechs": "6", "sieben": "7", "acht": "8", "neun": "9"}
SIDE_WORDS = {"left": "L", "right": "R", "center": "C", "centre": "C", "links": "L", "rechts": "R",
              "mitte": "C"}


@dataclass
class ParsedClearance:
    runway: Optional[str] = None
    taxiways: list = field(default_factory=list)
    hold_short: bool = False
    hold_short_target: Optional[str] = None      # e.g. runway ident or taxiway to hold short of
    altitude_ft: Optional[int] = None
    flight_level: Optional[int] = None
    squawk: Optional[str] = None
    frequency_mhz: Optional[float] = None
    heading: Optional[int] = None
    cleared_takeoff: bool = False
    cleared_land: bool = False
    line_up_wait: bool = False
    raw: str = ""

    @property
    def target_altitude_ft(self) -> Optional[int]:
        if self.altitude_ft is not None:
            return self.altitude_ft
        return self.flight_level * 100 if self.flight_level is not None else None


def _words_to_digits(text: str) -> str:
    """'runway two six left' -> 'runway 26L'; also 'squawk four five two one' -> '4521'."""
    toks = re.findall(r"[\w.,\-]+", normalize(text).replace("-", " "))
    out: list = []
    i = 0
    while i < len(toks):
        t = toks[i]
        if t in DIGIT_WORDS:
            j, digs = i, ""
            while j < len(toks) and toks[j] in DIGIT_WORDS:
                digs += DIGIT_WORDS[toks[j]]
                j += 1
            out.append(digs)
            i = j
            continue
        out.append(t)
        i += 1
    # join side words onto a preceding runway number
    merged: list = []
    for t in out:
        if t in SIDE_WORDS and merged and re.fullmatch(r"\d{1,2}", merged[-1]):
            merged[-1] = merged[-1] + SIDE_WORDS[t]
        else:
            merged.append(t)
    return " ".join(merged)


_RWY = re.compile(r"\b(?:runway|rwy|startbahn|landebahn|piste|bahn)\s+(\d{1,2}\s?[lrc]?)\b", re.I)
_TWY_TOKEN = re.compile(r"^(?:[a-z]\d{0,2}|alpha|alfa|bravo|charlie|delta|echo|foxtrot|golf|hotel|india|"
                        r"juliet|juliett|kilo|lima|mike|november|oscar|papa|quebec|romeo|sierra|tango|"
                        r"uniform|victor|whiskey|xray|yankee|zulu)$", re.I)
_STOP = {"hold", "and", "then", "runway", "rwy", "contact", "cross", "via", "to", "short", "wait",
         "line", "cleared", "und", "dann", "halten", "bahn", "startbahn", "queren", "kontaktieren"}


def parse_clearance(text: str) -> ParsedClearance:
    """Extract runway/taxiways/altitude/squawk/frequency from clearance text (EN or DE).

    e.g. 'Taxi to runway 26L via A, B, hold short of runway 26L'."""
    raw = text or ""
    low = raw.lower()
    res = ParsedClearance(raw=raw)
    norm = _words_to_digits(raw)
    ntext = norm

    m = _RWY.search(ntext)
    if m:
        res.runway = m.group(1).replace(" ", "").upper()

    # taxiways
    for tm in re.finditer(r"\b(?:via|uber|ueber)\s+([^.;]*)", ntext, re.I):
        seg = tm.group(1)
        toks = [t.strip().lower() for t in re.split(r"[,\s]+", seg) if t.strip()]
        k = 0
        while k < len(toks):
            tl = toks[k]
            k += 1
            if tl in _STOP:
                break
            if _TWY_TOKEN.match(tl):
                name = NATO.get(tl, tl.upper())
                if tl in NATO and k < len(toks) and re.fullmatch(r"\d{1,2}", toks[k]):
                    name += toks[k]
                    k += 1
                res.taxiways.append(name)
        if res.taxiways:
            break

    hm = re.search(r"\b(?:hold short|halten sie vor|halten vor|warten vor)(?: of| von)?\s*([^.;]*)", ntext, re.I)
    if hm:
        res.hold_short = True
        tail = hm.group(1)
        rm = re.search(r"(?:runway|rwy|startbahn|landebahn|piste|bahn)\s+(\d{1,2}[lrc]?)", tail, re.I)
        if rm:
            res.hold_short_target = rm.group(1).upper()
        else:
            for tok in re.split(r"[,\s]+", tail):
                if _TWY_TOKEN.match(tok.lower()):
                    res.hold_short_target = NATO.get(tok.lower(), tok.upper())
                    break

    fm = re.search(r"\b(?:flight level|fl|flugflache)\s*(\d{2,3})\b", ntext, re.I)
    if fm:
        res.flight_level = int(fm.group(1))
    am = re.search(r"\b(?:maintain|climb(?: and maintain)?|descend(?: and maintain)?|altitude|"
                   r"hohe|steigen auf|sinken auf|auf)\s+(?:to\s+)?(\d{1,2}[,.]?\d{3})\s*(?:ft|feet|fuss)?\b", ntext, re.I)
    if am:
        res.altitude_ft = int(re.sub(r"[,.]", "", am.group(1)))
    else:
        am = re.search(r"\b(\d{1,2}[,.]?\d{3})\s*(?:ft|feet|fuss)\b", ntext, re.I)
        if am:
            res.altitude_ft = int(re.sub(r"[,.]", "", am.group(1)))

    sm = re.search(r"\b(?:squawk|transponder(?: code)?|transponder code|code)\s*(?:is|auf)?\s*([0-7]{4})\b", ntext, re.I)
    if sm:
        res.squawk = sm.group(1)

    frm = re.search(r"\b(1[0-3]\d)[.,](\d{1,3})\b", ntext)
    if frm:
        res.frequency_mhz = float(f"{frm.group(1)}.{frm.group(2)}")

    hdm = re.search(r"\b(?:heading|fly heading|kurs|steuerkurs)\s+(\d{2,3})\b", ntext, re.I)
    if hdm:
        res.heading = int(hdm.group(1)) % 360

    res.cleared_takeoff = bool(re.search(r"cleared for (?:take ?off|departure)|startfreigabe erteilt|zum start freigegeben", low))
    res.cleared_land = bool(re.search(r"cleared to land|cleared for (?:the )?(?:ils|visual|approach)|landefreigabe erteilt|zur landung freigegeben", low))
    res.line_up_wait = bool(re.search(r"line up and wait|einrollen und warten", low))
    return res
