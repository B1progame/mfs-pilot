"""MSFS 2024 Career / Freelance screen navigation by OCR.

HONEST STATUS: every text anchor and button label below is a GUESS from public descriptions of the
game UI. None has been validated on the real UI. Run with debug_dir set, look at the saved
screenshots + decision JSON, then fix SCREEN_ANCHORS / BUTTONS (English and German) at the top.
"""
from __future__ import annotations

import json
import re
import time
from dataclasses import dataclass, field
from enum import Enum
from pathlib import Path
from typing import Callable, Optional

from ..ui.ocr import OcrItem, find_text, normalize, partial_similarity


class ScreenId(str, Enum):
    UNKNOWN = "unknown"
    MAIN_MENU = "main_menu"
    CAREER_HUB = "career_hub"
    CONTRACT_BOARD = "contract_board"
    CONTRACT_DETAILS = "contract_details"
    LOADING = "loading"
    IN_FLIGHT = "in_flight"
    RESULTS = "results"


# ----- DATA TO FIX AFTER SEEING THE REAL UI ------------------------------------------------------
# screen -> list of anchor phrases (any language). Score = number of anchors found; the screen with
# the most hits (>= MIN_HITS) wins. Order in SCREEN_PRIORITY breaks ties.
SCREEN_ANCHORS: dict = {
    ScreenId.MAIN_MENU: ["career", "free flight", "activities", "marketplace", "world map", "my library",
                         "karriere", "freier flug", "aktivitaten", "marktplatz", "weltkarte", "meine bibliothek"],
    ScreenId.CAREER_HUB: ["freelance", "my career", "pilot profile", "logbook", "company", "aircraft fleet",
                          "career hub", "freiberuflich", "meine karriere", "pilotenprofil", "logbuch",
                          "flottenubersicht"],
    ScreenId.CONTRACT_BOARD: ["available jobs", "job board", "contracts", "freelance jobs", "sort by",
                              "filter", "verfugbare auftrage", "auftragsliste", "auftrage", "sortieren"],
    ScreenId.CONTRACT_DETAILS: ["accept", "ready to fly", "briefing", "payout", "reward", "flight plan",
                                "aircraft required", "annehmen", "flugbereit", "briefing", "auszahlung",
                                "belohnung", "flugplan"],
    ScreenId.LOADING: ["loading", "please wait", "preparing flight", "lade", "bitte warten", "flug wird vorbereitet"],
    ScreenId.IN_FLIGHT: ["mission objectives", "objectives", "ground speed", "atc", "missionsziele",
                         "ziele"],
    ScreenId.RESULTS: ["flight complete", "mission complete", "results", "flight summary", "total earned",
                       "credits earned", "reward", "continue", "return to career", "flug abgeschlossen",
                       "ergebnis", "zusammenfassung", "verdient", "weiter", "zuruck zur karriere"],
}
SCREEN_PRIORITY = [ScreenId.RESULTS, ScreenId.CONTRACT_DETAILS, ScreenId.CONTRACT_BOARD, ScreenId.CAREER_HUB,
                   ScreenId.LOADING, ScreenId.MAIN_MENU, ScreenId.IN_FLIGHT]
MIN_HITS = 2

# logical button -> label variants (EN + DE)
BUTTONS: dict = {
    "career": ["Career", "Karriere"],
    "freelance": ["Freelance", "Freiberuflich"],
    "fly": ["Fly", "Fliegen"],
    "start": ["Start", "Starten"],
    "accept": ["Accept", "Accept Job", "Annehmen", "Auftrag annehmen"],
    "continue": ["Continue", "Weiter", "Fortfahren"],
    "skip": ["Skip", "Uberspringen"],
    "confirm": ["Confirm", "OK", "Bestatigen"],
    "ready_to_fly": ["Ready to Fly", "Flugbereit", "Bereit zum Flug"],
    "fly_now": ["Fly Now", "Jetzt fliegen"],
    "return_to_career": ["Return to Career", "Zuruck zur Karriere", "Back to Career"],
    "back": ["Back", "Zuruck"],
}
# keywords marking a money / reward line on the results screen
REWARD_KEYWORDS = ["total", "reward", "earned", "credits", "payout", "payment", "gesamt", "belohnung",
                   "verdient", "auszahlung", "einnahmen"]
ASSUMED_SPEED_KT = 120.0       # used only to estimate time when a card shows distance but no time
OVERHEAD_MIN = 15.0            # taxi/loading overhead added to estimates


# ----- number parsing ----------------------------------------------------------------------------
def parse_number(s: str, kind: str = "money") -> Optional[float]:
    """Locale-aware number parsing. kind='money': a lone separator followed by exactly 3 digits is a
    thousands separator ('45.230' -> 45230, '1,234' -> 1234). kind='decimal': a lone separator is a
    decimal point ('12.5', '12,5') unless it repeats ('1.234.567')."""
    t = re.sub(r"[\s\u00a0\u202f']", "", s or "")
    t = re.sub(r"[^\d.,]", "", t).strip(".,")
    if not t:
        return None
    dots, commas = t.count("."), t.count(",")
    try:
        if dots and commas:
            dec = "." if t.rfind(".") > t.rfind(",") else ","
            thou = "," if dec == "." else "."
            return float(t.replace(thou, "").replace(dec, "."))
        sep = "." if dots else ("," if commas else "")
        if not sep:
            return float(t)
        count = t.count(sep)
        tail = t.split(sep)[-1]
        if count > 1:
            return float(t.replace(sep, ""))
        if kind == "money":
            if len(tail) == 3:
                return float(t.replace(sep, ""))
            return float(t.replace(sep, "."))
        return float(t.replace(sep, "."))
    except ValueError:
        return None


_NUM = r"\d[\d.,\s\u00a0\u202f']*\d|\d"
_MONEY_RE = re.compile(rf"({_NUM})\s*(?:cr\b|credits?\b|kredits?\b|\u20ac|\$|eur\b)", re.I)
_MONEY_PREFIX_RE = re.compile(rf"(?:\u20ac|\$|cr\.?)\s*({_NUM})", re.I)
_TIME_HM_RE = re.compile(r"(\d{1,2})\s*(?:h|hr|hrs|std|stunden?)\s*(?:(\d{1,2})\s*(?:m|min|mins)?)?", re.I)
_TIME_MIN_RE = re.compile(r"(\d{1,3})\s*(?:min|mins|minutes?|minuten)\b", re.I)
_TIME_CLOCK_RE = re.compile(r"\b(\d{1,2}):(\d{2})\b")
_DIST_RE = re.compile(r"(\d[\d.,]*)\s*(nm|nmi|km|mi|sm)\b", re.I)


def parse_money(text: str) -> Optional[int]:
    """First money amount with a currency tag ('45.230 cr', '1,234,000 credits', '$ 5,000')."""
    m = _MONEY_RE.search(text or "") or _MONEY_PREFIX_RE.search(text or "")
    if not m:
        return None
    v = parse_number(m.group(1), "money")
    return int(round(v)) if v is not None else None


def parse_all_money(text: str) -> list:
    vals = []
    for rx in (_MONEY_RE, _MONEY_PREFIX_RE):
        for m in rx.finditer(text or ""):
            v = parse_number(m.group(1), "money")
            if v is not None:
                vals.append(int(round(v)))
    return vals


def parse_minutes(text: str) -> Optional[float]:
    t = text or ""
    m = _TIME_HM_RE.search(t)
    if m:
        return int(m.group(1)) * 60 + (int(m.group(2)) if m.group(2) else 0)
    m = _TIME_MIN_RE.search(t)
    if m:
        return float(m.group(1))
    m = _TIME_CLOCK_RE.search(t)
    if m:
        return int(m.group(1)) * 60 + int(m.group(2))
    return None


def parse_distance_nm(text: str) -> Optional[float]:
    m = _DIST_RE.search(text or "")
    if not m:
        return None
    v = parse_number(m.group(1), "decimal")
    if v is None:
        return None
    unit = m.group(2).lower()
    return v / 1.852 if unit == "km" else (v / 1.15078 if unit in ("mi", "sm") else v)


# ----- contracts ---------------------------------------------------------------------------------
@dataclass
class ContractCard:
    text: str
    pay: Optional[int] = None
    minutes: Optional[float] = None
    distance_nm: Optional[float] = None
    center: tuple = (0.0, 0.0)          # click point in image pixels
    pay_per_hour: Optional[float] = None
    estimated_time: bool = False


def parse_card(text: str, center: tuple = (0.0, 0.0), speed_kt: float = ASSUMED_SPEED_KT) -> ContractCard:
    card = ContractCard(text=text, center=center)
    money = parse_all_money(text)
    card.pay = max(money) if money else None
    card.minutes = parse_minutes(text)
    card.distance_nm = parse_distance_nm(text)
    minutes = card.minutes
    if minutes is None and card.distance_nm:
        minutes = card.distance_nm / speed_kt * 60.0 + OVERHEAD_MIN
        card.estimated_time = True
    if card.pay and minutes and minutes > 0:
        card.pay_per_hour = card.pay / (minutes / 60.0)
    return card


def cards_from_ocr(items: list) -> list:
    """Group OCR items into cards: every item containing a money value is a card anchor; other items
    are assigned to the nearest anchor (by centre distance, y weighted double). Heuristic; check
    against the real contract list layout."""
    anchors = [i for i in items if parse_money(i.text) is not None]
    if not anchors:
        return []
    groups = {id(a): [a] for a in anchors}
    for it in items:
        if any(it is a for a in anchors):
            continue
        near = min(anchors, key=lambda a: abs(a.cx - it.cx) + 2.0 * abs(a.cy - it.cy))
        groups[id(near)].append(it)
    cards = []
    for a in anchors:
        members = sorted(groups[id(a)], key=lambda i: (i.cy, i.bbox[0]))
        text = " | ".join(m.text for m in members)
        cx = sum(m.cx for m in members) / len(members)
        cy = sum(m.cy for m in members) / len(members)
        cards.append(parse_card(text, (cx, cy)))
    return cards


def rank_contracts(cards_or_items: list) -> list:
    """Best pay-per-hour first. Accepts ContractCards or OcrItems. Cards without a rate go last
    (ordered by raw pay)."""
    if cards_or_items and isinstance(cards_or_items[0], OcrItem):
        cards = cards_from_ocr(cards_or_items)
    else:
        cards = list(cards_or_items)
    return sorted(cards, key=lambda c: (c.pay_per_hour is not None, c.pay_per_hour or 0.0, c.pay or 0), reverse=True)


# ----- reward parsing ----------------------------------------------------------------------------
def parse_reward(items_or_text) -> Optional[int]:
    """Credits earned from the results screen. Prefers a money value on a line with a reward
    keyword; falls back to the largest currency-tagged amount."""
    if isinstance(items_or_text, str):
        lines = items_or_text.splitlines() or [items_or_text]
    else:
        from ..ui.ocr import group_rows
        lines = [t for _, t in group_rows(items_or_text)]
        lines += [i.text for i in items_or_text]
    keyed, anyv = [], []
    for ln in lines:
        vals = parse_all_money(ln)
        if not vals:
            continue
        anyv += vals
        if any(partial_similarity(k, ln) >= 0.9 for k in REWARD_KEYWORDS):
            keyed += vals
    pool = keyed or anyv
    return max(pool) if pool else None


# ----- in-game mission grade (UNVALIDATED: label words and layout are guesses) ------------------
GRADE_KEYWORDS = ["rating", "grade", "score", "rank", "bewertung", "note", "rang", "punkte"]
GRADE_LETTERS = "SABCDF"


def parse_grade(items_or_text) -> Optional[str]:
    """The letter grade (S best, then A..F) shown on the results screen: a standalone letter on a
    line with a grade keyword, or a lone-letter OCR box right next to such a line. None if unseen."""
    if isinstance(items_or_text, str):
        rows = items_or_text.splitlines() or [items_or_text]
        boxes = []
    else:
        from ..ui.ocr import group_rows
        rows = [t for _, t in group_rows(items_or_text)]
        boxes = [i for i in items_or_text if re.fullmatch(r"[%s]" % GRADE_LETTERS, i.text.strip())]
    rx = re.compile(r"(?<![A-Za-z0-9])([%s])(?![A-Za-z0-9])" % GRADE_LETTERS)
    for r in rows:
        if any(k in r.lower() for k in GRADE_KEYWORDS):
            m = rx.search(re.sub(r"(?i)\b(%s)\b" % "|".join(GRADE_KEYWORDS), " ", r))
            if m:
                return m.group(1)
    if boxes and not isinstance(items_or_text, str):
        keyed = [i for i in items_or_text if any(k in i.text.lower() for k in GRADE_KEYWORDS)]
        for b in boxes:
            if any(abs(b.cy - k.cy) < 80 and abs(b.cx - k.cx) < 500 for k in keyed):
                return b.text.strip()
    return None


# ----- recogniser --------------------------------------------------------------------------------
def screen_scores(items: list) -> dict:
    out = {}
    for sid, anchors in SCREEN_ANCHORS.items():
        out[sid] = sum(1 for a in anchors if find_text(items, a, 0.85) is not None)
    return out


def recognise_items(items: list, in_flight_hint: bool = False) -> ScreenId:
    scores = screen_scores(items)
    best, best_s = ScreenId.UNKNOWN, 0
    for sid in SCREEN_PRIORITY:
        if scores.get(sid, 0) >= MIN_HITS and scores[sid] > best_s:
            best, best_s = sid, scores[sid]
    if best == ScreenId.UNKNOWN and in_flight_hint:
        return ScreenId.IN_FLIGHT
    if best == ScreenId.IN_FLIGHT and not in_flight_hint:
        return ScreenId.UNKNOWN
    return best


# ----- watchdog ----------------------------------------------------------------------------------
class Watchdog:
    """Detects a stuck screen. update() returns 'ok' | 'escape' | 'retry' | 'fail'."""

    def __init__(self, timeout: float = 45.0, max_escapes: int = 3, clock: Callable[[], float] = time.monotonic):
        self.timeout, self.max_escapes, self._clock = timeout, max_escapes, clock
        self._screen = None
        self._since = clock()
        self.escapes = 0

    def update(self, screen: ScreenId) -> str:
        now = self._clock()
        if screen != self._screen:
            self._screen, self._since, self.escapes = screen, now, 0
            return "ok"
        if now - self._since < self.timeout:
            return "ok"
        self._since = now
        self.escapes += 1
        if self.escapes > self.max_escapes:
            return "fail"
        return "escape" if self.escapes % 2 == 1 else "retry"


# ----- driver ------------------------------------------------------------------------------------
class CareerUi:
    def __init__(self, grab: Callable, ocr, mouse, keys=None, debug_dir: Optional[str] = None,
                 sleep: Callable[[float], None] = time.sleep, clock: Callable[[], float] = time.monotonic,
                 watchdog: Optional[Watchdog] = None):
        """mouse: object with click(x, y) in client pixels (InputController). keys: press_key."""
        self.grab, self.ocr, self.mouse = grab, ocr, mouse
        self.keys = keys or mouse
        self.debug_dir = Path(debug_dir) if debug_dir else None
        self._sleep, self._clock = sleep, clock
        self.watchdog = watchdog or Watchdog(clock=clock)
        self._n = 0

    # -- debug --
    def _debug(self, image, items, decision: dict) -> None:
        if not self.debug_dir:
            return
        self.debug_dir.mkdir(parents=True, exist_ok=True)
        self._n += 1
        stem = self.debug_dir / f"{int(time.time())}_{self._n:04d}"
        try:
            from PIL import Image
            if image is not None:
                Image.fromarray(image[..., ::-1]).save(str(stem) + ".png")
        except Exception:
            pass
        payload = dict(decision, items=[[i.text, list(i.bbox), i.conf] for i in items])
        Path(str(stem) + ".json").write_text(json.dumps(payload, ensure_ascii=False, indent=1), encoding="utf-8")

    def look(self):
        image = self.grab()
        items = self.ocr.read(image) if image is not None else []
        return image, items

    def current_screen(self, image=None, in_flight_hint: bool = False) -> ScreenId:
        if image is None:
            image = self.grab()
        items = self.ocr.read(image) if image is not None else []
        sid = recognise_items(items, in_flight_hint)
        self._debug(image, items, {"action": "recognise", "screen": sid.value})
        return sid

    def click_button(self, name: str, items: Optional[list] = None, image=None) -> bool:
        """Click the button whose label (any variant) is found on screen. True if clicked."""
        if items is None:
            image, items = self.look()
        for label in BUTTONS.get(name, [name]):
            hit = find_text(items, label, 0.85)
            if hit is not None:
                self._debug(image, items, {"action": "click", "button": name, "label": label,
                                           "at": [hit.cx, hit.cy]})
                self.mouse.click(hit.cx, hit.cy)
                return True
        self._debug(image, items, {"action": "click_failed", "button": name})
        return False

    def wait_for_screen(self, wanted, timeout: float = 60.0, poll: float = 1.0, in_flight_hint: bool = False):
        """Poll until one of ``wanted`` screens is seen (runs the watchdog). Returns ScreenId or None."""
        wanted = {wanted} if isinstance(wanted, ScreenId) else set(wanted)
        end = self._clock() + timeout
        while self._clock() < end:
            sid = self.current_screen(in_flight_hint=in_flight_hint)
            if sid in wanted:
                return sid
            self.service_watchdog(sid)
            self._sleep(poll)
        return None

    def service_watchdog(self, sid: ScreenId) -> str:
        verdict = self.watchdog.update(sid)
        if verdict == "escape":
            self.keys.press_key("esc")
        elif verdict == "retry":
            self.click_button("continue") or self.click_button("confirm")
        return verdict

    def pick_best_contract(self, items: Optional[list] = None) -> Optional[ContractCard]:
        if items is None:
            image, items = self.look()
        else:
            image = None
        ranked = rank_contracts(items)
        if not ranked:
            return None
        best = ranked[0]
        self._debug(image, items, {"action": "rank", "best": best.text, "pph": best.pay_per_hour,
                                   "all": [(c.text, c.pay_per_hour) for c in ranked]})
        return best

    def accept_best_contract(self) -> Optional[ContractCard]:
        """On the contract board: click the best pay/hour card, then Accept. Returns the card."""
        best = self.pick_best_contract()
        if best is None:
            return None
        self.mouse.click(*best.center)
        self._sleep(0.8)
        self.click_button("accept")
        return best

    def read_reward(self) -> Optional[int]:
        _, items = self.look()
        return parse_reward(items)

    def read_grade(self) -> Optional[str]:
        _, items = self.look()
        return parse_grade(items)

    def step_toward_contract_board(self) -> str:
        """One navigation step from wherever we are toward the contract board. Returns an action label."""
        sid = self.current_screen()
        if sid == ScreenId.MAIN_MENU:
            return "career" if self.click_button("career") else "stuck"
        if sid == ScreenId.CAREER_HUB:
            return "freelance" if self.click_button("freelance") else "stuck"
        if sid == ScreenId.CONTRACT_BOARD:
            return "at_board"
        if sid == ScreenId.CONTRACT_DETAILS:
            for b in ("ready_to_fly", "fly_now", "accept", "fly", "start"):
                if self.click_button(b):
                    return b
            return "stuck"
        if sid == ScreenId.RESULTS:
            for b in ("return_to_career", "continue", "confirm"):
                if self.click_button(b):
                    return b
            return "stuck"
        self.service_watchdog(sid)
        return "waiting"
