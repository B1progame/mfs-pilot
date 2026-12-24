"""MSFS ATC menu access: open, read (OCR), choose.

HONEST STATUS: nothing here has been validated against the live game.
 * SimConnect ATC_MENU_1..10 key events reportedly only work once the menu is already open, and
   no API exposes the menu text, so the default reader is OCR of the screen region where the menu
   draws (numbered lines "1. ...", "2. ...").
 * The key that opens the ATC menu is a USER BINDING in MSFS (Controls > Keyboard > "ATC menu",
   default is the backtick/grave key ` on many layouts, ScrollLock in older sims). Check yours and
   set ``open_key``.
 * Everything is injectable: ``grab`` (image source), ``ocr`` (object with read(image)), ``keys``
   (object with press_key), ``simconnect_choose`` (callback n->None). The reader layer can be
   swapped (e.g. for a JS in-game panel) by passing ``reader=callable(image)->list[AtcOption]``.
"""
from __future__ import annotations

import json
import re
import time
from dataclasses import dataclass
from pathlib import Path
from typing import Callable, Optional

from ..ui.ocr import OcrItem, group_rows

# the ATC key is a user binding; when it does nothing, stop wasting seconds on it for a while
DEAD_AFTER, DEAD_FOR, OPEN_TIMEOUT = 2, 600.0, 3.0
OPTION_RE = re.compile(r"^\s*(\d{1,2})\s*[.):\-]\s*(.+?)\s*$")
NUMBER_ONLY_RE = re.compile(r"^\s*(\d{1,2})\s*[.):]?\s*$")

# radio handoff, best first; matched against normalize()d text (umlauts removed)
_ACK_PATTERNS = (r"acknowledge|bestatig|\broger\b|\bwilco\b|verstanden|readback|read back",
                 r"contact|kontakt|hand ?off|\btune\b|\bswitch\b")
_ACK_NOT = re.compile(r"say again|unable|negative|nochmal|wiederholen sie|atis")


def pick_ack_option(options: list, normalize: Callable[[str], str]) -> Optional["AtcOption"]:
    """The "acknowledge / contact new center" line of the ATC menu, or None."""
    for pattern in _ACK_PATTERNS:
        for o in options:
            text = normalize(o.text)
            if re.search(pattern, text) and not _ACK_NOT.search(text):
                return o
    return None


@dataclass(frozen=True)
class AtcOption:
    index: int          # the number shown in the menu (1..10; 0/10 key handled in choose)
    text: str


def parse_options(items: list) -> list:
    """Turn OCR items into AtcOption list. Handles lines like '1. Request Taxi' and a bare '1.'
    box with the text in a neighbouring box on the same row."""
    options: dict = {}
    for _, row in group_rows(items):
        m = OPTION_RE.match(row)
        if m and 1 <= int(m.group(1)) <= 10:
            options.setdefault(int(m.group(1)), m.group(2))
    # whole menu OCR'd as one multi-line item
    for it in items:
        if "\n" in it.text:
            for line in it.text.splitlines():
                m = OPTION_RE.match(line)
                if m and 1 <= int(m.group(1)) <= 10:
                    options.setdefault(int(m.group(1)), m.group(2))
    return [AtcOption(i, options[i]) for i in sorted(options)]


def detect_region(items: list, margin: int = 12) -> Optional[tuple]:
    """Bounding box (x0,y0,x1,y1) around numbered lines that form a consecutive 1,2,3.. list."""
    nums = []
    for it in items:
        m = OPTION_RE.match(it.text) or NUMBER_ONLY_RE.match(it.text)
        if m and 1 <= int(m.group(1)) <= 10:
            nums.append((int(m.group(1)), it))
    if len(nums) < 2 or not any(n == 1 for n, _ in nums):
        return None
    xs0 = min(it.bbox[0] for _, it in nums)
    # keep only lines roughly left-aligned with the "1." line (the menu is one column)
    one = next(it for n, it in nums if n == 1)
    col = [it for _, it in nums if abs(it.bbox[0] - one.bbox[0]) < 80]
    if len(col) < 2:
        return None
    rows = [it for it in items if it.bbox[0] >= one.bbox[0] - 20 and it.bbox[1] >= one.bbox[1] - 40
            and it.bbox[1] <= max(c.bbox[3] for c in col) + 10]
    x0 = min(i.bbox[0] for i in rows) - margin
    y0 = min(i.bbox[1] for i in rows) - margin
    x1 = max(i.bbox[2] for i in rows) + margin
    y1 = max(i.bbox[3] for i in rows) + margin
    return (max(0, int(x0)), max(0, int(y0)), int(x1), int(y1))


class AtcMenu:
    def __init__(self, grab: Callable, ocr, keys=None, open_key: str = "`",
                 simconnect_choose: Optional[Callable[[int], None]] = None,
                 region: Optional[tuple] = None, calibration_path: Optional[str] = None,
                 reader: Optional[Callable] = None,
                 sleep: Callable[[float], None] = time.sleep,
                 clock: Callable[[], float] = time.monotonic,
                 settle: float = 0.35):
        self.grab = grab
        self.ocr = ocr
        self.keys = keys
        self.open_key = open_key
        self.simconnect_choose = simconnect_choose
        self.region = region
        self.calibration_path = Path(calibration_path) if calibration_path else None
        self.reader = reader
        self._sleep = sleep
        self._clock = clock
        self.settle = settle
        self.last_options: list = []
        self._opened = False                # open() sent, the menu not yet seen
        self._saw_screen = False
        self._misses = 0
        self._dead_until = float("-inf")
        if self.region is None:
            self.load_calibration()

    # ---- calibration ----
    def load_calibration(self) -> None:
        if self.calibration_path and self.calibration_path.exists():
            try:
                data = json.loads(self.calibration_path.read_text(encoding="utf-8"))
                r = data.get("region")
                if r and len(r) == 4:
                    self.region = tuple(int(v) for v in r)
            except Exception:
                pass

    def save_calibration(self) -> None:
        if self.calibration_path and self.region:
            self.calibration_path.parent.mkdir(parents=True, exist_ok=True)
            self.calibration_path.write_text(json.dumps({"region": list(self.region)}), encoding="utf-8")

    def calibrate(self, image=None) -> Optional[tuple]:
        """Autodetect the menu region from a screenshot with the menu OPEN, then persist it."""
        image = self.grab() if image is None else image
        if image is None:
            return None
        items = self.ocr.read(image)
        r = detect_region(items)
        if r:
            self.region = r
            self.save_calibration()
        return r

    # ---- actions ----
    @property
    def unavailable(self) -> bool:
        """True while the open key did not bring up a menu lately (most likely not bound in MSFS)."""
        return self._clock() < self._dead_until

    def open(self) -> None:
        """Press the ATC-menu key. Does not verify; call wait_for_menu_change / read_options."""
        if self.keys is None:
            raise RuntimeError("no key sender configured")
        if self.unavailable:
            return
        self.keys.press_key(self.open_key)
        self._opened, self._saw_screen = True, False
        self._sleep(self.settle)

    def _crop(self, image):
        if self.region is None or image is None:
            return image, (0, 0)
        x0, y0, x1, y1 = self.region
        h, w = image.shape[:2]
        x0, y0, x1, y1 = max(0, x0), max(0, y0), min(w, x1), min(h, y1)
        return image[y0:y1, x0:x1], (x0, y0)

    def read_options(self, image=None) -> list:
        image = self.grab() if image is None else image
        if image is None:
            self.last_options = []
            return []
        self._saw_screen = True
        if self.reader is not None:
            opts = list(self.reader(image))
        else:
            crop, _ = self._crop(image)
            items = self.ocr.read(crop)
            opts = parse_options(items)
            if not opts and self.region is not None:      # region stale -> try the whole screen once
                full = self.ocr.read(image)
                opts = parse_options(full)
                r = detect_region(full) if opts else None
                if r:
                    self.region = r
                    self.save_calibration()
            elif opts and self.region is None:
                self.calibrate(image)
        self.last_options = opts
        return opts

    def choose(self, index: int) -> None:
        """Select menu line ``index`` (1..10). Uses the SimConnect callback if given, else the digit
        key (10 -> '0')."""
        if not 1 <= index <= 10:
            raise ValueError("menu index must be 1..10")
        if self.simconnect_choose is not None:
            self.simconnect_choose(index)
        else:
            if self.keys is None:
                raise RuntimeError("no key sender configured")
            self.keys.press_key(str(index % 10))
        self._sleep(self.settle)

    def close(self) -> None:
        self._opened = False
        if self.keys is not None and not self.unavailable:      # the ATC key toggles; Esc would open the game's pause menu
            self.keys.press_key(self.open_key)

    @staticmethod
    def signature(options: list) -> tuple:
        return tuple((o.index, o.text) for o in options)

    def wait_for_menu_change(self, timeout: float = 8.0, poll: float = 0.4,
                             previous: Optional[list] = None) -> Optional[list]:
        """Poll until the visible options differ from ``previous`` (default: last read) and are
        non-empty. Returns the new options, or None on timeout."""
        prev = self.signature(self.last_options if previous is None else previous)
        end = self._clock() + timeout
        while True:
            opts = self.read_options()
            if opts and self.signature(opts) != prev:
                return opts
            if self._clock() >= end:
                return None
            self._sleep(poll)

    def wait_for_menu(self, timeout: float = OPEN_TIMEOUT, poll: float = 0.25) -> list:
        """Wait until any options are visible. Returns [] on timeout, at once while unavailable."""
        if self.unavailable:
            self.last_options = []
            return []
        end = self._clock() + timeout
        while True:
            opts = self.read_options()
            if opts or self._clock() >= end:
                break
            self._sleep(poll)
        if opts:
            self._misses, self._opened = 0, False
        elif self._opened and self._saw_screen:     # not counted when MSFS could not be seen at all
            self._opened = False
            self._misses += 1
            if self._misses >= DEAD_AFTER:
                self._misses, self._dead_until = 0, self._clock() + DEAD_FOR
        return opts
