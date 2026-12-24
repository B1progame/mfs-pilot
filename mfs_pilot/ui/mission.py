"""Read the Career "Mission Steps" panel and press Enter when the game asks for it.

Only the top-right corner of the MSFS window is OCR'd, every few seconds and only while MSFS is in
front, so the load stays small and other programs are never read or typed into.
"""
import logging
import re
import threading
import time

from .intercom import press_enter, press_numpad_enter, write_log

log = logging.getLogger(__name__)
_WANTS = re.compile(r"welcome|announce|announcement|intercom|via\s*radio", re.I)
_RADIO = re.compile(r"via\s*radio|hand\s*-?off|acknowledge|contact", re.I)
KEY_TRIES, ATC_TRIES, SLOW_REPEAT = 3, 3, 30.0
ALARM_TEXT = ("Das Spiel nimmt die Antwort nicht an. Bitte im Spiel selbst Enter drücken "
              "(oder im ATC-Fenster bestätigen).")


# the OCR often drops the spaces ("Reach12000ft", "Climbto8000ft")
_ALT = re.compile(
    r"(?:climb|descend|maintain|reach|steig(?:en|flug)|sink(?:en|flug)|erreichen|halten)"
    r"(?:\s*(?:and\s*maintain|to|sie|auf|cruise|cruising|reiseflughöhe|reisehöhe|altitude|höhe|von))*"
    r"\s*(\d{1,2}[,.]?\d{3})\s*(?:f(?:t|eet)|fu(?:ß|ss))", re.I)


def assigned_altitudes(text: str) -> list:
    """Every altitude the panel or the ATC subtitle asks for, in reading order."""
    text = re.sub(r"(?<=[\d,.])[oO]|(?<=\d)[oO](?=\d)", "0", text)          # "8,0o0ft"
    return [float(m.replace(",", "").replace(".", "")) for m in _ALT.findall(text)]


def assigned_altitude(text: str):
    """'Climb and maintain 8,000 ft' / 'Reach8000ft' -> 8000.0, else None."""
    found = assigned_altitudes(text)
    return found[-1] if found else None


def wants_enter(text: str) -> bool:
    """'Press [Enter] to announce takeoff via radio' and friends. 'Hold ALT+N to skip' is not one."""
    return bool(re.search(r"\bpress\b", text, re.I)) and bool(_WANTS.search(text))


class MissionWatcher:
    def __init__(self, read=None, enter=press_enter, period: float = 2.5, repeat: float = 8.0, other=None,
                 fallback=None, alarm=None, note=None):
        """fallback(): answer through the ATC window. alarm(text | None): raise / clear the app alarm."""
        self.fallback, self.alarm = fallback, alarm
        self.note = note or (write_log if enter is press_enter else lambda _text: None)
        self.alarmed = False
        self.read = read or _read_panel
        # if the panel stays after Enter, every second try uses the other Enter key
        self.other = other or (press_numpad_enter if enter is press_enter else enter)
        self.tries = 0
        self.enter, self.period, self.repeat = enter, period, repeat
        self.pending = False              # True while the panel still asks for Enter
        self.altitude_ft = None           # last altitude the game or ATC asked for
        self._seen: list = []             # altitudes of the last few reads
        self._last = 0.0
        self._stop = threading.Event()

    def check(self, now: float) -> None:
        text = self.read()
        if text is None:                  # MSFS not visible: nothing known
            self.pending = False
            return
        found = assigned_altitudes(text)
        # the newest instruction wins: an old step or subtitle still on screen must not take over again
        new = [a for a in found if not any(a in old for old in self._seen)]
        if new:
            self.altitude_ft = new[-1]
        self._seen = (self._seen + [found])[-3:]
        self.pending = wants_enter(text)
        if not self.pending:              # read the panel and the prompt is gone: answered
            if self.tries:
                self.note(f"prompt gone after {self.tries} tries")
            self.tries = 0
            if self.alarmed:
                self.alarmed = False
                self._call(self.alarm, None)
            return
        if now - self._last < (SLOW_REPEAT if self.alarmed else self.repeat):
            return
        self._last = now
        self.tries += 1
        self.note(f"try {self.tries}, prompt still there: {text[:200]!r}")
        atc = ATC_TRIES if self.fallback and _RADIO.search(text) else 0
        if KEY_TRIES < self.tries <= KEY_TRIES + atc:
            self._call(self.fallback)
            return
        if self.tries > KEY_TRIES + atc and not self.alarmed:
            self.alarmed = True
            self.note("still unanswered, alarm raised")
            self._call(self.alarm, ALARM_TEXT)
        (self.enter if self.tries % 2 else self.other)()

    def _call(self, fn, *args) -> None:
        if fn is None:
            return
        try:
            fn(*args)
        except Exception as e:  # noqa: BLE001 - answering must never stop the watcher
            self.note(f"error: {e}")

    def start(self) -> "MissionWatcher":
        def loop():
            while not self._stop.wait(self.period):
                try:
                    self.check(time.monotonic())
                except Exception:  # noqa: BLE001 - reading the panel must never stop the flight
                    log.warning("mission panel not readable", exc_info=True)
        threading.Thread(target=loop, daemon=True).start()
        return self

    def stop(self) -> None:
        self._stop.set()


def _read_panel():
    from .ocr import default_engine
    from .window import MsfsCapture, is_foreground
    cap = MsfsCapture()
    win = cap.refresh()
    from .window import is_covered
    if win is None or not is_foreground(win) or is_covered(win):
        return None
    img = cap.grab()
    if img is None:
        return None
    h, w = img.shape[:2]
    def words(part):
        return " ".join(i.text for i in default_engine().read(part))
    panel = words(img[: h // 2, int(w * 0.68):])                           # Mission Steps, top right
    subtitle = words(img[int(h * 0.8): int(h * 0.93), int(w * 0.2): int(w * 0.8)])    # ATC subtitle
    return panel + " | " + subtitle
