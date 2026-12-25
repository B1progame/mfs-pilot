"""Read the Career "Mission Steps" panel and press Enter when the game asks for it.

Only the top-right corner and the subtitle strip of the MSFS window are OCR'd. The picture is taken
from the game window itself, so it works while another window covers it and nothing else is ever read;
keys are only sent once MSFS is in front.
"""
import logging
import re
import threading
import time

from .intercom import press_enter, press_numpad_enter, write_log

log = logging.getLogger(__name__)
_WANTS = re.compile(r"viaradio|viaintercom|welcome|announce|intercom")    # matched without spaces
_SPEAKING = re.compile(r"\s*you\b", re.I)              # subtitle "YOU ...": our own call is on the air
CONFIRM_QUIET, SPEECH_MAX = 2.0, 30.0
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


def prompts(text: str) -> frozenset:
    """Which answers the panel asks for: subset of {"radio", "intercom"}. The subtitle behind " | " is
    spoken text, never a prompt. The OCR often drops spaces, so the match ignores them."""
    panel = text.partition(" | ")[0].lower()
    found = set()
    for part in re.sub(r"[^a-z]", "", panel).split("press")[1:]:
        part = re.split(r"hold|stopbefore", part)[0][:90]
        if part.startswith(("ctrl", "alt")) or not _WANTS.search(part):
            continue
        spoken_to_cabin = "intercom" in part or ("welcome" in part and "viaradio" not in part)
        found.add("intercom" if spoken_to_cabin else "radio")
    return frozenset(found)


def taxi_hold(text: str) -> bool:
    """No taxi yet: "Wait for clearance", or a taxi call on the radio still to be made."""
    panel = re.sub(r"[^a-z]", "", text.partition(" | ")[0].lower())
    if "waitforclearance" in panel:
        return True
    for part in panel.split("press")[1:]:
        part = re.split(r"hold|stopbefore", part)[0][:90]
        if "viaradio" in part and "taxi" in part:
            return True
    return False


def wants_enter(text: str) -> bool:
    """'Press [Enter] to announce takeoff via radio' and friends. 'Hold ALT+N to skip' is not one."""
    return bool(prompts(text))


class MissionWatcher:
    def __init__(self, read=None, enter=press_enter, period: float = 1.0, repeat: float = 6.0, other=None,
                 fallback=None, alarm=None, note=None):
        """fallback(): answer through the ATC window, False = the window is of no use.
        alarm(text | None): raise / clear the app alarm."""
        self.fallback, self.alarm = fallback, alarm
        self.note = note or (write_log if enter is press_enter else lambda _text: None)
        self.alarmed = False
        self.read = read or _read_panel
        # if the panel stays after Enter, every second try uses the other Enter key
        self.other = other or (press_numpad_enter if enter is press_enter else enter)
        self.tries = 0
        self.enter, self.period, self.repeat = enter, period, repeat
        self.pending = False              # True while the panel still asks for Enter
        self.taxi_hold = False            # panel forbids taxiing; kept while the game is not visible
        self.altitude_ft = None           # last altitude the game or ATC asked for
        self._seen: list = []             # altitudes of the last few reads
        self._last = float("-inf")
        self._open: frozenset = frozenset()   # prompts being answered
        self._misses = 0                      # reads in a row that no longer show one of them
        self._prefer = self._used = 0         # which Enter key worked last / was pressed last
        self._speech_since = None
        self._no_atc = False
        self._stop = threading.Event()
        self._wake = threading.Event()

    def check(self, now: float) -> None:
        text = self.read()
        if text is None:                  # MSFS not visible: nothing known
            self.pending = False
            return
        self.taxi_hold = taxi_hold(text)
        found = assigned_altitudes(text)
        # the newest instruction wins: an old step or subtitle still on screen must not take over again
        new = [a for a in found if not any(a in old for old in self._seen)]
        if new:
            self.altitude_ft = new[-1]
        self._seen = (self._seen + [found])[-3:]
        found = prompts(text)
        self.pending = bool(found)
        if found <= self._open and found != self._open:       # one (or all) answered
            self._misses += 1
            # right after a key press one bad read must not count, or the key would go out twice
            if self._misses < 2 and now - self._last < self.repeat:
                return
            self._answered(found, now)
        else:
            self._misses = 0
            if found - self._open:                            # a new prompt: answer at once
                self.tries, self._last, self._no_atc = 0, float("-inf"), False
                self._open = found
        if not found:
            return
        if _SPEAKING.match(text.partition(" | ")[2]):         # our call is still running: wait for it
            self._speech_since = now if self._speech_since is None else self._speech_since
            if now - self._speech_since < SPEECH_MAX:
                if self.tries:
                    self._last = max(self._last, now - self.repeat + CONFIRM_QUIET)
                return
        else:
            self._speech_since = None
        if now - self._last < (SLOW_REPEAT if self.alarmed else self.repeat):
            return
        self._last = now
        self.tries += 1
        self.note(f"try {self.tries}, prompt still there: {text[:200]!r}")
        atc = ATC_TRIES if self.fallback and not self._no_atc and _RADIO.search(text) else 0
        if KEY_TRIES < self.tries <= KEY_TRIES + atc:
            if self._call(self.fallback) is not False:
                return
            self._no_atc, atc = True, 0                       # no ATC window: carry on with the keys
        if self.tries > KEY_TRIES + atc and not self.alarmed:
            self.alarmed = True
            self.note("still unanswered, alarm raised")
            self._call(self.alarm, ALARM_TEXT)
        self._used = (self.tries - 1 + self._prefer) % 2
        (self.other if self._used else self.enter)()

    def _answered(self, left: frozenset, now: float) -> None:
        if self.tries:
            self.note(f"prompt gone after {self.tries} tries")
            self._prefer = self._used
        self.tries, self._misses, self._no_atc = 0, 0, False
        self._open = left
        # another prompt is still listed: give the game a moment, then answer it
        self._last = now - self.repeat + CONFIRM_QUIET if left else float("-inf")
        if self.alarmed:
            self.alarmed = False
            self._call(self.alarm, None)

    def _call(self, fn, *args):
        if fn is None:
            return None
        try:
            return fn(*args)
        except Exception as e:  # noqa: BLE001 - answering must never stop the watcher
            self.note(f"error: {e}")
            return None

    def poke(self) -> None:
        """Look at the panel now. Never presses a key by itself, so it cannot answer twice."""
        self._wake.set()

    def start(self) -> "MissionWatcher":
        def loop():
            while not self._stop.is_set():
                self._wake.wait(min(self.period, 0.5) if self._open else self.period)
                self._wake.clear()
                if self._stop.is_set():
                    break
                try:
                    self.check(time.monotonic())
                except Exception:  # noqa: BLE001 - reading the panel must never stop the flight
                    log.warning("mission panel not readable", exc_info=True)
        threading.Thread(target=loop, daemon=True).start()
        return self

    def stop(self) -> None:
        self._stop.set()
        self._wake.set()


_capture = None


def _read_panel():
    global _capture
    from .ocr import default_engine
    from .window import MsfsCapture, grab_window, is_covered, is_foreground
    _capture = _capture or MsfsCapture()
    win = _capture.refresh()
    if win is None:
        return None
    img = grab_window(win)                  # the game's own picture, also while something covers it
    if img is None and is_foreground(win) and not is_covered(win):
        img = _capture.grab(win)
    if img is None:
        return None
    h, w = img.shape[:2]
    def words(part):
        return " ".join(i.text for i in default_engine().read(part))
    panel = words(img[: h // 2, int(w * 0.72):])                           # Mission Steps, top right
    subtitle = words(img[int(h * 0.8): int(h * 0.93), int(w * 0.2): int(w * 0.8)])    # ATC subtitle
    return panel + " | " + subtitle
