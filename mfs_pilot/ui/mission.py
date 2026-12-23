"""Read the Career "Mission Steps" panel and press Enter when the game asks for it.

Only the top-right corner of the MSFS window is OCR'd, every few seconds and only while MSFS is in
front, so the load stays small and other programs are never read or typed into.
"""
import logging
import re
import threading
import time

from .intercom import press_enter, press_numpad_enter

log = logging.getLogger(__name__)
_WANTS = re.compile(r"welcome|announce|announcement|intercom|via\s*radio", re.I)


_ALT = re.compile(r"\b(?:climb|descend|maintain|reach)(?:\s+and\s+maintain)?(?:\s+to)?\s+"
                  r"(\d{1,2}[,.]?\d{3})\s*f(?:t|eet)", re.I)


def assigned_altitude(text: str):
    """'Climb and maintain 8,000 ft' / 'Reach 8000ft' -> 8000.0, else None."""
    found = _ALT.findall(text)
    return float(found[-1].replace(",", "").replace(".", "")) if found else None


def wants_enter(text: str) -> bool:
    """'Press [Enter] to announce takeoff via radio' and friends. 'Hold ALT+N to skip' is not one."""
    return bool(re.search(r"\bpress\b", text, re.I)) and bool(_WANTS.search(text))


class MissionWatcher:
    def __init__(self, read=None, enter=press_enter, period: float = 2.5, repeat: float = 8.0, other=None):
        self.read = read or _read_panel
        # if the panel stays after Enter, every second try uses the other Enter key
        self.other = other or (press_numpad_enter if enter is press_enter else enter)
        self.tries = 0
        self.enter, self.period, self.repeat = enter, period, repeat
        self.pending = False              # True while the panel still asks for Enter
        self.altitude_ft = None           # last altitude the game or ATC asked for
        self._last = 0.0
        self._stop = threading.Event()

    def check(self, now: float) -> None:
        text = self.read()
        if text is None:                  # MSFS not visible: nothing known
            self.pending = False
            return
        self.altitude_ft = assigned_altitude(text) or self.altitude_ft
        self.pending = wants_enter(text)
        if self.pending and now - self._last >= self.repeat:
            self._last = now
            self.tries += 1
            (self.enter if self.tries % 2 else self.other)()
        elif not self.pending:
            self.tries = 0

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
    from ..web.live import _covered
    if win is None or not is_foreground(win) or _covered(win):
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
