"""Read the Career "Mission Steps" panel and press Enter when the game asks for it.

Only the top-right corner of the MSFS window is OCR'd, every few seconds and only while MSFS is in
front, so the load stays small and other programs are never read or typed into.
"""
import logging
import re
import threading
import time

from .intercom import press_enter

log = logging.getLogger(__name__)
_WANTS = re.compile(r"welcome|announce|announcement|intercom|via\s*radio", re.I)


def wants_enter(text: str) -> bool:
    """'Press [Enter] to announce takeoff via radio' and friends. 'Hold ALT+N to skip' is not one."""
    return bool(re.search(r"\bpress\b", text, re.I)) and bool(_WANTS.search(text))


class MissionWatcher:
    def __init__(self, read=None, enter=press_enter, period: float = 2.5, repeat: float = 8.0):
        self.read = read or _read_panel
        self.enter, self.period, self.repeat = enter, period, repeat
        self.pending = False              # True while the panel still asks for Enter
        self._last = 0.0
        self._stop = threading.Event()

    def check(self, now: float) -> None:
        text = self.read()
        if text is None:                  # MSFS not visible: nothing known
            self.pending = False
            return
        self.pending = wants_enter(text)
        if self.pending and now - self._last >= self.repeat:
            self._last = now
            self.enter()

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
    return " ".join(i.text for i in default_engine().read(img[: h // 2, int(w * 0.68):]))
