"""Low-rate JPEG of the game window for the dashboard's live view.

Nothing runs in the background: a frame is grabbed only when the page asks for one, and at most
every ``MIN_INTERVAL_S``. A screen grab also shows whatever lies on top of the game, so a frame is only
delivered while the MSFS window is really what is visible there.
"""
from __future__ import annotations

import threading
import time
from concurrent.futures import ThreadPoolExecutor
from typing import Optional

MIN_INTERVAL_S = 0.045         # about 20 frames per second at most
WIDTH = 960
_GRID = (0.04, 0.27, 0.5, 0.73, 0.96)
_NEEDED = 0.9                  # share of probe points that must belong to the game window

_lock = threading.Lock()
_last: tuple = ("off", None)
_last_t = 0.0


def _covered(win) -> bool:
    import win32con  # type: ignore
    import win32gui  # type: ignore
    hits = 0
    for fy in _GRID:
        for fx in _GRID:
            x, y = win.to_screen(fx * (win.width - 1), fy * (win.height - 1))
            h = win32gui.WindowFromPoint((x, y))
            if h and win32gui.GetAncestor(h, win32con.GA_ROOT) == win.hwnd:
                hits += 1
    return hits < _NEEDED * len(_GRID) ** 2


_cap = None                  # one capture kept alive: creating it (and finding the window) costs most
_win = None
_checked_t = -9.0
_state = "missing"
_worker = ThreadPoolExecutor(max_workers=1, thread_name_prefix="live")     # mss is bound to one thread


def _look() -> str:
    """Where is the game window, and is it really what is visible? Re-checked twice a second."""
    global _cap, _win
    import win32gui  # type: ignore
    from ..ui.window import MsfsCapture
    if _cap is None:
        _cap = MsfsCapture()
    _win = _cap.refresh()
    if _win is None:
        return "missing"
    if win32gui.IsIconic(_win.hwnd) or _win.width <= 0 or _win.height <= 0:
        return "minimized"
    return "covered" if _covered(_win) else "ok"


def _grab() -> tuple:
    """-> (state, jpeg bytes or None); state: ok | missing | minimized | covered | error."""
    global _cap, _checked_t, _state
    try:
        import cv2
        now = time.monotonic()
        if now - _checked_t >= 0.5 or _state != "ok":
            _state, _checked_t = _look(), now
        if _state != "ok":
            return _state, None
        img = _cap.grab(_win)             # the window found above: no new search per frame
        if img is None:
            return "missing", None
        h, w = img.shape[:2]
        if w > WIDTH:
            img = cv2.resize(img, (WIDTH, max(1, round(h * WIDTH / w))), interpolation=cv2.INTER_LINEAR)
        ok, buf = cv2.imencode(".jpg", img, [cv2.IMWRITE_JPEG_QUALITY, 62])
        return ("ok", buf.tobytes()) if ok else ("error", None)
    except Exception:  # noqa: BLE001 - the live view must never take the dashboard down
        _cap, _state = None, "error"
        return "error", None


def frame(clock=time.monotonic) -> tuple:
    global _last, _last_t
    with _lock:                 # several viewers share one grab
        now = clock()
        if now - _last_t >= MIN_INTERVAL_S:
            _last, _last_t = _worker.submit(_grab).result(timeout=5.0), now
        return _last
