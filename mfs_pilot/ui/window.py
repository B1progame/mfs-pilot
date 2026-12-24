"""Find, focus and capture the MSFS window (Windows only; imports are lazy so tests work anywhere)."""
from __future__ import annotations

from dataclasses import dataclass
from typing import Optional, Protocol

TITLE_PART = "microsoft flight simulator"


@dataclass
class WindowInfo:
    hwnd: int
    title: str
    rect: tuple          # screen coords of whole window (l, t, r, b)
    client: tuple        # screen coords of client area (l, t, r, b)

    @property
    def width(self) -> int:
        return self.client[2] - self.client[0]

    @property
    def height(self) -> int:
        return self.client[3] - self.client[1]

    def to_screen(self, x: float, y: float) -> tuple:
        """Client-area pixel -> absolute screen pixel."""
        return int(self.client[0] + x), int(self.client[1] + y)


class FrameSource(Protocol):
    def grab(self): ...   # -> numpy HxWx3 uint8 (BGR)


def find_msfs_window(title_part: str = TITLE_PART) -> Optional[WindowInfo]:
    """Return the first visible top-level window whose title contains ``title_part``."""
    import win32gui  # type: ignore

    found: list = []

    def cb(hwnd, _):
        if win32gui.IsWindowVisible(hwnd):
            title = win32gui.GetWindowText(hwnd)
            if title and title_part.lower() in title.lower():
                found.append((hwnd, title))
        return True

    win32gui.EnumWindows(cb, None)
    if not found:
        return None
    hwnd, title = found[0]
    return window_info(hwnd, title)


def window_info(hwnd: int, title: str = "") -> WindowInfo:
    import win32gui  # type: ignore
    rect = win32gui.GetWindowRect(hwnd)
    l, t, r, b = win32gui.GetClientRect(hwnd)
    tl = win32gui.ClientToScreen(hwnd, (l, t))
    br = win32gui.ClientToScreen(hwnd, (r, b))
    return WindowInfo(hwnd, title or win32gui.GetWindowText(hwnd), tuple(rect), (tl[0], tl[1], br[0], br[1]))


def focus_window(win: WindowInfo) -> bool:
    """Bring MSFS to the foreground. Uses the Alt-key trick Windows needs to allow it. Returns success."""
    import win32con  # type: ignore
    import win32gui  # type: ignore
    try:
        if win32gui.IsIconic(win.hwnd):
            win32gui.ShowWindow(win.hwnd, win32con.SW_RESTORE)
        if win32gui.GetForegroundWindow() == win.hwnd:
            return True
        import win32api  # type: ignore
        win32api.keybd_event(0x12, 0, 0, 0)          # Alt down/up unlocks SetForegroundWindow
        win32api.keybd_event(0x12, 0, 2, 0)
        try:
            win32gui.SetForegroundWindow(win.hwnd)
        except Exception:
            pass
        if win32gui.GetForegroundWindow() != win.hwnd:   # Windows refused: borrow the front window's input queue
            import win32process  # type: ignore
            front = win32gui.GetForegroundWindow()
            other = win32process.GetWindowThreadProcessId(front)[0]
            me = win32api.GetCurrentThreadId()
            win32process.AttachThreadInput(me, other, True)
            try:
                win32gui.BringWindowToTop(win.hwnd)
                win32gui.SetForegroundWindow(win.hwnd)
            finally:
                win32process.AttachThreadInput(me, other, False)
    except Exception:
        return False
    return win32gui.GetForegroundWindow() == win.hwnd


def is_foreground(win: WindowInfo) -> bool:
    import win32gui  # type: ignore
    return win32gui.GetForegroundWindow() == win.hwnd


def is_covered(win) -> bool:
    """True when something else lies over most of the game window (a screen grab would show that)."""
    import win32con  # type: ignore
    import win32gui  # type: ignore
    hits = 0
    grid = (0.04, 0.27, 0.5, 0.73, 0.96)
    for fy in grid:
        for fx in grid:
            x, y = win.to_screen(fx * (win.width - 1), fy * (win.height - 1))
            h = win32gui.WindowFromPoint((x, y))
            if h and win32gui.GetAncestor(h, win32con.GA_ROOT) == win.hwnd:
                hits += 1
    return hits < 0.9 * len(grid) ** 2    # share of probe points that must hit the game


def grab_window(win):
    """BGR picture of the game window's own content (PrintWindow), even while other windows cover it.
    None when minimized or when the game does not hand out a picture."""
    try:
        import ctypes
        import numpy as np
        import win32gui  # type: ignore
        import win32ui  # type: ignore
        w, h = win.width, win.height
        if w <= 0 or h <= 0 or win32gui.IsIconic(win.hwnd):
            return None
        hdc = win32gui.GetDC(win.hwnd)
        src = mem = bmp = None
        try:
            src = win32ui.CreateDCFromHandle(hdc)
            mem = src.CreateCompatibleDC()
            bmp = win32ui.CreateBitmap()
            bmp.CreateCompatibleBitmap(src, w, h)
            mem.SelectObject(bmp)
            # 3 = PW_CLIENTONLY | PW_RENDERFULLCONTENT (needed for DirectX windows)
            if not ctypes.windll.user32.PrintWindow(win.hwnd, mem.GetSafeHdc(), 3):
                return None
            img = np.frombuffer(bmp.GetBitmapBits(True), np.uint8).reshape(h, w, 4)[:, :, :3].copy()
        finally:
            if mem is not None:
                mem.DeleteDC()
            if bmp is not None:
                win32gui.DeleteObject(bmp.GetHandle())
            if src is not None:
                src.DeleteDC()
            win32gui.ReleaseDC(win.hwnd, hdc)
        return img if img[::16, ::16].std() > 2.0 else None     # one flat colour = no real picture
    except Exception:  # noqa: BLE001 - the caller falls back to a screen grab
        return None


class MsfsCapture:
    """Captures the client area of the MSFS window with mss. Returns BGR numpy arrays."""

    def __init__(self, title_part: str = TITLE_PART):
        self.title_part = title_part
        self.win: Optional[WindowInfo] = None
        self._sct = None

    def refresh(self) -> Optional[WindowInfo]:
        self.win = find_msfs_window(self.title_part)
        return self.win

    def grab(self, win=None):
        import numpy as np
        import mss
        win = win or self.refresh()
        if win is None or win.width <= 0 or win.height <= 0:
            return None
        if self._sct is None:
            self._sct = mss.mss()
        mon = {"left": win.client[0], "top": win.client[1], "width": win.width, "height": win.height}
        shot = self._sct.grab(mon)
        return np.ascontiguousarray(np.asarray(shot)[:, :, :3])   # BGRA -> BGR

    def close(self) -> None:
        if self._sct is not None:
            self._sct.close()
            self._sct = None
