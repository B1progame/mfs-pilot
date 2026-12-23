"""Keyboard/mouse input to MSFS via SendInput (scan codes). Has dry-run mode and a hotkey kill switch.

Dry-run (default True unless you pass dry_run=False): nothing is sent, actions are only appended to
``self.log``. Kill switch: before every action the configured hotkey (default F12) is polled with
GetAsyncKeyState; once seen, ``killed`` stays set and every later action raises KillSwitch.
Tests must always use dry_run=True or inject ``sender``.
"""
from __future__ import annotations

import ctypes
import time
from typing import Callable, Optional

# name -> (scan code, extended flag)
SCAN = {
    "esc": (0x01, False), "1": (0x02, False), "2": (0x03, False), "3": (0x04, False), "4": (0x05, False),
    "5": (0x06, False), "6": (0x07, False), "7": (0x08, False), "8": (0x09, False), "9": (0x0A, False),
    "0": (0x0B, False), "backspace": (0x0E, False), "tab": (0x0F, False), "enter": (0x1C, False), "numpad_enter": (0x1C, True),
    "ctrl": (0x1D, False), "shift": (0x2A, False), "alt": (0x38, False), "space": (0x39, False),
    "`": (0x29, False), ";": (0x27, False), "'": (0x28, False), ",": (0x33, False), ".": (0x34, False),
    "scrolllock": (0x46, False), "capslock": (0x3A, False),
    "f1": (0x3B, False), "f2": (0x3C, False), "f3": (0x3D, False), "f4": (0x3E, False), "f5": (0x3F, False),
    "f6": (0x40, False), "f7": (0x41, False), "f8": (0x42, False), "f9": (0x43, False), "f10": (0x44, False),
    "f11": (0x57, False), "f12": (0x58, False),
    "up": (0x48, True), "down": (0x50, True), "left": (0x4B, True), "right": (0x4D, True),
    "pageup": (0x49, True), "pagedown": (0x51, True), "home": (0x47, True), "end": (0x4F, True),
    "insert": (0x52, True), "delete": (0x53, True),
    "num0": (0x52, False), "num1": (0x4F, False), "num2": (0x50, False), "num3": (0x51, False),
    "num4": (0x4B, False), "num5": (0x4C, False), "num6": (0x4D, False), "num7": (0x47, False),
    "num8": (0x48, False), "num9": (0x49, False),
}
for _i, _c in enumerate("qwertyuiop"):
    SCAN[_c] = (0x10 + _i, False)
for _i, _c in enumerate("asdfghjkl"):
    SCAN[_c] = (0x1E + _i, False)
for _i, _c in enumerate("zxcvbnm"):
    SCAN[_c] = (0x2C + _i, False)

VK = {"f12": 0x7B, "f11": 0x7A, "f10": 0x79, "pause": 0x13, "scrolllock": 0x91, "end": 0x23, "esc": 0x1B}


class KillSwitch(RuntimeError):
    """Raised when the user pressed the kill hotkey."""


class InputController:
    def __init__(self, window=None, dry_run: bool = True, kill_vk: int = VK["f12"],
                 kill_check: Optional[Callable[[], bool]] = None,
                 sender: Optional[Callable[[str, tuple], None]] = None,
                 focus: Optional[Callable[[], bool]] = None,
                 sleep: Callable[[float], None] = time.sleep):
        """window: object with to_screen(x,y) (WindowInfo) or a callable returning one.
        kill_check: override for the hotkey poll (tests). sender: override of the low-level send."""
        self.window = window
        self.dry_run = dry_run
        self.kill_vk = kill_vk
        self._kill_check = kill_check
        self._sender = sender
        self._focus = focus
        self._sleep = sleep
        self.killed = False
        self.log: list = []

    # ---- safety -------------------------------------------------------------------------
    def check_kill(self) -> None:
        if not self.killed:
            hit = self._kill_check() if self._kill_check else self._poll_hotkey()
            if hit:
                self.killed = True
        if self.killed:
            raise KillSwitch("kill hotkey pressed; input disabled")

    def _poll_hotkey(self) -> bool:
        try:
            return bool(ctypes.windll.user32.GetAsyncKeyState(self.kill_vk) & 0x8000)
        except Exception:
            return False

    def reset_kill(self) -> None:
        self.killed = False

    # ---- public actions -----------------------------------------------------------------
    def press_key(self, key: str, hold: float = 0.06, modifiers: tuple = ()) -> None:
        """Press+release ``key`` (names in SCAN) holding it ``hold`` seconds; modifiers e.g. ('ctrl',)."""
        self.check_kill()
        key = key.lower()
        if key not in SCAN:
            raise ValueError(f"unknown key {key!r}")
        self.log.append(("key", key, tuple(modifiers), hold))
        if self.dry_run:
            return
        self._ensure_focus()
        for m in modifiers:
            self._send("keydown", (m.lower(),))
        self._send("keydown", (key,))
        self._sleep(max(0.01, hold))
        self._send("keyup", (key,))
        for m in reversed(modifiers):
            self._send("keyup", (m.lower(),))

    def type_text(self, text: str, hold: float = 0.04, gap: float = 0.03) -> None:
        """Type letters/digits/space/./, (case ignored; no shift) via scan codes."""
        for ch in text.lower():
            key = "space" if ch == " " else ch
            if key not in SCAN:
                raise ValueError(f"cannot type {ch!r}")
            self.press_key(key, hold=hold)
            if not self.dry_run:
                self._sleep(gap)

    def click(self, x: float, y: float, button: str = "left", hold: float = 0.05) -> None:
        """Click at CLIENT-area pixel (x, y) of the MSFS window."""
        self.check_kill()
        self.log.append(("click", int(x), int(y), button))
        if self.dry_run:
            return
        self._ensure_focus()
        sx, sy = self._win().to_screen(x, y)
        self._send("move", (sx, sy))
        self._sleep(0.05)
        self._send("mousedown", (button,))
        self._sleep(max(0.01, hold))
        self._send("mouseup", (button,))

    def move(self, x: float, y: float) -> None:
        self.check_kill()
        self.log.append(("move", int(x), int(y)))
        if self.dry_run:
            return
        self._ensure_focus()
        self._send("move", self._win().to_screen(x, y))

    def scroll(self, clicks: int) -> None:
        self.check_kill()
        self.log.append(("scroll", clicks))
        if self.dry_run:
            return
        self._send("wheel", (clicks,))

    # ---- internals ----------------------------------------------------------------------
    def _win(self):
        return self.window() if callable(self.window) else self.window

    def _ensure_focus(self) -> None:
        if self._focus:
            self._focus()

    def _send(self, kind: str, args: tuple) -> None:
        if self._sender:
            self._sender(kind, args)
        else:
            _win_send(kind, args)


# ---- low-level Windows SendInput ----------------------------------------------------------
def _win_send(kind: str, args: tuple) -> None:
    from ctypes import wintypes
    user32 = ctypes.windll.user32
    PUL = ctypes.POINTER(ctypes.c_ulong)

    class KEYBDINPUT(ctypes.Structure):
        _fields_ = [("wVk", wintypes.WORD), ("wScan", wintypes.WORD), ("dwFlags", wintypes.DWORD),
                    ("time", wintypes.DWORD), ("dwExtraInfo", PUL)]

    class MOUSEINPUT(ctypes.Structure):
        _fields_ = [("dx", wintypes.LONG), ("dy", wintypes.LONG), ("mouseData", wintypes.DWORD),
                    ("dwFlags", wintypes.DWORD), ("time", wintypes.DWORD), ("dwExtraInfo", PUL)]

    class _U(ctypes.Union):
        _fields_ = [("ki", KEYBDINPUT), ("mi", MOUSEINPUT)]

    class INPUT(ctypes.Structure):
        _fields_ = [("type", wintypes.DWORD), ("u", _U)]

    def send(inp):
        if not user32.SendInput(1, ctypes.byref(inp), ctypes.sizeof(INPUT)):
            raise OSError("Windows did not accept the input (SendInput returned 0)")

    if kind in ("keydown", "keyup"):
        scan, ext = SCAN[args[0]]
        flags = 0x0008 | (0x0002 if kind == "keyup" else 0) | (0x0001 if ext else 0)
        send(INPUT(1, _U(ki=KEYBDINPUT(0, scan, flags, 0, None))))
    elif kind == "move":
        x, y = args
        w, h = user32.GetSystemMetrics(0), user32.GetSystemMetrics(1)
        nx, ny = int(x * 65535 / max(1, w - 1)), int(y * 65535 / max(1, h - 1))
        send(INPUT(0, _U(mi=MOUSEINPUT(nx, ny, 0, 0x0001 | 0x8000, 0, None))))
    elif kind in ("mousedown", "mouseup"):
        b = args[0]
        down = {"left": 0x0002, "right": 0x0008, "middle": 0x0020}[b]
        flag = down if kind == "mousedown" else down << 1
        send(INPUT(0, _U(mi=MOUSEINPUT(0, 0, 0, flag, 0, None))))
    elif kind == "wheel":
        send(INPUT(0, _U(mi=MOUSEINPUT(0, 0, ctypes.c_ulong(int(args[0]) * 120).value, 0x0800, 0, None))))
