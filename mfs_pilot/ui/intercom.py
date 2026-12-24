"""Key presses into MSFS: Enter confirms the game's prompts (welcome passengers, announce taxi)."""
import threading
import time
from pathlib import Path

LOG = Path(__file__).resolve().parents[2] / "runs" / "intercom.log"


def press_enter() -> None:
    """Fire and forget (own thread) so the control loop never waits for the window switch."""
    press_in_msfs("enter", "Enter", hold=0.25)


def press_numpad_enter() -> None:
    press_in_msfs("numpad_enter", "Numpad Enter", hold=0.25)


def open_atc_window() -> None:
    """ScrollLock, the game's default key for the ATC window."""
    press_in_msfs("scrolllock", "ATC window key", hold=0.1)


def press_in_msfs(key: str, label: str, hold: float = 0.1) -> None:
    def work():
        note = "MSFS window not found"
        try:
            from .input import InputController
            from .window import find_msfs_window, focus_window, is_foreground
            win = find_msfs_window()
            if win is not None:
                note = f"could not bring MSFS to the front, {label} NOT sent"
                for _ in range(5):
                    if not is_foreground(win):
                        focus_window(win)
                        time.sleep(0.4)
                    if is_foreground(win):          # never type into another program
                        InputController(window=find_msfs_window, dry_run=False).press_key(key, hold=hold)
                        note = f"{label} sent to {win.title}"
                        break
                    time.sleep(0.2)
        except Exception as e:  # noqa: BLE001 - a missed key press must never stop the flight
            note = f"error: {e}"
        write_log(note)
    threading.Thread(target=work, daemon=True).start()


def write_log(note: str) -> None:
    try:
        LOG.parent.mkdir(exist_ok=True)
        with LOG.open("a", encoding="utf-8") as f:
            f.write(time.strftime("%H:%M:%S ") + note + "\n")
    except OSError:
        pass
