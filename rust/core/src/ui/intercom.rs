//! Key presses into MSFS: Enter confirms the game's prompts (Python: ui/intercom.py).
//! Each press runs on its own thread so the control loop never waits for the window switch.

use std::io::Write;
use std::path::{Path, PathBuf};
use std::time::Duration;

use super::input::{InputController, WinInput};
use super::window::{find_msfs_window, focus_window, is_foreground};

pub fn press_enter(log: PathBuf) {
    press_in_msfs("enter", "Enter", 0.25, log);
}

pub fn press_numpad_enter(log: PathBuf) {
    press_in_msfs("numpad_enter", "Numpad Enter", 0.25, log);
}

/// ScrollLock, the game's default key for the ATC window.
pub fn open_atc_window(log: PathBuf) {
    press_in_msfs("scrolllock", "ATC window key", 0.1, log);
}

pub fn press_in_msfs(key: &'static str, label: &'static str, hold: f64, log: PathBuf) {
    std::thread::spawn(move || {
        let mut note = "MSFS window not found".to_string();
        if let Some(win) = find_msfs_window() {
            note = format!("could not bring MSFS to the front, {label} NOT sent");
            for _ in 0..5 {
                if !is_foreground(&win) {
                    focus_window(&win);
                    std::thread::sleep(Duration::from_millis(400));
                }
                // never type into another program
                if is_foreground(&win) {
                    note = match InputController::new(WinInput, false).press_key(key, hold, &[]) {
                        Ok(()) => format!("{label} sent to {}", win.title),
                        Err(e) => format!("error: {e}"),
                    };
                    break;
                }
                std::thread::sleep(Duration::from_millis(200));
            }
        }
        write_log(&log, &note);
    });
}

/// Append one line with the UTC time (Python writes local time).
pub fn write_log(path: &Path, note: &str) {
    let secs = std::time::SystemTime::now().duration_since(std::time::UNIX_EPOCH).map_or(0, |d| d.as_secs()) % 86400;
    let line = format!("{:02}:{:02}:{:02}Z {note}", secs / 3600, secs / 60 % 60, secs % 60);
    let written = path.parent().map_or(Ok(()), std::fs::create_dir_all).and_then(|_| {
        writeln!(std::fs::OpenOptions::new().create(true).append(true).open(path)?, "{line}")
    });
    if let Err(e) = written {
        eprintln!("intercom log not written: {e}");
    }
}
