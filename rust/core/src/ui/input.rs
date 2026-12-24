//! Keyboard and mouse input to MSFS via SendInput scan codes (Python: ui/input.py). Dry-run by
//! default; a kill hotkey (F12) disables all input. Tests never send real input.

use super::window::WindowInfo;

/// Key name to (scan code, extended flag).
pub fn scan_code(key: &str) -> Option<(u16, bool)> {
    Some(match key {
        "esc" => (0x01, false),
        "1" => (0x02, false),
        "2" => (0x03, false),
        "3" => (0x04, false),
        "4" => (0x05, false),
        "5" => (0x06, false),
        "6" => (0x07, false),
        "7" => (0x08, false),
        "8" => (0x09, false),
        "9" => (0x0A, false),
        "0" => (0x0B, false),
        "backspace" => (0x0E, false),
        "tab" => (0x0F, false),
        "enter" => (0x1C, false),
        "numpad_enter" => (0x1C, true),
        "ctrl" => (0x1D, false),
        "shift" => (0x2A, false),
        "alt" => (0x38, false),
        "space" => (0x39, false),
        "`" => (0x29, false),
        ";" => (0x27, false),
        "'" => (0x28, false),
        "," => (0x33, false),
        "." => (0x34, false),
        "scrolllock" => (0x46, false),
        "capslock" => (0x3A, false),
        "f1" => (0x3B, false),
        "f2" => (0x3C, false),
        "f3" => (0x3D, false),
        "f4" => (0x3E, false),
        "f5" => (0x3F, false),
        "f6" => (0x40, false),
        "f7" => (0x41, false),
        "f8" => (0x42, false),
        "f9" => (0x43, false),
        "f10" => (0x44, false),
        "f11" => (0x57, false),
        "f12" => (0x58, false),
        "up" => (0x48, true),
        "down" => (0x50, true),
        "left" => (0x4B, true),
        "right" => (0x4D, true),
        "pageup" => (0x49, true),
        "pagedown" => (0x51, true),
        "home" => (0x47, true),
        "end" => (0x4F, true),
        "insert" => (0x52, true),
        "delete" => (0x53, true),
        "num0" => (0x52, false),
        "num1" => (0x4F, false),
        "num2" => (0x50, false),
        "num3" => (0x51, false),
        "num4" => (0x4B, false),
        "num5" => (0x4C, false),
        "num6" => (0x4D, false),
        "num7" => (0x47, false),
        "num8" => (0x48, false),
        "num9" => (0x49, false),
        "q" => (0x10, false),
        "w" => (0x11, false),
        "e" => (0x12, false),
        "r" => (0x13, false),
        "t" => (0x14, false),
        "y" => (0x15, false),
        "u" => (0x16, false),
        "i" => (0x17, false),
        "o" => (0x18, false),
        "p" => (0x19, false),
        "a" => (0x1E, false),
        "s" => (0x1F, false),
        "d" => (0x20, false),
        "f" => (0x21, false),
        "g" => (0x22, false),
        "h" => (0x23, false),
        "j" => (0x24, false),
        "k" => (0x25, false),
        "l" => (0x26, false),
        "z" => (0x2C, false),
        "x" => (0x2D, false),
        "c" => (0x2E, false),
        "v" => (0x2F, false),
        "b" => (0x30, false),
        "n" => (0x31, false),
        "m" => (0x32, false),
        _ => return None,
    })
}

pub const VK_F12: i32 = 0x7B;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Button {
    Left,
    Right,
    Middle,
}

/// One low-level event.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Raw {
    KeyDown(u16, bool),
    KeyUp(u16, bool),
    /// Absolute screen pixel.
    Move(i32, i32),
    MouseDown(Button),
    MouseUp(Button),
    Wheel(i32),
}

#[derive(Clone, Debug, PartialEq, Eq)]
pub enum InputError {
    /// The user pressed the kill hotkey; input stays disabled.
    Killed,
    Other(String),
}

impl std::fmt::Display for InputError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            InputError::Killed => f.write_str("kill hotkey pressed; input disabled"),
            InputError::Other(m) => f.write_str(m),
        }
    }
}

/// The outside world of the controller.
pub trait InputBackend {
    fn send(&mut self, event: Raw) -> Result<(), String>;
    fn kill_pressed(&mut self) -> bool;
    fn window(&mut self) -> Option<WindowInfo>;
    fn focus(&mut self) {}
    fn sleep(&mut self, seconds: f64);
}

pub struct InputController<B: InputBackend> {
    pub backend: B,
    /// Nothing is sent; actions are only recorded in `log`.
    pub dry_run: bool,
    pub killed: bool,
    pub log: Vec<String>,
}

impl<B: InputBackend> InputController<B> {
    pub fn new(backend: B, dry_run: bool) -> Self {
        InputController { backend, dry_run, killed: false, log: Vec::new() }
    }

    pub fn check_kill(&mut self) -> Result<(), InputError> {
        self.killed |= self.backend.kill_pressed();
        if self.killed { Err(InputError::Killed) } else { Ok(()) }
    }

    pub fn reset_kill(&mut self) {
        self.killed = false;
    }

    fn send(&mut self, event: Raw) -> Result<(), InputError> {
        self.backend.send(event).map_err(InputError::Other)
    }

    /// Press and release `key`, held `hold` seconds (Python default 0.06).
    pub fn press_key(&mut self, key: &str, hold: f64, modifiers: &[&str]) -> Result<(), InputError> {
        self.check_kill()?;
        let code = |k: &str| {
            scan_code(&k.to_lowercase()).ok_or_else(|| InputError::Other(format!("unknown key '{k}'")))
        };
        let main = code(key)?;
        let mods = modifiers.iter().map(|m| code(m)).collect::<Result<Vec<_>, _>>()?;
        self.log.push(format!("key {} {modifiers:?} {hold}", key.to_lowercase()));
        if self.dry_run {
            return Ok(());
        }
        self.backend.focus();
        for &(c, e) in &mods {
            self.send(Raw::KeyDown(c, e))?;
        }
        self.send(Raw::KeyDown(main.0, main.1))?;
        self.backend.sleep(hold.max(0.01));
        self.send(Raw::KeyUp(main.0, main.1))?;
        for &(c, e) in mods.iter().rev() {
            self.send(Raw::KeyUp(c, e))?;
        }
        Ok(())
    }

    /// Letters, digits, space, "." and "," (case ignored).
    pub fn type_text(&mut self, text: &str) -> Result<(), InputError> {
        for ch in text.to_lowercase().chars() {
            let key = if ch == ' ' { "space".to_string() } else { ch.to_string() };
            if scan_code(&key).is_none() {
                return Err(InputError::Other(format!("cannot type '{ch}'")));
            }
            self.press_key(&key, 0.04, &[])?;
            if !self.dry_run {
                self.backend.sleep(0.03);
            }
        }
        Ok(())
    }

    fn screen_point(&mut self, x: f64, y: f64) -> Result<(i32, i32), InputError> {
        let window = self.backend.window().ok_or_else(|| InputError::Other("no MSFS window".into()))?;
        Ok(window.to_screen(x, y))
    }

    /// Click at a client-area pixel of the game window.
    pub fn click(&mut self, x: f64, y: f64, button: Button) -> Result<(), InputError> {
        self.check_kill()?;
        self.log.push(format!("click {} {} {button:?}", x as i64, y as i64));
        if self.dry_run {
            return Ok(());
        }
        self.backend.focus();
        let (sx, sy) = self.screen_point(x, y)?;
        self.send(Raw::Move(sx, sy))?;
        self.backend.sleep(0.05);
        self.send(Raw::MouseDown(button))?;
        self.backend.sleep(0.05);
        self.send(Raw::MouseUp(button))
    }

    pub fn move_to(&mut self, x: f64, y: f64) -> Result<(), InputError> {
        self.check_kill()?;
        self.log.push(format!("move {} {}", x as i64, y as i64));
        if self.dry_run {
            return Ok(());
        }
        self.backend.focus();
        let (sx, sy) = self.screen_point(x, y)?;
        self.send(Raw::Move(sx, sy))
    }

    pub fn scroll(&mut self, clicks: i32) -> Result<(), InputError> {
        self.check_kill()?;
        self.log.push(format!("scroll {clicks}"));
        if self.dry_run {
            return Ok(());
        }
        self.send(Raw::Wheel(clicks))
    }
}

/// The real Windows backend: SendInput, F12 kill switch, the MSFS window.
#[cfg(windows)]
#[derive(Default)]
pub struct WinInput;

#[cfg(windows)]
impl InputBackend for WinInput {
    fn send(&mut self, event: Raw) -> Result<(), String> {
        use windows::Win32::UI::Input::KeyboardAndMouse::*;
        use windows::Win32::UI::WindowsAndMessaging::{GetSystemMetrics, SM_CXSCREEN, SM_CYSCREEN};

        let key = |scan: u16, extended: bool, up: bool| {
            let mut flags = KEYEVENTF_SCANCODE;
            if up {
                flags |= KEYEVENTF_KEYUP;
            }
            if extended {
                flags |= KEYEVENTF_EXTENDEDKEY;
            }
            INPUT {
                r#type: INPUT_KEYBOARD,
                Anonymous: INPUT_0 { ki: KEYBDINPUT { wScan: scan, dwFlags: flags, ..Default::default() } },
            }
        };
        let mouse = |dx: i32, dy: i32, data: u32, flags: MOUSE_EVENT_FLAGS| INPUT {
            r#type: INPUT_MOUSE,
            Anonymous: INPUT_0 { mi: MOUSEINPUT { dx, dy, mouseData: data, dwFlags: flags, ..Default::default() } },
        };
        let flags_of = |b: Button| match b {
            Button::Left => (MOUSEEVENTF_LEFTDOWN, MOUSEEVENTF_LEFTUP),
            Button::Right => (MOUSEEVENTF_RIGHTDOWN, MOUSEEVENTF_RIGHTUP),
            Button::Middle => (MOUSEEVENTF_MIDDLEDOWN, MOUSEEVENTF_MIDDLEUP),
        };
        let input = match event {
            Raw::KeyDown(c, e) => key(c, e, false),
            Raw::KeyUp(c, e) => key(c, e, true),
            Raw::Move(x, y) => {
                let size = |m| (unsafe { GetSystemMetrics(m) } - 1).max(1) as i64;
                let nx = (x as i64 * 65535 / size(SM_CXSCREEN)) as i32;
                let ny = (y as i64 * 65535 / size(SM_CYSCREEN)) as i32;
                mouse(nx, ny, 0, MOUSEEVENTF_MOVE | MOUSEEVENTF_ABSOLUTE)
            }
            Raw::MouseDown(b) => mouse(0, 0, 0, flags_of(b).0),
            Raw::MouseUp(b) => mouse(0, 0, 0, flags_of(b).1),
            Raw::Wheel(n) => mouse(0, 0, (n * 120) as u32, MOUSEEVENTF_WHEEL),
        };
        if unsafe { SendInput(&[input], std::mem::size_of::<INPUT>() as i32) } == 0 {
            return Err("Windows did not accept the input (SendInput returned 0)".into());
        }
        Ok(())
    }

    fn kill_pressed(&mut self) -> bool {
        use windows::Win32::UI::Input::KeyboardAndMouse::GetAsyncKeyState;
        unsafe { GetAsyncKeyState(VK_F12) as u16 & 0x8000 != 0 }
    }

    fn window(&mut self) -> Option<WindowInfo> {
        super::window::find_msfs_window()
    }

    fn sleep(&mut self, seconds: f64) {
        std::thread::sleep(std::time::Duration::from_secs_f64(seconds));
    }
}
