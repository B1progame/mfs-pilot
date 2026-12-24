//! Input in dry-run or with a fake backend (never real), and the mission watcher against Python.
use mfs_core::ui::input::{Button, InputBackend, InputController, InputError, Raw};
use mfs_core::ui::mission::{assigned_altitude, wants_enter, MissionActions, MissionWatcher};
use mfs_core::ui::window::WindowInfo;
use mfs_core::ui::Image;
use serde_json::Value;

#[derive(Default)]
struct Fake {
    sent: Vec<Raw>,
    kill: bool,
}

impl InputBackend for Fake {
    fn send(&mut self, event: Raw) -> Result<(), String> {
        self.sent.push(event);
        Ok(())
    }
    fn kill_pressed(&mut self) -> bool {
        self.kill
    }
    fn window(&mut self) -> Option<WindowInfo> {
        Some(WindowInfo { client: (100, 50, 900, 650), ..Default::default() })
    }
    fn sleep(&mut self, _: f64) {}
}

#[test]
fn keys_clicks_dry_run_and_kill_switch() {
    let mut dry = InputController::new(Fake::default(), true);
    dry.type_text("Ab 1").unwrap();
    dry.click(5.0, 6.0, Button::Left).unwrap();
    assert!(dry.backend.sent.is_empty() && dry.log.len() == 5);
    let mut live = InputController::new(Fake::default(), false);
    live.press_key("A", 0.06, &["ctrl"]).unwrap();
    live.click(10.0, 20.0, Button::Left).unwrap();
    assert_eq!(
        live.backend.sent,
        [
            Raw::KeyDown(0x1D, false),
            Raw::KeyDown(0x1E, false),
            Raw::KeyUp(0x1E, false),
            Raw::KeyUp(0x1D, false),
            Raw::Move(110, 70),
            Raw::MouseDown(Button::Left),
            Raw::MouseUp(Button::Left),
        ]
    );
    assert!(live.type_text("?").is_err());
    live.backend.kill = true;
    assert_eq!(live.press_key("a", 0.06, &[]), Err(InputError::Killed));
    live.backend.kill = false;
    assert_eq!(live.scroll(1), Err(InputError::Killed));
}

#[test]
fn crop_is_clamped() {
    let mut image = Image::new(4, 3);
    image.data[(4 + 2) * 3] = 7;
    let part = image.crop(2, 1, 99, 99);
    assert_eq!((part.width, part.height, part.data[0]), (2, 2, 7));
}

#[derive(Default)]
struct Game {
    text: Option<String>,
    calls: Vec<&'static str>,
}

impl MissionActions for Game {
    fn read(&mut self) -> Option<String> {
        self.text.clone()
    }
    fn enter(&mut self) -> Result<(), String> {
        self.calls.push("enter");
        Ok(())
    }
    fn other(&mut self) -> Result<(), String> {
        self.calls.push("other");
        Ok(())
    }
    fn has_fallback(&self) -> bool {
        true
    }
    fn fallback(&mut self) -> Result<bool, String> {
        self.calls.push("fallback");
        Ok(true)
    }
    fn alarm(&mut self, text: Option<&str>) -> Result<(), String> {
        self.calls.push(if text.is_some() { "alarm on" } else { "alarm off" });
        Ok(())
    }
}

#[test]
fn mission_watcher_matches_python() {
    let data: Value = serde_json::from_str(include_str!("data/mission_traces.json")).unwrap();
    for t in data["texts"].as_array().unwrap() {
        let text = t[0].as_str().unwrap();
        assert_eq!(wants_enter(text), t[1].as_bool().unwrap(), "{text}");
        assert_eq!(assigned_altitude(text), t[2].as_f64(), "{text}");
    }
    let mut watcher = MissionWatcher::new(Game::default());
    for s in data["watch"].as_array().unwrap() {
        watcher.actions.text = s["text"].as_str().map(str::to_string);
        watcher.actions.calls.clear();
        watcher.check(s["now"].as_f64().unwrap());
        let calls: Vec<&str> = s["calls"].as_array().unwrap().iter().map(|v| v.as_str().unwrap()).collect();
        assert_eq!(watcher.actions.calls, calls, "{s}");
        assert_eq!(watcher.pending, s["pending"].as_bool().unwrap(), "{s}");
        assert_eq!(watcher.tries as u64, s["tries"].as_u64().unwrap(), "{s}");
        assert_eq!(watcher.altitude_ft, s["alt"].as_f64(), "{s}");
    }
}
