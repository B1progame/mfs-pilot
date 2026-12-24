//! The radio as the pilot uses it, against a scripted ATC window. No keys, no game.

use mfs_core::atc::agent::{AgentIo, AtcAgent};
use mfs_core::atc::menu::AtcOption;
use mfs_core::pilot::services::Atc;

struct Window {
    menus: Vec<Vec<&'static str>>,
    chosen: Vec<u32>,
    open: i32,
    t: f64,
}

impl AgentIo for Window {
    fn read(&mut self) -> Result<Vec<AtcOption>, String> {
        let menu = self.menus.get(self.chosen.len());
        Ok(menu.map_or(Vec::new(), |m| m.iter().enumerate().map(|(i, t)| AtcOption::new(i as u32 + 1, t)).collect()))
    }
    fn choose(&mut self, index: u32) {
        self.chosen.push(index);
    }
    fn open_menu(&mut self) {
        self.open += 1;
    }
    fn close_menu(&mut self) {
        self.open -= 1;
    }
    fn text(&mut self) -> Option<String> {
        Some("Taxi to runway 27 via alpha, bravo".into())
    }
    fn sleep(&mut self, seconds: f64) {
        self.t += seconds;
    }
    fn now(&mut self) -> f64 {
        self.t
    }
}

fn radio(menus: Vec<Vec<&'static str>>) -> AtcAgent<Window> {
    AtcAgent::new(Window { menus, chosen: Vec::new(), open: 0, t: 0.0 })
}

#[test]
fn a_request_chooses_acknowledges_and_returns_the_clearance() {
    let mut a = radio(vec![vec!["Request taxi", "Cancel"], vec!["Acknowledge taxi instructions"]]);
    let c = Atc::request(&mut a, "taxi").unwrap().unwrap();
    assert_eq!(a.io.chosen, [1, 1]);
    assert_eq!(c.runway.as_deref(), Some("27"));
    assert_eq!(a.io.open, 0);
}

#[test]
fn divert_without_a_fitting_line_says_so_and_closes() {
    let mut a = radio(vec![vec!["Tune radio"]]);
    let (status, _) = a.ask_divert("LSZR", false, &mut |_| {});
    assert_eq!(status, "no_option");
    assert!(a.io.chosen.is_empty() && a.io.open == 0);
}
