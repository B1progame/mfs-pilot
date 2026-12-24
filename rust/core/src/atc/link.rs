//! The radio wired to the flight loop (Python: `MenuAtc` in pilot.py): [`AtcAgent`] as
//! [`pilot::services::Atc`](crate::pilot::services::Atc). Never tried against the game.

use super::agent::{AgentIo, AtcAgent};
use super::menu::{pick_ack_option, AtcMenu, AtcOption, MenuIo};
use super::policy::{choose_option, goals_for, parse_clearance, AtcGoal};
use crate::pilot::services::{Atc, Clearance};
use crate::ui::ocr::{normalize, Ocr};

/// The ATC menu read by OCR, as the agent's radio.
impl<I: MenuIo, O: Ocr> AgentIo for AtcMenu<I, O> {
    fn read(&mut self) -> Result<Vec<AtcOption>, String> {
        Ok(self.read_options())
    }
    fn choose(&mut self, index: u32) {
        if let Err(e) = AtcMenu::choose(self, index) {
            eprintln!("atc choose {index}: {e}");
        }
    }
    fn open_menu(&mut self) {
        if let Err(e) = self.open() {
            eprintln!("atc menu key: {e}");
        }
    }
    fn close_menu(&mut self) {
        self.close();
    }
    fn sleep(&mut self, seconds: f64) {
        self.io.sleep(seconds);
    }
    fn now(&mut self) -> f64 {
        self.io.now()
    }
}

const REFUSED: [&str; 8] =
    ["unable", "negative", "denied", "not available", "nicht moglich", "abgelehnt", "negativ", "nicht verfugbar"];
const APPROVED: [&str; 4] = ["cleared", "approved", "genehmigt", "freigegeben"];

impl<I: AgentIo> AtcAgent<I> {
    /// The first menu that shows up (different from `previous`), or nothing after `timeout`.
    fn menu(&mut self, timeout: f64, previous: Option<&[AtcOption]>) -> Vec<AtcOption> {
        let end = self.io.now() + timeout;
        loop {
            let opts = self.io.read().unwrap_or_default();
            if !opts.is_empty() && previous.is_none_or(|p| p != opts.as_slice()) {
                return opts;
            }
            if self.io.now() >= end {
                return Vec::new();
            }
            self.io.sleep(self.poll);
        }
    }

    fn answer_handoff(&mut self, note: &mut dyn FnMut(&str)) -> bool {
        self.io.open_menu();
        let mut opts = self.menu(self.wait, None);
        if opts.is_empty() {
            // the window may have been open already, so the key closed it
            self.io.open_menu();
            opts = self.menu(self.wait, None);
        }
        note(&format!("ATC window: {:?}", opts.iter().map(|o| (o.index, &o.text)).collect::<Vec<_>>()));
        if opts.is_empty() {
            return false;
        }
        let mut done: Vec<String> = Vec::new();
        for _ in 0..3 {
            let Some(pick) = pick_ack_option(&opts, normalize).cloned() else { break };
            if done.contains(&pick.text) {
                break;
            }
            note(&format!("ATC window: choosing {}. {}", pick.index, pick.text));
            self.io.choose(pick.index);
            done.push(pick.text);
            opts = self.menu(8.0, Some(&opts));
            if opts.is_empty() {
                break;
            }
        }
        self.io.close_menu();
        !done.is_empty()
    }

    fn divert_talk(&mut self, icao: &str, emergency: bool, note: &mut dyn FnMut(&[String])) -> (&'static str, Option<String>) {
        use AtcGoal::*;
        let first: [AtcGoal; 4] = if emergency {
            [DeclareEmergency, NearestAirport, ChangeDestination, RequestLanding]
        } else {
            [NearestAirport, ChangeDestination, RequestLanding, DeclareEmergency]
        };
        let shown = |o: &[AtcOption]| o.iter().map(|o| format!("{}. {}", o.index, o.text)).collect::<Vec<_>>();
        let mut opts = self.menu(self.wait, None);
        note(&shown(&opts));
        if opts.is_empty() {
            return ("no_answer", None);
        }
        let Some((goal, idx)) = first.iter().find_map(|&g| choose_option(&opts, g, false).map(|i| (g, i))) else {
            return ("no_option", None);
        };
        self.io.choose(idx);
        let mut asked = matches!(goal, RequestLanding | DeclareEmergency);
        let mut listed = false;
        for _ in 0..4 {
            // submenus, then ATC's answer
            let next = self.menu(15.0, Some(&opts));
            let text = self.io.text();
            if let Some(t) = &text {
                let low = normalize(t);
                if REFUSED.iter().any(|w| low.contains(w)) {
                    return ("refused", text);
                }
                if APPROVED.iter().any(|w| low.contains(w)) || low.contains("landefreigabe") {
                    return ("approved", text);
                }
            }
            if next.is_empty() {
                break;
            }
            note(&shown(&next));
            let want = icao.to_lowercase();
            let ours = next.iter().find(|o| normalize(&o.text).contains(&want)).map(|o| o.index);
            let land = choose_option(&next, RequestLanding, false);
            let ack = choose_option(&next, Ack, false);
            if let (Some(i), false) = (ours, listed) {
                self.io.choose(i);
                listed = true;
                asked = true;
            } else if let Some(i) = land {
                self.io.choose(i);
                asked = true;
            } else if let (Some(i), true) = (ack, asked) {
                self.io.choose(i);
                return ("approved", text);
            } else {
                return (if asked { "no_answer" } else { "not_listed" }, text);
            }
            opts = next;
        }
        ("no_answer", None)
    }
}

impl<I: AgentIo> Atc for AtcAgent<I> {
    fn request(&mut self, goal: &str) -> Result<Option<Clearance>, String> {
        Ok(AtcAgent::request(self, goal, goals_for(goal)).map(|text| {
            let c = parse_clearance(&text);
            Clearance { runway: c.runway, taxiways: c.taxiways, text }
        }))
    }

    fn ask_divert(&mut self, icao: &str, emergency: bool, note: &mut dyn FnMut(&[String])) -> (String, Option<String>) {
        self.io.open_menu();
        let (status, text) = self.divert_talk(icao, emergency, note);
        self.io.close_menu();
        (status.to_string(), text)
    }

    fn acknowledge(&mut self, note: &mut dyn FnMut(&str)) -> bool {
        self.answer_handoff(note)
    }
}
