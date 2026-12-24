//! Reads ATC options and picks one per phase goal (Python: atc/agent.py).
//! Wired into the flight loop by `link.rs`.

use super::menu::AtcOption;
use super::policy::{choose_option, AtcGoal};

/// The radio as the agent sees it (CommBus reader with OCR fallback, or `AtcMenu`).
pub trait AgentIo {
    fn read(&mut self) -> Result<Vec<AtcOption>, String>;
    fn choose(&mut self, index: u32);
    fn open_menu(&mut self) {}
    fn close_menu(&mut self) {}
    /// The last spoken clearance text.
    fn text(&mut self) -> Option<String> {
        None
    }
    fn log(&mut self, _message: &str) {}
    fn sleep(&mut self, seconds: f64);
    fn now(&mut self) -> f64;
}

pub struct AtcAgent<I: AgentIo> {
    pub io: I,
    pub dry_run: bool,
    pub wait: f64,
    pub followup_wait: f64,
    pub poll: f64,
    pub max_acks: u32,
    pub history: Vec<String>,
}

impl<I: AgentIo> AtcAgent<I> {
    pub fn new(io: I) -> Self {
        AtcAgent { io, dry_run: false, wait: 6.0, followup_wait: 6.0, poll: 0.4, max_acks: 2, history: Vec::new() }
    }

    fn say(&mut self, message: String) {
        self.io.log(&message);
        self.history.push(message);
    }

    fn read(&mut self, timeout: f64, previous: Option<&[AtcOption]>) -> Vec<AtcOption> {
        let end = self.io.now() + timeout;
        loop {
            let opts = self.io.read().unwrap_or_else(|e| {
                self.say(format!("reader error: {e}"));
                Vec::new()
            });
            if !opts.is_empty() && previous.map_or(true, |p| p != opts.as_slice()) {
                return opts;
            }
            if self.io.now() >= end {
                return Vec::new();
            }
            self.io.sleep(self.poll);
        }
    }

    /// `goals` normally is `policy::goals_for(goal)`.
    pub fn request(&mut self, goal: &str, goals: &[AtcGoal]) -> Option<String> {
        self.io.open_menu();
        let opts = self.read(self.wait, None);
        if opts.is_empty() {
            self.say(format!("{goal}: no options visible"));
            self.io.close_menu();
            return None;
        }
        let Some((picked, idx)) = goals.iter().find_map(|&g| choose_option(&opts, g, false).map(|i| (g, i))) else {
            let names: Vec<&str> = goals.iter().map(|g| g.name()).collect();
            let texts: Vec<&str> = opts.iter().map(|o| o.text.as_str()).collect();
            self.say(format!("{goal}: no option matches {names:?} in {texts:?}"));
            self.io.close_menu();
            return None;
        };
        let text = opts.iter().find(|o| o.index == idx).map_or("?", |o| o.text.as_str()).to_string();
        if self.dry_run {
            self.say(format!("{goal}: DRY-RUN would choose {idx} '{text}' ({})", picked.name()));
            self.io.close_menu();
            return None;
        }
        self.say(format!("{goal}: choose {idx} '{text}'"));
        self.io.choose(idx);
        let mut prev = opts;
        for _ in 0..self.max_acks {
            let next = self.read(self.followup_wait, Some(&prev));
            if next.is_empty() {
                break;
            }
            let wanted = if goal == "taxi" { AtcGoal::AckTaxi } else { AtcGoal::Ack };
            let Some(ack) = choose_option(&next, wanted, true) else { break };
            self.say(format!("{goal}: ack {ack}"));
            self.io.choose(ack);
            prev = next;
        }
        self.io.close_menu();
        self.io.text()
    }
}
