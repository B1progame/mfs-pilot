from mfs_pilot.atc.menu import AtcOption
from mfs_pilot.cli import build_demo
from mfs_pilot.pilot import MenuAtc, Pilot
from mfs_pilot.ui.mission import MissionWatcher

PROMPT = "Press to acknowledge handoff and contact new center via radio"


class Bus:
    def __init__(self):
        self.alarms = {}

    def raise_alarm(self, key, level, text, sound=False):
        self.alarms[key] = text

    def push_event(self, *a, **kw):
        pass

    def clear_alarm(self, key):
        self.alarms.pop(key, None)


def test_ignored_enter_goes_to_atc_window_then_alarm_until_the_prompt_is_gone():
    done, screen = [], [PROMPT]
    w = MissionWatcher(read=lambda: screen[0], enter=lambda: done.append("enter"),
                       other=lambda: done.append("numpad"), fallback=lambda: done.append("atc"),
                       alarm=lambda text: done.append("alarm" if text else "clear"))
    for i in range(1, 8):
        w.check(10.0 * i)
    assert done == ["enter", "numpad", "enter", "atc", "atc", "atc", "alarm", "enter"]
    w.check(80.0)                       # after the alarm only now and then
    assert len(done) == 8
    screen[0] = None                    # game not visible: nothing is known, the alarm stays
    w.check(90.0)
    assert w.alarmed
    screen[0] = "Climb Reach 8000ft"
    w.check(100.0)
    assert done[-1] == "clear" and w.tries == 0


class Menu:
    def __init__(self, screens):
        self.screens, self.chosen, self.opens = list(screens), [], 0

    def open(self):
        self.opens += 1

    def close(self):
        self.opens += 1

    def wait_for_menu(self):
        return self.screens.pop(0) if self.screens else []

    def wait_for_menu_change(self, timeout=8.0):
        return self.screens.pop(0) if self.screens else None

    def choose(self, i):
        self.chosen.append(i)


def test_atc_window_chooses_acknowledge_then_contact():
    menu = Menu([[AtcOption(1, "Say again"), AtcOption(2, "Acknowledge handoff")],
                 [AtcOption(1, "Contact Frankfurt Center")]])
    assert MenuAtc(menu).acknowledge(lambda _t: None)
    assert menu.chosen == [2, 1] and menu.opens == 2


def test_atc_window_that_was_already_open_is_reopened():
    menu = Menu([[], [AtcOption(3, "Bestätigen")]])
    assert MenuAtc(menu).acknowledge(lambda _t: None)
    assert menu.chosen == [3]


def test_altimeter_is_set_checked_and_reported_when_it_will_not_move():
    sim, ac, plan = build_demo("c172", seed=1)[:3]
    events = []
    sim.event = lambda name, value=None: events.append((name, value)) or True
    bus = Bus()
    p = Pilot(sim, ac, plan, bus=bus)
    st = sim.read()
    st.raw = {"slp": 998.0, "baro": 1013.25}
    st.alt_msl_ft = 3000.0
    for i in range(6):
        st.t = 100.0 * (i + 1)
        p._altimeter(st)
    assert events[:2] == [("BAROMETRIC", None), ("KOHLSMAN_SET", 15968)]
    assert "altimeter" in bus.alarms
    st.raw["baro"], st.t = 998.0, 2000.0
    p._altimeter(st)
    assert not bus.alarms and len(events) == 5

    st.alt_msl_ft, st.raw["baro"], st.t = 24000.0, 1013.25, 3000.0
    p._altimeter(st)
    assert len(events) == 5              # standard pressure up there is right
