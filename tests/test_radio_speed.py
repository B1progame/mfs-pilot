from mfs_pilot.atc.menu import AtcMenu, AtcOption
from mfs_pilot.ui.mission import MissionWatcher, prompts

RADIO = "Press to acknowledge handoff and contact new center via radio"
CABIN = "Press to informpassengers of cruisestatusvia intercom"
BOTH = f"Mission Steps Cruise {RADIO} {CABIN} Reach 12000ft Hold ALT N to skip to descent"


def watcher(screen, **kw):
    keys = []
    w = MissionWatcher(read=lambda: screen[0], enter=lambda: keys.append("enter"),
                       other=lambda: keys.append("numpad"), **kw)
    return w, keys


def test_prompts_are_recognised_without_spaces_and_only_in_the_panel():
    assert prompts(BOTH) == {"radio", "intercom"}
    assert prompts("Press towelcomepassengers via intercom Stopbeforeholdshort line") == {"intercom"}
    assert prompts("Press CTRL torelease parkingbrakes | via radio") == set()
    assert prompts("Climb Reach 8000ft | Press to contact tower via radio") == set()
    assert prompts("Hold ALT N to skip to takeoff") == set()


def test_no_second_key_while_our_call_is_on_the_air():
    screen = [RADIO + " | "]
    w, keys = watcher(screen)
    w.check(10.0)
    screen[0] = RADIO + " | YOU Denver Center, Cessna N84278"
    for t in (13.0, 17.0, 21.0, 25.0):
        w.check(t)
    assert keys == ["enter"]
    screen[0] = RADIO + " | "           # call over, prompt still listed
    w.check(26.0)
    assert keys == ["enter"]
    w.check(28.0)
    assert keys == ["enter", "numpad"]


def test_second_prompt_follows_quickly_and_one_bad_read_changes_nothing():
    screen = [BOTH]
    w, keys = watcher(screen)
    w.check(10.0)
    screen[0] = "Mission Steps"          # one unreadable frame
    w.check(11.0)
    screen[0] = BOTH
    w.check(12.0)
    assert keys == ["enter"]
    screen[0] = "Mission Steps " + CABIN  # radio answered, cabin still waits
    for t in (13.0, 14.0, 15.0, 16.0):
        w.check(t)
    assert keys == ["enter", "enter"]    # about 2 s after the change, not another full retry wait


def test_the_enter_key_that_worked_is_used_first_next_time():
    screen = [RADIO]
    w, keys = watcher(screen)
    w.check(10.0)
    w.check(17.0)
    screen[0] = "Mission Steps"
    w.check(30.0)
    screen[0] = CABIN
    w.check(31.0)
    assert keys == ["enter", "numpad", "numpad"]


def test_useless_atc_window_is_not_tried_again_for_the_prompt():
    calls = []
    w, keys = watcher([RADIO], fallback=lambda: calls.append("atc") or False, alarm=lambda t: calls.append(t))
    for i in range(1, 6):
        w.check(10.0 * i)
    assert calls.count("atc") == 1 and w.alarmed and len(keys) == 4    # alarm one try after the window failed


class Clock:
    t = 0.0

    def __call__(self):
        return self.t

    def sleep(self, s):
        self.t += s


class Keys:
    def __init__(self):
        self.sent = []

    def press_key(self, k):
        self.sent.append(k)


def test_atc_window_that_never_opens_stops_costing_time_and_recovers():
    clock, keys, screen = Clock(), Keys(), [[]]
    m = AtcMenu(lambda: "frame", None, keys=keys, open_key="scrolllock", reader=lambda _i: screen[0],
                sleep=clock.sleep, clock=clock)
    for _ in range(2):
        m.open()
        assert m.wait_for_menu() == []
        m.close()
    assert m.unavailable and clock.t < 8.0
    before, sent = clock.t, len(keys.sent)
    m.open()
    assert m.wait_for_menu() == [] and clock.t == before and len(keys.sent) == sent
    clock.t += 601.0
    screen[0] = [AtcOption(1, "Acknowledge")]
    m.open()
    assert m.wait_for_menu() and not m.unavailable


def test_game_out_of_sight_does_not_count_against_the_atc_key():
    clock = Clock()
    m = AtcMenu(lambda: None, None, keys=Keys(), sleep=clock.sleep, clock=clock)
    for _ in range(3):
        m.open()
        m.wait_for_menu()
    assert not m.unavailable
