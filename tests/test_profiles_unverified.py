"""An unverified profile gives way to the sim's design speeds; a verified one does not."""
from pathlib import Path

from mfs_pilot import profile as prof

PROFILES = Path(__file__).resolve().parent.parent / "profiles"


class Sim:
    def __init__(self, title, **v):
        self.title, self.v = title, v

    def detect_aircraft_title(self):
        return self.title

    def read_var(self, name, unit=None):
        return self.v.get(name.replace("DESIGN SPEED ", "").replace(" ", "_").lower())


def written(stem):
    return prof.load(PROFILES / f"{stem}.json")


def test_sim_speeds_win_over_unverified_profile():
    ac = prof.derive_profile(Sim("Cessna 152 Asobo", vs0=38.0, vs1=45.0, vc=105.0), PROFILES)
    p = written("cessna_152")
    assert (ac.v_stall_clean, ac.v_cruise, ac.vr) == (45.0, 105.0, 54.0)
    assert ac.v_ref == 49.4 and ac.v_app == 57.4
    assert (ac.name, ac.start_sequence, ac.max_bank_deg) == (p.name, p.start_sequence, p.max_bank_deg)
    assert "v_ref" in ac.extra["speeds_from_sim"]


def test_profile_fills_what_the_sim_does_not_give():
    p = written("cessna_208")
    ac = prof.derive_profile(Sim("Cessna 208B Grand Caravan", vs1=65.0), PROFILES)
    assert ac.v_stall_clean == 65.0
    assert (ac.v_ref, ac.v_app, ac.v_cruise) == (p.v_ref, p.v_app, p.v_cruise)


def test_silent_sim_leaves_the_profile_speeds():
    p = written("sr22")
    ac = prof.derive_profile(Sim("Cirrus SR22"), PROFILES)
    assert (ac.vr, ac.v_climb, ac.v_app, ac.v_cruise) == (p.vr, p.v_climb, p.v_app, p.v_cruise)
    assert ac.extra["speeds_from_sim"] == []


def test_conflicting_written_figures_give_way():
    ac = prof.derive_profile(Sim("Cessna 152", vs1=62.0), PROFILES)   # above the written v_ref
    assert ac.v_stall_clean < ac.v_ref <= ac.v_app < ac.v_cruise
    assert ac.vr < ac.v_climb


def test_verified_profile_keeps_priority():
    ac = prof.derive_profile(Sim("Cessna 172 Skyhawk", vs0=30.0, vs1=40.0, vc=99.0), PROFILES)
    assert ac == written("cessna_172")
