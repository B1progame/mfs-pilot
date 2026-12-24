"""Every shipped profile is sane and typical MSFS titles pick the intended one."""
from pathlib import Path

import pytest

from mfs_pilot import profile as prof

PROFILES = Path(__file__).resolve().parent.parent / "profiles"
FILES = sorted(PROFILES.glob("*.json"))


@pytest.mark.parametrize("path", FILES, ids=lambda p: p.stem)
def test_sane_values(path):
    ac = prof.load(path)  # also runs validate()
    assert ac.v_stall_clean < ac.v_ref <= ac.v_app < ac.v_cruise
    assert ac.v_stall_clean < ac.vr < ac.v_climb < ac.v_cruise
    assert 30 <= ac.v_stall_clean <= 160
    assert ac.v_app <= 1.75 * ac.v_stall_clean
    assert ac.v_flap_extend > ac.v_stall_clean
    assert ac.engines <= 4
    if "vne_kt" in ac.extra:
        assert ac.extra["vne_kt"] > max(ac.v_cruise, ac.v_flap_extend)


def test_no_match_string_is_shared():
    seen = {}
    for f in FILES:
        for m in prof.load(f).title_match:
            key = m.lower().strip()
            assert key not in seen, f"{key!r} in {seen.get(key)} and {f.stem}"
            seen[key] = f.stem


def test_every_match_string_picks_its_own_profile():
    for f in FILES:
        ac = prof.load(f)
        for m in ac.title_match:
            assert prof.load_for_title(f"Asobo {m} livery", PROFILES).name == ac.name, m


@pytest.mark.parametrize("title,stem", [
    ("Cessna 152 Asobo", "cessna_152"),
    ("Cessna Skyhawk G1000 Asobo", "cessna_172"),
    ("Cessna 172 Skyhawk G1000 NXi", "cessna_172"),
    ("Cessna 182T Skylane", "cessna_182"),
    ("Cessna 185F Skywagon", "cessna_185"),
    ("Cessna 208B Grand Caravan EX", "cessna_208"),
    ("Bonanza G36 Asobo", "bonanza_g36"),
    ("Beechcraft Baron G58", "baron_g58"),
    ("Beechcraft King Air 350i Asobo", "king_air_350"),
    ("Beechcraft King Air C90 GTX", "king_air_c90"),
    ("DA40 NG Asobo", "da40"),
    ("DA40-TDI", "da40"),
    ("DA42 NG", "da42"),
    ("DA62 Asobo", "da62"),
    ("Cirrus SR22T G6", "sr22"),
    ("Cirrus SF50 Vision Jet", "sf50"),
    ("TBM 930 Asobo", "tbm930"),
    ("Pilatus PC-12 NGX", "pc12"),
    ("Pilatus PC-6/B2-H4 Turbo Porter", "pc6"),
    ("Pilatus PC-24", "pc24"),
    ("DHC-6 Twin Otter 300", "dhc6"),
    ("DHC-3 Otter", "dhc3"),
    ("ATR 42-600", "atr42"),
    ("ATR 72-600F", "atr72"),
    ("Citation CJ4 Asobo", "cj4"),
    ("Cessna Citation Longitude", "citation_longitude"),
    ("Airbus A320neo Asobo", "a320"),
    ("Airbus A321LR", "a321"),
    ("Airbus A330-200", "a330"),
    ("Airbus A330-743L BelugaXL", "beluga_xl"),
    ("Extra EA330LT", "extra_330"),
    ("Boeing 737 MAX 8", "b737_max"),
    ("Boeing 747-8i Asobo", "b747_8"),
    ("Boeing 747-400 LCF Dreamlifter", "dreamlifter"),
    ("Boeing 787-10 Asobo", "b787"),
    ("Douglas DC-3", "dc3"),
    ("CubCrafters NXCub", "nxcub"),
    ("CubCrafters XCub", "xcub"),
    ("Aviat Husky A-1C", "husky"),
])
def test_typical_titles(title, stem):
    want = prof.load(PROFILES / f"{stem}.json").name
    assert prof.load_for_title(title, PROFILES).name == want
