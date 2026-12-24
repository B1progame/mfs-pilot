"""Aircraft profile loading, matching, validation and saving.

A profile is a JSON file whose keys are the fields of ``types.Aircraft``.
Keys starting with ``_`` (e.g. ``"_comment"``) are ignored.

start_sequence / shutdown_sequence entries (executed in order by the engine-start phase):
  {"event": "MIXTURE_RICH", "value": null, "wait": 0.5}            key event
  {"var": "GENERAL ENG THROTTLE LEVER POSITION:1", "unit": "percent", "value": 10, "wait": 0.2}
  {"input_event": "name", "value": 1, "wait": 0.5}                   MSFS 2024 input event (best effort)
Optional on any entry:
  "skip_if": {"var": "ELECTRICAL MASTER BATTERY", "unit": "bool", "gte": 0.5}   (also "lte"/"eq")
  "note": free text
"""
from __future__ import annotations

import dataclasses
import json
from pathlib import Path
from typing import Optional, Union

from .types import Aircraft

PathLike = Union[str, Path]

_FIELDS = {f.name: f for f in dataclasses.fields(Aircraft)}
_SIGN_FIELDS = ("elevator_sign", "aileron_sign", "rudder_sign", "steering_sign")
_FRACTION_FIELDS = ("flaps_takeoff", "flaps_approach", "flaps_landing", "climb_throttle",
                    "cruise_throttle", "mixture_cruise")
_POSITIVE_FIELDS = ("vr", "v_climb", "v_cruise", "v_app", "v_ref", "v_flap_extend",
                    "v_taxi_kt", "v_stall_clean", "max_bank_deg", "glide_deg")


class ProfileError(ValueError):
    pass


def validate(ac: Aircraft) -> Aircraft:
    """Raise ProfileError if the profile is inconsistent. Returns it for chaining."""
    errs = []
    if not ac.name:
        errs.append("name is empty")
    if not isinstance(ac.title_match, list) or not all(isinstance(s, str) for s in ac.title_match):
        errs.append("title_match must be a list of strings")
    if ac.engines < 1:
        errs.append("engines must be >= 1")
    for n in _POSITIVE_FIELDS:
        v = getattr(ac, n)
        if not isinstance(v, (int, float)) or v <= 0:
            errs.append(f"{n} must be > 0 (got {v!r})")
    for n in _FRACTION_FIELDS:
        v = getattr(ac, n)
        if not isinstance(v, (int, float)) or not 0.0 <= v <= 1.0:
            errs.append(f"{n} must be within 0..1 (got {v!r})")
    for n in _SIGN_FIELDS:
        if getattr(ac, n) not in (-1, 1):
            errs.append(f"{n} must be -1 or 1")
    if not ac.v_stall_clean < ac.v_ref <= ac.v_app:
        errs.append("expected v_stall_clean < v_ref <= v_app")
    if not ac.vr < ac.v_climb:
        errs.append("expected vr < v_climb")
    for seq_name in ("start_sequence", "shutdown_sequence"):
        seq = getattr(ac, seq_name)
        if not isinstance(seq, list):
            errs.append(f"{seq_name} must be a list")
            continue
        for i, step in enumerate(seq):
            if not isinstance(step, dict) or not any(k in step for k in ("event", "var", "input_event")):
                errs.append(f"{seq_name}[{i}] needs one of event/var/input_event")
    if not isinstance(ac.extra, dict):
        errs.append("extra must be an object")
    if errs:
        raise ProfileError(f"invalid profile {ac.name!r}: " + "; ".join(errs))
    return ac


def from_dict(data: dict) -> Aircraft:
    clean = {k: v for k, v in data.items() if not k.startswith("_")}
    unknown = sorted(set(clean) - set(_FIELDS))
    if unknown:
        raise ProfileError(f"unknown profile keys: {unknown}")
    if "name" not in clean or "title_match" not in clean:
        raise ProfileError("profile needs 'name' and 'title_match'")
    if isinstance(clean["title_match"], str):
        clean["title_match"] = [clean["title_match"]]
    return validate(Aircraft(**clean))


def to_dict(ac: Aircraft) -> dict:
    return dataclasses.asdict(ac)


def load(path: PathLike) -> Aircraft:
    p = Path(path)
    try:
        data = json.loads(p.read_text(encoding="utf-8"))
    except json.JSONDecodeError as e:
        raise ProfileError(f"{p}: bad JSON: {e}") from e
    if not isinstance(data, dict):
        raise ProfileError(f"{p}: top level must be an object")
    return from_dict(data)


def save(ac: Aircraft, path: PathLike) -> Path:
    validate(ac)
    p = Path(path)
    p.parent.mkdir(parents=True, exist_ok=True)
    p.write_text(json.dumps(to_dict(ac), indent=2) + "\n", encoding="utf-8")
    return p


def generic() -> Aircraft:
    """Conservative single-engine fallback (Aircraft defaults)."""
    return Aircraft(name="generic", title_match=[])


def load_all(directory: PathLike) -> list:
    out = []
    for f in sorted(Path(directory).glob("*.json")):
        out.append(load(f))
    return out


def match_score(ac: Aircraft, title: str) -> int:
    """Length of the longest title_match substring found in title (case-insensitive), else 0."""
    t = (title or "").lower()
    best = 0
    for m in ac.title_match:
        m = m.lower().strip()
        if m and m in t:
            best = max(best, len(m))
    return best


def load_for_title(title: str, directory: Optional[PathLike] = None) -> Aircraft:
    """Pick the profile whose title_match substring appears in the aircraft title.

    The longest matching substring wins (so 'Cessna 172 G1000' beats 'Cessna'). Falls back to
    'generic.json' in the directory if present, else the built-in generic profile.
    """
    if directory is None:
        directory = Path(__file__).resolve().parent.parent / "profiles"
    best, best_score = None, 0
    fallback = None
    for f in sorted(Path(directory).glob("*.json")):
        try:
            ac = load(f)
        except (ProfileError, OSError):
            continue
        if f.stem == "generic":
            fallback = ac
        s = match_score(ac, title)
        if s > best_score:
            best, best_score = ac, s
    return best or fallback or generic()


# ---------------------------------------------------------------------------------------------
# Auto-derived profiles (any aircraft)
# ---------------------------------------------------------------------------------------------
import re

# SimVar ENGINE TYPE enum
ENGINE_PISTON, ENGINE_JET, ENGINE_NONE, ENGINE_HELO_TURBINE, ENGINE_ROCKET, ENGINE_TURBOPROP = range(6)
_KIND = {ENGINE_PISTON: "piston", ENGINE_JET: "jet", ENGINE_TURBOPROP: "turboprop",
         ENGINE_HELO_TURBINE: "turboprop"}

_AUTO_START = [
    {"event": "TOGGLE_MASTER_BATTERY", "value": None, "wait": 0.5,
     "skip_if": {"var": "ELECTRICAL MASTER BATTERY", "unit": "bool", "gte": 0.5}},
    {"event": "ENGINE_AUTO_START", "value": None, "wait": 12.0,
     "skip_if": {"var": "GENERAL ENG COMBUSTION:1", "unit": "bool", "gte": 0.5}},
    {"event": "AVIONICS_MASTER_SET", "value": 1, "wait": 1.0},
]
_AUTO_SHUTDOWN = [
    {"event": "PARKING_BRAKE_SET", "value": 1, "wait": 0.3},
    {"event": "ENGINE_AUTO_SHUTDOWN", "value": None, "wait": 5.0},
]


def slugify(title: str) -> str:
    s = re.sub(r"[^a-z0-9]+", "_", (title or "unknown").lower()).strip("_")
    return s[:60] or "unknown"


def _num(sim, name: str, unit: str = "knots") -> float:
    try:
        v = sim.read_var(name, unit)
    except Exception:  # noqa: BLE001
        v = None
    return float(v) if v else 0.0


def build_derived(title: str, kind: str, *, vs0: float = 0, vs1: float = 0, vc: float = 0,
                  vto: float = 0, vminrot: float = 0, cruise_alt: float = 0, engines: int = 1,
                  retractable: bool = False, flap_positions: int = 0, ap_available: bool = True,
                  atc_model: str = "") -> Aircraft:
    """Pure function: turn raw design data (0 = unknown) into a sane Aircraft."""
    kind = kind if kind in ("piston", "turboprop", "jet") else "piston"
    d_vs1 = {"piston": 50.0, "turboprop": 75.0, "jet": 115.0}[kind]
    vs1_ = vs1 if vs1 > 20 else d_vs1
    vs0_ = vs0 if 20 < vs0 < vs1_ else 0.85 * vs1_
    k_climb, k_app, k_flare = {"piston": (1.4, 8, 15), "turboprop": (1.4, 10, 25),
                               "jet": (1.5, 10, 30)}[kind]
    vr = vto if vs1_ < vto < 2.0 * vs1_ else 1.2 * vs1_
    vr = max(vr, vminrot) if vminrot and vminrot < 2.0 * vs1_ else vr
    v_ref = 1.3 * vs0_
    v_app = v_ref + k_app
    v_climb = max(vr + 5, k_climb * vs1_ * (1.0 if kind == "piston" else 1.1))
    v_cruise = vc if vc > v_app else {"piston": 110.0, "turboprop": 220.0, "jet": 280.0}[kind]
    fl = flap_positions
    ac = Aircraft(
        name=f"auto: {title}"[:80],
        title_match=[title] if title else [],
        engines=max(1, engines),
        vr=round(vr, 1), v_climb=round(v_climb, 1), v_cruise=round(v_cruise, 1),
        v_app=round(v_app, 1), v_ref=round(v_ref, 1),
        v_flap_extend=round(max(1.8 * vs0_, v_app + 10), 1),
        v_taxi_kt=8.0 if kind == "piston" else 10.0,
        v_stall_clean=round(vs1_, 1),
        flaps_takeoff=0.0 if (kind == "piston" or fl < 3) else 0.25,
        flaps_approach=0.5 if fl >= 3 else 1.0,
        flaps_landing=1.0,
        retractable_gear=bool(retractable),
        climb_throttle=1.0 if kind == "piston" else 0.95,
        cruise_throttle=0.75 if kind == "piston" else 0.85,
        mixture_cruise=1.0,
        flare_height_ft=float(k_flare),
        flare_pitch_deg=5.0 if kind == "piston" else 4.0,
        approach_pitch_deg=-2.0 if kind == "piston" else -1.5,
        max_bank_deg=25.0 if kind == "piston" else 20.0,
        glide_deg=3.0,
        has_gps_ap=bool(ap_available),
        has_autothrottle=kind == "jet",
        start_sequence=[dict(s) for s in _AUTO_START],
        shutdown_sequence=[dict(s) for s in _AUTO_SHUTDOWN],
        extra={"derived": True, "verified": False, "kind": kind, "atc_model": atc_model,
               "design_cruise_alt_ft": cruise_alt, "flap_positions": fl,
               "inputs": {"vs0": vs0, "vs1": vs1, "vc": vc, "vto": vto, "vminrot": vminrot}},
    )
    # keep the validator's ordering invariants true even for odd sim data
    if not ac.vr < ac.v_climb:
        ac.v_climb = round(ac.vr + 10, 1)
    if not ac.v_stall_clean < ac.v_ref:
        ac.v_ref = round(ac.v_stall_clean * 1.15, 1)
        ac.v_app = max(ac.v_app, ac.v_ref)
    return validate(ac)


def _ap_available(sim) -> bool:
    try:
        v = sim.read_var("AUTOPILOT AVAILABLE", "bool")
    except Exception:  # noqa: BLE001
        v = None
    return True if v is None else bool(v)


def derive_profile(sim, directory: Optional[PathLike] = None, *, cache_result: bool = True,
                   refresh: bool = False) -> Aircraft:
    """Profile for whatever aircraft is loaded in the sim.

    Order: hand-written profile matching the title > cached profiles/auto/<slug>.json >
    freshly derived from live SimVars (then cached). A hand-written profile wins as it is, unless
    it is marked extra["unverified"]: then the speeds the sim can give replace the written ones.
    """
    if directory is None:
        directory = Path(__file__).resolve().parent.parent / "profiles"
    directory = Path(directory)
    title = sim.detect_aircraft_title()
    best, best_score = None, 0
    for f in sorted(directory.glob("*.json")):
        try:
            ac = load(f)
        except (ProfileError, OSError):
            continue
        s = match_score(ac, title)
        if s > best_score:
            best, best_score = ac, s
    if best is not None:
        if not best.extra.get("unverified"):
            return best
        return merge_unverified(best, _from_sim(sim, title, best.extra.get("kind", "piston")))
    cache = directory / "auto" / f"{slugify(title)}.json"
    if cache.exists() and not refresh:
        try:
            return load(cache)
        except (ProfileError, OSError):
            pass
    ac = _from_sim(sim, title, "piston")
    if cache_result and title and ac.extra["inputs"]["vs1"] > 0:    # only when the sim answered
        save(ac, cache)
    return ac


def merge_unverified(written: Aircraft, derived: Aircraft) -> Aircraft:
    """Sim-derived speeds over an unverified profile; the profile fills gaps and keeps the rest."""
    inputs = derived.extra["inputs"]
    vs1, vs0 = inputs["vs1"], inputs["vs0"]
    fields = []
    if vs1 > 20:
        fields += ["v_stall_clean", "vr", "v_climb"]
        if 20 < vs0 < vs1:
            fields += ["v_ref", "v_app", "v_flap_extend"]
    ac = dataclasses.replace(written, extra=dict(written.extra),
                             **{n: getattr(derived, n) for n in fields})

    def take(name: str) -> None:
        setattr(ac, name, getattr(derived, name))
        fields.append(name)

    if inputs["vc"] > max(ac.v_app, ac.v_climb):
        ac.v_cruise = round(inputs["vc"], 1)
        fields.append("v_cruise")
    # written figures that do not fit the sim's stall speed give way too
    if not ac.v_stall_clean < ac.v_ref:
        take("v_ref")
    if not ac.v_ref <= ac.v_app:
        take("v_app")
    if ac.v_flap_extend <= ac.v_app:
        take("v_flap_extend")
    if not ac.vr < ac.v_climb:
        take("vr")
        take("v_climb")
    if ac.v_cruise <= max(ac.v_app, ac.v_climb):
        ac.v_cruise = round(max(derived.v_cruise, ac.v_app + 20, ac.v_climb + 20), 1)
        fields.append("v_cruise")
    if ac.extra.get("vne_kt", 0) and ac.extra["vne_kt"] <= max(ac.v_cruise, ac.v_flap_extend):
        del ac.extra["vne_kt"]
    ac.extra["speeds_from_sim"] = sorted(set(fields))
    return validate(ac)


def _from_sim(sim, title: str, default_kind: str) -> Aircraft:
    """Derive an Aircraft from the live SimVars (unanswered ones count as unknown)."""
    try:
        et = sim.read_var("ENGINE TYPE", "enum")
    except Exception:  # noqa: BLE001
        et = None
    return build_derived(
        title, default_kind if et is None else _KIND.get(int(et), "piston"),
        vs0=_num(sim, "DESIGN SPEED VS0"), vs1=_num(sim, "DESIGN SPEED VS1"), vc=_num(sim, "DESIGN SPEED VC"),
        vto=_num(sim, "DESIGN TAKEOFF SPEED"), vminrot=_num(sim, "DESIGN SPEED MIN ROTATION"),
        cruise_alt=_num(sim, "DESIGN CRUISE ALT", "feet"),
        engines=int(_num(sim, "NUMBER OF ENGINES", "number")) or 1,
        retractable=bool(_num(sim, "IS GEAR RETRACTABLE", "bool")),
        flap_positions=int(_num(sim, "FLAPS NUM HANDLE POSITIONS", "number")),
        ap_available=_ap_available(sim),
    )
