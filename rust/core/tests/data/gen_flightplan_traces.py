"""Python results for tests/flightplan.rs. Run from anywhere: python gen_flightplan_traces.py"""
import dataclasses, json, random, sys
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parents[4]))
from mfs_pilot.career import flightplan_ui as f
from mfs_pilot.ui.ocr import OcrItem

rnd = random.Random(5)
rows = ["Departure EDDF", "Departure", "Abflug LOWW", "Destination EDDM", "Ziel", "Arrival LSZH", "To KSEA", "Von EGLL",
        "EDDH", "Runway 25L", "RWY 07", "Piste 8R", "Cruise Altitude: 12,000 ft", "Cruise FL 180", "Reiseflughohe 8000",
        "Waypoints: ANEKI, SPESA > NOMBO", "Route: ABC-DEF", "Distance 182 nm", "Entfernung 300 km", "IFR", "VFR",
        "Fuel 45%", "Treibstoff 80,5 %", "Fuel", "ETE 01:20", "Loading", "Please wait", "Ready to Fly", "Fly", "Accept",
        "Select Aircraft", "Livery", "Fuel and Payload", "World Map", "Search airport", "Flight Plan", "nonsense"]
def screen():
    items = []
    for n in range(rnd.randint(1, 9)):
        t = rnd.choice(rows)
        y = n * 40
        parts = t.split(" ", 1)
        if len(parts) == 2 and rnd.random() < 0.3:
            items += [(parts[0], (10, y, 100, y + 20), 0.9), (parts[1], (120, y + 2, 300, y + 22), 0.9)]
        else:
            items.append((t, (10, y, 300, y + 20), 0.9))
    return items

screens = []
for _ in range(400):
    items = screen()
    it = [OcrItem(*i) for i in items]
    screens.append({"items": items, "screen": f.recognise_fp(it).value, "plan": dataclasses.asdict(f.parse_plan(it)),
                    "fuel": f.parse_fuel_pct(it)})
machines = []
for _ in range(40):
    visible = {b for b in ("fly", "accept", "refuel", "ifr", "vfr") if rnd.random() < 0.6}
    want = rnd.choice(["", "IFR", "vfr"])
    m = f.FlightplanStateMachine(lambda b: b in visible, want_rules=want, stuck_limit=2)
    steps, cur = [], screen()
    for _ in range(12):
        if rnd.random() < 0.6:
            cur = screen()
        s = m.step([OcrItem(*i) for i in cur])
        steps.append({"items": cur, "screen": s.screen.value, "action": s.action, "reason": s.reason})
    machines.append({"visible": sorted(visible), "rules": want, "steps": steps})
titles = ["Cessna 172 Skyhawk G1000", "Airbus A320neo", "Boeing 737 MAX", "DA62", "Extra 330", "", "Kodiak 100"]
Path(__file__).with_name("flightplan_traces.json").write_text(json.dumps(
    {"screens": screens, "machines": machines, "fms": [[t, f.pick_fms_strategy(t).name] for t in titles]},
    separators=(",", ":")), encoding="utf-8")
