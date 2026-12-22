# mfs-pilot - full test guide

Goal: prove, step by step, that the pilot works. Every stage has a command, what you should see (PASS) and what to do if not (FAIL). Do the stages in order. Do not skip ahead: a later stage assumes the earlier ones passed. Open a terminal in the `mfs-pilot` folder and run once: `$env:PYTHONPATH="."`.

Tip: after each stage, write one line in the table at the end (date, stage, PASS/FAIL, note). The per-flight notes are in `runs/notes/` (see `INDEX.md`).

---
## PART A - Offline tests (no MSFS needed, ~5 minutes)

### A1. Unit and scenario tests
```powershell
python -m pytest tests -q
```
PASS: about 200 passed, 0 failed (takes ~2 minutes). FAIL: send the failing test names to the AI. A single landing test (crosswind) was flaky once; re-run before worrying.

### A2. Selftest
```powershell
python -m mfs_pilot.cli selftest
```
PASS: all checks OK.

### A3. Full demo flights, three aircraft types
```powershell
python -m mfs_pilot.cli demo --aircraft c172 --seed 1 --wind 10
python -m mfs_pilot.cli demo --aircraft turboprop --seed 2 --wind 12
python -m mfs_pilot.cli demo --aircraft jet --seed 3 --wind 8
```
PASS: phases run from preflight to done, "touchdown ... grade A or B", "anomalies: none", no crash.

### A4. Dashboard with a live demo flight
```powershell
python -m mfs_pilot.cli demo --aircraft c172 --realtime 30 --port 8791 --open
```
PASS: the browser shows the Flight tab, the phase bar advances, the instruments move, the map shows the track. Click Pause then Resume: the flight freezes and continues. Check tabs Career, Log, Setup (keys 1-4). The Emergency stop needs two clicks and ends the flight.

### A5. Flight note
After any demo flight, open the newest file in `runs/notes/`. PASS: it has a plain verdict, phase table, landing numbers, and a "To improve" list; `INDEX.md` has a new line.

---
## PART B - Live tests in MSFS (free flight, Cessna 172, clear weather, light wind)

Preparation (once): MSFS 2024 SDK installed, `pip install -e .[ocr,dev]`, MSFS windowed/borderless 100 % UI scale, MSFS and terminal at the same privilege level. Start MSFS, load a free flight in a Cessna 172, parked at the apron, engine off, parking brake on. Keep your hand on the keyboard. Emergency: hold F12 or press the red Emergency stop in the dashboard, then fly yourself or use the sim's autopilot.

### B1. Connection and aircraft profile (no controls touched)
```powershell
python -m mfs_pilot.cli profile
```
PASS: prints the aircraft title and a plausible profile (C172: Vr ~55, cruise ~110, 1 engine, fixed gear) and capabilities. FAIL "cannot connect": MSFS not running, privilege mismatch, or SimConnect issue. FAIL wrong numbers: edit `profiles/auto/<name>.json`.

### B2. Reading data
Start the dashboard in live mode but only watch the data:
```powershell
python -m mfs_pilot.cli live --plan examples/plan_icao_only.json --takeover pause --open
```
Press Pause in the dashboard right away. PASS: Setup tab shows connected, aircraft, capabilities; instruments show your real altitude, heading, position and speed (compare with the sim cockpit). Check: heading/pitch/bank signs match the cockpit (pitch up = positive, right bank = positive). FAIL: signs wrong, or values 0: tell the AI which values.

### B3. Control directions (engine off, brake on)
```powershell
python -m mfs_pilot.cli calibrate --on-ground-confirmed
```
Confirm each surface by looking at the aircraft externally. PASS: elevator, ailerons, rudder, brakes confirmed. Steering is not covered: see B6.

### B4. Engine start
Run `live` again and let it pass preflight and engine start, then Pause. PASS: the engine starts within the timeout, no error in the Log tab. FAIL: the Log tab shows which step failed; note the switch/event names the sim ignored. Many MSFS 2024 aircraft need Input Events.

### B5. Parking brake and idle
PASS: parking brake releases only when taxi begins; throttle at idle before taxi.

### B6. Taxi (airport with a taxiway network)
Resume. Watch it taxi to the runway. PASS: speed stays under ~8 kt, steering goes the right way, it follows the taxiway centreline within a few metres, stops at the hold short line, does not cross the runway uninvited. FAIL: reversed steering: set `steering_sign` to -1 in the profile. Cuts corners or oscillates: tune `extra.turn_radius_m`, `extra.stanley_k`. No airport data (Log shows "facility"): the pilot uses straight lines, so only test on a simple airport, or tell the AI to fix the SDK DLL path.

### B7. Takeoff
Short runway-ready test, 1x speed (`--max-rate 1`). PASS: it lines up, accelerates straight, rotates near Vr (~55 kt), holds ~74 kt climb, flaps/gear handled, reaches 500 ft AGL. FAIL: veers off centreline, rotates too early/late, or porpoises: stop, note speeds and what happened, check `runs/` log.

### B8. Climb, cruise, route
Use a short VFR plan 20-40 NM. PASS: reaches cruise altitude within +/-100 ft, follows the route within 0.5 NM, autopilot engages if available (else hand-flying holds). Watch for AP mode chips in the dashboard matching the sim's AP panel.

### B9. Approach and landing (the key test)
PASS: stabilised by 1000 ft AGL, flare, touchdown sink under ~200 fpm, near the centreline, stops on the runway, taxis to parking, shuts the engine down. Per-flight note shows grade A/B. Do 3 flights in a row with different wind before moving on. A go-around is a PASS if it was right (unstable approach) and the aircraft re-lands.

### B10. Different aircraft
Repeat B1-B9 for a turboprop and a jet (profiles are estimates). Run `profile` first and compare speeds with the aircraft's manual. Fix the profile before the flight.

### B11. ATC (optional)
```powershell
python -m mfs_pilot.cli calibrate --atc-region
python -m mfs_pilot.cli live --plan examples/plan_icao_only.json --atc --atc-key <your ATC key> --debug-dir runs/debug --open
```
PASS: the menu opens, options are read, correct options selected (clearance, taxi, takeoff, landing). FAIL: look at `runs/debug` screenshots; wrong key, wrong region or text mismatch.

---
## PART C - Career tests (after Part B passes for at least 3 flights)

### C1. Dry run (no real clicks)
```powershell
python -m mfs_pilot.cli career --dry-run --max-flights 1 --debug-dir runs/debug --open
```
PASS: the log shows which screen it thinks MSFS is on and what it would click. Compare with what you see.

### C2. One real job
```powershell
python -m mfs_pilot.cli career --max-flights 1 --max-rate 1 --debug-dir runs/debug --server-sync strict --open
```
PASS: picks a contract, sets/confirms the route, starts the flight, flies it, reads the result screen (credits, in-game grade). FAIL: screen not recognised or button not found: screenshots in `runs/debug`; the labels in `career/ui.py` and `career/flightplan_ui.py` need fixing.

### C3. Reward check
After the flight, open Career in the sim and confirm the credits really arrived. The pilot compares the balance too (`--server-sync strict`).

### C4. Target: grade S
Check the in-game grade in the flight note. If it is below S, read "To improve" and the landing numbers. The exact scoring is not public: typical suspects are a firm landing, off-centre touchdown, unstable approach, passenger discomfort. Aim for 5 flights in a row with S before running more than 1-2 flights unattended.

### C5. Multi-flight and recovery
`--max-flights 3`, then use the stop file option to stop politely. Test recovery: during a loading screen close nothing; just confirm it waits. Only after all this, consider a long unattended run with `--max-hours`.

---
## PART D - What to send the AI when something fails
1. The stage number (e.g. B6) and what you saw.
2. The newest file in `runs/` and in `runs/notes/`.
3. Screenshots from `runs/debug` for menu problems.
4. The aircraft title and the profile you edited.
Add a "Live findings" section to `HANDOFF.md` so the next AI session starts informed.

## Results table (fill in)
| Date | Stage | PASS/FAIL | Note |
|---|---|---|---|
| | | | |
