# mfs-pilot

## One-click start
Double-click `Start-MFS-Pilot.cmd`. It finds Python 3.11+, creates `.venv`, installs the packages once,
then runs a German step-by-step wizard (`python -m mfs_pilot.guided`): environment checks, offline
selftest + demo flight, MSFS checklist, profile, ground calibration, then a flight menu (engine start,
taxi, short flight, career dry-run / 1 job / loop). Progress is saved in `runs/guided_state.json`.
After each flight it shows the newest flight note, asks "gut/schlecht" and, if bad, builds a support
pack in `runs/support/<timestamp>/` (+ `.zip`) to send to the AI. `Start-MFS-Pilot.ps1 -CheckOnly`
runs only the environment checks. Ctrl+C is always safe; in-game kill switch is F12.

## Passenger mode (default): `python -m mfs_pilot.cli`
You only sit and watch. 1) Start MSFS and, in the game, pick your flight (for example the Career job) and load into it.
2) Run `python -m mfs_pilot.cli` (same as `... cli auto`, add `--open` to open the page) and open http://127.0.0.1:8791 on the
second monitor. The page waits for MSFS, connects, scans the loaded flight (aircraft, route A to B, runways, weather, fuel)
and shows the result. 3) Press START. From there everything is automatic: checks, engine, radio, taxi, takeoff, flight,
landing, taxi in, shutdown; progress bars show every step, then "Flight complete" with the landing grade. Load the next flight
in the game and press START again. If nothing is found the page says "No flight plan found, load a flight in the game".
Live sim rate on the page: 0.25x to 16x, Auto or Manual. In Manual the pilot keeps your rate but lowers it by itself (with a
banner and optional sound) before top of descent, approach, landing, turns, ATC, go-around; an engine failure at a high rate
pauses the sim and waits for Resume. Options: `--start-now`, `--once`, `--plan file.json`, `--max-rate N`, `--port N`.

Hands-off autopilot for Microsoft Flight Simulator 2024: engine start, ATC menu, taxi, takeoff,
climb/cruise/descent, approach, landing, taxi-in, shutdown, plus a career-contract farming loop.
Profile-driven (any aircraft): it uses the aircraft's own autopilot when SimConnect says it has one,
otherwise it hand-flies; unknown aircraft get a profile derived from SimVars (`profiles/auto/`).

## What works (verified offline on `FakeSim` only)
- Complete flights for the c172, turboprop and jet presets (wind, turbulence, seeds, with and without
  taxi graph, without autopilot): engine start -> taxi -> takeoff -> cruise -> approach -> landing ->
  taxi-in -> shutdown. Go-around loop with re-pattern, safety watchdog, sim-rate policy, JSONL logbook.
- Career loop logic (contract -> planner -> wait in flight -> pilot -> results -> sync check) with a
  scripted UI in tests: two flights, error recovery, stop file, kill switch, sync check.
- Engine failure: flagged, AP dropped, aligned power-off glide to the nearest runway, hand-over to the
  landing controller. The dead-stick flare is not validated (crashes in FakeSim).

## What is unverified (needs MSFS)
Everything that touches the real game: SimConnect adapter details, aircraft start sequences
(`ENGINE_AUTO_START` default), control polarity/gains on real aircraft, ATC menu OCR and key binding,
career UI anchors/labels (EN+DE are guesses), results/balance OCR, facility reader (needs the MSFS SDK
`SimConnect.dll`), GPS flight-plan SimVar fallback, user-takeover detection.

## Run
```
pip install -e .[dev]               # numpy, SimConnect, mss, pywin32 (+ [ocr] for RapidOCR)
mfs-pilot selftest                  # offline checks
mfs-pilot demo --aircraft jet --wind 12 --seed 3     # c172 | turboprop | jet | c172_noap
mfs-pilot demo --no-graph --no-ap                    # straight-line taxi fallback / hand-flying
mfs-pilot profile                   # derive + print profile of the running aircraft
mfs-pilot calibrate --on-ground-confirmed            # control polarity check (parked, brake on!)
mfs-pilot calibrate --atc-region                     # learn where the ATC menu draws
mfs-pilot live --plan examples/plan_runways.json     # one flight from the current position
mfs-pilot live --atc --max-rate 1                    # use the ATC menu, no time acceleration
mfs-pilot career --max-flights 1 --debug-dir runs/ui # first career test: watch it
mfs-pilot career                                     # forever (create file STOP to end after this flight)
python -m pytest tests -q
```
Plans: `examples/plan_runways.json` (explicit runway data) or `examples/plan_icao_only.json` (runways from
`profiles/airports/<ICAO>.json`, written by `nav.facility.get_graph`). Without `--plan`, the loaded GPS
flight plan SimVars are used with a SYNTHETIC destination runway (rough; prefer real runway data).
Logs: `runs/*.jsonl`; `from mfs_pilot.logbook import summarize` prints grade/anomalies.

## Dashboard
`demo`, `live` and `career` start a local web dashboard (default on; `--no-ui` to disable,
`--port 8791`, `--open` opens the browser). `mfs-pilot demo --realtime 20` shows the whole flight live
(factor vs real time; 20 is the default with the UI, 1 = real time, 0 = max speed). `mfs-pilot ui-demo`
feeds the dashboard a synthetic flight. Dashboard commands map to: pause/resume (freeze commanding and
timers), stop (abort), kill (stop commanding, controls released), set_sim_rate_max, skip_to_phase
(ground phases only). Career stats (credits, income/h, flights, last grade, job, next action) and setup
info (connection, aircraft, profile, capabilities, calibration checklist) are published too.

## Safety
- Keep a hand on the sim. The pilot has no model of terrain, traffic or weather beyond AGL/attitude checks.
- F12 is the kill switch for every keyboard/mouse action sent through `ui.input.InputController`
  (career loop and ATC). It does NOT stop SimConnect control writes: to take over in flight just grab
  the controls and run with `--takeover yield` (needs YOKE SimVars), or press Ctrl+C in the console.
- Live default sim rate is 1x; `--max-rate 4` only applies in straight AP cruise (never in hand-fly turns,
  below 3000 ft AGL, in approach, or near top of descent).
- `SafetyMonitor` always runs: overspeed, stall margin (lowers nose + power), bank/pitch limits, terrain
  while descending, gear/flap sanity; it can demand a go-around (max 2, then `divert_hook`, hard limit 6).

## First live flight checklist
1. `mfs-pilot profile`: check name/speeds for the loaded aircraft (edit `profiles/auto/*.json`; add
   `start_sequence` for aircraft where `ENGINE_AUTO_START` does not work, `start_verify_s`).
2. Parked: `mfs-pilot calibrate --on-ground-confirmed` and confirm elevator/aileron/rudder visually.
3. Taxi test: free flight, runway hold, `live` with a plan; watch the nosewheel steering sign.
4. Check `runs/live_*.jsonl` after each flight (`summarize`) before trusting takeoff/landing.
5. ATC: set the ATC menu key in MSFS, `calibrate --atc-region` with the menu open, then `--atc`.
6. Career: run with `--debug-dir`, compare saved screenshots/JSON with `career/ui.py` and
   `flightplan_ui.py` anchors, fix the label dicts, then raise `--max-flights`.

## Known gaps
- `FlightplanStateMachine` cannot set departure/destination by clicking; the contract must prefill the planner.
- Facility reader needs the MSFS SDK DLL; without cached `profiles/airports/*.json` there is no taxi graph
  (straight-line taxi to the runway entry, stop on the runway after landing).
- No hold-short/crossing clearance handling for runways other than the departure one.
- ATC reading of clearances needs a text source (`MenuAtc(text_reader=...)`); otherwise routes are chosen locally.
- Engine failure handling is single-engine only; multi-engine failures are only logged.
- Career recovery from a mid-air abort (leaving the mission) is a guess at the pause menu.

## Flight notes
Every flight ends with a markdown note in `runs/notes/` (verdict, phases, landing, hints, in-game grade S-F when readable) plus a line in `runs/notes/INDEX.md`. See GUIDE.md section 6. The in-game grade OCR (`career/ui.py parse_grade`) is unvalidated.

## Desktop app

A Tauri v2 shell lives in `desktop/` (starts the backend, tray, notifications, second-monitor window).
Run: `cd desktop/src-tauri && cargo run` (add `-- --demo` for the synthetic flight). See `desktop/README.md`.
