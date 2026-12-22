# mfs-pilot - full guide

A hands-off pilot for Microsoft Flight Simulator 2024. It starts the engine, talks to ATC, taxis, takes off, flies the route, lands, taxis in and shuts down, and it can repeat Career freelance jobs to farm credits. It uses the aircraft's autopilot when there is one and hand-flies when there is not.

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

STATUS: built and tested only against the built-in test simulator (197 tests, full demo flights for piston, turboprop and jet). Nothing has run in real MSFS yet. Read "What is verified" before trusting it. The step-by-step first flight is in `LIVE_FIRST_FLIGHT.md`.

## 1. What is verified and what is not
| Area | State |
|---|---|
| Flight logic (takeoff, climb, cruise, approach, flare, rollout, go-around, taxi) | works on the test simulator, grade A landings at 100-135 fpm with wind |
| Safety watchdog, rate policy, logbook, dashboard | works offline |
| SimConnect link to real MSFS (reading, writing controls) | NOT verified |
| Control directions (elevator, aileron, rudder, nose wheel) | NOT verified, calibration needed |
| Engine start per aircraft | NOT verified (C172 and generic sequences are guesses) |
| ATC menu (open key, reading, answering) | NOT verified |
| Career and flight-planner screens (labels, clicks) | NOT verified, labels are guesses (English and German) |
| Airport/taxiway reader (needs the MSFS SDK DLL) | NOT verified; the old project failed here |
| Engine-out landing | glide works, flare fails in the test simulator |

## 2. Requirements
- Windows 11, MSFS 2024, Python 3.11+ (3.12 used).
- MSFS 2024 SDK (SimConnect DLL) for airport data.
- `pip install -e .[ocr,dev]` in this folder (numpy, SimConnect, mss, pywin32; optional RapidOCR for menus; pytest).
- MSFS in windowed or borderless mode, UI scale 100 %. MSFS and the terminal at the same privilege level.

## 3. Concepts
- **Phases:** preflight, engine start, taxi out, takeoff, climb, cruise, descent, approach, landing, rollout, taxi in, shutdown, done. A go-around sends it back to approach (max 2, then divert hook, abort after 6).
- **Autopilot or hand-flying:** decided from the aircraft capabilities. If the autopilot fails to hold, it falls back to hand-flying.
- **Profiles:** `profiles/*.json` hold speeds, flaps, gear, start/shutdown sequences and control signs for an aircraft. Order of precedence: your hand-written profile, then a cached derived profile in `profiles/auto/`, then a fresh derivation from live SimVars. Included: c172, a320, generic piston, turboprop, jet (the last four are estimates).
- **Safety watchdog:** always on. Handles overspeed, stall margin, bank/pitch limits when hand-flying, terrain closeness, unexpected gear/flaps. It can recover from a stall and demand a go-around.
- **Rate policy:** time acceleration only in straight autopilot cruise, 1x on the ground, in turns, in descent and on approach. You set the cap with `--max-rate`.
- **Takeover:** if you move the controls, `--takeover yield` hands over, `pause` pauses, `off` ignores (needs yoke SimVars; unverified).
- **Kill switch:** hold F12. The pilot stops commanding and releases controls.

## 4. Commands
All commands: `python -m mfs_pilot.cli <command>` (or `mfs-pilot <command>` after install). Add `-v` for verbose.

| Command | Purpose |
|---|---|
| `selftest` | offline sanity checks |
| `demo` | full flight on the test simulator (`--aircraft c172|turboprop|jet`, `--wind`, `--seed`, `--realtime N` to watch it live, `--port`, `--open`) |
| `ui-demo` | dashboard with a synthetic flight |
| `profile` | print the derived profile of the running aircraft (`--offline c172|turboprop|jet` without MSFS) |
| `calibrate` | `--on-ground-confirmed` control direction check; `--atc-region` ATC menu region |
| `live` | fly one flight in MSFS from the current position. Options: `--plan file.json`, `--profile`, `--airports dir`, `--max-rate`, `--atc`, `--atc-key`, `--takeover off|yield|pause`, `--ui/--no-ui`, `--port` (8791), `--open` |
| `career` | farm Career contracts. Options as `live` plus `--max-flights`, `--max-hours`, `--stop-file`, `--debug-dir`, `--dry-run`, `--server-sync strict|warn|off` |

Plan files: see `examples/plan_icao_only.json` (origin, destination, runways, cruise altitude) and `examples/plan_runways.json`.

## 5. Dashboard (http://127.0.0.1:8791)
- **Flight:** phase timeline, instruments, route map, autopilot chips, controller values, Pause, Resume, End flight, two-step Emergency stop.
- **Career:** credits this session, income per hour, flights, last landing grade, current job, next action, income sparkline.
- **Log:** events, filter by level, search.
- **Setup:** connection, aircraft and profile, capabilities, calibration checklist, sim-rate cap.
Keys 1-4 switch the tabs. Port 8765 is used by another app on this PC, so 8791 is the default.

## 6. Logs and per-flight notes
Every flight writes a JSONL log to `runs/` (state at 1 Hz, phase changes, controller status, touchdown stats, errors). A text summary (phases, landing grade, sink rate, centreline offset, anomalies) is printed at the end and can be rebuilt with `summarize(run_path)` from `mfs_pilot/logbook.py`.

After every flight a readable note is written to `runs/notes/<date>_<from>-<to>_<aircraft>.md` and one line is added to `runs/notes/INDEX.md` (newest first, with the in-game grade trend of the last 10 flights). The note holds a verdict in plain words (for example "Smooth flight", "Rough landing", "Go-around x1", "Aborted: reason"), a phase table, takeoff/cruise/approach/landing details, watchdog interventions, credits and hourly rate in career mode, and up to three concrete hints under "To improve".

In-game grade: MSFS 2024 Career shows a letter on the results screen, S being the best. The pilot tries to read it (unvalidated OCR guess) and shows it next to our own A-F landing grade. The exact in-game scoring formula is not public; the hints only point at likely causes such as hard landing, centreline offset, unstable approach or hard manoeuvres.

## 7. Career mode notes (community information, unverified)
- Passive crew income is reported as fleet hourly rate times hours flown in freelance missions in the last 24 h, paid at midnight UTC. Cheap crewed aircraft give the best return per credit.
- Skipping a flight phase with the Skip button costs credits. Flying it, even on autopilot, does not.
- Sim rate is not reported as penalised. Career progress is synced to a server: the loop checks the reward screen before the next flight (`--server-sync strict`), but check your balance yourself too.
- No ban policy was found for automation in offline play; the risk is unknown. Use at your own risk.

## 8. Troubleshooting
| Symptom | Likely cause / fix |
|---|---|
| Cannot connect | MSFS not running, mixed privilege levels, wrong Python bitness |
| Engine will not start | start sequence in the profile does not fit this aircraft; many MSFS 2024 aircraft need Input Events; read the log in `runs/` |
| Aircraft turns/pitches the wrong way | wrong sign: edit `elevator_sign`, `aileron_sign`, `rudder_sign`, `steering_sign` in the profile |
| Taxi cuts corners or is too slow | tune `extra.turn_radius_m`, `wheelbase_m`, `v_taxi_kt` in the profile |
| No airport data | SDK DLL missing (`MSFS_SIMCONNECT_DLL`), pilot falls back to straight lines |
| Menus not recognised | labels are guesses: use `--debug-dir`, fix `SCREEN_ANCHORS`, `BUTTONS`, `FIELD_LABELS` |
| ATC menu does nothing | wrong open key (`--atc-key`), re-run `calibrate --atc-region` |
| Hard landings | flare parameters per aircraft (`flare_height_ft`, `flare_pitch_deg`, `v_ref`) in the profile |

## 9. Safety
Keep your hand on the mouse and keyboard on the first flights. Use free flight, clear weather and a long runway first. Do not leave it running unattended until you have watched several full flights.

## 10. Project layout
`mfs_pilot/` types.py and geo.py (shared units, read first), sim/ (msfs.py real, fake.py test), ctrl/ (takeoff, enroute, approach, landing, taxi, pid), nav/ (taxi graph, facility reader), atc/ (menu, policy), ui/ (window, input, ocr), career/ (ui, flightplan_ui, loop), web/ (dashboard), pilot.py, safety.py, logbook.py, cli.py. Tests in `tests/` (`PYTHONPATH=. python -m pytest tests -q`). For the next AI session read `HANDOFF.md`.
