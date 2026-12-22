# First live flight - step by step

Everything so far was only tested on the built-in test simulator. Expect small problems on the first live run. Go slowly, one stage per step, and keep your hand on the mouse/keyboard. The pilot has a kill switch (F12, hold it) and a big Emergency Stop in the dashboard. Open a terminal in this folder and use `$env:PYTHONPATH="."` before the commands, or `pip install -e .` once.

Use a Cessna 172 (G1000 or steam) in FREE FLIGHT first, not Career. Weather clear, light wind, a long runway you know, parked at the apron with engine off.

## 0. Setup (once)
1. Install the MSFS 2024 SDK (Developer mode > Help > SDK installer). Needed for the airport/taxiway reader. If the DLL is not at `C:\MSFS 2024 SDK\SimConnect SDK\lib\SimConnect.dll`, set `MSFS_SIMCONNECT_DLL`.
2. `pip install -e .[ocr,dev]` in this folder (OCR is needed for ATC/menus).
3. Run MSFS in windowed or borderless mode, 1920x1080 or similar, UI scale 100 %. Start MSFS and the terminal both as normal user, or both as administrator (mixed levels break SimConnect and input).
4. Check offline: `python -m mfs_pilot.cli selftest`.

## 1. Connection and profile (no controls are touched)
```powershell
python -m mfs_pilot.cli profile
```
Expected: aircraft title, derived speeds, capabilities (autopilot, GPS nav, ...). If it cannot connect, fix this first. Write down anything that looks wrong (speeds, engine count). Edit `profiles/auto/<name>.json` if needed.

## 2. Control directions on the ground (engine off, parking brake on)
```powershell
python -m mfs_pilot.cli calibrate --on-ground-confirmed
```
It moves each control and asks you to confirm visually (elevator, ailerons, rudder, brakes). Answer honestly. It saves the signs into the profile. Nose wheel steering is NOT covered, check it at the first taxi (step 4); if the aircraft turns the wrong way, set `steering_sign` to -1 in the profile.

## 3. Engine start only
Run the live command with a plan and watch the dashboard at http://127.0.0.1:8791:
```powershell
python -m mfs_pilot.cli live --plan examples/plan_icao_only.json --takeover pause --open
```
Press the dashboard Pause as soon as the engine is running and taxi would begin. If the engine does not start, the start sequence in the profile does not match your aircraft: tell the next AI session which switches are missing (the log in `runs/` lists what was tried). In MSFS 2024 many aircraft need Input Events, see `mfs-pilot` log for `input_event` failures.

## 4. Taxi (watch closely)
Resume. First taxi legs: speed should stay under about 8 kt, no wrong-way steering, brakes smooth. If steering is reversed or it cuts corners, Stop, adjust `steering_sign` / `extra.turn_radius_m` in the profile.
Airport layout: if the facility reader fails (log says "facility"), the pilot falls back to straight lines. Better to cache the airport once; note the error for the next session.

## 5. Takeoff, climb, cruise (short flight)
Use a short VFR plan (two airports ~20-40 NM apart). Watch the first takeoff: line-up, centreline, rotation speed, gear/flaps. Keep hand ready. You can press Stop at any moment, the pilot releases controls; take over with stick or autopilot. Use `--max-rate 1` for the first flights (no time acceleration).

## 6. Approach and landing
Let it fly the approach. The landing grade and touchdown sink rate are shown in the dashboard and in `runs/`. If the first landings are rough or long, do not repeat blindly: hand the run log to the next AI session (see below) for tuning.

## 7. ATC (optional, after the above works)
1. In MSFS controls, check which key opens the ATC menu (default assumed: backtick). 
2. `python -m mfs_pilot.cli calibrate --atc-region` while the ATC menu is open.
3. Add `--atc --atc-key <key>` to the live command. Test with `--dry-run` style careful watching first.
All menu texts (English and German) are guesses. Screenshots with `--debug-dir` help fix them.

## 8. Career (last)
Only after full flights work in free flight. Start with:
```powershell
python -m mfs_pilot.cli career --max-flights 1 --max-rate 1 --debug-dir runs/debug --server-sync strict --open
```
The first time the menu labels will most likely not match. Look at `runs/debug` screenshots and the log, then let the next AI session correct `SCREEN_ANCHORS`, `BUTTONS`, `FIELD_LABELS` in `career/ui.py` and `career/flightplan_ui.py`. Stop file: create the file given by `--stop-file` to end the loop politely. Check Career money after each flight for real (the server can lose progress).

## Things to tell the AI afterwards
- Which step failed, the newest file in `runs/`, and screenshots from `runs/debug`.
- The aircraft title and any profile you edited.
- Put it in `HANDOFF.md` under a "Live findings" heading.
