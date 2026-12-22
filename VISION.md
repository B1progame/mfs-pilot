# Vision - how the user wants it to work (written 2026-12-20, from the user's own words)

The user is only a PASSENGER. Corrected flow (2026-12-21):
1. The user starts MSFS 2024 and picks the flight IN THE GAME (e.g. the Career job; they see the money there), loads into it.
2. The user opens the website (dashboard, second monitor) and clicks START. The website shows live scan results first
   (aircraft, loaded route A to B, runways, weather, fuel) or "No flight plan found, load a flight in the game".
3. From that click everything is automatic: scan of the loaded flight (GPS flight plan SimVars, nearest airport/runway, aircraft),
   checks (weather, route, fuel, engine), engine start, radio/ATC, taxi, takeoff, flight, landing, taxi in, parking, shutdown.
4. Progress bars for every step and overall with ETA, all information visible. When done: "Flight complete" with the grade,
   back to idle. The user starts the next flight in the game and clicks START again.
5. Live sim rate on the website (0.25x to 16x, below 1x, auto/manual). The pilot alarms (banner + optional sound) and lowers
   the rate by itself when it is too high for the situation, and pauses the sim in an emergency until the user resumes.
No flight selection form, no career farming loop, no menu clicking/OCR in this flow (CareerLoop stays available as `career`).
Must work flawlessly for ALL aircraft.

## Consequences (decided with the user)
- The existing Python project is a working PROTOTYPE with a test simulator (215 tests) but nothing verified in real MSFS. The user said the old stuff may be thrown away: the new core should be built so that it does NOT rely on screen reading (OCR/UI scale) if the SDK offers a way: in-game WASM/JS bridge + SimConnect. Do not delete the Python project until the replacement works (needs user's OK). `mfs-ai-v1` (ChatGPT code) can be archived/removed on the user's OK.
- Weather: clear weather was only advice for the FIRST test, not a requirement. The bot reads data (SimConnect), so weather matters only for flight limits (crosswind, visibility, ceiling, storms). It should read weather and decide go/no-go and set approach/landing parameters by itself. UI scale only matters for screen-reading parts (OCR/clicks); a no-OCR design makes it irrelevant.
- Research first: see docs/RESEARCH_SDK.md. Stop at 95 % weekly usage (user rule).

## Reported live problem (user's first run)
The wizard `Start-MFS-Pilot.cmd` passed stages A-C, then step D (profile detection) ended with "Zeitlimit erreicht". Cause unknown: likely no SimConnect connection (MSFS in menu instead of a flight, privilege mismatch, or the pip SimConnect package/DLL not talking to MSFS 2024). Needs the guided support pack or `python -m mfs_pilot.cli profile -v` output. connect() retries up to 300 s while the wizard timeout is shorter: the wizard should print the real reason (probe SimConnect first with a clear message).
