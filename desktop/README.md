# MFS Pilot Desktop (Tauri v2)

The native app IS the pilot's interface: one window (put it on the second monitor) that starts
everything itself and then shows the dashboard served by the Python backend.

## Start
Double-click `Start-Desktop.cmd` in the repo root. It builds `MFS-Pilot.exe` if missing
(`Build-Desktop.ps1`), then starts it. Windows asks for administrator rights (UAC) - say yes.
After code changes: `powershell -File Build-Desktop.ps1` (rebuilds and overwrites `MFS-Pilot.exe`).

## What the app does at start (splash, German, live checklist)
Projektordner -> Administratorrechte -> Python 3.11+ -> `.venv` (created if missing) ->
packages (`pip install -e .[ocr,dev]` if anything is missing, progress in the log) ->
backend (`python -m mfs_pilot.cli auto --port N`, first free port from 8791) -> MSFS process found ->
SimConnect connected. Then it loads `http://127.0.0.1:N` in the same window.
On failure: red box with the problem and a fix hint, **Wiederholen** button, **Log anzeigen** panel.
If the backend dies later, the window returns to the splash; a crashing backend restarts with backoff
(3 quick crashes in a row = error + retry button).

## Admin rights
MSFS 2024 SimConnect only connected when elevated, so release builds embed a manifest with
`requireAdministrator` (`src-tauri/build.rs`): the exe always starts elevated and the Python backend
inherits it. Debug builds (`cargo run`) are not elevated; use the splash button "Als Administrator
neu starten" (ShellExecute runas) there. Opt out of the manifest: set `MFS_NO_ADMIN_MANIFEST=1` before building.

## Window and native extras
- Dark theme; size/position remembered (window-state plugin). First run opens maximised on the secondary monitor if present.
- F11 fullscreen, tray menu: Oeffnen, Vollbild, Immer im Vordergrund, NOTAUS, Beenden (also buttons on the splash).
- Closing the window hides it to the tray (flight keeps running); quit via tray "Beenden" (stops the backend).
- Single instance (second start just focuses the window).
- Title bar and tray tooltip: `phase NN%`. Notifications on flight complete and alarm/error events.
- **Kill hotkey**: Ctrl+Alt+K (global) or F12 (while the window is focused) POSTs `{"name":"kill"}` to
  `/api/command` directly from Rust, so it works even if the page hangs.

## Dev
Needs Rust (stable) and WebView2. No Node.

    cd desktop/src-tauri
    $env:CARGO_BUILD_JOBS=2; cargo check
    cargo run                 # real backend (`auto`), unelevated
    cargo run -- --demo       # synthetic flight (`ui-demo`)
    cargo run -- --port 8800

The exe must run from inside the repo (it finds `pyproject.toml` upward from the exe/cwd).
