# MFS Pilot ATC companion (in-sim panel)

**Status: UNVERIFIED.** Written from an older, also never-validated probe. It has not been built or loaded
in MSFS 2024. The Python side is tested only with synthetic payloads. OCR stays the fallback.

## What it does
An in-game panel registers `JS_LISTENER_ATC` (and, experimentally, `JS_LISTENER_OBJECTIVES`) and forwards
the data over CommBus to the external app.

| Event | Direction | Payload |
|---|---|---|
| `MFS_PILOT.ATC.V1` | sim -> app | `{schema:"MFS_PILOT.ATC", v:1, session, seq, ts, kind:"atc", prompt, options:[{index,text,active,menu_number}], selectable:[menu numbers], radio_on, message_playing, atis, dialogs}` (also `kind:"choose_ack"`) |
| `MFS_PILOT.MISSION.V1` | sim -> app | experimental raw objective dump, `kind:"mission_raw"` (not parsed by Python yet) |
| `MFS_PILOT.ATC.CHOOSE` | app -> sim | `{seq, index}` |

`seq` rises per `session` (new panel load = new session id); the Python side drops duplicates and
out-of-order packets. `menu_number` counts only active options; it is a guess that this matches the key
number ATC_MENU_n expects.

Selecting through the listener is **off** (`CONFIG.tryListenerChoose` in `MfsPilotAtc.js`) because the call name
is unknown. Without it, Python presses ATC_MENU_n or the digit key instead.

## Install (unverified)
1. Folder `native/companion/` is the package source. The panel definition
   `PackageSources/InGamePanels/MFS_PILOT_ATC.xml` must be compiled to `MFS_PILOT_ATC.spb` with the
   **MSFS 2024 SDK Package Builder** (Dev Mode > Project Editor, add this folder, Build). An in-game panel
   cannot load from the loose XML. Copy the built `.spb` into `InGamePanels/` of the package.
2. Copy the package folder (`manifest.json`, `layout.json`, `html_ui/`, `InGamePanels/`) to the Community folder
   as `...\Community\mfs-pilot-atc-companion\`. Regenerate `layout.json` when files change (Package Builder does it).
   - MS Store / Game Pass: `%LOCALAPPDATA%\Packages\Microsoft.Limitless_8wekyb3d8bbwe\LocalCache\Packages\Community`
   - Steam: `%APPDATA%\Microsoft Flight Simulator 2024\Packages\Community`
   - If unsure, check `UserCfg.opt` (`InstalledPackagesPath`). These paths are from memory and unchecked.
3. Start MSFS 2024, enter a flight, enable the "MFS Pilot ATC" toolbar button (the panel needs the
   toolbar entry; a toolbar-less auto-open is not known to work).

## Verify
- The panel shows "ATC forwarded, seq N" and lists options when the ATC menu has content.
- `mp-error` text in the panel shows registration failures.
- Python: `reader = CommBusAtcReader(fallback=ocr_reader); reader.start(simconnect)`, then check
  `reader.accepted > 0`. If `reader.error` stays set or `accepted` is 0, the route does not work. Keep OCR.
- Needs a SimConnect DLL with `SimConnect_SubscribeToCommBusEvent` (MSFS 2024 SDK). Python-to-sim
  `CHOOSE` needs a sender (`send=`), which is not implemented here.

## Packaging notes
Do not ship `_PackageInt`/`Packages` build output in git. Bump `package_version` per change.
