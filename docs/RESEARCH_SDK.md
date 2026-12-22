# MSFS 2024 SDK research for a no-OCR autonomous pilot

Date: 2026-12-20. Method: a handful of web searches (about 6) on search-result snippets; I fetched no full pages (WebFetch was blocked by a hook). Confidence is marked [certain] (seen in official docs or a search result), [likely], or [unknown]. Treat everything marked unknown as a test item. Weaker evidence than planned, so verify before building on it.

## 1. Weather
- SimConnect weather functions such as SimConnect_WeatherCreateStation are marked deprecated in the 2024 reference [certain]: https://docs.flightsimulator.com/msfs2024/retail/programming-apis/simconnect/simconnect-api-reference/
- A developer-support answer (date unknown, probably 2020-era) says there is no SimConnect weather preset API; presets are only reachable through the sim's internal JS (Weather.js) and are undocumented [likely, possibly outdated]: https://devsupport.flightsimulator.com/t/simconnect-weather-preset-api/5216
- Reading weather: use ambient SimVars (AMBIENT WIND VELOCITY/DIRECTION, AMBIENT VISIBILITY, AMBIENT PRECIP STATE, AMBIENT TEMPERATURE, SEA LEVEL PRESSURE, AMBIENT CLOUD STATE). These describe the weather at the aircraft and are the reliable no-OCR way [likely]. The SimVar index: https://docs.flightsimulator.com/msfs2024/retail/programming-apis/simvars/simulation-variables/
- METAR text is not a SimVar. Live weather in 2024 is a continuous model and does not copy the airport METAR exactly; SimConnect values can differ from the METAR [certain, community reports]: https://www.avsim.com/forums/topic/637024-live-weather-metar-and-temp-sent-via-simconnect-do-not-match/ . Fetch METAR from an outside source (aviationweather.gov) for briefing, and use SimVars for what the sim really renders.
- Setting weather from outside: no documented API. Options are a `.flt` or weather preset file chosen before the flight, third-party tools (METAR by spectrun: https://spectrun.itch.io/metar-by-spectrun), or your own JS panel calling the internal weather module. [unknown]

## 2. Flight plan
- The flight-plan APIs read an internal ATC flight-plan structure, not the PLN file. A SimConnect event reports the PLN file name used to build it. In 2024 the plan must be filed with ATC before ATC recognises it (community-sourced, unverified): https://devsupport.flightsimulator.com/ (search "flight plan API").
- The EFB loads a PLN and can change the runway even when "ATC enforce flight plan" is on: https://forums.flightsimulator.com/t/efb-pln-load-is-changing-runway-but-atc-enforce-flight-plan-on/692159
- SimConnect can create and set flight plans for AI aircraft (SimConnect_AISetAircraftFlightPlan, SimConnect_AICreateEnrouteATCAircraft): https://docs.flightsimulator.com/msfs2024/retail/programming-apis/simconnect/simconnect-sdk/ . That is for AI, not the user aircraft.
- Practical route: build a `.pln` (XML) yourself and pick it in the Free Flight start (or load via the EFB), then read progress with GPS SimVars (GPS WP NEXT ID, GPS WP DISTANCE, GPS FLIGHT PLAN WP COUNT, GPS FLIGHT PLAN WP INDEX) and the facility API for airport and runway data [likely]. Option: do the navigation yourself from your own route and fly with autopilot heading/altitude events instead of relying on the sim's plan [certain, this always works].

## 3. ATC
- Events: ATC_MENU_OPEN, ATC_MENU_CLOSE, ATC_MENU_1 to ATC_MENU_0 exist as key events; ATC_MENU_n only selects when the menu is open [likely]: https://forums.flightsimulator.com/t/simconnect-open-atc-window-not-working/316579
- A bug report says mapping ATC_MENU_OPEN via SimConnect_MapClientEventToSimEvent failed in SDK 0.23.1; status unknown: https://devsupport.flightsimulator.com/t/sdk-0-23-1-event-id-atc-menu-open-not-recognized/8538
- Reading the option text: no SimVar or SimConnect call is documented for the menu text [unknown]. The likely route is a JS panel or the ATC view listener (JS_LISTENER_ATC / ViewListener) inside the sim, forwarding text over CommBus. I could not confirm names or content. Test in the sim.
- Known issue: "No available ATC options" at some custom airports: https://www.avsim.com/forums/topic/701078-fix-for-no-available-atc-options-in-fs-2024/
- AI aircraft and ATC-controlled traffic creation exists, but is separate from the ATC the player talks to.
- Cleared taxi path or runway SimVars: not found in docs [unknown].

## 4. Career, missions, EFB, UI
- No documented programmatic API for pressing Fly, accepting a contract, or skipping menus [unknown]. The 2024 UI is JS/HTML; a JS panel might call internal listeners, but I found nothing public. Mission events such as MissionCompleted: not confirmed [unknown]. Free Flight start can be set up by command line or `.flt` files; check the SDK samples. Use the keyboard (SimConnect cannot drive menus) as the fallback.

## 5. Extending the SDK
- Communication API (CommBus) lets WASM modules, JS gauges and SimConnect clients exchange events; SimConnect_SubscribeToCommBusEvent and a CommBus call function exist [certain]: https://docs.flightsimulator.com/msfs2024/retail/programming-apis/simconnect/api-reference/communication/communication-api/ and https://docs.flightsimulator.com/msfs2024/html/6_Programming_APIs/JavaScript/Communication_API/Communication_API.htm
- Header MSFS_CommBus.h for WASM; WASM modules for 2024 must link MSFS_WasmVersions.a to be detected as 2024 modules; the new WASM Variables API is preferred over the legacy one [certain]: https://docs.flightsimulator.com/msfs2024/retail/programming-apis/wasm/webassembly/
- Toolchain: MSFS 2024 SDK (installed via Developer Mode), Visual Studio with the SDK's project templates and clang/wasm tools for C++; Rust modules via infinity-rs (renamed from msfs, 0.2.x, targets the 2024 WASM SDK, docs.rs build had failed for one version): https://docs.rs/crate/infinity-rs/0.2.8 [likely]
- Package layout: a folder in Community with manifest.json and layout.json (built by the SDK's Package Tool); JS gauges or panels are HTML/JS files in the package [likely].
- Pitfalls: building against the old SDK disables 2024 features [certain]; Career or mission restrictions on community packages and signing requirements: not found [unknown]; the Marketplace needs signing but local Community use does not [likely]. SimConnect may stall when the sim is paused: https://forums.flightsimulator.com/t/simconnect-seems-to-stop-when-pausing-the-game-leading-to-apps-like-beyond-atc-to-stop-working/671424

## 6. Rust side
- simconnect-sdk 0.2.x: opinionated client, facilities cache and requests supported; input events not documented [likely]: https://docs.rs/simconnect-sdk
- simconnect-sys (raw FFI), last seen release 0.24.3 from 2024, so it may predate 2024 additions [likely]: https://lib.rs/crates/simconnect-sys
- jcramb/simconnect-rs has an input-event sample: https://github.com/jcramb/simconnect-rs [likely, not confirmed for 2024 completeness]
- Safest option: call SimConnect.dll from the 2024 SDK via bindgen or the `windows`/libloading crates, so all new 2024 functions (input events, CommBus) are available. The SDK includes a C header and DLL.

## 7. UI scale
- SimVars, SimConnect, CommBus, and WASM do not depend on UI scale or window mode. Only screen reading or synthetic clicks depend on it. A no-OCR design removes the UI scale and windowed-mode requirements from the user guide (keyboard focus may still matter for keystroke fallbacks).

## Recommended architecture for a no-OCR autonomous pilot
Run the Tauri/Rust app as a SimConnect client (own bindings to the 2024 SDK DLL) for all flight control, telemetry, input events and facility data, with weather from SimVars plus an external METAR feed for the briefing. Build a small companion package in Community: a JS panel (and optionally a WASM module) that runs inside the sim, hooks the ATC and UI view listeners, and sends the menu text and the chosen option or UI action over CommBus to the app, which subscribes via SimConnect_SubscribeToCommBusEvent. Drive the flight yourself (route from your own .pln, autopilot events, state machine) rather than depend on the sim's ATC flow, and use ATC_MENU_n events or the JS path only for the radio calls. Keep a keyboard-input fallback for menus.

## Unknowns to test in the real sim
1. Does ATC_MENU_OPEN and ATC_MENU_n work via SimConnect in 2024 in Free Flight?
2. Can a JS panel read ATC options text (which listener name, which fields)?
3. Is there any SimVar or event for taxi clearance, assigned runway, or cleared state?
4. Can weather be set at runtime from JS or SimConnect, and which preset names exist?
5. Do GPS flight plan SimVars populate after loading a PLN via EFB, and does the sim ATC accept it without filing?
6. Can Fly/Start buttons in Free Flight and Career be triggered from JS or CommBus?
7. Do community JS/WASM packages load in Career mode and with mission scenarios?
8. Does SimConnect (and CommBus) keep running while the sim is paused or in menus?
9. Are 2024 input events usable through simconnect-sdk or only through the raw DLL?
10. Does infinity-rs build against the current SDK version (docs.rs build failed for 0.2.4)?
