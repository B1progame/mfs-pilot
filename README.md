<p align="center">
  <img src="docs/images/hero.jpg" alt="MFS Pilot: cockpit view on the PC and remote control on the phone" width="100%">
</p>

<p align="center">
  <a href="https://github.com/B1progame/mfs-pilot/releases"><b>Download (beta)</b></a> &nbsp;·&nbsp;
  <a href="https://b1progame.github.io/mfs-pilot/remote/">Phone control</a> &nbsp;·&nbsp;
  <a href="ROADMAP.md">Roadmap</a> &nbsp;·&nbsp;
  <a href="README.de.md">Deutsch</a>
</p>

---

MFS Pilot is an autopilot for **Microsoft Flight Simulator 2024**. You pick a flight in the game and press START.
The pilot then tries to do the rest: engine start, radio, taxi, takeoff, cruise, approach, landing, taxi in and shutdown.
You watch, and you can take over at any time.

> **Beta.** Only the Cessna 172 G1000 has been tried in the real game, and a complete flight from gate to gate
> is not yet verified there. Much of the behaviour has been tested only in a built-in simulator. Keep a hand on the controls.

## Screenshots

All screenshots show the built-in demo with made-up flight data.

![Cockpit: primary display, moving map, AI reasoning and sim rate](docs/images/cockpit.jpg)
*Cockpit: instruments, moving map, what the pilot is doing and why.*

| ![Home page with the current flight and recent flights](docs/images/home.jpg) | ![Aircraft page with profile and live values](docs/images/aircraft.jpg) |
|:---:|:---:|
| Home: current flight and history | Aircraft: profile and live values |

![Remote control on phone and iPad](docs/images/remote.jpg)
*Remote control on a phone and an iPad.*

## Features

- **One button.** Reads the loaded flight (route, runways, weather, fuel) and starts.
- **Take over in the air.** Hand a running flight to the pilot.
- **Explains itself.** Current action, reason, next steps, checks and a decision log.
- **Sim rate** from 0.25x to 16x, automatic or manual. The pilot lowers it before demanding phases.
- **Emergency landing** to the nearest suitable airport (not yet verified in the game).
- **Phone and tablet remote**, off until you switch it on.
- **Aircraft profiles**, with basic profiles derived for unknown aircraft (untested).
- **Desktop interface** in German and English, plus a flight note after every flight.

## Requirements

- Windows 11
- Microsoft Flight Simulator 2024, in windowed or borderless mode

## Install

1. Open [Releases](https://github.com/B1progame/mfs-pilot/releases) and download **MFS-Pilot-Setup-…-beta.exe** (beta). The installer is not code-signed, so Windows SmartScreen may warn: choose "More info", then "Run anyway". No administrator rights are needed, and the app updates itself.
2. Run the setup and follow the steps.
3. If the app reports that SimConnect is missing, install the MSFS 2024 SDK from the simulator's developer mode.

Beta releases are marked as pre-release, so look at the full release list rather than "latest".

## Quick start

1. Start MSFS 2024 and load a flight **with a flight plan**. For a first try: Cessna 172 G1000, Free Flight,
   an easy flat airport, good weather.
2. Press **B** in the game to set the altimeter.
3. Start MFS Pilot and wait for "Connected".
4. Set the sim rate to 1x, press **START** and watch.

## Safety and limits

- **Stop at any time:** `Ctrl+Alt+K`, `F12` or the red button in the app.
- The pilot has no model of terrain or other traffic. Avoid mountain routes.
- Radio (ATC window) handling and the Enter confirmation are unreliable; be ready to press them yourself.
- In Career mode, an aborted flight or a diversion can cost you the contract.
- For simulation only. Never use it for real aviation.

## Phone control

Turn it on in the desktop app (gear icon, phone control), then open
**https://b1progame.github.io/mfs-pilot/remote/** on your phone and enter the key shown on the PC.

Messages are encrypted with AES-256 and relayed through a public MQTT broker, which can still see your IP address
and message timing. Anyone with the key can control your flight and see its position. Do not rely on the phone
as your only way to stop. Details: [docs/HANDY.md](docs/HANDY.md) (German).

## Documentation

| Document | Content |
|---|---|
| [ROADMAP.md](ROADMAP.md) | What comes next |
| [ANLEITUNG.md](ANLEITUNG.md) | Step-by-step guide (German) |
| [GUIDE.md](GUIDE.md) | Full manual |
| [TEST_GUIDE.md](TEST_GUIDE.md) | Staged first tests |
| [docs/FLUGZEUGE.md](docs/FLUGZEUGE.md) | Aircraft (German) |
| [docs/HANDY.md](docs/HANDY.md) | Phone control and security (German) |

## Development

Python 3.11 or newer.

```bash
pip install -e .[dev]
mfs-pilot selftest            # offline checks
mfs-pilot demo --open         # full demo flight, no simulator needed
python -m pytest tests -q
```

The desktop shell (Tauri) lives in [`desktop/`](desktop/README.md).

---

<sub>Not affiliated with or endorsed by Microsoft or Asobo Studio. Map data © OpenStreetMap contributors.</sub>
