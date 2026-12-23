# Umstellung auf Rust

Ziel: Der Pilot laeuft ganz in Rust, ohne Python. Die Python-Version bleibt die aktive Version,
bis Rust dasselbe kann. Erst dann wird sie entfernt.

Umfang (Stand 2026-12-23): rund 17 300 Zeilen Python, 4 800 Zeilen Tests.

| Schritt | Inhalt | Python-Vorlage | Stand |
|---|---|---|---|
| 1 | Grundlagen: Geometrie, Regler | geo.py, ctrl/pid.py | fertig (rust/core) |
| 2 | Datentypen, Flugzeugprofile | types.py, profile.py | fertig (rust/core) |
| 3 | Regler: Rollen, Start, Reiseflug, Anflug, Landung | ctrl/ | fertig: common, taxi, takeoff, enroute, approach, landing (rust/core/src/ctrl) |
| 4 | Simulator: SimConnect.dll direkt, Testsimulator | sim/ | fertig: fake, msfs, Wetterwerte (rust/core/src/sim); noch nie gegen MSFS gelaufen |
| 5 | Ablauf, Zeitraffer, Sicherheit, Logbuch | pilot.py, safety.py, logbook.py | offen |
| 6 | Navigation und Flughaefen | nav/, divert.py | offen |
| 7 | Bildschirm lesen (Windows-OCR), Funk, Karriere | ui/, atc/, career/ | offen |
| 8 | Oberflaeche direkt in Tauri, Handy-Steuerung | web/ | offen |
| 9 | Installer ohne Python, Python-Code loeschen | installer/ | offen |

Regeln: Jeder Schritt bringt die passenden Tests mit. Bau mit `CARGO_BUILD_JOBS=2`.

Schritt 3, Vergleich: `rust/core/tests/ctrl.rs` spielt Aufzeichnungen der Python-Regler (im Python-Testsimulator
geflogen, `tests/data/ctrl_traces.json`) nach und vergleicht Befehle, Status und Simulator-Aufrufe.
Noch nicht durch Aufzeichnungen abgedeckt: Startabbruch, Durchstarten aus Anflug/Landung, Route aus dem Spiel
(gps_plan), Spoiler/Umkehrschub, Aufsetzen mit Abprallen.

Schritt 4:
- `sim/fake.rs` (inkl. numpy-Zufallszahlen in `rng.rs`: gleiche Turbulenz und gleiches Rauschen je Seed),
  `sim/msfs.rs` (Umrechnung, Ereignisse, Verbindung), `sim/simconnect.rs` (SimConnect.dll zur Laufzeit,
  ohne Threads ueber `SimConnect_GetNextDispatch`).
- Tests: `rust/core/tests/sim.rs` vergleicht mit Python-Aufzeichnungen (`tests/data/gen_sim_traces.py`,
  `sim_traces.json`). Kein Test ruft `SimConnect_Open` auf.
- Am laufenden Spiel zu pruefen: Verbindungsaufbau, periodische Daten, Ereignisse, `set_var`,
  TITLE als STRING256, Input Events.
- Nicht portiert: `sim/probe.py`, `sim/scan_vars.py` (Diagnosewerkzeuge).

