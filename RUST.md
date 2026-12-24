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
| 5 | Ablauf, Zeitraffer, Sicherheit, Logbuch | pilot.py, safety.py, logbook.py | fertig (rust/core/src/pilot, safety.rs, logbook.rs); nur gegen den Testsimulator, Funk/Oberflaeche/Wetter/Gelaende noch nicht angeschlossen |
| 6 | Navigation und Flughaefen | nav/, divert.py | fertig (rust/core/src/nav, divert.rs); Live-Teil ungeprueft, noch nicht am Ablauf angeschlossen |
| 7 | Bildschirm lesen (Windows-OCR), Funk, Karriere | ui/, atc/, career/ | portiert: atc, career, ui (rust/core/src); noch nie gegen MSFS gelaufen, nicht an App und Ablauf angeschlossen |
| 8 | Oberflaeche direkt in Tauri, Handy-Steuerung | web/ | angefangen: eigene App rust/app mit Demoflug; nicht an MSFS angeschlossen, Handy-Steuerung offen |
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

Schritt 5:
- `pilot/` (Flugphasen, Zeitraffer, Rollen, Startfolge, Notlandung, Gleitflug), `safety.rs`, `logbook.rs`.
  `nav` ist angeschlossen (Rollnetz), `divert::AirportSource` passt an `PilotOptions::airports`.
- Tests: `rust/core/tests/pilot.rs` fliegt sechs ganze Fluege (Autopilot, Handflug, 4x mit Durchstarten,
  Notlandung, Ausrichten, Demoflug mit Rollnetz) und vergleicht Phasen, Position, Ereignisse mit dem
  Python-Piloten (`tests/data/gen_pilot_traces.py`). `tests/safety_log.rs` vergleicht Waechter und Berichte
  (`tests/data/gen_safety_traces.py`).
- Nicht durch Vergleich abgedeckt: Triebwerksausfall/Gleitflug, Startwiederholung, Funk, Wetter- und
  Gelaendepruefung, Befehle der Oberflaeche, Eingriff des Nutzers, `stop_after`, Verbindungsverlust.
- Als Schnittstelle vorbereitet (`pilot/services.rs`), aber ohne Rust-Umsetzung: Funk (`atc/` noch nicht
  angebunden), Oberflaeche, Missionsanzeige, Wetter (weather.py), Gelaende (terrain.py).
- Nicht portiert: `mind.py` (Erklaerungen), `progress.py`, Flugplan-Aufbau aus cli.py/session.py.
- Anders als Python: keine Threads (Funk und Flughafensuche halten den Takt an, Zeitraffer wartet deshalb
  nicht auf offene Funkanfragen), Logbuch ohne festen `runs/`-Ordner.
- Nie gegen MSFS gelaufen.

Schritt 6:
- `nav/taxi_graph.rs` (Rollnetz, Wege, Freigabetext, Wegpunkte, gleiches JSON), `nav/facility.rs`
  (Datensaetze, Graph, Cache, Live-Leser), `divert.rs` (Ausweichflughafen).
- Tests: `rust/core/tests/nav.rs` vergleicht mit Python-Ergebnissen (`tests/data/gen_nav_traces.py`,
  `nav_traces.json`) an erfundenen Flughaefen. Die Dateien in `profiles/airports` sind nicht in git: fuer sie
  stehen nur Ergebnisse mit Pruefsumme darin; fehlende oder geaenderte Dateien werden uebersprungen.
- Nie gegen MSFS gelaufen: `FacilityReader`, Flughafenliste, Belagabfrage.
- Anders als Python: statt Ausnahmen (leeres Netz, unbekannter Knoten) kommt ein leerer Weg zurueck;
  statt `default_source(sim)` waehlt der Aufrufer `AirportSource::new` oder `::live`; Warnungen gehen auf stderr.
- Wie in Python uebernommen: ein 92-Byte-Landebahndatensatz wird im 80-Byte-Format gelesen, seine vier
  Kennzeichen (closed/landing) stimmen dann nicht. Sie werden derzeit nirgends benutzt.

Schritt 7:
- `atc/` (Menue, Regeln, Freigabetext, CommBus-Daten, Ablauf je Phase), `career/` (Bildschirme, Auftraege,
  Flugplaner, Planbau, Schleife), `ui/` (OCR-Textvergleich wie difflib, Windows-OCR, Eingabe, Fenster mit
  Bildschirmfoto, Intercom, Mission Steps).
- Tests: `atc.rs`, `career.rs`, `flightplan.rs`, `ui.rs` vergleichen mit Python-Ergebnissen (`tests/data/gen_*`).
  `career_loop.rs` (Schleife, Planbau) hat keinen Python-Vergleich. Kein Test sendet Tasten oder Klicks.
- Nicht portiert: CommBus-Abo ueber SimConnect (`start`/`stop`), Dashboard-Meldungen und -Befehle der
  Karriere (kommt mit Schritt 8), Screenshots im Debug-Ordner (nur JSON).
- Nicht angeschlossen: `atc::agent` an `pilot::Atc` (MenuAtc), `career::run::Flyer` an den Ablauf,
  `ui::mission` an einen Thread, die echten Windows-Teile an `MenuIo`, `CareerIo`, `PlannerIo`.
- Anders als Python: Windows-OCR statt RapidOCR (liest evtl. anders, Schwellen am Spiel pruefen);
  Bildschirmfoto ueber GDI statt mss (Prozess muss DPI-aware sein); Intercom-Log in UTC.
- Wie in Python: der Karriere-Planer wartet auf "stuck", die Zustandsmaschine meldet aber "failed".
- Nie gegen MSFS gelaufen.

Schritt 8:
- `rust/app/`: eigene Tauri-App (eigener Workspace). Start: `cd rust/app`, `CARGO_BUILD_JOBS=2`, `cargo run`.
  `cargo run -- --serve` startet nur den lokalen Server (http://127.0.0.1:8791/), ohne Fenster.
- Oberflaeche ist eine Kopie von `mfs_pilot/web/static/index.html` (Aenderungen dort muessen nachgezogen werden),
  dazu `ui/app.css` und `ui/app.js`: Licht am Zeiger, Karten gleiten beim Seitenwechsel ein, kein Daueranimieren.
- Server in Rust (`src/server.rs`, `src/store.rs`); der Demoflug (`src/demo.rs`) ist der Rust-Pilot im
  Testsimulator, in Echtzeit, immer wieder.
- Fehlt: MSFS-Verbindung, Funk, Wetter, Gelaende, Karriere, Planen/Scannen, Gedanken der KI, Fortschritt in
  Prozent, Funkprotokoll, Handy-Steuerung, Tray, Kurztasten, Auto-Update (Schalter sind ausgeblendet),
  Flugrouten-Bilder, gespeicherte Einstellungen und Fluege (nur bis zum Schliessen).
