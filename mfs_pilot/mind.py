"""The pilot's mind: a live, human-readable model of what the AI is doing, why, and what comes next.

    mind = Mind(lang="de")
    mind.attach(plan, aircraft)                       # once per flight
    mind.update(state, phase, controller_status, ctx)  # every tick, cheap (throttled internally)
    mind.decide("go", "Wetter ok", why="...")          # append-only decision log
    mind.snapshot()                                    # JSON-friendly dict for the dashboard

Pure computation: no sim access, no threads. All text comes from the string table ``S`` (German first,
English second); ``ctx`` is a plain dict the pilot fills (see ``Pilot._mind_ctx``), every key optional.

Snapshot keys: lang, ts, phase, sub, now, why, next[{id,text,trigger,dist_nm,eta_s}], focus[{id,label,
value,state}], checks[{id,name,state,detail,value?,limit?}], stabilised, mode, mode_text, confidence,
decisions[{seq,t,kind,text,why,phase}], decision_seq, atc[{t,dir,goal,text}], alerts[{key,level,text}],
engine{running,rpm,throttle,fuel_gal,fuel_flow_gph,endurance_min}, wind{dir,kt,gust_kt,head_kt,cross_kt,
source}, sim_rate{actual,target,mode,cap,cap_reason}.
"""
from __future__ import annotations

import math
import time
from collections import deque
from typing import Any, Callable, Optional

from . import geo

NM = 1852.0
DECISION_CAP = 200
ATC_CAP = 12

# ====================================================================================== strings
S: dict = {
    "de": {
        # now
        "now.preflight": "Ich prüfe Wetter, Route und Treibstoff, bevor ich starte",
        "now.preflight_wait": "Ich warte, bis das Wetter besser wird",
        "now.engine_start": "Ich starte das Triebwerk (Versuch {n})",
        "now.taxi_out": "Ich rolle mit {gs:.0f} kt zur Startbahn {rw}, noch {rem:.0f} m",
        "now.taxi_hold": "Ich halte an und warte auf die Freigabe zum Weiterrollen",
        "now.lineup": "Ich richte mich auf Piste {rw} aus",
        "now.takeoff": "Ich beschleunige auf Piste {rw}: {ias:.0f} kt, Rotation bei {vr:.0f} kt",
        "now.climb": "Ich halte {ias:.0f} kt und steige mit {vs:.0f} ft/min auf {tgt:.0f} ft",
        "now.cruise": "Ich halte {alt:.0f} ft und {ias:.0f} kt und folge dem Flugplan",
        "now.descent": "Ich sinke mit {vs:.0f} ft/min bei {ias:.0f} kt Richtung {dest}",
        "now.approach": "Ich fliege zum Endanflugpunkt von Piste {rw}, Klappenstufe {stage}",
        "now.final": "Ich fliege den Endanflug auf Piste {rw}: {ias:.0f} kt, Sinkrate {sink:.0f} ft/min",
        "now.goaround": "Ich fliege durch und steige auf {tgt:.0f} ft",
        "now.pattern": "Ich fliege eine neue Platzrunde zurück auf den Gleitpfad",
        "now.glide": "Triebwerk aus: ich gleite zu Piste {rw}",
        "now.landing": "Ich fliege den letzten Anflug und fange gleich ab ({agl:.0f} ft über Grund)",
        "now.flare": "Ich fange ab und setze auf ({agl:.0f} ft über Grund)",
        "now.rollout": "Ich bremse auf der Piste aus, {ias:.0f} kt",
        "now.taxi_in": "Ich rolle mit {gs:.0f} kt zum Parkplatz",
        "now.taxi_wait": "Ich warte auf die Rollfreigabe zum Parkplatz",
        "now.shutdown": "Ich fahre das Triebwerk herunter und parke",
        "now.done": "Flug beendet, Flugzeug geparkt",
        "now.abort": "Flug abgebrochen: {reason}",
        "now.paused": "Simulation pausiert: {reason}",
        "now.takeover": "Du steuerst selbst, ich halte mich zurück",
        "now.idle": "Warte auf den Start",
        # why
        "why.preflight": "Erst Wetter, Route und Sprit prüfen, dann geht es los",
        "why.preflight_wait": "Das Wetter liegt über den Grenzen, ich starte nicht in einen No-Go",
        "why.engine_start": "Ohne laufendes Triebwerk kein Rollen; Startablauf des Flugzeugprofils",
        "why.taxi_out": "Rollweg zur Piste laut Rollkarte, ruhig und mit Abstand zur Bahnkante",
        "why.taxi_hold": "Rollfreigabe oder Haltepunkt abwarten",
        "why.lineup": "Genau auf die Mittellinie, bevor ich Gas gebe",
        "why.takeoff": "Vollgas bis Rotationsgeschwindigkeit, Mittellinie mit dem Seitenruder halten",
        "why.climb": "Steigflug mit {v:.0f} kt für die beste Steigrate bis zur Reiseflughöhe laut Flugplan",
        "why.cruise": "Reiseflughöhe laut Flugplan {alt:.0f} ft; Autopilot folgt der Route",
        "why.cruise_hand": "Reiseflughöhe laut Flugplan {alt:.0f} ft; ich steuere von Hand, weil der Autopilot fehlt",
        "why.descent": "Sinkflug früh genug, damit ich stabil auf Anflughöhe ankomme",
        "why.approach": "Konfigurieren und auf die verlängerte Mittellinie einfädeln",
        "why.final": "Stabilisierter Anflug: Geschwindigkeit, Sinkrate und Linie müssen vor 1000 ft passen",
        "why.goaround": "Der Anflug war nicht stabil ({reason}), also sicher durchstarten",
        "why.pattern": "Zurück auf den Endanflug, mit sauberer Konfiguration",
        "why.glide": "Notfall: bestes Gleiten Richtung Piste, Landung ohne Triebwerk",
        "why.landing": "Abfangen und sanft aufsetzen, Mittellinie halten",
        "why.rollout": "Spurhalten und bremsen, bis ich langsam genug bin",
        "why.taxi_in": "Zur Parkposition rollen",
        "why.shutdown": "Feststellbremse, Triebwerk aus, Flug abschließen",
        "why.done": "Alles erledigt, bereit für den nächsten Flug",
        "why.abort": "Sicherheit geht vor",
        "why.paused": "Ich habe die Simulation angehalten, damit nichts passiert",
        "why.takeover": "Du hast die Steuerung übernommen, ich übernehme wieder, wenn du loslässt",
        # next steps: text and trigger
        "n.wx_check": "Wetter, Route und Treibstoff prüfen", "t.wx_check": "jetzt",
        "n.engine_start": "Triebwerk starten", "t.engine_start": "nach dem Preflight",
        "n.engine_running": "Triebwerk läuft, dann rolle ich los", "t.engine_running": "sobald der Motor stabil läuft",
        "n.taxi_clearance": "Rollfreigabe holen", "t.taxi_clearance": "per Funk",
        "n.hold_short": "Rollen bis zum Haltepunkt, noch {d:.0f} m", "t.hold_short": "Rollweg zu Ende",
        "n.lineup": "Auf Piste {rw} einrollen und ausrichten", "t.lineup": "nach dem Haltepunkt",
        "n.takeoff_clr": "Startfreigabe holen und Gas geben", "t.takeoff_clr": "Freigabe liegt vor",
        "n.rotate": "Rotation bei {vr:.0f} kt", "t.rotate": "IAS ≥ {vr:.0f} kt",
        "n.initial_climb": "Sicher steigen, dann Fahrwerk und Klappen einfahren", "t.initial_climb": "500 ft über Grund",
        "n.top_of_climb": "Reiseflughöhe {tgt:.0f} ft erreichen", "t.top_of_climb": "noch {d:.0f} ft",
        "n.tod": "Sinkflug beginnt in {d:.0f} NM", "t.tod": "Top of Descent",
        "n.approach_brief": "Anflug vorbereiten und ATC rufen", "t.approach_brief": "vor dem Sinkflug",
        "n.final_fix": "Endanflugpunkt in {d:.0f} NM erreichen", "t.final_fix": "Ende der Route",
        "n.configure": "Klappen auf Stufe {stage} ausfahren", "t.configure": "bei {d:.0f} NM oder langsamer als Vfe",
        "n.gear_down": "Fahrwerk ausfahren", "t.gear_down": "spätestens bei 1500 ft über Grund",
        "n.gate": "Stabilisierungs-Check bei 1000 ft über Grund", "t.gate": "noch {d:.0f} ft",
        "n.handover": "Übergabe an die Landung bei 500 ft", "t.handover": "noch {d:.0f} ft",
        "n.flare": "Abfangen bei {h:.0f} ft über Grund", "t.flare": "noch {d:.0f} ft",
        "n.touchdown": "Aufsetzen", "t.touchdown": "nach dem Abfangen",
        "n.rollout": "Ausrollen und bremsen", "t.rollout": "nach dem Aufsetzen",
        "n.vacate": "Piste verlassen", "t.vacate": "unter Rollgeschwindigkeit",
        "n.taxi_in": "Zum Parkplatz rollen", "t.taxi_in": "Piste frei",
        "n.parking": "Parkposition erreichen, noch {d:.0f} m", "t.parking": "Rollweg zu Ende",
        "n.shutdown": "Triebwerk abstellen", "t.shutdown": "nach dem Parken",
        "n.done": "Flug abschließen und Bericht schreiben", "t.done": "nach dem Abstellen",
        "n.next_flight": "Nächsten Flug im Spiel wählen", "t.next_flight": "wenn du bereit bist",
        "n.reapproach": "Neuer Anflug", "t.reapproach": "nach dem Durchstarten",
        "n.altitude_goaround": "Sicherheitshöhe {tgt:.0f} ft erreichen", "t.altitude_goaround": "noch {d:.0f} ft",
        # focus labels
        "f.cross": "Mittellinie", "f.xtk": "Abweichung vom Kurs", "f.alt_err": "Höhenabweichung",
        "f.sink": "Sinkrate", "f.ias": "Geschwindigkeit", "f.dev": "Gleitpfad", "f.rem": "Rollweg übrig",
        "f.rate": "Sim-Rate", "f.agl": "Höhe über Grund", "f.fuel": "Treibstoff", "f.gs": "Rollgeschwindigkeit",
        "f.right": "rechts", "f.left": "links", "f.high": "darüber", "f.low": "darunter",
        # checks
        "c.weather": "Wetter", "c.route": "Route", "c.fuel": "Treibstoff", "c.engine": "Triebwerk",
        "c.autopilot": "Autopilot", "c.simrate": "Sim-Rate", "c.safety": "Sicherheit",
        "c.ap_ok": "Autopilot bereit", "c.ap_hand": "kein Autopilot, ich steuere von Hand",
        "c.ap_fail": "Autopilot ausgefallen: {why}", "c.ap_pending": "wird beim Preflight geprüft",
        "c.engine_run": "läuft, {rpm:.0f} U/min", "c.engine_off": "aus", "c.engine_fail": "ausgefallen",
        "c.fuel_val": "{g:.0f} gal", "c.fuel_val_end": "{g:.0f} gal, reicht für ca. {m:.0f} min",
        "c.route_val": "{o} nach {d}, Abweichung {x:.0f} m", "c.safety_ok": "keine Warnungen",
        "c.pending": "noch nicht geprüft", "c.simrate_val": "{a:g}x (Ziel {t:g}x)",
        "c.stab_speed": "Geschwindigkeit", "c.stab_sink": "Sinkrate", "c.stab_line": "Mittellinie",
        "c.stab_glide": "Gleitpfad", "c.stab_gear": "Fahrwerk", "c.stab_flaps": "Klappen",
        "c.down": "unten", "c.not_down": "nicht unten", "c.set": "gesetzt", "c.not_set": "nicht gesetzt",
        # modes
        "m.autopilot": "Autopilot", "m.hand": "Handflug", "m.manual": "Manuelle Übernahme",
        # decisions
        "d.runways": "Abflug Piste {dep}, Ziel Piste {arr} in {dest}",
        "d.phase": "Phase {phase}",
        "d.phase_why": "Phase {phase}: {reason}",
        "d.weather_go": "Wetter: Go", "d.weather_caution": "Wetter: Go mit Vorsicht",
        "d.weather_nogo": "Wetter: No-Go", "d.weather_unknown": "Wetter: keine Daten",
        "d.ap_on": "Autopilot übernimmt", "d.ap_hand": "Autopilot nicht nutzbar, ich fliege von Hand",
        "d.ap_fail": "Autopilot ausgefallen, ich fliege von Hand: {why}",
        "d.rate": "Sim-Rate auf {rate:g}x ({why})",
        "d.go_around": "Durchstarten Nr. {n}: {reason}",
        "d.divert": "Ausweichen auf Piste {to} ({icao})",
        "d.safety": "Sicherheitseingriff: {alert}",
        "d.emergency": "Notfall: {text}", "d.engine_failure": "Triebwerk ausgefallen, Notlandung",
        "d.takeover": "Manuelle Übernahme erkannt, ich pausiere", "d.takeover_end": "Ich übernehme wieder",
        "d.pattern": "Neue Platzrunde nach Durchstarten {n}", "d.reapproach": "Neuer Anflug nach Durchstarten {n}",
        "d.approach_speed": "Anfluggeschwindigkeit +{add:.0f} kt wegen Wind",
        "d.retry": "Neuer Versuch: {what}", "d.taxi_fallback": "Rollkarte unvollständig, ich fahre direkt",
        "d.taxi_stuck": "Rollen hängt, ich plane neu", "d.timeout": "Phasen-Zeitlimit erreicht",
        "d.abort": "Abbruch: {reason}", "d.crash": "Absturz erkannt", "d.engine_running": "Triebwerk läuft",
        "d.no_taxi_in": "Keine Rollkarte, ich bleibe stehen", "d.stage_complete": "Teststufe erreicht",
        "d.atc": "Funk: {goal}", "d.pause": "Simulation pausiert: {reason}", "d.resume": "Simulation läuft weiter",
        "d.touchdown": "Aufsetzen: {sink:.0f} ft/min, {ias:.0f} kt, {cross:.1f} m neben der Mitte",
        "d.preflight": "Preflight: {fuel:.0f} gal, Autopilot {ap}",
        "d.event": "{name}",
        "ja": "ja", "nein": "nein", "clear": "klar",
        "pause.cmd": "von dir pausiert", "pause.safety": "Sicherheit", "pause.none": "unbekannt",
        "reason.wait": "Wetter", "eta.min": "{m:.0f} min", "eta.s": "{s:.0f} s",
    },
    "en": {
        "now.preflight": "I am checking weather, route and fuel before departure",
        "now.preflight_wait": "I am waiting for the weather to improve",
        "now.engine_start": "I am starting the engine (attempt {n})",
        "now.taxi_out": "I am taxiing at {gs:.0f} kt to runway {rw}, {rem:.0f} m to go",
        "now.taxi_hold": "I am holding and waiting for clearance to continue",
        "now.lineup": "I am lining up on runway {rw}",
        "now.takeoff": "I am accelerating on runway {rw}: {ias:.0f} kt, rotate at {vr:.0f} kt",
        "now.climb": "I am holding {ias:.0f} kt and climbing at {vs:.0f} ft/min to {tgt:.0f} ft",
        "now.cruise": "I am holding {alt:.0f} ft and {ias:.0f} kt along the flight plan",
        "now.descent": "I am descending at {vs:.0f} ft/min at {ias:.0f} kt towards {dest}",
        "now.approach": "I am flying to the final approach fix of runway {rw}, flap stage {stage}",
        "now.final": "I am flying final to runway {rw}: {ias:.0f} kt, sink {sink:.0f} ft/min",
        "now.goaround": "I am going around and climbing to {tgt:.0f} ft",
        "now.pattern": "I am flying a new pattern back to the glidepath",
        "now.glide": "Engine out: I am gliding to runway {rw}",
        "now.landing": "I am on short final and about to flare ({agl:.0f} ft AGL)",
        "now.flare": "I am flaring for touchdown ({agl:.0f} ft AGL)",
        "now.rollout": "I am braking on the runway, {ias:.0f} kt",
        "now.taxi_in": "I am taxiing at {gs:.0f} kt to parking",
        "now.taxi_wait": "I am waiting for taxi clearance to parking",
        "now.shutdown": "I am shutting the engine down and parking",
        "now.done": "Flight complete, aircraft parked",
        "now.abort": "Flight aborted: {reason}",
        "now.paused": "Simulation paused: {reason}",
        "now.takeover": "You are flying, I am standing by",
        "now.idle": "Waiting for the start",
        "why.preflight": "Weather, route and fuel first, then we go",
        "why.preflight_wait": "Weather is beyond limits, I will not depart into a no-go",
        "why.engine_start": "No taxiing without a running engine; start sequence from the aircraft profile",
        "why.taxi_out": "Route to the runway from the taxi map, slow and clear of the edges",
        "why.taxi_hold": "Waiting for clearance or a hold-short point",
        "why.lineup": "Exactly on the centreline before applying power",
        "why.takeoff": "Full power to rotation speed, keeping the centreline with the rudder",
        "why.climb": "Climbing at {v:.0f} kt for best rate to the planned cruise altitude",
        "why.cruise": "Planned cruise altitude {alt:.0f} ft; the autopilot follows the route",
        "why.cruise_hand": "Planned cruise altitude {alt:.0f} ft; hand-flying because there is no autopilot",
        "why.descent": "Descending early enough to arrive stable at approach altitude",
        "why.approach": "Configuring and joining the extended centreline",
        "why.final": "Stabilised approach: speed, sink rate and line must be right by 1000 ft",
        "why.goaround": "The approach was not stable ({reason}), so a safe go-around",
        "why.pattern": "Back to final with a clean configuration",
        "why.glide": "Emergency: best glide towards the runway, landing without engine",
        "why.landing": "Flare and touch down gently, keep the centreline",
        "why.rollout": "Track straight and brake until slow enough",
        "why.taxi_in": "Taxi to the parking position",
        "why.shutdown": "Parking brake, engine off, wrap up the flight",
        "why.done": "All done, ready for the next flight",
        "why.abort": "Safety first",
        "why.paused": "I paused the simulation so nothing happens",
        "why.takeover": "You took over the controls, I resume when you let go",
        "n.wx_check": "Check weather, route and fuel", "t.wx_check": "now",
        "n.engine_start": "Start the engine", "t.engine_start": "after preflight",
        "n.engine_running": "Engine running, then I start taxiing", "t.engine_running": "once the engine is stable",
        "n.taxi_clearance": "Get taxi clearance", "t.taxi_clearance": "by radio",
        "n.hold_short": "Taxi to the hold point, {d:.0f} m to go", "t.hold_short": "end of the taxi route",
        "n.lineup": "Line up on runway {rw}", "t.lineup": "after the hold point",
        "n.takeoff_clr": "Get takeoff clearance and apply power", "t.takeoff_clr": "clearance received",
        "n.rotate": "Rotate at {vr:.0f} kt", "t.rotate": "IAS ≥ {vr:.0f} kt",
        "n.initial_climb": "Climb safely, then retract gear and flaps", "t.initial_climb": "500 ft AGL",
        "n.top_of_climb": "Reach cruise altitude {tgt:.0f} ft", "t.top_of_climb": "{d:.0f} ft to go",
        "n.tod": "Descent starts in {d:.0f} NM", "t.tod": "top of descent",
        "n.approach_brief": "Prepare the approach and call ATC", "t.approach_brief": "before the descent",
        "n.final_fix": "Reach the final approach fix in {d:.0f} NM", "t.final_fix": "end of the route",
        "n.configure": "Extend flaps to stage {stage}", "t.configure": "at {d:.0f} NM or below Vfe",
        "n.gear_down": "Lower the gear", "t.gear_down": "by 1500 ft AGL at the latest",
        "n.gate": "Stabilised approach check at 1000 ft AGL", "t.gate": "{d:.0f} ft to go",
        "n.handover": "Hand over to the landing at 500 ft", "t.handover": "{d:.0f} ft to go",
        "n.flare": "Flare at {h:.0f} ft AGL", "t.flare": "{d:.0f} ft to go",
        "n.touchdown": "Touch down", "t.touchdown": "after the flare",
        "n.rollout": "Roll out and brake", "t.rollout": "after touchdown",
        "n.vacate": "Vacate the runway", "t.vacate": "below taxi speed",
        "n.taxi_in": "Taxi to parking", "t.taxi_in": "runway vacated",
        "n.parking": "Reach the parking position, {d:.0f} m to go", "t.parking": "end of the taxi route",
        "n.shutdown": "Shut the engine down", "t.shutdown": "after parking",
        "n.done": "Wrap up the flight and write the report", "t.done": "after shutdown",
        "n.next_flight": "Pick the next flight in the game", "t.next_flight": "when you are ready",
        "n.reapproach": "Fly a new approach", "t.reapproach": "after the go-around",
        "n.altitude_goaround": "Reach safe altitude {tgt:.0f} ft", "t.altitude_goaround": "{d:.0f} ft to go",
        "f.cross": "Centreline", "f.xtk": "Course deviation", "f.alt_err": "Altitude error",
        "f.sink": "Sink rate", "f.ias": "Airspeed", "f.dev": "Glidepath", "f.rem": "Taxi distance left",
        "f.rate": "Sim rate", "f.agl": "Height above ground", "f.fuel": "Fuel", "f.gs": "Ground speed",
        "f.right": "right", "f.left": "left", "f.high": "above", "f.low": "below",
        "c.weather": "Weather", "c.route": "Route", "c.fuel": "Fuel", "c.engine": "Engine",
        "c.autopilot": "Autopilot", "c.simrate": "Sim rate", "c.safety": "Safety",
        "c.ap_ok": "Autopilot ready", "c.ap_hand": "no autopilot, hand-flying",
        "c.ap_fail": "Autopilot failed: {why}", "c.ap_pending": "checked during preflight",
        "c.engine_run": "running, {rpm:.0f} rpm", "c.engine_off": "off", "c.engine_fail": "failed",
        "c.fuel_val": "{g:.0f} gal", "c.fuel_val_end": "{g:.0f} gal, about {m:.0f} min endurance",
        "c.route_val": "{o} to {d}, off course {x:.0f} m", "c.safety_ok": "no warnings",
        "c.pending": "not checked yet", "c.simrate_val": "{a:g}x (target {t:g}x)",
        "c.stab_speed": "Airspeed", "c.stab_sink": "Sink rate", "c.stab_line": "Centreline",
        "c.stab_glide": "Glidepath", "c.stab_gear": "Gear", "c.stab_flaps": "Flaps",
        "c.down": "down", "c.not_down": "not down", "c.set": "set", "c.not_set": "not set",
        "m.autopilot": "Autopilot", "m.hand": "Hand flying", "m.manual": "Manual takeover",
        "d.runways": "Departure runway {dep}, destination runway {arr} at {dest}",
        "d.phase": "Phase {phase}", "d.phase_why": "Phase {phase}: {reason}",
        "d.weather_go": "Weather: go", "d.weather_caution": "Weather: go with caution",
        "d.weather_nogo": "Weather: no-go", "d.weather_unknown": "Weather: no data",
        "d.ap_on": "Autopilot engaged", "d.ap_hand": "Autopilot unusable, hand-flying",
        "d.ap_fail": "Autopilot failed, hand-flying: {why}",
        "d.rate": "Sim rate set to {rate:g}x ({why})",
        "d.go_around": "Go-around #{n}: {reason}",
        "d.divert": "Diverting to runway {to} ({icao})",
        "d.safety": "Safety intervention: {alert}",
        "d.emergency": "Emergency: {text}", "d.engine_failure": "Engine failure, emergency landing",
        "d.takeover": "Manual takeover detected, I am pausing", "d.takeover_end": "I am taking over again",
        "d.pattern": "New pattern after go-around {n}", "d.reapproach": "New approach after go-around {n}",
        "d.approach_speed": "Approach speed +{add:.0f} kt for wind",
        "d.retry": "Retrying: {what}", "d.taxi_fallback": "Taxi map incomplete, driving direct",
        "d.taxi_stuck": "Taxi is stuck, replanning", "d.timeout": "Phase time limit reached",
        "d.abort": "Abort: {reason}", "d.crash": "Crash detected", "d.engine_running": "Engine running",
        "d.no_taxi_in": "No taxi map, staying put", "d.stage_complete": "Test stage reached",
        "d.atc": "Radio: {goal}", "d.pause": "Simulation paused: {reason}", "d.resume": "Simulation running again",
        "d.touchdown": "Touchdown: {sink:.0f} ft/min, {ias:.0f} kt, {cross:.1f} m off centre",
        "d.preflight": "Preflight: {fuel:.0f} gal, autopilot {ap}",
        "d.event": "{name}",
        "ja": "yes", "nein": "no", "clear": "clear",
        "pause.cmd": "paused by you", "pause.safety": "safety", "pause.none": "unknown",
        "reason.wait": "weather", "eta.min": "{m:.0f} min", "eta.s": "{s:.0f} s",
    },
}

DECISION_KINDS = ("go", "info", "warn", "phase", "rate", "mode", "safety", "atc", "emergency")


def _num(v: Any, d: float = 0.0) -> float:
    try:
        f = float(v)
    except (TypeError, ValueError):
        return d
    return d if (math.isnan(f) or math.isinf(f)) else f


class Mind:
    def __init__(self, lang: str = "de", min_interval_s: float = 0.2,
                 clock: Callable[[], float] = time.monotonic, decision_cap: int = DECISION_CAP):
        self.lang = lang if lang in S else "de"
        self.min_interval_s = float(min_interval_s)
        self._clock = clock
        self._decisions: deque = deque(maxlen=decision_cap)
        self._seq = 0
        self._atc: deque = deque(maxlen=ATC_CAP)
        self._plan = None
        self._ac = None
        self._last_calc = -1e9
        self._last_phase = ""
        self._last_sub = ""
        self._mode = ""
        self._last_mode_t = -1e9
        self._last_dec: dict = {}
        self._snap: dict = self._empty()
        self._st = None
        self._td_logged = False

    # ------------------------------------------------------------------ strings
    def t(self, key: str, **kw: Any) -> str:
        tpl = S[self.lang].get(key) or S["de"].get(key) or key
        try:
            return tpl.format(**kw)
        except (KeyError, ValueError, IndexError):
            return tpl

    def _eta(self, s: Optional[float]) -> Optional[str]:
        if s is None:
            return None
        return self.t("eta.s", s=s) if s < 90 else self.t("eta.min", m=s / 60.0)

    # ------------------------------------------------------------------ setup / decisions
    def attach(self, plan: Any, aircraft: Any) -> None:
        self._plan, self._ac = plan, aircraft
        try:
            self.decide("info", self.t("d.runways", dep=plan.dep_runway.ident, arr=plan.arr_runway.ident,
                                       dest=plan.destination or plan.arr_runway.icao), key="runways")
        except Exception:  # noqa: BLE001
            pass

    def decide(self, kind: str, text: str, why: str = "", t: Optional[float] = None, key: str = "",
               phase: str = "") -> Optional[dict]:
        """Append a decision. Identical (kind, text) within 5 s of sim time are dropped."""
        kind = kind if kind in DECISION_KINDS else "info"
        now_t = t if t is not None else (getattr(self._st, "t", 0.0) or 0.0)
        sig = (kind, key or text)
        last = self._last_dec.get(sig)
        if last is not None and 0.0 <= now_t - last < 5.0:
            return None
        self._last_dec[sig] = now_t
        if len(self._last_dec) > 400:
            self._last_dec.clear()
        self._seq += 1
        d = {"seq": self._seq, "t": round(now_t, 1), "kind": kind, "text": str(text)[:200],
             "why": str(why)[:200], "phase": phase or self._last_phase}
        self._decisions.append(d)
        return d

    def decisions(self) -> list:
        return list(self._decisions)

    def on_phase(self, phase: Any, reason: str = "") -> None:
        ph = getattr(phase, "value", str(phase))
        self._last_phase = ph
        txt = self.t("d.phase_why", phase=ph, reason=reason) if reason else self.t("d.phase", phase=ph)
        self.decide("phase", txt, key="phase:" + ph, phase=ph)
        self._last_calc = -1e9          # recompute now

    def on_atc(self, goal: str, text: Optional[str], t: Optional[float] = None) -> None:
        tt = round(t if t is not None else getattr(self._st, "t", 0.0), 1)
        self._atc.append({"t": tt, "dir": "pilot", "goal": goal, "text": goal})
        if text:
            self._atc.append({"t": tt, "dir": "atc", "goal": goal, "text": str(text)[:200]})
        self.decide("atc", self.t("d.atc", goal=goal) + (f": {text}" if text else ""), key="atc:" + goal)

    def on_event(self, name: str, **kw: Any) -> None:
        """Map a pilot event to a human-readable decision. Unknown events are ignored."""
        t = self.t
        g = lambda k, d=None: kw.get(k, d)  # noqa: E731
        try:
            if name == "weather":
                go = str(g("go"))
                key = {"True": "d.weather_go", "caution": "d.weather_caution", "False": "d.weather_nogo"}.get(
                    go, "d.weather_unknown")
                self.decide("go" if go in ("True", "caution") else "warn", t(key), why=str(g("reasons", "")),
                            key="weather")
            elif name == "preflight":
                self.decide("info", t("d.preflight", fuel=_num(g("fuel")), ap=t("ja" if g("ap") else "nein")),
                            key="preflight")
                if g("ap"):
                    self.decide("mode", t("d.ap_on"), key="ap_on")
                else:
                    self.decide("mode", t("d.ap_hand"), key="ap_hand")
            elif name == "rate":
                self.decide("rate", t("d.rate", rate=_num(g("rate"), 1.0), why=g("why", "")), key="rate")
            elif name == "go_around":
                self.decide("warn", t("d.go_around", n=g("n", 1), reason=g("reason", "?")), key="ga")
            elif name == "divert":
                self.decide("warn", t("d.divert", to=g("to", "?"), icao=g("icao", "")), key="divert")
            elif name == "safety":
                self.decide("safety", t("d.safety", alert=g("alert", "")), key="safety:" + str(g("alert")))
            elif name == "emergency":
                self.decide("emergency", t("d.emergency", text=g("text", "")), key="emg:" + str(g("key")))
            elif name == "engine_failure":
                self.decide("emergency", t("d.engine_failure"), key="engfail")
            elif name == "takeover":
                self.decide("mode", t("d.takeover"), key="takeover")
            elif name == "takeover_end":
                self.decide("mode", t("d.takeover_end"), key="takeover_end")
            elif name in ("pattern", "reapproach"):
                self.decide("info", t("d." + name, n=g("n", 0)), key=name)
            elif name == "approach_speed":
                self.decide("info", t("d.approach_speed", add=_num(g("add_kt"))), key="vapp")
            elif name in ("retry", "taxi_fallback", "taxi_stuck", "timeout", "no_taxi_in", "stage_complete",
                          "engine_running", "crash"):
                self.decide("warn" if name in ("retry", "taxi_stuck", "timeout", "crash") else "info",
                            t("d." + name, what=g("what", "")), key=name)
            elif name == "abort":
                self.decide("emergency", t("d.abort", reason=g("reason", "")), key="abort")
        except Exception:  # noqa: BLE001 - the mind must never break the flight
            pass

    # ------------------------------------------------------------------ main update
    def update(self, st: Any, phase: Any, ctl: Optional[dict] = None, ctx: Optional[dict] = None) -> None:
        """Called every tick. Cheap: only recomputes after ``min_interval_s`` wall seconds, on a phase or
        sub-phase change, or when a decision was just taken."""
        self._st = st
        ph = getattr(phase, "value", str(phase or ""))
        now = self._clock()
        sub0 = getattr(ctx, "get", lambda k, d=None: None)("sub") if isinstance(ctx, dict) else None
        if ph == self._last_phase and now - self._last_calc < self.min_interval_s and not self._dirty(ctx, sub0):
            return
        if callable(ctx):
            ctx = ctx()
        ctx = ctx or {}
        sub = str(ctx.get("sub") or "")
        if ph != self._last_phase:
            self._last_phase = ph
            if not any(d["phase"] == ph and d["kind"] == "phase" for d in list(self._decisions)[-6:]):
                self.decide("phase", self.t("d.phase", phase=ph), key="phase:" + ph, phase=ph)
        self._last_sub = sub
        self._last_calc = now
        try:
            self._snap = self._compute(st, ph, ctl or {}, ctx)
        except Exception:  # noqa: BLE001
            pass

    def _dirty(self, ctx: Any, sub0: Any) -> bool:
        """A callable ctx cannot be inspected for a sub-phase change without building it; the pilot
        calls ``on_phase`` on every phase change, sub-phase changes are picked up on the next interval."""
        return isinstance(ctx, dict) and str(sub0 or "") != self._last_sub

    def snapshot(self) -> dict:
        s = dict(self._snap)
        s["decisions"] = list(self._decisions)
        s["decision_seq"] = self._seq
        s["atc"] = list(self._atc) + s.get("atc_agent", [])
        s.pop("atc_agent", None)
        return s

    def _empty(self) -> dict:
        return {"lang": self.lang, "ts": 0.0, "phase": "", "sub": "", "now": self.t("now.idle"), "why": "",
                "next": [], "focus": [], "checks": [], "stabilised": None, "mode": "hand",
                "mode_text": self.t("m.hand"), "confidence": 1.0, "alerts": [], "engine": {}, "wind": {},
                "sim_rate": {}}

    # ------------------------------------------------------------------ compute
    def _compute(self, st: Any, ph: str, ctl: dict, ctx: dict) -> dict:
        ac = ctx.get("ac") or self._ac
        plan = ctx.get("plan") or self._plan
        arr = ctx.get("arr_rw") or getattr(plan, "arr_runway", None)
        dep = ctx.get("dep_rw") or getattr(plan, "dep_runway", None)
        sub = str(ctx.get("sub") or "")
        mode = self._mode_of(st, ph, ctl, ctx)
        self._track_mode(mode, ctl, ctx)
        paused = bool(ctx.get("paused_reason")) or bool(getattr(st, "paused", False))
        now_s, why_s = self._now_why(st, ph, sub, ctl, ctx, ac, arr, dep, mode, paused)
        d_dest_nm = None
        if arr is not None:
            d_dest_nm = geo.distance_m(st.lat, st.lon, arr.threshold_lat, arr.threshold_lon) / NM
        steps = self._next(st, ph, sub, ctl, ctx, ac, arr, dep, d_dest_nm)
        checks, stab = self._checks(st, ph, ctl, ctx, ac, arr, mode)
        alerts = [{"key": a.get("key", ""), "level": a.get("level", "warn"), "text": a.get("text", "")}
                  for a in (ctx.get("alarms") or [])][:8]
        engine = self._engine(st, ac)
        wind = self._wind(st, ctx, arr if ph in ("cruise", "descent", "approach", "landing", "rollout") else dep
                          or arr)
        rate = ctx.get("rate") or {}
        return {
            "lang": self.lang, "ts": round(self._clock(), 2), "phase": ph, "sub": sub, "now": now_s,
            "why": why_s, "next": steps, "focus": self._focus(st, ph, sub, ctl, ctx, ac, rate),
            "checks": checks, "stabilised": stab, "mode": mode, "mode_text": self.t("m." + mode),
            "confidence": self._confidence(st, ph, ctl, ctx, checks, mode), "alerts": alerts,
            "engine": engine, "wind": wind,
            "sim_rate": {"actual": _num(getattr(st, "sim_rate", 1.0), 1.0), "target": rate.get("target"),
                         "mode": rate.get("mode"), "cap": rate.get("cap"), "cap_reason": rate.get("cap_reason")},
            "atc_agent": self._agent_lines(ctx),
        }

    def _agent_lines(self, ctx: dict) -> list:
        hist = ctx.get("atc_history") or []
        return [{"t": None, "dir": "agent", "goal": "", "text": str(h)[:160]} for h in list(hist)[-4:]]

    # ---- mode
    def _mode_of(self, st: Any, ph: str, ctl: dict, ctx: dict) -> str:
        if ctx.get("takeover") or ctx.get("yielded"):
            return "manual"
        if ctl.get("mode") == "ap" and getattr(st, "ap_master", False):
            return "autopilot"
        return "hand"

    def _track_mode(self, mode: str, ctl: dict, ctx: dict) -> None:
        if mode == self._mode or not self._mode:
            self._mode = mode
            return
        prev, self._mode = self._mode, mode
        if mode == "autopilot":
            self.decide("mode", self.t("d.ap_on"), key="ap_on")
        elif mode == "manual":
            self.decide("mode", self.t("d.takeover"), key="takeover")
        elif prev == "autopilot" and ctl.get("ap_fail"):
            self.decide("mode", self.t("d.ap_fail", why=ctl.get("ap_fail")), key="ap_fail")
        elif prev == "manual":
            self.decide("mode", self.t("d.takeover_end"), key="takeover_end")

    # ---- now / why
    def _now_why(self, st, ph, sub, ctl, ctx, ac, arr, dep, mode, paused):
        t = self.t
        rw_dep = getattr(dep, "ident", "?")
        rw_arr = getattr(arr, "ident", "?")
        ias, vs, alt = _num(st.ias_kt), _num(st.vs_fpm), _num(st.alt_msl_ft)
        if paused:
            reason = ctx.get("paused_reason") or ("pause.none" if not getattr(st, "paused", False) else "")
            reason = t(reason) if str(reason).startswith("pause.") else (reason or t("pause.cmd"))
            return t("now.paused", reason=reason), t("why.paused")
        if mode == "manual":
            return t("now.takeover"), t("why.takeover")
        cruise = _num(getattr(plan_of(self, ctx), "cruise_alt_ft", 0.0))
        if ph == "preflight":
            if ctx.get("wx_waiting"):
                return t("now.preflight_wait"), t("why.preflight_wait")
            return t("now.preflight"), t("why.preflight")
        if ph == "engine_start":
            return t("now.engine_start", n=max(1, int(ctx.get("start_attempt") or 1))), t("why.engine_start")
        if ph == "taxi_out":
            if ctl.get("held"):
                return t("now.taxi_hold"), t("why.taxi_hold")
            return (t("now.taxi_out", gs=_num(st.gs_kt), rw=rw_dep, rem=_num(ctl.get("remaining_m"))),
                    t("why.taxi_out"))
        if ph == "takeoff":
            if ctl.get("phase") in ("lineup", None, "") and _num(st.ias_kt) < 5.0:
                return t("now.lineup", rw=rw_dep), t("why.lineup")
            return t("now.takeoff", rw=rw_dep, ias=ias, vr=_num(getattr(ac, "vr", 55.0))), t("why.takeoff")
        if ph == "climb":
            tgt = _num(ctl.get("alt_tgt"), cruise) or cruise
            return (t("now.climb", ias=ias, vs=vs, tgt=cruise or tgt),
                    t("why.climb", v=_num(getattr(ac, "v_climb", ias))))
        if ph == "cruise":
            key = "why.cruise" if mode == "autopilot" else "why.cruise_hand"
            return t("now.cruise", alt=alt, ias=ias), t(key, alt=cruise)
        if ph == "descent":
            dest = getattr(plan_of(self, ctx), "destination", "") or rw_arr
            return t("now.descent", vs=abs(vs), ias=ias, dest=dest), t("why.descent")
        if ph in ("approach", "landing"):
            if sub == "goaround":
                reason = ctx.get("last_ga_reason") or "?"
                return (t("now.goaround", tgt=_num(getattr(arr, "elevation_ft", 0.0)) + 2000.0),
                        t("why.goaround", reason=reason))
            if sub == "pattern":
                return t("now.pattern"), t("why.pattern")
            if sub == "glide":
                return t("now.glide", rw=rw_arr), t("why.glide")
            if ph == "landing":
                lp = ctl.get("phase")
                if lp == "flare" or _num(st.alt_agl_ft) <= _num(getattr(ac, "flare_height_ft", 20.0)) + 5:
                    return t("now.flare", agl=_num(st.alt_agl_ft)), t("why.landing")
                return t("now.landing", agl=_num(st.alt_agl_ft)), t("why.landing")
            if ctl.get("phase") == "final":
                return t("now.final", rw=rw_arr, ias=ias, sink=max(0.0, -vs)), t("why.final")
            return t("now.approach", rw=rw_arr, stage=int(_num(ctl.get("stage")))), t("why.approach")
        if ph == "rollout":
            return t("now.rollout", ias=ias), t("why.rollout")
        if ph == "taxi_in":
            if ctl.get("held") or sub == "wait":
                return t("now.taxi_wait"), t("why.taxi_in")
            return t("now.taxi_in", gs=_num(st.gs_kt)), t("why.taxi_in")
        if ph == "shutdown":
            return t("now.shutdown"), t("why.shutdown")
        if ph == "done":
            return t("now.done"), t("why.done")
        if ph == "abort":
            return t("now.abort", reason=ctx.get("reason") or ""), t("why.abort")
        return t("now.idle"), ""

    # ---- next steps
    def _step(self, sid: str, dist_nm: Optional[float] = None, eta_s: Optional[float] = None, **kw: Any) -> dict:
        d = {"id": sid, "text": self.t("n." + sid, **kw), "trigger": self.t("t." + sid, **kw),
             "dist_nm": None if dist_nm is None else round(max(dist_nm, 0.0), 1),
             "eta_s": None if eta_s is None else int(max(eta_s, 0.0))}
        if d["eta_s"] is not None:
            d["eta"] = self._eta(d["eta_s"])
        return d

    def _next(self, st, ph, sub, ctl, ctx, ac, arr, dep, d_dest_nm) -> list:
        s = self._step
        gs = max(_num(st.gs_kt), 20.0)
        agl = _num(st.alt_agl_ft)
        vs = _num(st.vs_fpm)

        def eta_nm(nm):
            return None if nm is None else nm / gs * 3600.0

        def eta_ft(ft, rate):
            return abs(ft) / abs(rate) * 60.0 if abs(rate) > 30.0 else None

        out: list = []
        rw_dep, rw_arr = getattr(dep, "ident", "?"), getattr(arr, "ident", "?")
        cruise = _num(getattr(plan_of(self, ctx), "cruise_alt_ft", 0.0))
        gear_up = bool(getattr(ac, "retractable_gear", False)) and not getattr(st, "gear_down", True)
        if ph == "preflight":
            out = [s("wx_check"), s("engine_start"), s("taxi_clearance")]
        elif ph == "engine_start":
            out = [s("engine_running"), s("taxi_clearance"), s("lineup", rw=rw_dep)]
        elif ph == "taxi_out":
            rem = _num(ctl.get("remaining_m"))
            out = [s("hold_short", d=rem), s("lineup", rw=rw_dep), s("takeoff_clr")]
        elif ph == "takeoff":
            vr = _num(getattr(ac, "vr", 55.0))
            out = [s("rotate", vr=vr), s("initial_climb", eta_s=eta_ft(500 - agl, max(abs(vs), 500.0))),
                   s("top_of_climb", tgt=cruise, d=max(0.0, cruise - _num(st.alt_msl_ft)))]
        elif ph == "climb":
            dalt = max(0.0, cruise - _num(st.alt_msl_ft))
            tod = self._dist_to_tod(ctl)
            out = [s("top_of_climb", eta_s=eta_ft(dalt, vs), tgt=cruise, d=dalt)]
            out.append(s("tod", dist_nm=tod, eta_s=eta_nm(tod), d=tod or 0.0) if tod is not None
                       else s("approach_brief"))
            out.append(s("approach_brief"))
        elif ph == "cruise":
            tod = self._dist_to_tod(ctl)
            if tod is not None:
                out.append(s("tod", dist_nm=tod, eta_s=eta_nm(tod), d=tod))
            out += [s("approach_brief"), s("final_fix", dist_nm=ctl.get("dist_to_go_nm"),
                                           eta_s=eta_nm(ctl.get("dist_to_go_nm")), d=_num(ctl.get("dist_to_go_nm")))]
        elif ph == "descent":
            dg = ctl.get("dist_to_go_nm")
            out = [s("final_fix", dist_nm=dg, eta_s=eta_nm(dg), d=_num(dg)),
                   s("configure", stage=1, d=11.0, dist_nm=None)]
            if gear_up:
                out.append(s("gear_down"))
            out.append(s("gate", d=max(0.0, agl - 1000.0), eta_s=eta_ft(agl - 1000.0, max(abs(vs), 300.0))))
        elif ph == "approach":
            if sub == "goaround":
                tgt = _num(getattr(arr, "elevation_ft", 0.0)) + 2000.0
                out = [s("altitude_goaround", tgt=tgt, d=max(0.0, tgt - _num(st.alt_msl_ft)),
                         eta_s=eta_ft(tgt - _num(st.alt_msl_ft), vs)), s("reapproach"), s("touchdown")]
            elif sub in ("pattern", "glide"):
                out = [s("gate", d=max(0.0, agl - 1000.0), eta_s=eta_ft(agl - 1000.0, max(abs(vs), 300.0))),
                       s("flare", h=_num(getattr(ac, "flare_height_ft", 20.0)), d=max(0.0, agl - 20.0)),
                       s("touchdown")]
            else:
                stage = int(_num(ctl.get("stage")))
                if stage < 4:
                    out.append(s("configure", stage=stage + 1, d=(11.0, 8.5, 6.5, 5.0)[min(stage, 3)]))
                if gear_up:
                    out.append(s("gear_down"))
                if agl > 1000.0:
                    out.append(s("gate", d=agl - 1000.0, eta_s=eta_ft(agl - 1000.0, max(abs(vs), 300.0))))
                out.append(s("handover", d=max(0.0, agl - 500.0), eta_s=eta_ft(agl - 500.0, max(abs(vs), 300.0))))
                out.append(s("flare", h=_num(getattr(ac, "flare_height_ft", 20.0)), d=max(0.0, agl - 20.0),
                             eta_s=eta_ft(agl - 20.0, max(abs(vs), 300.0))))
        elif ph == "landing":
            h = _num(getattr(ac, "flare_height_ft", 20.0))
            out = [s("flare", h=h, d=max(0.0, agl - h), eta_s=eta_ft(agl - h, max(abs(vs), 200.0))),
                   s("touchdown"), s("rollout")]
        elif ph == "rollout":
            out = [s("rollout"), s("vacate"), s("taxi_in")]
        elif ph == "taxi_in":
            rem = _num(ctl.get("remaining_m"))
            out = [s("parking", d=rem), s("shutdown"), s("done")]
        elif ph == "shutdown":
            out = [s("shutdown"), s("done"), s("next_flight")]
        elif ph == "done":
            out = [s("next_flight")]
        return out[:5]

    @staticmethod
    def _dist_to_tod(ctl: dict) -> Optional[float]:
        dg, tod = ctl.get("dist_to_go_nm"), ctl.get("tod_nm")
        if dg is None or tod is None:
            return None
        return max(0.0, _num(dg) - _num(tod))

    # ---- focus
    def _focus(self, st, ph, sub, ctl, ctx, ac, rate) -> list:
        t = self.t
        out: list = []

        def add(fid, label, value, state="ok"):
            out.append({"id": fid, "label": t("f." + label), "value": value, "state": state})

        def side(v, pos="f.right", neg="f.left"):
            return t(pos if v >= 0 else neg)

        cross = ctl.get("cross_m")
        if ph in ("approach", "landing", "rollout", "takeoff") and cross is not None:
            c = _num(cross)
            add("cross", "cross", f"{abs(c):.1f} m {side(c)}", "ok" if abs(c) < 10 else "warn" if abs(c) < 30 else "fail")
        if ph in ("approach", "landing") and ctl.get("dev_ft") is not None:
            dv = _num(ctl.get("dev_ft"))
            add("dev", "dev", f"{abs(dv):.0f} ft {side(dv, 'f.high', 'f.low')}",
                "ok" if abs(dv) < 75 else "warn" if abs(dv) < 150 else "fail")
        if ph in ("approach", "landing", "descent"):
            sink = max(0.0, -_num(st.vs_fpm))
            add("sink", "sink", f"{sink:.0f} ft/min", "ok" if sink < 700 else "warn" if sink < 1000 else "fail")
        if ph in ("climb", "cruise", "descent"):
            if ctl.get("alt_err_ft") is not None:
                e = _num(ctl.get("alt_err_ft"))
                add("alt_err", "alt_err", f"{abs(e):.0f} ft", "ok" if abs(e) < 150 else "warn")
            if ctl.get("xtk_m") is not None:
                x = _num(ctl.get("xtk_m"))
                add("xtk", "xtk", f"{abs(x):.0f} m {side(x)}", "ok" if abs(x) < 500 else "warn")
        if ph in ("taxi_out", "taxi_in"):
            add("gs", "gs", f"{_num(st.gs_kt):.0f} kt")
            if ctl.get("remaining_m") is not None:
                add("rem", "rem", f"{_num(ctl.get('remaining_m')):.0f} m")
            if ctl.get("xtk_m") is not None:
                add("xtk", "xtk", f"{abs(_num(ctl.get('xtk_m'))):.1f} m")
        if ph in ("takeoff", "climb", "cruise", "descent", "approach", "landing", "rollout"):
            tgt = ctl.get("speed_tgt")
            add("ias", "ias", f"{_num(st.ias_kt):.0f} kt" + (f" (Ziel {_num(tgt):.0f})" if tgt and self.lang == "de"
                                                              else f" (target {_num(tgt):.0f})" if tgt else ""))
        if not getattr(st, "on_ground", True):
            add("agl", "agl", f"{_num(st.alt_agl_ft):.0f} ft")
        a = _num(getattr(st, "sim_rate", 1.0), 1.0)
        add("rate", "rate", f"{a:g}x", "ok" if a <= 1.0 else "warn" if a <= 4 else "fail" if ph in
            ("approach", "landing") else "ok")
        return out[:7]

    # ---- checks
    def _checks(self, st, ph, ctl, ctx, ac, arr, mode):
        t = self.t
        pre = {c.get("id"): c for c in (ctx.get("preflight") or [])}
        checks: list = []

        def add(cid, state, detail, **kw):
            d = {"id": cid, "name": t("c." + cid.split(":")[0]) if not cid.startswith("stab_") else t("c." + cid),
                 "state": state, "detail": detail}
            d.update(kw)
            checks.append(d)

        p = pre.get("weather")
        if p:
            add("weather", {"skipped": "ok"}.get(p["state"], p["state"]) if p["state"] in ("ok", "warn", "fail",
                "skipped") else "ok", p.get("detail", ""))
        else:
            add("weather", "pending", t("c.pending"))
        plan = plan_of(self, ctx)
        if plan is not None:
            x = _num(ctl.get("xtk_m"))
            rc = pre.get("route")
            add("route", "ok" if abs(x) < 800 else "warn",
                t("c.route_val", o=plan.origin, d=plan.destination, x=abs(x)) if ph not in ("preflight",)
                or not rc else rc.get("detail", ""))
        fuel = _num(getattr(st, "fuel_gal", 0.0))
        eng = self._engine(st, ac)
        end = eng.get("endurance_min")
        add("fuel", "fail" if fuel <= 0.01 and not st.engine_running else "warn" if (end is not None and end < 30)
            else "ok", t("c.fuel_val_end", g=fuel, m=end) if end is not None else t("c.fuel_val", g=fuel))
        if ctx.get("engine_out"):
            add("engine", "fail", t("c.engine_fail"))
        elif st.engine_running:
            add("engine", "ok", t("c.engine_run", rpm=_num(st.rpm)))
        else:
            add("engine", "ok" if ph in ("preflight", "engine_start", "shutdown", "done") else "warn",
                t("c.engine_off"))
        if ctl.get("ap_fail"):
            add("autopilot", "fail", t("c.ap_fail", why=ctl.get("ap_fail")))
        elif ctx.get("ap_ok") is False:
            add("autopilot", "warn", t("c.ap_hand"))
        elif ctx.get("ap_ok") is None:
            add("autopilot", "pending", t("c.ap_pending"))
        else:
            add("autopilot", "ok", t("c.ap_ok") + (f" ({t('m.' + mode)})" if mode else ""))
        rate = ctx.get("rate") or {}
        a = _num(getattr(st, "sim_rate", 1.0), 1.0)
        add("simrate", "warn" if rate.get("forced") else "ok",
            t("c.simrate_val", a=a, t=_num(rate.get("target"), a)) + (f", {rate.get('cap_reason')}"
                                                                      if rate.get("forced") else ""))
        salerts = ctx.get("safety_alerts") or []
        add("safety", "warn" if salerts else "ok", "; ".join(str(x) for x in salerts[-2:]) or t("c.safety_ok"))
        stab = None
        if ph in ("approach", "landing") and ctl.get("phase") in ("final", "flare") and ac is not None \
                and ctl.get("along_m") is not None:
            stab = self._stabilised(st, ctl, ac)
            checks.extend(stab["items"])
            stab = stab["ok"]
        return checks, stab

    def _stabilised(self, st, ctl, ac) -> dict:
        t = self.t
        d_thr = max(-_num(ctl.get("along_m")), 0.0)
        tol = 20.0 + 0.0087 * d_thr
        v_app = _num(getattr(ac, "v_app", 70.0))
        ias, cross, dev = _num(st.ias_kt), abs(_num(ctl.get("cross_m"))), abs(_num(ctl.get("dev_ft")))
        sink = max(0.0, -_num(st.vs_fpm))

        def lvl(val, lim, soft=0.8):
            return "fail" if val > lim else "warn" if val > lim * soft else "ok"

        items = []

        def it(sid, state, value, limit):
            items.append({"id": "stab_" + sid, "name": t("c.stab_" + sid), "state": state,
                          "detail": f"{value} ({limit})", "value": value, "limit": limit})

        dv = ias - v_app
        sp_state = "fail" if (dv > 10 or dv < -5) else "warn" if (dv > 6 or dv < -3) else "ok"
        it("speed", sp_state, f"{ias:.0f} kt", f"{v_app - 5:.0f}..{v_app + 10:.0f} kt")
        it("sink", lvl(sink, 1000.0), f"{sink:.0f} ft/min", "<= 1000 ft/min")
        it("line", lvl(cross, tol), f"{cross:.0f} m", f"<= {tol:.0f} m")
        it("glide", lvl(dev, 150.0), f"{dev:.0f} ft", "<= 150 ft")
        if getattr(ac, "retractable_gear", False):
            it("gear", "ok" if st.gear_down else "fail", t("c.down" if st.gear_down else "c.not_down"), t("c.down"))
        fl_ok = _num(st.flaps) >= _num(getattr(ac, "flaps_landing", 1.0)) - 0.12
        late = _num(st.alt_agl_ft) < 1100.0
        it("flaps", "ok" if fl_ok else ("fail" if late else "warn"), t("c.set" if fl_ok else "c.not_set"), t("c.set"))
        ok = all(i["state"] != "fail" for i in items)
        return {"items": items, "ok": ok}

    # ---- engine / wind / confidence
    @staticmethod
    def _engine(st, ac) -> dict:
        raw = getattr(st, "raw", None) or {}
        ff = None
        for k in ("fuel_flow_gph", "fuel_flow", "FUEL FLOW GPH", "GENERAL ENG FUEL FLOW GPH:1"):
            v = raw.get(k)
            if isinstance(v, (int, float)) and v > 0:
                ff = float(v)
                break
        if ff is None and ac is not None:
            burn = (getattr(ac, "extra", None) or {}).get("fuel_burn_gph")
            if burn and getattr(st, "engine_running", False):
                ff = None            # nominal only, not a measurement
        fuel = _num(getattr(st, "fuel_gal", 0.0))
        end = None
        if ff:
            end = fuel / ff * 60.0
        return {"running": bool(getattr(st, "engine_running", False)), "rpm": round(_num(st.rpm), 0),
                "throttle": round(_num(st.throttle), 2), "fuel_gal": round(fuel, 1),
                "fuel_flow_gph": None if ff is None else round(ff, 1),
                "endurance_min": None if end is None else round(end, 0)}

    @staticmethod
    def _wind(st, ctx, rw) -> dict:
        w = ctx.get("weather")
        d = kt = gust = None
        src = None
        if w is not None and getattr(w, "valid", False):
            d, kt, gust, src = _num(w.wind_dir), _num(w.wind_kt), _num(getattr(w, "gust_kt", 0.0)), "weather"
        else:
            vec = (getattr(st, "raw", None) or {}).get("wind")
            if isinstance(vec, (list, tuple)) and len(vec) >= 2:
                x, y = _num(vec[0]), _num(vec[1])
                kt = math.hypot(x, y) * 1.94384
                d = (math.degrees(math.atan2(-x, -y)) + 360.0) % 360.0
                src = "sim"
        if kt is None:
            return {}
        out = {"dir": round(d, 0), "kt": round(kt, 1), "gust_kt": None if gust is None else round(gust, 1),
               "head_kt": None, "cross_kt": None, "source": src}
        if rw is not None:
            rel = math.radians(d - _num(getattr(rw, "heading_true", 0.0)))
            out["head_kt"] = round(kt * math.cos(rel), 1)
            out["cross_kt"] = round(kt * math.sin(rel), 1)
        return out

    def _confidence(self, st, ph, ctl, ctx, checks, mode) -> float:
        c = 1.0
        for ch in checks:
            if ch["state"] == "fail":
                c -= 0.25
            elif ch["state"] == "warn":
                c -= 0.08
        c -= 0.1 * min(int(ctx.get("go_arounds") or 0), 3)
        if mode == "hand" and ph in ("cruise", "climb", "descent"):
            c -= 0.05
        if ctx.get("engine_out"):
            c -= 0.2
        return round(max(0.05, min(1.0, c)), 2)


def plan_of(mind: "Mind", ctx: dict):
    return ctx.get("plan") or mind._plan
