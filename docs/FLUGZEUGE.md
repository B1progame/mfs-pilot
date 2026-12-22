# MFS Pilot: Anleitung für jedes Flugzeug

**Wichtig:** Live im Spiel ausprobiert wurde bisher nur die **Cessna 172 G1000**. Alles andere ist ungetestet: Es stammt aus dem Programmcode oder aus Test-Simulationen. Auch die Werte der Cessna-Profile sind noch als „ungeprüft“ markiert. Flieg am Anfang immer mit der Hand nah an **F12**.

## 1. So startest du (jedes Flugzeug)

1. MSFS 2024 im Fenster oder randlos starten.
2. Flug **mit Flugplan** laden (am Anfang kurz, 20 bis 40 NM, gutes Wetter).
3. App starten: `Start-Desktop.cmd`. Ersatz ohne Desktop-App: `Start-MFS-Pilot.cmd`, die Seite ist dann auf `http://127.0.0.1:8791`.
4. Warten auf „Verbunden“. Flugzeug, Route, Pisten, Wetter und Kraftstoff prüfen.
5. Am Boden: **START** drücken.
6. In der Luft: Der Knopf heißt **KI übernehmen**. Die KI steigt in den Reiseflug ein, nimmt nur die Wegpunkte, die noch vor dir liegen, und beginnt nicht mit einem Sinkflug.
7. **Stopp:** **F12** oder **Strg+Alt+K** oder der rote Knopf. Danach fliegst du selbst.

Während die KI fliegt: nicht selbst an Steuerung, Gashebel oder Autopilot drehen und nicht in andere Fenster klicken.

## 2. Was der Pilot in jeder Phase macht

| Phase | Pilot | Du prüfst im Spiel |
|---|---|---|
| Vorbereitung | Wetter, Route, Kraftstoff, Autopilot vorhanden? | Flugplan geladen, genug Sprit |
| Motorstart | Schalter nach Profil, bis zu 3 Versuche | Motor läuft wirklich |
| Rollen | Lenkt, bremst, rollt langsam zur Piste | Richtung stimmt, keine Hindernisse |
| Start | **Von Hand**: Startklappen, Fahrwerk ein beim Steigen, Klappen ein ab etwa 400 ft | Parkbremse gelöst |
| Steigen, Reise, Sinken | Autopilot mit **HDG** und **VS** bzw. **ALT**. Den Schub regelt der Pilot selbst | Autopilot-Anzeige, Höhe, Kurs |
| Anflug | Autopilot **aus**, von Hand. Klappen stufenweise ab etwa 11 NM, Fahrwerk ab etwa 6,5 NM | Klappen und Fahrwerk wirklich draußen |
| Landung | Abfangen, bremsen. Bei Problem Durchstarten | Piste frei |
| Nach der Landung | Klappen ein, zum Parkplatz rollen, abstellen | Parkbremse, Motor aus |

Weitere Regeln:
- Nimmt das Flugzeug den Autopilot nicht an, fliegt der Pilot von Hand und versucht es nach 45 Sekunden wieder (bis zu dreimal). Die App zeigt den Modus.
- Automatischer Zeitraffer über 1x gibt es nur im Reiseflug.
- Störklappen: Der Pilot fährt sie nach heutigem Stand nur nach dem Aufsetzen aus (bei schnellen Flugzeugen), nicht in der Luft.
- Motorausfall bei einmotorigen Flugzeugen: Gleitflug zur nächsten bekannten Piste (ungetestet).

## 3. Feste Profile

Geschwindigkeiten in Knoten (KIAS). Klappen in Prozent des Hebelwegs.

| Profil | Vr | Steigen | Reise | Anflug | Schwelle | Klappen bis | Klappen Start / Anflug / Landung | Fahrwerk |
|---|---|---|---|---|---|---|---|---|
| Cessna 172 (G1000 NXi / Steam) | 55 | 74 | 110 | 65 | 62 | 110 | 0 / 50 / 100 | fest |
| Airbus A320neo (Standard) | 140 | 160 | 280 | 140 | 135 | 230 | 25 / 50 / 100 | einziehbar |
| Vorlage Kolbenmotor | 62 | 73 | 110 | 67 | 59 | 81 | 0 / 50 / 100 | fest |
| Vorlage Turboprop | 96 | 123 | 200 | 101 | 91 | 126 | 25 / 50 / 100 | einziehbar |
| Vorlage Jet | 150 | 206 | 280 | 153 | 143 | 198 | 25 / 50 / 100 | einziehbar |

Die drei Vorlagen werden nicht automatisch ausgewählt. Unbekannte Flugzeuge bekommen Werte aus dem Spiel (siehe Abschnitt 4).

### Cessna 172 (G1000 NXi / Steam), live ausprobiert: nur die G1000
- **Autopilot:** G1000: Kurs (Heading Bug), Höhe, Steigrate.
- **Start:** Parkbremse, Batterie, Lichtmaschine, Tankwahl, Gemisch reich, Magnetzünder, Anlasser, Avionik.
- **Flug:** über 3000 ft magert der Pilot das Gemisch ab. Querwind bis etwa 15 kt vorgesehen.
- **Du prüfst:** Motor an, Tankwahl auf beiden Tanks, Autopilot reagiert auf HDG und VS. Manche Schalter der 172 reagieren eventuell nicht, dann von Hand schalten.
- Die Version ohne G1000 ist ungetestet.

### Airbus A320neo (ungetestet)
- **Autopilot:** Der Pilot nutzt nur HDG, VS und ALT. **Kein** FMS, VNAV, ILS-Automatik oder Autoland.
- **Start:** Batterie, automatischer Triebwerksstart, Avionik. Beim echten Airbus-Cockpit reicht das eventuell nicht: Triebwerke dann vorher selbst starten.
- **Du prüfst:** Schubhebel reagieren, Autopilot-Modi übernehmen die Werte, Klappen und Fahrwerk, nach der Landung Störklappen und Bremsen. Umkehrschub setzt der Pilot nicht.

### Test-Voreinstellungen (nur Test-Simulator, nicht fürs Spiel)
Sie stecken in `mfs_pilot/sim/fake.py` und dienen den automatischen Tests.

- `c172`: Kolbenmotor mit Autopilot (Werte wie eine Cessna 172)
- `c172_noap`: dasselbe ohne Autopilot
- `turboprop`: Vr 90, Steigen 120, Reise 240, Anflug 95, Startklappen 30 %
- `jet`: Vr 108, Steigen 190, Reise 340, Anflug 125, Startklappen 30 %

## 4. Andere Flugzeuge (alles ungetestet)

**So entsteht ein Profil** (`mfs_pilot/profile.py`): Passt ein festes Profil zum Flugzeugnamen, gilt dieses. Sonst liest der Pilot aus dem Spiel: Motorart, Überziehgeschwindigkeiten, Reise- und Abhebegeschwindigkeit, Motorzahl, Einziehfahrwerk, Klappenstufen und ob es einen Autopilot gibt. Daraus rechnet er:
- Vr: Wert aus dem Spiel, sonst 1,2 × Überziehgeschwindigkeit
- Schwelle: 1,3 × Überziehgeschwindigkeit mit Klappen
- Anflug: Schwelle + 8 (Kolben) oder + 10 (Turboprop, Jet)
- Fehlende Werte ersetzt er durch Standardwerte.

Das Ergebnis wird in `profiles/auto/` gespeichert. Die Seite „Flugzeug“ kann bei unbekannten Flugzeugen Standardwerte statt dieser berechneten Werte zeigen.

Die Beispiele unten sind typische MSFS-Flugzeuge. Ihr Verhalten mit dem Autopilot ist **nicht geprüft**.

### Kolbenmotor mit G1000 oder GNS
Beispiele: Cessna 172/182, DA40, DA62, Bonanza G36, Cirrus SR22.
- Beste Aussicht. Autopilot: HDG, ALT, VS.
- Prüfen: Autopilot reagiert, Gemisch, Propellerhebel, Tankwahl, Fahrwerk (falls einziehbar). Den Propellerhebel stellt der Pilot nur beim Start auf Maximum.

### Kolbenmotor ohne Autopilot
Beispiele: Cessna 152, Piper Cub, Kunstflugzeuge.
- Der Pilot fliegt alles von Hand.
- Prüfen: Keine eigene Eingabe am Stick, gutes Wetter. Spornradflugzeuge (z. B. Cub) rollen und landen anders: **nicht unterstützt**.

### Turboprop
Beispiele: TBM 930, King Air 350i, Cessna 208 Caravan, PC-12.
- Standard-Reise etwa 220 kt, wenn das Spiel nichts liefert.
- Prüfen: Propeller- und Zustandshebel (Start und Reise), Trägheitsabscheider, Druckkabine. Das macht der Pilot **nicht**. Triebwerksstart eventuell selbst.

### Jet und Verkehrsflugzeug
Beispiele: Citation CJ4, Longitude, Boeing 737/787, A320/A330.
- Nur HDG, VS, ALT. Kein FMS, VNAV, ILS-Automatik, Autothrottle-Bedienung oder Autoland. Umkehrschub und Autobrake nicht bedient.
- Zusatz-Flugzeuge mit eigener Cockpit-Technik (z. B. Fenix, PMDG) ignorieren die normalen Befehle wahrscheinlich.
- Prüfen: Triebwerke laufen, Trimmung für den Start, Autopilot und Schubhebel reagieren.

### Hubschrauber und Segelflugzeug
**Nicht unterstützt.** Der Pilot kann nur Flächenflugzeuge mit Motor fliegen und würde das falsche Profil bilden. Nicht starten.

## 5. Wenn etwas nicht klappt
- Sofort **F12**.
- Kein Flugplan gefunden: Flug mit Plan neu laden.
- Motor startet nicht: selbst starten, dann erneut START.
- Autopilot geht nicht: Cockpit prüfen (Avionik und Strom an). Der Pilot fliegt sonst von Hand.
- Falsche Lenk- oder Steuerrichtung: stoppen und das Profil in `profiles/` prüfen (`steering_sign`, `elevator_sign`, `aileron_sign`).
