# Anleitung - Schritt fuer Schritt (Passagier-Modus mit der Desktop-App)

Ziel: Du waehlst deinen Flug im Spiel, klickst in der App auf Start, und der Pilot macht alles. Du schaust zu.

WICHTIG vorab: Alles wurde bisher nur auf einem Test-Simulator geprueft, nicht im echten MSFS. Beim ersten Mal koennen Dinge nicht passen (Steuerrichtung, Triebwerksstart, Funk). Deshalb beginnst du mit einem leichten Testflug und bleibst dabei. Notstopp: Strg+Alt+K oder F12 (auch wenn die App haengt) oder der rote Knopf in der App.

## Teil 1 - Einmal vorbereiten (ca. 15 Minuten)
1. Du brauchst Windows 11, MSFS 2024 und Python 3.11 oder neuer (python.org, Haken bei "Add to PATH"). Fuer die Desktop-App zusaetzlich Rust (rustup.rs, Standardeinstellungen).
2. Installiere das MSFS-2024-SDK: im Spiel Optionen > Allgemein > Entwickler-Modus einschalten, dann Menue Hilfe > SDK installieren. Das SDK liefert die SimConnect-DLL fuer Flughafendaten.
3. Starte MSFS im Fenster- oder randlosen Modus (nicht Vollbild), damit die App auf dem zweiten Monitor sichtbar bleibt.
4. Wichtig: Die App und MSFS laufen beide normal, oder beide als Administrator. Die App verlangt selbst Administratorrechte (Windows fragt nach, klicke Ja). Wenn MSFS normal laeuft, ist das trotzdem ok.

## Teil 2 - App starten
1. Doppelklick auf `Start-Desktop.cmd` im Ordner `mfs-pilot`.
2. Beim ersten Mal baut er die App (mehrere Minuten, der PC wird etwas belastet) und legt Python und Pakete selbst an. Die Startseite zeigt jeden Schritt auf Deutsch. Bei einem Fehler steht dort der Grund und die Loesung, und es gibt "Erneut versuchen" und "Log zeigen".
3. Das Fenster oeffnet sich auf dem zweiten Monitor. F11 = Vollbild.
4. Falls die App nicht baut: Doppelklick auf `Start-MFS-Pilot.cmd` startet stattdessen den Assistenten ohne die Desktop-App, die Seite laeuft dann im Browser auf http://127.0.0.1:8791.

## Teil 3 - Erster Test (leicht, nicht Karriere)
1. Starte MSFS, waehle Freiflug, Cessna 172, einen Flughafen, den du kennst, gutes Wetter fuer den ersten Versuch. Lade in den Flug, Motor aus, Parkbremse an. (Gutes Wetter ist nur Rat fuer den ersten Test, damit du Fehlerquellen trennst.)
2. Lege im Spiel einen kurzen Flugplan an (20 bis 40 NM, Start und Ziel), damit der Pilot eine Route findet.
3. In der App wird nach kurzer Zeit "Verbunden" angezeigt und links das Scan-Ergebnis: Flugzeug, Route, Pisten, Wetter, Kraftstoff. Steht dort "Kein Flugplan gefunden", lade im Spiel einen Flug mit Plan.
4. Stelle die Simulationsrate in der App auf 1x.
5. Klicke Start. Beobachte: Der Pilot zeigt im Panel "KI-Gedanken", was er tut, warum und was als Naechstes kommt.

## Teil 4 - Was du beim ersten Flug pruefst (Hand an Maus/Tastatur)
1. Triebwerksstart: Laeuft der Motor? Wenn nicht, steht im Protokoll, welcher Schritt fehlt. Dann Stopp und mir den Fehler schicken (Teil 6).
2. Rollen: Lenkt das Flugzeug in die richtige Richtung, unter etwa 8 kn, folgt es dem Rollweg? Wenn es falsch herum lenkt: Stopp, in `profiles/` das Profil des Flugzeugs oeffnen und `steering_sign` auf -1 setzen.
3. Start: Bleibt es auf der Mittellinie, hebt es bei etwa 55 kn ab, steigt es ruhig?
4. Reiseflug: Nimmt es den Autopilot oder fliegt es von Hand? Das Panel zeigt den Modus.
5. Landung: Anflug stabil, weiche Landung, Rollen, Parken, Motor aus. Danach "Flug beendet" mit Note und eine Notiz in `runs/notes/`.
Bei allem Ungewohnten: Notstopp. Du kannst jederzeit selbst uebernehmen.

## Teil 5 - Normaler Betrieb (Karriere)
1. Waehle im Spiel deinen Karriere-Auftrag, starte den Flug, lade hinein.
2. In der App pruefen: Scan-Ergebnis stimmt (Route, Flugzeug)? Dann Start.
3. Simulationsrate: Du stellst sie in der App live ein, auch unter 1x. Der Pilot warnt und senkt sie selbst, wenn sie fuer die Lage zu hoch ist, und pausiert bei einem Notfall. Beginne mit 1x bis 2x, bis du dem Pilot vertraust.
4. Nach "Flug beendet" im Spiel den naechsten Auftrag waehlen und wieder Start klicken.
5. Pruefe das Karriere-Geld im Spiel nach jedem Flug, der Server kann Fortschritt verlieren.
6. Die Note S im Spiel ist nicht garantiert. Die Flugnotiz in `runs/notes/` zeigt, was verbessert werden kann.

## Teil 6 - Wenn etwas nicht klappt
Schicke mir (oder dem naechsten KI-Account): was du gesehen hast, die neueste Datei in `runs/` und `runs/notes/`, und ein Foto der App. Alles Wichtige zum Weiterarbeiten steht in `HANDOFF.md`.
Typische Probleme:
- Verbindet nicht: MSFS laeuft noch im Menue (erst in einen Flug laden), oder Rechte passen nicht, oder SDK fehlt. Die Startseite nennt den Grund.
- Kein Flugplan: im Spiel einen Flug mit Plan laden.
- Motor startet nicht: Startablauf fuer dieses Flugzeug fehlt, Protokoll schicken.
- Funk wird nicht beantwortet: Das Funk-Modul im Spiel (`native/companion`) ist ungebaut und unerprobt, es faellt auf Bildschirmlesen zurueck. Beim ersten Test den Funk selbst bedienen.

## Teil 7 - Was noch nicht fertig ist (ehrlich)
- Nichts davon lief im echten MSFS.
- Note S ist nicht zuverlaessig (im Test nur etwa jeder zweite bis dritte Anflug).
- Das Funk-Modul im Spiel muss mit dem SDK-Werkzeug gebaut werden und der Rueckkanal fehlt.
- Wenn der Karriere-Flug keine Flugplan-Datei schreibt, kennt der Pilot nur Start, naechsten Punkt und Ziel.
- Der Rust-Umbau des ganzen Kerns steht aus (die App ist eine Rust-Huelle um den Python-Pilot).
