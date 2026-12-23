# Handy-Steuerung

Du kannst deinen Flug auf dem Handy sehen und steuern. Die Funktion ist **aus**, bis du sie einschaltest.

## So geht es

1. Am PC die App öffnen, oben auf das Zahnrad, dann **Handy-Steuerung**, dann **Einschalten**.
2. Auf dem Handy **https://b1progame.github.io/mfs-pilot/remote/** öffnen.
3. Am PC **Anzeigen** oder **Kopieren** drücken und den Schlüssel auf dem Handy eingeben. Leerzeichen sind egal.
4. **Verbinden**. „Auf diesem Handy merken" nur auf deinem eigenen Handy anhaken.

Auf dem Handy: Flug starten oder KI übernehmen, Stopp (beide mit Nachfrage), Pause und Weiter,
Simulationsrate, Meldungen abhaken, Enter, ATC-Fenster und Klappen. Den Notstopp gibt es nur am PC.

**Neuer Schlüssel** sperrt alle alten Handys aus. **Ausschalten** trennt die Verbindung.

## Sicherheit, ehrlich gesagt

- PC und Handy sprechen über den öffentlichen, kostenlosen MQTT-Server `broker.emqx.io` (verschlüsselt per TLS).
  Der Inhalt ist zusätzlich mit AES-256 verschlüsselt. Der Server sieht den Schlüssel und den Inhalt nicht.
- Er sieht aber deine IP-Adresse, wann und wie oft Nachrichten gehen und wie groß sie sind. Er kann Nachrichten
  verwerfen oder verzögern. Alte oder doppelte Befehle nimmt der PC nicht an (älter als 30 Sekunden).
- Es gibt keine Garantie, dass der Server läuft. Verlass dich für einen Stopp nicht allein auf das Handy.
- **Wer den Schlüssel hat, kann deinen Flug steuern und deine Flugposition sehen.** Bei Verdacht: neuer Schlüssel.
- Der Schlüssel liegt am PC in `%LOCALAPPDATA%\MFS-Pilot\remote.json` (nicht im Projektordner), unverschlüsselt.
  Mit „merken" liegt er im Browser des Handys.
- Die Internet-Seite kommt von GitHub Pages. Wer das GitHub-Konto übernimmt, könnte eine veränderte Seite ausliefern.
- Die PC-Uhr und die Handy-Uhr müssen ungefähr richtig gehen (höchstens 90 Sekunden Unterschied).
- Gesendet werden Flugwerte, Flughafenkürzel und die Texte der KI, keine Dateipfade, Benutzer- oder PC-Namen.
