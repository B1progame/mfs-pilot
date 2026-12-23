# Handy-Steuerung

Du kannst deinen Flug auf dem Handy sehen und steuern. Die Funktion ist **aus**, bis du sie einschaltest.

## So geht es

1. Am PC die App öffnen, oben auf das Zahnrad, dann **Handy-Steuerung**, dann **Einschalten**.
2. **Gerät hinzufügen** drücken. Es erscheint ein QR-Code, 5 Minuten gültig.
3. Den Code mit der Kamera des Handys scannen. Die Seite öffnet sich und ist verbunden.
   Ohne Kamera: **Link kopieren** (auf dem Gerät öffnen) oder **Schlüssel kopieren** (auf der Seite
   **https://b1progame.github.io/mfs-pilot/remote/** einfügen).

Jedes Gerät hat seinen eigenen Schlüssel und merkt sich die Verbindung (höchstens 8 Geräte).
In der App steht jedes Gerät in der Liste. **Entfernen** sperrt nur dieses Gerät, **Alle entfernen** alle.
Ist das Gerät gerade online, sagt ihm die Seite, dass es entfernt wurde; sonst zeigt sie später nur „Warte auf den PC".
Am Gerät selbst geht **Trennen und Schlüssel vergessen**.

Auf dem Handy: Flug starten oder KI übernehmen, Stopp (beide mit Nachfrage), Pause und Weiter,
Simulationsrate, Meldungen abhaken, Enter, ATC-Fenster und Klappen. Den Notstopp gibt es nur am PC.

**Ausschalten** trennt die Verbindung, die Geräte bleiben gespeichert.

## Sicherheit, ehrlich gesagt

- PC und Handy sprechen über den öffentlichen, kostenlosen MQTT-Server `broker.emqx.io` (verschlüsselt per TLS).
  Der Inhalt ist zusätzlich mit AES-256 verschlüsselt. Der Server sieht den Schlüssel und den Inhalt nicht.
- Er sieht aber deine IP-Adresse, wann und wie oft Nachrichten gehen und wie groß sie sind. Er kann Nachrichten
  verwerfen oder verzögern. Alte oder doppelte Befehle nimmt der PC nicht an (älter als 30 Sekunden).
- Es gibt keine Garantie, dass der Server läuft. Verlass dich für einen Stopp nicht allein auf das Handy.
- **Wer den Schlüssel hat, kann deinen Flug steuern und deine Flugposition sehen.** Bei Verdacht: Gerät entfernen.
- Der QR-Code enthält den Schlüssel. Er steht hinter `#` im Link; dieser Teil wird nie an einen Webserver gesendet.
- Die Schlüssel liegen am PC in `%LOCALAPPDATA%\MFS-Pilot\remote.json` (nicht im Projektordner), unverschlüsselt.
  Auf dem Gerät liegt sein Schlüssel im Browser.
- Die Internet-Seite kommt von GitHub Pages. Wer das GitHub-Konto übernimmt, könnte eine veränderte Seite ausliefern.
- Die PC-Uhr und die Handy-Uhr müssen ungefähr richtig gehen (höchstens 90 Sekunden Unterschied).
- Gesendet werden Flugwerte, Flughafenkürzel und die Texte der KI, keine Dateipfade, Benutzer- oder PC-Namen.
