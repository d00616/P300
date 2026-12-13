# Umzug zwischen Original-Mainboard und neuer Platine

Die Einstellungen des Geräts lassen sich in beide Richtungen umziehen: von einem Original-Mainboard
(DTH-0003-0804-05) auf die neue Platine und zurück. Übernommen werden die Funkadresse der Fernbedienung (ohne sie
zeigt die Fernbedienung „00“), Grundvolumenstrom, Variante (AP300/AP450), Bypass T max / T min, Kaminbetrieb,
Standby-Stunden, Zeitprogramme, Betriebsstunden, Restzeit bis zum Service und die Referenzdrehzahlen der Lüfter (dienen als
Filterreferenz; die neue Platine kalibriert sich trotzdem selbst).

Der Weg vom Original zur neuen Platine führt über den XIAO: Er liest das Original als Gateway aus, behält die Daten
und schreibt sie später in das neue Mainboard (Umrechnung: `firmware/lib/p300_import.c`). Der Einrichtungsassistent
der Weboberfläche führt durch den Ablauf. Der Controller des neuen Mainboards (AVR) ist am Auslesen des Originals
nicht beteiligt.

> **Das vor dem Ausbau des Original-Mainboards erledigen, auch wenn du nur über die neue Platine nachdenkst.** Ohne
> die Daten des Originals lässt sich die Fernbedienung nicht in Betrieb nehmen (ihre Funkadresse ist dort
> gespeichert), und die Grundeinstellungen der Lüftungsanlage müssen dann von ihrem Planer kommen.

## Vom Original zur neuen Platine

1. Den XIAO flashen ([firmware/esp](../firmware/esp/README.md)) und an den COM-Anschluss des Original-Mainboards
   anschließen: drei Drähte und zwei Widerstände ([gateway.md](gateway.md)), COM Pin 3 (TxD des Mainboards) über
   1 kΩ an D7, COM Pin 5 (RxD) über 1 kΩ an D6, COM Pin 7 an GND; Pin 1 (+12 V) bleibt offen. Versorgung über USB-C.
   Dort antwortet kein neues Mainboard, also startet der XIAO als Gateway.
2. Dem Einrichtungsassistenten folgen: Admin-Token, WLAN, optional HTTPS, dann „Migration“. Er zeigt an, wann die
   Register und Zeitprogramme des Originals gelesen und als Sicherungsversion gespeichert sind. Eine Kopie
   herunterladen. Ohne Weboberfläche zeigt die LED des XIAO dasselbe: zweimal pro Sekunde blinkend beim Lesen,
   **an, sobald die Daten gespeichert sind** ([LED](../firmware/esp/README.md#led)).
3. Den XIAO ausschalten und abziehen (der Assistent muss nicht abgeschlossen sein, die Daten bleiben in seinem
   Speicher). Das Gerät vom Netz trennen und das neue Mainboard einbauen (siehe den Abschnitt zur Sicherheit in der
   README). Den XIAO in seinen Sockel stecken.
4. Einschalten. Der XIAO findet den AVR über UPDI und wechselt in den Mainboard-Modus. Ist der AVR leer, flasht er
   ihn zuerst. Ein neuer AVR meldet Standardeinstellungen; der XIAO spielt dann seine neueste Sicherung ein
   (Funkadresse, Einstellungen, Programme, Stunden, Restzeit bis zum Service), und der Assistent geht weiter: Prüfung der
   Einstellungen, gefundene Sensoren, Drucksensoren, Wartungszähler, E-Mail, erste Kalibrierung. LED: schnelles
   Blinken beim Flashen und Schreiben (nicht ausschalten), 10 min an, wenn der Umzug fertig ist, Doppelblitz, wenn
   er fehlgeschlagen ist.
5. Das Flachbandkabel der Fernbedienung auf J9 stecken (Board V4: nicht 1:1, siehe
   [bekannte Fehler](../hardware/README.md#bekannte-fehler-board-v4)). Die Fernbedienung funktioniert mit der
   gespeicherten Funkadresse.

Das neue Mainboard wird nur vom Gerät versorgt. USB-C versorgt nur den XIAO (eine Diode hält ihn von der 5-V-Schiene
der Platine fern), die Platine lässt sich also nicht auf dem Schreibtisch über USB einrichten.

## Ohne Original-Mainboard

Im Assistenten „Ohne Migration“ wählen und Gerätetyp, Grundvolumenstrom, Stufenfaktoren,
Zuluft/Abluft-Verhältnis und Bypasstemperaturen von Hand eingeben. Diese Werte gehören zur Auslegung der
Lüftungsanlage: aus dem Inbetriebnahmeprotokoll übernehmen oder vom Planer einstellen lassen. Die Fernbedienung lässt
sich nur nutzen, wenn ihre Funkadresse bekannt ist.

## Zurück zu einem Original-Mainboard

1. Das Original-Mainboard wieder einbauen und den XIAO als Gateway anschließen ([gateway.md](gateway.md)).
2. In der Weboberfläche eine Sicherungsversion der neuen Platine zurückspielen („Sicherung“ → „Wiederherstellen“).
3. Der XIAO schreibt die Einstellungen, die die Fernbedienung selbst ändern kann, in das Original:
   Grundvolumenstrom, Kaminbetrieb, Bypass T max / T min (begrenzt auf 20–30 / 10–20 °C wie bei der Fernbedienung),
   Standby-Stunden und die Zeitprogramme.

Nicht in ein Original geschrieben werden: Funkadresse, Variante, Betriebsstunden, Restzeit bis zum Service und Kalibrierung
(das Original lernt seine eigene), und nie die Register 12 und 47 (sie setzen das Original zurück oder starten seinen
Werkstest).

## Betriebsstunden

Das Original zählt mit 16 Bit und läuft nach 65 536 h (etwa 7,5 Jahre) über. Die neue Platine zählt weiter; der XIAO
kann einen übergelaufenen Wert korrigieren, sobald das Datum der Inbetriebnahme bekannt ist (`CMD_SET_HOURS`).
