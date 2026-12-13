# U7-Firmware (AVR128DA48)

Das ist die Controller-Firmware des P300-ESP32-Mainboards. Sie betreibt die Lüftung eigenständig. Der XIAO ESP32-C6 ergänzt Netzwerk, Home Assistant und Bedarfsregelung (siehe [PROTOCOL.md](PROTOCOL.md)).

**Stand:** geschrieben und baut, noch nicht auf der Hardware getestet.

## Was sie tut

- **Stufen 0–3:**
  - Die Luftmengen sind 70 / 100 / 130 % der Grundluftmenge, die Zuluft läuft mit 95 % der Abluft (wie beim Original).
  - Die Stufe kommt aus der Anforderung des XIAO, sonst aus dem Wochenprogramm (RTC), sonst gilt die Ersatzstufe 2.
- **Lüfter:**
  - Drehzahlregelung je Lüfter: Sollwertrampe von 30 U/min je Schritt, PI-Regler mit Vorsteuerung, Ausgabe als PWM-Tastgrad (0 = aus, 12–100 % laufend) an den Steuereingang des Lüfters.
  - Die Drehzahlsollwerte kommen aus der Kalibrierung (n = Q · n_cal / Q_ref, wie beim Original) oder, ohne Kalibrierung, aus den Ersatzdrehzahlen.
- **Bypass:**
  - Beim Einschalten einmal geschlossen (190 s in den Endanschlag), um eine definierte Stellung zu erreichen.
  - Automatikregel des Originals: T1 < T3 − 2 K, T3 > Tmax und T1 > Tmin.
  - Der XIAO kann ihn offen oder geschlossen erzwingen.
  - Software-Verriegelung: K3 (Richtung) schaltet nur, solange K2 (Versorgung) aus ist.
- **Frostschutz:** Ist T4 90 s lang < 2 °C, wird der Zuluftlüfter auf 680 U/min gedrosselt und der Abluftlüfter auf ≥ 1000 U/min gehalten, bis T4 > 8 °C; dann fährt die Zuluft wieder hoch.
- **Zuluft unter 6 °C:** beide Lüfter 60 min aus, dann ein 2-min-Test (Original Error 08).
- **Lüfterausfall:** Dreht sich ein Lüfter trotz Ansteuerung nicht, stoppen beide Lüfter. 3 Wiederholungen alle 10 min, danach bleiben die Lüfter auf 0 V bis CLEAR_FAULTS.
- **Kalibrierung** (Erst- und regelmäßige Kalibrierung, und wöchentlich durch den AVR selbst):
  - Nutzt das SDP810-Paar (J20) oder die alte SDP1000-Platine (J7), automatisch erkannt. Der Ablauf des Originals: Bypass zu, 1200 U/min Vorlauf (60 s), Lüfter aus (60 s), Startdrehzahlen 1700/1600 U/min (40 s), dann Regelung auf 50 Pa.
  - Ist der obere Punkt nicht erreichbar, weicht die Erstkalibrierung auf den unteren Punkt (35 Pa) aus.
  - Logik für Error 02 / 07 wie beim Original.
  - Die Filterreferenz ist das Ergebnis der Erstkalibrierung oder der ersten Kalibrierung nach FILTER_CHANGED.
- **Hardware-Erkennung:**
  - J7 gilt als vorhanden, wenn beide Eingänge > 0,5 V sind (die Platine gibt ≥ 1 V aus); ohne sie lesen die 33-k-Pull-downs 0 V.
  - J7-Nullpunkt: gemessen, sobald beide Lüfter stehen (Ausgang 0 und Tacho 0 für 10 s): beim Einschalten, in der 60-s-Ruhe der Kalibrierung, in Stufe 0 und bei Frost- oder Kältestopps. Nur im RAM gehalten (der Offset driftet mit der Temperatur der Platine); angenommen zwischen 0,85 und 1,15 V, sonst bleibt der Nennwert 1,0 V. Beim Einschalten werden die Lüfter auf 0 gehalten, bis der Nullpunkt gemessen ist (etwa 10 s, höchstens 30 s); ein langer Piepton (0,5 s, der Einschaltpiepton ist 0,1 s) markiert den Start.
  - Der SDP810 an J20, der TCA9548A, die RTC und die Sensorknoten werden per I²C-Abfrage gefunden. Die Knoten werden jede Minute neu abgefragt.
- **Sensorknoten** (SHT45, SCD41, SGP41, SPS30 an J30–J34): Die Messwerte gehen an den XIAO, sobald sie vorliegen.
- **Werksreset ohne den XIAO:** SW1 beim Einschalten gehalten setzt die Einstellungen zurück; beim nächsten Einschalten erneut gehalten, löscht er auch die Kalibrierung (siehe PROTOCOL.md).
- **Optionales Vorheizregister** (standardmäßig aus): Freigabe über K4 plus 0–10 V an J8 Pin 5, mit Verriegelung über den Zuluftstrom und Lüfternachlauf.
- **J15:** Die Ausgänge EXT1/EXT2/K4 und der freie I/O-Pin PD0 (digital oder analog) werden vom XIAO gesteuert.
- **Signale:** Blinkcodes auf der Fehler-LED, Piepcodes auf BZ1, Zustandsmuster auf der Betriebs-LED (Tabelle in PROTOCOL.md).
- **Sicherer Start:**
  - Die Relais bleiben aus (Pull-downs des ULN2003A), bis die Firmware läuft; die Lüfterausgänge bleiben auf 0 V, bis die Analogeingänge gültig sind. Die Lüfter hängen dauerhaft am Netz (J2 Pin 1/2, wie beim Original) und werden nur über 0 V gestoppt.
  - **Alarmrelais K1** (J3 Pin 3/6, COM/NO; Treiber auch an J15 Pin 5) schließt bei jedem Fehler (nicht bei Warnungen), wie die „externe Alarmweiterleitung“ des Originals (Pluggit-Handbuch S. 20). Es bleibt offen, solange das Gerät ausgeschaltet ist.
  - **Betriebsstunden** werden gezählt, solange Spannung anliegt, und in einem verschleißverteilten EEPROM-Ring gehalten (8 Zellen zu 4 Byte ab 0x0170, CRC-8 je Zelle, jede alle 8 h geschrieben); der Service-Countdown (9000 h, wie Reg 40/41 des Originals) startet neu, wenn die Filterreferenz gelernt wird. Beide werden in `MSG_INFO` gemeldet.
  - **CO₂** (`src/co2.c`, `../lib/co2_baseline.c`): Der SCD41 läuft ohne seine eigene Selbstkalibrierung; der AVR führt eine Software-Basislinie über 14 Tage im EEPROM ab 0x0190 (einmal am Tag geschrieben), korrigiert den Wert und schätzt die CO₂-Quelle der Wohnung. Danach folgt die Luftmenge dem Bedarf: tagsüber oberhalb der Stufe, nachts zwischen Stufe 1 und Stufe 2 (Nachtbetrieb, wahlweise für ein geschätztes Schlafzimmer), mit Vorlüften vor der Nacht. Jede Automatikfunktion lässt sich per Einstellung oder zur Laufzeit durch den XIAO abschalten. Wartungskalibrierung (FRC) auf Befehl des XIAO. Einzelheiten in `PROTOCOL.md`.
  - **Taster SW1** (PB5): kurz drücken = Neustart (Software-Reset), ≥ 10 s halten = WLAN-/Login-Reset auf dem XIAO, beim Einschalten gehalten = Werksreset.
  - **Migration:** Der AVR liest ein Original-Mainboard nicht selbst. Der XIAO liest das Original als Gateway und schreibt die Einstellungen in den AVR (Funkadresse, Einstellungen, Betriebsstunden, Service-Countdown, Referenzdrehzahlen der Lüfter, Zeitprogramme). Siehe docs/migration.md.
  - Watchdog 1 s.

## Bauen und flashen

```sh
make          # avr-gcc 14.2, AVR128DA48 support in avr-libc; result build/p300-avr.hex
make test     # host tests of ../lib: CRCs, frame parser, NTC table, Modbus slave, remote-control logic
make flash    # SerialUPDI with pymcuprog, PORT=/dev/ttyUSB0; also sets the fuses BOOTSIZE/CODESIZE
```

Einstellungen und Zeitprogramme liegen in zwei Seiten am Ende des Flash (`PROTOCOL.md`, „Settings in the flash“);
`make` bricht ab, wenn das Image sie erreicht. `make flash` löscht den ganzen Chip (auch EEPROM und Einstellungen);
der XIAO stellt danach seine Sicherung wieder her.

Auf der Platine programmiert der XIAO den AVR über UPDI (D2 TX / D3 RX über 1 kΩ, SerialUPDI). J14 (3V3, UPDI, GND) ist für einen externen Programmer.

## Quellen des Verhaltens

- Analyse der Original-Firmware: `docs/firmware-analyse.md`, mit Code-Adressen für jede Regel.
- Seiten des Pluggit-Handbuchs: `docs/neue-steuerung.md`.
- Sensorbefehle: die Sensirion-Datenblätter in `docs/quellen/datenblaetter/`.
- RTC: Registerübersicht der DS3231-Familie; das Datenblatt des DS3231M muss noch in `docs/quellen/` ergänzt werden.

Abweichungen vom Original sind in `src/control.c` mit „deviation“ markiert.

## Offene Punkte vor dem ersten Einschalten

- **Lüfteransteuerung:** 5,86-kHz-PWM direkt an den Lüftereingang über eine invertierende MOSFET-Stufe (0 / 12 V, 4,7-kΩ-Pull-up); der Lüfter nimmt 1–10 kHz, 10 % = minimale Drehzahl, 100 % = maximale. Ein laufender Lüfter bekommt mindestens 12 %. Auf der ersten Platine prüfen: 0 V an J4 Pin 2 / 6 während des Resets und in Stufe 0, und den Tastgrad mit dem Oszilloskop.
- **Reglereinstellung:** die Verstärkungen des Lüfterreglers (Vorsteuerung 75, Kp 20, Ki 40 je 1000 U/min) am Gerät einstellen.
- **Kalibrierung:** Die Toleranz (±1,5 Pa) und die Schrittverstärkung (15 U/min/Pa) sind eigene Festlegungen. Der Mitschnitt vom 03.12.2026 zeigt das Original: Zyklus 6 s, etwa 4 U/min je Sensorzählwert, Erfolg bei Ziel − 1 Zählwert in zwei Zyklen (Notizen, firmware-analyse.md); die Einstellung am Gerät ist offen.
- **SDP810:** das Vorzeichen der Messwerte prüfen (Schlauchrichtung) und bei Bedarf `CFG_SDP_INVERT` setzen.
- **RTC (DS3231MZ):** Registernutzung gegen Adafruit RTClib geprüft (`RTC_DS3231.cpp`, 05.12.2026): Control 0Eh, Status 0Fh mit OSF Bit 7 (Zeit verloren) und EN32KHZ Bit 3, 24-h-Modus (Stunden Bit 6 = 0), Jahrhundert-Bit 7 des Monats; das Stellen der Uhr löscht OSF wie `adjust()`. Das Wochentagsregister ist frei belegbar (RTClib 1 = Montag, hier 1 = Sonntag, nicht genutzt). Noch offen: das Datenblatt des DS3231M selbst (keine Rate-Select-Bits, die Temperaturregister 11h/12h werden nicht genutzt).
- **Heizregister:** Die Regelgröße T4 ist eine Annahme; das Original vergleicht T2 mit einer variantenabhängigen Schwelle.
