# Anschlüsse des Mainboards

Spannungspegel, Schutz und Grenzen jedes Anschlusses des Ersatz-Mainboards (V4). Die Anschlüsse J1–J9 entsprechen
dem Original-Mainboard und nehmen die Originalkabel auf.

> **Netzspannung:** J1–J3 führen Netzspannung (230 V). Alles andere ist Schutzkleinspannung (SELV), vom Netzbereich
> durch mindestens 8 mm getrennt (6 mm über gefräste Schlitze). Nie SELV-Kreise an J3 anschließen.

## Leistungsbudget

| Schiene | Quelle | Verfügbar für externe Lasten |
|---|---|---|
| +12 V | Mean Well IRM-10-12, 10 W (850 mA; Volllast bis 50 °C Umgebung) | Relais (je 14 mA), der Summer (12-V-Typ), der 5-V-Wandler, das Funkmodul der Fernbedienung (J9, Strom nicht gemessen, 200-mA-PTC) und die alte Druckplatine (J7, 100-mA-PTC). Für J8/J15 zusammen mit **≤ 200 mA** planen |
| +5 V | Traco TSR 2-2450 (12 V → 5 V, 2 A) | XIAO, Sensoranschlüsse (jeder Knoten hat seinen eigenen 3,3-V-Regler; ein Feinstaubsensor braucht bis etwa 80 mA); **≤ 300 mA** an J19 |
| +3,3 V | AP2112K (600 mA, SOT-23-5) | AVR, I²C, beide SDP810 (je max. 5,5 mA), RTC, LEDs: etwa 30 mA. Die Grenze ist die Wärme des kleinen Reglers (5 V → 3,3 V), nicht sein Nennstrom: **≤ 100 mA** an J15/J17 |

Die Versorgungspins an J8, J15, J17 und J19 haben **keine eigene Sicherung**. Einen Kurzschluss begrenzt nur die
Strombegrenzung des jeweiligen Reglers, der dann die ganze Platine abschaltet. J7 und J9 haben eigene rückstellende
Sicherungen.

## Netzspannung (230 V)

| Anschluss | Typ | Pins | Belastbarkeit |
|---|---|---|---|
| J1 Netz | Molex Mini-Fit Jr 2×1 | 1 L, 2 N | Sicherung F1: T 4 A, 5 × 20 mm in einem Schurter-OGN-Halter (0031.8201); die Abdeckung mit Sicherungsklemme (Schurter 0853.0576) aufsetzen, sie ist der Berührungsschutz |
| J2 Lüfter/Bypass | Molex Mini-Fit Jr 2×4 | 1 L Abluftlüfter, 2 L Zuluftlüfter (beide dauernd an L hinter F1), 3 Bypass braun (L bei jeder Bewegung), 4 Bypass weiß (L zum Schließen), 5–7 N, 8 frei | Bypass-Relais HF41F, 6 A |
| J3 Heizung/Alarm | Molex Mini-Fit Jr 2×3 | 1/4 Freigabe Vorheizregister (K4, Schließer), 3/6 Alarm (K1, schließt bei Störung), 2/5 mit 6 verbunden | potenzialfrei, 230 V max. 5 A (wie das Original) |

## Original-Kleinspannungsanschlüsse

| Anschluss | Typ | Pins | Pegel und Schutz |
|---|---|---|---|
| J4 Lüftersteuerung | Molex KK 254, 1×8 | 1/5 Tacho, 2/6 Steuereingang, 3/7 +10-V-Ausgang des Lüfters (nicht benutzt), 4/8 GND (Abluft / Zuluft) | Tacho: Open Collector, 10-kΩ-Pull-up auf 3,3 V, Filter 1 kΩ + 100 nF. Steuereingang: PWM 0/12 V, ~5,9 kHz (Lüfter: 1–10 kHz, 100 % = volle Drehzahl, 10 % = Minimum, unter 10 % aus), N-MOSFET AO3400A mit 4,7-kΩ-Pull-up auf +12 V wie im Lüfter-Datenblatt; der Gate-Pull-up hält die Lüfter aus, solange der AVR im Reset ist. Die Steuerschnittstelle des Lüfters ist SELV und vom Netz getrennt, ihr GND ist der GND der Platine |
| J5 Temperaturen | Molex KK 254, 1×8 | 1/3/5/7 NTC T1–T4, 2/4/6/8 GND | NTC gegen 2,7 kΩ 0,1 % auf 3,3 V, 100 nF, 1 kΩ in Reihe zum ADC |
| J7 Druck | Molex KK 254, 1×4 | 1 +12 V, 2 Sensor 1, 3 Sensor 2, 4 GND | +12 V über 100-mA-PTC-Sicherung. Eingänge 1–5 V (Teiler 20 k/33 k, verträgt 12 V) |
| J8 Zusatz | Molex KK 254, 1×8 | 1/3 +12 V, 2 Stufe 1 / CO₂-Sensor ein, 4 Stufe 3 / Feuchtesensor ein, 5 Vorheizregister 0–10 V aus, 7 externer Volumenstrom 0–10 V ein, 8 GND | Eingänge 0–10 V (Teiler 33 k/10 k, vertragen bis etwa 14 V). Ausgang 0–10 V von einem LM321, 100 Ω in Reihe (kurzschlussfest), wenige mA. +12 V nicht abgesichert |
| J9 Fernbedienung | Wannenstecker 2×4 (eine Reihe belegt) | 1 +12 V, 3 TxD (Platine → Funkmodul), 5 RxD (Funkmodul → Platine), 7 GND. **Board V4: gegenüber dem Original-COM gespiegelt, das Flachbandkabel der Fernbedienung passt nicht 1:1, siehe [bekannte Fehler](../hardware/README.md#bekannte-fehler-board-v4)** | +12 V über 200-mA-PTC-Sicherung. TxD/RxD 3,3 V, 1 kΩ in Reihe und ESD-Dioden auf beiden Leitungen, 10-kΩ-Pull-up an RxD. Modbus RTU 4800 8N1, siehe [modbus.md](modbus.md) |

## Neue Anschlüsse

| Anschluss | Typ | Pins | Pegel und Schutz |
|---|---|---|---|
| J15 E/A | Stiftleiste 1×8 | 1 IO, 2 GND, 3 +3,3 V, 4 nicht verbunden, 5 ALM, 6 E1, 7 E2, 8 +12 V | IO: freier AVR-Pin (digital oder analog 0–3,3 V), 1 kΩ in Reihe, nicht 5-V-tolerant. ALM/E1/E2: Open-Collector-Ausgänge des ULN2003A (schalten nach GND, je ≤ 100 mA); eine Relaisspule zwischen +12 V (Pin 8) und den Ausgang schalten, die Freilaufdiode steckt im ULN2003A. ALM folgt dem Alarmrelais K1. Versorgungspins nicht abgesichert |
| J19 5 V | Stiftleiste 1×2 | 1 +5 V, 2 GND | 5 V für externe Schaltungen, neben dem 5-V-Wandler PS2. Nicht abgesichert |
| J17 XIAO | Stiftleiste 1×8 | 1 +3,3 V, 2 D1, 3 D4, 4 D10, 5 D5, 6 D9, 7 D8, 8 GND | Direkt am ESP32-C6: 3,3 V, **nicht** 5-V-tolerant, **kein Schutz**. Jeder Pin lässt sich in der Software als UART, I²C, SPI oder GPIO einstellen. Nur für kurze Leitungen innerhalb des Geräts |
| J20 Druckplatine | Wannenstecker 2×5 | 1/3/8/10 GND, 2/9 SDA/SCL Abluft (gleicher I²C-Kanal wie Sensoranschluss 1 / J30), 4/7 SDA/SCL Zuluft (gleicher Kanal wie Sensoranschluss 3 / J32), 5/6 +3,3 V | I²C 3,3 V, Pull-ups und ESD-Dioden an J30/J32 (gleiche Netze), für die SDP810-Platine (Flachbandkabel 1:1) |
| J30–J34 Sensor 1–5 | Wannenstecker 2×3 | 1/6 GND, 2 SDA, 3/4 +5 V, 5 SCL | Je ein I²C-Kanal (TCA9548A), Signalpegel 3,3 V mit ESD-Dioden; +5 V für die Sensorplatine, die ihre 3,3 V selbst erzeugt. J34 ist ein Reserveanschluss |
| J13 12-V-Labornetzteil | Stiftleiste 1×2 | 1 +12 V, 2 GND | Eingang für ein Labornetzteil während der Entwicklung. Vorher die Lötbrücke JP1 auftrennen, um die 12-V-Versorgung der Platine abzutrennen |
| J14 UPDI | Stiftleiste 1×3 | 1 +3,3 V, 2 UPDI, 3 GND | Programmieren des AVR mit einem externen Programmer (normalerweise erledigt das der XIAO) |
| J16 Pufferzelle | JST SH 1,0 mm 2-polig, stehender SMD-Stecker JST BM02B-SRSS-TB (Gegenstecker: JST SHR-02V-S) | 1 GND, 2 + (mit „+“ markiert) | Offizielle RTC-Batterie des Raspberry Pi 5 (Panasonic ML-2020, SC1163); gleicher Stecker und gleiche Polung wie J5 „BAT“ am Raspberry Pi 5. Die Platine lädt sie nicht; sie betreibt nur die Uhr bei Stromausfall |
| J18 Pufferzelle (Alternative) | Molex PicoBlade 1,25 mm 2-polig, stehender THT-Stecker Molex 53047-0210 (Gegenstecker: Gehäuse Molex 51021-0200) | 1 GND, 2 + (mit „+“ markiert) | Für fertige CMOS-Zellen „CR2032 with cable and Molex 51021-0200 plug“ (z. B. AccuCell CMOS2032-2, 3 V 200 mAh, verkauft als Typ „51021-0200-B“). Wird vom Bestücker nicht bestückt, von Hand löten. Parallel zu J16: nur eine Zelle verwenden. **Die Polung solcher Kabel unterscheidet sich je nach Typ und ist nicht gegen die Molex-Zeichnung geprüft: vor dem Einstecken am Stecker messen.** Eine Seriendiode (D7) schützt die Uhr vor einer verpolten Zelle |
| SW1 Taster | Taster 6 × 6 mm | – | Kurz drücken: Neustart des AVR. 10 s halten: WLAN und Anmeldung des XIAO zurücksetzen. Beim Einschalten gedrückt halten: Werkseinstellungen (Einstellungen und Zeitprogramme auf Standard; beim nächsten Einschalten nochmals gedrückt: auch die Kalibrierung), wie der Reset-Taster des Original-Mainboards |

## Aderfarben und ursprüngliche Belegung (Pluggit-Anleitung)

Die Originalkabel stecken auf denselben Anschlüssen. Farben und Funktionen aus der Pluggit-Anleitung (Seiten 19–21,
Schaltplan Seite 28) und dem Lüfter-Datenblatt:

| Anschluss | Pin | Farbe | Ursprüngliche Belegung |
|---|---|---|---|
| J1 | 1 / 2 | braun / blau | L / N (Netz über den Türschalter), PE grün-gelb ans Gehäuse |
| J2 | 1, 2 / 5, 6 | braun / blau | L / N des Abluft- und Zuluftlüfters (PE grün-gelb) |
| J2 | 3, 4 / 7 | braun, weiß / blau | Bypassmotor (Belimo, 230 V, Auf/Zu-Ansteuerung): braun allein = auf (Sommer), braun + weiß = zu (Winter, weiß hat Vorrang), blau N. Board V4: siehe [bekannte Fehler](../hardware/README.md#bekannte-fehler-board-v4) |
| J3 | 1 / 4 | weiß / grün | potenzialfreier Ausgang (Eingangs- / Ausgangsseite): Vorheizregister ohne 0–10 V oder Solepumpe, EIN bei T1 unter 0…2 °C |
| J3 | 3 / 6 | braun / gelb | Störmeldeweiterleitung (Eingangs- / Ausgangsseite), schließt bei jeder Störung |
| J4 | 1, 5 / 2, 6 / 3, 7 / 4, 8 | weiß / gelb / rot / blau | Tacho / Steuerspannung / +10-V-Referenz / GND von Lüfter 1 (Abluft) und Lüfter 2 (Zuluft) |
| J8 | 1 | weiß | +12 V (Hygrostat in Stellung „befeuchten“) |
| J8 | 2 | braun | an +12 V → Stufe 1 (Stufenschalter, Hygrostat „befeuchten“) |
| J8 | 3 | grün | +12 V (gemeinsamer Kontakt eines Stufenschalters oder Hygrostaten) |
| J8 | 4 | gelb | an +12 V → Stufe 3 (Stufenschalter, Hygrostat „entfeuchten“) |
| J8 | 7 / 8 | blau / rot | externe Stufe über Spannung: 3 V = Stufe 1, 6 V = Stufe 2, 9 V = Stufe 3 (+ / −) |

Die Eingänge von J8 (Pins 2, 4, 7) liest der AVR als Analogeingänge; sie vertragen 12 V. Die Firmware wertet sie so
aus:

- **Pin 2 und Pin 4:** im Standard wie beim Original, Kontakt nach +12 V = Stufe 1 (Pin 2) bzw. Stufe 3 (Pin 4).
  Stattdessen wählbar als 0–10-V-Sensoreingang (Pin 2 CO₂, Pin 4 Feuchte) oder aus.
- **Pin 7:** externer Volumenstrom 0–10 V: 3 V = Stufe 1, 6 V = Stufe 2, 9 V = Stufe 3, dazwischen stufenlos; unter
  1,5 V keine Anforderung.

## Sensorplatinen

| Anschluss | Pins | Hinweise |
|---|---|---|
| Flachbandkabel (Lötpads, 6 Adern) | 1 GND, 2 SDA, 3/4 +5 V, 5 SCL, 6 GND | gleiche Reihenfolge wie die Sensoranschlüsse J30–J34, Kabel 1:1; direkt angelötet, Zugentlastung durch den Schlitz am Rand |
| SPS30 (JST ZH, 5-polig) | 1 VDD +5 V, 2 SDA, 3 SCL, 4 SEL (GND = I²C-Modus), 5 GND | Kabel des SPS30 |

I²C-Adressen auf jeder Platine: SHT45 0x44, SGP41 0x59, SCD41 0x62, SPS30 0x69. Jede Platine erzeugt ihre 3,3 V
selbst aus den 5 V des Anschlusses.

## Drucksensorplatine

| Anschluss | Pins | Hinweise |
|---|---|---|
| J1 (Wannenstecker 2×5) | wie J20 des Mainboards: 1/3/8/10 GND, 2/9 SDA/SCL Abluft (gleicher I²C-Kanal wie Sensoranschluss 1 / J30), 4/7 SDA/SCL Zuluft (gleicher Kanal wie Sensoranschluss 3 / J32), 5/6 +3,3 V | Flachbandkabel 1:1 zu J20 |
| SDP810 (×2) | 1 SCL, 2 VDD, 3 GND, 4 SDA | bedrahtet, Schläuche wie bei der Original-Druckplatine |
