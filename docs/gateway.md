# Gateway: XIAO am Original-Mainboard

Ein Seeed XIAO ESP32-C6 wird zwischen das Funkmodul der Fernbedienung und das **Original-Mainboard** geschaltet. Die
Anlage läuft weiter mit ihrer Original-Steuerung, die Fernbedienung funktioniert weiter, und der XIAO ergänzt WLAN,
Weboberfläche, API, MQTT/Home Assistant und optional Zigbee. Außer dem XIAO brauchst du nur ein paar Steckkabel und
zwei bis vier Widerstände; eine eigene Platine gibt es nicht.

Das Gateway ist außerdem der **erste Schritt jeder Migration** auf das neue Mainboard: Nur so lassen sich die
Funkadresse der Fernbedienung und die Grundeinstellungen der Anlage auslesen ([migration.md](migration.md)). Dafür
reicht die Verdrahtung zum Auslesen, die Fernbedienung muss dabei nicht angeschlossen sein.

> **Stand:** Am Gerät des Autors für die Migration und für Mitschnitte der Original-Steuerung benutzt. Der
> Dauerbetrieb mit Fernbedienung und die Pins D6–D9 (seit 12.12.2026) sind noch nicht am Gerät erprobt. Vor dem
> Öffnen das Gerät vom Netz trennen (siehe Sicherheitshinweise im [README](../README.md#sicherheit)).

## Funktionsweise

```
Funkmodul der            XIAO ESP32-C6                Original-Mainboard
Fernbedienung   <-->  D8/D9 (Slave)   D6/D7 (Master)  <-->  Stecker COM
```

- Der XIAO ist der einzige Master gegenüber dem Mainboard: Er liest jede Sekunde Reg 0–47 und jede Minute die
  Zeitprogramme. Es gibt keine Kollisionen auf dem Bus (das Problem eines einfachen Durchreich-Proxys).
- Die Fernbedienung bekommt ihre Antworten aus der Registerkopie des XIAO. Schreibzugriffe der Fernbedienung (Stufe,
  Uhrzeit, Programme, Einstellungen) gibt er sofort an das Mainboard weiter und reicht dessen Antwort zurück.
- Antwortet das Mainboard 5 s lang nicht (Gerät aus, Neustart), antwortet der XIAO der Fernbedienung auch nicht; sie
  zeigt dann ihren üblichen Fehler.
- Der XIAO schreibt nie Reg 12 und Reg 47 (sie setzen das Original zurück bzw. starten seinen Werkstest).
- Mit NTP-Zeit stellt der XIAO die Uhr des Originals.

Protokoll-Details: [modbus.md](modbus.md) (englisch).

## Was das Gateway kann

| Funktion | Gateway |
|---|---|
| Weboberfläche, REST-API, MQTT mit Home Assistant Discovery, Zigbee (Teil der Endpunkte) | ja |
| Stufe 0–3 und 1F, Sommerbetrieb, Kalibrierung starten, Zeitprogramme bearbeiten | ja |
| Messwerte des Originals: T1–T4, Volumenstrom, Drehzahl, Druckzähler, Fehlercode | ja |
| Uhr des Originals über NTP stellen | ja |
| Sicherung der Einstellungen, Funkadresse und Zeitprogramme (für die Migration) | ja |
| Mitschnitt der internen Werte des Originals | ja |
| Wartungszähler, Benachrichtigungen (E-Mail), Firmware-Updates | ja |
| Fernbedienung weiter benutzen | ja, mit der Verdrahtung für den Dauerbetrieb |
| Vorheizregister, Alarmkontakt, J8 (Hygrostat, 0–10 V) | wie beim Original, das Original steuert sie |
| Sensorplatinen (Feuchte, CO₂, Feinstaub, VOC/NOx), Bedarfsregelung | nein, nur mit dem neuen Mainboard |
| Volumenstrom stufenlos aus Home Assistant | nein, nur Stufen |

## Verdrahtung

Die Fernbedienung hängt mit einem Flachbandkabel (2 × 4 Pins, 1:1) am Stecker „COM“ des Original-Mainboards. Benutzt
wird nur eine Reihe:

| Pin | Signal am Stecker COM des Mainboards |
|---|---|
| 1 | +12 V |
| 3 | TxD, Mainboard → Funkmodul |
| 5 | RxD, Funkmodul → Mainboard |
| 7 | GND |
| 2, 4, 6, 8 | nicht benutzt |

Am XIAO liegen immer dieselben Pins wie auf dem neuen Mainboard (dort sind D6/D7 die Verbindung zum AVR, D8/D9 der
Gateway-Test): Richtung Mainboard **D6** (GPIO16, TX) und **D7** (GPIO17, RX), Richtung Fernbedienung **D8** (GPIO19,
TX) und **D9** (GPIO20, RX). Jede Datenleitung läuft über **1 kΩ**. D0–D5 und D10 bleiben frei.

### Nur auslesen (Migration)

Das Flachbandkabel des Funkmoduls vom Stecker COM abziehen und drei Buchse-Buchse-Steckkabel auf die Stifte 3, 5 und 7
stecken; in die Kabel zu D6 und D7 je einen 1-kΩ-Widerstand einfügen. Pin 1 (+12 V) bleibt offen, das Funkmodul
bleibt abgesteckt. Der Assistent der Weboberfläche zeigt dieselbe Zeichnung.

![Verdrahtung zum Auslesen: COM-Pins 3, 5, 7 an den XIAO](images/gateway-wiring.svg)

| COM-Pin | an | Hinweis |
|---|---|---|
| 3 (TxD des Mainboards) | 1 kΩ → XIAO **D7** (RX) | der XIAO liest das Mainboard |
| 5 (RxD des Mainboards) | 1 kΩ → XIAO **D6** (TX) | der XIAO schreibt an das Mainboard |
| 7 (GND) | XIAO **GND** | gemeinsame Masse |
| 1 (+12 V) | offen | |

### Dauerbetrieb mit Fernbedienung

Zusätzlich wird das Flachbandkabel des Funkmoduls angeschlossen, z. B. über eine 2×4-Stiftleiste auf Lochraster:
COM 1 (+12 V) und COM 7 (GND) gehen direkt zu Pin 1 und 7 des Funkmodul-Kabels (Versorgung des Funkmoduls), XIAO
**D8** über 1 kΩ an dessen Pin 3, XIAO **D9** über 1 kΩ an dessen Pin 5.

![Schaltplan Gateway im Dauerbetrieb: Original-Mainboard, XIAO und Funkmodul](images/gateway-permanent.svg)

| von | an | Hinweis |
|---|---|---|
| COM 1 (+12 V) | Funkmodul Pin 1 | Versorgung des Funkmoduls, nicht an den XIAO |
| COM 7 (GND) | Funkmodul Pin 7 und XIAO GND | |
| COM 3 (TxD Mainboard) | 1 kΩ → XIAO D7 (RX) | |
| COM 5 (RxD Mainboard) | 1 kΩ → XIAO D6 (TX) | |
| XIAO D8 (TX) | 1 kΩ → Funkmodul Pin 3 (RxD) | |
| XIAO D9 (RX) | 1 kΩ → Funkmodul Pin 5 (TxD) | |

### Hinweise

- **Keine weiteren Widerstände nötig.** Die Firmware schaltet als Erstes den internen Pull-up an D6 ein
  (`app_main.c`), danach halten die UARTs ihre Sendeleitungen selbst auf Ruhepegel; die Empfangsleitungen D7 und D9
  haben interne Pull-ups für den Fall, dass die Gegenseite aus ist (`device_gateway.c`). Während des ROM-Bootloaders
  (einige 100 ms nach dem Einschalten) gibt der ESP32-C6 seine Startmeldung auf D6 aus (UART0, 115 200 Bd). Das
  Original liest mit 4800 Bd; solche Bytes fallen durch die CRC-Prüfung von Modbus RTU und werden verworfen.
- **Moduserkennung:** Beim Start sucht der XIAO über UPDI an D2/D3 nach dem AVR des neuen Mainboards. Am Original
  bleiben D2/D3 frei, kein AVR antwortet, und die Firmware startet als Gateway.
- Die **1-kΩ-Widerstände** begrenzen den Strom in die Schutzdioden, wenn eine Seite versorgt ist und die andere nicht
  (wie auf dem neuen Mainboard).
- **Pegel:** Der Bus arbeitet mit 3,3-V-kompatiblen Pegeln; der frühere Teensy-3.0-Adapter (3,3 V) lief direkt daran,
  vom Autor gemessen. Miss vor dem Anschließen den Ruhepegel an COM Pin 3 gegen Pin 7: Er darf 3,6 V nicht
  überschreiten, der ESP32 ist **nicht** 5-V-tolerant.
- **Versorgung des XIAO:** USB-C (Netzteil oder PC). Die 12 V des Mainboards gehen nicht an den XIAO.
- **LED des XIAO:** kurzes Blitzen alle 2 s = das Original antwortet nicht, Blinken = liest, **an = Daten
  gespeichert**: Der XIAO darf dann ausgeschaltet und auf das neue Mainboard gesteckt werden
  ([LED](../firmware/esp/README.md#led)).
- Die Pins lassen sich in der Firmware-Konfiguration ändern (menuconfig → P300).

## Mitschnitt der internen Werte des Originals

Bevor das Original-Mainboard ausgebaut wird, lässt sich sein Verhalten aufzeichnen: Sollwerte der Lüfter,
Rohdrücke, Integratoren, Soll- und Istdrehzahlen, Zustand des Ablaufs (Bedeutung in [modbus.md](modbus.md)). Das
Gateway liest sie so, wie die Fernbedienung Reg 0–47 liest: Funktion 0x03, gepackte Adressen 0x0400 + 12·i, **nie
mehr als 12 Register je Anfrage** (eine Anfrage über 60 Register überschrieb RAM des Originals). Geschrieben wird
nichts.

Weboberfläche, Reiter „Sicherung“, „Mitschnitt des Original-Mainboards“, oder `POST /api/capture`:

- **Blöcke:** Bit i liest gepackt 0x0400 + 12·i (Bytes 24·i bis 24·i + 23). Voreinstellung 0x347: Reg 0–47,
  Sollwerte und Drücke (Bytes 0x3A–0x3D), Integratoren, Soll-/Istdrehzahlen und Zustand. 0xFFFF liest den ganzen
  Variablenbereich.
- **Start** sofort oder **scharf für die nächste Kalibrierung** (mit der Fernbedienung starten oder die wöchentliche
  am Montag 10:00 abwarten): Der Mitschnitt beginnt mit Reg 26 = 0x06/0x07 und endet 2 min danach.
- Gespeichert im Modul (bis 200 KB, etwa 20 min bei 1 s mit den voreingestellten Blöcken), bleibt über einen
  Neustart erhalten.
- **Herunterladen** als Text im Format des früheren Teensy-Logs: `# <Datum Uhrzeit>` vor jedem Zyklus, dann
  `# R <Adresse> 12: <24 Bytes hex>` je Block. Ohne NTP-Zeit ist das Datum 1970-01-01 und die Uhrzeit zählt ab dem
  Start des Moduls.

## Firmware

Das Gateway ist eine Betriebsart der normalen XIAO-Firmware ([firmware/esp](../firmware/esp/README.md)). Einmal
über USB-C flashen ([flashen.md](flashen.md): fertige Datei aus dem Release, im Browser), danach:

1. Ein neuer XIAO öffnet den Access Point `P300-xxxxxx`. Verbinden und http://192.168.4.1/ öffnen.
2. Admin-Token anlegen (wird einmal angezeigt, gut aufheben: Es ist die Anmeldung für Weboberfläche und API).
3. WLAN wählen; der XIAO startet neu und verbindet sich. `http://p300-xxxxxx.local/` öffnen, anmelden, der
   Einrichtungsassistent führt weiter (HTTPS, Migration, Wartungszähler, E-Mail).

Die Weboberfläche zeigt die Werte der Anlage und stellt die Stufe (0 aus, 1 = 1F, 2–4 = Stufe 1–3). „Sicherung
herunterladen“ sichert Register und Zeitprogramme des Originals; wird später das neue Mainboard eingebaut, übernimmt der
XIAO sie dorthin ([migration.md](migration.md)).
