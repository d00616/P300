# P300-XIAO-Firmware (ESP-IDF)

Netzwerkseite der P300-Lüftung: Weboberfläche, REST-API mit Tokens, MQTT mit Home Assistant Discovery, versionierte
Sicherungen, signierte Updates. Die Steuerung des Geräts bleibt beim AVR auf dem P300-ESP32-Mainboard, im
Gateway-Modus beim Original-Mainboard. Kein ESPHome.

> **Stand:** baut, Host-Tests laufen durch; **noch nicht auf der Hardware getestet.**

## Betriebsarten (beim Start erkannt)

Ein Image für beide. Beim Start sucht der XIAO an seinen UPDI-Pins (D2/D3, `lib/updi.c`, ohne ihn zurückzusetzen)
nach einem AVR:

| Betriebsart | Hardware |
|---|---|
| **Mainboard** (AVR antwortet über UPDI) | XIAO auf dem P300-ESP32-Mainboard, Verbindung zum AVR (1 Mbit/s, [PROTOCOL.md](../avr/PROTOCOL.md)) |
| **Gateway** (kein AVR) | XIAO zwischen Fernbedienung und einem **Original**-Mainboard, zwei UARTs mit 4800 Baud, Verdrahtung in [docs/gateway.md](../../docs/gateway.md) |

Im Gateway-Modus liegt die Mainboard-Seite an D6 = GPIO16 (TX) und D7 = GPIO17 (RX), also an denselben Pins wie die
AVR-Verbindung auf dem neuen Mainboard und der Gateway-Test; die Fernbedienung an D8 = GPIO19 (TX) und D9 = GPIO20
(RX). Jede Datenleitung geht über 1 kΩ. D2/D3 (UPDI, Erkennung der Betriebsart) bleiben im Gateway-Modus offen
(`main/Kconfig.projbuild`).

Die UARTs werden erst nach der Erkennung eingerichtet, das Gateway treibt also nie die Pins, die an J17 herausgeführt
sind.

Beide Betriebsarten bieten dieselbe Weboberfläche, API und dieselben MQTT-Entitäten; das Gerät wird durch das
Registermodell des Originals beschrieben (`../lib/p300_regs.h`), im AVR-Modus mit `CMD_P300_READ` gelesen.

## Bauen

Mit dem Docker-Image von ESP-IDF (keine lokale Installation nötig), aus `firmware/esp`:

```sh
make -C ../avr                     # AVR firmware first: build/p300-avr.img is embedded
docker run --rm -v "$PWD/../..":/repo -w /repo/firmware/esp -u $(id -u):$(id -g) -e HOME=/tmp espressif/idf:v5.4.1 idf.py build
make -C test test                  # host tests (HA discovery, commands, update manifest)
```

Versionsnummer: `firmware/VERSION` (gilt für AVR und XIAO). Auf dem Release-Tag `vX.Y.Z` heißt die Firmware `X.Y.Z`,
sonst `X.Y.Z-<Commit>`, mit `+` bei nicht committeten Änderungen. Das Repo wird ganz in den Container gebunden, damit
der Build den Commit sieht.

Flashen über USB-C: `idf.py -p /dev/ttyACM0 flash monitor` (gleicher Container mit `--device /dev/ttyACM0`); das
schreibt Bootloader, Partitionstabelle und diese Firmware. Die Update-Firmware wird einmal per Offset geflasht, siehe
[../updater](../updater/README.md). Der Build warnt, dass das Image nicht in `ota_1` passt: Dieser Slot gehört der
Update-Firmware, die Warnung ist erwartet.
Anderer XIAO (z. B. ESP32-S3): `idf.py set-target esp32s3`, Pins in menuconfig.

Größe: 1,51 MB der 2,5-MB-Partition (mit Zigbee, 40 % frei).

## Aufbau

| Datei | |
|---|---|
| `main/app_main.c` | Startreihenfolge: zuerst das Gerät (die Fernbedienung bzw. der AVR muss früh Antworten bekommen) |
| `main/device.h`, `device.c`, `device_gateway.c`, `device_avr.c`, `device_common.c` | das Gerät, wie es Oberfläche, API und MQTT sehen; Erkennung der Betriebsart |
| `main/updi_port.c`, `../lib/updi.c`, `../lib/avr_image.c` | Flashen des AVR über UPDI |
| `main/maint.c` | Wartungszähler |
| `main/button.c` | BOOT-Taster: Zurücksetzen von Tokens und WLAN |
| `main/led.c` | Benutzer-LED: Schritte der Migration |
| `main/capture.c` | Mitschnitt der internen Werte eines Original-Mainboards (Gateway-Modus, SPIFFS) |
| `main/co2log.c` | CO₂-Kalibrierverlauf (SPIFFS); Basislinie und Regelung laufen im AVR |
| `main/ha.c` | Home Assistant Discovery, Zustands-JSON, Befehle (auf dem Host getestet) |
| `main/mqtt.c` | MQTT-Client |
| `main/store.c` | Sicherungsversionen (SPIFFS), Sicherungsdokument, Wiederherstellen |
| `main/update.c`, `update_manifest.c` | signierte Updates von GitHub, Update-Auftrag für die Update-Firmware (Manifest auf dem Host getestet) |
| `main/selftest.c` | Prüfung des Geräts nach einem Update, Rücknahme |
| `main/auth.c` | API-Tokens mit Berechtigungen |
| `main/settings.c` | Einstellungen des XIAO (NVS) |
| `main/net.c` | WLAN, Einrichtungs-Access-Point, Hostname / mDNS, NTP, Zeitzone |
| `main/web.c`, `cert.c`, `web/index.html` | Webserver, HTTPS-Zertifikat, Oberfläche |
| `components/p300lib` | `../lib`, gemeinsam mit dem AVR |
| `../tools/release.py`, `../tools/sign-release.sh` | Manifest, Signatur mit dem YubiKey, Prüfung |

## Erster Start: Einrichtungsassistent

Reihenfolge der Einrichtung, so gewählt, dass niemand anderes das Modul übernehmen kann:

1. Ein Modul ohne Token tritt nie einem Netzwerk bei. Es öffnet den Access Point `P300-xxxxxx` unter
   http://192.168.4.1/. Das erste Admin-Token lässt sich **nur** dort anlegen (`POST /api/setup` wird über das LAN
   abgelehnt); dazu muss also jemand am Gerät sein. Beim Umzug von einem anderen Modul stattdessen dessen
   Sicherungsdatei wiederherstellen (bringt WLAN, Einstellungen und Tokens mit).
2. Mit dem Token wird das WLAN eingestellt (Liste der Netze in Reichweite) und die Antenne gewählt: die auf dem XIAO
   oder eine externe an der U.FL-Buchse (nötig, wenn das Modul im Metallgehäuse des Geräts sitzt; Einstellung
   `antenna`, GPIOs des Umschalters in menuconfig). Das Modul startet neu und tritt dem Netz bei. Ab dann antwortet
   es unter `p300-xxxxxx.local` (mDNS) und meldet den Hostnamen `p300-xxxxxx` beim Router an.
3. Dort mit dem Token anmelden. Der Assistent geht weiter:
   - **HTTPS** mit der eigenen CA des Moduls (unten): CA-Zertifikat herunterladen, importieren, umschalten.
   - **Migration oder Neueinrichtung**, siehe [docs/migration.md](../../docs/migration.md). Im Gateway-Modus zeigt er
     die Verdrahtung und ob die Daten des Original-Mainboards gelesen und gespeichert sind. Im Mainboard-Modus zeigt
     er die übernommenen Einstellungen oder fragt sie ab (Gerätetyp, Luftmengen, Bypass-Temperaturen), mit dem
     Hinweis, dass sie zur Auslegung der Anlage gehören und die Fernbedienung ohne die Migration nicht nutzbar ist.
   - **Sensoren**: SDP810-Drucksensoren, Original-Druckplatine an J7, Uhr, Sensoren an den Ports J30–J34.
   - **Wartungszähler** einschalten, Raumfilter hinzufügen.
   - **E-Mail**: Störungen, Gerät antwortet nicht, Wartung fällig, regelmäßige Statusmail.
   - **Zigbee**: ein/aus und was veröffentlicht wird (unten).
   - Abschluss, wahlweise mit der ersten Kalibrierung.

Der Access Point hat kein Passwort, Token und WLAN-Passwort gehen also unverschlüsselt über diese wenigen Meter. Wer
in diesen Minuten in Funkreichweite ist, könnte sie mitlesen; richte das Gerät entsprechend ein, oder lege später über
HTTPS ein neues Token an und ändere das WLAN-Passwort.

Token oder Netz vergessen: den **BOOT-Taster des XIAO** im laufenden Betrieb (beide Betriebsarten) 10 s halten, bis
seine LED leuchtet, dann loslassen: Alle API-Tokens und das WLAN werden gelöscht (die LED blinkt), und das Modul
startet in den Einrichtungs-Access-Point. Sicherungsversionen, Mitschnitt und die übrigen Einstellungen bleiben; stelle
in der Einrichtung eine Sicherung wieder her, um die Tokens zurückzubekommen. Auf dem Mainboard macht SW1 dasselbe
(10 s). BOOT beim Einstecken gedrückt startet stattdessen den ROM-Download-Modus (Flashen über USB). Pins in
menuconfig (`P300_RESET_BUTTON_GPIO`, `P300_LED_GPIO`).

### Uhr des Originals (Gateway)

Mit NTP-Zeit vergleicht das Gateway Reg 2–4 (Wochentagsmaske, Stunde, Minute) des Originals und schreibt alle drei in
einer Anfrage (wie die Fernbedienung, `docs/modbus.md`), wenn die Uhr um mehr als eine Minute abweicht oder einen
anderen Wochentag zeigt: direkt nach dem nächsten Minutenwechsel, höchstens alle 10 min. Ein Nachlauf von Sekunden
bleibt stehen (nach dem Einschalten lag das Original 10 s zurück; es hat kein Sekundenregister). Das Original führt
seine Zeitprogramme und die wöchentliche Kalibrierung nach dieser Uhr aus; es hat kein batteriegepuffertes Datum.

### LED

Die Benutzer-LED des XIAO (neben der USB-C-Buchse, `main/led.c`) zeigt die Migration, sodass sich das Modul ohne
Weboberfläche umsetzen lässt:

| Betriebsart | LED | Bedeutung |
|---|---|---|
| Gateway, Einrichtungsassistent nicht abgeschlossen | kurzer Blitz alle 2 s | das Original-Mainboard antwortet nicht (Verdrahtung, Gerät aus) |
| | blinkt, 2 pro Sekunde | Original wird gelesen und die Sicherungsversion gespeichert: noch nicht ausschalten |
| | **an** | Daten des Originals gespeichert (auch nachdem das Gerät ausgeschaltet wurde): Der XIAO darf ausgeschaltet und auf das neue Mainboard umgesetzt werden |
| Mainboard | schnelles Blinken (5 pro Sekunde) | der Controller (AVR) wird geflasht oder die gespeicherten Einstellungen werden hineingeschrieben: nicht ausschalten |
| | 10 min an | Migration fertig: Die Einstellungen des Originals (oder der Sicherung) sind im Controller |
| | Doppelblitz alle 2 s | Flashen oder Wiederherstellen fehlgeschlagen, Einzelheiten in der Weboberfläche (bis zum nächsten Start) |
| beide | aus | Normalbetrieb; ein dauerhaftes Gateway bleibt dunkel, sobald der Assistent abgeschlossen ist |
| beide | an, solange BOOT gehalten wird, dann 3-mal Blinken | Zurücksetzen von Tokens und WLAN (oben) |

Im Gateway-Modus wird die Sicherungsversion alle 5 s geprüft, bis die Daten des Originals gespeichert sind (danach alle
30 s, wie im Mainboard-Modus). Eine Version wird auch dann geschrieben, wenn ältere existieren (z. B. von einem neuen
Mainboard, auf dem der XIAO vorher saß): `/store/state.bin` enthält Betriebsart und Einstellungs-CRC der neuesten
Version.

## API

Alle Aufrufe außer `/api/info` brauchen `Authorization: Bearer <token>`. Formular-Bodies, wenn nicht anders angegeben.

| Aufruf | Berechtigung | |
|---|---|---|
| `GET /api/info` | – | Name, Node-ID, Hostname, Firmware, Betriebsart, Stand von Einrichtung / Assistent, HTTPS, Zigbee eingebaut; im AVR-Betrieb `avr_fw`, `voc_kept` (VOC-Grundlinien, die der XIAO für einen Neustart des AVR hält) und `voc_restore` (ob sie nach dem letzten Neustart des AVR zurückgegeben wurden) |
| `POST /api/setup` | nur im Einrichtungs-Access-Point, solange kein Token existiert | legt das erste Admin-Token an |
| `GET /api/wifi/scan` | admin, Einrichtungs-Access-Point | Netze in Reichweite |
| `GET/POST /api/wizard` | admin | was der Assistent zeigt (gefundene Hardware, Einstellungen des Geräts, Sicherungen); `{"done":true}`, `{"rescan":true}`, `{"unit":{..}}`, `{"calibrate":true}`, `{"hours":n,"service_left_h":n}` (Betriebsstunden, z. B. vom Original nach einem Platinentausch; Service-Countdown optional) |
| `GET /api/ca.crt` | – | CA-Zertifikat des Moduls (bei eingeschaltetem HTTPS auch auf Port 80) |
| `GET/POST /api/tls` | admin | Stand von CA und Zertifikat; `{"https":true}`, `{"host_extra":"p300.fritz.box"}`, `{"new_ca":true}` |
| `GET /api/status` | read | Messwerte, Stufe 0–4, Zustand (gleiches JSON wie MQTT); `hr_supply` / `hr_extract`: Wärmerückgewinnung in % (null, außer die Lüfter laufen und T3 − T1 ≥ 8 K; bei einem intakten Gerät etwa gleich, beide niedrig: Bypass offen oder Wärmetauscher verdreht, weit auseinander: Leck zwischen den Luftströmen); `error_code`: Fehlernummer wie auf der Fernbedienung (0 keiner, 1–8 = Error 01–08; im AVR-Modus aus den Fehlerbits, im Gateway aus Reg 26); `calibration`: `none`, `ok`, `failed` oder z. B. `running: high point, regulating`, mit `cal_step` (1 Bypass, 2 Vorlauf, 3 Ruhe, 4 Punkt, 5 Regeln) und `cal_point` (0 oberer Punkt 50 Pa, 1 unterer Punkt 35 Pa) |
| `GET /api/sensors` | read | jeder gefundene Sensor mit Wert, Zustand (`ok`, `fault`, `wait`) und Einzelheiten: T1–T4, Druck (Gateway: Zählwerte des Originals, Block 2 alle 5 s gelesen; AVR: Quelle, SDP810, J7 mit Spannung und Nullpunkt), Lüfter-Tachos mit Frequenz, RTC, Sensorports J30–J34, CO₂; im AVR-Modus außerdem `fan_test` und `air`: je Ort (Außenluft, Zuluft, Abluft, Fortluft) der Port, Quelle und Wert des Messpunkts, NTC, SHT45 T/rF, CO₂, PM2,5, VOC/NOx-Rohwerte und das 24-h-Mittel von SHT45 − NTC; die Wärmebilanz mit NTC und mit SHT45; Chiptemperatur und freier Speicher von ESP32-C6 und AVR. Die Einstellungen `sensor_map` und `remote_view` (PROTOCOL.md, config 48/49) werden mit `POST /api/wizard {"unit":{…}}` geschrieben |
| `POST /api/fan_test` `enable=1&exhaust=0..100&supply=0..100` | admin | AVR-Modus: Lüfter von Hand (Ausgang in %), nur bei offenem Gehäuse; der AVR stoppt bei einem Druck über 8 Pa (Gehäuse geschlossen) und 10 min nach dem letzten Befehl; `enable=0` stoppt |
| `POST /api/bypass` `mode=auto\|open\|closed\|open_forced` | admin | AVR-Modus: Bypass-Modus bis zur Änderung oder zum Neustart. `open` nur mit T1 über T min (wie das Original), `open_forced` unabhängig davon (Warnung FAULT_BYPASS_OVERRIDE); eine Kalibrierung schließt ihn immer |
| `POST /api/beep` `count=1..20&on_ms=0..5000&off_ms=0..5000` | admin | AVR-Modus: Summer des Mainboards (Standard 1 × 200 ms) |
| `POST /api/avr/tap` `mode=ro` | admin | AVR-Modus: rein lesender Abgriff der AVR-Verbindung zur Diagnose. Antwortet `{"port":2323,"token":"…","accept_s":60}` und öffnet TCP-Port 2323 nur für die anfragende IPv4-Adresse; der Client sendet innerhalb von 5 s das Einmal-Token und `\n` und empfängt dann jeden Frame in beiden Richtungen (Befehle an den AVR und seine Meldungen) als Datensätze (`main/tap.h`). Eine Sitzung gleichzeitig, nichts erreicht den AVR. Decoder: `tools/avr_tap.py <host> [--quiet] [--raw file]` |
| `POST /api/level` `level=0..4` | control | 0 aus, 1 = 1F, 2–4 = Stufe 1–3 |
| `POST /api/set` `key=..&value=..` | control / config | dieselben Schlüssel wie bei MQTT: `summer=ON/OFF`, `calibrate=PRESS`, `bypass_tmax=20..30`, `bypass_tmin=10..20` (config) |
| `GET/POST /api/settings` | admin | JSON: name, tz, ntp, mqtt_uri, mqtt_user, mqtt_pass, ha_prefix, update_mode (0 aus, 1 melden, 2 automatisch), update_hour (0–23, 255 = vor der wöchentlichen Kalibrierung), allow_unsigned, update_frost (0 warten, 1 trotzdem installieren), antenna (0 auf dem Modul, 1 extern), https, wizard_done, host_extra, zigbee, zigbee_items, hours_wraps (0–15: Überläufe der 16-Bit-Betriebsstunden des Originals, je 65 536 h; im Gateway-Modus addiert und bei der Migration in den AVR übernommen; wird automatisch gezählt, solange das Modul läuft, eine Änderung verschiebt die Wartungszähler mit). Speichern startet neu |
| `GET /api/backup[?secrets=1]` | admin | aktuelle Sicherungsdatei |
| `POST /api/backup[?skip_cal=1][&no_cal=1]` (JSON) | admin, oder ohne Anmeldung, solange kein Token existiert | wiederherstellen, dann Neustart; `skip_cal`: ohne die Kalibrierdaten der Sicherung; `no_cal`: die Kalibrierung, die sonst auf eine Wiederherstellung des Geräteteils folgt, nicht starten (z. B. Gehäuse noch offen). Im JSON fehlende Abschnitte bleiben, wie sie sind, z. B. übernimmt nur `{"format":"p300-backup","version":1,"original":{...}}` die Daten des Original-Mainboards (Stunden, Einstellungen, Programme) |
| `GET /api/backups[?seq=n]` | admin | Liste der gespeicherten Versionen / eine Version |
| `GET /api/update` | read | installierte / neueste Version, Zustand |
| `POST /api/update/check`, `/install` | admin | |
| `POST /api/update/url` `url=..&sha256=..` | admin | ein eigenes Image von einer Adresse installieren (braucht „unsignierte Firmware erlauben“; SHA-256 optional) |
| `POST /api/cert` `cert=PEM&key=PEM` / `clear=1` | admin | hochgeladenes TLS-Zertifikat (z. B. von einem Server nach jeder ACME-Erneuerung übertragen) / zurück zur eigenen CA |
| `GET/POST /api/tokens` | admin | Liste; `name=..&scopes=..` (1 read, 2 control, 4 config, 8 admin); `delete=<slot>` |
| `POST /api/wifi` `ssid=..&password=..[&antenna=0|1]` | admin | |
| `POST /api/restart` | admin | |
| `GET /api/co2` | read | CO₂-Verlauf: Tageswerte (bis 400), Wochenwerte (bis 520), Kalibrierereignisse (bis 256), älteste zuerst; Feldnamen unter `format` |
| `GET /api/programs` | read | Uhr des Geräts (Wochentagsmaske, Stunde, Minute), die 20 Zeitprogramme `[level, days, start h, start m, end h, end m]` und `running` (Index des laufenden Programms, in der Weboberfläche farbig hinterlegt) |
| `POST /api/programs` | control | `n=0..19&level=1..3&days=1..127&start=HH:MM&end=HH:MM` oder `n=..&delete=1`; ein Schreibvorgang auf Reg 512+6n..517+6n |
| `GET /api/capture` | read | Mitschnitt der internen Werte des Original-Mainboards (Gateway-Modus): Zustand (`off`, `armed`, `running`), Zyklen, Bytes, Grund des letzten Stopps |
| `POST /api/capture` | admin | `start=1` mit `mask=<blocks>` (Bit i = gepackt 0x0400 + 12·i, Standard 0x347), `interval=<s>`, `minutes=<limit>`, `calibration=1` (auf die nächste Kalibrierung warten, 2 min danach stoppen); `stop=1`; `clear=1` |
| `GET /api/capture/log` | read | der Mitschnitt als Text im Format des alten Teensy-Logs (`# <date time>`, `# R <addr> 12: <bytes>`) |
| `GET /api/coredump` | admin | Absturzabbild der letzten Panic (ELF, Coredump-Partition; 404, wenn keins da ist): `esp-coredump info_corefile -t raw -c p300-coredump.elf p300-esp.elf` mit dem ELF desselben Builds. `POST erase=1` löscht es. Ein kurzer Eintrag (PC, RA, Ursache, Stack-Adressen) steht auch in `/api/info` `panic`; die Partitionstabelle muss dafür einmal über USB geflasht werden (Adresse 0x8000) |
| `POST /api/gateway_test` | admin | `enable=1`: Der XIAO startet im Gateway-Modus gegen den AVR neu (`CMD_GATEWAY_TEST`: Der AVR antwortet auf seiner Verbindung wie das Original-Mainboard; eine Fernbedienung kann an J17 D8 = TX / D9 = RX angeschlossen werden); `enable=0` startet zurück. Jeder Neustart des XIAO beendet den Test: Er setzt den AVR über UPDI zurück (Lüfter für die Startverzögerung aus). `/api/info` `gateway_test` |
| `POST /api/co2` | control / config | `frc=<ppm>` (0 = Außenluftwert der AVR-Einstellung) Wartungskalibrierung mit dem Modul in Außen-/Zuluft, `&port=0-4` der SCD41 an J30–J34 (Standard: der Regelsensor; Weboberfläche: „Wartung“, eine Schaltfläche je SCD41; die Lüfter bleiben auf der gewählten Stufe, 1F oder aus empfohlen), `abort=1` (control); `reset=1` Basislinie vergessen (config); `disable=<mask>` Automatikfunktionen des AVR zur Laufzeit aus (Bits wie config 44, 0 = alle wieder an; endet bei Verbindungsverlust), `flow=<m³/h>&minutes=<n>` Mindest-Abluftmenge, z. B. von Raumsensoren (`flow=0` löscht) (control) |

Beispiel: `curl -H "Authorization: Bearer $T" -d level=3 http://p300.local/api/level`

## Home Assistant (MQTT)

Den Broker in den Einstellungen setzen (z. B. `mqtt://homeassistant.local:1883` mit dem Mosquitto-Add-on); das Gerät
erscheint von selbst. Entitäten: Lüftung (Ventilator, 4 Stufen: 1F, 1, 2, 3), Stufenauswahl (Off/1F/1/2/3), T1–T4,
Luftmengen, Lüfterdrehzahlen, Zustand, Betriebsstunden, Service-Countdown, Bypass, Schalter Sommerbetrieb, Bypass
T max / T min, Kalibrier-Schaltfläche, Firmware-Update (Installation aus HA), CO₂ (korrigiert), CO₂ roh / Offset /
Basislinie (Diagnose), CO₂-Kalibrier-Schaltfläche (FRC gegen Außenluft, Modul in der Zuluft), CO₂-Quelle (l/h,
Diagnose). Topics: `<node>/state`, `<node>/availability`, `<node>/set/<key>`, `<node>/update`; `<node>` =
`p300_xxxxxx` aus der MAC.

## Wartungszähler

Standardmäßig aus; die Weboberfläche fragt einmal, ob sie eingeschaltet werden sollen. Gezählt in Betriebsstunden des
Geräts (`main/maint.c`): Gerätefilter, Außenluftansaugung, Wärmetauscher, Lüfterräder, Kondensatablauf, Temperatur-
und Drucksensoren, Kanalnetz, Lüfterlager und ein Zähler je Raumfilter (vom Nutzer hinzugefügt). Jeder hat ein
Intervall, „Erledigt“ startet ihn neu, und einen Link auf eine kurze Anleitung im Projekt-Wiki (`wiki/`,
veröffentlicht als GitHub-Wiki des Repositorys; Basis-URL in menuconfig). In Home Assistant: „Maintenance due“
(Problem-Sensor, Wartung fällig) und „Next maintenance“ (nächste Wartung). Teil der Sicherung.

API: `GET /api/maintenance` (read), `POST /api/maintenance` JSON (config):
`{"items":[{"id":"filter_supply","enabled":true,"interval_h":4000}]}`, `{"add_room":"Bath"}`, `{"remove":"room_1"}`,
`{"asked":true,"enable_all":true}`; `POST /api/maintenance/reset` `id=..` (control).

## CO₂

Basislinie, Korrektur und Bedarfsregelung laufen im AVR (`../avr/PROTOCOL.md`, „CO₂“); der XIAO spricht nie mit den
Sensoren. Er zeigt die Werte (`/api/status`, MQTT), startet die Wartungskalibrierung und hält den langen Verlauf in
`/store/co2.bin` (feste Größe etwa 21 KB: 400 Tage, 520 Wochen, 256 Ereignisse, CRC je Datensatz). Der Verlauf ist
nicht Teil der Sicherungsdatei; Home Assistant führt selbst Langzeitstatistiken der CO₂-Sensoren. Einstellungen des
AVR über `/api/wizard` `{"unit":{..}}`: `co2_baseline` (0/1), `co2_outdoor`, `co2_port`, `bypass_runtime_s`
(5–300 s je Fahrt), `startup_delay_s` (2–600 s: Lüfter nach dem Einschalten aus, 2 kurze Pieptöne, wenn sie
anlaufen).

## Benachrichtigungen

E-Mail über SMTP mit TLS (Port 465, implizites TLS; eingestellt in der Weboberfläche unter „Benachrichtigungen“, Teil der
Sicherung). Ereignisse: neue Störung des Geräts (keine Warnungen), keine Antwort vom Gerät für 10 min (und wenn es
wieder antwortet), Wartung fällig (mit den Anleitungslinks), Firmware-Probleme: ein Update, das die Prüfung des Geräts
zurückgenommen hat, oder ein AVR, der sich nicht flashen ließ. Diese Mails enthalten einen vorausgefüllten Link für ein
GitHub-Issue (Versionen, Betriebsart, Grund, keine persönlichen Daten); der Nutzer eröffnet das Issue mit seinem
eigenen Konto und kann dort Daten ergänzen. Auf dem Gerät ist kein Token gespeichert. Höchstens eine Mail je
Ereignisart alle 10 Minuten. Optional eine **regelmäßige Statusmail** (`on_report`, alle `report_days` Tage, Standard
30): Betriebsstunden, Filter-/Service-Countdown, Ergebnis der letzten Kalibrierung, wöchentliche Kalibrierung,
Störungen, fällige Wartungszähler und der nächste. API: `GET/POST /api/notify` (admin, JSON), `POST /api/notify/test`.

Der AVR allein kann nichts melden; Zähler, Alarme und Mails liegen auf dem XIAO.

## Sicherungen

- Eine neue Version wird geschrieben, sobald sich eine Einstellung ändert: die Einstellungs-CRC des Geräts
  (`msg_status.settings_crc` vom AVR, im Gateway-Modus die Einstellungsregister und Programme des Originals) oder eine
  Einstellung des XIAO. Nicht für Messwerte, Stunden oder Kalibrierung. Die letzten 2 Versionen bleiben erhalten
  (Entscheidung 17.11.2026); ältere Stände bewahrst du auf, indem du sie herunterlädst (Weboberfläche → „Sicherung“).
- **Formatversion** (`"version"`, `main/store.h`, derzeit 1): wird erhöht, wenn ein Eintrag seine Bedeutung ändert.
  Eine Wiederherstellung nimmt diese und ältere Versionen an und lehnt neuere ab.
- Inhalt: Firmware, Betriebsart, WLAN-Name (Passwort nur mit Geheimnissen), Einstellungen des XIAO, Token-Hashes
  (Tokens funktionieren auf einem neuen Modul weiter) und das Gerät: `avr` (alle Konfigurationswerte, Zeitprogramme,
  Stunden, Service-Countdown, Kalibrierdaten) und/oder `original` (Rohregister und Zeitprogramme einer
  Original-Platine).
- **Wiederherstellen** bringt WLAN, Einstellungen und Tokens zurück. Im AVR-Modus schreibt es außerdem die
  Einstellungen in den AVR und startet dann eine Kalibrierung: eine regelmäßige, wenn Kalibrierdaten
  (Filterreferenz) vorhanden sind, aus der Sicherung oder noch im AVR, sonst eine Erstkalibrierung. „Skip the
  calibration data“ (Kalibrierdaten überspringen, `POST /api/backup?skip_cal=1`) lässt die Kalibrierdaten der
  Sicherung weg, z. B. für ein anderes Gerät oder nach neuen Lüftern oder Filtern. Eine Sicherung nur mit
  `original`-Daten wird mit `lib/p300_import.c` wie bei der Migration importiert.
- **Neuer oder gelöschter AVR** (`MSG_INFO`-Flag `INFO_DEFAULTS`): Der XIAO stellt die neueste Version von selbst
  wieder her.
- Im Gateway-Modus schreibt eine Wiederherstellung nur das ins Original, was die Fernbedienung selbst ändern könnte:
  Grundluftmenge, Kamin, Bypass T max / T min, Standby-Stunden und die Zeitprogramme (aus den `original`-Daten oder
  aus `avr`-Daten zurückgerechnet: der Weg zurück von der neuen Platine, [docs/migration.md](../../docs/migration.md)).
- Nicht in der Sicherung: TLS-Schlüssel, Zigbee-Netzdaten (falls Zigbee später kommt, wird ein neues Modul neu
  gekoppelt).

## Updates

Der XIAO hat 4 MB Flash: einen Slot (2,5 MB) für diese Firmware und eine kleine **Update-Firmware**, die nur
herunterladen kann ([../updater](../updater/README.md), Vertrag [`../lib/update_job.h`](../lib/update_job.h)).

- **Releases** (`.github/workflows/release.yml`, Tag `vX.Y.Z`): AVR- und XIAO-Firmware, Update-Firmware, Manifest
  `p300-manifest.txt` + `.sig` (mit dem YubiKey signiert, siehe unten) und `p300-xiao-full.bin` für das erste
  Flashen ([docs/flashen.md](../../docs/flashen.md)).
- **Prüfen:** `https://github.com/<repo>/releases/latest/download/p300-manifest.txt` (Repo in menuconfig, Standard
  `d00616/P300`). Die Signatur (ECDSA P-256) prüft diese Firmware mit den eingebauten öffentlichen Schlüsseln
  (`main/update_key.pem`, einer je YubiKey).
- **Installieren:** Diese Firmware schreibt einen Update-Auftrag (Adresse, Größe und SHA-256 aus dem Manifest; Tag
  und Digest der laufenden Version) und startet in die Update-Firmware neu. Die lädt das Image, vergleicht die
  Prüfsumme und startet es. Weboberfläche, MQTT und Zigbee sind etwa eine Minute weg; die Lüftung läuft weiter.
- **Modi:** aus / melden (Weboberfläche, HA-Update-Entität) / automatisch installieren. Standardzeit: die Stunde vor
  der wöchentlichen Kalibrierung des Geräts, an deren Tag (Tag und Stunde werden in den Einstellungen gesetzt; Original
  im Gateway-Modus: Montag 10:00), oder eine feste Stunde täglich. Nie während einer Kalibrierung.
- **Prüfung nach einem Update** (`main/selftest.c`): Die neue Firmware ist auf Probe, bis sie bestanden hat.
  1. Grundprüfung, höchstens 5 min: Das Gerät antwortet 60 s am Stück mit gültigen Daten und das WLAN ist wieder
     verbunden. Das ist im Gateway-Modus und bei von Hand gestarteten Updates die ganze Prüfung.
  2. Kalibrierung (neues Mainboard, automatisches Update): Diese Firmware startet direkt nach der Grundprüfung eine
     regelmäßige Kalibrierung. Schlägt sie fehl, obwohl die letzte vor dem Update in Ordnung war, wird das Update
     zurückgenommen. Der AVR zählt sie als wöchentliche Kalibrierung dieses Tages.
  - **Frost:** Kann die Kalibrierung zum Update-Zeitpunkt nicht laufen (T4 unter 2 °C, T1 unter 0 °C,
    Frostschutzzyklus), entscheidet die Einstellung `update_frost`: auf das nächste Zeitfenster warten (Standard)
    oder trotzdem mit nur der Grundprüfung installieren.
- **Die Update-Firmware hat keine eigene WLAN-Einrichtung** (keinen Access Point): Sie nutzt das von dieser Firmware
  gespeicherte Netz. Ändert sich das Netz genau dann, wenn sie gebraucht wird, oder hatte sie nie eines, helfen nur das
  alte Netz oder Flashen über USB; Einzelheiten und Wiederherstellung in [../updater/README.md](../updater/README.md).
- **Rücknahme:** Die Update-Firmware lädt die vorherige Version erneut, und die fehlgeschlagene wird für automatische
  Updates gesperrt. „Installieren“ in der Weboberfläche lädt sie auf Wunsch erneut. Ohne Internet gibt es keinen Weg
  zurück, und keinen nach einer Version, die kein Release war (eigener Build).
- **AVR-Firmware:** Der AVR hat kein Netz und keinen eigenen Update-Weg. Er ist an die XIAO-Firmware gekoppelt: Das
  Image desselben Release ist eingebettet (`lib/avr_image.h`, 37 KB, von `tools/avrimg.py` aus der `.hex` erzeugt),
  und der AVR läuft immer genau damit, auch mit einem älteren nach einer Rücknahme oder einem bewussten Downgrade. Beim
  Start vergleicht der XIAO die CRC mit `msg_info.fw_crc`; ist der AVR leer oder läuft eine andere Firmware, flasht er
  ihn über UPDI (`lib/updi.c`, Ablauf aus Microchip pymcuprog). Gelöscht werden nur die Flash-Seiten des Images (kein
  Chip Erase), die Einstellungsseiten am Ende des Flash und das EEPROM mit Kalibrierung und Stunden bleiben also
  erhalten. Danach setzt der XIAO die Fuses `BOOTSIZE`/`CODESIZE`, die der AVR braucht, um seine Einstellungen in
  seinem Flash zu speichern; ein AVR mit dem richtigen Image, der `INFO_STORE_FUSES` meldet, bekommt nur die Fuses.
  Ein leerer AVR startet mit Standardwerten und meldet sie; der XIAO stellt dann seine neueste Sicherung wieder her.
  Stand in `/api/info` (`avr_fw`). Die Lüftung steht für die wenigen Sekunden des Programmierens.
- **Eigene Builds:** „Von einer Adresse installieren“ in der Weboberfläche (`POST
  /api/update/url` `url=..&sha256=..`), nachdem „unsignierte Firmware erlauben“ eingeschaltet wurde. Die Datei
  liefert ein beliebiger Webserver im Netz aus.

**Signaturschlüssel (Maintainer):** Die privaten Schlüssel liegen auf YubiKeys (PIV-Slot 9c, ECDSA P-256, auf dem
YubiKey erzeugt und nicht exportierbar). `main/update_key.pem` enthält die öffentlichen Schlüssel, je YubiKey einen;
die Firmware nimmt eine Signatur von jedem davon an. Geht ein YubiKey verloren, signieren die anderen weiter, und
sein Schlüssel wird mit dem nächsten Release aus `update_key.pem` entfernt.

```sh
python3 firmware/tools/release.py yubikey-pub --slot 9c >> firmware/esp/main/update_key.pem   # je YubiKey
```

**Release:** Tag `vX.Y.Z` pushen. Der Workflow baut alles und legt einen **Entwurf** ohne Signatur an (Entwürfe
sind nie „latest“, kein XIAO sieht ihn). Dann lokal mit einem eingesteckten YubiKey:

```sh
firmware/tools/sign-release.sh vX.Y.Z     # lädt das Manifest, signiert (PIN, Berührung), prüft, veröffentlicht
```

Ohne YubiKey geht es auch mit einer Schlüsseldatei (`release.py genkey`, `release.py sign --key`).

## HTTPS

- **Eigene CA (Standard).** Das Modul erzeugt eine EC-P-256-Zertifizierungsstelle; ihr Schlüssel verlässt das Modul
  nie. Das CA-Zertifikat trägt kritische Name Constraints: Es kann nur für `p300-xxxxxx.local`, `p300-xxxxxx` und
  einen optionalen weiteren Namen bürgen (`host_extra`, z. B. `p300-xxxxxx.fritz.box`), und für keine IP-Adresse.
  Wer es in einen Browser importiert, vertraut also nur diesem Modul. Download: `/api/ca.crt`, Fingerabdruck im
  Assistenten.
- Das Serverzertifikat stellt diese CA für **90 Tage** aus; das Modul erneuert es selbst, wenn weniger als 30 Tage
  übrig sind (stündlich geprüft, erneuert um 3 Uhr nachts mit einem Neustart des Moduls; die Lüftung läuft weiter).
  Ohne gestellte Uhr (kein NTP) wird es für 825 Tage ausgestellt und ersetzt, sobald die Zeit bekannt ist.
- Den Namen verwenden, nicht die IP-Adresse: IP-Adressen schließt die CA aus.
- Eine Änderung von `host_extra` braucht eine neue CA (`{"new_ca":true}`), die erneut importiert werden muss.
- Alternativ kann ein Server mit `POST /api/cert` ein Zertifikat übertragen; es wird so verwendet, wie es ist, und
  nicht erneuert.
- Port 80 leitet dann nur noch um (und liefert das CA-Zertifikat aus). Höchstens 3 TLS-Verbindungen gleichzeitig
  (Speicher).
- Noch nicht auf der Hardware getestet. Die Name Constraints wurden Byte für Byte gegen OpenSSL geprüft (erlaubte
  Namen werden verifiziert, andere Namen und IP-Adressen abgelehnt).

## Zigbee (optional)

Für den ESP32-C6 eingebaut (`CONFIG_P300_ZIGBEE`, `main/zigbee.c`), **aus, bis es im Assistenten oder in den
Einstellungen eingeschaltet wird**; dann tritt das Modul zusätzlich zum WLAN einem Zigbee-Netz als End Device bei (nie
als Router). **Kompiliert, nicht auf der Hardware getestet**, auch nicht das Nebeneinander mit WLAN auf dem einen
Funkteil. Was veröffentlicht wird, wählst du mit Kontrollkästchen (`zigbee_items`); eine Änderung der Auswahl ändert
die Endpunkte und braucht eine neue Kopplung. Getestet am 03.12.2026 im Gateway-Modus mit Home Assistant: tritt bei und
arbeitet neben dem WLAN (Endpunkte 1–8).
**Behoben 06.12.2026:** Nach einem Leave (oder einem Rejoin, der ohne Netz endete) suchte das Modul nie wieder; jetzt
startet es nach einem Leave das Steering neu, und ein Watchdog startet es, sobald das Modul 60 s ohne Suche außerhalb
eines Netzes war. 30 s nach jedem Beitritt meldet sich das Modul noch einmal an (Device_annce): Das Interview, das ZHA
direkt beim Beitritt startet, schlug fehl (Node_Desc_req nicht zugestellt), deshalb behielt ZHA eine alte
Endpunktliste. Diese Anmeldung brachte ZHA nicht zu einem neuen Interview (gleiche Kurzadresse); **„Reconfigure“ in
ZHA schon**: Danach waren die neuen Endpunkte 13–16 da (06.12.2026). Nach einer Änderung der Zigbee-Auswahl: das Gerät
in ZHA mit „Reconfigure“ neu konfigurieren, keine neue Kopplung nötig.
**Sensorplatinen (`main/zigbee.h`):** Die Sensoren einer Platine liegen an dem Ort, an dem sie sitzt (AVR-Einstellung
`sensor_map`), auf den Endpunkten 3–6 von T1–T4: Relative Humidity des SHT45 (`zigbee_items` Bit 3), Carbon Dioxide des
SCD41 (Bit 13; der Regelsensor sendet seinen korrigierten Wert), PM2.5 des SPS30 (Bit 14). Der VOC- und NOx-Index des
SGP41 (Sensirion-Gasindex) kommt als Analog Input auf den Endpunkten 30–33 / 34–37 (Bit 17, `ZB_ITEM_GAS`). Die
Temperatur auf 3–6 kommt aus der je Ort gewählten Quelle (Einstellung `zigbee_tsrc`). Welche Sensoren ein Ort hat, wird
einmal beim Start gelesen (bis zu 30 s Wartezeit auf den AVR); eine später hinzugefügte oder umgesetzte Platine braucht
einen Neustart des Moduls und „Reconfigure“ in ZHA. Bis 10.12.2026 lagen die Sensorplatinen auf den Endpunkten 20–24
(je Port J30–J34).
**Offen:** Eine Stufe, die an der Fernbedienung, in der Weboberfläche oder von einem Zeitprogramm gesetzt wird,
erreicht Home Assistant nur über das Reporting, das der Koordinator eingerichtet hat; für den Fan Mode geschah das am
03.12.2026 nicht. Explizite Reports (`report()` in `main/zigbee.c`) brachten den Stack nach „Reconfigure“ in ZHA zum
Absturz und sind vorerst abgeschaltet.
`/api/info` zeigt den Grund des Neustarts (`reset`, esp_reset_reason) und die letzte Marke davor (`crumb`,
`main/crumb.h`).

| Endpunkt | Cluster | Bedeutung | Stand |
|---|---|---|---|
| 1 | Fan Control | Fan Mode off / low / medium / high = aus / Stufe 1 / 2 / 3; zeigt „low“, solange 1F an ist | umgesetzt |
| 2 | On/Off | „1F“ (Feuchteschutz): an = Stufe 1F, aus = zurück auf die Stufe davor | umgesetzt |
| 3–6 | Temperature Measurement | T1 Außenluft, T2 Zuluft, T3 Abluft, T4 Fortluft; dazu Relative Humidity, Carbon Dioxide und PM2.5 der Platine an diesem Ort (oben) | umgesetzt |
| 7 | On/Off | Sommerbetrieb | umgesetzt |
| 8 | On/Off | Kalibrierung: Einschalten startet eine, zeigt an, solange sie läuft | umgesetzt |
| 9, 10 | Flow Measurement | Luftmenge Abluft / Zuluft (0,1 m³/h; der Wert des Geräts, Reg 20/21 beim Original) | umgesetzt, nicht getestet |
| 11, 12 | Analog Input | Lüfterdrehzahl Abluft / Zuluft (U/min, Engineering Unit 104, Attribut Description); eigenes Kontrollkästchen | umgesetzt, nicht getestet |
| 13, 14 | Analog Input | Wärmerückgewinnung zuluftseitig (T2 − T1)/(T3 − T1) / abluftseitig (T3 − T4)/(T3 − T1) in % (Engineering Unit 98); nur aktualisiert, solange die Lüfter laufen und T3 − T1 ≥ 8 K; eigenes Kontrollkästchen | umgesetzt, nicht getestet |
| 15 | Analog Input | Fehlercode wie auf der Fernbedienung: 0 keiner, 1–8 = Error 01–08 (Engineering Unit 95, keine Einheit); eigenes Kontrollkästchen | umgesetzt, nicht getestet |
| 16 | Analog Input | Kalibrierzustand: 0 keiner, 1 läuft, 2 ok, 3 fehlgeschlagen; mit dem Kontrollkästchen der Kalibrierung (Endpunkt 8) | umgesetzt, nicht getestet |
| 17 | On/Off | Bypass-Ziel: aus = kühlen, an = wärmen (`ZB_ITEM_BYPASS`, nur mit AVR) | umgesetzt, nicht getestet |
| 18, 19 | Analog Output | Bypass T max / T min (°C, Engineering Unit 62; `ZB_ITEM_BYPASS`, nur mit AVR) | umgesetzt, nicht getestet |
| 20–24 | – | unbenutzt (Sensorports bis 10.12.2026) | – |
| 25 | On/Off | Taupunktprüfung des Bypass (`ZB_ITEM_BYPASS`, nur mit AVR) | umgesetzt, nicht getestet |
| 26 | On/Off | Bedarfsbetrieb (Stufe 1–3 = Nacht- / Normal- / Lüftungsprofil; `ZB_ITEM_DEMAND`, nur mit AVR) | umgesetzt, nicht getestet |
| 27 | Analog Output | CO₂-Ziel (ppm, Engineering Unit 96; 0 = aus; setzt das Ziel zur Laufzeit; `ZB_ITEM_DEMAND`, nur mit AVR) | umgesetzt, nicht getestet |
| 28 | On/Off | „Home Assistant control“ (Steuerung durch Home Assistant): an = die gerade laufende Luftmenge halten, aus = das Gerät regelt selbst (`ZB_ITEM_HACTRL`, nur mit AVR) | umgesetzt, nicht getestet |
| 29 | Analog Output | Luftmenge der Home-Assistant-Steuerung (m³/h, Engineering Unit 135, 0–400): setzt die Luftmenge und schaltet 28 ein. Endet von selbst 2 min nach Verlust des Netzes; die Schutzfunktionen des AVR (Frost, 1F, Störungen) bleiben. Der Fan Mode zeigt die nächstliegende Stufe 1–3 (`ZB_ITEM_HACTRL`, nur mit AVR) | umgesetzt, nicht getestet |
| 30–33 | Analog Input | VOC-Index des SGP41 an T1–T4, nur wo eine Platine mit SGP41 sitzt (`ZB_ITEM_GAS`, nur mit AVR) | umgesetzt, nicht getestet |
| 34–37 | Analog Input | NOx-Index des SGP41 an T1–T4, nur wo eine Platine mit SGP41 sitzt (`ZB_ITEM_GAS`, nur mit AVR) | umgesetzt, nicht getestet |
| – | – | Kamin, Filterzustand / „Filter gewechselt“ | geplant; in der Oberfläche ausgegraut |

Endpunkt 28 war bis 12.12.2026 ein Dimmer (Level Control); dessen Stufenübergänge brachten den Stack zum Absturz.

Die Wahl eines Fan Mode, während 1F an ist, schaltet 1F aus. ZHA ordnet die Standard-Cluster selbst zu.
`GET /api/zigbee` (read): gebaut, eingeschaltet, beigetreten, Kanal, Auswahl, Debug, Kurzadresse, Zähler (`steer`
Netzsuchen, `joins`, `leaves`, `watchdog` vom Watchdog gestartete Suchen, `announce` Geräteanmeldungen), die letzten
16 Stack-Signale (`signals`: [Sekunden seit Start, Signaltyp, esp_err_t], neueste zuerst; 10 = Steering, 5 = erster
Start, 6 = Reboot/Rejoin, 3 = Leave), die letzten 12 Befehle vom Koordinator (`log`: Sekunden seit Start, Endpunkt,
Wert, ausgeführt). `POST /api/zigbee` (admin): `leave=1` verlässt das Netz und sucht erneut (Kopplung), mit Neustart
(seit 06.12.2026 nur mit `leave=1`, ein POST ohne Feld wird abgelehnt); `announce=1` sendet ein ZDO Device_annce,
worauf ZHA das Gerät neu interviewt (lernt neue Endpunkte); `debug=1` startet oder verlängert den Debug-Modus für
15 s, `debug=0` beendet ihn: Befehle werden nur aufgelistet, nicht ausgeführt, die echten Werte werden weiter
gemeldet. Die Weboberfläche (Einstellungen, Zigbee, „Namen und Befehle“) hält ihn an, solange ihr Dialog offen ist,
und zeigt die Endpunkte mit ihren aktuellen Werten und die Befehle, um die Entitäten im Koordinator zu benennen.

Mit Zigbee (End-Device-Bibliothek) ist das Image 1,51 MB groß. Die Storage-Partition wurde für die beiden
Zigbee-Partitionen um 24 KB verkleinert (`partitions.csv`).

## Offen

- UPDI-Flashen ist nur gegen ein simuliertes Gerät getestet (`lib/test`); erster Test auf der Hardware mit Vorsicht.
- E-Mail: nur implizites TLS (Port 465), kein STARTTLS (587).
- Die Wiederherstellung von Tokens/Einstellungen des XIAO ist je Abschnitt alles oder nichts; kein Zusammenführen.
- Tests auf der Hardware (zuerst Gateway): Einrichtungsassistent, eigene CA / HTTPS und mDNS sind auf einem Gerät
  ungetestet.
