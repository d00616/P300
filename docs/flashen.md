# Firmware zum ersten Mal auf den XIAO bringen

Ein neuer Seeed XIAO ESP32-C6 wird **einmal über USB-C** geflasht. Danach kommen Updates über die Weboberfläche
(„Updates“, signiert von GitHub). Die AVR-Firmware des Mainboards steckt im XIAO-Image; der XIAO programmiert den AVR
selbst über UPDI, sobald er auf dem Mainboard steckt. Gateway und Mainboard nutzen dasselbe Image.

Du brauchst die Datei **`p300-xiao-full.bin`** aus dem neuesten Release
(GitHub → Releases → Assets). Sie enthält Bootloader, Partitionstabelle, Firmware und Update-Firmware und wird an
Adresse **0x0** geschrieben.

> Flashe den XIAO **außerhalb des Geräts** am PC. Steckt er schon auf dem Mainboard, vorher das Gerät vom Netz trennen
> und den XIAO abziehen.

## Variante A: im Browser (ohne Installation)

Geht mit Chrome, Edge oder Opera auf dem Desktop (Web Serial), nicht mit Firefox oder Safari.

1. XIAO per USB-C-**Datenkabel** an den PC stecken.
2. https://espressif.github.io/esptool-js/ öffnen, Baudrate 921600, **Connect**, den Port des XIAO wählen
   (Linux: `ttyACM0`, Windows: `COM…`, macOS: `cu.usbmodem…`).
   - Erscheint kein Port oder bricht die Verbindung ab: **BOOT-Taste** des XIAO gedrückt halten, kurz **RESET**
     drücken (oder das Kabel neu einstecken), BOOT loslassen, nochmals verbinden.
3. Bei einem XIAO, der schon etwas anderes trug: **Erase Flash** (löscht alles, auch WLAN und Einstellungen).
4. Flash Address `0x0`, Datei `p300-xiao-full.bin` wählen, **Program**. Dauert etwa eine Minute.
5. Nach „Leaving…“ die RESET-Taste drücken oder das Kabel neu einstecken.

## Variante B: esptool auf der Kommandozeile

```sh
python3 -m pip install --user esptool                  # oder: Debian/Ubuntu apt install esptool
esptool.py --chip esp32c6 -p /dev/ttyACM0 erase_flash  # nur bei einem schon benutzten XIAO
esptool.py --chip esp32c6 -p /dev/ttyACM0 -b 921600 write_flash 0x0 p300-xiao-full.bin
```

Ab esptool 5 heißen die Befehle `esptool` und `erase-flash` / `write-flash`. Windows: `-p COM5`, macOS:
`-p /dev/cu.usbmodem…`. Findet esptool den XIAO nicht: BOOT halten, RESET drücken, BOOT loslassen.

## Variante C: aus den Quellen

Selbst bauen und mit `idf.py flash` schreiben, siehe [firmware/esp/README.md](../firmware/esp/README.md#bauen). Die
Update-Firmware wird dabei einmal getrennt geschrieben ([firmware/updater](../firmware/updater/README.md)). Ein selbst
gebautes Image ohne den öffentlichen Schlüssel des Projekts nimmt keine signierten Updates an.

## Erster Start

1. Der XIAO öffnet den Access Point `P300-xxxxxx` (ohne Passwort). Damit verbinden und http://192.168.4.1/ öffnen.
2. Admin-Token anlegen. Es wird einmal angezeigt: gut aufheben, es ist die Anmeldung für Weboberfläche und API.
3. WLAN wählen. Der XIAO startet neu und verbindet sich; dann `http://p300-xxxxxx.local/` öffnen (oder die Adresse
   aus dem Router). Der Einrichtungsassistent führt weiter.

Weiter mit der Verdrahtung: [Gateway](gateway.md) oder [Mainboard-Ersatz](mainboard.md) mit [Migration](migration.md).

## Wenn etwas nicht klappt

- **Kein Port sichtbar:** anderes USB-Kabel (viele sind reine Ladekabel), anderer USB-Anschluss; unter Linux muss
  der Benutzer in der Gruppe `dialout` sein.
- **Kein Access Point nach dem Flashen:** RESET drücken. Zeigt die LED nichts und kommt kein Access Point, noch
  einmal mit **Erase Flash** und dann `p300-xiao-full.bin` an `0x0` flashen.
- **Access Point weg, XIAO kennt ein altes WLAN:** Den Zugang setzt die Weboberfläche zurück; ohne Zugang hilft
  **Erase Flash** und neu flashen (Einstellungen sind dann weg; eine Sicherung lässt sich danach wieder einspielen).
