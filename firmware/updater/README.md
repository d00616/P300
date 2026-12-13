# P300-Update-Firmware (XIAO)

Eine zweite, kleine Firmware auf dem XIAO, die nur herunterladen kann. Es gibt sie, weil der XIAO ESP32-C6 4 MB Flash
hat: Statt zweier voller Slots (laufende Firmware plus Reserve) gibt es einen Slot von 2,5 MB für die Hauptfirmware
und einen von 0,9 MB für diese hier. Vertrag zwischen beiden: [`../lib/update_job.h`](../lib/update_job.h).

| | |
|---|---|
| Hauptfirmware (`../esp`) | prüft das signierte Release-Manifest, schreibt den Update-Auftrag (Adresse, Größe, SHA-256 des neuen Images; Adresse und Digest des laufenden) und startet in die Update-Firmware neu |
| Update-Firmware (diese) | verbindet sich mit dem gespeicherten WLAN, lädt das Image nach `ota_0`, vergleicht Größe und Prüfsumme, startet es |
| Neue Hauptfirmware | ist auf Probe, bis ihre Prüfung des Geräts bestanden ist (`../esp/main/selftest.h`), bestätigt dann den Auftrag |
| Wenn sie scheitert oder abstürzt | lädt die Update-Firmware wieder die vorherige Version (über ihren Release-Tag, Inhalt über ihren Digest festgelegt) und vermerkt die fehlgeschlagene Version; die Hauptfirmware sperrt sie für automatische Updates |

- Keine Signaturprüfung und keine Zertifikatsprüfung hier drin: Der SHA-256 im Auftrag legt den Inhalt fest, und den
  Auftrag schreibt die Hauptfirmware, nachdem sie das signierte Manifest geprüft hat. In dieser Firmware läuft also
  nichts ab.
- Solange nichts geschrieben wurde, startet ein fehlgeschlagener Download (5 Versuche) einfach die unveränderte
  Hauptfirmware wieder, die den Fehler anzeigt. Sobald der Slot überschrieben wird, versucht es die Update-Firmware
  weiter, zuerst das neue Image, nach 10 Fehlschlägen das vorherige, alle 30 s, so lange wie nötig.
- Solange sie läuft, gibt es keine Weboberfläche, kein MQTT und kein Zigbee. Die Lüftung läuft weiter. Im
  Gateway-Modus werden die Bytes zwischen Fernbedienung und Original-Mainboard durchgereicht, die Fernbedienung
  funktioniert also weiter.
- **Antenne:** Der Auftrag enthält die Antenneneinstellung der Hauptfirmware (Antenne auf dem XIAO oder extern an der
  U.FL-Buchse) und die GPIOs des Umschalters; sie wird angewendet, bevor der Funk startet.
- **Stromausfall:** Im Normalbetrieb startet die Hauptfirmware, diese hier ist nicht beteiligt. Während eines Downloads
  startet diese Firmware erneut und macht weiter. In den ersten Minuten einer neuen Hauptfirmware (bevor sie sich
  selbst bestätigt hat) fällt der Bootloader auf diese Firmware zurück; sie erkennt, dass der Reset ein Stromausfall
  war, und startet die neue Firmware erneut, bis zu dreimal, statt das Update zurückzunehmen.
- **Keine eigene WLAN-Einrichtung, mit Absicht.** Diese Firmware hat keinen Access Point und keine Webseite. Sie
  verbindet sich mit dem Netz, das die Hauptfirmware gespeichert hat, und nutzt die im Auftrag genannte Antenne. Ein
  neuer XIAO startet immer zuerst die Hauptfirmware (Einrichtung dort); diese Firmware läuft nur, wenn die
  Hauptfirmware ihr einen Auftrag übergibt, und dann ist das Netz bekannt. Folgen:
  - Netz eine Weile weg (Router startet neu, außer Reichweite): Sie versucht es alle 30 s erneut und macht weiter,
    sobald das Netz wieder da ist. Nichts zu tun.
  - **Netz geändert, während diese Firmware gebraucht wird** (neuer Router, neues WLAN-Passwort, und die Hauptfirmware
    wird gerade ersetzt oder muss in diesem Moment wiederhergestellt werden): Sie kann sich nie verbinden. Entweder
    das alte Netz für die Zeit des Downloads zurückholen (gleicher Name und gleiches Passwort, z. B. als Gastnetz oder
    Handy-Hotspot), oder über USB flashen.
  - **Hauptfirmware beschädigt und nie ein Netz gespeichert** (z. B. ein unvollständiges erstes Flashen): über USB
    flashen.
  - Wiederherstellung über USB unter Erhalt von Einstellungen und Tokens: nur die beiden Firmwares und die
    Startinformation aus einem Release schreiben, `esptool.py --chip esp32c6 write_flash 0xf000 ota_data_initial.bin
    0x20000 p300-esp-xiao.bin 0x2A0000 p300-updater.bin`. Die Hauptfirmware startet dann mit den gespeicherten
    Einstellungen und ihrer WLAN-Seite.
  - `p300-xiao-full.bin` an Offset 0 geht auch, ist aber ein Block vom Bootloader bis zur Update-Firmware und
    **überschreibt die Einstellungen dazwischen** (WLAN, Tokens, Einstellungen des XIAO, Update-Auftrag): Das Modul
    startet wie ein neues mit dem Einrichtungs-Access-Point. Die gespeicherten Sicherungsversionen (Storage-Partition)
    überstehen beide Wege; stelle eine davon oder die heruntergeladene Sicherungsdatei in der Einrichtung wieder her.
  - Also: WLAN-Name oder -Passwort nicht ändern, während ein Update läuft, und das Netz in der Weboberfläche der
    Hauptfirmware („Zugang → WLAN“) ändern, solange das alte noch funktioniert.
- **Ohne Internet kein Weg zurück.** Die vorherige Version wird erneut heruntergeladen; sie wird nicht auf dem Gerät
  aufbewahrt.
- Eine laufende Version, die kein Release ist (eigener Build), lässt sich nicht erneut holen: Nach einer solchen
  Version gibt es keinen automatischen Weg zurück.

## Bauen und flashen

```sh
docker run --rm -v "$PWD/..":/fw -w /fw/updater -u $(id -u):$(id -g) -e HOME=/tmp espressif/idf:v5.4.1 idf.py build
```

Größe: 743 KB der 896-KB-Partition (14.11.2026, 19 % Reserve). Sie wird ohne Logtexte, Konsole und Access Point
gebaut; IPv6 und TLS 1.2 / 1.3 mit den üblichen Schlüsselaustauschverfahren bleiben drin, damit jeder gewöhnliche
HTTPS-Server als Quelle funktioniert. Was übrig bleibt, ist vor allem der WLAN-Stack (etwa 320 KB), TLS und der
IP-Stack. Fehler werden nicht geloggt, sondern im Update-Auftrag gespeichert und von der Hauptfirmware angezeigt. Sie
teilt Bootloader und Partitionstabelle mit der Hauptfirmware (`../esp/partitions.csv`). `idf.py flash` würde sie in
den Slot der Hauptfirmware schreiben, deshalb per Offset flashen:

```sh
esptool.py --chip esp32c6 write_flash 0x2A0000 build/p300-updater.bin
```

Ein Release enthält `p300-xiao-full.bin` (Bootloader, Partitionstabelle, Haupt- und Update-Firmware) für das erste
Flashen eines neuen XIAO an Offset 0 und die Einzeldateien (`p300-esp-xiao.bin`, `p300-updater.bin`,
`ota_data_initial.bin`, Bootloader, Partitionstabelle) zum Flashen, ohne die Einstellungen anzutasten.

**Nicht auf der Hardware getestet.** Insbesondere das Verhalten des Bootloaders nach einem fehlgeschlagenen Start der
Hauptfirmware (Rückfall auf diese Firmware) muss vor einem Release an einem Gerät ausprobiert werden.
