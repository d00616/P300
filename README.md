# P300 – offene Steuerung für die Pluggit Avent P300

WLAN, Home Assistant und eine eigene, offene Steuerung für das Lüftungsgerät **Pluggit Avent P300** mit
Wärmerückgewinnung. Das Projekt richtet sich an den deutschsprachigen Raum; die Dokumentation ist deutsch, Quellcode,
Kommentare und Platinenbeschriftung sind englisch.

> **Hobbyprojekt, kein Produkt.** Entworfen von einer Privatperson in ihrer Freizeit. Nichts davon ist von einem Labor
> geprüft oder zertifiziert; es erfüllt womöglich nicht die Normen, die für solche Geräte gelten (elektrische
> Sicherheit, EMV, Bauvorschriften), und besteht nicht automatisch eine Elektroprüfung. Aufbau, Prüfung und Einbau
> sind Sache einer Elektrofachkraft, die die Verantwortung für das Ergebnis übernimmt. Keine Gewährleistung, keine
> Haftung, kein Anspruch auf Unterstützung. Einzelheiten: [Sicherheit](#sicherheit).

![Weboberfläche: Übersicht mit Lüfterstufe, Messwerten, Wärmerückgewinnung und Zeitprogrammen](docs/images/screenshot-web.png)

*Weboberfläche am Mainboard-Ersatz mit Sensorplatinen. Der Screenshot zeigt die Funktionen der Mainboard-Variante; das
Gateway bietet dieselbe Oberfläche mit kleinerem Umfang, siehe [Funktionen](#funktionen).*

## Zwei Varianten

| | [Gateway](docs/gateway.md) | [Mainboard-Ersatz](docs/mainboard.md) |
|---|---|---|
| Was | ein Seeed XIAO ESP32-C6 zwischen Fernbedienung und **Original-Mainboard** | neues Mainboard **anstelle** des Originals, mit AVR-Steuerung und XIAO |
| Aufwand | XIAO, ein paar Steckkabel, 2–4 Widerstände; keine eigene Platine | Platine fertigen und bestücken lassen, Einbau durch eine Elektrofachkraft |
| Steuerung | bleibt beim Original | eigene Steuerung (AVR), läuft auch ohne WLAN |
| Rückweg | Kabel abziehen | Original-Mainboard wieder einsetzen ([migration.md](docs/migration.md)) |

**Fang mit dem Gateway an**, auch wenn du später das Mainboard tauschen willst: Nur das Gateway kann die Funkadresse
der Fernbedienung und die Grundeinstellungen deiner Anlage aus dem Original-Mainboard auslesen. Ohne diese Daten
lässt sich die **Fernbedienung am neuen Mainboard nicht in Betrieb nehmen**, und die Grundeinstellungen (Volumenströme,
Bypass-Temperaturen) müssen aus dem Inbetriebnahmeprotokoll oder vom Planer der Anlage kommen. Ist das Original-Mainboard
weg oder defekt, sind seine Daten verloren.

## Funktionen

Stand der Firmware 0.9.0. „Original“ heißt: Das macht weiterhin das Original-Mainboard, das Gateway zeigt oder bedient es nur.

| Funktion | Gateway | Mainboard |
|---|---|---|
| **Bedienung und Anbindung** | | |
| Weboberfläche mit Einrichtungsassistent, REST-API mit Tokens, HTTPS | ja | ja |
| MQTT mit Home Assistant Discovery | Werte und Bedienung des Originals | zusätzlich Sensoren, Bedarfsregelung, Bypass-Ziel, Volumenstrom |
| Zigbee (Endgerät, z. B. für ZHA), Endpunkte wählbar | Lüfterstufe, 1F, Temperaturen, Volumenstrom, Drehzahl, Wärmerückgewinnung, Nachtkühlung, Kalibrierung, Fehlercode | zusätzlich Sensorwerte, Bypass, Bedarfsregelung, Volumenstrom-Vorgabe |
| Original-Fernbedienung weiter benutzen | ja, Dauerbetrieb noch nicht erprobt | ja, nach der [Migration](docs/migration.md) |
| Betrieb ohne WLAN | ja, Original steuert | ja, AVR steuert allein |
| **Lüftung** | | |
| Stufen 0–3, 1F (Feuchteschutz), Nachtkühlung (Sommerbetrieb), 20 Zeitprogramme | ja (Original) | ja |
| Kalibrierung auf konstanten Volumenstrom, von Hand und wöchentlich | ja (Original) | ja, Wochentag und Stunde einstellbar |
| Volumenstrom stufenlos aus Home Assistant | nein | ja |
| Bedarfsregelung nach CO₂, Feuchte, VOC und NOx mit je einem Profil für Stufe 1–3 | nein | ja, mit Sensorplatinen; nach VOC ungetestet |
| Rauchschutz: Drosseln bei Rauch in der Außenluft | nein | ja, mit SGP41 an der Außenluft; beruht auf VOC, ungetestet |
| Bypass automatisch, T max / T min einstellbar | ja (Original) | ja |
| Bypass mit Ziel Kühlen oder Wärmen, Taupunktprüfung, Handbetrieb | nein | ja (Taupunktprüfung mit SHT45 an Außen- und Abluft) |
| Frostschutz, Abschaltung bei zu kalter Zuluft, Erkennung von Lüfterausfällen | ja (Original) | ja |
| **Messwerte** | | |
| T1–T4, Volumenstrom, Drehzahl, Druck, Betriebsstunden, Fehlercode | ja | ja |
| Wärmerückgewinnung in % | ja | ja |
| Sensorplatinen: Feuchte (SHT45), CO₂ (SCD41), VOC/NOx (SGP41), Feinstaub (SPS30, nur Anzeige) | nein | bis zu 5 Ports; VOC ungetestet, vermutlich gröber als erhofft |
| Druckmessung | Original-Druckplatine | Original-Druckplatine oder digital mit zwei SDP810 |
| **Anschlüsse** | | |
| J8: Hygrostat/3-Stufen-Schalter, 0–10-V-Vorgabe | ja (Original) | ja, zusätzlich 0–10-V-Sensoren für CO₂ und Feuchte und stufenlose Vorgabe |
| Vorheizregister | ja (Original) | ja, 0–10 V und Freigabekontakt, ungetestet |
| Alarmkontakt | ja (Original) | ja |
| **Wartung und Betrieb** | | |
| Uhr | Original-Uhr, über NTP gestellt | Echtzeituhr mit Pufferbatterie, über NTP gestellt |
| Wartungszähler, Benachrichtigung per E-Mail oder Webhook (z. B. ntfy) | ja | ja |
| Sicherung und Wiederherstellung der Einstellungen | ja | ja, einschließlich Kalibrierung |
| Mitschnitt der internen Werte des Originals | ja | nein |
| Firmware-Updates mit geprüfter Signatur | XIAO | XIAO und AVR |

## Kompatibilität

**Getestet nur an einer Avent P300** (Gerät des Autors) mit der Fernbedienungs-Software **03.08.01** und dem
Original-Mainboard DTH-0003-0804-05.

| Gerät / Elektronik | Stand |
|---|---|
| Avent P300, Fernbedienung 03.08.01 | getestet: Gateway und Mainboard |
| andere 3.x-Fernbedienungssoftware | wahrscheinlich, nicht getestet |
| Fernbedienung 02.00.03 und andere Generationen | **geht nicht**: anderes Protokoll, andere Fernbedienungen |
| P300N, P300D, P450 | erwartet (gleicher Verdrahtungsplan, Unterschiede nur in Parametern), nicht getestet |

**Wo steht die Version?** Auf dem Typenschild des Funkmoduls (Antenne) der Fernbedienung oder im Menü der
Fernbedienung unter den Softwareversionen.

Bei einer anderen Version:

- **Vergleiche alle Steckerbelegungen mit der Anleitung deines Geräts**, bevor du etwas einsteckst. Das Mainboard folgt
  dem Verdrahtungsplan der Betriebs- und Installationsanleitung mit Druckstand 09/2011 (Avent P300/P300N/P300D/P450,
  Verdrahtungsplan S. 28) und dem Original-Mainboard DTH-0003-0804-05, siehe [connectors.md](docs/connectors.md).
  Andere Mainboard-Generationen können andere Stecker, Belegungen und Pegel haben, auch an den Netzsteckern J1–J3.
- **Prüfe die Belegung des Fernbedienungs-Steckers** („COM“ am Original, J9 am neuen Mainboard) selbst, bevor du
  etwas anschließt: 12 V an Pin 1, TxD an Pin 3, RxD an Pin 5, GND an Pin 7.
- **Oder betreibe das Mainboard ohne Fernbedienung.** Es arbeitet allein (Stufe 2 nach dem Einschalten,
  Zeitprogramme mit der eigenen Uhr) und lässt sich über WLAN/Home Assistant bedienen.

## Stand

- **Gateway:** am Gerät des Autors für Migration und Mitschnitte benutzt; Dauerbetrieb mit Fernbedienung an den
  neuen Pins noch nicht erprobt.
- **Mainboard V4.0:** läuft im Gerät des Autors. **V4.1** ist die Fassung zum Bestellen: das Mainboard von V4.0 mit
  nur den Korrekturen aus dem Betrieb (J9, Bypass), neue Sensorknoten, SDP810-Träger mit korrigierten Löchern (siehe
  [hardware/README.md](hardware/README.md)). Fertigungsdaten vollständig und ohne DRC-Fehler, aber noch nicht gefertigt.
  Die Fertigungsdaten von V4.0 liegen unter `hardware/archive/v4.0`.
- Alles gilt als experimentell, bis ein getestetes Release angekündigt ist.

Frühere Versionen dieses Projekts (eine USB-/Teensy-Zusatzplatine für das Original-Mainboard) liegen in den Branches
`V2` und `V1` und in den Tags `v2.x`.

## Dokumentation

- [Firmware zum ersten Mal flashen](docs/flashen.md): im Browser, mit esptool oder aus den Quellen.
- [Gateway](docs/gateway.md): Funktionsweise, Verdrahtung mit Schaltplan, Mitschnitt, erste Schritte.
- [Mainboard-Ersatz](docs/mainboard.md): Funktionen, Platinen, Beschaffung.
- [Anschlüsse](docs/connectors.md): Belegung, Pegel, Schutz und Leistungsbudget aller Stecker des Mainboards.
- [Umzug zwischen Original und neuem Mainboard](docs/migration.md): in beide Richtungen, mit dem XIAO als Gateway.
- [Protokoll der Fernbedienung (Modbus RTU)](docs/modbus.md) (englisch): Registerbelegung des Originals und was das
  neue Mainboard liefert.
- Hardware: [hardware/README.md](hardware/README.md), Bestellung [hardware/ORDERING.md](hardware/ORDERING.md),
  Einkauf [hardware/SHOPPING.md](hardware/SHOPPING.md).
- Firmware: [XIAO](firmware/esp/README.md), [AVR](firmware/avr/README.md), [Update-Firmware](firmware/updater/README.md),
  gemeinsame Bibliothek `firmware/lib`; Wartungsanleitungen im [Wiki](wiki/Maintenance.md).

## Sicherheit

> **Gefahr: Netzspannung (230 V).** Auch zum Anschließen des Gateways wird das Gerät geöffnet. Auf dem neuen
> Mainboard führen Sicherung, Relais, Netzteil und die Stecker J1–J3 Netzspannung. Berührung kann tödlich sein.

- **Prüfung, Einbau, Anschluss und Inbetriebnahme des Mainboards nur durch eine Elektrofachkraft**, die die geltenden
  Vorschriften kennt.
- **Vor jeder Arbeit das Gerät vom Netz trennen** (Netzstecker ziehen oder Leitungsschutzschalter aus und sichern)
  und Spannungsfreiheit prüfen. **Der Schalter am Gehäuse (Türkontakt) trennt nicht unbedingt allpolig; Teile des
  Geräts können im ausgeschalteten Zustand unter Spannung stehen.**
- **Die fertige Platine und das Gerät prüfst du selbst**, bevor du es in Betrieb nimmst (z. B.
  Isolationswiderstand, Durchgang des Schutzleiters, Funktionsprüfung nach den geltenden Normen, in Deutschland
  DIN VDE 0701-0702). L gegen N nicht mit 500 V prüfen: Die Varistoren leiten ab etwa 430 V DC.
- **Unter das Mainboard gehört eine Isolierfolie auf das Trägerblech.** Die Lötseite führt Netzspannung, Blech und
  Metall-Abstandshalter liegen auf Schutzleiter, dazwischen sind nur etwa 10 mm. Nimm eine schwer entflammbare
  Isolierfolie (UL 94 V-0, 0,25–0,5 mm, z. B. Formex GK oder Makrofol), auf den Platinenumriss zugeschnitten, mit
  Löchern für die Abstandshalter, und kürze die Lötbeinchen, damit sie die Folie nicht durchstechen. Das
  Originalgerät hat keine solche Folie. Statt der Folie eignet sich auch Trafopapier aus Aramid (z. B. Nomex 410,
  0,76 mm); gewöhnliches Papier oder Pappe nicht. Betreibe die Platine nicht ohne eine dieser Isolierungen.
- Selbst gebaute oder veränderte elektrische Geräte können Gewährleistung, Zulassung und CE-Kennzeichnung des
  Lüftungsgeräts kosten. Wer die Platine baut und einbaut, ist für die Sicherheit des Ergebnisses verantwortlich, auch
  gegenüber der Gebäudeversicherung und, wenn eine Feuerstätte im Spiel ist, dem Schornsteinfeger.
- **Keine Gewährleistung, keine Haftung.** Privates Hobbyprojekt, als Open Source veröffentlicht. Nachbau und Nutzung
  auf eigenes Risiko. Der Entwurf ist sorgfältig geprüft (Abstände, Trennstrecken, Design-Rule-Checks), aber **von
  niemandem getestet oder zertifiziert**: keine Typprüfung, keine EMV-Messung, keine Zulassung.
- Die Lüftung eines Gebäudes ist Teil seiner Planung (Feuchte, Brandschutz, Verbrennungsluft). Falsche Einstellungen
  können Schäden verursachen. Übernimm die Grundeinstellungen aus deinem Original-Mainboard (zuerst das Gateway) oder
  vom Planer der Anlage.
- Die Firmware enthält nur Betriebsarten, die auch das Original hat. Eine Anheizhilfe (Abluft aus, Zuluft an) liegt
  als Option im Quelltext, ist in den veröffentlichten Builds aber nicht enthalten. Wer sie einbaut
  (`make KINDLE=1`, `idf.py -DP300_KINDLE=1 build`), setzt dabei den Frostschutz und die Abschaltung bei zu kalter
  Zuluft aus und ist für die Prüfung dieses Betriebs selbst verantwortlich, mit einer Feuerstätte zusammen mit dem
  Schornsteinfeger.

## Lizenz

- Hardware: [CERN Open Hardware Licence Version 2 – Strongly Reciprocal (CERN-OHL-S-2.0)](https://ohwr.org/cern_ohl_s_v2.txt)
- Software und Firmware: [GNU General Public License v3.0 (GPL-3.0)](https://www.gnu.org/licenses/gpl-3.0.html)

Pluggit und Avent sind Marken ihrer jeweiligen Inhaber. Dieses Projekt steht in keiner Verbindung zu Pluggit und
wird von Pluggit nicht unterstützt.
