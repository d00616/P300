# Mainboard-Ersatz

Ein Ersatz für das Original-Mainboard (DTH-0003-0804-05) der Pluggit Avent P300 und eng verwandter Modelle (P300N,
P300D und wahrscheinlich P450: gleiche Anleitung, gleicher Verdrahtungsplan, gleiche Lüfter). Es übernimmt alles,
was das Original macht: Lüftersteuerung, Bypass, Frostschutz, Vorheizregister-Ausgang, Alarmkontakt und den Anschluss
der Original-Fernbedienung. Dazu kommen WLAN, eine Echtzeituhr und optionale Sensorplatinen für Feuchte, CO₂,
Feinstaub und Luftqualität.

![Mainboard V4.1 (Rendering)](images/3d-mainboard.png)

> **Vorher das [Gateway](gateway.md):** Nur damit lassen sich Funkadresse der Fernbedienung und Grundeinstellungen
> aus dem Original-Mainboard übernehmen ([migration.md](migration.md)). Sicherheitshinweise: [README](../README.md#sicherheit).

## Funktionen

### Grundfunktionen (wie das Original)

- Konstant-Volumenstrom-Regelung mit Kalibrierung, drei Lüfterstufen, Erkennung von Lüfterausfällen.
- Sommer-Bypass (in der Hardware verriegelt: beide Motoradern können nie gleichzeitig Spannung führen).
- Frostschutz des Wärmetauschers, Abschaltung bei zu kalter Zuluft.
- Vorheizregister-Ausgang: 0–10 V und ein potentialfreier Freigabekontakt (Regelung ungetestet).
- **Alarmkontakt** (J3 Pin 3/6, 230 V max. 5 A) wie die Original-„Alarmweiterleitung“: schließt bei jeder Störung.
- Stecker für die Original-Fernbedienung (J9) mit ihren Funktionen wie am Original: Stufen 0–3 und 1F
  (Feuchteschutz), 2-Stunden-Standby, 20 Wochenprogramme (gespeichert und ausgeführt auf dem Mainboard),
  Sommerbetrieb, Bypass-Temperaturen, Feuerstätten-Einstellung, Uhr, Kalibrierung (siehe [modbus.md](modbus.md)).
- J8 wie am Original: Hygrostat oder 3-Stufen-Schalter an Pin 2/4 (Stufe 1/3), externe Stufe über 0–10 V an Pin 7
  (3 V Stufe 1, 6 V Stufe 2, 9 V Stufe 3, hier stufenlos dazwischen). Pin 2/4 wahlweise als 0–10-V-Sensor für die
  Bedarfsregelung ([connectors.md](connectors.md)).
- Die Original-Stecker für Lüfter, Temperaturfühler und Druckplatine.
- Läuft allein auf dem AVR-Mikrocontroller der Platine, ohne WLAN.
- **Übernimmt die Einstellungen des Original-Mainboards** (Funkadresse der Fernbedienung, Einstellungen,
  Betriebsstunden, Wochenprogramme) über das Gateway. Die Funkadresse ist entscheidend: Mit einer anderen Adresse
  funktioniert die Fernbedienung nicht („00“).
- Taster für den Neustart (beim Einschalten gehalten: Werkseinstellungen, wie der Reset-Knopf des Originals).

### Erweiterungen

- **WLAN / Home Assistant / Zigbee** über einen gesteckten Seeed XIAO ESP32-C6 (der XIAO erweitert den AVR, er ersetzt
  ihn nicht).
- **Echtzeituhr** mit Pufferzelle: Wochenprogramme und wöchentliche Kalibrierung auch ohne WLAN.
- **Volumenstrom stufenlos** aus Home Assistant (Schalter und Zahl über Zigbee oder MQTT) und **Bedarfsregelung**:
  Stufe 1 Nacht, 2 Normal, 3 Stoßlüften mit je einem Profil für CO₂, Feuchte, VOC/NOx (nach VOC ungetestet).
- **Rauchschutz** (mit SGP41 an der Außenluft; beruht auf dem VOC-Index, ungetestet): Bleibt der VOC-Index außen 10 Minuten über der Schwelle (Standard 250),
  etwa bei Kaminrauch aus der Nachbarschaft, fährt die Bedarfsregelung auf das Minimum des Profils. Vorbeifahrende Autos
  sind kürzer und lösen nicht aus. CO₂ behält den Vorrang mit einem erhöhten Zielwert (Standard +300 ppm). Ende nach
  20 Minuten unter 3/5 der Schwelle.
- **VOC-Grundlinien über Neustarts:** Die SGP41 lernen ihre Grundlinie nach einem Firmware-Update nicht neu, der XIAO
  hält sie während des Neustarts (nicht über einen Stromausfall).
- **Digitale Drucksensoren (Option):** zwei Sensirion SDP810 auf einer kleinen Trägerplatine statt der analogen
  Original-Druckplatine (die es nicht mehr als Ersatzteil gibt). Die Original-Platine bleibt nutzbar; die Firmware
  erkennt, was angeschlossen ist.
- **Bis zu vier Sensorplatinen** (Außenluft, Zuluft, Abluft, Fortluft) mit:
  - SHT45: Temperatur und relative Feuchte (alle vier),
  - SPS30: Feinstaub PM1/PM2,5/PM4/PM10 und Partikelzahlen (Außen-, Zu-, Abluft),
  - SGP41: VOC- und NOx-Index (Außen-, Zu-, Abluft); **VOC ungetestet**, der Index löst vermutlich gröber auf als
    erhofft,
  - SCD41: CO₂ (Abluft).
- Zwei freie Relaistreiber-Ausgänge, freie Ein-/Ausgänge und ein fünfter Sensor-Port für Erweiterungen.

### Was sich aus den Messwerten ableiten lässt

- Absolute Feuchte und Taupunkt in allen vier Luftwegen.
- Temperatur- und Feuchterückgewinnung des (Enthalpie-)Wärmetauschers.
- Wirkung des Zuluftfilters: Feinstaub außen gegen Zuluft. Aussagekräftig nur bei höheren Außenwerten. Ganze
  Pollenkörner erkennt der SPS30 nicht zuverlässig, Pollenbruchstücke unter 2,5 µm schon.
- Übertragung von Gerüchen und Schadstoffen im Enthalpietauscher: VOC/NOx außen gegen Zuluft.
- Raumluftqualität aus der Abluft (CO₂, VOC, Feuchte, Feinstaub) für die bedarfsgeführte Lüftung.
- Qualität der Außenluft (Rauch, Abgase, Feinstaub), z. B. um weniger zu lüften, wenn ein Nachbar Holz verbrennt.
- Kondensations- und Vereisungsgefahr an der Fortluft.
- Filterverschmutzung aus Drehzahl und Druckabfall bei bekanntem Volumenstrom.

## Platinen

### 1. Mainboard

- Sitzt an der Stelle des Originals, in dessen Befestigungslöchern. Gleicher Umriss (128,6 × 80,6 mm) plus eine
  Kleinspannungs-Erweiterung oben links (gesamt 128,6 × 117,7 mm), 4 Lagen.
- Netz- und Kleinspannungsbereich sind mindestens 8 mm getrennt (6 mm, wo ein gefräster Schlitz die Kriechstrecke
  verlängert). Zwei Varistoren von L und N gegen Schutzleiter, wie beim Original.
- Alle Bauteile oben. Die SMD-Teile bestückt der Leiterplattenhersteller; die THT-Teile (Stecker, Relais, Netzteil,
  Sicherungshalter) lassen sich mit normalem Werkzeug von Hand löten.
- Stromversorgung auf der Platine: Mean Well IRM-10-12 (230 V → 12 V, 10 W, TÜV-zertifiziert nach EN 62368-1),
  Traco TSR 2-2450 (12 V → 5 V, 2 A), AP2112K (3,3 V).
- Controller: AVR128DA48 (Lüftersteuerung, Relais, Sensoren, Echtzeituhr DS3231M, Betrieb ohne WLAN) und ein Sockel
  für einen Seeed XIAO ESP32-C6 (WLAN, Home Assistant, Zigbee). Der XIAO programmiert den AVR über UPDI.
- Original-Stecker: J1 Netz, J2 Lüfter/Bypass, J3 Vorheizregister/Alarm (Molex Mini-Fit Jr), J4 Lüftersteuerung,
  J5 Temperaturfühler, J7 Original-Druckplatine, J8 Zusatzeingänge/0–10-V-Ausgang, J9 Fernbedienung.
- Neue Stecker: J20 für die digitale Druckplatine, J30–J34 Sensor-Ports, J15 freie Treiberausgänge und I/O, J17
  freie XIAO-Pins, J19 5 V, J13 12 V für ein Labornetzteil, J14 UPDI, J16 Pufferzelle (Raspberry-Pi-5-RTC-Batterie,
  JST SH) oder J18 (CR2032 mit Molex-PicoBlade-Stecker), SW1 Taster (Neustart; beim Einschalten gehalten:
  Werkseinstellungen).
- Optionale Baugruppen sind im Bestückungsdruck umrahmt (J7, J8, J3 mit K1/K4, die Teile der I²C-Sensoren), damit
  man beim Bestücken sieht, was weggelassen werden kann ([hardware/README.md](../hardware/README.md)).

### 2. Sensorplatinen

![Sensorplatine (Rendering)](images/3d-sensor-node.png)

- Vier kleine Streifen (12,8 × 50 mm) im selben Nutzen wie das Mainboard; vor dem Einbau herausgebrochen.
- Angeschlossen mit einem 6-adrigen Flachbandkabel, das direkt an die Platine gelötet wird (Zugentlastung durch den
  Schlitz am Rand) und in die Sensor-Ports des Mainboards gesteckt wird. Jede Platine hat einen eigenen
  3,3-V-Regler und zwei M2-Befestigungslöcher, z. B. für ein Kanalfühler-Gehäuse.
- Ein Entwurf, je Einbauort unterschiedlich bestückt:

| Platine | Ort | SHT45 | SPS30 | SGP41 | SCD41 |
|---|---|---|---|---|---|
| Sensor 1 | Außenluft (vor dem Zuluftfilter) | ✓ | ✓ | ✓ | – |
| Sensor 2 | Zuluft (nach Filter und Wärmetauscher) | ✓ | ✓ | ✓ | – |
| Sensor 3 | Abluft (vor dem Abluftfilter) | ✓ | ✓ | ✓ | ✓ |
| Sensor 4 | Fortluft | ✓ | – | – | – |

- SHT45, SGP41 und SCD41 sind kleine Bauteile mit feinem Raster und sollten vom Bestücker gesetzt werden. Der SPS30
  ist ein Modul, das mit seinem Kabel (JST ZH, 5 Pins) eingesteckt wird.

**Kabel anlöten:** Das Flachbandkabel wird durch den Schlitz geführt und auf der Bestückungsseite angelötet, die rote
Ader an Pin 1. Der weiße Stecker darüber ist der Anschluss für den SPS30.

<img src="images/sensor-node-cable.png" width="260" alt="Sensorplatine 3 (V4.0) mit angelötetem Flachbandkabel, rote Ader an Pin 1">

**CO₂-Modul an Sensor 3, Board V4.0:** Das SCD41-Modul hängt mit vier Litzen an den freien Pads des SCD41-Footprints
(GND, 3,3 V, SCL, SDA). Ab V4.1 gibt es dafür eine Stiftleiste, siehe
[hardware/ORDERING.md](../hardware/ORDERING.md).

![Sensorplatine 3 (V4.0) mit SCD41-Modul an vier Litzen](images/sensor-node-scd41.png)

### 3. Druckplatine

![SDP810-Trägerplatine (Rendering)](images/3d-sdp810-carrier.png)

- Optionaler Ersatz für die Original-Druckplatine (DTH-0004-0738-09 mit zwei SDP1000), die es nicht mehr als
  Ersatzteil gibt. Nur nötig, wenn die Original-Platine ausfällt; bis dahin arbeitet sie weiter an J7.
- Zwei digitale Differenzdrucksensoren Sensirion SDP810-125Pa (einer je Luftstrom, Schlauchanschluss wie am
  Original), 80 × 40 mm, 2 Lagen, dieselben drei Befestigungslöcher (Ø 4 mm) wie die Original-Platine.
- Nur THT-Sensoren und ein paar 0805-Teile, leicht von Hand zu löten. Mit einem 1:1-Flachbandkabel (2 × 5) an J20 des
  Mainboards.

## Platine beschaffen

**Die Platinen werden nicht von mir verkauft.** Alle Entwurfs- und Fertigungsdaten (Gerber, Bohrdaten, Stückliste und
Bestückungsdaten, z. B. für JLCPCB) liegen in diesem Repository; du kannst die Platine selbst bei einem
Leiterplattenhersteller mit Bestückungsservice bestellen ([hardware/ORDERING.md](../hardware/ORDERING.md)). Ein paar
lose Teile setzt der Bestücker nicht: die Sicherung und die durchsichtige Kappe des Sicherungshalters, den Jumper für
JP2, die RTC-Zelle und das XIAO-Modul; siehe Stückliste und [hardware/SHOPPING.md](../hardware/SHOPPING.md).

## Einbau

Die Fotos zeigen das Gerät des Autors mit Mainboard **V4.0**, SDP810-Träger und vier Sensorplatinen.

> **Jede Platine ist von unten elektrisch isoliert**, auch der SDP810-Träger und die Sensorplatinen: Ihre Lötstellen
> dürfen kein Blech berühren. Der Autor hat dafür Trafopapier aus Aramid (Nomex 410) zugeschnitten und mit Kabelbindern
> befestigt. Unter dem **Mainboard** ist die Isolierung Pflicht, dort führt die Lötseite 230 V: Isolierfolie oder, falls
> keine Folie eingebaut ist, ebenfalls Trafopapier
> ([hardware/README.md](../hardware/README.md#montage-isolierplatte-erforderlich)).

![Gesamteinbau: Mainboard V4.0, darunter der SDP810-Träger; markiert ist der Winkel am isolierten Druckschlauch](images/install-overview.jpg)

> **Isolierter Druckschlauch:** Am SDP810-Träger braucht dieser Schlauch einen **Winkel**, sonst knickt er oder zieht
> am Sensor. **Auch der Winkel muss isoliert sein**, lückenlos bis an die Isolierung des Schlauchs: An einer blanken,
> kalten Stelle kann sich Kondensat bilden. Verlängerung und Teile:
> [hardware/README.md](../hardware/README.md#montage-verlängerung-für-den-isolierten-druckschlauch).

### Lage der Sensorplatinen

Außenluft- und Abluftsensor sitzen hier **nach** den Filtern, anders als in der Tabelle oben: Ohne SPS30 gibt es keinen
Grund für die Lage davor, und die Sensoren bleiben sauberer. Im Luftweg bleiben beide vor Wärmetauscher und Bypass.

| T1, Außenluft (Sensor 1) | T2, Zuluft (Sensor 2) |
|---|---|
| ![Sensor 1 in der Außenluft](images/install-t1.jpg) | ![Sensor 2 am Stecker des Zuluftventilators](images/install-t2.jpg) |
| Platine liegt auf dem Bypass, das Flachbandkabel führt zum Mainboard | Platine mit Kabelbinder am Stecker neben dem Ventilator, im Bild von der Kante |

| T3, Abluft (Sensor 3) mit CO₂-Modul | T4, Fortluft (Sensor 4) |
|---|---|
| ![Sensor 3 neben dem Abluftfilter, CO₂-Modul im roten Schaumstoff](images/install-t3.jpg) | ![Kabel von Sensor 4 neben dem Fortluftventilator](images/install-t4.jpg) |
| Platine neben dem Filter, das SCD41-Modul im roten Schaumstoff | Kabelführung neben dem Ventilator, die Platine sitzt im Raum hinter dem Ventilator |

**Das CO₂-Modul nicht frei in den Luftstrom hängen:** Der SCD41 misst photoakustisch, Druckschwankungen und Vibration
stören ihn. Frei in der Zuluft auf Stufe 3 sprang der Messwert zwischen 227 und 365 ppm. Schaumstoff lässt die Luft
langsam durch und lagert das Modul weich.

## Inbetriebnahme

1. Mit dem [Gateway](gateway.md) die Daten des Original-Mainboards auslesen (der XIAO speichert sie).
2. Gerät vom Netz trennen, Original-Mainboard ausbauen, neues Mainboard mit Isolierfolie oder Trafopapier einbauen, alle Stecker wie
   beim Original anschließen ([connectors.md](connectors.md)).
3. XIAO auf das neue Mainboard stecken und einschalten. Der XIAO programmiert den AVR, schreibt die gespeicherten
   Einstellungen hinein und quittiert mit der LED; der Einrichtungsassistent der Weboberfläche führt weiter
   ([migration.md](migration.md), [firmware/esp](../firmware/esp/README.md)).
