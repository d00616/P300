# Hardware

| Ordner / Datei | |
|---|---|
| `p300-mainboard/` | KiCad-Projekt des Mainboards V4.1 mit den vier Sensorknoten als ein Panel (generiert), `fabrication/`: Gerber, Bohrdateien, JLCPCB-Stückliste und Bestückungsdatei, Stückliste mit MPN, PDFs |
| `p300-mainboard-only/` | dasselbe Mainboard ohne die Sensorknoten (abgeleitet von `p300-mainboard/`, identisches Kupfer); die Knoten dann einzeln aus `p300-sensor-node/` bestellen |
| `p300-sensor-node/` | der Sensorknoten allein (generiert; dasselbe Layout steckt im Mainboard-Panel). Einzeln bestellt sind alle vier gleich bestückt; auf ein weißes Feld auf der Rückseite schreibst du mit einem Stift eine Nummer |
| `sdp810-carrier/` | Träger für zwei SDP810 (generiert, `sdp810carrier.py`): ersetzt die Original-Druckplatine, Flachbandkabel 1:1 zu J20. Bestückt werden nur C1/C2 und J70; die SDP810 werden getrennt gekauft und von Hand gelötet |
| `generate.py`, `boards.py`, `mainboard.py`, `sdp810carrier.py` | Generator: Teile, Netze, Platzierung und feste Bahnen stehen in `mainboard.py`; `generate.py` schreibt Schaltplan, Layout und Fertigungsdaten |
| `footprints/p300.pretty` | eigene Footprints (z. B. SDP8xx, Lötpads für Flachbandkabel, Relais, Varistoren, kombinierte SMD/THT-Footprints für R, C) |
| `3dmodels/` | nur eigene und frei lizenzierte 3D-Modelle. Herstellermodelle liegen nicht im Repository: das Layout verweist auf sie als `${P300_3DMODELS}/<file>.step`. Ohne sie bleiben diese Teile in der 3D-Ansicht leer |
| [`ORDERING.md`](ORDERING.md), [`SHOPPING.md`](SHOPPING.md) | wie die Platinen bestellt werden (Mainboard mit Sensorknoten bestückt, SDP810-Träger als nackte Leiterplatte) und welche Teile bei Reichelt/DigiKey zu kaufen sind |
| `LICENSE`, `NOTICE` | CERN-OHL-S-2.0 |

Die Sensorknoten gehören zum Mainboard-Panel (an Mouse Bites herausgebrochen) und werden mit ihm generiert.

## 3D-Ansichten

Gerendert aus den generierten Layouts (`kicad-cli pcb render`); der XIAO selbst wird gesteckt und ist nicht
abgebildet.

| Mainboard V4.1 (ohne Sensorknoten und Transportstreifen) | Sensorknoten, voll bestückt |
|---|---|
| ![Mainboard](../docs/images/3d-mainboard.png) | ![Sensorknoten](../docs/images/3d-sensor-node.png) |

| SDP810-Träger mit beiden Sensoren |
|---|
| ![SDP810-Träger](../docs/images/3d-sdp810-carrier.png) |

## Montage: Isolierplatte erforderlich

Die Platine sitzt etwa 10 mm über der metallenen Trägerplatte des Geräts, auf Metall-Abstandsbolzen, die mit dem
Schutzleiter verbunden sind. Die Lötseite führt 230 V. **Vor der Montage eine Isolierplatte auf die Trägerplatte
legen** (schwer entflammbare Folie, UL 94 V-0, 0,25–0,5 mm, z. B. Formex GK oder Makrofol, auf den Platinenumriss
zugeschnitten, mit Löchern für die Abstandsbolzen) und die Anschlussdrähte der gelöteten Teile kürzen. Ist keine Folie
eingebaut, eignet sich auch Trafopapier aus Aramid (z. B. Nomex 410, 0,76 mm; trocken lagern und einbauen). Siehe
„Sicherheit“ in der README im Hauptverzeichnis.

## Montage: Verlängerung für den isolierten Druckschlauch

Der SDP810-Träger sitzt nicht dort, wo die Original-Druckplatine saß, und einer der Original-Druckschläuche ist mit
Schaumstoff isoliert. Dieser Schlauch erreicht den Träger nicht ohne Zug, und das Gerät lässt sich dann schwer
schließen (Nutzer, 11.12.2026). **Vor dem Schließen eine Verlängerung von etwa 10 cm vorbereiten:** ein Stück Schlauch
mit einem geraden Schlauchverbinder, über die ganze Länge und die Verbindungsstelle mit einem längs geschlitzten Stück
Kautschuk-Rohrisolierung bis an die Originalisolierung abgedeckt (kein blanker, kalter Abschnitt, an dem sich Kondensat
bilden kann), sodass der Schlauch den Träger ohne Spannung erreicht. Der Schlauch ist etwa 8–10 mm dick, etwa 3–5 cm
über seiner Isolierung; Verbinder und Verlängerungsschlauch richten sich nach seinem Innendurchmesser, etwa 3–4 mm
(Silikon; Datenblatt SDP1000 3,18–3,8 mm, Schlauchtülle des SDP810 Ø 3,5–5,2 mm): 10 cm Silikonschlauch 4 mm innen auf
dem SDP810, ein gerader Schlauchverbinder mit Tüllen zum Originalschlauch. Die anderen Schläuche reichen. Teile: siehe
[SHOPPING.md](SHOPPING.md#sdp810-träger).

**Am Träger braucht der isolierte Schlauch einen Winkel**, damit er nicht knickt und nicht am Sensor zieht. Auch der
Winkel wird isoliert, lückenlos bis an die Isolierung des Schlauchs
([Foto](../docs/mainboard.md#einbau)).

## Was wofür bestückt wird

Die Rahmen im Bestückungsdruck (ab V4.1) zeigen die optionalen Gruppen. Was außerhalb eines Rahmens liegt, wird
immer bestückt.

| Gruppe | Teile | Rahmen | Weglassen, wenn |
|---|---|---|---|
| Grundausstattung | Netz und Netzteil (J1, F1, RV1–RV3, PS1), Kleinspannung (PS2, U6), Lüfter und Bypass (J2, J4, K2, K3), Relaistreiber U8, Temperaturfühler J5, AVR U7, Multiplexer U3, Echtzeituhr U9 mit D7, Taster SW1, UPDI J14, Summer BZ1, Sockel für den XIAO | – | nie |
| Pufferzelle der Uhr | J16 (Raspberry-Pi-5-Zelle) **oder** J18 (CR2032 mit Kabel) | kurz gestrichelt (RTC bat.) | ohne Zelle läuft die Uhr nach einem Stromausfall erst mit der Zeit des XIAO wieder |
| Original-Druckplatine | J7, R60–R63, C60, C62, F3 | gepunktet | die SDP810-Trägerplatine an J20 benutzt wird |
| I²C-Sensoren | J20 (SDP810-Träger), J30–J34 (Sensorplatinen) mit Pull-ups R100–R109 und ESD-Schutz U30–U34 | kurz gestrichelt (Rechteck) | weder SDP810-Träger noch Sensorplatinen angeschlossen werden; einzelne Ports (Stecker, ihre Pull-ups und ihr ESD-Schutz) lassen sich weglassen |
| J8: Hygrostat, 0–10 V, Vorheizregister | J8, Teiler R70–R79, C69, C70, C74, C76, C78, Operationsverstärker U4 | lang gestrichelt | an J8 nichts angeschlossen wird |
| J3: Alarm und Vorheizregister-Freigabe | J3, K1 (Alarmkontakt, Pin 3/6), K4 (potentialfreie Freigabe, Pin 1/4) | Strich-Punkt | ohne Alarmweiterleitung K1 weglassen, ohne Vorheizregister K4 (Variante `without-heater`), ohne beides auch J3 |
| Fernbedienung | J9, ESD-Schutz U80, PTC F2 | – | die Anlage ohne Fernbedienung betrieben wird (Bedienung nur über WLAN/Home Assistant) |

Die SMD-Teile setzt der Bestücker auch in den Rahmen; weglassen lassen sich dort vor allem die THT-Teile (Stecker,
Relais). Was auf die einzelnen Sensorplatinen kommt, steht in [docs/mainboard.md](../docs/mainboard.md#2-sensorplatinen).

## Board V4.1

> **V4.1 ist die Fassung zum Bestellen, aber noch nicht gefertigt.** Die Fertigungsdaten sind vollständig (DRC ohne
> Fehler, Gerber passen zum Layout). Auf dem Mainboard sind gegenüber dem gebauten und betriebenen V4.0 nur die
> Leiterbahnen und Bauteile der Korrekturen geändert (J9, Bypass); alle anderen Bauteile sitzen an derselben Stelle,
> alle anderen Bahnen sind die von V4.0. Die Sensorknoten sind neu.

V4.1 (12/2026) behebt die Fehler von V4 unten; elektrisch ändert sich für die Firmware nichts. Das Kupfer von V4 wird
unverändert übernommen (`MAINBOARD.reuse_copper`: Bahnen der gebauten Platinen von V4.0 (`archive/v4.0`) statt eines neuen
Routing-Laufs); geändert ist nur:

- J9 an Ort und Stelle um 180° gedreht: Pin 1 GND, 3 RxD, 5 TxD, 7 +12 V wie der COM-Anschluss des Originals; die
  Bahnen der vier Pins sind neu verlegt.
- Bypass: J2 Pin 3 und K3 Pad 14 an L_BYP (die Klappe schließt).
- Sensorknoten: CO₂-Modul an einer gewinkelten 4-poligen Stiftleiste (GND, 3,3 V, SCL, SDA, 2,54 mm) quer an der
  Spitze statt des SCD41-Footprints; kürzerer Knoten; weißes Feld für eine Nummer.
- Mainboard auch ohne die Knoten (`p300-mainboard-only/`).
- Rahmen im Bestückungsdruck um die optionalen Gruppen: J7 mit seinen Teilen und F3 (gepunktet; an F3 bildet er
  zugleich den linken Rand des Rahmens der RTC-Batterie), J8 mit Teiler und 0-10-V-Ausgang (lange Striche), J3 mit
  K1/K4 (Strich-Punkt), die I²C-Sensorteile J20, J30-J34 mit Pull-ups und ESD-Schutz (kurze Striche, Rechteck; der
  TCA9548A bleibt, die RTC braucht ihn). Abschalten mit `OPTION_FRAMES = False` in `mainboard.py`.
- SDP810-Träger mit den korrigierten Befestigungslöchern.

F2 bleibt, wie er ist (kein Strombegrenzer, Nutzer 11.12.2026).

## Bekannte Fehler (Board V4)

Gefunden an der ersten gebauten Platine (05.12.2026). In V4.1 behoben außer F2.

- **J9 ist gegenüber dem COM-Anschluss des Original-Mainboards gespiegelt.** Beide Wannenstecker haben die
  Kodiernut an der belegten Reihe (1-3-5-7), aber die Nummerierung läuft andersherum: von oben gesehen mit der Nut
  links hat das Original Pin 1 (+12 V) unten und Pin 7 (GND) oben, J9 (KiCad-Footprint) hat Pin 1 oben. Das
  Flachbandkabel der Fernbedienung, mit seiner Kodierung gesteckt, legt deshalb +12 V des Funkmoduls auf GND und GND
  auf +12 V und vertauscht TxD/RxD.
  - Folge: das Funkmodul ist verpolt; sein Eingang leitet und schließt +12 V kurz. Das IRM-10 geht in den
    Hiccup-Modus (die Kleinspannung kommt etwa einmal pro Sekunde wieder). F2 löst nicht aus, weil das Netzteil den
    Strom innerhalb von Millisekunden abschaltet.
  - Abhilfe an der ersten Platine: den Wannenstecker auslöten, die Pinreihe auf der von der Kodiernut abgewandten
    Seite herausziehen, den Stecker um 180° drehen und die verbliebene Reihe in die Pads 1-3-5-7 löten. Der Stecker
    sitzt dann eine Reihe weiter außen (über der leeren Seite, weg von den Pads 2-4-6-8), seine Nut zeigt zu den Pads
    2-4-6-8 und das Kabel geht in die andere Richtung ab; +12 V, TxD, RxD und GND treffen dann richtig auf die Pins 1,
    3, 5, 7. Platz ist dafür da (nächste Teile F2 oberhalb, R81 unterhalb, etwa 1 mm frei).
  - Andere Abhilfen: 1↔7 und 3↔5 verbinden, z. B. ein neues Flachbandkabel, auf das die Buchse für J9 umgedreht
    gecrimpt ist (Kodierung an derselben Reihe, Kabel geht zur anderen Seite ab), oder Drahtbrücken. Einfach um 180°
    drehen hilft nicht: die belegte Reihe landet dann auf der freien Reihe 2-4-6-8. Nur +12 V und GND zu tauschen lässt
    TxD/RxD vertauscht. Das Originalkabel bleibt für das Original-Mainboard, wie es ist.
  - In V4.1 behoben: J9 an Ort und Stelle um 180° gedreht, 1 GND, 3 RxD, 5 TxD, 7 +12 V.
- **F2 schützt nicht gegen einen Kurzschluss an J9:** das IRM-10 erreicht zuerst seine Strombegrenzung und geht in den
  Hiccup-Modus, F2 erwärmt sich also nie. In V4.1 nicht geändert (Entscheidung des Nutzers 11.12.2026).

- **Die Bypassklappe schließt nicht.** Der Belimo-Stellantrieb ist für Auf/Zu-Ansteuerung verdrahtet, nicht für
  3-Punkt: braun allein fährt ihn auf (Sommer), braun **und** weiß zusammen fahren ihn zu (Winter, weiß hat Vorrang),
  keins von beiden hält ihn an. Gemessen am Gerät am 05.12.2026: das Original-Mainboard legt beim Schließen L auf J2
  Pin 3 und Pin 4. Board V4 war für 3-Punkt ausgelegt („nie beide Adern“): K2 schaltet L auf K3 COM, K3 NO geht an J2
  Pin 3 (braun), K3 NC an Pin 4 (weiß). Öffnen funktioniert, Schließen legt L nur auf weiß, und der Antrieb bewegt sich
  nicht. Gleich an beiden gebauten Platinen.
  - Abhilfe: eine Drahtbrücke zwischen K3 Pad 11 (COM, mittlerer Kontakt) und Pad 14 (NO, der von der Spule am
    weitesten entfernte Kontakt) auf der Lötseite. Dann ergibt K2 an + K3 abgefallen (Firmware „schließen“) braun +
    weiß, K2 an + K3 angezogen (Firmware „öffnen“) nur braun. Keine Firmware-Änderung; beide Enden der Brücke sind
    L_BYP.
  - In V4.1 behoben: J2 Pin 3 und K3 Pad 14 an L_BYP.
- **SDP810-Träger: Befestigungslöcher passen nicht zum Original.** Gebaut mit Lochmitten 5 mm vom Rand (70 mm Abstand
  auf der Seite mit zwei Löchern); die Original-Druckplatine hat 3,7 mm vom Rand und 72,5 mm (Messschieber,
  05.12.2026). Abhilfe: die drei Löcher um etwa 1,3 mm nach außen aufweiten (Langloch, oder größer bohren, siehe
  unten). Behoben in `sdp810carrier.py` und mit V4.1 neu generiert.

## Generieren

`mainboard.py` ändern, nicht die KiCad-Dateien: sie werden beim nächsten Lauf überschrieben.

```sh
python3 hardware/generate.py --freerouting /path/freerouting.jar p300-mainboard
```

Braucht KiCad 9 (`kicad-cli`, Python-Modul `pcbnew`) und [Freerouting](https://github.com/freerouting/freerouting)
(Java 21). Jeder Lauf prüft ERC, DRC und die Netztrennung (8 mm Netz zu Kleinspannung, 6 mm über einen Schlitz) und
schreibt die Fertigungsdaten. Entwicklungsstände werden nur gespeichert, wenn `P300_ITERATIONS_DIR` auf einen Ordner
außerhalb dieses Repositorys zeigt.

3D-Modelle der Hersteller: selbst herunterladen (Steckverbinder von Molex/JST, Littelfuse 646, Sensirion SCD4x;
Dateinamen in `mainboard.py`, `MODELS_VENDOR`) in einen Ordner und die KiCad-Pfadvariable `P300_3DMODELS` darauf
setzen (Einstellungen → Pfade konfigurieren). Ist die Variable nicht gesetzt, nimmt der Generator
`~/.local/share/kicad/p300-3dmodels`.

Die Kommentare im Generator und die Texte in der Stückliste sind deutsch (älterer Stand, der übrige Quellcode ist englisch).
