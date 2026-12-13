# Platinen bestellen

Alle Dateien erzeugt `generate.py`; sie liegen in `<board>/fabrication/`. Die Schritt-für-Schritt-Anleitung unten gilt
für JLCPCB; andere Hersteller brauchen die gleichen Dateiarten (siehe [Andere Hersteller](#andere-hersteller)).
Die Bezeichnungen der Formularfelder stehen so da, wie sie die deutsche Oberfläche von JLCPCB zeigt; einige Felder
sind dort nicht übersetzt und stehen deshalb auf Englisch. Texte, die ins Formular eingetragen werden (Bemerkungen an
den Hersteller), sind auf Englisch, damit der Hersteller sie versteht.

| Platine | Bestellung | Ordner |
|---|---|---|
| Mainboard V4.1 **mit den vier Sensorknoten** (ein Panel) | Leiterplatte + Bestückung | `p300-mainboard/fabrication/` |
| *oder* Mainboard V4.1 **ohne Sensorknoten** | Leiterplatte + Bestückung | `p300-mainboard-only/fabrication/` |
| *dazu* Sensorknoten einzeln (4 Stück, alle gleich bestückt) | Leiterplatte + Bestückung | `p300-sensor-node/fabrication/` |
| SDP810-Träger | nackte Leiterplatte (von Hand gelötet) | `sdp810-carrier/fabrication/` |

Beide Wege ergeben dieselbe Elektronik; das Kupfer des Mainboards ist identisch. Im Panel sind die Knoten je nach
Einbauort bestückt (Fortluft ohne SGP41, siehe unten); einzeln bestellt sind alle vier gleich und tragen auf der
Rückseite ein weißes Feld, auf das du mit einem Stift die Nummer (1 Außenluft … 4 Fortluft) schreibst.

Die Teile, die der Hersteller nicht bestückt (lose Teile, handgelötete Teile, Kabel, der XIAO), stehen je Platine in
[SHOPPING.md](SHOPPING.md), mit Bestellnummern von Reichelt und DigiKey.

## Was der Hersteller braucht

| Datei | Gebraucht für | Inhalt |
|---|---|---|
| `<board>-gerber.zip` | **jede Leiterplattenbestellung** | Gerber-Dateien aller Lagen (Kupfer inkl. der Innenlagen des Mainboards, Lötstopplack, Bestückungsdruck, Pastenlage, Platinenumriss), Bohrdateien für durchkontaktierte (`PTH.drl`) und nicht durchkontaktierte Löcher (`NPTH.drl`) und die Job-Datei (`job.gbrjob`, Lagenaufbau und Platinendaten). Das ZIP so hochladen, wie es ist; dieselben Dateien liegen entpackt in `gerber/` |
| `<board>-jlc-bom.csv` | Bestückung bei JLCPCB | Stückliste im JLCPCB-Format: Wert, Referenzen, Footprint, LCSC-Teilenummer. Nur Teile mit LCSC-Nummer stehen darin, also genau das, was JLCPCB bestückt |
| `<board>-jlc-cpl.csv` | Bestückung | Bestückungsdatei (Pick and Place): Position, Seite und Drehung jedes Teils, in mm |
| `<board>-bom-mpn.csv` | Bestückung bei Herstellern, die die Teile selbst einkaufen | Stückliste mit Hersteller und Herstellerteilenummer (MPN) |
| `<board>-assembly.pdf` | Prüfen (optional) | Bestückungsplan: wo jedes Teil sitzt, mit Referenz und Wert |
| `<board>-schematic.pdf` | Prüfen (optional) | Schaltplan |
| `<board>-top.pdf`, `-bottom.pdf` | Prüfen (optional) | Kupfer und Bestückungsdruck jeder Seite |
| `<board>-bom.csv` | für dich | vollständige Teileliste inkl. der nicht bestückten Teile, mit Bestellhinweisen |

Für eine nackte Leiterplatte reicht das Gerber-ZIP.

## Mainboard mit Sensorknoten (bestückt bei JLCPCB)

Die vier Sensorknoten gehören zum Mainboard-Panel und werden nach der Lieferung an den Mouse Bites herausgebrochen;
eine Bestellung deckt also beides ab. Das Panel misst 142,7 × 124,4 mm einschließlich der beiden 5 mm breiten
Kantenschienen (links und rechts, mit Werkzeuglöchern und Passermarken), an denen die Bestückungslinie das Panel hält;
sie werden wie die Knoten abgebrochen.

1. Auf jlcpcb.com „Order now“ wählen und `p300-mainboard/fabrication/p300-mainboard-gerber.zip` hochladen. Der Viewer
   sollte das Mainboard mit dem Streifen der vier Sensorknoten darüber zeigen und „Ebene 4 erkannt“ melden.
2. Leiterplatten-Einstellungen (die Bestellseite ist für „Standard-PCB/PCBA“ und „Erweiterte PCB/PCBA“ dieselbe).
   Alle nicht genannten Optionen auf dem Standardwert lassen; keine der erweiterten Optionen (Impedanz,
   Kastellierte Löcher, Goldene Finger, Press-Fit-Bohrung, Edge Plating, Blind Slots, Backdrill, UL Marking) wird
   gebraucht:

   | Feld | Wert | Warum |
   |---|---|---|
   | Basismaterial | FR-4 | |
   | Lagen | **4** | aus den Gerber-Dateien erkannt. Nicht „6“ unter „Hochpräzise PCBs“ wählen: dann passen Daten und Bestellung nicht zusammen |
   | Maße | 142,7 × 124,4 mm | erkannt (JLCPCB zeigt es eventuell gedreht); das ganze Panel mit Kantenschienen |
   | PCB-Menge | 5 | Minimum; zählt Panels, also 5 Mainboards + 20 Sensorknoten |
   | Produktart | **Industrie-/Konsumelektronik** | „Medizin“ oder „Luft- und Raumfahrt“ erzwingt den 4-Wire Kelvin Test (etwa 16 €) und TG155 |
   | Unterschiedliches Design | 2 | Mainboard und Sensorknoten (die 4 Knoten sind gleich) |
   | Lieferungsformat | Panel vom Kunden | das Panel mit Mouse Bites steckt in der Datei; nicht „Panel von JLCPCB“ |
   | PCB-Dicke | 1,6 mm | Platinenkanten und Steckverbinder sind dafür ausgelegt |
   | PCB-Farbe / Siebdruck | Grün / Weiß | Grün ist am schnellsten; jede Farbe geht |
   | Materialtyp | FR4 TG135 oder TG155 | TG135 reicht |
   | Oberflächenfinish | ENIG | feine DFN-Sensoren SHT45/SGP41 und das TQFP-48 des AVR; bleifreies HASL geht auch |
   | Golddicke | 1 U" | |
   | Kupfergewicht außen / innen | 1 oz / 0,5 oz | Standard; die 230-V-Bahnen sind 1,5 mm breit |
   | Stackup festlegen / Ebenenreihenfolge | nein | keine Impedanzanforderungen; die Gerber-Namen geben die Reihenfolge vor |
   | Via-Abdeckung | **Gefüllt** | „Mit Zelt“ ist nicht wählbar; laut Hinweis stellt JLCPCB es kostenlos auf „Gefüllt“ um: Lötstopplack wird ins Via gedrückt und deckt es ab. Nicht „Mit Epoxidharz gefüllt und verschlossen“ (Via-in-Pad, Aufpreis und horizontale Galvanik); die Vias sitzen neben den Pads |
   | Via Plating Method | „Not Specified“, wenn wählbar, sonst lassen | „Horizontal Electroless Copper Plating“ kostet etwa 3 €; normale Galvanik reicht für 0,3-mm-Vias in 1,6 mm. Beim Wechsel der Lagenzahl oder des Oberflächenfinish stellt das Formular die Methode teils selbst um; danach nachsehen |
   | Min. Größe/Durchmesser des Durchgangslochs | 0.3mm/(0.4/0.45mm) | Standard, kein Aufpreis; das kleinste Via ist 0,3/0,6 mm |
   | Toleranz des Platinenumrisses | ±0.2mm (Regular) | |
   | Confirm Production file | Yes (0,95 €) | du bekommst die Fertigungsdaten vor der Fertigung zur Freigabe |
   | Bestellnummer entfernen | Markierung entfernen | sonst druckt JLCPCB seine Bestellnummer irgendwo in den Bestückungsdruck |
   | Elektrische Prüfung | Flying Probe | einzige Möglichkeit, kostenlos |
   | 4-Wire Kelvin Test | No | siehe unten |
   | Paper between PCBs | No | kostet Arbeitszeit; Luftpolsterfolie reicht |
   | Appearance Quality / Siebdrucktechnologie / Package Box | Standard (IPC Class 2 Standard, Ink-jet Printing Silkscreen, With JLCPCB logo) | |
   | X-out board | **Not Accept** (etwa 8 € Aufpreis) | bei „Accept“ darf ein Panel mit einer markierten, fehlerhaften Platine geliefert werden; dann fehlt ein Sensorknoten oder ein Mainboard |
   | Inspection Report | nach Wunsch | Final Inspection Report und Electrical Test Report zusammen etwa 6 €, mit ROHS Test Report etwa 10,50 €; sie dokumentieren die Prüfung und liegen der Lieferung bei, an der Platine ändern sie nichts |
   | Humidity Indicator Card | No | |
   | PCB-Anmerkung | leer oder kurz, z. B. „Mainboard V4 with the four sensor nodes“ | |

   Bahnbreite und Abstand brauchen bei JLCPCB keine Einstellung: die schmalste Bahn ist 0,15 mm (Freerouting macht ein
   paar Bahnen an kleinen Pads schmaler; `MIN_TRACK` in `generate.py` verbreitert sie auf 0,15 mm), der kleinste
   Abstand 0,2 mm; beides liegt innerhalb der Standardwerte für 4 Lagen.

   **4-Wire Kelvin Test:** nicht nötig. Der enthaltene Flying-Probe-Test findet Unterbrechungen und Kurzschlüsse. Der
   Kelvin-Test misst zusätzlich jedes Via im Milliohmbereich und findet schwache Via-Verkupferung, die noch leitet;
   JLCPCB verlangt ihn nur für Medizin- und Luftfahrtplatinen. Die Platine sitzt im Zuluftraum des Geräts: sie folgt
   der Zulufttemperatur (hinter dem Wärmetauscher, im Bypassbetrieb der Außentemperatur), also langsamen Änderungen
   über einige zehn Kelvin, weit weg von den Zyklen −40/+125 °C, für die der Test gedacht ist. Ein schwaches Via
   zeigt sich beim Funktionstest nach der Bestückung. Der bekannte Schaden im Gerät ist Korrosion an der Platinenkante
   (Feuchte und Staub im Luftstrom), die der Kelvin-Test nicht verhindert; dagegen lackierst du die Platine nach dem
   Funktionstest selbst. Die Option kostet etwa 16 € je Bestellung, ungefähr so viel wie die nackten Platinen.

3. „Leiterplattenmontage“ einschalten:

   | Feld | Wert |
   |---|---|
   | PCBA-Typ | **Standard** (den SGP41 gibt es nur bei Standard-PCBA) |
   | Montageseite | Oberseite |
   | PCBA-Menge | 2 oder 5 (Panels); 2, wenn der Lagerbestand bei LCSC nur dafür reicht (siehe Schritt 5) |
   | Kantenschienen/Fiducials | **Vom Kunden hinzugefügt**: das Panel hat eigene 5-mm-Schienen links und rechts mit 4 Werkzeuglöchern 1,152 mm und 3 Passermarken in drei Ecken; die Stege liegen abseits von Kupfer, den Schrauben und der USB-C-Buchse des XIAO |
   | Bestätigen Sie die Teileplatzierung | **Ja**: Ingenieure von JLCPCB prüfen Lage und Drehung, besonders der bedrahteten Teile |
   | Teileauswahl | Durch den Kunden (Selbstbedienung), kostenlos; die BOM hat für jedes zu bestückende Teil schon eine LCSC-Nummer |
   | Schablonenlagerung / Vorrichtungslagerung | Nein. Die Schablone gehört zur Bestückung und wird nicht mitgeschickt; wer eine braucht, bestellt sie getrennt als SMT-Schablone |

   Unter „Erweiterte Optionen“:

   | Option | Wert |
   |---|---|
   | Bake Components | JLCPCB verlangt eine Bemerkung, sobald feuchteempfindliche Teile in der BOM sind. Bemerkung: „Bake moisture sensitive parts per J-STD-033 only if their floor life is exceeded. Sensirion sensors U211, U221, U231, U241 (SHT45), U213, U223, U233 (SGP41): follow the Sensirion handling instructions, do not exceed the bake temperature given there; if unsure, ask me before baking.“ |
   | Board Cleaning | **Caution for Special Parts**, Bemerkung: „U211, U221, U231, U241 (SHT45), U213, U223, U233 (SGP41): humidity/gas sensors, no cleaning, no solvent, no coating“ |
   | Conformal Coating | **nein**: die Sensoren dürfen nicht lackiert werden; das Mainboard nach dem Funktionstest selbst lackieren, Steckverbinder und Sensoröffnungen abgedeckt |
   | Photo Confirmation / Nitrogen reflow soldering / Flying Probe Test / Function test | nein |
   | Packaging / Special stencil / Depanel boards & edge rail before delivery | Standard (Luftpolsterfolie, nein, nein): die Knoten brichst du selbst heraus |
   | Solder Paste | Standard (bleifrei, SAC305) |
   | Assembly remark | „PS1, RV1-RV3: the 3D models in the preview do not match the real parts. Please place the leads into the holes as in the footprint; position and rotation in the CPL are correct.“ |

   Zur Assembly remark: Bei PS1 (IRM-10) und den Varistoren RV1–RV3 sitzen die 3D-Modelle in der Vorschau von JLCPCB
   neben den Löchern. Die Modelle haben andere Beinabstände als die echten Teile (Varistor: etwa 9 mm gewinkelt statt
   7,5 mm mit 1,63 mm Versatz laut TDK-Datenblatt); die Position im CPL ist die Mitte der Pads und stimmt.

4. `p300-mainboard-jlc-bom.csv` als BOM hochladen (oder `p300-mainboard-jlc-bom-without-heater.csv` ohne das Relais K4
   für die Heizungsfreigabe, oder `p300-mainboard-jlc-bom-smd-only.csv`, siehe unten) und `p300-mainboard-jlc-cpl.csv`
   als CPL. Über der Liste die Panel-Option auf **„Datei als vollständige Datei bereitgestellt, mit meinen eigenen
   Dateien fortfahren“** stellen, nicht auf „Einzelstück“: das CPL enthält schon jede Bestückposition des Panels
   (Mainboard und die vier Knoten), JLCPCB darf es nicht wiederholen.
5. Teileliste prüfen: jedes Teil sollte seiner LCSC-Nummer zugeordnet sein (86 Teile erkannt mit der vollständigen
   BOM). Ist ein Teil nicht genug vorrätig („Fehlbetrag“), über das Suchsymbol eines mit gleichem Footprint und
   gleichen Werten wählen, die Menge senken oder es abwählen und selbst löten; die bedrahteten Teile F1
   (Sicherungshalter) und J9 (optionale Erweiterungsleiste) sind die üblichen Kandidaten. Der Hinweis „Mehrere
   Positionen … demselben Teil“ stimmt: z. B. J13/J19 oder die Sensoranschlüsse J30–J34 sind verschiedene Zeilen mit
   demselben Steckverbinder. Teile ohne LCSC-Nummer werden nicht bestückt (siehe unten); JLCPCB zeigt sie als „nicht
   ausgewählt“, das ist richtig.
6. Die Bestückungsvorschau prüfen: Lage und Drehung der Sensoren, ICs, LEDs und Dioden gegen
   `p300-mainboard-assembly.pdf`. JLCPCB schickt die Fertigungsdaten vor der Bestückung zur Freigabe.
7. Produktinfo für die Zollabfertigung: **„Sensor\Controller\Precision Instrument“**. Passt kein Unterpunkt, „Others“
   mit der Beschreibung „Assembled control PCB (PCBA) with sensors for a home ventilation unit“. Nicht „Household
   Appliance → Fan“: das beschreibt einen Lüfter, keine Elektronikplatine.

**CO₂ ab V4.1:** Knoten 3 (Abluft) hat statt des SCD41-Footprints eine gewinkelte Stiftleiste J233 (1 × 4, 2,54 mm:
GND, 3,3 V, SCL, SDA) quer an der Spitze für ein fertiges CO₂-Modul. Sie steht in der Stückliste als „SELBST NACHRÜSTEN“ (Panel) bzw. „SELBST LÖTEN“ (Knoten einzeln);
einzeln bestellte Knoten haben sie alle. Der folgende Absatz gilt für Boards V4.

**CO₂-Sensor SCD41 (U232, Knoten 3, Board V4) nicht bei JLCPCB:** JLCPCB lötet ihn nur mit Mitteltemperatur-Lotpaste, und
die gilt dann für das ganze Panel (Rückfrage zur ersten Bestellung, 17.11.2026: etwa 33 $ Aufpreis, spröde
Lötstellen). Er steht deshalb nicht in den JLCPCB-Dateien (in `p300-mainboard-bom.csv` als „SELBST NACHRÜSTEN“). Der
Footprint bleibt; nachrüsten entweder als fertiges Modul (z. B. Seeed Grove SCD41) mit vier dünnen Litzen an den
freien Pads von U232 (Pad 6 GND, 7 3V3, 9 SCL, 10 SDA, Modul mit 3,3 V versorgen, im Abluftstrom befestigen) oder den
nackten Sensor selbst mit Niedertemperatur-Lotpaste löten (siehe [Selbst bestücken](#selbst-bestücken)). Ein Modul
lässt sich später ohne Löten tauschen.

Absichtlich nicht bestückt (in `p300-mainboard-bom.csv` mit „NICHT BESTÜCKEN“ markiert): die Teile der
Sensorplätze, die leer bleiben (siehe `NODES` in `mainboard.py`: Knoten 4 = Fortluft hat außer dem SHT45 keine
Sensoren, Knoten 1/2 haben keinen SCD41).

**Nur SMD (billiger):** `p300-mainboard-jlc-bom-smd-only.csv` lässt alle bedrahteten Teile weg (Steckverbinder,
Wannen- und Stiftleisten, XIAO-Buchsen, JST-ZH-Buchsen, Relais, IRM-10, Varistoren, Sicherungshalter, Summer,
Taster). Das spart die Rüstgebühren der vielen Steckverbindertypen und das Handlöten bei JLCPCB; diese 35 Teile lötest
du selbst.

**Bleibt für dich:** PS2 (Traco TSR 2-2450, nicht bei LCSC), die Sicherung und die Abdeckung des Sicherungshalters F1,
J18 (optional), der Elko C1 (Nichicon UHE1E221MPD; noch ohne LCSC-Nummer, deshalb nicht in der JLCPCB-Stückliste), der
XIAO ESP32-C6, das CO₂-Modul an J34, die RTC-Batterie und die Flachbandkabel zu den
Knoten und zum SDP810-Träger. Siehe [SHOPPING.md](SHOPPING.md#mainboard-mit-sensorknoten).

## Selbst bestücken

Wer das Mainboard-Panel nicht bei JLCPCB bestücken lässt, bestellt es als nackte Leiterplatte (Schritt 2 oben, ohne
Leiterplattenmontage) und dazu eine Schablone für die Lotpaste. Der SDP810-Träger braucht keine Schablone:
dort sitzen nur bedrahtete Teile und 0805, die mit dem Lötkolben gehen.

**Schablone:** bei JLCPCB unter „SMT-Schablonen“ das Gerber-ZIP des Mainboards hochladen. Die Schablone entsteht aus
der Pastenlage der Oberseite (`p300-mainboard-F_Paste.gtp`); die Unterseite hat keine SMD-Teile. Eine rahmenlose
Schablone reicht; die Größe so wählen, dass das ganze Panel (142,7 × 124,4 mm) Platz hat. Eine Schablone deckt das
ganze Panel mit Mainboard und vier Knoten ab und lässt sich für weitere Panels wiederverwenden.

**Teile:** `p300-mainboard-jlc-bom.csv` enthält die LCSC-Nummern (bei LCSC bestellbar), `p300-mainboard-bom-mpn.csv`
Hersteller und Herstellerteilenummern für andere Händler. Die Teile, die auch bei JLCPCB-Bestückung von Hand gelötet
werden, stehen in [SHOPPING.md](SHOPPING.md#mainboard-mit-sensorknoten). Die Sensorplätze, die laut `NODES` in
`mainboard.py` leer bleiben, nicht bestücken (siehe oben).

**Was Reflow braucht:** die Sensirion-Sensoren SHT45 (DFN-4, U211, U221, U231, U241), SGP41 (DFN-6, U213, U223, U233)
und SCD41 (U232) haben ihre Anschlüsse unter dem Gehäuse; sie gehen nur mit Lotpaste und Reflow-Ofen, Heizplatte oder
Heißluft. Der SCD41 verträgt laut JLCPCB nur Mitteltemperatur-Lotpaste: entweder das ganze Panel damit
löten oder ihn nach dem normalen Reflow einzeln mit Niedertemperatur-Paste und Heißluft nachsetzen. Alles andere geht mit feiner Spitze und Flussmittel auch von Hand: TQFP-48 (AVR128DA48, Raster 0,5 mm, am
besten durch Ziehlöten), TSSOP-24, SOIC, SOT-23, SOD-123, 0603, 0805 und 1206.

**Reihenfolge:** Paste drucken, alle SMD-Teile setzen, im Reflow löten, danach die bedrahteten Teile von Hand.

**Sensoren:** Lötprofil, Lagerung, Reinigung und Rekonditionierung nach dem Löten stehen in den „Handling
Instructions“ von Sensirion für SHT4x, SGP4x und SCD4x; diese Vorgaben gelten vor den Angaben der Lotpaste. Die
Sensoren nicht waschen, kein Flussmittelentferner und kein Schutzlack auf die Sensoren; vor dem Lackieren des
Mainboards Sensoröffnungen und Steckverbinder abdecken.

## SDP810-Träger (nackte Leiterplatte)

1. `sdp810-carrier/fabrication/sdp810-carrier-gerber.zip` hochladen (80,1 × 40,1 mm).
2. Lagen 2, PCB-Menge 5, Unterschiedliches Design 1, Lieferungsformat Einzelne Leiterplatte, PCB-Dicke 1,6 mm,
   Oberflächenfinish bleifreies HASL, Kupfer außen 1 oz, Via-Abdeckung Mit Zelt (oder Gefüllt, wenn nicht wählbar),
   Bestellnummer entfernen: Markierung entfernen; alles andere auf Standard. Keine Bestückung.

C1/C2 nehmen einen 0805- oder einen bedrahteten Kondensator (Rastermaß 5,08 mm). Die beiden SDP810-125Pa werden
getrennt gekauft, siehe [SHOPPING.md](SHOPPING.md#sdp810-träger).

## PCBWay

Die normale Angebotsseite „PCB Prototype“ (Quick Order) nehmen. Die Seite „Advanced PCB“ ist der Dienst für hohe
Zuverlässigkeit (IPC Class 3, Medizin, Automobil) und wird nicht gebraucht. PCBWay hat keine deutsche Oberfläche; die
Feldnamen stehen deshalb auf Englisch.

| Feld | Mainboard-Panel | SDP810-Träger |
|---|---|---|
| Board type | panel by customer, different design in panel: 2 | single pieces |
| Size | 142,7 × 124,4 mm (mit Kantenschienen) | 80,1 × 40,1 mm |
| Quantity | 5 | 5 |
| Layers | 4 | 2 |
| Material | FR-4, TG150 (kostenloses Upgrade) | FR-4, TG150 |
| Thickness | 1,6 mm | 1,6 mm |
| Min track/spacing | 5/5 mil (schmalste Bahn 0,15 mm = 5,9 mil) | 6/6 mil |
| Min hole size | 0,3 mm | 0,3 mm |
| Solder mask / silkscreen | green / white | green / white |
| Edge connector | no | no |
| Surface finish | immersion gold (ENIG), 1U" | HASL lead free |
| Via process | tenting vias | tenting vias |
| Finished copper | 1 oz, inner copper 1 oz | 1 oz |
| Remove product No. | yes (Aufpreis) oder „specify a location“; bei „no“ steht die Nummer irgendwo im Bestückungsdruck | nach Belieben |
| Customized services / advanced options | keine | keine |
| SMD stencil | no (in der Bestückung enthalten) | no |

Bestückung (nur Mainboard) unter „Assembly Service“:

| Feld | Wert |
|---|---|
| Option | Turnkey (PCBWay kauft die Teile) |
| Board type | panelized PCBs |
| Assembly side(s) | top side |
| Quantity | Anzahl der Panels; PCBWay fragt nach Einzelplatinen, also in der Bemerkung angeben: „one panel = 1 mainboard + 4 sensor nodes“ |
| Contains sensitive components | **yes**: SHT45, SGP41 (Feuchte- und Gassensoren, nicht waschen, nicht lackieren); in der Bemerkung: „SHT45, SGP41: humidity/gas sensors, no washing, no coating“ |
| Accept alternatives made in China | nur für Widerstände und Kondensatoren (in der Bemerkung: „alternatives accepted for resistors and capacitors only“) |
| Function test / firmware loading | no |
| Number of unique parts | 86 (53 bei nur SMD) |
| Number of SMD parts | 140 |
| Number of BGA/QFP parts | 1 (AVR128DA48 TQFP-48), dazu die DFN/LGA-Sensoren |
| Number of through-hole parts | 35 (0 bei nur SMD) |

Dateien: Gerber-ZIP, `p300-mainboard-bom-mpn.csv` (BOM) und `p300-mainboard-jlc-cpl.csv` (Bestückung), siehe
[Andere Hersteller](#andere-hersteller).

## Andere Hersteller

- **Nur Leiterplatte:** jeder Hersteller nimmt das Gerber-ZIP (RS-274X-Gerber, Excellon-Bohrdateien).
- **Bestückung mit Teilen, die der Hersteller einkauft** (z. B. PCBWay, NextPCB): Gerber-ZIP, `<board>-bom-mpn.csv` als
  Stückliste und `<board>-jlc-cpl.csv` als Bestückungsdatei (Spalten Designator, Mid X, Mid Y, Layer, Rotation). Die
  Drehungen sind auf die Bauteilmodelle von JLCPCB korrigiert (`JLC_ROTATION` in `generate.py`); den Hersteller
  bitten, sie gegen den Bestückungsplan zu prüfen. `<board>-assembly.pdf` und `<board>-schematic.pdf` zur Orientierung
  mitschicken.
- Teile ohne LCSC-Nummer (PS2, J18, die Sicherung und ihre Abdeckung) stehen nicht in den JLCPCB-Dateien; bei anderen
  Herstellern lassen sie sich aus `<board>-bom.csv` ergänzen oder von Hand löten.
