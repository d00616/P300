# Einkaufslisten (Reichelt, DigiKey)

Teile, die JLCPCB nicht bestückt, je Platine. Die Bestellnummern sind am 15.11.2026 und 30.11.2026 auf reichelt.de
und digikey.de nachgeschlagen (Preise und Bestand ändern sich, deshalb stehen sie nicht da). „–“ = dort nicht
erhältlich. Einige DigiKey-Links öffnen das Suchergebnis für die genaue Teilenummer. Die Leiterplatten selbst
bestellen: [ORDERING.md](ORDERING.md).

## Mainboard mit Sensorknoten

Das Mainboard und die vier Sensorknoten werden bestückt bestellt; übrig bleiben nur diese Teile:

| Menge | Ref | Teil | Reichelt | DigiKey | Hinweis |
|---|---|---|---|---|---|
| 1 | PS2 | Traco TSR 2-2450 (DC/DC 12 → 5 V, 2 A, SIP-3) | [TSR 2-2450](https://www.reichelt.de/de/de/shop/produkt/dc_dc-wandler_tsr-2_5_v_2000_ma_sil-193097) | [1951-2692-ND](https://www.digikey.de/de/products/detail/traco-power/TSR-2-2450/9383726) | nicht bei LCSC. **Nicht den TSR 2-2450N**: gleiche Belegung, aber seine Pinreihe sitzt außermittig im Gehäuse (6,16/1,44 mm statt 3,89/3,61 mm), das Gehäuse säße dann auf C2/C3 oder R55/R56 |
| 1 | F1 | Sicherung 5 × 20 mm, T 4 A, 250 V, Keramik (Littelfuse 0215004.MXP) | [LITT 0215004.MXP](https://www.reichelt.de/de/de/shop/produkt/feinsicherung_5x20mm_traege_4_a-241924) | [F1697-ND](https://www.digikey.de/de/products/result?keywords=0215004.MXP) | |
| 1 | F1 | Abdeckung mit Klemme für den Sicherungshalter (Schurter 0853.0576) | [SCH 0853.0576](https://www.reichelt.de/de/de/shop/produkt/abdeckkappe_fuer_sicherungshalter_ogn_schwarz-440453) | [486-2021-ND](https://www.digikey.de/de/products/result?keywords=0853.0576) | von Hand aufstecken |
| 1 | U1A/U1B | Seeed Studio XIAO ESP32-C6 (113991254), ohne Stiftleisten | [XIAO ESP32C6](https://www.reichelt.de/de/de/shop/produkt/xiao_esp32c6_wifi_6_bt5_0_zigbee_thread-379732) | [1597-113991254-ND](https://www.digikey.de/de/products/result?keywords=113991254) | die beiliegenden Stiftleisten anlöten |
| 1 | J16 | RTC-Batterie für Raspberry Pi 5 (JST SH 2-polig), optional | [RASP RTC BAT](https://www.reichelt.de/de/de/shop/produkt/raspberry_pi_-_rtc_batterie_fuer_raspberry_pi_5-360117) | – | Pufferung der RTC; vor dem Einstecken die Polung prüfen |
| 1 | J18 | Molex 53047-0210 (PicoBlade 2-polig, stehend), optional | [MOLEX 530470210](https://www.reichelt.de/de/de/shop/produkt/molex_stiftleiste_-_picoblade_-_1x2-polig_-_stecker-186206) | [WM1731-ND](https://www.digikey.de/de/products/result?keywords=0530470210) | alternativer Stecker für eine CR2032 mit Kabel |
| 1 | – | Flachbandkabel AWG 28, 1,27 mm: **10 Adern, wenn du den SDP810-Träger baust**, sonst 6 Adern; 5 m reichen für eine Anlage | 10 Adern: [AWG 28-10G 10M](https://www.reichelt.de/de/de/shop/produkt/flachbandkabel_awg28_10-pol_grau_10m-ring-47652) (EAN 9900000476526, 10-m-Ring) | 10 Adern: [19-3365/10-DS-ND](https://www.digikey.de/de/products/detail/3m/3365-10/22532464), 6 Adern: [3M 3365/06](https://www.digikey.de/de/products/result?keywords=3365%2F06) (Meterware in Fuß, 5 m ≈ 17 ft) | für jeden Sensorknoten 6 Adern (vom 10-adrigen abtrennen); die vollen 10 Adern nur für den SDP810-Träger |
| 4 | – | Pfostenbuchse 2 × 3, 2,54 mm, mit Zugentlastung | [PFL 6](https://www.reichelt.de/de/de/shop/produkt/pfostenbuchse_6-polig_mit_zugentlastung-53153) | [609-2841-ND](https://www.digikey.de/de/products/result?keywords=71600-006LF) | eine je Sensorknotenkabel, auf J30–J33 |
| 1 | J34 | Seeed-Grove-Modul SCD41 (CO₂, 2,4–5,5 V, 101020952) | [DEBO SENS SCD41](https://www.reichelt.de/de/de/shop/produkt/entwicklerboards_-_co2_temp_-_feuchtesensor_scd41-338276) | 1597-101020952-ND | JLCPCB bestückt den SCD41 nicht, deshalb misst ein Modul am Reserve-Sensoranschluss J34 (Abluftseite) das CO₂, im Abluftstrom befestigt. U232 auf Knoten 3 bleibt leer |
| 1 | J34 | Seeed-Grove-Kabel, 4-polig Grove auf 4 Jumper-Buchsen, 30 cm, 5er-Pack (110990028) | [GRV 4PIN F2GRV](https://www.reichelt.de/de/de/shop/produkt/arduino_-_grove_4-pin_female_jumper_zu_grove_4-pin_5er-pack_-191166) | [110990028](https://www.digikey.de/de/products/detail/seeed-technology-co-ltd/110990028/5482559) | auf die Pins von J34: 1 GND schwarz, 2 SDA weiß, 3 +5V rot, 5 SCL gelb. Passen die Einzelbuchsen nicht in den Kragen oder sind 30 cm zu kurz: eine weitere Pfostenbuchse 2 × 3 auf 6 Adern des Flachbandkabels, das Grove-Kabel ans andere Ende gelötet |
| 1 (4 bei einzelnen Knoten) | J233 | Stiftleiste 1 × 4, 2,54 mm, gewinkelt | – | – | Board V4.1: für das CO₂-Modul auf Knoten 3 (1 GND, 2 3,3 V, 3 SCL, 4 SDA). Bei Reichelt/DigiKey nicht nachgeschlagen; jede gewinkelte Standard-Stiftleiste passt. Ersetzt die J34-Zeilen oben |
| 1 | C1 | Elko 220 µF 25 V, 105 °C Long Life, Ø 8 mm, Rastermaß 3,5 mm (Nichicon UHE1E221MPD) | – | 493-1549-ND | 12-V-Puffer; auf den Platinen der ersten Bestellung nicht bestückt, von Hand löten. Bei Reichelt nicht nachgeschlagen |

Das andere Ende jedes 6-adrigen Kabels wird direkt in den Sensorknoten gelötet (J211–J241). Die Buchsen J212, J222
und J232 auf den Knoten 1–3 bleiben leer: vorerst kein Feinstaubsensor (der SGP41 auf dem Außenluftknoten erkennt
Abgase und Rauch). Ein Sensirion SPS30 mit einem 5-poligen JST-ZHR-Kabel (z. B. SparkFun CAB-15108, liegt dem Sensor
nicht bei) lässt sich später einstecken; J242 auf Knoten 4 (Fortluft) ist nicht bestückt.

### Lack und Isolierung

Nach dem Funktionstest und der Isolationsmessung bekommt das Mainboard beidseitig einen Schutzlack, und zwischen seine
Lötseite und den metallenen Träger kommt eine Isolierplatte (Pflicht: die Befestigungsbolzen liegen auf
Schutzleiter). DigiKey hatte am 30.11.2026 weder Lack noch Platte; beides beim Elektronikhändler oder bei Amazon
kaufen.

| Menge | Teil | DigiKey | Hinweis |
|---|---|---|---|
| 1 | Acryl-Schutzlack für Elektronik, z. B. Kontakt Chemie Plastik 70 oder MG Chemicals 419D (Spray oder Pinselflasche) | – | durch Acryl lässt sich für Nacharbeit hindurchlöten; Silikon nur, wenn keine Nacharbeit geplant ist. Sprays reisen als Gefahrgut, ein Laden vor Ort ist einfacher |
| 1 | Abdeckband 10–20 mm, rückstandsfrei und lösemittelbeständig: Polyimid (Kapton) oder ein feines Malerkrepp | [3M 5413, 1/2 in × 36 yd](https://www.digikey.de/de/products/detail/3m/5413-AMBER-1-2IN-X-36YD/59546) | Kapton ist nicht nötig (es braucht man nur gegen Lötwärme); die 3M-Rolle kostet etwa 65 €, billiges Polyimid oder Malerkrepp geht. Steckverbinder deckt man am besten ab, indem man das Kabel oder einen Ersatzstecker aufsteckt |
| 1 | Isolierplatte: Aramidpapier Nomex 410, 0,76 mm, 148 × 210 mm (A5) | – | gewählt am 30.11.2026; Alternativen: Isolierfolie aus Polycarbonat oder Polypropylen 0,25–0,5 mm, UL 94 V-0 (ITW Formex GK, Makrofol). Das Mainboard misst 128,6 × 117,7 mm (L-förmig); auf seinen Umriss plus etwa 5 mm zuschneiden, Löcher nur für die vier Bolzen; die THT-Anschlussdrähte kurz abschneiden, damit sie sie nicht durchstechen. Nomex nimmt etwas Feuchte auf: trocken lagern und trocken einbauen |

Vor dem Lackieren abdecken: alle Steckverbinder, den XIAO und seine Sockel, die Relais, F1, den Summer, J13/J14, die
Testpunkte, JP1 und jeden Sensor (SHT45, SGP41, die SPS30-Buchsen). Die gefrästen Schlitze frei von Lack halten.

## SDP810-Träger

Nackte Leiterplatte, von Hand gelötet. Das Kabel zum Mainboard (J20) entsteht aus dem Flachbandkabel-Ring oben.

| Menge | Ref | Teil | Reichelt | DigiKey | Hinweis |
|---|---|---|---|---|---|
| 2 | U1, U2 | Sensirion SDP810-125Pa (Schlauchanschluss) | – | [1649-1073-ND](https://www.digikey.de/de/products/result?keywords=SDP810-125PA) | Reichelt führt nur die 500-Pa-Version, die einen anderen Messbereich hat |
| 1 | J70 | Wannenstecker 2 × 5, 2,54 mm, gerade | [WSL 10G](https://www.reichelt.de/de/de/shop/produkt/wannenstecker_10-polig_gerade-22816) | [609-1774-ND](https://www.digikey.de/de/products/result?keywords=75869-101LF) | |
| 2 | C1, C2 | Keramikkondensator 100 nF, Rastermaß 5,0/5,08 mm | [X7R-5 100N](https://www.reichelt.de/de/de/shop/produkt/vielschicht-kerko_100_nf_50_100_v_x7r_10_rm_5_0-22865) | [399-14001-ND](https://www.digikey.de/de/products/detail/kemet/C330C104K5R5TA/6562412) | oder 0805 |
| 1 | – | Verlängerung für den schaumstoffisolierten Druckschlauch (etwa 10 cm, Nutzer 11.12.2026): 10 cm Silikonschlauch 4 mm Innendurchmesser (z. B. 4 × 7 oder 4 × 8 mm), ein gerader Schlauchverbinder mit Tüllen für 3–4-mm-Schlauch zum Anschluss an den Originalschlauch, ein Winkel-Schlauchverbinder (90°) für die Umlenkung am Träger (ebenfalls isolieren) und ein Stück Kautschuk-Rohrisolierung (z. B. 9–10 mm Innendurchmesser, etwa 10 mm Wandstärke), längs geschlitzt und über Verlängerung und Verbindungsstelle bis an die Originalisolierung geklebt | – | – | ohne sie erreicht der isolierte Schlauch den Träger nicht und das Gerät lässt sich schwer schließen, siehe [README](README.md#montage-verlängerung-für-den-isolierten-druckschlauch). Der Schlauch misst außen etwa 8–10 mm, etwa 3–5 cm über seiner Isolierung (Nutzer, 11.12.2026). Maße aus den Datenblättern: die Schlauchtülle des SDP810 hat Ø 3,5 mm an der Spitze, Ø 5,2 mm am Wulst und ist etwa 9,7 mm lang (Sensirion SDP8xx Datenblatt V1.1, Fig. 2); für den SDP1000 des Originals empfiehlt Sensirion 3,18–3,8 mm Innendurchmesser (Datenblatt SDP1000, 3.3 Connecting Hose), der Original-Silikonschlauch ist also etwa 3–4 mm innen |
| 2 | – | Pfostenbuchse 2 × 5, 2,54 mm, mit Zugentlastung | [PFL 10](https://www.reichelt.de/de/de/shop/produkt/pfostenbuchse_10-polig_mit_zugentlastung-14571) | [609-1739-ND](https://www.digikey.de/de/products/detail/amphenol-icc-fci/71600-010LF/1002054) | Kabel J20 ↔ J70, 1:1 |
