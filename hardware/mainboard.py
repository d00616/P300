# SPDX-License-Identifier: CERN-OHL-S-2.0 (Hardware-Beschreibung, siehe hw/NOTICE)
"""Eigenes Mainboard für die Pluggit P300 (ersetzt DTH-0003-0804-05 und die Drucksensorplatine).

Konzept und Begründungen: docs/mainboard-konzept.md. Erzeugt mit hw/generate.py.
Platine 128,6 x 80,6 mm (Platz des Original-Mainboards, Scan 300 dpi), Befestigungslöcher Ø 4 mm, ~5,3 mm vom Rand,
Metallbolzen auf Schutzleiter: kupferfreie Zone, NPTH. Stecker an den Original-Positionen.
Koordinaten: Ansicht von oben, Stecker an der oberen Kante, Ursprung oben links. Niederspannung links, Netz rechts.

Aufteilung: AVR128DA48 als Hilfscontroller (Lüfter, Tacho, Relais, NTC, Bedienung, Autarkbetrieb),
Seeed XIAO ESP32C6 im Sockel (WLAN, Home Assistant, I2C-Sensoren); der ESP programmiert den AVR über UPDI.

Stand: erster Entwurf. Platzierung grob, ungeroutet; Bauteilwerte vorläufig, Lieferbarkeit noch nicht geprüft.
"""
import re as _re_mod

from boards import Board, Part

R_SMD = "Resistor_SMD:R_0805_2012Metric"
C_SMD = "Capacitor_SMD:C_0805_2012Metric"
C_SMD_1206 = "Capacitor_SMD:C_1206_3216Metric"
D_SMD = "Diode_SMD:D_SOD-123"
LED_SMD = "LED_SMD:LED_0805_2012Metric"
SOT23 = "Package_TO_SOT_SMD:SOT-23"
HOLE = "MountingHole:MountingHole_3.7mm"  # Bohrung für die Ø-4-mm-Bolzen prüfen
HDR_KK = "Connector_Molex:Molex_KK-254_AE-6410-%02dA_1x%02d_P2.54mm_Vertical"  # senkrecht wie Original (z. B. 22-27-2081)

parts = []
_group = [None]
_near = [None]


def near(ref):
    """Bezugsbauteil für die automatische Platzierung der folgenden Kleinteile."""
    _near[0] = ref


def group(title):
    _group[0] = title
_smd_slots = iter([(140 + 8 * (i % 12), 3 + 8 * (i // 12)) for i in range(300)])  # neben der Platine, Platzierung in KiCad


def add(part):
    part.group = _group[0]
    if part.x >= 135:  # neben der Platine abgelegt -> automatisch in den Niederspannungsbereich setzen
        part.auto = True
        part.near = _near[0]
    parts.append(part)
    return part


def slot():
    return next(_smd_slots)


def at(part, x, y, rot=0):
    """Teil fest setzen statt automatisch platzieren (z. B. Kondensatoren direkt an Reglerpins)."""
    part.x, part.y, part.rot, part.auto = x, y, rot, False
    return part


def r(ref, value, a, b, order=""):
    x, y = slot()
    return add(Part(ref, value, "Device:R", R_SMD, x, y, 0, {"1": a, "2": b}, order=order or "0805, 1 %%, %s" % value))


def c(ref, value, a, b, fp=C_SMD, order=""):
    x, y = slot()
    return add(Part(ref, value, "Device:C", fp, x, y, 0, {"1": a, "2": b},
                    order=order or "MLCC X7R/X5R, %s" % value))


# ---------------------------------------------------------------------------
# Netzseite
# ---------------------------------------------------------------------------
group("Mains input and power supply")
add(Part("J1", "Mains", "Connector_Generic:Conn_01x02", "Connector_Molex:Molex_Mini-Fit_Jr_5566-02A_2x01_P4.20mm_Vertical",
         110.5, 13.3, 180, {"1": "L_IN", "2": "N"}, order="Molex Mini-Fit Jr 2x1 (wie Original J1)"))
add(Part("J2", "Fans/Bypass 230V", "Connector_Generic:Conn_02x04_Top_Bottom",
         "Connector_Molex:Molex_Mini-Fit_Jr_5566-08A_2x04_P4.20mm_Vertical", 102, 13.7, 180,
         {"1": "L_F", "2": "L_F", "3": "L_BYP", "4": "BYP_WINTER", "5": "N", "6": "N", "7": "N"},
         order="Molex Mini-Fit Jr 2x4, 39-28-1083 (wie Original J2): 1 L Abluft, 2 L Zuluft, 3 Bypass braun "
               "(bei jeder Fahrt), 4 Bypass weiß (zu), 5-7 N, 8 frei"))
# F1: Schurter OGN 0031.8201 (LCSC C3204125) mit Kappe 0853.0576 "Reflow-Cover with Clamp" (LCSC C17551896; die
# Klemme hält die Sicherung in der Kappe), von Hand aufstecken (Nutzer 14.11.2026: besserer Berührungsschutz als
# Littelfuse 646 + Kappe 648). Datenblatt Schurter
# "OGN - Fuseholder Blocks & Clips" S. 2: Bohrbild 22,5 mm, Ø 1,3 +0,1; Halter 25 x 9,6 mm, mit Kappe 12,7 mm hoch;
# 500 VAC / 16 A, IEC 60335-1, Überspannungskategorie III, Verschmutzungsgrad 3. Kappe "Covers for OGN, OGN-SMD"
# S. 1 (Variante 0853.0576): 25 x 9,6 x 12,5 mm, also auf der Grundfläche des Halters; mit Kappe 2,5 W / 10 A (T 4 A 5x20: < 1,6 W).
# KiCad-Footprint mit Ø-2,7-Loch für den optionalen Zapfen/Niet in der Mitte. Längs, um 180° gedreht (Nutzer
# 12.11.2026): Pad 1 (L_IN) oben bei y 26,4 (kurzer Weg von J1), Pad 2 (L_F) unten bei y 48,9.
add(Part("F1", "T 4A", "Device:Fuse",
         "Fuse:Fuseholder_Cylinder-5x20mm_Schurter_0031_8201_Horizontal_Open", 122.3, 26.4, 270,
         {"1": "L_IN", "2": "L_F"},
         order="Sicherungshalter Schurter OGN 0031.8201 (5x20, THT), Kappe Schurter 0853.0576 (mit Klemme) von Hand aufstecken; "
               "Sicherung 5x20 T 4 A 250 V (z. B. Littelfuse 0215004.MXP)"))
# RV2/RV3 wie im Original (Foto Netzseite: zwei Varistoren an einem Schutzleiteranschluss; Nutzer 04.11.2026):
# N gegen PE und L gegen PE, Schutz gegen Überspannung zwischen Netz und Erde. PE über den Lötring an H4. Waagerecht
# rechts unter F1: Netz-Pad links (x 116,3), PE-Pad rechts (x 123,8). N vom Netzpfad bei (115/62), L_F von der
# B-Bahn bei x 112,5. Netz-Pads bei x 118,5 (>= 1,4 mm Netzabstand zum N-Pfad bei x 115), PE-Pads bei x 126,
# >= 9 mm von der Bolzenmitte H4 (Metall r 5 + 3 mm). Isolationsmessung: die Varistoren
# leiten ab ~430 V DC -> zwischen Netz und PE mit 250 V messen oder RV2/RV3 abtrennen.
add(Part("RV2", "S10K275", "Device:Varistor", "p300:RV_Disc_D12mm_W4.2mm_P7.5mm_Drill1.0", 118.5, 56.0, 0,
         {"1": "N", "2": "PE"}, order="TDK B72210S0271K101 (S10K275), N gegen PE"))
add(Part("RV3", "S10K275", "Device:Varistor", "p300:RV_Disc_D12mm_W4.2mm_P7.5mm_Drill1.0", 118.5, 62.0, 0,
         {"1": "L_F", "2": "PE"}, order="TDK B72210S0271K101 (S10K275), L gegen PE"))
add(Part("RV1", "S10K275", "Device:Varistor", "p300:RV_Disc_D12mm_W4.2mm_P7.5mm_Drill1.0", 112, 30, 90,
         {"1": "L_F", "2": "N"}, order="TDK B72210S0271K101 (S10K275, 275 V AC, D 10 mm, RM 7,5); D 12 mm wie Original "
                                       "ist bei LCSC nicht gelistet, passt in denselben Footprint"))
# PS1 Mean Well IRM-10-12 (Nutzer 08.11.2026: 10 W statt HLK-PM12 3 W; TÜV-Bauart EN 62368-1, UL, CB, Schutzklasse II,
# Datenblatt IRM-10-SPEC 2025-08-08, Gehäuse 222A 45,7 x 25,4 x 21,5 mm). Waagerecht unter den Relais, gedreht um 180°:
# Netz-Pins rechts (x 111: Pad 2 L oben y 58,15, Pad 1 N unten y 68,9), Ausgang links (x 72,5: Pad 3 -V y 58,15,
# Pad 4 +V y 66,15) an der Niederspannung. Gehäuse x 68,9-114,6, y 54,7-80,1 (Platinenrand 80,6). KiCad-Footprint
# gegen die Zeichnung (Unteransicht) geprüft.
add(Part("PS1", "IRM-10-12", "Converter_ACDC:IRM-10-12", "Converter_ACDC:Converter_ACDC_MeanWell_IRM-10-xx_THT",
         111.0, 68.9, 180, {"2": "L_F", "1": "N", "3": "GND", "4": "+12V_PS"},
         order="Mean Well IRM-10-12 (230 V -> 12 V, 10 W, 0,85 A), LCSC C42418573"))
# Reihenfolge von oben: K4 (Heizregister -> J3 Pin 1/4), K1 (Alarm -> J3 Pin 3/6), K2 (Bypass ein -> K3 COM),
# K3 (Bypass-Richtung). Die beiden J3-Relais oben, passend zu J3: die rechte Pinspalte (1/4, näher am Relaisblock)
# an das obere Relais, die linke (3/6) an das zweite; dessen Leitungen laufen links an K4 vorbei (kreuzungsfrei).
# Umbau 06.11.2026 (Nutzer): alle vier Relais gleich (HF41F/12-ZS, Schmalrelais), Spulen bei x 70-74
# (Niederspannung), Kontakte NC/COM/NO bei x 85/90/95; die Leitungen zu J2 laufen rechts daneben (x 98-103).
RELAY_Y = {"K4": 25.0, "K1": 32.5, "K2": 43.0, "K3": 49.5}  # K2/K3 2,5 mm höher: Platz für PS1 (IRM-10)
group("Relays: alarm, bypass, heater enable")
# K1: Störmelderelais wie im Original (J3 Pin 3/6; Nutzer 06.11.2026). Das Original hat kein Lüfterrelais: vier
# Relais = 2 x Bypass (P1.4/P3.1), potentialfreier Ausgang (P2.2) und Störmelder (docs/firmware-analyse.md,
# Verdrahtungsplan). J2 Pin 1/2 hängen deshalb fest an L_F, die Lüfter werden nur über 0 V gestoppt; allpolig
# abschalten kann das externe Abschaltgerät. K1 wie im Original (Anleitung S. 20, "Optionale externe
# Alarmweiterleitung": J3-3 Input, J3-6 Output, 230 V max. 5 A, schließt bei Störung): COM/NO, zieht nur bei einer
# Störung an. Bei ausgeschaltetem Gerät (Abschalter, Türkontakt) bleibt der Melder still.
add(Part("K1", "HF41F/12-ZS", "Relay:FINDER-34.51", "p300:Relay_SPDT_HF41F_Finder34.51_Vertical", 73.8, RELAY_Y["K1"], 0,
         {"11": "ALARM_COM", "14": "ALARM_NO", "A1": "+12V", "A2": "K1_DRV"},
         order="Hongfa HF41F/12-ZS (6 A, Wechsler, 12 V, 4 kV Spule/Kontakt) (Störmelder, COM/NO), LCSC C157607; "
               "Alternative im selben Footprint: Finder 34.51.7.012"))
# Bypass-Antrieb (Belimo CM230, Auf/Zu-Beschaltung, am Gerät mit dem Original-Board gemessen 05.12.2026):
# braun allein = auf (Sommer), braun + weiß = zu (Winter, weiß hat Vorrang), beide aus = steht.
# K2 schaltet L für jede Fahrt auf braun (J2 Pin 3) und K3 COM; K3 in Ruhe (NC) legt zusätzlich weiß an (zu),
# angezogen trennt K3 weiß (auf). Board V4 hatte braun an K3 NO ("nie beide Adern"): die Klappe schloss nicht.
# K2 und K4 wie K3 als Schmalrelais HF41F (6 A reicht: Bypass-Antrieb wenige VA, K4 nur Freigabekontakt; Spule
# ~0,2 W statt ~0,4 W entlastet PS1). Spule A1 bei x 73,8, Kontakte NC 85,05 (frei) / COM 90,05 / NO 95,05.
add(Part("K2", "HF41F/12-ZS", "Relay:FINDER-34.51", "p300:Relay_SPDT_HF41F_Finder34.51_Vertical", 73.8, RELAY_Y["K2"], 0,
         {"11": "L_F", "14": "L_BYP", "A1": "+12V", "A2": "K2_DRV"},
         order="Hongfa HF41F/12-ZS (6 A, Wechsler, 12 V, 4 kV Spule/Kontakt) (Bypass ein), LCSC C157607; "
               "Alternative im selben Footprint: Finder 34.51.7.012"))
# K3: Wechsler, Schmalrelais 5 mm. Einbaulage laut Hongfa: nicht auf einer Stirnseite bzw. nach unten zeigend.
# Die Platine steht im Gerät senkrecht -> Relais mit der Längsachse waagerecht (entlang x) einbauen.
add(Part("K3", "HF41F/12-ZS", "Relay:FINDER-34.51", "p300:Relay_SPDT_HF41F_Finder34.51_Vertical", 73.8, RELAY_Y["K3"], 0,
         {"11": "L_BYP", "12": "BYP_WINTER", "14": "L_BYP", "A1": "+12V", "A2": "K3_DRV"},
         order="Hongfa HF41F/12-ZS (6 A, Wechsler, 12 V, 4 kV Spule/Kontakt), LCSC C157607; Alternative im selben "
               "Footprint: Finder 34.51.7.012; Ruhestellung = Winter (zu)"))
add(Part("K4", "HF41F/12-ZS", "Relay:FINDER-34.51", "p300:Relay_SPDT_HF41F_Finder34.51_Vertical", 73.8, RELAY_Y["K4"], 0,
         {"11": "HEAT_EN_COM", "14": "HEAT_EN_NO", "A1": "+12V", "A2": "K4_DRV"},
         order="Hongfa HF41F/12-ZS (6 A, Wechsler, 12 V, 4 kV Spule/Kontakt) (potentialfreier Kontakt), LCSC C157607; "
               "Alternative im selben Footprint: Finder 34.51.7.012"))
# J3 wie Original: 1/4 potentialfreier Ausgang (K4), 3/6 Störmelder (K1), 2/5 im Original frei. Pin 6 sitzt oben
# links zwischen Pin 3, Pin 5 und dem Rand; seine Leitung kommt nur über Pin 5 und 2 heraus -> 2/5 liegen auf
# demselben Netz wie Pin 6 (im Originalkabel unbelegt, also unschädlich).
add(Part("J3", "Heater / Alarm",
         "Connector_Generic:Conn_02x03_Top_Bottom",
         "Connector_Molex:Molex_Mini-Fit_Jr_5566-06A_2x03_P4.20mm_Vertical", 78.1, 13.7, 180,
         {"1": "HEAT_EN_COM", "4": "HEAT_EN_NO", "3": "ALARM_COM", "6": "ALARM_NO", "5": "ALARM_NO", "2": "ALARM_NO"},
         order="Molex Mini-Fit Jr 2x3 (wie Original J3): 1/4 potentialfreier Ausgang (Freigabe Heizregister, K4), "
               "3/6 Störmelder (K1 COM/NO, schließt bei Störung), 2/5 mit 6 verbunden"))

# Relais- und Summertreiber: ULN2003A (7 Darlington-Stufen, Freilaufdioden zu COM und Eingangs-Pull-downs eingebaut,
# Relais bleiben aus, solange der AVR startet). Wie im Original-Mainboard. Eingänge 3,3 V reichen für 17-33 mA Spulenstrom,
# an der Spule ~11 V (Anzug ab ~9 V). Ausgänge von oben nach unten wie die Relais: O1 K4, O2 K1, O3 K2, O4 K3, O5/O6 J15,
# O7 Summer. Geprüft 06.11.2026: Relais-, U8- und U7-Reihenfolge (PC7..PC4 -> I1..I4) laufen gleichsinnig, kreuzungsfrei.
# U7 rechts neben dem XIAO (Wunsch Nutzer 04.11.2026): flach, ein überlanges Modul darf darüber ragen; oben wird Platz
# für die NTC-Beschaltung frei. U8 rechts daneben, Pin 1 auf Höhe von U7 Pin 19. Alles um U7 relativ zu U7_X/U7_Y.
U7_X, U7_Y = 39.0, 54.0
U8_X, U8_Y = U7_X + 19.0, U7_Y + 4.195
add(Part("U8", "ULN2003A", "Transistor_Array:ULN2003A", "Package_SO:SOIC-16_3.9x9.9mm_P1.27mm", U8_X, U8_Y, 0,
         {"1": "K4_CTL", "2": "K1_CTL", "3": "K2_CTL", "4": "K3_CTL", "5": "EXT1_CTL", "6": "EXT2_CTL", "7": "BZ_CTL",
          "8": "GND", "9": "+12V",
          # Ohne Kreuzungen (04.11.2026): O1-O4 (Pin 16-13) nach rechts und hoch zu den Relais K4, K1, K2, K3 (oberster
          # Pin zum obersten Relais, dessen Senkrechte am weitesten links); O5/O6 (Pin 12/11) gerade nach rechts zu J15,
          # O7 (Pin 10) zum Summer, COM (Pin 9) zu J15 +12V. Nur der K1-Abgriff (Alarm) an J15 kreuzt (über die Unterseite).
          # 12.11.2026 kurz auf K3/K2/K1/K4 umbelegt, 13.11.2026 zurück (Nutzer): Pin 16..13 = K4, K1, K2, K3.
          "16": "K4_DRV", "15": "K1_DRV", "14": "K2_DRV", "13": "K3_DRV", "12": "EXT1_DRV", "11": "EXT2_DRV",
          "10": "BZ_DRV"},
         order="TI ULN2003ADR (SOIC-16), Basic-Teil"))
at(c("C17", "100n", "+12V", "GND"), U8_X, U8_Y + 6.705, 180)  # Abblockung COM: waagerecht unter U8, +12V zu Pin 9, GND zu Pin 8
# J15: Treiberausgänge für externe Relais (Spule zwischen +12V und dem Ausgang, Freilaufdiode im ULN2003A über COM,
# bis ~100 mA je Ausgang): K4-Treiber (Relais für J3, z. B. wenn K4 nicht bestückt ist) und die freien Ausgänge
# EXT1/EXT2, dazu +3,3 V und +5 V für externe Schaltungen (Wunsch Nutzer 04.11.2026), dazu GND und ein freier
# AVR-Pin PD0 (digital oder ADC 0-3,3 V) über 1k Serienwiderstand R93 (Wunsch Nutzer 04.11.2026). Senkrecht rechts
# neben U8: Pin 6 (EXT1) auf Höhe von U8 Pin 12, Pin 8 (+12V) nah an COM (Pin 9); oben IO und GND, die Leitung von
# PD0 (U7 Pin 20) läuft oberhalb der Treiberleitungen und kreuzt sie nicht.
J15_Y1 = U8_Y + 0.635 - 5 * 2.54
# Pin 4 (+5V) entfällt (Nutzer 13.11.2026: PS2 sitzt jetzt oben, 5 V gibt es an J19 daneben); der Pin bleibt frei.
add(Part("J15", "IO GND 3V3 nc ALM E1 E2 12V", "Connector_Generic:Conn_01x08",
         "Connector_PinHeader_2.54mm:PinHeader_1x08_P2.54mm_Vertical", U8_X + 8.0, J15_Y1, 0,
         {"1": "J15_IO", "2": "GND", "3": "+3V3", "5": "K1_DRV", "6": "EXT1_DRV", "7": "EXT2_DRV",
          "8": "+12V"},
         order="Stiftleiste 1x8 (1 IO/PD0, 2 GND, 3 +3V3, 4 frei, 5 Alarm (K1-Treiber), 6 EXT1, 7 EXT2, 8 +12V) für externe "
               "Relais und Schaltungen, optional bestücken"))
at(r("R93", "1k", "J15_IO_AVR", "J15_IO", order="0805, 1k Serie PD0 -> J15 (ESD-/Kurzschlussschutz)"),
   U8_X + 8.4, J15_Y1 - 3.9, 0).keep_rot = True  # waagerecht über J15 Pin 1 (Nutzer 13.11.2026): K4_DRV (U8 Pin 16) kann zwischen den Pads durch

# ---------------------------------------------------------------------------
# Versorgung Niederspannung (keine Elkos: MLCC; optionaler THT-Elko C1)
# ---------------------------------------------------------------------------
group("Low-voltage supply")
near("PS2")
# JP1: Lötbrücke, im Layout geschlossen. Für die Entwicklung auftrennen und 12 V vom Labornetzteil an J13
# einspeisen; der Ausgang von PS1 wird dann nicht rückgespeist.
# Links neben dem Summer (Wunsch Nutzer 04.11.2026): dort ist seit dem Umzug von J7 Platz, die Beschriftung
# zwischen U8 und J15 bekommt J15. Senkrecht, Pad 1 (+12V_PS) unten.
x, y = 53.6, 75.5  # 1 mm nach links: Platz für BZ1 neben dem größeren PS1
add(Part("JP1", "cut for lab 12V", "Jumper:SolderJumper_2_Bridged", "Jumper:SolderJumper-2_P1.3mm_Bridged_Pad1.0x1.5mm", x, y, 90,
         {"1": "+12V_PS", "2": "+12V"}, order="Lötbrücke (Kupfer, geschlossen) - für die Entwicklung auftrennen"))
# J13 über JP1 zwischen SW1 und BZ1 (SW1 dafür 0,5 mm nach links, seit PS1 = IRM-10): senkrecht, Pin 1 (+12V) unten
add(Part("J13", "12V lab supply", "Connector_Generic:Conn_01x02", "Connector_PinHeader_2.54mm:PinHeader_1x02_P2.54mm_Vertical",
         54.1, 71.4, 180, {"1": "+12V", "2": "GND"}, order="Stiftleiste 1x2 (Einspeisung Labornetzteil, optional bestücken)"))
# Testpunkte
# Feste Plätze (13.11.2026): automatisch gesetzt landeten die Lötaugen auf den festen Leitungen der Unterseite.
# +12V, +3V3 und GND an den unteren Rand (Nutzer 13.11.2026, vorher unter U7 zwischen LEDs und SW1), +5V oben links
# unter U6/C4 (dort gibt es 5 V).
TP_POS = {"+12V": (36.0, 78.6), "+5V": (26.6, 6.3), "+3V3": (33.0, 78.6), "GND": (30.0, 78.6)}
for n, net in enumerate(("+12V", "+5V", "+3V3", "GND"), 1):
    x, y = TP_POS[net]
    add(Part("TP%d" % n, net, "Connector:TestPoint", "TestPoint:TestPoint_THTPad_D1.5mm_Drill0.7mm", x, y, 0, {"1": net},
             order="Testpunkt (Lötauge)"))
# PS2 mit U6 nach oben an den früheren Platz von J16/J18 (Nutzer 13.11.2026): die großen 5-V-Verbraucher sind die
# Sensor-Ports direkt darüber, +12V läuft ohnehin zu J8 herauf. Pins waagerecht bei y 1,5 (Vin x 34,6, GND 37,14,
# Vout 39,68), Gehäuse x 30,2-44,2 / y -2,1 ... 5,4, rechts neben der TWI0-Doppelspur (x 29,0/29,6, Unterseite).
# "Richtig platziert" (Nutzer 13.11.2026, Datenblatt S. 4: keine Leiterbahnen unter dem Wandler): unter dem Gehäuse
# liegen nur die beiden Pin-Anschlüsse, jeweils auf dem kürzesten Weg heraus (+5V 3,6 mm nach oben, +12V 3,9 mm nach
# unten), GND geht am Pin direkt in die Innenlage; der Autorouter ist dort gesperrt.
# Um 180° gedreht (Nutzer 13.11.2026): Vin rechts (x 39,68, genau über J8, von dort kommt +12V), Vout links (x 34,6, zu
# U6 und zur +5V-Schiene der Ports); Gehäuse an derselben Stelle, Pin-Reihe 0,3 mm tiefer (Pins sitzen nicht mittig
# im Gehäuse). C2 (+12V) und C3 (+5V) mit getauscht, je quer über ihrem Pin.
PS2_VOUT_X, PS2_VIN_X, PS2_Y = 34.6, 39.68, 3.8  # 14.11.2026 2 mm tiefer: Platz für I2C über PS2 (Nutzer)
PS2_X = PS2_VOUT_X  # linker Pin (früher Vin), Bezug für Sperrfläche und Leitungen
# C2/C3 seit 14.11.2026 senkrecht genau über ihrem Pin (Pad 1 unten, GND oben): kurze gerade Stiche aus dem Gehäuse
at(c("C2", "22u 25V", "+12V", "GND", fp=C_SMD_1206), PS2_VIN_X, PS2_Y - 6.8, 90).keep_rot = True
# C1 am früheren Platz des Summers neben J13/JP1 (Nutzer 12.11.2026; vorher mitten in den NTC-Leitungen)
# um 90° gedreht, Pin 1 (+) oben (Nutzer 14.11.2026), Gehäuse an derselben Stelle (Mitte x 61,25 / y 72,4)
# Bestückt statt optional (Nutzer 30.11.2026: bei den Gesamtkosten kein Grund zu sparen). Nichicon UHE1E221MPD:
# 220 uF 25 V, 8 x 11,5 mm, RM 3,5, 105 °C / 7000 h, ESR 130 mOhm (DigiKey 493-1549-ND, Abfrage 30.11.2026).
# LCSC-Nummer noch nicht ermittelt: bis dahin von Hand löten; sobald bekannt, in LCSC_BY_REF eintragen.
add(Part("C1", "220u 25V", "Device:C_Polarized", "Capacitor_THT:CP_Radial_D8.0mm_P3.50mm", 61.25, 70.65, 270,
         {"1": "+12V", "2": "GND"}, order="Elko 220 uF 25 V, 105 °C Long-Life, D 8 mm RM 3,5 (Nichicon UHE1E221MPD), "
                                         "Pufferung 12 V"))
# PS2 Traco TSR 2-2450 (Nutzer 08.11.2026: 2 A statt TSR 1-2450, pinkompatibel Vin/GND/Vout im Raster 2,54 mm,
# Leerlauf 1 mA typ.). Nicht bei LCSC: von Hand löten oder JLC Global Sourcing.
# Maße nach Datenblatt TSR 2 (Rev. October 8, 2026, S. 4 "Outline Dimensions", vom Nutzer am 13.11.2026 geliefert):
# 14,0 x 7,5 x 10,1 mm (L x B x H; die früher hier notierten "14,0 mm Höhe" waren die Länge), Pins 2 x 2,54 mm,
# Pin 3 4,5 mm von der Gehäusekante (Pin 1 also 4,42 mm), Pinreihe 3,89 mm von der Vorderseite. Der TSR-1-Footprint
# (11,7 x 7,6 mm, Pins am Rand) passte nicht: eigener Footprint p300:Converter_DCDC_TRACO_TSR-2_THT.
# Datenblatt S. 4: "Avoid routing PCB traces under the converter" -> siehe Platzierung oben (PS2_X).
# Datenblatt S. 1: keine externen Kondensatoren nötig; 22 uF am Eingang empfohlen, wenn der Eingang hart geschaltet wird.
# Bestätigt (Nutzer 13.11.2026, Datenblatt TSR 2): Raster 2,54 mm, Pin 1 = Vin, 2 = GND, 3 = Vout; passt zu Symbol und
# Footprint des TSR 1 (Pad 1 +12V, Pad 2 GND, Pad 3 +5V). Offen: Gehäusemaße des TSR 2 gegen den TSR-1-Footprint.
add(Part("PS2", "TSR 2-2450", "Regulator_Switching:TSR_1-2450", "p300:Converter_DCDC_TRACO_TSR-2_THT",
         PS2_VIN_X, PS2_Y, 180, {"Vin": "+12V", "GND": "GND", "Vout": "+5V"},
         order="Traco TSR 2-2450 (12 V -> 5 V, 2 A, pinkompatibel zur TSR 1); nicht bei LCSC"))
at(c("C3", "22u 25V", "+5V", "GND", fp=C_SMD_1206), PS2_VOUT_X, PS2_Y - 6.8, 90).keep_rot = True
C23_PAD_Y = PS2_Y - 6.8 + 1.4625  # Pad 1 von C2/C3 (unten, am Pin)
# J19: 5 V zum Abgreifen (Nutzer 13.11.2026, ersetzt +5V an J15 Pin 4). Seit 14.11.2026 über U6 (Nutzer): Pin 1 (+5V)
# genau über U6 VIN (Pad 3), gerade Leitung herunter; Pin 2 (GND) links. Der Platz über PS2 bleibt für I2C frei.
J19_X, J19_Y = 25.74, -4.6
add(Part("J19", "5V GND", "Connector_Generic:Conn_01x02", "Connector_PinHeader_2.54mm:PinHeader_1x02_P2.54mm_Vertical",
         J19_X, J19_Y, 270, {"1": "+5V", "2": "GND"},
         order="Stiftleiste 1x2 RM 2,54 (5 V / GND für externe Schaltungen, nicht abgesichert), optional bestücken"))
# 3,3 V auf der Platine selbst (AVR, Sensoren, Pull-ups), unabhängig vom gesteckten ESP-Modul
# links neben PS2. Um 180° gedreht (Nutzer 13.11.2026): VIN/EN rechts zur +5V von PS2, VOUT unten links; Eingangs-C
# rechts daneben (+5V-Pad unten auf Höhe von VIN), Ausgangs-C darunter (+3V3-Pad links unter VOUT)
x, y = 24.6, -1.0
add(Part("U6", "AP2112K-3.3", "Regulator_Linear:AP2112K-3.3", "Package_TO_SOT_SMD:SOT-23-5", x, y, 180,
         {"VIN": "+5V", "EN": "+5V", "GND": "GND", "VOUT": "+3V3"}, order="Diodes AP2112K-3.3 (LDO 600 mA)"))
at(c("C4", "10u", "+3V3", "GND", fp=C_SMD_1206), 24.9, 2.4, 0).keep_rot = True  # Ausgang U6 (Stabilität)
at(c("C7", "1u", "+5V", "GND"), 27.8, -1.0, 90).keep_rot = True  # Eingang U6

# ---------------------------------------------------------------------------
# Controller: AVR128DA48 (Echtzeit, Sicherheit, Autarkbetrieb) + Seeed XIAO ESP32C6 im Sockel (Netzwerk)
# ---------------------------------------------------------------------------
group("Controllers: AVR128DA48 + XIAO (socketed)")
# U7 um 90° gedreht (Pin 1 unten links). Belegung nach der Lage der Ziele:
#   oben (L->R):   PF2 SDA1 | PE3..PE0 NTC T1..T4 | PD6 DAC Heizregister   -> J5 und J8 liegen oben
#   rechts (o->u): PD5 AQ (Ecke oben), PD4 RH, PD3 VOL (J8) | PD2/PD1 P2/P1 (J7) | PD0 -> J15 | PC7..PC4 -> U8 I1..I4; unten PC2..PC0 -> I5..I7
#   links (o->u):  PF3 SCL1 | PF4/PF5 PWM ZU/AB (TCA0 auf PORTF) | RESET, UPDI | PA0/PA1 Tacho AB/ZU | PA2/PA3 frei
#   unten (L->R):  PA4/PA5 USART0 (Alternativ-Pins, zum XIAO unten links) | PA6 Meldung ESP | PA7/PB0 LEDs
#   (04.11.2026 getauscht, seit U7 rechts neben dem XIAO sitzt: so kreuzen sich UART und Tacho nicht)
# Versorgung über Pinnummern: VDD (14, 42) und AVDD (28) heißen im Symbol gleich, über den Namen würde nur ein Pin verbunden
AVR = {"14": "+3V3", "42": "+3V3", "28": "+3V3", "15": "GND", "29": "GND", "43": "GND",
       "UPDI": "UPDI", "~{RESET}/PF6": "AVR_RST",
       "PA4": "UART_A2E", "PA5": "UART_E2A",          # USART0 auf den Alternativ-Pins (unten links, zum XIAO)
       # PA2/PA3 (TWI0) frei seit 14.11.2026: beide SDP810 und die RTC hängen hinter dem TCA9548A (Nutzer)
       "PF2": "SDA", "PF3": "SCL",                    # TWI1: nur zum TCA9548A (Hauptbus, Pull-ups R55/R56)
       "PF4": "FAN_PWM_SUP", "PF5": "FAN_PWM_EXH",      # TCA0 auf PORTF (WO4/WO5)
       "PA0": "TACHO_EXH_IN", "PA1": "TACHO_SUP_IN",    # Event-System -> TCB Input Capture (links, Richtung J4)
       "PA6": "AVR_IRQ", "PA7": "LED_RUN", "PB0": "LED_FAULT",
       "PE3": "NTC_T1_ADC", "PE2": "NTC_T2_ADC", "PE1": "NTC_T3_ADC", "PE0": "NTC_T4_ADC",  # ADC 12 bit, Referenz VDD
       # Analog von oben im Uhrzeigersinn nach Lage der Quellen (04.11.2026): J8 (links) auf die oberen Pins, J7 (rechts
       # daneben) darunter, dann J15-IO -> geordneter Fächer um die Ecke oben rechts ohne Kreuzungen; PD7 (VREFA) frei
       # 13.11.2026 neu sortiert (Nutzer: "ADC Ports nochmal sortieren"): die Teiler stehen rechts neben J8 auf
       # Pinhöhe, von oben VOL (Pin 7), RH (Pin 4), AQ (Pin 2); ihre Leitungen laufen rechts daneben herunter, VOL außen.
       # Kreuzungsfrei um die Ecke: innen AQ an PD5 (Ecke oben), RH an PD4, außen VOL an PD3 (vorher VOL/AQ getauscht)
       "PD6": "HEAT_DAC", "PD5": "AQ_ADC", "PD4": "RH_ADC", "PD3": "VOL_ADC",
       # 13.11.2026 getauscht (Vorschlag Nutzer: anderen Pin wählen): P2 an PD2 (Pin 22, innen), P1 an PD1 (Pin 21,
       # außen) -> beide Leitungen laufen ohne Via und ohne Kreuzung vom Teilerblock unter J7 zu U7
       "PD2": "P2_ADC", "PD1": "P1_ADC",              # J7: alte Drucksensorplatine (analog)
       # Treiber für U8 geschlossen unterhalb der ADC-Pins, in der Reihenfolge der U8-Eingänge (I1..I7):
       "PC7": "K4_CTL", "PC6": "K1_CTL", "PC5": "K2_CTL", "PC4": "K3_CTL",  # rechts über VDD/GND (Pin 14/15)
       "PC2": "EXT1_CTL", "PC1": "EXT2_CTL", "PC0": "BZ_CTL",  # unten rechts, an VDD/GND vorbei; PC3 frei
       "PD0": "J15_IO_AVR",                           # frei für J15 Pin 1 (über R93)
       # J9 (Fernbedienung/Original-COM) am AVR, damit die Grundfunktion samt FB ohne XIAO läuft (Nutzer 04.11.2026):
       # USART2 auf den Standard-Pins PF0 (TX) / PF1 (RX), oben links an U7, Richtung J9. Kein Uhrenquarz nötig (RTC extern).
       "XTAL32K1/PF0": "J9_TX", "XTAL32K2/PF1": "J9_RX",
       "PB5": "BTN",                                   # Taster SW1 gegen GND (interner Pull-up), Pin 9 (Nutzer 13.11.2026, vorher PB2/Pin 6); PB1-PB4 frei
       "VREFA/PD7": "TCA_RST"}                         # oben rechts, Richtung U3
x, y = U7_X, U7_Y
near("U7")
add(Part("U7", "AVR128DA48", "MCU_Microchip_AVR_Dx:AVR128DA48x-xPT", "Package_QFP:TQFP-48_7x7mm_P0.5mm",
         x, y, 90, AVR, order="Microchip AVR128DA48-I/PT (TQFP-48), 3,3 V, interner Takt"))
# Abblockung fest in die pinlosen Ecken von U7 (nah an den Versorgungspins, versperrt keine Signalwege):
# C8 oben links (VDD 42/GND 43 links), C5 oben rechts (AVDD 28/GND 29 oben), C9 unten rechts (VDD 14/GND 15 rechts)
at(c("C8", "100n", "+3V3", "GND"), U7_X - 6.0, U7_Y - 5.5)
at(c("C5", "100n", "+3V3", "GND"), U7_X + 6.0, U7_Y - 5.5)
at(c("C9", "100n", "+3V3", "GND"), U7_X + 7.0, U7_Y + 5.5)  # 1 mm nach rechts (Nutzer 13.11.2026)
at(c("C10", "1u", "+3V3", "GND"), U7_X - 6.0, U7_Y + 5.5)
# Reset-Pull-up waagerecht unter R31 (Nutzer 12.11.2026: um 90° gedreht, +3V3-Via wandert mit): Pad 1 (AVR_RST)
# rechts zu U7, Pad 2 (+3V3) links; die Leitung zu Pin 40 ist fest vorgegeben
# R1, R31, R32 1,5 mm weiter nach links (Nutzer 14.11.2026: mehr Platz an U7): Spalte RPWM_X, Pad 1 rechts bei RPAD_X
RPWM_X = U7_X - 11.2
RPAD_X = RPWM_X + 0.91
at(r("R1", "10k", "AVR_RST", "+3V3", order="0805, Pull-up Reset"), RPWM_X, U7_Y - 0.1, 180).keep_rot = True
# XIAO-Sockel: zwei Buchsenleisten 1x7 (RM 2,54, Abstand 15,24 mm). USB-C zur linken Platinenkante.
# Modul und 3 mm ringsum frei (keepouts): auch ein größeres Modul passt, darunter keine Teile.
XIAO_Y = 48.0  # obere Leiste (5V..D7); untere Leiste 15,24 mm darunter
XIAO_L = {"1": "AVR_IRQ_X", "2": "XIAO_D1", "3": "UPDI_TX", "4": "UPDI_RX", "5": "XIAO_D4", "6": "XIAO_D5",
          "7": "UART_E2A_X"}  # D0..D6 (D1, D4, D5 an J17)
XIAO_R = {"1": "XIAO_5V", "2": "GND", "4": "XIAO_D10", "5": "XIAO_D9", "6": "XIAO_D8",
          "7": "UART_A2E_X"}  # 5V, GND, 3V3, D10, D9, D8, D7 (D8-D10 an J17, J9 seit 04.11.2026 am AVR)
add(Part("U1A", "XIAO D0-D6", "Connector_Generic:Conn_01x07", "Connector_PinSocket_2.54mm:PinSocket_1x07_P2.54mm_Vertical",
         6, XIAO_Y + 15.24, 90, XIAO_L, order="Buchsenleiste 1x7 RM 2,54 (XIAO D0-D6): D0 Meldung vom AVR, D2 UPDI-TX, D3 UPDI-RX, "
                                      "D6 TX zum AVR; D1, D4, D5 an J17"))
add(Part("U1B", "XIAO 5V-D7", "Connector_Generic:Conn_01x07", "Connector_PinSocket_2.54mm:PinSocket_1x07_P2.54mm_Vertical",
         6, XIAO_Y, 90, XIAO_R, order="Buchsenleiste 1x7 RM 2,54 (XIAO 5V, GND, 3V3, D10, D9, D8, D7): D7 RX vom AVR, "
                                   "D8-D10 an J17"))
# SerialUPDI: TX über 1k, RX über 1k an UPDI (R5 begrenzt wie bei der UART den Strom, wenn nur eine Seite versorgt
# ist). Beide fest über dem XIAO-Freiraum neben R3 (Höhe U1B Pin 7), dort dienen sie dem Router als Brücke
# (Vorschlag Nutzer 01.11.2026).
# Umbau 12.11.2026 (Nutzer: nach unten, ohne Vias): R2/R5 senkrecht unter dem Modul direkt über U1A Pin 3 (D2) und
# Pin 4 (D3), Pad 1 (TX/RX) unten am Pin, UPDI oben. Vorher saßen sie über der oberen Leiste, die Leitungen liefen
# quer unter dem Modul durch.
# R6: 1k in AVR_IRQ (XIAO D0), senkrecht direkt über U1A Pin 1 wie R2/R5 (Firmware-Sitzung/Nutzer 14.11.2026): Steckt
# der XIAO nur an USB-C, ist der AVR stromlos, die Firmware startet den Gateway-Modus und treibt D0 als UART-TX
at(r("R6", "1k", "AVR_IRQ_X", "AVR_IRQ", order="0805, 1k Serie AVR_IRQ (D0)"), 6.0, XIAO_Y + 15.24 - 3.64, 90).keep_rot = True
at(r("R2", "1k", "UPDI_TX", "UPDI", order="0805, SerialUPDI: TX über 1k"), 6 + 2 * 2.54, XIAO_Y + 15.24 - 3.64, 90).keep_rot = True
at(r("R5", "1k", "UPDI_RX", "UPDI", order="0805, SerialUPDI: RX über 1k"), 6 + 3 * 2.54, XIAO_Y + 15.24 - 3.64, 90).keep_rot = True
# UART AVR <-> XIAO je über 1k am XIAO: begrenzt den Strom in die Schutzdioden, wenn nur eine Seite versorgt ist
# (XIAO über USB-C an, Mainboard aus), und gibt dem Router eine Brücke (Vorschlag 0 Ohm des Nutzers, 01.11.2026)
# R4 senkrecht rechts neben U1A Pin 7 (D6): darunter bleibt die Zeile für die Beschriftung von J17 frei
# Umbau 12.11.2026 (Nutzer): R4 waagerecht rechts an U1A Pin 7 (D6), R3 senkrecht direkt unter U1B Pin 7 (D7, unter
# dem Modul); beide Leitungen laufen ohne Via auf der Oberseite zu U7 (Pin 1 bzw. 48). UPDI kreuzt die UART zwischen
# den Pads von R3 (Brücke).
at(r("R4", "1k", "UART_E2A_X", "UART_E2A", order="0805, 1k Serie UART ESP -> AVR"), 6 + 6 * 2.54 + 3.56, XIAO_Y + 15.24, 0).keep_rot = True
at(r("R3", "1k", "UART_A2E", "UART_A2E_X", order="0805, 1k Serie UART AVR -> ESP"), 6 + 6 * 2.54, U7_Y + 1.15, 90).keep_rot = True  # Mitte auf der UPDI-Linie unter R1: UPDI läuft gerade zwischen den Pads durch
near("U1B.1")
# fest über dem 5-V-Pin des XIAO, um 180° gedreht: XIAO_5V-Pad rechts zu D6 (Wunsch Nutzer 01.11.2026)
at(c("C15", "22u 25V", "XIAO_5V", "GND", fp=C_SMD_1206, order="Stützkondensator 5 V am XIAO (Spitzenstrom beim Senden)"),
   7.47, 41.93, 180).keep_rot = True
# SW1: Taster (Nutzer 07.11.2026) an PB5 (U7 Pin 9 seit 13.11.2026, vorher PB2/Pin 6) statt am Reset-Pin (Pin 40 liegt zwischen fest
# verlegten Leitungen). Gegen GND, interner Pull-up. Firmware: kurz drücken = Neustart (Software-Reset), lange (10 s)
# = WLAN/Login des XIAO zurück, beim Einschalten gedrückt = Werksreset (wie der Resetknopf des Originals). Der frühere
# Werksreset-Jumper J19 entfällt (Nutzer 08.11.2026: SW1 reicht). Hängt die
# Firmware, greift der Watchdog. THT 6 x 6 mm, mit Hausmitteln lötbar. Fest unter U7 rechts neben den LEDs (freies
# Feld x 45,2-52,8 / y 60,6-70,1 zwischen D91, TP3, U8 und J13), um 90° gedreht.
# 14.11.2026 (Nutzer): um 90° zurückgedreht, Pin 1 (BTN) in der oberen Reihe, Gehäusemitte auf der Höhe von JP1
add(Part("SW1", "Reset", "Switch:SW_Push", "Button_Switch_THT:SW_PUSH_6mm_H5mm", 43.4, 73.25, 0, {"1": "BTN", "2": "GND"},
         order="Taster 6 x 6 mm THT (SOFNG TS-1102-5516, LCSC C183624; Lieferbarkeit prüfen, jeder 6x6-THT-Taster "
               "passt): Neustart / Werksreset des AVR"))
# UPDI-Anschluss für einen externen Programmer (Entwicklung, Notfall)
add(Part("J14", "UPDI", "Connector_Generic:Conn_01x03", "Connector_PinHeader_2.54mm:PinHeader_1x03_P2.54mm_Vertical",
         13.0, 74.6, 90, {"1": "+3V3", "2": "UPDI", "3": "GND"},  # unter J17 (Nutzer 04.11.2026: J14 nach unten)
         order="Stiftleiste 1x3 (UPDI: 3V3, UPDI, GND)"))
# J17: alle freien XIAO-Pins auf eine Stiftleiste direkt unter U1A, zum Anschließen von Erweiterungen und Tests
# (Wunsch Nutzer 04.11.2026). Direkt am ESP32-C6 (3,3-V-Pegel, nicht 5-V-fest, ohne Schutz): nur für Aufbauten im
# Gerät, nicht für lange Leitungen nach draußen (dafür J9 bzw. J15). D8-D10 kommen von der oberen Leiste U1B.
# Umbelegt (Nutzer 14.11.2026): Pin 4 D10, 5 D5, 6 D9, 7 D8. D5 (U1A Pin 6) liegt genau über Pin 5 (gerade Leitung
# oben), D10/D9/D8 kommen von U1B auf der Unterseite in derselben Reihenfolge an wie oben (kreuzungsfrei).
add(Part("J17", "3V3 D1 D4 D10 D5 D9 D8 GND", "Connector_Generic:Conn_01x08",
         "Connector_PinHeader_2.54mm:PinHeader_1x08_P2.54mm_Vertical", 9.0, 69.6, 90,
         {"1": "+3V3", "2": "XIAO_D1", "3": "XIAO_D4", "4": "XIAO_D10", "5": "XIAO_D5", "6": "XIAO_D9", "7": "XIAO_D8",
          "8": "GND"},
         order="Stiftleiste 1x8 (XIAO: 1 3V3, 2 D1, 3 D4, 4 D10, 5 D5, 6 D9, 7 D8, 8 GND), optional bestücken"))
# D6 waagerecht rechts neben C15 auf dessen Höhe (Nutzer 14.11.2026: um 90° gedreht, an C15 Pad 1 ausgerichtet):
# Kathode (XIAO_5V) links direkt an C15 Pad 1, Anode (+5V) rechts; das +5V-Via des Stamms sitzt darüber
D6_X = 12.2
add(Part("D6", "B5819W", "Device:D_Small", D_SMD, D6_X, 41.93, 0, {"1": "XIAO_5V", "2": "+5V"},
         order="Schottky B5819W: 5 V zum XIAO, keine Rückspeisung über dessen USB-C")).keep_rot = True

# ---------------------------------------------------------------------------
# Lüfter (J4 wie Original): PWM 0/12 V über einen N-MOSFET mit Pull-up, wie im Datenblatt des Lüfters
# ---------------------------------------------------------------------------
# Umbau 15.11.2026 (Nutzer: "Baue die Schaltung um", nach dem Produktdatenblatt R3G190-RC05-03, 2016-04-29, S. 4):
# Der Steuereingang nimmt 0-10 V oder PWM 1-10 kHz (intern 47k in Reihe, 47k || 1 uF gegen GND, Schnittstelle 0-12 V);
# 100 % PWM = n max, 10 % = n min, < 10 % = aus. Beispielschaltung dort: NPN mit offenem Kollektor, Pull-up von 15 V
# (I max 10 mA), 12-V-Z-Diode. Hier: N-MOSFET AO3400A (schaltet mit 3,3 V voll), Pull-up 4,7k von +12 V (2,6 mA;
# die Z-Diode entfällt, weil der Pull-up schon an 12 V hängt). Das Original-Mainboard gibt die PWM ebenfalls direkt aus
# (BC847 + HEF4093 an den 10 V des Lüfters, P300-ESP32 docs/wartung.md, Thread 502266).
# Gate-Pull-up 10k nach 3,3 V: solange der AVR-Pin nach dem Reset hochohmig ist, leitet der MOSFET, J4 liegt auf 0 V
# und der Lüfter steht. Logik invertiert: AVR-Pin High = 0 V am Lüfter, Low = 12 V. R31/R32 (100 Ohm) direkt am AVR
# dämpfen die Flanken auf der langen Gate-Leitung. Vorher (bis 15.11.2026): Optokoppler LTV-817, danach kurz eine
# LM2904-Stufe für echte 0-10 V; braucht ein künftiger Lüfter echte 0-10 V, gibt es dafür eine Zusatzplatine (Nutzer).
# Die Steuerschnittstelle der Lüfter ist SELV und sicher vom Netz getrennt, ihre Masse liegt an GND (J4 Pin 4/8). Die
# +10-V-Ausgänge der Lüfter (J4 Pin 3/7) bleiben unbenutzt.
group("Fans (J4)")
add(Part("J4", "Fan control", "Connector_Generic:Conn_01x08", HDR_KK % (8, 8), 10.0, 31.2, 90,
         {"1": "TACHO_EXH", "2": "SET_EXH", "4": "GND",
          "5": "TACHO_SUP", "6": "SET_SUP", "8": "GND"},
         order="Molex KK 254 senkrecht 1x8 (22-27-2081) wie Original; "
               "Pin 1 innen"))
# MOSFET-Stufen am früheren Platz des Optokopplers U11 unter J4, je Kanal in einer Spalte (Abluft links, Zuluft
# rechts): oben Pull-up 4,7k (SET-Pad links, +12V rechts), darunter der MOSFET um 90° gedreht (Drain oben, Gate unten
# links, Source unten rechts), unten der Gate-Pull-up (Gate-Pad links). Links bleibt Platz für D6/C15 des XIAO.
FAN_COL = {"EXH": 16.6, "SUP": 21.0}
FAN_ROW = (34.8, 37.8, 40.75)  # Pull-up, MOSFET, Gate-Pull-up
# Tacho links neben J4: Pull-up, 1k in Reihe, 100 nF; die Tacholeitungen laufen am linken Rand nach unten.
FAN = {  # Lüfter: (R Gate, Drehung, R Pull-up Tacho, R Tacho, C Tacho)
    # Tacho-Beschaltung (Nutzer 12.11.2026): alles in einer Spalte x 5,3 links neben J4, von oben Pull-up, 1k, 100 nF,
    # alle senkrecht. Der Tacho-Pin (J4 Pin 1 bzw. 5) trifft waagerecht genau zwischen Pull-up und 1k auf die Spalte,
    # von dort gerade nach unten zum Kondensator (vorher Pull-up versetzt, 1k quer: Haken an J4 Pin 5).
    "EXH": ((RPWM_X, U7_Y - 2.1), 180, (5.3, 29.52), (5.3, 32.89), (5.3, 36.28)),
    "SUP": ((RPWM_X, U7_Y - 4.1), 180, (5.3, 19.36), (5.3, 22.73), (5.3, 26.12)),
}
FAN_REFS = {"EXH": ("R31", "Q11", "R33", "R39"), "SUP": ("R32", "Q12", "R34", "R40")}
TACHO_TRACKS = []
for n, (fan, pwm, tacho) in enumerate((("EXH", "FAN_PWM_EXH", "TACHO_EXH_IN"), ("SUP", "FAN_PWM_SUP", "TACHO_SUP_IN")), 1):
    rgate, rgate_rot, rpu, rtach, ctach = FAN[fan]
    r_s, q, r_pu, r_gpu = FAN_REFS[fan]
    col = FAN_COL[fan]
    at(r(r_s, "100", pwm, "FAN_G_%s" % fan, order="0805, 100 Ohm Gate-Vorwiderstand (Flanken)"), rgate[0], rgate[1],
       rgate_rot)
    at(r(r_pu, "4k7", "SET_%s" % fan, "+12V", order="0805, 4,7k Pull-up Steuereingang nach 12 V (2,6 mA, max. 10 mA)"),
       col, FAN_ROW[0], 0).keep_rot = True
    at(add(Part(q, "AO3400A", "Transistor_FET:AO3400A", "Package_TO_SOT_SMD:SOT-23", 0, 0, 0,
                {"1": "FAN_G_%s" % fan, "2": "GND", "3": "SET_%s" % fan},
                order="N-MOSFET AO3400A (SOT-23, logic level): PWM 0/12 V an den Steuereingang des Lüfters")),
       col, FAN_ROW[1], 90).keep_rot = True
    at(r(r_gpu, "10k", "FAN_G_%s" % fan, "+3V3", order="0805, Gate-Pull-up: Lüfter aus, solange der AVR-Pin hochohmig ist"),
       col, FAN_ROW[2], 0).keep_rot = True
    at(r("R%d" % (34 + n), "10k", "TACHO_%s" % fan, "+3V3", order="0805, Pull-up Tacho (Open Collector)"),
       rpu[0], rpu[1], 90).keep_rot = True  # Tacho-Pad unten
    at(r("R%d" % (36 + n), "1k", "TACHO_%s" % fan, tacho), rtach[0], rtach[1], 270).keep_rot = True  # Tacho-Pad oben
    at(c("C%d" % (36 + n), "100n", tacho, "GND"), ctach[0], ctach[1], 270).keep_rot = True
    _ty = rpu[1] + 1.68  # Höhe des J4-Pins, mittig zwischen Pull-up und 1k
    TACHO_TRACKS.append(("TACHO_%s" % fan, [(10.0, _ty), (5.3, _ty)]))
    TACHO_TRACKS.append(("TACHO_%s" % fan, [(5.3, rpu[1] + 0.91), (5.3, rtach[1] - 0.91)]))
    TACHO_TRACKS.append((tacho, [(5.3, rtach[1] + 0.91), (5.3, ctach[1] - 0.95)]))

# ---------------------------------------------------------------------------
# Temperaturen (J5, im Original J5/J6): NTC ~2,7 kOhm gegen GND, Referenzwiderstand 0,1 % nach 3,3 V, ADC des AVR
# ---------------------------------------------------------------------------
# Im Original J5 (2-polig, T1) und J6 (6-polig, T2-T4) Stirn an Stirn, darauf steckt EIN 8-poliger Stecker
# (Angabe Nutzer 01.11.2026; der Pluggit-Verdrahtungsplan zählt J6 als Pins 3-8). Deshalb eine 8-polige Leiste im
# durchgehenden Raster 2,54 mm (vorher lagen J5 Pin 2 und J6 Pin 1 2,76 mm auseinander, gemessen aus dem Scan).
group("Temperatures (J5)")
add(Part("J5", "NTC T1-T4", "Connector_Generic:Conn_01x08", HDR_KK % (8, 8), 19.2, 27.1, 90,
         {"1": "NTC_T1", "2": "GND", "3": "NTC_T2", "4": "GND", "5": "NTC_T3", "6": "GND", "7": "NTC_T4", "8": "GND"},
         order="Molex KK 254 senkrecht 1x8 RM 2,54 (22-27-2081), ersetzt J5+J6 des Originals"))
near("J5")
# ESD: 100 nF am Teilerpunkt (Steckerseite) fängt einen Impuls zuerst ab, 1 kOhm in Reihe begrenzt den Rest
# auf wenige mA in der Schutzdiode des ADC-Pins (Messfehler durch Leckstrom typ. < 0,002 K, max. ~0,03 K)
# je Fühler eine Reihe auf Höhe seines Pins: Referenzwiderstand darüber, Kondensator darunter (Teilerpunkt am Stecker)
NTC_PIN_Y = {1: 27.1, 2: 22.02, 3: 16.94, 4: 11.86}  # J5 Pin 1/3/5/7
NTC_ADC_PIN = {1: "33", 2: "32", 3: "31", 4: "30"}  # PE3..PE0 an U7
# Umbau 13.11.2026 (Nutzer): drei senkrechte Spalten dicht rechts an J5 (Hof endet bei x 22,62): Referenz (x 23,7,
# +3V3 oben), Kondensator (x 25,65, GND oben), Reihenwiderstand (x 27,6, ADC unten). Die Teilerpads aller drei liegen
# genau auf Pinhöhe: die Leitung vom J5-Pin ist eine gerade Linie durch alle drei Pads, ADC geht unten weiter zu U7.
for i in range(1, 5):
    y = NTC_PIN_Y[i]
    at(r("R%d" % (40 + i), "2k7 0.1%", "+3V3", "NTC_T%d" % i, order="0805, 2,7 kOhm 0,1 %, 25 ppm"),
       23.7, y - 0.9125, 270).keep_rot = True  # Pad 2 (NTC) unten auf Pinhöhe
    at(c("C%d" % (40 + i), "100n", "NTC_T%d" % i, "GND"), 25.65, y - 0.95, 90).keep_rot = True  # Pad 1 (NTC) unten
    at(r("R%d" % (44 + i), "1k", "NTC_T%d" % i, "NTC_T%d_ADC" % i, order="0805, 1 %, 1k: ESD-Strombegrenzung ADC-Pin"),
       27.6, y + 0.9125, 270).keep_rot = True  # Pad 1 (NTC) oben auf Pinhöhe

# ---------------------------------------------------------------------------
# I2C am AVR (seit 14.11.2026): nur TWI1 zum TCA9548A; dahinter beide SDP810 (Kanal 0/1), RTC (Kanal 2), 5 Sensor-Ports.
# Die Regelgrößen hängen damit nicht an den langen Sensorkabeln; der AVR kann den TCA zurücksetzen.
# ---------------------------------------------------------------------------
group("I2C: SDP810, multiplexer, sensor ports")
# Pull-ups und ESD-Schutz fest direkt unter SCL (Pin 3) und SDA (Pin 5) der jeweiligen Buchse (Pin 1 der Buchse bei HDR_X0 + 18 * n)
HDR_X0, PU_Y = 16.9, -10.1  # Pin 1 von J20 (links davon J9)
PU_J20 = PU_Y + 1.2  # Pull-ups/ESD unter J20 1,2 mm tiefer (Nutzer 13.11.2026): mehr Platz für die Kreuzungen darüber
# Zwei Reihen: unten J9, J20, J30, J31 (Pins y -16,73), oben J32, J33, J34 über J20, J30, J31 (Pins y -30,3).
# Pull-ups/ESD der oberen Reihe zwischen den Reihen (y -24,8, Sperrflächen stoßen an), Platinenkante oben y -37,1.
ROW_UP, PU_UP = -30.3, -24.8


SENSOR_X0 = 39.9  # Pin 1 von J30, direkt rechts neben J20 (Sperrflächen 1,6 mm auseinander), Raster 18 mm


PORT_TRACKS = []  # (x Pin 1, y Pull-ups, SDA, SCL) je Sensor-Port, für die festen Leitungen Stecker -> Pull-up -> ESD


def pullups(x1, sda_ref, sda, scl_ref, scl, esd_ref, y=PU_Y):
    """Pull-ups und ESD-Schutz unter einer 2x3-Buchse mit Pin 1 bei x1 (SDA an Pin 2 links, SCL an Pin 5 rechts)."""
    at(r(sda_ref, "4k7", sda, "+3V3"), x1 - 1.0, y, 90).keep_rot = True  # Pad 1 (Signal) unten, +3V3 oben
    at(r(scl_ref, "4k7", scl, "+3V3"), x1 + 6.08, y, 90).keep_rot = True
    PORT_TRACKS.append((x1, y, sda, scl))
    # ESD-Schutz (Kabel verlassen die Platine) für SDA und SCL, Klemmung gegen GND und +3V3 (VP über die
    # +3V3-Innenlage); zwischen den Pull-ups. Die 5-V-Adern nicht: sie würden über VP in die 3,3 V einspeisen.
    add(Part(esd_ref, "SRV05-4", "Power_Protection:SRV05-4", "Package_TO_SOT_SMD:SOT-23-6",
             # IO2 (Pad 3, unten links) = SDA, IO3 (Pad 4, unten rechts) = SCL (12.11.2026): jede Leitung kommt auf
             # ihrer Seite an; vorher lag SCL auf der linken Padreihe und lief im Bogen um den Baustein
             x1 + 2.54, y, 0, {"IO2": sda, "IO3": scl, "VP": "+3V3", "VN": "GND"},
             order="ProTek SRV05-4-P-T7 (ESD-Schutz 4 Leitungen, 3,5 pF, SOT-23-6), Preferred Extended ohne Rüstgebühr"))


# J20 (2x5, beide SDP810-Busse in einem Flachbandkabel)
# Seit 14.11.2026 hinter dem TCA9548A (Nutzer). Zweiter Schritt am selben Tag (Nutzer: "SDP810 an Sensor 1 und Sensor
# 3, keine Konflikte mit Adressen"): die SDP810 (0x25) teilen sich den Kanal mit einem Sensor-Port, dessen Node nur
# 0x44/0x59/0x62/0x69 belegt. Abluft (J20 Pin 2/9) auf Port 0 (Sensor 1, J30, Kanal 7), Zuluft (J20 Pin 4/7) auf Port 2
# (Sensor 3, J32, Kanal 6). J30 liegt rechts neben, J32 direkt über J20: kurze Wege, keine Leitungen mehr zur
# Unterseite von U3 (dort kreuzten sie den Hauptbus). Die Kanäle 0 und 1 bleiben frei.
# Die Pull-ups an J20 (R50/R51/R53/R54) entfallen (Nutzer 14.11.2026): der Kanal hat die Pull-ups seines Ports
# (R100/R101 bzw. R104/R105). Der ESD-Schutz U20 entfällt ebenfalls (Nutzer 14.11.2026): dieselben Netze sind an J30
# (U30) und J32 (U32) geschützt, 1-2 cm entfernt; das Kabel bleibt im Gerät. Ohne U20 entfallen auch die festen Bahnen
# zwischen den Pins von J20.
SDP_PORT_EX, SDP_PORT_SU = 0, 2
J20_SDA_EX, J20_SCL_EX = "SDA%d" % SDP_PORT_EX, "SCL%d" % SDP_PORT_EX
J20_SDA_SU, J20_SCL_SU = "SDA%d" % SDP_PORT_SU, "SCL%d" % SDP_PORT_SU
# TCA9548A im Streifen oben direkt unter den Sensor-Ports: kurze Kanalleitungen, nur der Hauptbus läuft vom AVR hoch
x, y = 49.5, -4.0  # unter J30/J31
tca = {"VCC": "+3V3", "GND": "GND", "SDA": "SDA", "SCL": "SCL", "A0": "GND", "A1": "GND", "A2": "GND",
       "~{RESET}": "TCA_RST"}
# Kanäle 7..4 liegen auf der Gehäuseseite zu den Steckern (von links Kanal 7, 6, 5, 4), Kanal 3 unten rechts.
# Zuordnung nach der Lage der Ports (13.11.2026, Vorschlag Nutzer "Reihenfolge der U3-Ports prüfen"): J30 (links
# unten) an Kanal 7 (links), J32 und J33 (obere Reihe, ihre Leitungen kommen zwischen J30 und J31 herunter, J32 innen)
# an Kanal 6 und 5, J31 (rechts unten, kommt von rechts) an Kanal 4 (rechts), J34 (Reserve) an Kanal 3. Vorher Port n an
# Kanal 7 - n: J31 musste dabei über die Leitungen von J32/J33 hinweg. Netze SDAn/SCLn zählen nach Port.
# Firmware: firmware/avr/src/sensors.c (TCA_CHANNEL).
TCA_CHANNEL = (7, 4, 6, 5, 3)  # Port 0..4 (J30..J34) -> Kanal
for n, ch in enumerate(TCA_CHANNEL):
    tca["SD%d" % ch] = "SDA%d" % n
    tca["SC%d" % ch] = "SCL%d" % n
# RTC hinter den Multiplexer (Nutzer 14.11.2026), Kanal 2 (Pin 8/9) statt Kanal 3 (Pin 10/11): die Leitungen von J34
# kommen von rechts um U3 an Pin 10/11 und kreuzen so die RTC-Leitungen nicht. Die SDP810 (J20) teilen sich die Kanäle
# der Ports 0 und 2 (siehe J20 oben); Kanal 0 und 1 bleiben frei.
# Firmware: firmware/avr/src/sensors.c (TCA_CHANNEL, SDP_PORT_*, TCA_CH_RTC).
TCA_CH_RTC = 2
tca["SD%d" % TCA_CH_RTC], tca["SC%d" % TCA_CH_RTC] = "SDA_RTC", "SCL_RTC"
add(Part("U3", "TCA9548A", "Interface_Expansion:TCA9548APWR", "Package_SO:TSSOP-24_4.4x7.8mm_P0.65mm", x, y, 90, tca,
         order="TI TCA9548APWR (I2C 0x70)"))
near("U3")
c("C6", "100n", "+3V3", "GND")
r("R52", "10k", "TCA_RST", "+3V3")
# Pull-ups des Hauptbusses (U7 <-> U3, seit 14.11.2026 sonst nichts daran) fest links neben den Vias, an denen der Bus
# unter PS2 von der Unterseite nach oben wechselt (siehe MAIN_I2C), +3V3-Pad jeweils links
at(r("R55", "4k7", "SCL", "+3V3"), 30.6, 8.75, 180).keep_rot = True  # Pad 1 (SCL) rechts
at(r("R56", "4k7", "SDA", "+3V3"), 30.6, 10.75, 180).keep_rot = True  # Pad 1 (SDA) rechts
# RTC (Nutzer 04.11.2026): Grundfunktion samt Zeitprogramm und Wochenkalibrierung im AVR, auch ohne XIAO/WLAN.
# Analog Devices (Maxim) DS3231MZ+ im SO-8 (Nutzer 04.11.2026: von Hand lötbar, statt RV-3028-C7 im 3,2-mm-Gehäuse):
# MEMS-Oszillator eingebaut (kein Quarz), ±5 ppm, eigener VBAT-Eingang mit automatischer Umschaltung, I2C 0x68.
# Seit 14.11.2026 hinter TCA-Kanal 2 (vorher direkt an TWI1). Pinbelegung aus dem KiCad-Symbol Timer_RTC:DS3231MZ
# (1 32KHZ, 2 VCC, 3 INT/SQW, 4 RST, 5 GND, 6 VBAT, 7 SDA, 8 SCL). 32KHZ, INT/SQW und RST (Open-Drain) bleiben offen;
# den 32-kHz-Ausgang schaltet die Firmware ab. 100 nF an VCC und an VBAT, 470 Ohm Schutzwiderstand zur Zelle.
# Gehäuse 8-SO bestätigt (Nutzer 13.11.2026), passt zum Footprint SOIC-8 3,9 x 4,9 mm, Raster 1,27 mm. Die Pinbelegung
# stammt weiter aus dem KiCad-Symbol; das Datenblatt liegt nicht im Quellenordner (Download von analog.com automatisch
# nicht möglich).
# Um 180° gedreht (Nutzer 13.11.2026, vorher 90°): SDA/SCL (und VBAT, GND) unten, zur Leitung von U7 und zu C94/R94;
# VCC oben, C18 links daneben (unter U9 würde er SDA/SCL versperren, rechts liegt die Sperrzone vor J1-J3)
add(Part("U9", "DS3231MZ", "Timer_RTC:DS3231MZ", "Package_SO:SOIC-8_3.9x4.9mm_P1.27mm", 53.1, 4.3, 270,
         {"SCL": "SCL_RTC", "SDA": "SDA_RTC", "VCC": "+3V3", "GND": "GND", "VBAT": "RTC_VB"},
         order="Analog Devices DS3231MZ+TRL (RTC I2C 0x68, SO-8, ±5 ppm, VBAT), LCSC C107410"))
at(c("C18", "100n", "+3V3", "GND"), 49.3, 2.6, 90).keep_rot = True   # VCC
# eigene Pull-ups für den RTC-Kanal (TCA-Kanal 2, 14.11.2026)
near("U9.7")
r("R57", "4k7", "SDA_RTC", "+3V3")
near("U9.8")
r("R58", "4k7", "SCL_RTC", "+3V3")
# C94 und R94 an J7 ausgerichtet (Nutzer 14.11.2026), so weit U9 es zulässt (genau auf der Pinachse x 50,0 überlappten
# die Höfe von C94 und U9): beide untereinander bei x 48,6, RTC_VB-Pads links; D7 rechts daneben auf der Höhe von R94 (Anode rechts zum Stecker)
at(c("C94", "100n", "RTC_VB", "GND"), 48.6, 7.6, 0).keep_rot = True  # VBAT
at(r("R94", "470", "RTC_BATD", "RTC_VB", order="0805, Schutzwiderstand Backup-Zelle"), 48.6, 9.7, 180).keep_rot = True
# D7: Verpolschutz der Backup-Zelle (Nutzer 13.11.2026), Schottky in Reihe für J16 und J18 gemeinsam. Der DS3231MZ hat
# an VBAT keinen Verpolschutz; ohne Diode flösse bei falsch gesteckter Zelle Strom über R94 in den Pin. Im Betrieb
# wenige uA, der Spannungsabfall bleibt klein.
add(Part("D7", "B5819W", "Device:D_Small", D_SMD, 50.0 + 2.9, 9.7, 0, {"1": "RTC_BATD", "2": "RTC_BAT"},
         order="Schottky B5819W: Verpolschutz der Backup-Zelle (Anode am Stecker)")).keep_rot = True
# J16: Backup-Zelle wie beim Raspberry Pi 5 (JST SH 1,0 mm, 2-polig; z. B. Raspberry-Pi-RTC-Akku Panasonic ML-2020 oder
# CR2032 mit Kabel). Ursprünglich Pin 1 = + angenommen (Pinout-Seiten zum Pi 5), am 13.11.2026 anhand des Fotos auf
# Pin 2 = + korrigiert, siehe unten; trotzdem vor dem Einstecken
# messen). Abziehen trennt die Zelle (ersetzt einen Jumper). Der DS3231MZ lädt nicht.
# Sitz am früheren Platz des Optokopplers U12 (freie Fläche, weit weg von 230 V); die Leitung RTC_BAT führt nur µA, die Länge zu U9 spielt keine Rolle.
# Polung korrigiert (Nutzer 13.11.2026, Foto des Raspberry Pi 5 von oben, J5 "BAT": Lötfahnen der Kontakte oben,
# linker Kontakt +3,3 V, rechter GND): mit den Lötfahnen nach oben ist der linke Kontakt Pin 2 -> Plus liegt auf
# Pin 2, GND auf Pin 1 (vorher umgekehrt). Um 270° gedreht: Lötfahnen links, Pin 2 (+) unten wie bei J18.
add(Part("J16", "RTC bat. 2=+", "Connector_Generic:Conn_01x02", "Connector_JST:JST_SH_BM02B-SRSS-TB_1x02-1MP_P1.00mm_Vertical",
         59.0, 31.6, 270, {"1": "GND", "2": "RTC_BAT"},  # über BZ1, Plus bei J16 und J18 unten, mit "+" markiert (Nutzer 13.11.2026; am alten Platz sitzt PS2)
         order="JST BM02B-SRSS-TB (SH 1,0 mm, 2-polig stehend), passend zum RTC-Akku des Raspberry Pi 5"))
# J18: zweiter Anschluss parallel zu J16, seit 13.11.2026 Molex PicoBlade 1,25 mm (Stiftleiste 53047-0210, stehend,
# Durchsteck) statt JST PH (Nutzer): dazu passen fertige CMOS-Zellen "CR2032 mit Kabel und Stecker Molex 51021-0200",
# z. B. AccuCell CMOS2032-2, 3 V 200 mAh (Foto des Nutzers, EAN 4055909126142, Händlerbezeichnung "51021-0200-B").
# J16 selbst ist kein Molex 51021, sondern JST SH 1,0 mm; die beiden Systeme passen nicht ineinander.
# Polung wie J16 (Vorgabe Nutzer): Pin 1 = GND, Pin 2 = +. NICHT gegen die Molex-Zeichnung geprüft (Seiten von
# molex.com am 13.11.2026 nicht ladbar; das Produktfoto zeigt Rot/Schwarz am Stecker, aber nicht die Lage von Pin 1):
# vor dem ersten Einstecken an der Stiftleiste messen. D7 schützt die Uhr bei falscher Polung. Der DS3231MZ lädt
# nicht; die Zelle versorgt die Uhr nur bei Netzausfall. Nur EINE Zelle stecken: J16 und J18 liegen parallel.
# Keine LCSC-Nummer gefunden -> von Hand löten (nicht in der Bestücker-Stückliste).
add(Part("J18", "RTC bat. PicoBlade 2=+", "Connector_Generic:Conn_01x02",
         "Connector_Molex:Molex_PicoBlade_53047-0210_1x02_P1.25mm_Vertical",
         64.4, 31.2, 270, {"1": "GND", "2": "RTC_BAT"},  # um 270°: Pin 2 (+) unten wie bei J16
         order="Molex 53047-0210 (PicoBlade 1,25 mm, 2-polig stehend, THT), Gegenstück Gehäuse Molex 51021-0200; "
               "für CMOS-Zellen CR2032 mit Kabel; von Hand löten"))
near("J32.1")
# C16 (22 uF an +5V für die Sensor-Ports) entfällt (Nutzer 13.11.2026): jeder Node puffert seine 5 V selbst (10 uF am
# Reglereingang, Puffer SPS30), und seit PS2 oben sitzt, liegen C3 (22 uF) und der Wandlerausgang direkt neben den Ports.
# Pin 1 der Sensor-Ports J30..J34 (x, y) und Höhe ihrer Pull-ups
PORT_POS = [(SENSOR_X0, -16.73, PU_Y), (SENSOR_X0 + 18, -16.73, PU_Y),
            (HDR_X0, ROW_UP, PU_UP), (SENSOR_X0, ROW_UP, PU_UP), (SENSOR_X0 + 18, ROW_UP, PU_UP)]
for ch in range(5):  # J30..J34
    pullups(PORT_POS[ch][0], "R%d" % (100 + 2 * ch), "SDA%d" % ch, "R%d" % (101 + 2 * ch), "SCL%d" % ch,
            ("U30", "U31", "U32", "U33", "U34")[ch], PORT_POS[ch][2])
near("H3")
# Anschlüsse im Streifen oben: Wannenstecker 2x3 stehend für Flachbandkabel (selbst konfektionierbar, verpolsicher).
# Sensor-Ports: 1 GND, 2 SDA, 3 +5V, 4 +5V, 5 SCL, 6 GND (spiegelsymmetrisch, siehe ribbon()).
# Gedreht um 90°: Reihe 1-3-5 unten (zu U3), Reihe 2-4-6 oben.
# Untere Reihe von links: J9, J20 (2x5, beide SDP810-Busse), J30, J31; obere Reihe J32, J33, J34 (Sensor-Ports über U3).
HDR_IDC = "Connector_IDC:IDC-Header_2x03_P2.54mm_Vertical"


# Spiegelsymmetrische Belegung (Entscheidung 01.11.2026): Ist die Buchse um 180° verdreht auf das Flachbandkabel
# gequetscht oder das Kabel am Node verkehrt eingelötet (Ader n -> Pin 7-n), vertauschen sich nur SDA und SCL.
# Nichts geht kaputt. Nur 5 V im Kabel, der Node erzeugt seine 3,3 V selbst. SDA und SCL liegen je neben GND und 5 V.
def ribbon(sda, scl):
    return {"1": "GND", "2": sda, "3": "+5V", "4": "+5V", "5": scl, "6": "GND"}


# J20: ein 2x5-Flachbandkabel zur SDP810-Trägerplatine mit beiden Bussen getrennt (TCA-Kanal 0 Abluft, Kanal 1 Zuluft).
# Spiegelsymmetrisch (Ader n -> Pin 11-n): verdreht vertauschen sich nur SDA und SCL desselben Busses.
# Jede Signalader liegt neben GND oder +3V3.
add(Part("J20", "SDP810 x2", "Connector_Generic:Conn_02x05_Odd_Even", "Connector_IDC:IDC-Header_2x05_P2.54mm_Vertical",
         HDR_X0, -16.73, 90, {"1": "GND", "2": J20_SDA_EX, "3": "GND", "4": J20_SDA_SU, "5": "+3V3", "6": "+3V3",
                              "7": J20_SCL_SU, "8": "GND", "9": J20_SCL_EX, "10": "GND"},
         order="Wannenstecker 2x5 RM 2,54 stehend, Flachbandkabel zur SDP810-Trägerplatine: 2/9 Abluft (wie Sensor 1), "
               "4/7 Zuluft (wie Sensor 3)"))
for n in range(5):
    add(Part("J%d" % (30 + n), "Sensor %d" % (n + 1), "Connector_Generic:Conn_02x03_Odd_Even", HDR_IDC,
             PORT_POS[n][0], PORT_POS[n][1], 90, ribbon("SDA%d" % n, "SCL%d" % n),
             order="Wannenstecker 2x3 RM 2,54 stehend, Flachbandkabel zum Sensor-Node"))

# ---------------------------------------------------------------------------
# J7 „P“: alte Drucksensorplatine (2x SDP1000-L05, analog) als Übergang/Rückfall und zum Vergleich mit den SDP810.
# Belegung wie Original: 1 = 12 V, 2 = Sensor 1, 3 = Sensor 2, 4 = 0 V. Kennlinie U = 0,0273 V/Pa * dp + 1,0 V,
# 0...146 Pa -> 1...5 V (docs/firmware-analyse.md). Teiler 20k/33k: 5 V -> 3,1 V am ADC (0,05 Pa je LSB);
# 12 V im Fehlerfall -> < 0,5 mA in die Schutzdiode. Platziert unter U7/den Status-LEDs, Kabel reicht laut Nutzer.
# ---------------------------------------------------------------------------
group("Pressure board, analog (J7, original)")
# J7 oben rechts neben J8 (alter J8-Platz, Wunsch Nutzer 04.11.2026): Kabel kommen wie bei J8 von oben, P1/P2 laufen
# rechts neben den J8-Leitungen zu U7 und kreuzen weder diese noch die Relaistreiber. Stehend wie J8, Pin 1 unten.
# Rechte Gehäusekante bleibt links von x 56 (Grenze Niederspannung/Netz).
J7_X, J7_Y = 50.0, 22.0
add(Part("J7", "Pressure", "Connector_Generic:Conn_01x04", HDR_KK % (4, 4), J7_X, J7_Y, 90,
         {"1": "J7_12V", "2": "J7_P1", "3": "J7_P2", "4": "GND"},
         order="Molex KK 254 senkrecht 1x4 (22-27-2041) wie Original J7 „P“"))
# F3 fest senkrecht rechts neben dem Teilerblock (Nutzer 13.11.2026: weiter nach unten, Platz für die Leiterbahn),
# J7_12V-Pad oben, +12V unten
add(Part("F3", "100mA", "Device:Polyfuse", "Fuse:Fuse_1206_3216Metric", J7_X + 4.95, J7_Y + 8.5, 90, {"1": "+12V", "2": "J7_12V"},
         order="PTC 100 mA, 1206 (Versorgung alte Drucksensorplatine)")).keep_rot = True
# Vorwiderstand (20k) am Stecker, unterer Teilerwiderstand (33k) und Filter-C direkt am ADC-Eingang rechts oben neben U7
# (PD2 Pin 22 bzw. PD1 Pin 21, rechts unter den J8-Eingängen)
# Umbau 13.11.2026 (Nutzer: wie bei J8, Leitungen zur anderen Seite heraus): die Signale von J7 kommen links am
# Stecker herunter, der Block ist gespiegelt: 20k mit dem Signal-Pad links und dem ADC-Pad rechts, darunter 33k (ADC
# rechts, GND links), 100 nF rechts daneben. Die ADC-Leitungen gehen rechts unten zu U7 (PD2/PD1 liegen rechts an U7).
# Die rechte Seite von J7 bleibt für die 12-V-Leitung frei, F3 sitzt darunter.
for k, (sig, adc, rtop, rbot, cap) in enumerate((("J7_P1", "P1_ADC", "R60", "R61", "C60"),
                                                 ("J7_P2", "P2_ADC", "R62", "R63", "C62"))):
    y = J7_Y + 3.2 + 4.4 * k
    at(r(rtop, "20k", sig, adc, order="0805, Teiler 1-5 V -> ADC"), J7_X - 1.0, y, 0).keep_rot = True
    at(r(rbot, "33k", adc, "GND", order="0805, Teiler 1-5 V -> ADC"), J7_X - 1.0, y + 2.2, 180).keep_rot = True
    # C60 rechts neben seinem 20k; C62 unter seinem 33k (ADC-Pad in derselben Spalte): die P1-Leitung läuft zwischen
    # den Pads von C62 hindurch nach unten, ohne die P2-Verbindung zu kreuzen
    if k == 0:
        at(c(cap, "100n", adc, "GND"), J7_X + 2.8, y, 0).keep_rot = True
    else:
        at(c(cap, "100n", adc, "GND"), J7_X + 0.86, y + 4.4, 0).keep_rot = True
_ax, _px = J7_X - 0.09, J7_X + 0.86  # Spalte der ADC-Pads (49,91) und Kanal der P1-Leitung (50,86)
J7_TRACKS = [  # feste Leitungen: Signale links herunter, 12 V rechts herunter zu F3
    ("J7_P1", "F", 0.25, [(J7_X, J7_Y - 2.54), (J7_X - 2.0, J7_Y - 2.54), (J7_X - 3.0, J7_Y - 1.54), (J7_X - 3.0, J7_Y + 2.2),
                          (J7_X - 1.91, J7_Y + 3.2)]),
    ("J7_P2", "F", 0.25, [(J7_X, J7_Y - 5.08), (J7_X - 2.8, J7_Y - 5.08), (J7_X - 3.8, J7_Y - 4.08), (J7_X - 3.8, J7_Y + 6.6),
                          (J7_X - 2.8, J7_Y + 7.6), (J7_X - 1.91, J7_Y + 7.6)]),
    ("J7_12V", "F", 0.3, [(J7_X, J7_Y), (J7_X + 4.15, J7_Y), (J7_X + 4.95, J7_Y + 0.8), (J7_X + 4.95, J7_Y + 7.1)]),
    # P1 (oberer Block) -> U7 Pin 21: Knoten R60/R61/C60, im Kanal zwischen Widerstands- und Kondensatorspalte herunter,
    # zwischen den Pads von C62 durch, links am Pluspad von BZ1 vorbei, rechts um C78 herum, von rechts an den Pin
    ("P1_ADC", "F", 0.25, [(_ax, J7_Y + 3.2), (_ax, J7_Y + 5.4)]),
    ("P1_ADC", "F", 0.25, [(_ax, J7_Y + 3.2), (J7_X + 1.85, J7_Y + 3.2)]),
    ("P1_ADC", "F", 0.25, [(_px, J7_Y + 3.2), (_px, 40.0), (50.6, 40.26), (50.6, 44.0), (52.5, 45.9), (52.5, U7_Y - 1.75),
                           (52.0, U7_Y - 1.25), (U7_X + 4.16, U7_Y - 1.25)]),
    # P2 (unterer Block) -> U7 Pin 22: Spalte R62/R63/C62 gerade herunter, innen neben P1
    ("P2_ADC", "F", 0.25, [(_ax, J7_Y + 7.6), (_ax, 44.6), (51.9, 46.59), (51.9, U7_Y - 2.4), (51.25, U7_Y - 1.75),
                           (U7_X + 4.16, U7_Y - 1.75)]),
]
MAINBOARD_AUTO_KEEP = [(49.3, 35.0, 51.3, 41.4), (49.3, 43.6, 53.2, 47.8)]  # Weg der P1/P2-Leitungen frei halten

# ---------------------------------------------------------------------------
# Heizregister wie Original: 0-10 V an J8 Pin 5 (GND Pin 8), Freigabe potentialfrei über K4 an J3. LM321 an 12 V, x3
# ---------------------------------------------------------------------------
group("Heater 0-10 V and inputs (J8)")
J8_X, J8_Y = 38.0, 29.14  # 14.11.2026 eine Rasterteilung (2,54 mm) tiefer: mehr Platz zwischen PS2 und J8 (Nutzer). Pin 1 von J8 (Original x 39,5; 13.11.2026 1,5 mm nach links: Platz für die ADC-Leitungen zwischen den Teilern und J7, J8 ist nicht im Kabelbaum)
add(Part("J8", "Aux", "Connector_Generic:Conn_01x08", HDR_KK % (8, 8), J8_X, J8_Y, 90,  # frei (nicht im Kabelbaum)
         {"1": "+12V", "2": "J8_AQ", "3": "+12V", "4": "J8_RH", "5": "HEAT_0_10V", "7": "J8_VOL", "8": "GND"},
         order="Molex KK 254 senkrecht 1x8 RM 2,54 wie Original J8"))
# Eingänge 0-10 V von J8 (Luftqualität, Feuchte, externe Volumenstromvorgabe): Teiler 33k/10k -> 0-2,3 V
# Umbau 13.11.2026 (Nutzer): je Eingang der 33k waagerecht rechts neben J8 auf Höhe seines Pins (Pad 1 links am Pin),
# der 10k genau darunter (ADC-Pad rechts unter dem des 33k, GND links). Spalte x 44,65 zwischen J8 und J7: zwischen den
# Pads beider Widerstände kann eine Leitung senkrecht durch (HEAT_0_10V von R73 hoch zu J8 Pin 5).
# Filter-C direkt am ADC-Eingang rechts an U7, nach U7-Pin benannt (C78 an Pin 23, C76 an Pin 24, C74 an Pin 25)
J8_PIN_Y = {p: J8_Y - 2.54 * (int(p) - 1) for p in ("2", "4", "7")}
J8_DIV_X = J8_X + 5.15  # Hof von J8 endet 3,43 mm rechts der Pins, ein 0805 braucht 1,7 mm bis zur Mitte
for net, adc, pin, adc_pin in (("J8_AQ", "AQ_ADC", "2", "25"), ("J8_RH", "RH_ADC", "4", "24"),
                               ("J8_VOL", "VOL_ADC", "7", "23")):
    y = J8_PIN_Y[pin]
    at(r("R%d" % {"J8_AQ": 74, "J8_RH": 76, "J8_VOL": 78}[net], "33k", net, adc, order="0805, Teiler 0-10 V"),
       J8_DIV_X, y, 0).keep_rot = True  # Pad 1 (Eingang) links am Pin
    at(r("R%d" % {"J8_AQ": 75, "J8_RH": 77, "J8_VOL": 79}[net], "10k", adc, "GND", order="0805, Teiler 0-10 V"),
       J8_DIV_X, y + 2.0, 180).keep_rot = True  # Pad 1 (ADC) rechts
    near("U7.%s" % adc_pin)
    _c = c("C%d" % {"23": 78, "24": 76, "25": 74}[adc_pin], "100n", adc, "GND")
    # C78 (Pin 23) und C76 (Pin 24) senkrecht rechts über U7, GND oben (Nutzer 13.11.2026: C78 um 90° gedreht, C76 neu
    # daneben); C74 (Pin 25, Ecke oben) automatisch
    if adc_pin == "23":
        at(_c, U7_X + 10.2, U7_Y - 4.2, 180).keep_rot = True  # 14.11.2026 um 90° gegen den Uhrzeigersinn (Nutzer): waagerecht, VOL_ADC rechts
    elif adc_pin == "24":
        at(_c, U7_X + 8.7, U7_Y - 7.8, 90).keep_rot = True  # versetzt über C78 (nebeneinander kein Platz neben C5)
# U4-Gruppe (14.11.2026, Nutzer: um 90° gegen den Uhrzeigersinn gedreht, +12V näher an J8 Pin 1, ohne links die NTC-/
# I2C-Leitungen und rechts die ADC-Leitungen der Teiler zu stören): U4 direkt unter J8, kompakt zwischen x 36,8 und 43,1.
# SOT-23-5 um 90°: oben Pin 5 (+12V, links) und Pin 4 (HEAT_OUT, rechts), unten Pin 1 (HEAT_RC), 2 (GND), 3 (HEAT_FB).
# +12V von J8 Pin 1 gerade herunter über das Pad von C69 auf Pin 5; HEAT_OUT von Pin 4 gerade hoch im Kanal zwischen
# J8 und der Teilerspalte zu R73 an Pin 5 von J8. R70 senkrecht unter Pin 1 (HEAT_DAC unten, zu U7 Pin 26), C70 links
# daneben; R71 (Rückführung) senkrecht rechts zwischen Pin 4 und Pin 3, R72 darunter gegen GND.
U4_X, U4_Y = J8_X + 2.0, J8_Y + 6.86
add(Part("U4", "LM321", "Amplifier_Operational:LM321", "Package_TO_SOT_SMD:SOT-23-5", U4_X, U4_Y, 90,
         {"+": "HEAT_RC", "-": "HEAT_FB", "V+": "+12V", "V-": "GND", "4": "HEAT_OUT"},
         order="LM321 (Single-OPV, 3-32 V, SOT-23-5)"))
_u4 = {5: (U4_X - 0.95, U4_Y - 1.14), 4: (U4_X + 0.95, U4_Y - 1.14), 1: (U4_X - 0.95, U4_Y + 1.14),
       2: (U4_X, U4_Y + 1.14), 3: (U4_X + 0.95, U4_Y + 1.14)}  # Pads nach der Drehung
at(c("C69", "100n", "+12V", "GND"), J8_X - 0.95, U4_Y - 3.4, 180).keep_rot = True  # +12V-Pad rechts genau unter J8 Pin 1, GND links
at(r("R70", "1k", "HEAT_DAC", "HEAT_RC", order="0805, Filter DAC-Ausgang"), U4_X - 0.95, U4_Y + 3.8, 90).keep_rot = True  # Pad 2 (HEAT_RC) oben
at(c("C70", "100n", "HEAT_RC", "GND"), U4_X - 2.95, U4_Y + 3.8, 270).keep_rot = True  # Pad 1 (HEAT_RC) oben
R71_X = U4_X + 2.7
at(r("R71", "20k", "HEAT_OUT", "HEAT_FB"), R71_X, U4_Y, 270).keep_rot = True  # Pad 1 (HEAT_OUT) oben
at(r("R72", "10k", "HEAT_FB", "GND"), R71_X, U4_Y + 3.4, 270).keep_rot = True  # Pad 1 (HEAT_FB) oben
# R73 (Kurzschlussschutz) waagerecht direkt neben J8 Pin 5 wie die Eingangsteiler neben ihren Pins (Nutzer 14.11.2026,
# vorher senkrecht unter der Teilerspalte): HEAT_0_10V-Pad links am Pin, HEAT_OUT-Pad rechts
_y5 = J8_Y - 4 * 2.54
at(r("R73", "100", "HEAT_OUT", "HEAT_0_10V", order="0805, Kurzschlussschutz Ausgang"), J8_DIV_X, _y5, 180).keep_rot = True
HEAT_TRACK = ("HEAT_0_10V", "F", 0.25, [(J8_X, _y5), (J8_DIV_X - 0.91, _y5)])
_px4, _py4 = _u4[4]
U4_TRACKS = [
    HEAT_TRACK,
    # HEAT_OUT: Pin 4 hoch im Kanal, unter R73 nach rechts (zwischen R73 und dem RH-33k) und von unten auf R73 Pad 1
    ("HEAT_OUT", "F", 0.25, [(_px4, _py4), (_px4, _y5 + 1.87), (_px4 + 0.6, _y5 + 1.27), (J8_DIV_X + 0.3, _y5 + 1.27),
                             (J8_DIV_X + 0.91, _y5 + 0.66), (J8_DIV_X + 0.91, _y5)]),
    ("HEAT_OUT", "F", 0.25, [(_px4, _py4), (R71_X, _py4)]),  # an R71 Pad 1
    ("HEAT_FB", "F", 0.25, [_u4[3], (R71_X, _u4[3][1])]),  # an R71 Pad 2
    ("HEAT_FB", "F", 0.25, [(R71_X, U4_Y + 0.91), (R71_X, U4_Y + 2.49)]),  # R71 -> R72
    ("HEAT_RC", "F", 0.25, [_u4[1], (U4_X - 0.95, U4_Y + 2.89)]),  # an R70 Pad 2
    ("HEAT_RC", "F", 0.25, [(U4_X - 2.95, U4_Y + 2.85), (U4_X - 0.95, U4_Y + 2.85)]),  # C70 Pad 1
    # +12V: J8 Pin 1 gerade herunter über C69 Pad 1, schräg auf U4 Pin 5
    ("+12V", "F", 0.5, [(J8_X, J8_Y), (J8_X, U4_Y - 2.2), _u4[5]]),
]

# ---------------------------------------------------------------------------
# J9 (optional bestücken): Belegung wie Original-COM, die Reihe 2-4-6-8 bleibt frei. Der KiCad-Footprint zählt
# andersherum als das Original (V4 gespiegelt, Known issues in README.md, 05.12.2026): physisch liegt Original-Pin 1
# (12 V) auf KiCad-Pin 7. Ab V4.1 (Nutzer 11.12.2026: „J9 um 180° drehen“, „dann sind da nur die Pins zu
# verschieben“) ist der Footprint auf der Stelle um 180° gedreht (Mitte wie V4): die benutzte Reihe liegt jetzt rechts
# (x 7,04), die freie Reihe 2-4-6-8 links (x 4,5). Belegung 1 GND, 3 RxD, 5 TxD, 7 +12 V; die Anschlüsse der vier
# Pins sind neu verlegt (fest 12 V, der Rest im Abschluss-Lauf), alles übrige Kupfer wie V4.
# Erweiterungen über die UART (TX/RX) oder J34. Signale über 1 kOhm, 12 V über PTC, ESD-Schutz für TX/RX.
# ---------------------------------------------------------------------------
group("Expansion / remote (J9, optional)")
add(Part("J9", "Expansion", "Connector_Generic:Conn_02x04_Odd_Even", "Connector_IDC:IDC-Header_2x04_P2.54mm_Vertical",
         # Pin 6 frei wie im Original (Nutzer 13.11.2026; kurz mit TXD verbunden, damit die Leitung über das Lötauge
         # laufen konnte)
         7.04, -9.88, 180, {"1": "GND", "3": "J9_RXD", "5": "J9_TXD", "7": "J9_12V"},  # Pin 7 oben (y -17,5), stehend
         order="Wannenstecker 2x4 RM 2,54 (optional)"))
# Kleinteile jeweils an ihren J9-Pin (automatische Platzierung mit Pin als Ziel); ESD-Schutz zuerst, direkt am Stecker
U80_Y = -4.8  # 1,2 mm tiefer als bisher, wie die Teile unter J20
add(Part("U80", "SRV05-4", "Power_Protection:SRV05-4", "Package_TO_SOT_SMD:SOT-23-6", 13.0, U80_Y, 0,  # rechts neben J9
         {"IO1": "J9_TXD", "IO2": "J9_RXD", "VP": "+5V", "VN": "GND"},
         order="ProTek SRV05-4-P-T7 (ESD-Schutz 4 Leitungen, 3,5 pF, SOT-23-6), Preferred Extended ohne Rüstgebühr"))
near("J9.1")
# F2 waagerecht über J9 (14.11.2026, JP2 entfällt, Nutzer: Migration ohne dieses Board): Pad 1 (+12V) rechts, dort
# kommt die 12-V-Leitung schräg von rechts unten an; Pad 2 links, von dort fest links an der Wanne herunter zu J9 Pin 1,
# ohne die 12-V-Leitung zu kreuzen. F2 bleibt: Kurzschlussschutz der 12 V auf dem Kabel zur Fernbedienung/Erweiterung.
F2_X, F2_Y = 3.6, -27.4
_f2 = add(Part("F2", "200mA", "Device:Polyfuse", "Fuse:Fuse_1206_3216Metric", F2_X, F2_Y, 180,
               {"1": "+12V", "2": "J9_12V"}, order="PTC 200 mA, 1206 (Versorgung FB/Erweiterung an J9 Pin 7)"))
_f2.keep_rot = True
# R80/R81 fest am bisherigen Platz, je um 180° gedreht (Nutzer 13.11.2026)
at(r("R80", "1k", "J9_TX", "J9_TXD"), 8.25, -1.78, 180).keep_rot = True  # J9_TXD-Pad links
near("J9.5")
at(r("R81", "1k", "J9_RXD", "J9_RX"), 3.59, -3.2, 0).keep_rot = True  # J9_RXD-Pad links; höher (Nutzer 13.11.2026)
at(r("R82", "10k", "J9_RX", "+3V3", order="0805, Pull-up RX"), 3.59, -1.2, 180).keep_rot = True  # direkt unter R81, J9_RX rechts

# ---------------------------------------------------------------------------
# Bedienung: Taster, Reset, LEDs, Summer
# ---------------------------------------------------------------------------
group("User interface: LEDs, buzzer")
# Status-LEDs fest unter U7 (Nutzer 13.11.2026: "die Rs der LEDs direkt darunter"): LED senkrecht direkt unter PA7
# (Pin 3, Run) bzw. PB0 (Pin 4, Fault), Anode oben am Pin, der Vorwiderstand senkrecht direkt unter der LED auf der
# Kathodenseite gegen GND (elektrisch gleichwertig). Rechts daneben bleibt Platz für BTN (Pin 9) zu SW1.
LED_POS = {1: ((U7_X - 2.0, U7_Y + 11.8), (U7_X - 2.0, U7_Y + 8.3)),  # n: (Widerstand, LED)
           2: ((U7_X, U7_Y + 11.8), (U7_X, U7_Y + 8.3))}
for n, (gpio, name) in enumerate((("LED_RUN", "Run"), ("LED_FAULT", "Fault")), 1):
    (rx, ry), (dx, dy) = LED_POS[n]
    # R91 (grün, Run) 100 Ohm: InGaN-LED mit 2,6-3,1 V an 3,3 V, die Firmware dimmt sie per PWM auf 50 % (TCD0 WOD,
    # Nutzer 14.11.2026); R92 (rot, Fault) bleibt 1k
    at(r("R%d" % (90 + n), "100" if n == 1 else "1k", "LED%d_K" % n, "GND"), rx, ry, 270).keep_rot = True  # Pad 1 (Kathode) oben
    add(Part("D%d" % (90 + n), name, "Device:LED", LED_SMD, dx, dy, 90, {"2": gpio, "1": "LED%d_K" % n},
             order="LED 0805 (%s)" % name)).keep_rot = True  # Anode (Pad 2) oben
# Summer zusätzlich zu den LEDs (hörbar bei geschlossenem Gerät): aktiver Summer 5 V, geschaltet über ULN2003A (O5),
# rechts unter U8 nah an dessen Pin 10 (O7)
# über U8 (Nutzer 12.11.2026), Pad 2 (BZ_DRV) rechts
# 12-V-Typ (Nutzer 13.11.2026): seit PS2 oben sitzt, gibt es unten kein +5V mehr; Huaneng TMB12A12, 8-16 V, D 12 mm
# (LCSC C96079, Abfrage lcsc.com 13.11.2026). Rastermaß gegen das Datenblatt prüfen (Footprint RM 7,6 wie TMB12A05).
# JLCPCB-Teileseite C96079 (Abfrage 13.11.2026): im Bestückungskatalog als "Extended" (wie der 5-V-Typ C96093), D 12 mm,
# Höhe 9,8 mm, 30 mA, 2,4 kHz, 85 dB, -20...+85 °C (5-V-Typ: -40 °C). Lagerbestand und Rastermaß stehen dort nicht.
# Um 90° gedreht (Nutzer 14.11.2026), Gehäuse an derselben Stelle (Mitte x 56,0 / y 42,5): +12V (Pad 1) oben,
# BZ_DRV (Pad 2) unten zu U8 Pin 10
add(Part("BZ1", "Buzzer 12V", "Device:Buzzer", "Buzzer_Beeper:Buzzer_12x9.5RM7.6", 56.0, 38.7, 270,  # links der J15-Beschriftung
         {"1": "+12V", "2": "BZ_DRV"}, order="aktiver Summer 12 V (8-16 V), D 12 mm RM 7,6 (THT), Huaneng TMB12A12"))

# ---------------------------------------------------------------------------
# Befestigung: Metallbolzen auf Schutzleiter, deshalb NPTH ohne Kupfer
# ---------------------------------------------------------------------------
for i, (x, y) in enumerate(((5.3, 5.3), (123.3, 5.3), (5.3, 75.3), (123.3, 75.3)), 1):
    if i == 4:  # H4: durchkontaktierter Lötring als PE-Anschluss der Varistoren RV2/RV3 (Bolzen liegt auf Schutzleiter)
        add(Part("H4", "PE", None, "MountingHole:MountingHole_3.7mm_Pad_Via", x, y, 0, {"1": "PE"},
                 order="Befestigungsloch mit Lötring: Schutzleiter über den Metallbolzen (RV2/RV3 gegen PE)"))
        continue
    add(Part("H%d" % i, "Ø4", None, HOLE, x, y, order="Befestigungsloch, NPTH, Kupferabstand zu Netz >= 3 mm"))
# Open-Source-Hardware-Logo (OSHWA-Logo, nicht das Zertifizierungszeichen) mit Lizenz, unter F1 rechts
add(Part("LOGO1", "OSHW", None, "Symbol:OSHW-Logo2_9.8x8mm_SilkScreen", 106.6, 31.6, 0,  # über dem QR-Code
         order="nur Bestückungsdruck (Open-Source-Hardware-Logo), kein Bauteil"))

# ---------------------------------------------------------------------------
# Sensor-Nodes (Variante A, docs/sensoren.md): vier Streifen 12,8 x 45 mm im Ausschnitt rechts oben, über Stege mit
# Stempellöchern am Panel, vor dem Einbau abbrechen. Das Panel ist dort bis y -47,1 verlängert (nur Fertigung;
# eingebaut reicht das Mainboard bis y -37,1). Ein Entwurf, je Messort anders bestückt.
# Anschluss: Flachbandkabel direkt eingelötet (Zickzack-Lötaugen, Zugentlastung durch den Schlitz an der Kante),
# Belegung spiegelsymmetrisch wie die Sensor-Ports (1 GND, 2 SDA, 3/4 +5V, 5 SCL, 6 GND); 3,3 V erzeugt der Node
# selbst (AP2112K). SPS30 an JST ZH 5-polig (1 VDD 5 V, 2 SDA, 3 SCL, 4 SEL = GND für I2C, 5 GND; Datenblatt SPS30
# Tabelle 4). SGP41 mit 4,7 Ohm/1 uF an VDD und 1 uF an VDDH (Datenblatt SGP41 Abb. 6). Adressen: SHT45 0x44,
# SGP41 0x59, SCD41 0x62, SPS30 0x69.
# V4.1 (Nutzer 11.12.2026): der SCD41-Footprint entfällt (JLCPCB bestückt ihn nicht, ORDERING.md); an seiner Stelle
# quer an der Spitze eine Stiftleiste 1x4 RM 2,54 für ein fertiges CO2-Modul (1 GND, 2 3V3, 3 SCL, 4 SDA), das über
# die Spitze hinaus im Luftstrom steht. Der Streifen wird dadurch 8,4 mm kürzer (41,7 statt 50,1 mm).
# Von oben: CO2-Stiftleiste, SHT45 und Loch M2, Wärmeschlitz, Regler und SGP41, SPS30-Stecker (nah an 5 V, SDA, SCL
# vom Kabel), Loch M2, Lötaugen, Zugentlastungsschlitz. Auf der Rückseite ein weißes Feld für eine Nummer (Stift).
# ---------------------------------------------------------------------------
NODE_W, NODE_H, NODE_X0 = 12.775, 41.7, 71.5  # Streifen i bei x = NODE_X0 + i * (NODE_W + 2)
NODE_TOP = -2.0 - NODE_H  # Unterkante der Streifen 2 mm über dem Mainboard (Fräsung)
NODE_DY = -8.4  # V4.1: Teile unterhalb des früheren SCD41 rücken um diesen Wert nach oben
NODES = [  # (Name, Port, SPS30, CO2-Stiftleiste, SGP41 bestückt) - Panel-Variante; einzeln bestellt: alle gleich
    # SGP41 (VOC/NOx, Metalloxid; Nutzer 04.11.2026): Außenluft (Rauch, Abgase), Zuluft (Rückübertragung im
    # Enthalpietauscher) und Abluft (Raumluft) bestückt; Fortluft nicht (fast dieselbe Luft wie die Abluft, im Winter
    # kalt und sehr feucht). Footprint bleibt überall.
    ("outdoor air", "J30", True, False, True),
    ("supply air", "J31", True, False, True),
    ("extract air", "J32", True, True, True),
    ("exhaust air", "J33", False, False, False),
]
NODE_DNP = set()  # Referenzen, die nicht bestückt werden (Footprint bleibt)
node_slots, node_regions, node_zones, node_holes, node_sht = [], [], [], [], []
for i, (place, port, has_sps, has_scd, has_sgp) in enumerate(NODES):
    n = i + 1
    ox = NODE_X0 + i * (NODE_W + 2.0)
    g, v5, v3, v3s, sda, scl = ("N%d_%s" % (n, s_) for s_ in ("GND", "5V", "3V3", "3V3_SGP", "SDA", "SCL"))

    def pos(u, v):
        return ox + u, NODE_TOP + v
    group("Sensor node %d (%s)" % (n, place))
    b = 200 + 10 * n  # Referenzen 2n1, 2n2, ...
    d = NODE_DY
    for k, (u, v) in enumerate(((9.5, 6.0), (6.39, 37.1 + d)), 1):
        add(Part("H%d" % (b + k), "M2", None, "MountingHole:MountingHole_2.2mm_M2", *pos(u, v),
                 order="Befestigungsloch M2 Sensor-Node"))
    add(Part("J%d" % (b + 1), "Sensor %d -> %s" % (n, port), "Connector_Generic:Conn_01x06",
             "p300:Ribbon_1x06_P1.27mm_Solder_Zigzag", *pos(6.39, 45.35 + d), 0,
             {"1": g, "2": sda, "3": v5, "4": v5, "5": scl, "6": g},
             order="Flachbandkabel 6-adrig RM 1,27 direkt eingelötet (anderes Ende: Pfostenbuchse 2x3 mit Zugentlastung an %s)" % port))
    add(Part("J%d" % (b + 2), "SPS30", "Connector_Generic:Conn_01x05", "Connector_JST:JST_ZH_B5B-ZR_1x05_P1.50mm_Vertical",
             *pos(3.39, 31.0 + d), 0, {"1": v5, "2": sda, "3": scl, "4": g, "5": g},
             order="JST ZH B5B-ZR stehend (SPS30-Kabel mit ZHR-5), Pin 4 SEL auf GND = I2C"))
    # CO2-Modul (V4.1): gewinkelte Stiftleiste quer an der Spitze, Pin 1 links, Stifte zeigen über die Spitze hinaus
    # (Nutzer 11.12.2026): das Modul liegt in der Ebene des Knotens im Luftstrom; selbst gelötet
    add(Part("J%d" % (b + 3), "CO2 module", "Connector_Generic:Conn_01x04",
             "Connector_PinHeader_2.54mm:PinHeader_1x04_P2.54mm_Horizontal", *pos(6.39 - 3.81, 1.6), 90,
             {"1": g, "2": v3, "3": scl, "4": sda},
             order="Stiftleiste 1x4 RM 2,54 gewinkelt (selbst löten): CO2-Modul 1 GND, 2 3V3, 3 SCL, 4 SDA"))
    add(Part("U%d" % (b + 1), "SHT45-AD1F", "Sensor_Humidity:SHT4x",
             "Sensor_Humidity:Sensirion_DFN-4_1.5x1.5mm_P0.8mm_SHT4x_NoCentralPad", *pos(3.0, 5.6), 0,
             {"SDA": sda, "SCL": scl, "VDD": v3, "VSS": g}, order="Sensirion SHT45-AD1F (mit PTFE-Membran)")).strip_zones = True
    node_sht.append(pos(3.0, 5.6))  # kupferfrei unter der Sensormitte (statt der Footprint-Sperrfläche)
    at(c("C%d" % (b + 3), "100n", v3, g), *pos(5.4, 5.6), 90)  # neben dem SHT45, darunter bleibt ein Kanal frei
    add(Part("U%d" % (b + 3), "SGP41", "Connector_Generic:Conn_01x07", "p300:Sensirion_SGP41_DFN-6_2.44x2.44mm_P0.8mm",
             *pos(9.6, 21.8 + d), 0, {"1": v3s, "2": g, "3": sda, "4": g, "5": v3, "6": scl, "7": g},
             order="Sensirion SGP41-D-R4 (VOC/NOx), optional"))
    at(r("R%d" % (b + 1), "4R7", v3, v3s, order="0805, 4,7 Ohm RC-Glied VDD SGP41"), *pos(9.6, 24.7 + d), 0)
    add(Part("U%d" % (b + 4), "AP2112K-3.3", "Regulator_Linear:AP2112K-3.3", "Package_TO_SOT_SMD:SOT-23-5",
             *pos(3.2, 22.2 + d), 0, {"VIN": v5, "EN": v5, "GND": g, "VOUT": v3}, order="Diodes AP2112K-3.3 (LDO 600 mA)"))
    # alle Node-Teile fest gesetzt (die automatische Platzierung würde sie auf Mainboard oder Nachbar-Node legen)
    at(c("C%d" % (b + 6), "10u 25V", v5, g, order="MLCC X5R 10 uF 25 V 0805: Eingang Regler, Puffer SPS30"), *pos(3.2, 25.2 + d), 0)
    at(c("C%d" % (b + 5), "10u 25V", v3, g, order="MLCC X5R 10 uF 25 V 0805: Ausgang Regler, Puffer CO2-Modul"), *pos(3.2, 27.4 + d), 0)
    at(c("C%d" % (b + 1), "1u", v3s, g, fp="Capacitor_SMD:C_0603_1608Metric", order="MLCC 1 uF 0603: VDD SGP41"),
       *pos(6.6, 21.8 + d), 90)
    at(c("C%d" % (b + 2), "1u", v3, g, fp="Capacitor_SMD:C_0603_1608Metric", order="MLCC 1 uF 0603: VDDH SGP41"),
       *pos(6.6, 25.0 + d), 90)
    if not has_sps:
        NODE_DNP.add("J%d" % (b + 2))
    if not has_scd:
        NODE_DNP.add("J%d" % (b + 3))
    if not has_sgp:
        NODE_DNP.update({"U%d" % (b + 3), "R%d" % (b + 1), "C%d" % (b + 1), "C%d" % (b + 2)})
    # Wärmeschlitz zwischen SHT45 (Spitze links) und dem Rest, Leiterbahnen laufen links vorbei; Zugentlastung an der Kante
    node_slots += [(ox + 7.3, NODE_TOP + 9.4, ox + 11.8, NODE_TOP + 10.6), (ox + 1.9, NODE_TOP + 47.0 + d, ox + 10.9, NODE_TOP + 48.2 + d)]
    node_regions.append((ox + 0.6, NODE_TOP + 0.6, ox + NODE_W - 0.6, NODE_TOP + NODE_H - 0.6))
    node_zones.append((g, ("F", "B"), ((ox + 0.5, NODE_TOP + 0.5), (ox + NODE_W - 0.5, NODE_TOP + 0.5),
                                      (ox + NODE_W - 0.5, NODE_TOP + NODE_H - 0.5), (ox + 0.5, NODE_TOP + NODE_H - 0.5))))
    node_holes += [pos(9.5, 6.0), pos(6.39, 37.1 + d)]
group(None)

# ---------------------------------------------------------------------------
# LCSC-Nummern (Abfrage JLCPCB-Teilesuche 01.11.2026, siehe docs/bauteile-lcsc.md)
# ---------------------------------------------------------------------------
LCSC_BY_VALUE = {  # (Symbol, Wert) -> LCSC
    ("Device:R", "100"): "C17408", ("Device:R", "470"): "C17710", ("Device:R", "1k"): "C17513",
    ("Device:R", "4k7"): "C17673", ("Device:R", "10k"): "C17414", ("Device:R", "20k"): "C4328",
    ("Device:R", "33k"): "C17633", ("Device:R", "47k"): "C17713", ("Device:R", "100k"): "C149504",
    ("Device:R", "2k7 0.1%"): "C326643",
    ("Device:C", "100n"): "C49678", ("Device:C", "1u"): "C28323", ("Device:C", "10u"): "C13585",
    ("Device:C", "22u 25V"): "C12891", ("Device:C", "10u 25V"): "C15850",  # 10u 25V: 0805 (Sensor-Nodes)
}
LCSC_BY_REF = {
    "U7": "C1012825", "U3": "C130026", "U9": "C107410", "J16": "C160388", "U6": "C51118", "U4": "C9405", "Q11": "C20917", "Q12": "C20917",
    "U8": "C7512", "D6": "C8598", "D7": "C8598",
    "D91": "C2297", "D92": "C84256",
    "PS1": "C42418573", "K1": "C157607", "K2": "C157607", "K4": "C157607", "K3": "C157607",
    "RV1": "C125511", "RV2": "C125511", "RV3": "C125511", "F2": "C207035",
    "J1": "C234186", "J2": "C293503", "J3": "C471417", "J4": "C240822", "J8": "C240822", "J5": "C240822",
    "J9": "C598992", "SW1": "C183624", "J14": "C2937625", "J17": "C492407", "J13": "C492401", "U1A": "C2897370", "U1B": "C2897370",
    "BZ1": "C96079", "J19": "C492401", "J15": "C492407", "J7": "C504991", "F3": "C2892414",
}
for _n in (30, 31, 32, 33, 34, 80):
    LCSC_BY_REF["U%d" % _n] = "C85364"
LCSC_BY_REF["J20"] = "C598984"  # Amphenol 75869-101LF, 2x5
LCSC_BY_REF["F1"] = "C3204125"  # Schurter OGN 0031.8201
for _n in range(1, 5):  # Sensor-Nodes (Nummern aus docs/bauteile-lcsc.md bzw. docs/sensoren.md)
    LCSC_BY_REF.update({"U%d1" % (20 + _n): "C5360602", "U%d3" % (20 + _n): "C3659325",
                        "U%d4" % (20 + _n): "C51118",
                        "J%d2" % (20 + _n): "C157990",  # JST B5B-ZR(LF)(SN), THT
                        "C%d1" % (20 + _n): "C15849", "C%d2" % (20 + _n): "C15849",  # 1 uF 0603 (Basic)
                        "R%d1" % (20 + _n): "C17675"})  # 4,7 Ohm 0805 1 % (Basic)
# Abfrage JLCPCB-Teileseiten 01.11.2026: C157990 B5B-ZR Extended (THT, keine Rüstgebühr), C15849 CL10A105KB8NNNC
# Basic, C17675 0805W8F470KT5E Basic, C15850 CL21A106KAYNNNE Basic. SCD41 (C3659294) und SGP41 (C3659325) nur mit
# „Standard PCBA“ bestückbar (nicht Economic), SCD41 mit Röntgenprüfung.
for _ref in ("J30", "J31", "J32", "J33", "J34"):
    LCSC_BY_REF[_ref] = "C168680"
# Hersteller und Herstellerteilenummer je LCSC-Nummer: für Bestücker, die selbst beschaffen (NextPCB, PCBWay).
# Quelle: JLCPCB-/LCSC-Teileseiten und docs/bauteile-lcsc.md, Stand 01.11.2026.
MPN_BY_LCSC = {
    "C3204125": ("Schurter", "0031.8201"),
    "C20917": ("Alpha & Omega", "AO3400A"),
    "C1012825": ("Microchip", "AVR128DA48-I/PT"), "C109227": ("Lite-On", "LTV-817S-TA1-C"),
    "C125511": ("TDK", "B72210S0271K101"), "C12891": ("Samsung", "CL31A226KAHNNNE"),
    "C130026": ("TI", "TCA9548APWR"), "C13585": ("Samsung", "CL31A106KBHNNNE"),
    "C1524780": ("TE Connectivity", "RT314012"), "C157607": ("Hongfa", "HF41F/12-ZS"),
    "C157990": ("JST", "B5B-ZR(LF)(SN)"), "C15850": ("Samsung", "CL21A106KAYNNNE"),
    "C15849": ("Samsung", "CL10A105KB8NNNC"), "C168680": ("Amphenol", "75869-131LF"),
    "C17408": ("UNI-ROYAL", "0805W8F1000T5E"), "C17414": ("UNI-ROYAL", "0805W8F1002T5E"),
    "C17513": ("UNI-ROYAL", "0805W8F1001T5E"), "C17633": ("UNI-ROYAL", "0805W8F3302T5E"),
    "C17673": ("UNI-ROYAL", "0805W8F4701T5E"), "C17675": ("UNI-ROYAL", "0805W8F470KT5E"),
    "C17710": ("UNI-ROYAL", "0805W8F4700T5E"), "C17713": ("UNI-ROYAL", "0805W8F4702T5E"),
    "C131337": ("JST", "B2B-PH-K-S(LF)(SN)"), "C183624": ("SOFNG", "TS-1102-5516"), "C207035": ("Littelfuse", "1206L020YR"),
    "C209905": ("Hi-Link", "HLK-PM12"), "C2297": ("Hubei KENTO", "KT-0805G"),
    "C234186": ("Molex", "39-28-1023"), "C240822": ("Molex", "22-27-2081"),
    "C28323": ("Samsung", "CL21B105KBFNNNE"), "C2892414": ("KUU", "K1206L010AR"),
    "C2897370": ("HCTL", "PM254-1-07-Z-8.5"), "C293503": ("Molex", "39-28-1083"),
    "C2937625": ("XFCN", "PZ254V-11-03P"), "C492403": ("XFCN", "PZ254V-11-04P"), "C492405": ("XFCN", "PZ254V-11-06P"), "C107410": ("Analog Devices", "DS3231MZ+TRL"), "C160388": ("JST", "BM02B-SRSS-TB(LF)(SN)"), "C492407": ("XFCN", "PZ254V-11-08P"), "C2976782": ("Hongfa", "HF115F/012-1HS3A"),
    "C326643": ("Yageo", "RT0805BRD072K7L"), "C3659294": ("Sensirion", "SCD41-D-R2"),
    "C3659325": ("Sensirion", "SGP41-D-R4"), "C4328": ("UNI-ROYAL", "0805W8F2002T5E"),
    "C471417": ("Molex", "39-28-1063"), "C492401": ("XFCN", "PZ254V-11-02P"),
    "C49678": ("Yageo", "CC0805KRX7R9BB104"), "C504991": ("Molex", "22-27-2041"),
    "C51118": ("Diodes", "AP2112K-3.3TRG1"), "C5360602": ("Sensirion", "SHT45-AD1F-R2"),
    "C598984": ("Amphenol", "75869-101LF"), "C598992": ("Amphenol", "75869-132LF"),
    "C42418573": ("MEAN WELL", "IRM-10-12"), "C7512": ("TI", "ULN2003ADR"),
    "C84256": ("Foshan NationStar", "NCD0805R1"), "C85364": ("ProTek", "SRV05-4-P-T7"),
    "C8598": ("Changjiang", "B5819W SL"), "C9405": ("TI", "LM321MFX/NOPB"), "C96093": ("TMB", "TMB12A05"), "C96079": ("Jiangsu Huaneng", "TMB12A12"),
    "C153055": ("Sensirion", "SDP810-125Pa"), "C1562958": ("Omron", "G5RL-1A-E-TV8 DC12"),
}
# SCD41: JLCPCB lötet ihn nur mit Mitteltemperatur-Lotpaste, und zwar für das ganze Panel (Rückfrage zur ersten
# Bestellung, 17.11.2026: +32,59 $, spröde Lötstellen). Ab V4.1 kein Footprint mehr, sondern die Stiftleiste für ein
# fertiges CO2-Modul; sie wird selbst gelötet.
SELF_FIT = {"J%d3" % (20 + n) for n, node in enumerate(NODES, 1) if node[3]}  # CO2-Stiftleiste (THT, selbst)
for _p in parts:
    _p.lcsc = LCSC_BY_REF.get(_p.ref) or LCSC_BY_VALUE.get((_p.symbol, _p.value), "")
    if _p.ref in NODE_DNP:  # nicht bestücken: nicht in die Bestücker-Stückliste
        _p.lcsc = ""
        _p.order = "NICHT BESTÜCKEN - " + _p.order
    elif _p.ref in SELF_FIT:  # nicht vom Bestücker, selbst nachrüsten
        _p.lcsc = ""
        _p.order = "SELBST NACHRÜSTEN (nicht bei JLCPCB) - " + _p.order

MAINBOARD = Board(
    name="p300-mainboard",
    title="P300 Mainboard (custom controller)",
    description="Replacement for DTH-0003-0804-05: AVR128DA48 + XIAO, fans, bypass, NTC, SDP810, heater - V4.1",
    size=(128.6, 80.6),  # plus Streifen oben bis y = -24 (outline_y0)
    power_nets=["GND", "+12V", "+12V_PS", "+5V", "+3V3", "L_IN", "L_F", "N"],
    parts=parts,
    texts=[(92, 1.8, "DANGER 230 V", 1.0, "F"), (69.3, 1.8, "J3: 230 V circuit - no SELV", 0.8, "F"), (1.0, -35.6, "LOW VOLTAGE", 0.8, "F"), (1.0, -34.4, "ONLY (SELV)", 0.8, "F"),
           # Name und Version rechts neben U11/R33 (Nutzer 13.11.2026: dort ist Platz), vorher oben links über J9
           (23.5, 33.6, "P300 Mainboard", 0.8, "F"), (23.5, 34.8, "V4.1  12/2026", 0.8, "F")]  # 2,5 mm nach links (Nutzer 14.11.2026, weg von C69),
)
MAINBOARD.paper = "A0"  # verdrahteter Schaltplan (Ketten an den Pins) braucht mehr Platz als A1
# GND-Fläche nur im Niederspannungsbereich (links), nicht unter der Netzseite
MAINBOARD.outline_y0 = NODE_TOP  # oberste Kante des Panels (Sensor-Nodes), für Platzierung und Fanout
# Umriss: Mainboard (Original 128,6 x 80,6) mit Niederspannungs-Erweiterung links bis x = 69,5 / y = -37,1;
# rechts oben die Sensor-Nodes bis y = -47,1, abgetrennt durch 2-mm-Fräsungen mit Stegen (5 mm, Stempellöcher)
MAINBOARD.outline = [(0.0, 80.6), (0.0, -37.1), (69.5, -37.1), (69.5, NODE_TOP), (128.6, NODE_TOP), (128.6, 80.6)]
MAINBOARD.panel_gaps = [(69.5, NODE_TOP, NODE_X0, 0.0), (69.5, -2.0, 128.6, 0.0)]  # links und zum Mainboard (keine Stege)
MAINBOARD.panel_tabs = [(69.5, -33.5, NODE_X0, -28.5), (69.5, -11.0, NODE_X0, -6.0)]  # Node 1 an die Erweiterung
for _i in range(3):
    _x0 = NODE_X0 + _i * (NODE_W + 2.0) + NODE_W
    MAINBOARD.panel_gaps.append((_x0, NODE_TOP, _x0 + 2.0, -2.0))
    MAINBOARD.panel_tabs += [(_x0, y0, _x0 + 2.0, y1) for y0, y1 in ((NODE_TOP + 4.0, NODE_TOP + 9.0), (-11.0, -6.0))]  # mittlere Stege entfallen (Nutzer 04.11.2026)
for _i, (_x0, _y0, _x1, _y1) in enumerate(MAINBOARD.panel_tabs):  # Stempellöcher beidseits jedes Stegs, Mitte auf der
    for _j, _x in enumerate((_x0, _x1)):  # Fräslinie (Hinweis Nutzer), Reihe über den Steg hinaus in die Eckrundungen
        parts.append(Part("MB%d" % (2 * _i + _j + 1), "mouse bites", None, "p300:MouseBites_5mm", _x, (_y0 + _y1) / 2,
                          90, order="Stempellöcher Steg (nicht bestücken)"))
# Stütze rechts unten (Höhe H2): Node 4 an die Mainboard-Oberkante, damit der Node-Block beim Drucken, Bestücken und
# Löten nicht frei schwingt (Vorschlag Nutzer). Dort ist der Rand kupferfrei (Sperrfläche bis y 4,5), die
# Stempellöcher sind NPTH ohne Kupfer.
MAINBOARD.panel_tabs.append((122.8, -2.0, 127.8, 0.0))
for _j, _y in enumerate((-2.0, 0.0)):
    parts.append(Part("MB%d" % (100 + _j), "mouse bites", None, "p300:MouseBites_5mm", 125.3, _y, 0,
                      order="Stempellöcher Steg (nicht bestücken)"))
# Kantenschienen für die Bestückung (Nutzer 15.11.2026): JLCPCB verlangt bei Standard-PCBA Ränder ohne Bauteile, an
# denen das Transportband den Nutzen greift. Links und rechts je 5 mm, 2 mm Fräsung, Stege mit Stempellöchern nur an
# der Platinenseite (dort bricht der Steg). Stege links und rechts dort, wo kein Kupfer näher als 1,2 mm an der Kante
# liegt, nicht vor den Bolzen H1/H3 (Metall Radius 5 mm) und nicht vor dem USB-C des XIAO; rechts zwei an Node 4
# (dieselbe Höhe wie dessen Stege links), drei am Mainboard (Netzseite, dort nur PE-Pads in Kantennähe, >= 1,6 mm).
# Auf den Schienen: 3 Passmarken (Fiducials) in drei Ecken (oben links/rechts, unten links: asymmetrisch) und 4 Werkzeuglöcher 1,152 mm in den Ecken.
RAIL_W, RAIL_GAP = 5.0, 2.0
_RL = (-RAIL_GAP - RAIL_W, -RAIL_GAP)  # linke Schiene x von/bis
_RR = (128.6 + RAIL_GAP, 128.6 + RAIL_GAP + RAIL_W)  # rechte Schiene
MAINBOARD.outline = [(_RL[0], 80.6), (_RL[0], NODE_TOP), (_RL[1], NODE_TOP), (_RL[1], -37.1), (69.5, -37.1),
                     (69.5, NODE_TOP), (_RR[1], NODE_TOP), (_RR[1], 80.6)]
MAINBOARD.panel_gaps += [(_RL[1], -37.1, 0.0, 80.6), (128.6, NODE_TOP, _RR[0], 80.6)]
_rail_tabs = [(_RL[1], y0, 0.0, y0 + 5.0) for y0 in (-34.0, 12.0, 30.0, 64.5)] + \
             [(128.6, y0, _RR[0], y0 + 5.0) for y0 in (NODE_TOP + 4.0, -11.0, 12.0, 36.0, 66.0)]
MAINBOARD.panel_tabs += _rail_tabs
for _i, (_x0, _y0, _x1, _y1) in enumerate(_rail_tabs):
    parts.append(Part("MB%d" % (200 + _i), "mouse bites", None, "p300:MouseBites_5mm", _x1 if _x1 <= 0 else _x0,
                      (_y0 + _y1) / 2, 90, order="Stempellöcher Steg Kantenschiene (nicht bestücken)"))
_rcl, _rcr = (_RL[0] + _RL[1]) / 2, (_RR[0] + _RR[1]) / 2  # Mitte der Schienen
for _i, (_x, _y) in enumerate(((_rcl, NODE_TOP + 3.0), (_rcl, 77.6), (_rcr, NODE_TOP + 3.0), (_rcr, 77.6)), 1):
    parts.append(Part("TH%d" % _i, "tooling hole", None, "p300:ToolingHole_1.152mm", _x, _y, 0,
                      order="Werkzeugloch Kantenschiene (nicht bestücken)"))
for _i, (_x, _y) in enumerate(((_rcl, NODE_TOP + 8.0), (_rcl, 72.6), (_rcr, NODE_TOP + 8.0)), 1):  # 3 Ecken (JLCPCB)
    parts.append(Part("FID%d" % _i, "fiducial", None, "Fiducial:Fiducial_1mm_Mask2mm", _x, _y, 0,
                      order="Passmarke Kantenschiene (nicht bestücken)"))
# Niederspannung. Die Spulenseite der Relais gehört dazu (Spulenpads x = 64 bzw. 67,8 bei K3, ab y = 26):
# Grenze x = 69,5 ab y = 24,5 -> >= 8 mm zu den Relaiskontakten (ab x = 79), >= 9 mm zu J3.
# Kanal am unteren Rand (y >= 76,5) bis x = 116 für den 12-V-Ausgang von PS1, >= 8,6 mm zu den Kontakten von K3.
# Bauteile nur bis x = 60,5, darüber liegen die Relaisgehäuse (dort nur Leiterbahnen und GND-Fläche).
MAINBOARD.pack_regions = [(0.8, 0.8, 57.0, 79.8), (57.0, 24.5, 66.5, 56.5), (57.0, 56.5, 68.4, 79.8),
                          (0.8, -36.8, 69.0, -8.5),
                          (0.8, -8.5, 55.5, -0.2)]  # Nodes nicht: dort ist alles fest gesetzt  # Erweiterung: rechts von x = 56 nur oberhalb y = -8 (GND-Fläche)
# Abstand Netz -> Niederspannung (Richtwert ≥ 6 mm, siehe docs/mainboard-konzept.md; erreicht und geprüft: 8 mm).


def rect(x0, y0, x1, y1):
    return [(x0, y0, x1, y0), (x1, y0, x1, y1), (x1, y1, x0, y1), (x0, y1, x0, y0)]


# Umriss XIAO ESP32C6 (21 x 17,8 mm, Stiftreihen mittig) mit USB-C an der linken Stirnseite (neben D0/5V)
_xy = XIAO_Y + 7.62  # Mitte zwischen den Leisten
MAINBOARD.silk_lines = rect(3.12, _xy - 8.9, 24.12, _xy + 8.9) + rect(2.4, _xy - 4.0, 9.4, _xy + 4.0)
MAINBOARD.texts.append((10.0, _xy, "USB-C", 0.8, "F"))
MAINBOARD.texts.append((11.0, _xy - 4.0, "XIAO", 1.0, "F"))  # ohne Typ: ESP32-C6/S3, auch nRF möglich (Nutzer 08.11.2026)
# Freiraum 3 mm um den Modulumriss (links bis zur Kante), auch unter dem Modul keine Teile
# Modul + 3 mm frei (keine Teile darunter); an der Unterseite (U1A) dürfen Teile bis an den Modulumriss heran
MAINBOARD.keepouts = [(0.0, _xy - 11.9, 27.12, _xy + 8.9)]
MAINBOARD.keepouts.append((0.5, -36.6, 10.8, -29.5))  # Beschriftung über J9
MAINBOARD.keepouts.append((23.0, 32.6, 34.5, 35.8))  # Beschriftung "P300 Mainboard V4.0" neben U11
# Bolzen H1/H3 (Niederspannungsseite): keine Bauteile im angenommenen Metallkreis (Radius 5 mm) plus 0,5 mm
for _h in ("H1", "H3"):
    _hp = next(p for p in parts if p.ref == _h)
    MAINBOARD.keepouts.append((_hp.x - 5.5, _hp.y - 5.5, _hp.x + 5.5, _hp.y + 5.5))
# Alle Pads dieser Teile gelten als Netz, auch unbeschaltete (Relaiskontakte, Kabelbaum an J3), ausgenommen die Spulen.
MAINBOARD.isolation_mm = 8.0
MAINBOARD.slot_isolation_mm = 6.0  # wo ein Frässchlitz dazwischen liegt (Kriechstrecke um den Schlitz herum)
# Befestigungsbolzen liegen auf Schutzleiter: Netzkupfer >= 3 mm vom Metall (Basisisolierung). Angenommen ist Metall
# bis Ø 10 mm um die Bohrung (großzügig: M4-Scheibe Ø 9 mm, Mutter SW 7 ≈ Ø 8 mm) -> Radius 5 mm. Nicht nachgemessen;
# erst wenn das Layout dadurch eng wird, am Gerät messen.
MAINBOARD.pe_bolts = {"H1": 5.0, "H2": 5.0, "H3": 5.0, "H4": 5.0}
MAINBOARD.pe_clearance_mm = 3.0
MAINBOARD.pe_nets = ["PE"]
MAINBOARD.mains_parts = {"J1": (), "J2": (), "J3": (), "F1": (), "RV1": (), "RV2": ("2",), "RV3": ("2",),
                         "K1": ("A1", "A2"), "K2": ("A1", "A2"), "K3": ("A1", "A2"), "K4": ("A1", "A2")}
# Frässchlitze 2 mm (Innenkontur) zwischen Netz und Niederspannung: verlängern die Kriechstrecke bei Staub/Feuchte
# im Lüftungsgerät. Mit Stegen dazwischen, damit die Platine stabil bleibt. Die waagerechten Schlitze stehen über die
# senkrechten hinaus: Die Kriechstrecke kann nicht schräg durch die Ecke abkürzen, sondern muss einen Haken durch
# den schmalen Steg schlagen. (x0, y0, x1, y1)
MAINBOARD.slots = node_slots + [
    (61.0, -6.0, 63.0, 18.0),   # zwischen J9/U3 und J3
    (59.5, 19.5, 80.0, 21.5),   # zwischen J3 und K4 (Spule), steht über Schlitz 1 und 3 hinaus
    (77.0, 23.5, 79.0, 56.0),   # zwischen Spulen- (x <= 74,8) und Kontaktseite (x >= 83,8) der Relais
    (75.5, 57.0, 101.5, 59.0),  # unter den Relais: trennt 12-V-Seite von PS1 und Niederspannung, über Schlitz 3 hinaus
]
# Abstand, den der Autorouter zwischen den Netzklassen einhalten muss (mm)
# Netzleitungen sind fest vorgegeben; der Autorouter bleibt über Sperrflächen (route_keepouts) aus dem 230-V-Bereich.
# Eine Klassenregel Netz<->Rest (class_class) war für Freerouting zu rechenaufwendig.
MAINBOARD.class_clearance = {}
MAINBOARD.power_nets += ["RTC_VB"]  # PWR_FLAG für ERC (VBACKUP ist ein Versorgungseingang), Strom nA
MAINBOARD.thin_power_nets = ["+3V3", "+5V"]  # 0,5 mm (+5V gesamt ~0,8 A)
# 4 Lagen: oben/unten Signale, Netzleitungen und GND-Flächen; innen durchgehend GND (In1) und +3V3 (In2),
# beide nur im Niederspannungsbereich (Umriss wie gnd_zone), im 230-V-Bereich kein Kupfer auf den Innenlagen
MAINBOARD.copper_layers = 4
MAINBOARD.inner_planes = [("In1", "GND"), ("In2", "+3V3")]
MAINBOARD.fanout_nets = ["GND", "+3V3"]
# 230-V-Leitungen fest vorgegeben (gesperrt), Freerouting routet nur noch die Niederspannung. Breite 1,0 mm wo es eng
# wird (zwischen den Relaisreihen), sonst 1,5 mm. Abstände Netz-Netz >= 1,4 mm, zu den Bolzen >= 3 mm nachgerechnet.
MAINBOARD.fixed_tracks = [
    # Umbau 04.11.2026 (Relais 6 mm nach rechts, PS1 quer darunter). Kontakte NC/COM/NO bei x 85/90/95.
    # Freigabe Heizregister (oberes Relais K4 -> rechte J3-Spalte 1/4): COM oben, NO unten herum.
    # COM auf der Oberseite rechts um die Ecke der Alarmleitungen (x 81,95), NO auf der Unterseite (kreuzt die
    # Leitungen zu J2 auf der Oberseite, unter J2 Pin 4 mit >= 1,4 mm vorbei)
    ("HEAT_EN_COM", "F", 1.0, [(78.1, 13.7), (83.0, 13.7), (86.0, 16.7), (86.0, 21.5), (88.6, 21.5), (90.115, 22.95),
                               (90.115, 25.0)]),
    ("HEAT_EN_NO", "B", 1.0, [(95.135, 25.0), (95.135, 19.6), (93.05, 17.6), (86.0, 17.6), (86.0, 10.2), (84.0, 8.2),
                              (78.1, 8.2)]),
    # Alarm (K1 -> linke J3-Spalte 3/6): beide unter J3 durch den Gang y 17,4 (über Schlitz 2), dann bei x 81,95 (1,4 mm zum freien NC-Pad von K4)
    # links an K4 vorbei (dessen NC-Pad ist frei) nach unten. COM oben (Pin 3) auf der Oberseite zu K1 COM; NO
    # (Pin 6 über Pin 5 und 2) auf der Unterseite zwischen den Kontaktreihen von K4 und K1 (y 28,75, je 2 mm zu den
    # Pads) zu K1 NO.
    ("ALARM_COM", "F", 1.0, [(69.7, 13.7), (69.7, 17.4), (81.95, 17.4), (81.95, 28.75), (87.0, 28.75), (90.115, 31.8),
                             (90.115, 32.5)]),
    ("ALARM_NO", "B", 1.0, [(69.7, 8.2), (73.9, 8.2), (73.9, 17.4), (81.95, 17.4), (81.95, 28.75), (95.135, 28.75),
                            (95.135, 32.5)]),
    # L_F: Schiene auf der Unterseite von K2 COM nach rechts zu F1 Pad 2; Abzweige zu RV1, PS1, RV3 und den Lüftern
    # (F1 um 180° gedreht, 12.11.2026: Pad 2 unten bei y 49, Stich nach links auf die Senkrechte x 112,5)
    ("L_F", "B", 1.0, [(90.115, 43.0), (90.115, 36.25), (112.5, 36.25)]),
    ("L_F", "B", 1.0, [(122.3, 48.9), (112.5, 48.9)]),  # an F1 Pad 2 (OGN: 22,5 mm)
    ("L_F", "B", 1.0, [(112.0, 30.0), (112.0, 36.25)]),
    ("L_F", "B", 1.0, [(112.5, 36.25), (112.5, 56.65), (111.0, 58.15)]),  # an PS1 Pad 2 (L, oben)
    ("L_F", "B", 1.0, [(112.5, 56.65), (112.5, 60.0), (114.5, 62.0), (118.5, 62.0)]),  # an RV3 (L gegen PE)
    ("N", "F", 1.0, [(115.0, 56.0), (118.5, 56.0)]),  # an RV2 (N gegen PE)
    ("PE", "F", 1.0, [(126.0, 56.0), (126.0, 68.0), (124.2, 72.2)]),  # RV2/RV3 an den Lötring von H4
    # Lüfter fest an L_F (kein Lüfterrelais, wie Original): von der Schiene auf der Unterseite hoch zu J2 Pin 1 und 2.
    # Ohne Via (Nutzer 12.11.2026): J2 ist THT, auf der Unterseite kreuzt dort nichts (L_BYP/BYP_WINTER oben).
    ("L_F", "B", 1.0, [(103.7, 36.25), (103.7, 15.4), (102.0, 13.7), (97.8, 13.7)]),
    # Bypass ein: K2 Schließer -> K3 Pad 14 -> K3 COM auf der Unterseite (ab der Revision nach V4: Pad 14 nur Stützpunkt, K3 NO und
    # COM liegen beide auf L_BYP, der NO-Kontakt schaltet nichts mehr)
    ("L_BYP", "B", 1.0, [(95.135, 43.0), (95.135, 49.5), (90.115, 49.5)]),
    # Bypass braun: von K3 Pad 14 rechts heraus und oben hoch zu J2 Pin 3, ganz auf der Oberseite (THT-Pad, kein Via)
    ("L_BYP", "F", 1.0, [(95.135, 49.5), (101.0, 49.5), (101.0, 17.5), (93.6, 17.5), (93.6, 13.7)]),
    # Bypass Winter: K3 Öffner oben zwischen den Kontaktreihen von K2 und K3 (je 1,5 mm zu den Pads) nach rechts und
    # hoch zu J2 Pin 4 (unter K3 wäre sie der Niederspannung zu nah gekommen)
    ("BYP_WINTER", "F", 1.0, [(85.095, 49.5), (87.0, 46.25), (98.3, 46.25), (98.3, 20.0), (91.0, 20.0), (89.4, 18.4),
                              (89.4, 13.7)]),
    # Netz: L_IN J1 -> F1 auf der Unterseite; N J1 -> J2 (oben), RV1, PS1
    # L_IN von J1 schräg direkt zu F1 Pad 1 (oben, seit F1 um 180° gedreht ist); Abstand zu H2 > 8 mm
    ("L_IN", "B", 1.5, [(110.5, 13.3), (117.6, 13.3), (122.3, 18.0), (122.3, 26.4)]),
    ("N", "F", 1.5, [(93.6, 8.2), (110.5, 8.2)]),
    ("N", "F", 1.5, [(110.5, 7.8), (113.5, 7.8), (115.0, 9.3), (115.0, 22.5), (113.63, 22.5)]),  # Ecke: Abstand H2
    ("N", "F", 1.0, [(115.0, 22.5), (115.0, 66.0), (112.1, 68.9), (111.0, 68.9)]),  # rechts an Pad 2 (L) vorbei zu Pad 1
]
_MAINS_FIXED = list(MAINBOARD.fixed_tracks)  # nur die 230-V-Leitungen (für LV_FIXED = False)
# Feste Leitungen an U7, relativ zu U7_X/U7_Y (Freerouting fand zwischen den 0,5-mm-Pins sonst je Lauf andere Wege
# nicht). U7 links: Pin 38/39 (PWM) bei U7_Y-2,25/-1,75, Pin 40 (Reset) -1,25, Pin 41 (UPDI) -0,75; rechts Pin 19..16
# bei U7_Y-0,25..+1,25; unten Pin 3 (LED Run) bei U7_X-1,75.
MAINBOARD.fixed_tracks += [
    ("FAN_PWM_EXH", "F", 0.25, [(RPAD_X, U7_Y - 2.1), (RPAD_X + 0.35, U7_Y - 1.75), (U7_X - 4.16, U7_Y - 1.75)]),
    ("FAN_PWM_SUP", "F", 0.25, [(RPAD_X, U7_Y - 4.1), (U7_X - 7.0, U7_Y - 4.1), (U7_X - 5.15, U7_Y - 2.25),
                               (U7_X - 4.16, U7_Y - 2.25)]),
    # Reset-Pull-up R1 (Pad 1 unten) -> U7 Pin 40 (33,84/35,25), unter der PWM-Leitung durch
    # Reset: von R1 links am UPDI-Via vorbei hoch und über der UPDI-Leitung zu Pin 40
    ("AVR_RST", "F", 0.25, [(RPAD_X, U7_Y - 0.1), (U7_X - 8.0, U7_Y - 0.1), (U7_X - 6.85, U7_Y - 1.25),
                            (U7_X - 4.16, U7_Y - 1.25)]),
] + [
    # U7 Pin 19..16 -> U8 Pin 1..4 (K4, K1, K2, K3): erst waagerecht, dann 45° auf die U8-Reihe; die Schrägen
    # beginnen rechts vom +3V3-Via an Pin 14 und sind um 0,5 mm gestaffelt (Abstand der Schrägen 0,7 mm)
    (net, "F", 0.25, [(U7_X + 4.16, U7_Y - 0.25 + 0.5 * k)] +
     ([(U7_X + 7.6 - 0.5 * k, U7_Y - 0.25 + 0.5 * k),
       (U7_X + 7.6 - 0.5 * k + 0.77 * k, U8_Y - 4.445 + 1.27 * k)] if k else []) +
     [(U8_X - 2.47, U8_Y - 4.445 + 1.27 * k)])
    for k, net in enumerate(("K4_CTL", "K1_CTL", "K2_CTL", "K3_CTL"))
] + [
    # UPDI (Pin 41) ohne Via (Nutzer 12.11.2026), ganz auf der Oberseite: unter R1 nach links, zwischen den Pads von
    # R3 hindurch (dort kreuzt sie UART_A2E), schräg unter dem Modul zu R5/R2 und zwischen U1A Pin 4/5 und J17 Pin 3/4
    # weiter zu J14 Pin 2. D8-D10 (U1B -> J17, THT an beiden Enden) laufen deshalb auf der Unterseite.
    ("UPDI", "F", 0.25, [(U7_X - 4.16, U7_Y - 0.75), (U7_X - 5.7, U7_Y - 0.75), (U7_X - 7.6, U7_Y + 1.15),
                         (19.9, U7_Y + 1.15), (16.36, XIAO_Y + 10.69), (6 + 2 * 2.54, XIAO_Y + 10.69)]),  # R5, R2 Pad 2
    ("UPDI", "F", 0.25, [(14.89, XIAO_Y + 10.69), (14.89, XIAO_Y + 17.6), (15.35, XIAO_Y + 18.06), (15.35, 74.4),
                         (15.54, 74.6)]),  # Abzweig zu J14 Pin 2
    # UART AVR -> ESP: Pin 48 unter dem SCL_EX-Via durch nach links, parallel unter UPDI schräg hoch zu R3 Pad 1
    ("UART_A2E", "F", 0.25, [(U7_X - 4.16, U7_Y + 2.75), (U7_X - 5.1, U7_Y + 2.75), (U7_X - 5.7, U7_Y + 3.35),
                             (24.2, U7_Y + 3.35), (22.91, U7_Y + 2.06), (21.24, U7_Y + 2.06)]),
    # UART ESP -> AVR: Pin 1 nach unten, zwischen C10 und R91 nach links, schräg zu R4 Pad 2
    ("UART_E2A", "F", 0.25, [(U7_X - 2.75, U7_Y + 4.16), (U7_X - 2.75, U7_Y + 5.6), (U7_X - 3.8, U7_Y + 6.65),
                             (29.1, U7_Y + 6.65), (26.51, XIAO_Y + 15.24), (25.71, XIAO_Y + 15.24)]),
    # LED_RUN: U7 Pin 3 gerade nach unten zu R91 Pad 1, zwischen AVR_IRQ (Pin 2) und LED_FAULT (Pin 4)
    ("LED_RUN", "F", 0.25, [(U7_X - 1.75, U7_Y + 4.16), (U7_X - 1.75, U7_Y + 6.9), (U7_X - 2.0, U7_Y + 7.388)]),
    # VDD/GND links (Pin 42/43): Vias nach innen unter das Gehäuse, links sind Reset/UPDI/UART im Weg
    ("+3V3", "F", 0.25, [(U7_X - 4.16, U7_Y - 0.25), (U7_X - 3.3, U7_Y - 0.25), (U7_X - 2.75, U7_Y - 0.8)]),
    # GND (Pin 43) schräg nach oben auf ein Via tiefer unter dem Gehäuse, damit TACHO_EXH (Pin 44) gerade nach innen kann
    ("GND", "F", 0.25, [(U7_X - 4.16, U7_Y + 0.25), (U7_X - 3.0, U7_Y + 0.25), (U7_X - 2.65, U7_Y - 0.1),
                        (U7_X - 2.0, U7_Y - 0.1)]),
    # Tacho Abluft (Pin 44, PA0) zwischen den festen Leitungen links: Via nach innen unter das Gehäuse, von dort auf
    # der Unterseite weiter (Lauf 07.11.2026 fand sonst keinen Weg)
    ("TACHO_EXH_IN", "F", 0.25, [(U7_X - 4.16, U7_Y + 0.75), (U7_X - 2.0, U7_Y + 0.75)]),
    # Tacho Zuluft (Pin 45, PA1) direkt daneben: bis 0,45 mm vor die Schräge von Pin 44, dann parallel dazu (45°) auf ein
    # eigenes Via unter dem Gehäuse; Abstände >= 0,2 mm zu Pin 46 und zum Tacho-Via (Lauf 07.11.2026 20:09 blieb Pin 45 offen)
    ("TACHO_SUP_IN", "F", 0.25, [(U7_X - 4.16, U7_Y + 1.25), (U7_X - 3.34, U7_Y + 1.25), (U7_X - 2.44, U7_Y + 2.15)]),
    # Pin 46/47 (PA2/PA3, früher TWI0) seit 14.11.2026 frei
    # LED_FAULT (Pin 4) gerade nach unten und schräg zu R92 Pad 1
    ("LED_FAULT", "F", 0.25, [(U7_X - 1.25, U7_Y + 4.16), (U7_X - 1.25, U7_Y + 6.4), (U7_X - 0.25, U7_Y + 7.388),
                              (U7_X, U7_Y + 7.388)]),
]
# Sensor-Ports J30..J34 (12.11.2026): Stecker -> Pull-up -> ESD fest und spiegelbildlich, ohne Bögen und ohne Leitung
# zwischen den Steckerpins. SDA (Pin 2, obere Reihe) links um Pin 1 herum, links am Pull-up vorbei auf dessen unteres
# Pad und waagerecht weiter auf ESD-Pad 3; SCL (Pin 5, untere Reihe) rechts am Pull-up vorbei, unteres Pad, ESD-Pad 4.
# Zwischen Pull-up und ESD bleibt Platz für die Vias an GND (Pad 2) und +3V3 (Pad 5).
for _x1, _py, _sda, _scl in PORT_TRACKS:
    _y0 = _py - 6.63 if _py == PU_Y else ROW_UP  # y der Pin-1-Reihe (untere bzw. obere Steckerreihe)
    MAINBOARD.fixed_tracks += [
        (_sda, "F", 0.25, [(_x1, _y0 - 2.54), (_x1 - 1.27, _y0 - 1.27), (_x1 - 1.27, _y0 + 1.0), (_x1 - 2.2, _y0 + 1.93),
                           (_x1 - 2.2, _py + 0.91), (_x1 - 1.0, _py + 0.91), (_x1 + 1.4, _py + 0.95)]),
        (_scl, "F", 0.25, [(_x1 + 5.08, _y0), (_x1 + 5.08, _y0 + 1.0), (_x1 + 7.28, _y0 + 3.2), (_x1 + 7.28, _py + 0.91),
                           (_x1 + 6.08, _py + 0.91), (_x1 + 3.68, _py + 0.95)]),
    ]
# J20 (12.11.2026, vorher 7 Leitungen kreuz und quer zwischen den Pins, SDA_EX blieb offen): spiegelbildlich fest.
# Die Belegung des Kabels (spiegelsymmetrisch) legt SDA_EX/SDA in die obere, SCL/SCL_EX in die untere Pinreihe; je
# Seite muss deshalb genau eine Leitung zwischen den Pins hindurch und der äußere Bus über den inneren hinweg zum
# ESD-Baustein. SDA: zwischen Pin 1/3 nach unten, durch die Lücke R53/R50 auf R50 und ESD-Pad 3. SDA_EX: links um
# Pin 1 und R53 herum auf R53, zweiter Ast über Pin 4 hinweg zwischen Pin 4/6 und 3/5 auf ESD-Pad 1. SCL und SCL_EX
# rechts entsprechend (SCL_EX-Ast zwischen den Reihen über Pin 7 hinweg auf ESD-Pad 6).
MAINBOARD.fixed_tracks += [(_n, "F", 0.25, _pts) for _n, _pts in TACHO_TRACKS]
# +5V der Sensor-Ports als feste Schiene auf der Unterseite (13.11.2026): Pin 3/4 jedes Ports liegen übereinander, die
# oberen Ports J33/J34 genau über J30/J31 -> eine gerade Bahn durch alle vier Pads je Spalte, unter dem ESD-Baustein
# des oberen Ports durch (SMD auf der Oberseite). Der Router ließ +5V dort offen, weil die Signale der oberen Ports
# zwischen den Pins von J30 hindurchliefen. J32 (über J20) nur Pin 3-4.
MAINBOARD.fixed_tracks += [("+5V", "B", 0.5, [(_x + 2.54, ROW_UP - 2.54), (_x + 2.54, -16.73)])
                           for _x in (SENSOR_X0, SENSOR_X0 + 18)]
MAINBOARD.fixed_tracks += [("+5V", "B", 0.5, [(HDR_X0 + 2.54, ROW_UP - 2.54), (HDR_X0 + 2.54, ROW_UP)])]
MAINBOARD.fixed_tracks += J7_TRACKS + U4_TRACKS
MAINBOARD.fixed_tracks += [
    ("J9_TXD", "F", 0.25, [(4.5, -14.96), (7.04, -12.42), (8.9, -12.42), (11.0, -10.32), (11.0, U80_Y - 1.8),
                           (11.8625, U80_Y - 0.95)]),  # an U80 Pad 1
    ("J9_RXD", "F", 0.25, [(4.5, -12.42), (3.2, -11.12), (3.2, U80_Y - 1.2), (5.35, U80_Y + 0.95),
                           (11.8625, U80_Y + 0.95)]),  # an U80 Pad 3
]
MAINBOARD.keepouts += [(2.5, U80_Y - 0.4, 11.2, U80_Y + 1.7), (12.0, U80_Y + 1.5, 14.0, U80_Y + 3.3)]  # RXD-Leitung, +5V-Via
MAINBOARD.keepouts += MAINBOARD_AUTO_KEEP
# Stammleitungen +5V und +12V fest auf der Unterseite (13.11.2026): Freerouting ließ in jedem Lauf ein anderes
# Versorgungsnetz liegen. +5V: von PS2 Vout gerade hoch auf die Querschiene y -13,5 (zwischen den Pull-up-Vias bei
# y -12,2 und den Steckerpins), von dort an J30/J31 Pin 3 (weiter über die Port-Schienen zu J33/J34), an J19, links
# zwischen J9 und J20 hoch zu J32 und links an J4 vorbei herunter zur Diode D6 des XIAO (Via zwischen deren Pads).
# +12V: von J8 Pin 3 links an J8 vorbei gerade hoch zu PS2 Vin (unter dem Wandler nur die 3,9 mm bis zum Pin).
MAINBOARD.fixed_tracks += [
    # seit PS2 gedreht ist (13.11.2026): von Vout (links) gerade hoch und schräg auf J19 Pin 1, von dort weiter hoch
    # PS2 Vout (14.11.2026): von C3 Pad 1 oben knapp über dem Wandler nach links, an C7 vorbei hoch auf J19 Pin 1
    # (THT, von dort auf der Unterseite zum Stamm x 13 und weiter zur Querschiene). Abzweig auf C7 und U6 EN. Keine
    # Senkrechte mehr über PS2 hinweg: dort laufen der I2C-Hauptbus und die J20-Kanäle zu U3.
    ("+5V", "F", 0.5, [(PS2_VOUT_X, C23_PAD_Y), (29.8, C23_PAD_Y), (29.1, C23_PAD_Y - 0.7), (29.1, J19_Y + 0.7),
                       (28.4, J19_Y), (J19_X, J19_Y)]),
    ("+5V", "F", 0.5, [(29.8, C23_PAD_Y), (29.8, -0.6), (29.25, -0.05), (27.8, -0.05)]),  # C7 Pad 1
    ("+5V", "F", 0.5, [(27.8, -0.05), (J19_X, -0.05)]),  # U6 EN (Pad 1)
    ("+5V", "B", 0.5, [(13.0, -13.5), (SENSOR_X0 + 18 + 2.54, -13.5), (SENSOR_X0 + 18 + 2.54, -16.73)]),
    ("+5V", "B", 0.5, [(SENSOR_X0 + 2.54, -13.5), (SENSOR_X0 + 2.54, -16.73)]),
    # J19 Pin 1 (THT) vom Stamm x 13 auf der Unterseite; Pin 1 -> U6 VIN oben
    ("+5V", "B", 0.5, [(13.0, U80_Y + 2.4), (J19_X, U80_Y + 2.4), (J19_X, J19_Y)]),
    ("+5V", "F", 0.5, [(J19_X, J19_Y), (J19_X, -1.95)]),
    ("+5V", "B", 0.5, [(13.0, -13.5), (13.0, -22.5), (HDR_X0 + 2.54, -22.5), (HDR_X0 + 2.54, ROW_UP)]),  # J32 Pin 3
    # zu D6 (seit 14.11.2026 waagerecht neben C15): Via 1,6 mm über dem Anodenpad, kurz herunter auf das Pad
    ("+5V", "B", 0.5, [(13.0, -13.5), (13.0, 39.665), (D6_X + 1.635, 40.3)]),
    ("+5V", "F", 0.5, [(D6_X + 1.635, 40.3), (D6_X + 1.635, 41.93)]),  # D6 Pad 2
    # XIAO_5V: U1B Pin 1 gerade hoch und schräg auf C15 Pad 1, von dort waagerecht auf D6 Pad 1 daneben
    ("XIAO_5V", "F", 0.5, [(6.0, 48.0), (6.0, 45.8), (8.94, 42.86), (8.94, 41.93), (D6_X - 1.635, 41.93)]),
    # +12V von Vin (rechts, über J8) unter dem Gehäuse heraus, links an J8 vorbei herunter an J8 Pin 3
    # 14.11.2026: von Vin gerade herunter rechts an den Pins von J8 vorbei (vorher links um J8 herum, dort läuft jetzt
    # der I2C-Hauptbus auf der Unterseite)
    ("+12V", "B", 0.8, [(PS2_VIN_X, PS2_Y), (PS2_VIN_X, 7.8), (39.95, 8.07), (39.95, J8_Y - 5.78), (39.25, J8_Y - 5.08),
                        (J8_X, J8_Y - 5.08)]),
]
_jx, _jy = HDR_X0, -16.73
J20_TRACKS = []  # seit U20 entfällt (14.11.2026) keine festen Bahnen mehr an J20
# I2C-Hauptbus U7 -> U3 (14.11.2026, seit SDP810 und RTC hinter dem TCA9548A hängen): von Pin 36/37 auf Vias in der
# Ecke von U7, auf der Unterseite gerade hoch (x 32,4/33,5, rechts vom Knick von TACHO_SUP_IN, links an J8 vorbei), unter
# PS2 auf die Oberseite und zwischen PS2 und J8 nach rechts (Vorschlag Nutzer), rechts an PS2 vorbei hoch und von oben
# auf U3 Pin 22/23. Die beiden Waagerechten über U3 als 0,2-mm-Bahnen: sie liegen zwischen dem Pull-up R101 von J30 und
# Pin 24 von U3. Die J20-Kanäle (an U3 Pin 4-7) müssen den Hauptbus einmal kreuzen (Topologie), das übernimmt der Router.
MAIN_I2C = [
    ("SCL", "F", 0.25, [(U7_X - 4.16, U7_Y - 2.75), (U7_X - 4.15, U7_Y - 4.05)]),
    ("SCL", "B", 0.25, [(U7_X - 4.15, U7_Y - 4.05), (32.4, U7_Y - 6.5), (32.4, 8.75)]),
    ("SCL", "F", 0.25, [(30.6 + 0.91, 8.75), (44.6, 8.75), (44.6, -8.37)]),
    ("SCL", "F", 0.2, [(44.6, -8.37), (47.22, -8.37), (47.22, -6.8625)]),
    ("SDA", "F", 0.25, [(U7_X - 2.75, U7_Y - 4.16), (U7_X - 2.75, U7_Y - 5.2), (U7_X - 3.25, U7_Y - 5.7)]),
    ("SDA", "B", 0.25, [(U7_X - 3.25, U7_Y - 5.7), (33.5, U7_Y - 7.95), (33.5, 9.75)]),
    ("SDA", "F", 0.25, [(33.5, 9.75), (45.1, 9.75), (45.1, -7.91)]),
    ("SDA", "F", 0.2, [(45.1, -7.91), (46.57, -7.91), (46.57, -6.8625)]),
    ("SDA", "F", 0.25, [(30.6 + 0.91, 10.75), (32.5, 10.75), (33.5, 9.75)]),  # R56
]
MAINBOARD.fixed_tracks += MAIN_I2C
MAIN_I2C_VIAS = [("SCL", U7_X - 4.15, U7_Y - 4.05, 0.6, 0.3), ("SCL", 32.4, 8.75, 0.6, 0.3),
                         ("SDA", U7_X - 3.25, U7_Y - 5.7, 0.6, 0.3), ("SDA", 33.5, 9.75, 0.6, 0.3)]
MAINBOARD.keepouts += [(29.5, 7.5, 45.6, 11.3), (44.1, -9.0, 45.6, 9.5)]  # Weg des Hauptbusses frei von Teilen
MAINBOARD.router_passes = 100  # mehr Durchgänge: bei 40 blieben je Lauf einige Leitungen am AVR offen
MAINBOARD.fixed_vias = [("+3V3", U7_X - 2.75, U7_Y - 0.8, 0.6, 0.3), ("GND", U7_X - 2.0, U7_Y - 0.1, 0.6, 0.3),
                        ("TACHO_EXH_IN", U7_X - 2.0, U7_Y + 0.75, 0.6, 0.3),
                        ("TACHO_SUP_IN", U7_X - 2.44, U7_Y + 2.15, 0.6, 0.3)]
MAINBOARD.fixed_vias += MAIN_I2C_VIAS
MAINBOARD.fixed_vias += [("+5V", D6_X + 1.635, 40.3, 0.8, 0.4)]  # +5V-Stamm an D6 (XIAO)
# Zwei Stellen, die der Router in mehreren Läufen offen ließ (13.11.2026), fest:
# 1. U80 Pad 5 (VP, +5V): zwischen den Padreihen des Bausteins nach unten heraus und per Via auf den +5V-Stamm, der
#    auf der Unterseite genau darunter läuft (x 13,0).
# 2. Port 4 (J33) -> U3 Kanal 4 (Pin 13 SD4, Pin 14 SC4): an U3 liegen SC/SD spiegelverkehrt zu SDA/SCL am Port, die
#    beiden Leitungen müssen sich einmal kreuzen. SCL3 geht deshalb am Steckerpin (THT) auf die Unterseite und kommt
#    kurz vor U3 über ein Via zurück; SDA3 läuft auf der Oberseite unter R107 hindurch außen herum zu Pin 13.
_x3, _p3 = SENSOR_X0, PU_UP  # J33: Pin 1 bei x 39,9, Pull-ups/ESD bei y -24,8
MAINBOARD.fixed_tracks += [
    ("+5V", "F", 0.3, [(14.1375, U80_Y), (13.0, U80_Y), (13.0, U80_Y + 2.4)]),
    ("SCL3", "B", 0.25, [(_x3 + 5.08, ROW_UP), (47.9, ROW_UP + 2.92), (47.9, -19.6), (52.43, -15.07)]),
    ("SCL3", "F", 0.25, [(52.43, -15.07), (52.43, -6.8625)]),
    ("SDA3", "F", 0.25, [(_x3 + 1.4, _p3 + 0.95), (_x3 + 1.4, -22.6), (52.3, -22.6), (53.88, -21.02), (53.88, -9.0),
                         (53.08, -8.2), (53.08, -6.8625)]),
    # Port 3 (J32, über J20) -> U3 Kanal 5 (Pin 15 SD5, Pin 16 SC5), "oben lang" (Nutzer 13.11.2026; vorher lief SCL2
    # durch die Pinreihen von J30): SDA2 geht am Steckerpin 2 über J32 hinweg und rechts am SCL-Pull-up vorbei herunter
    # (so liegt es rechts von SCL2, ohne Kreuzung), dann beide als Spuren y -21,9 / -21,3 zwischen der oberen
    # Pull-up-Reihe und den Pins von J20/J30 nach rechts und zwischen J30 und J31 herunter zu U3.
    ("SDA2", "F", 0.25, [(HDR_X0, ROW_UP - 2.54), (HDR_X0 + 1.46, ROW_UP - 4.0), (HDR_X0 + 6.6, ROW_UP - 4.0),
                         (HDR_X0 + 8.1, ROW_UP - 2.5), (HDR_X0 + 8.1, -21.9), (51.775, -21.9), (51.775, -6.8625)]),
    ("SCL2", "F", 0.25, [(HDR_X0 + 7.28, PU_UP + 0.91), (HDR_X0 + 7.28, -21.3), (51.125, -21.3), (51.125, -6.8625)]),
    # Port 1 (J30) -> U3 Kanal 7 (Pin 19 SD7, Pin 20 SC7): SDA0 vom Steckerpin 2 über die Pins von J30 hinweg und
    # rechts an der SCL0-Leitung vorbei herunter; SCL0 vom Pull-up direkt zum Pin daneben.
    ("SDA0", "F", 0.25, [(SENSOR_X0, -19.27), (SENSOR_X0 + 1.48, -20.75), (46.6, -20.75), (49.175, -18.175),
                         (49.175, -6.8625)]),
    ("SCL0", "F", 0.25, [(SENSOR_X0 + 7.28, PU_Y + 0.91), (SENSOR_X0 + 7.28, -8.9), (47.8, -8.3), (48.525, -8.3),
                         (48.525, -6.8625)]),
]
MAINBOARD.fixed_vias += [("+5V", 13.0, U80_Y + 2.4, 0.6, 0.3), ("SCL3", 52.43, -15.07, 0.6, 0.3)]
# Drei weitere Stellen, die im Lauf 19:23 offen blieben, fest (13.11.2026):
# 1. C2/C3 an PS2: unter dem Wandler ist der Router gesperrt -> die beiden Kondensator-Pads fest an ihren Pin (auf dem
#    kürzesten Weg unter der Gehäusekante heraus, wie die Stammleitungen).
# 2. Port 2 (J31) -> U3 Kanal 6 (Pin 17 SD6, Pin 18 SC6): die Pins liegen zwischen den festen Leitungen von Port 1 und
#    Port 3 und sind nur von innen (unter U3, zwischen den Padreihen) erreichbar. SDA1 läuft auf der Oberseite vom
#    Pull-up herunter in diese Gasse; SCL1 muss SDA1 einmal kreuzen und geht deshalb am Steckerpin auf die Unterseite
#    und rechts neben U3 über ein Via zurück.
# 3. TACHO_SUP_IN: links an der Tacho-Spalte herunter, unter U11 nach rechts über die TWI0-Spur hinweg, dann per Via
#    auf der Unterseite schräg zum festen Via unter U7 (Pin 45).
_x1 = SENSOR_X0 + 18  # J31 Pin 1
MAINBOARD.fixed_tracks += [
    ("+12V", "F", 0.5, [(PS2_VIN_X, PS2_Y), (PS2_VIN_X, C23_PAD_Y)]),  # an C2 Pad 1
    ("+5V", "F", 0.5, [(PS2_VOUT_X, PS2_Y), (PS2_VOUT_X, C23_PAD_Y)]),  # an C3 Pad 1
    ("SDA1", "F", 0.25, [(_x1 - 2.2, PU_Y + 0.91), (_x1 - 2.2, -7.0), (54.2, -5.5), (50.9, -5.5), (50.475, -5.925),
                         (50.475, -6.8625)]),
    ("SCL1", "B", 0.25, [(_x1 + 5.08, -16.73), (_x1 + 5.08, -11.9), (_x1 + 4.28, -11.1), (56.4, -11.1), (54.9, -9.6),
                         (54.9, -4.9)]),
    ("SCL1", "F", 0.25, [(54.9, -4.9), (49.825, -4.9), (49.825, -6.8625)]),
    # 14.11.2026 (Nutzer: auf der Unterseite bis auf die Höhe von U1B Pin 1): am Kondensator C38 per Via auf die
    # Unterseite, am linken Rand herunter, über der oberen XIAO-Leiste nach rechts bis x 31, dort herunter und unter
    # Pin 46/47 hindurch von unten auf das Via unter U7 (Pin 45). Rechts daneben geht der I2C-Hauptbus (SDA/SCL)
    # auf der Unterseite gerade nach oben, keine Kreuzung.
    ("TACHO_SUP_IN", "F", 0.25, [(5.3, 25.17), (4.4, 25.17), (3.9, 25.67)]),
    ("TACHO_SUP_IN", "B", 0.25, [(3.9, 25.67), (3.9, 45.9), (4.4, 46.4), (31.0, 46.4), (31.0, 57.0), (31.6, 57.6),
                                (35.9, 57.6), (U7_X - 2.44, U7_Y + 2.94), (U7_X - 2.44, U7_Y + 2.15)]),
    # AVR_IRQ (U7 Pin 2 -> XIAO D0, U1A Pin 1), Nutzer 14.11.2026 "unten lang auf der Unterseite": vom Pin nach innen
    # auf ein Via unter dem Gehäuse (zwischen Tacho-Via und Pin 3/4), auf der Unterseite gerade herunter unter den
    # LEDs, unter J17 (zwischen J17 und J14) nach links und hoch auf den Lötpin des XIAO-Sockels. Ein Via.
    ("AVR_IRQ", "F", 0.25, [(U7_X - 2.25, U7_Y + 4.16), (U7_X - 2.25, U7_Y + 3.0), (U7_X - 1.85, U7_Y + 2.6),
                            (U7_X - 1.4, U7_Y + 2.6)]),
    # Links endet die Leitung vor der Kupfersperre um den PE-Bolzen H3 (bis x 10,8 ab y 69,8): zwischen J17 Pin 2 und
    # 3 hoch, über J17 nach links zum Sockel (Nutzer 14.11.2026)
    ("AVR_IRQ", "B", 0.25, [(U7_X - 1.4, U7_Y + 2.6), (U7_X - 1.4, 71.5), (U7_X - 2.0, 72.1), (13.61, 72.1), (12.81, 71.3),
                            (12.81, 67.21), (12.0, 66.4), (5.0, 66.4), (4.2, 65.6), (4.2, XIAO_Y + 15.24 - 4.59)]),
    # links an U1A Pin 1 vorbei auf ein Via und oben auf R6 Pad 2; R6 Pad 1 gerade herunter auf den Sockel (D0)
    ("AVR_IRQ", "F", 0.25, [(4.2, XIAO_Y + 15.24 - 4.59), (6.0, XIAO_Y + 15.24 - 4.59)]),
    ("AVR_IRQ_X", "F", 0.25, [(6.0, XIAO_Y + 15.24 - 2.69), (6.0, XIAO_Y + 15.24)]),
]
MAINBOARD.fixed_vias += [("SCL1", 54.9, -4.9, 0.6, 0.3), ("TACHO_SUP_IN", 3.9, 25.67, 0.6, 0.3),
                         ("AVR_IRQ", U7_X - 1.4, U7_Y + 2.6, 0.6, 0.3), ("AVR_IRQ", 4.2, XIAO_Y + 15.24 - 4.59, 0.6, 0.3)]
# Feste Niederspannungsleitungen und -Vias testweise abgeschaltet (Nutzer 13.11.2026): nach dem Umbau von NTC-, J8-,
# U4-, LED-, RTC- und TCA-Beschaltung erst das freie Ergebnis des Routers ansehen. Die Koordinaten oben passen zum Teil
# nicht mehr zur neuen Platzierung (NTC, J8, LEDs, U3-Kanäle, BTN) und müssen vor dem Einschalten geprüft werden.
# Ausgenommen sind die Versorgungsschienen +5V (Sensor-Ports, J19, XIAO) und +12V (PS2 -> J8), Nutzer 13.11.2026:
# ohne sie blieben +5V an J30/J31 und beide PS2-Pins offen (die Pins liegen in der Sperrfläche unter dem Wandler).
LV_FIXED = False
# 14.11.2026 wieder fest: die Treiberleitungen U7 -> U8 (oben, gerade), PWM/Reset/UPDI/UART/Tacho an U7 links, I2C-Hauptbus,
# XIAO_5V, AVR_IRQ, die U4-Gruppe samt HEAT_0_10V und die J7-Leitungen (Koordinaten am 14.11.2026 nachgeprüft)
LV_FIXED_NETS = {"+5V", "+12V", "+3V3", "GND", "SDA", "SCL", "LED_RUN", "LED_FAULT", "K4_CTL", "K1_CTL", "K2_CTL", "K3_CTL", "FAN_PWM_EXH", "FAN_PWM_SUP", "AVR_RST",
                 "UPDI", "UART_A2E", "UART_E2A", "TACHO_EXH_IN", "TACHO_SUP_IN", "XIAO_5V", "AVR_IRQ", "AVR_IRQ_X",
                 "HEAT_0_10V", "HEAT_OUT", "HEAT_FB", "HEAT_RC", "J7_P1", "J7_P2", "J7_12V",
                 "P1_ADC", "P2_ADC"}  # P1/P2_ADC: Freerouting liess sie wechselnd offen (14.11.2026)
if not LV_FIXED:
    MAINBOARD.fixed_tracks = _MAINS_FIXED + [t for t in MAINBOARD.fixed_tracks[len(_MAINS_FIXED):]
                                             if t[0] in LV_FIXED_NETS]
    MAINBOARD.fixed_vias = [v for v in MAINBOARD.fixed_vias if v[0] in LV_FIXED_NETS]
MAINBOARD.fixed_tracks += J20_TRACKS
# TP2 (+5V) fest (14.11.2026 im Lauf offen geblieben): auf der Unterseite schräg hoch auf ein Via unter C7, oben
# auf dessen Pad 1 (+5V, wie U6 Pin 1). Rechts daneben liegt TCA_RST auf der Unterseite (x 28,8).
MAINBOARD.fixed_tracks += [("+5V", "B", 0.5, [(TP_POS["+5V"][0], TP_POS["+5V"][1]), (26.6, 5.6), (27.8, 4.4), (27.8, 1.3)]),
                           ("+5V", "F", 0.5, [(27.8, 1.3), (27.8, -0.05)])]
MAINBOARD.fixed_vias += [("+5V", 27.8, 1.3, 0.6, 0.3)]
# F2 Pad 2 links an der J9-Wanne herunter und über der freien Pad 8 (4,5/-17,5) nach rechts zu Pin 7 (7,04/-17,5)
# (unter dem Gehäuse der Wanne, keine Vias)
MAINBOARD.fixed_tracks += [("J9_12V", "F", 0.5, [(F2_X - 1.4, F2_Y), (F2_X - 1.4, -19.6), (5.9, -19.6),
                                                 (7.04, -18.46), (7.04, -17.5)])]
# V4.1: Leiterbahnen aus V4 übernehmen (Stand der gebauten Boards vom 15.11.2026, archive/v4.0) statt neu zu routen
# (Nutzer 11.12.2026: ein neues Routing wäre ein Risiko). Geändert sind nur feste Leitungen (Bypass L_BYP) und die
# Knoten (eigene Platine, Bahnen über import_tracks); J9 ist gedreht, seine Pads behalten ihre Netze.
MAINBOARD.reuse_copper = "archive/v4.0/p300-mainboard/p300-mainboard.kicad_pcb"
MAINBOARD.reuse_skip_nets = ("N1_", "N2_", "N3_", "N4_")
# J9 ab V4.1 auf der Stelle gedreht: die alten TxD/RxD-Bahnen zwischen J9 und U80 entfallen (Bereich unten), neu fest:
# TxD von Pin 5 rechts an der Wanne herunter an die V4-Bahn vor U80 Pad 1 (11,86/-6,84); RxD von Pin 3 rechts herunter
# zu U80 Pad 3 (letztes Stück wie V4) und links zwischen den freien Pads 2 und 4 hindurch (je 0,27 mm) zu R81 Pad 1
MAINBOARD.reuse_drop_areas = [(2.0, -19.0, 11.5, -6.0)]
MAINBOARD.fixed_tracks += [
    ("J9_TXD", "F", 0.3, [(7.04, -14.96), (8.5, -14.96), (10.6, -12.86), (10.6, -8.1), (11.86, -6.84)]),
    ("J9_RXD", "F", 0.3, [(7.04, -12.42), (8.4, -11.06), (8.4, -6.16), (10.71, -3.85), (11.8625, -3.85)]),
    ("J9_RXD", "F", 0.3, [(7.04, -12.42), (5.77, -11.15), (3.2, -11.15), (2.678, -10.63), (2.678, -3.2)]),
]
# J20 -> Pull-ups/ESD (Netze der Ports 0/2, deren übrige alte Bahnen bleiben aus)
# Die drei übrigen Treiberleitungen U7 -> U8 (Pin 12/11/10 unten rechts -> U8 Pin 5/6/7) fest oben (Nutzer 14.11.2026:
# U7 -> U8 nur oben; als reine Lagenvorgabe legte der Abschluss-Lauf EXT1_CTL doch über die Unterseite): gerade herunter,
# unter C9 hindurch nach rechts, gestaffelt schräg auf die U8-Pins. BTN (Pin 9) läuft links daneben gerade herunter
# zu SW1 und kreuzt sie nicht.
MAINBOARD.fixed_tracks += [
    ("EXT1_CTL", "F", 0.25, [(U7_X + 2.75, U7_Y + 4.16), (U7_X + 2.75, U7_Y + 6.3), (U7_X + 3.35, U7_Y + 6.9),
                             (U8_X - 6.5, U7_Y + 6.9), (U8_X - 4.43, U8_Y + 0.635), (U8_X - 2.47, U8_Y + 0.635)]),
    ("EXT2_CTL", "F", 0.25, [(U7_X + 2.25, U7_Y + 4.16), (U7_X + 2.25, U7_Y + 6.8), (U7_X + 2.95, U7_Y + 7.5),
                             (U8_X - 5.5, U7_Y + 7.5), (U8_X - 4.1, U8_Y + 1.905), (U8_X - 2.47, U8_Y + 1.905)]),
    ("BZ_CTL", "F", 0.25, [(U7_X + 1.75, U7_Y + 4.16), (U7_X + 1.75, U7_Y + 7.3), (U7_X + 2.55, U7_Y + 8.1),
                           (U8_X - 4.0, U7_Y + 8.1), (U8_X - 3.27, U8_Y + 3.175), (U8_X - 2.47, U8_Y + 3.175)]),
]
MAINBOARD.keepouts.append((U7_X + 2.5, U7_Y + 6.4, U8_X - 3.0, U7_Y + 8.6))  # Weg der Treiberleitungen unter C9
MAINBOARD.top_only_nets = []  # Lagenvorgabe für den Router (generate.py restrict_layer), derzeit nicht nötig
MAINBOARD.keepouts += [(48.5, -6.0, 56.0, -2.2)]  # Wege frei von automatisch gesetzten Teilen
MAINBOARD.keepouts.append((46.3, -23.3, 54.6, -7.9))  # Weg von SDA3/SCL3 zu U3 von automatisch gesetzten Teilen frei halten
# Freiraum um U7 für automatisch platzierte Teile (Fanout der 0,5-mm-Pins), Abblockung sitzt fest in den Ecken
MAINBOARD.keepouts.append((U7_X - 7.7, U7_Y - 7.7, U7_X + 7.7, U7_Y + 7.7))
# Abstandszone zwischen der GND-Fläche oben (bis y = -8) und den Netzsteckern J1-J3: keine Leiterbahnen/Vias
# Abstandszone vor J1-J3: in der Erweiterung bis zu ihrer rechten Kante (x 69,5), rechts davon ab der Oberkante y 0
MAINBOARD.route_keepouts = [(56.0, -8.0, 69.5, 0.0), (56.0, 0.0, 128.6, 4.5)]
# nur für den Autorouter: 230-V-Bereich, in dem nur die fest vorgegebenen Netzleitungen liegen
MAINBOARD.router_keepouts = [
    (PS2_VOUT_X - 4.5, PS2_Y - 3.89, PS2_VIN_X + 4.42, PS2_Y + 3.61),  # unter PS2 nichts routen (Datenblatt TSR 2, S. 4)
    (56.0, 4.5, 128.6, 22.5),     # 230 V oben (J1-J3, F1, RV1) bis über die Spule von K4
    (79.5, 22.5, 128.6, 59.0),    # 230 V rechts der Relaisspulen (Kontakte, Leitungen zu J2, F1)
    # Lücke zwischen Schlitz 2 (Ende x 80) und Schlitz 3 (ab y 23,5) rechts der K4-Spule: keine Niederspannung,
    # sonst kommt sie den Alarmleitungen (x 81,95) ohne Schlitz dazwischen näher als 8 mm (Lauf 07.11.2026: 5,1 mm)
    (74.9, 21.5, 79.5, 24.0),
    # Streifen direkt unter Schlitz 2 links davon: Niederspannung erst ab y 23,9 (Spulenpads ab 24,0), sonst kommt sie
    # dem Alarm-Gang unter J3 (y 17,4) über den Schlitz näher als 6 mm (Lauf 07.11.2026: +12 V mit 5,1 mm)
    (56.0, 21.5, 74.9, 23.9),
    # unter PS1 Kupfer nur bis x 84 (Nutzer 12.11.2026: Flächen weiter weg von 230 V): Ausgangspins bei x 72,5,
    # Netz-Pins bei x 111 -> 27 mm statt 12 mm
    (84.5, 59.0, 128.6, 80.6),    # 230-V-Seite von PS1
]
# Bestückungsvarianten: Teile, die bei der Variante nicht bestückt werden (Footprints bleiben)
MAINBOARD.variants = {"without-heater": ["K4"]}  # J3 bleibt (Störmelder)
# Nur SMD bei JLC bestücken, alle bedrahteten Teile von Hand (Nutzer 15.11.2026: "THT kann ich auch selbst löten"):
# spart die Rüstgebühren der vielen Stecker-, Relais- und Wandlertypen und das Handlöten bei JLC
_THT_FP = ("Connector_Molex", "Connector_IDC", "Connector_PinHeader", "Connector_PinSocket", "JST_ZH", "Relay",
           "Converter_ACDC", "Converter_DCDC", "RV_Disc", "Buzzer", "SW_PUSH", "Fuseholder", "CP_Radial")
MAINBOARD.variants["smd-only"] = sorted(p.ref for p in parts if any(k in p.footprint for k in _THT_FP))
MAINBOARD.small_refs_to_fab = True
MAINBOARD.refs_under_parts = True  # und klein unter dem Bauteil im Bestückungsdruck (Nutzer 15.11.2026)
# Referenzen in den Bestückungsplan, wo sie auf dem Bestückungsdruck keinen Platz haben: Sensor-Nodes (Streifen zu
# schmal), ESD-Bausteine an den Ports (SOT-23-6 zwischen den Steckern), Testpunkte
for _p in parts:
    if _re_mod.match(r"^[A-Z]+2[1-4]\d$", _p.ref) or _re_mod.match(r"^U2[0-7]$", _p.ref) or _re_mod.match(r"^TP\d$", _p.ref):
        _p.ref_fab = True
MAINBOARD.stitch_islands = True
# Stecker und Lötbrücke lesbar beschriften („J4 Fan control“), Sensor-Nodes ausgenommen (Lötaugen dort im Plan)
MAINBOARD.label_pattern = r"^(J(?!2[1-4]\d$)\d+|JP\d+|F\d+)$"  # auch alle Sicherungen (Nutzer 13.11.2026)
# Stiftleisten: jeder Signalname direkt neben seinem Pin (Nutzer 04.11.2026). J15 senkrecht zwischen U8 und J15,
# J17 waagerecht zwischen U1A und J17.
# 3D-Modelle für Bauteile ohne Modell in der KiCad-9-Bibliothek (Nutzer 04.11.2026: Herstellermodell, sonst
# Platzhalter). Herstellermodelle: hw/3dmodels/vendor/SOURCES.md. Platzhalter: Quader in Courtyard-Größe, Höhe aus
# dem Datenblatt bzw. geschätzt (~), nur für die 3D-Ansicht und Höhenkontrolle, nicht für genaue Mechanik.
MODELS_VENDOR = {  # Footprint: (Datei, Drehung X/Y/Z, z-Nullpunkt des Modells = Platinenoberfläche)
    "Sensirion_SCD4x-1EP_10.1x10.1mm_P1.25mm_EP4.8x4.8mm": ("Sensirion_SCD4x.step",),
    # Molex über TraceParts, JST von jst-mfg.com (vom Nutzer geladen, 04.11.2026): "Y oben" -> um X um -90° drehen,
    # dann 180° um Z, sonst liegen Rastnase bzw. Gehäuseüberstand auf der falschen Seite (Nutzer 06.11.2026)
    "Molex_Mini-Fit_Jr_5566-02A_2x01_P4.20mm_Vertical": ("Molex_39-28-1023_Mini-Fit_Jr_2x01.step", (-90, 0, 180), True),
    "Molex_Mini-Fit_Jr_5566-06A_2x03_P4.20mm_Vertical": ("Molex_39-28-1063_Mini-Fit_Jr_2x03.step", (-90, 0, 180), True),
    "Molex_Mini-Fit_Jr_5566-08A_2x04_P4.20mm_Vertical": ("Molex_39-28-1083_Mini-Fit_Jr_2x04.step", (-90, 0, 180), True),
    "JST_ZH_B5B-ZR_1x05_P1.50mm_Vertical": ("JST_B5B-ZR.step", (-90, 0, 180), True),
    "JST_SH_BM02B-SRSS-TB_1x02-1MP_P1.00mm_Vertical": ("kicad/JST_SH_BM02B-SRSS-TB_1x02-1MP_P1.00mm_Vertical.step",),
    # eigene Nachbauten aus den Datenblattmaßen (3dmodels/own/make_models.py), im Repository, ohne Ausrichtung
    "Converter_ACDC_MeanWell_IRM-10-xx_THT": ("own/MeanWell_IRM-10.wrl",),
}
_WHITE, _BLACK, _GREY = (0.92, 0.92, 0.88), (0.12, 0.12, 0.12), (0.45, 0.45, 0.45)
MODELS_PLACEHOLDER = {  # Footprint: (Höhe mm, Farbe)
    "Molex_Mini-Fit_Jr_5566-02A_2x01_P4.20mm_Vertical": (9.6, _WHITE),   # ~ Höhe Mini-Fit-Jr.-Stiftleiste
    "Molex_Mini-Fit_Jr_5566-06A_2x03_P4.20mm_Vertical": (9.6, _WHITE),
    "Molex_Mini-Fit_Jr_5566-08A_2x04_P4.20mm_Vertical": (9.6, _WHITE),
    "JST_ZH_B5B-ZR_1x05_P1.50mm_Vertical": (6.0, _WHITE),                # ~
    "Sensirion_DFN-4_1.5x1.5mm_P0.8mm_SHT4x_NoCentralPad": (0.5, _GREY), # SHT45 1,5 x 1,5 x 0,5 mm
    "Sensirion_SCD4x-1EP_10.1x10.1mm_P1.25mm_EP4.8x4.8mm": (6.5, _GREY), # SCD41 10,1 x 10,1 x 6,5 mm
    # SGP41: das Sensirion-Modell trägt die Aufschrift "SGP40" (Nutzer 04.11.2026) -> neutraler Quader, 0,85 mm
    "Sensirion_SGP41_DFN-6_2.44x2.44mm_P0.8mm": (0.85, _GREY),
    "Converter_DCDC_TRACO_TSR-2_THT": (10.1, _BLACK),  # TSR 2: 14,0 x 7,5 x 10,1 mm (Datenblatt S. 4)
}
MAINBOARD.models_vendor = MODELS_VENDOR
MAINBOARD.dnp_refs = NODE_DNP  # nicht bestückte Teile der Sensor-Nodes: kein 3D-Modell, DNP-Kennzeichen
# Sensor-Nodes im Bestückungsdruck beschriften (Nutzer 04.11.2026): zwischen unterem M2-Loch und Flachband-Lötfeld,
# Node n gehört an J29+n (Sensor n auf dem Mainboard)
for _i in range(4):
    # zwei Zeilen 0,8 mm zwischen dem unteren M2-Loch (Kopf bis ~39,0) und dem Flachband-Lötfeld: Nummer und
    # Einbauort englisch (EN 16798: outdoor/supply/extract/exhaust air), Nutzer 04.11.2026
    _cx = NODE_X0 + _i * (NODE_W + 2.0) + NODE_W / 2
    _place = NODES[_i][0]
    MAINBOARD.texts.append((_cx - 2.9, NODE_TOP + 39.3 + NODE_DY, "Sensor %d" % (_i + 1), 0.8, "F"))  # eine Zeile höher
    MAINBOARD.texts.append((_cx - len(_place) * 0.36, NODE_TOP + 40.6 + NODE_DY, _place, 0.8, "F"))
MAINBOARD.models_placeholder = MODELS_PLACEHOLDER
# Warnschraffur am Rand des 230-V-Bereichs (Nutzer 04.11.2026): Band ~2,5 mm auf der Netzseite entlang der
# Isolationsgrenze (Schlitze bei J3, Relaiskontakte, unter K3, neben den Netz-Pins von PS1), Linie an der Grenzkante.
# Nur Bestückungsdruck; QR-Code, Logo und Beschriftungen bleiben frei.
MAINBOARD.hatch = [(63.3, 0.5, 65.8, 17.5), (63.3, 17.5, 79.0, 19.3), (79.2, 17.5, 81.7, 54.3),
                   (79.2, 54.3, 105.8, 56.8), (106.0, 54.3, 108.5, 80.1),
                   # auch an den Platinenrändern des Netzbereichs (Nutzer 04.11.2026): oben, rechts, unten
                   (65.8, 0.5, 128.1, 3.0), (125.6, 3.0, 128.1, 80.1), (105.7, 77.6, 125.6, 80.1)]
MAINBOARD.hatch_border = [(63.3, 0.5), (63.3, 19.3), (79.2, 19.3), (79.2, 56.8), (106.0, 56.8), (106.0, 80.1)]
MAINBOARD.label_aligned = {"J15": "left", "J17": "above", "J19": "above",  # J19: "5V GND" je Pin darüber (Nutzer 14.11.2026)
                           "J14": ("below", "3V3 UPDI GND", True)}  # UPDI: Namen quer unter den Pins
# J30 und J31 gleich: senkrecht links neben der Wanne (Nutzer 04.11.2026)
MAINBOARD.label_side = {"J30": ("left", 90), "J31": ("left", 90),
                        # Nutzer 12.11.2026: um 90° gedreht, mittig neben dem Stecker (feste Position x, y)
                        "J5": ("left", 90, (14.58, 18.2)), "J8": ("left", 90, (J8_X - 4.9, 17.7)),
                        "J7": ("left", 90, (45.8, 18.2)),  # dicht links an J7 (Nutzer 14.11.2026), vorher x 44,7
                        "J4": ("left", 90, (2.6, 22.3)),   # links neben der Tacho-Spalte (R35-R38, C37, C38)
                        # J16/J18 einzeln, die Belegung für beide in einer Zeile darüber, gestrichelter Rahmen
                        "J16": ("above", 0, (59.0, 27.6)), "J18": ("above", 0, (65.0, 26.8)),
                        "J13": ("above", 0, (54.1, 65.2)),
                        # F3 senkrecht links neben der Sicherung (Nutzer 14.11.2026: Zuordnung neben dem RTC-Rahmen unklar)
                        "F3": ("left", 90, (53.3, 30.4), 0.8),
                        "F2": ("above", 0, (F2_X + 1.2, F2_Y - 2.0), 0.8)}  # über F2; die Zeile über J9 bleibt für J9
MAINBOARD.label_text = {"J16": "J16", "J18": "J18", "J13": "J13\n12V", "F3": "F3 PTC 100mA", "F2": "F2 PTC 200mA"}  # statt "Referenz Wert"
MAINBOARD.texts.append((58.6, 25.2, "RTC bat.", 1.0, "F"))  # Polung steht als "+" an den Steckern (bei beiden Pin 2)
# "+" unter Pin 1 beider Stecker (Nutzer 13.11.2026: Plus auf derselben Seite und markiert)
MAINBOARD.texts.append((57.25, 35.3, "+", 1.0, "F"))
MAINBOARD.texts.append((64.1, 35.3, "+", 1.0, "F"))
MAINBOARD.silk_dashed = [(56.1, 24.0, 68.3, 36.1)]  # Rahmen um J16, J18 und ihre gemeinsame Beschriftung (über BZ1)
# mit OPTION_FRAMES (unten) offen: die linke Kante im y-Bereich von F3 (Courtyard) zeichnet der J7-Rahmen
_RTC_SHARED = (28.2, 32.8)
# Rahmen um optionale Bestückung (Nutzer 11.12.2026, zur Ansicht): je Option gestrichelt um alle zugehörigen Teile.
# Je Baugruppe ein geschlossener Rahmen, J7/J8/J3 mit verschiedenem Linienmuster (Nutzer 11./12.12.2026). Ohne
# Beschriftung: die Stecker tragen ihren Namen, ein Text am Rahmen fände kaum freien Platz. Abschalten:
# OPTION_FRAMES = False
OPTION_FRAMES = True
if OPTION_FRAMES:
    MAINBOARD.option_frames = [  # (Beschriftung, Teile, Rand mm, Linienmuster Strich/Lücke mm)
        # J7 gepunktet, mit F3 (Versorgung der alten Drucksensorplatine). Zwischen F3 und J16 sind nur 0,28 mm: F3 ohne
        # Rand, dort bildet der J7-Rahmen zugleich die linke Kante des RTC-Rahmens (Nutzer 12.12.2026)
        # Kante gerade von C60 über F3 zu C62 (Nutzer 13.12.2026): konvexe Hülle der drei
        (None, ["J7", "R60", "R61", "R62", "R63", ["C60", ("F3", 0.0), "C62"]], 0.3, (0.2, 0.45)),  # gepunktet
        (None, ["J8", "R73", "R74", "R75", "R76", "R77", "R78", "R79", "C74", "C76", "C78",
                "U4", "C69", "R70", "R71", "R72", "C70"], 0.3, (2.0, 0.6)),  # lang gestrichelt
        (None, ["J3", "K1", "K4"], 0.3, (2.0, 0.5, 0.2, 0.5)),  # Strich-Punkt
        # I2C-Sensoren (Nutzer 13.12.2026), kurz gestrichelt wie der RTC-Rahmen: SDP810-Stecker J20, Sensor-Ports
        # J30-J34 mit Pull-ups und ESD-Schutz. Der TCA9548A (U3) bleibt draußen: die RTC hängt an Kanal 2.
        # Als Rechteck (Nutzer 13.12.2026). Links ohne Rand (J9 liegt 0,5 mm daneben), unten 0,1 mm (R52 darunter).
        (None, [("J20", 0.0), ("J32", 0.0)] + ["J%d" % (30 + n) for n in (0, 1, 3, 4)] +
         ["R%d" % (100 + n) for n in range(10) if n not in (0, 1)] + [("R100", 0.1), ("R101", 0.1)] +
         [("U30", 0.1), ("U31", 0.1)] + ["U%d" % (30 + n) for n in range(2, 5)], 0.3, (1.0, 0.6), True),
    ]
    _y0, _y1 = _RTC_SHARED
    MAINBOARD.silk_dashed = [[(56.1, _y0), (56.1, 24.0), (68.3, 24.0), (68.3, 36.1), (56.1, 36.1), (56.1, _y1)]]
# Plätze der fest gesetzten Beschriftungen von automatisch platzierten Teilen frei halten
MAINBOARD.keepouts += [(45.2, 12.3, 46.4, 24.1), (22.0, -7.5, 29.9, -6.3), (1.6, 16.0, 3.6, 28.6), (56.1, 24.0, 68.3, 29.6), (52.2, 63.5, 56.0, 66.9)]
# H2-Referenz unter das Loch: darüber liegt die Bruchkante zu den Sensor-Nodes (Nutzer 04.11.2026; H2 bleibt)
# Testpunkte am unteren Rand: Referenz und Netzname übereinander über dem Lötauge (Nutzer 13.11.2026)
# Bestückungsdruck (Nutzer 14.11.2026: Beschriftung lag nur im Bestückungsplan, dort teils über den Rand): Netzname
# senkrecht direkt über dem Lötauge, Raster 3 mm reicht für waagerechte Schrift nicht.
for _net in ("+12V", "+3V3", "GND"):
    MAINBOARD.texts.append((TP_POS[_net][0], TP_POS[_net][1] - 1.3, _net, 0.8, "F", 90))
# TP2 (+5V) oben unter U6: waagerecht rechts neben dem Lötauge, bis knapp vor den Rahmen von PS2 (x 30,0)
MAINBOARD.texts.append((TP_POS["+5V"][0] + 0.95, TP_POS["+5V"][1], "+5V", 0.8, "F"))
MAINBOARD.value_hidden = ["J17"]  # Belegung steht schon im Bestückungsdruck; der senkrechte Wert ragte unten über den Rand
MAINBOARD.value_pos = {"TP%d" % _n: (TP_POS[_net][0], TP_POS[_net][1] - 1.65) for _n, _net in ((1, "+12V"), (3, "+3V3"), (4, "GND"))}
MAINBOARD.ref_pos = {"H2": (123.3, 8.4),
                     **{"TP%d" % _n: (TP_POS[_net][0], TP_POS[_net][1] - 2.75) for _n, _net in ((1, "+12V"), (3, "+3V3"), (4, "GND"))},
                     "PS1": (94.5, 68.0), "PS2": (40.6, 3.9),  # auf dem Gehäuse
                     "BZ1": (63.0, 38.4),  # auf etwa 2 Uhr neben dem Summer (Nutzer 13.11.2026)
                     "U3": (54.6, -4.0),                        # auf die rechte Seite (Nutzer 04.11.2026)
                     "U9": (56.7, 4.3)}                         # RTC: Beschriftung rechts daneben (Nutzer 04.11.2026)
# Bolzen H1/H3 auf Hauserde: kupferfreie Schutzzone auf allen Lagen (keine Bahnen, Vias, Flächen), Radius 5,5 mm
# = angenommene Metallscheibe Ø 10 mm + 0,5 mm (wie bei den Sensor-Nodes; Nutzer 04.11.2026). H2/H4 liegen im
# Netzbereich und sind über pe_bolts geprüft.
MAINBOARD.keepout_circles = [(5.3, 5.3, 5.5), (5.3, 75.3, 5.5)]
# QR-Code zum Repository rechts neben den Relais, Version darüber (Nutzer 04.11.2026). Bestückungsdruck über
# Leiterbahnen ist unkritisch; Vias und Pads bleiben frei (geprüft: Vias bei 103,7/40 und 101/52).
# Mitte zwischen Relais (rechte Kante x 97,2) und Sicherungskörper (linke Kante x 116,05): x 106,6; senkrecht
# zwischen dem L_F-Via (103,7/38,8) und dem Via (101/52, ehemals BYP_SUMMER), je ~0,2 mm Luft. 29 Module x 0,39 mm
# = 11,31 mm.
MAINBOARD.qr = ("https://github.com/d00616/P300", 106.6 - 5.655, 39.7, 0.39)
MAINBOARD.texts.append((101.2, 37.4, "CERN-OHL-S-2.0", 0.8, "F"))  # zwischen Logo und QR-Code  # Hardware-Lizenz unter dem OSHW-Logo (hw/LICENSE)
# Source Location (CERN-OHL-S v2 Abschnitt 4) steht im QR-Code; Klartext und Version entfallen (Nutzer 04.11.2026)
MAINBOARD.keepouts += [(x0 - 0.5, y0 - 0.5, x1 + 0.5, y1 + 0.5) for x0, y0, x1, y1 in MAINBOARD.slots]  # keine Teile auf Schlitzen
MAINBOARD.mpn_by_lcsc = MPN_BY_LCSC
# Teile ohne LCSC-Nummer: nicht in JLC-Stückliste und CPL (dort per Global Sourcing nachtragen oder von Hand löten),
# aber in der MPN-Stückliste.
MAINBOARD.mpn_by_ref = {"PS2": ("Traco", "TSR 2-2450"), "J18": ("Molex", "53047-0210"),
                        "C1": ("Nichicon", "UHE1E221MPD")}  # nicht bei LCSC: von Hand oder Global Sourcing
# Lose Teile ohne Footprint (von Hand stecken): Abdeckkappe und Sicherung für F1
MAINBOARD.extra_bom = [("F1 (Abdeckkappe)", 1, "Schurter", "0853.0576", "C17551896",
                        "Kappe mit Sicherungsklemme für den Sicherungshalter F1 (OGN), von Hand aufstecken"),
                       ("F1 (Sicherung)", 1, "Littelfuse", "0215004.MXP", "",
                        "Feinsicherung 5x20 T 4 A 250 V, Keramik, Reichelt LITT 0215004.MXP")]
MAINBOARD.keepouts.append((U7_X + 4.5, U7_Y - 0.7, U8_X - 3.0, U8_Y - 0.4))  # Weg der Treiberleitungen U7 -> U8
MAINBOARD.keepouts += [(x0 - 0.5, y0 - 0.5, x1 + 0.5, y1 + 0.5) for x0, y0, x1, y1 in node_slots]  # keine Teile auf Schlitzen
MAINBOARD.extra_zones = node_zones  # GND-Fläche je Node (oben/unten, Innenlagen frei)
# Kupfer frei um die Node-Löcher (Schrauben/Halter unbekannt)
MAINBOARD.route_keepouts += [(x - 2.1, y - 2.1, x + 2.1, y + 2.1) for x, y in node_holes]  # Kopf M2 Ø 3,8 mm
MAINBOARD.route_keepouts += [(x - 0.3, y - 0.75, x + 0.3, y + 0.75) for x, y in node_sht]  # unter dem SHT45
MAINBOARD.default_class_nets = []
for _n in range(1, 5):
    MAINBOARD.power_nets += ["N%d_GND" % _n, "N%d_5V" % _n, "N%d_3V3" % _n]
    # Node-Ströme < 100 mA (SPS30 ~80 mA): 0,3 mm reichen
    MAINBOARD.default_class_nets += ["N%d_GND" % _n, "N%d_5V" % _n, "N%d_3V3" % _n]
MAINBOARD.default_class_nets += ["RTC_VB"]  # nA: normale Leiterbahn an den feinen Pads von U9
MAINBOARD.gnd_zone = ((0.5, -36.6), (69.0, -36.6), (69.0, -8.0), (56.0, -8.0), (56.0, 24.5), (73.0, 24.5), (75.3, 26.8),  # Fase und Kante x 75,3: Alarmleitungen (x 81,95) >= 6 mm über Schlitz 3
                      (75.3, 59.5), (84.0, 59.5), (84.0, 80.1), (0.5, 80.1))  # Umbau 04.11.2026  # über der Netzseite >= 15 mm Abstand
MAINBOARD.horizontal_symbols = ["Device:R", "Device:C", "Device:D_Small", "Device:LED", "Device:Fuse", "Device:Polyfuse", "Device:Varistor"]
MAINBOARD.power_symbols = {"GND": "power:GND", "+12V": "power:+12V", "+5V": "power:+5V", "+3V3": "power:+3V3"}
# (Titel, Erklärung, maximale Breite in mm)
MAINBOARD.groups = [
    ("Mains input and power supply", "230 V via external shut-off device (chimney sweep). J1/J2 Molex Mini-Fit as original.\n"
     "Fuse T 4 A, varistor, AC/DC module 12 V. J2: 1/2 L fans, 3/4 bypass summer/winter, 5-7 N.", 260),
    ("Relays: alarm, bypass, heater enable", "K1 alarm (J3 3/6, COM/NO, closes on error). Fans permanently on L (stop via 0 V). K2 bypass on, K3 selects direction\n"
     "(rest = winter): never both wires live. K4 dry contact. ULN2003A drivers with pull-down: off while booting.", 330),
    ("Low-voltage supply", "JP1 (bridged, cut for development) separates PS1; J13 feeds 12 V from a lab supply. 230 V -> 12 V Mean Well IRM-10-12 (10 W),\n12 V -> 5 V Traco TSR 2-2450 (2 A), 5 V -> 3.3 V (AP2112K). MLCC only, C1 optional long-life electrolytic (THT). Test points TP1-TP4.", 260),
    ("Controllers: AVR128DA48 + XIAO (socketed)", "AVR: fans, tacho, relays incl. bypass interlock, NTC (12-bit ADC), SDP810, I2C sensors, UI, frost protection,\n"
     "J9 remote (USART2), RTC U9 (behind TCA ch 2); runs on its own without the ESP. ESP (XIAO socket): Wi-Fi, Home Assistant. D0 = event line from AVR.\n"
     "UART between both; ESP programs the AVR via UPDI (D2 via 1k R2, D3 via 1k R5). USB-C on the XIAO itself.", 300),
    ("Fans (J4)", "Optocoupler switches the fan's +10 V reference onto its control input via PWM (0-10 V/PWM).\n"
     "47k keeps the input at 0 V without PWM. Tacho open collector, pull-up 3.3 V, RC filter.", 330),
    ("Temperatures (J5)", "NTC ~2.7 kOhm to GND, reference 2.7 kOhm 0.1 % to 3.3 V, 100 nF at the divider, 1 kOhm series (ESD)\nto the AVR ADC (ref = VDD), ratiometric.", 330),
    ("I2C: SDP810, multiplexer, sensor ports", "AVR TWI1 -> TCA9548A (0x70, reset by AVR) only. Sensor ports 1-5 (J30-J34) = ch 7/4/6/5/3, RTC ch 2.\nJ20 (2x5, both SDP810 in one ribbon cable): exhaust shares ch 7 (port 1), supply ch 6 (port 3). Pull-ups, ESD at each connector.", 420),
    ("Pressure board, analog (J7, original)", "J7 like original 'P': 1 12 V (PTC), 2/3 sensor 1/2 (SDP1000 board, 1-5 V),\n4 GND. Divider 20k/33k + 100 nF -> AVR ADC PD2/PD1.", 220),
    ("Heater 0-10 V and inputs (J8)", "AVR DAC (PD6, 0-3.3 V) -> RC -> LM321 (x3, 12 V) -> 100 Ohm -> J8 pin 5 (as original; enable contact K4 -> J3). J8 inputs 0-10 V\n(pin 2 air quality -> PD5, 4 humidity -> PD4, 7 external volume flow -> PD3, all AVR ADC) via 33k/10k.", 300),
    ("Expansion / remote (J9, optional)", "Like original COM (1 12 V via PTC, 3 TX, 5 RX, 7 GND), even row unused.\nAVR USART2: PF0 = TX, PF1 = RX, both via 1k, ESD array U80 above J9.", 260),
    ("Sensor node 1 (outdoor air)", "Break-off strip, ribbon soldered -> J30. SHT45, SGP41, SPS30 (JST ZH).\nCO2 header not fitted. Own 3.3 V LDO from 5 V.", 200),
    ("Sensor node 2 (supply air)", "Break-off strip, ribbon soldered -> J31. SHT45, SGP41, SPS30.\nCO2 header not fitted.", 200),
    ("Sensor node 3 (extract air)", "Break-off strip, ribbon soldered -> J32. SHT45, SGP41, SPS30,\nCO2 module header (self-soldered).", 200),
    ("Sensor node 4 (exhaust air)", "Break-off strip, ribbon soldered -> J33. SHT45 only.\nSPS30/SGP41/CO2 header not fitted.", 200),
    ("User interface: LEDs, buzzer", "On the AVR: LEDs run/fault, active buzzer 12 V. No buttons (unit is closed in operation).", 260),
]
MAINBOARD.mains_nets = ["L_IN", "L_F", "N", "L_BYP", "BYP_WINTER", "HEAT_EN_COM", "HEAT_EN_NO",
                        "ALARM_COM", "ALARM_NO"]

# ---------------------------------------------------------------------------
# Sensor-Node einzeln: dieselben Teile wie Node 1, lokal (Ursprung oben links am Streifen) und mit einfachen
# Netznamen. Wird separat geroutet; seine Leiterbahnen übernimmt das Panel für alle vier Nodes (import_tracks).
# So sind die Nodes identisch, und der Autorouter des Mainboards muss sich nicht durch die engen Streifen arbeiten.
# Der Entwurf lässt sich auch einzeln bestellen.
# ---------------------------------------------------------------------------
import copy as _copy  # noqa: E402
import os as _os  # noqa: E402
import re as _re  # noqa: E402

_NODE_NETS = {"GND": "GND", "5V": "+5V", "3V3": "+3V3", "3V3_SGP": "3V3_SGP", "SDA": "SDA", "SCL": "SCL"}
_node_parts = []
for _p in parts:
    if _re.match(r"^[A-Z]+21\d$", _p.ref):
        _q = _copy.copy(_p)
        _q.x, _q.y = _p.x - NODE_X0, _p.y - NODE_TOP
        _q.auto = False
        _q.group = "Sensor node"
        _q.nets = {pin: _NODE_NETS.get(n_[3:], n_) if n_.startswith("N1_") else n_ for pin, n_ in _p.nets.items()}
        # einzeln bestellt ist alles bestückt (Nutzer 11.12.2026): Panel-Kennzeichen von Node 1 zurücknehmen
        _q.order = _q.order.replace("NICHT BESTÜCKEN - ", "")
        _q.lcsc = LCSC_BY_REF.get(_p.ref) or LCSC_BY_VALUE.get((_p.symbol, _p.value), "")
        if _q.ref == "J213":  # CO2-Stiftleiste: THT, selbst gelötet
            _q.lcsc = ""
            _q.order = "SELBST LÖTEN - " + _q.order
        _node_parts.append(_q)
SENSOR_NODE = Board(
    name="p300-sensor-node",
    title="P300 sensor node",
    description="Sensor node 12.8 x 41.7 mm V4.1: SHT45, SGP41, SPS30 (JST ZH), CO2 module header, ribbon soldered, own 3.3 V",
    size=(NODE_W, NODE_H),
    power_nets=["GND", "+5V", "+3V3"],
    parts=_node_parts,
    texts=[],
)
SENSOR_NODE.default_class_nets = ["GND", "+5V", "+3V3"]
SENSOR_NODE.all_refs_to_fab = True  # Streifen zu schmal für Referenzen im Bestückungsdruck
SENSOR_NODE.default_track = 0.2  # SHT45 (DFN-4, Pads 0,5 x 0,3 mm): mit 0,3 mm kam der Router nicht aus den Pads
SENSOR_NODE.power_symbols = {"GND": "power:GND", "+5V": "power:+5V", "+3V3": "power:+3V3"}
SENSOR_NODE.groups = [("Sensor node", "Ribbon soldered (1 GND, 2 SDA, 3/4 +5V, 5 SCL, 6 GND, mirror-symmetric). SHT45 at the tip,\n"
                       "CO2 module header (1 GND, 2 3V3, 3 SCL, 4 SDA) across the tip. All parts fitted when ordered alone.\n"
                       "AP2112K: own 3.3 V from 5 V.", 260)]
# Beschriftung (Nutzer 11.12.2026): einzeln bestellt sind alle Knoten gleich; Rückseite mit Name, Version und einem
# weißen Feld, auf das man mit einem Stift die Nummer (Messort) schreibt. Zwischen Regler und SPS30-Stecker, dort
# liegen auf der Rückseite keine Lötaugen.
SENSOR_NODE.texts = [(10.6, 25.3, "Sensor V4.1", 0.8, "B")]  # Rückseite gespiegelt: läuft ab x nach links
SENSOR_NODE.silk_fields = [(2.4, 15.6, 10.4, 21.0, "B")]
SENSOR_NODE.slots = [(x0 - NODE_X0, y0 - NODE_TOP, x1 - NODE_X0, y1 - NODE_TOP) for x0, y0, x1, y1 in node_slots[:2]]
SENSOR_NODE.route_keepouts = [(x - NODE_X0 - 2.1, y - NODE_TOP - 2.1, x - NODE_X0 + 2.1, y - NODE_TOP + 2.1)
                              for x, y in node_holes[:2]] + [
    (x - NODE_X0 - 0.3, y - NODE_TOP - 0.75, x - NODE_X0 + 0.3, y - NODE_TOP + 0.75) for x, y in node_sht[:1]]
# Längskanten 0,8 mm frei: Stempellöcher und Bruchkante sitzen dort
SENSOR_NODE.route_keepouts += [(0.0, 0.0, 0.8, NODE_H), (NODE_W - 0.8, 0.0, NODE_W, NODE_H)]
SENSOR_NODE.keepouts = [(x0 - 0.5, y0 - 0.5, x1 + 0.5, y1 + 0.5) for x0, y0, x1, y1 in SENSOR_NODE.slots]
# 3V3_SGP von R211 Pad 2 zum SGP41 (Pad 1) fest über die Unterseite: Freerouting fand den Weg um das SGP41 herum nicht
# in jedem Lauf (14.11.2026 offen). Führung wie im Lauf vom 12.11.2026 (Stand 9430e7d), relativ zu U213.
_SGP_X, _SGP_Y = 9.6, 21.8 + NODE_DY  # U213
SENSOR_NODE.fixed_tracks = [
    ("3V3_SGP", "F", 0.2, [(_SGP_X - 1.15, _SGP_Y - 0.8), (_SGP_X - 1.9463, _SGP_Y - 0.8), (_SGP_X - 1.9463, _SGP_Y - 1.3667)]),
    ("3V3_SGP", "B", 0.2, [(_SGP_X - 1.9463, _SGP_Y - 1.3667), (_SGP_X - 0.3922, _SGP_Y + 0.1874), (_SGP_X - 0.3922, _SGP_Y + 4.2047)]),
    ("3V3_SGP", "F", 0.2, [(_SGP_X - 0.3922, _SGP_Y + 4.2047), (_SGP_X + 0.9125, _SGP_Y + 2.9)]),  # R211 Pad 2
    # V4.1: C211 Pad 1 (VDD-Puffer) direkt an den Knick neben SGP41 Pad 1 (im ersten Lauf offen)
    ("3V3_SGP", "F", 0.2, [(_SGP_X - 1.9463, _SGP_Y - 0.8), (6.6, _SGP_Y - 0.775)]),
    # V4.1: +3V3 von R211 Pad 1 über R211 hinweg rechts herum an SGP41 Pad 5 (VDDH); im ersten Lauf blieb sie offen
    ("+3V3", "F", 0.2, [(_SGP_X - 0.9125, _SGP_Y + 2.9), (_SGP_X - 0.9125, _SGP_Y + 1.9), (_SGP_X + 1.9, _SGP_Y + 1.9),
                        (_SGP_X + 1.9, _SGP_Y), (_SGP_X + 1.15, _SGP_Y)]),
]
SENSOR_NODE.fixed_vias = [("3V3_SGP", _SGP_X - 1.9463, _SGP_Y - 1.3667, 0.8, 0.4),
                          ("3V3_SGP", _SGP_X - 0.3922, _SGP_Y + 4.2047, 0.8, 0.4)]
_node_pcb = _os.path.join(_os.path.dirname(_os.path.abspath(__file__)), "p300-sensor-node", "p300-sensor-node.kicad_pcb")
# Node-Flächen für den Router des Mainboards sperren (die Node-Leiterbahnen kommen fertig aus p300-sensor-node)
MAINBOARD.router_keepouts.append((NODE_X0 - 0.5, NODE_TOP, 128.6, -1.5))
MAINBOARD.router_keepouts += [(_RL[0], NODE_TOP, 0.0, 80.6), (128.6, NODE_TOP, _RR[1], 80.6)]  # Kantenschienen
MAINBOARD.import_tracks = [(_node_pcb, NODE_X0 + _i * (NODE_W + 2.0), NODE_TOP,
                            {v_: "N%d_%s" % (_i + 1, k_) for k_, v_ in _NODE_NETS.items()}) for _i in range(4)]

SENSOR_NODE.models_vendor = MODELS_VENDOR
SENSOR_NODE.dnp_refs = set()
SENSOR_NODE.models_placeholder = MODELS_PLACEHOLDER

# ---------------------------------------------------------------------------
# Variante „Mainboard allein“ (Nutzer 11.12.2026): dieselbe geroutete Platine ohne die Sensorknoten im Panel; die
# Knoten werden dann einzeln bestellt (p300-sensor-node, alle gleich bestückt). Abgeleitet aus p300-mainboard
# (generate.py derive_pcb): Kupfer identisch, nur Knoten, ihre Stege, Netze und Beschriftung entfallen; die
# Kantenschienen enden links an der Erweiterung (y -37,1), rechts an der Mainboard-Oberkante (y 0).
# ---------------------------------------------------------------------------
def _node_part(p):
    if _re.match(r"^[A-Z]+2[1-4]\d$", p.ref):
        return True
    return p.ref.startswith("MB") and p.x > 69.0 and p.y <= 0.01  # Stege der Knoten und rechte Schiene oben


_MOVE = {"TH1": (_rcl, -37.1 + 3.0), "TH3": (_rcr, 3.0), "FID1": (_rcl, -37.1 + 8.0), "FID3": (_rcr, 8.0)}
_only_parts = []
for _p in parts:
    if _node_part(_p):
        continue
    if _p.ref in _MOVE:
        _p = _copy.copy(_p)
        _p.x, _p.y = _MOVE[_p.ref]
    _only_parts.append(_p)
MAINBOARD_ONLY = _copy.copy(MAINBOARD)
MAINBOARD_ONLY.name = "p300-mainboard-only"
MAINBOARD_ONLY.title = "P300 Mainboard (custom controller), without sensor nodes"
MAINBOARD_ONLY.description = MAINBOARD.description + ", without the sensor nodes (ordered separately)"
MAINBOARD_ONLY.parts = _only_parts
MAINBOARD_ONLY.derive_from = "p300-mainboard"
MAINBOARD_ONLY.derive_drop_nets = ("N1_", "N2_", "N3_", "N4_")
MAINBOARD_ONLY.derive_cut = [(69.5, NODE_TOP - 1.0, _RR[1] + 1.0, -0.01), (_RL[0] - 1.0, NODE_TOP - 1.0, 0.0, -37.1)]
MAINBOARD_ONLY.outline_y0 = -37.1
MAINBOARD_ONLY.outline = [(_RL[0], 80.6), (_RL[0], -37.1), (69.5, -37.1), (69.5, 0.0), (_RR[1], 0.0), (_RR[1], 80.6)]
MAINBOARD_ONLY.panel_gaps = [(_RL[1], -37.1, 0.0, 80.6), (128.6, 0.0, _RR[0], 80.6)]
MAINBOARD_ONLY.panel_tabs = [t for t in _rail_tabs if t[0] < 0 or t[1] >= 0]
MAINBOARD_ONLY.slots = [s_ for s_ in MAINBOARD.slots if s_ not in node_slots]
MAINBOARD_ONLY.extra_zones = []
MAINBOARD_ONLY.texts = [t for t in MAINBOARD.texts if not (t[0] > 69.5 and t[1] < 0)]
MAINBOARD_ONLY.groups = [g_ for g_ in MAINBOARD.groups if not g_[0].startswith("Sensor node")]
MAINBOARD_ONLY.dnp_refs = set()
MAINBOARD_ONLY.power_nets = [n_ for n_ in MAINBOARD.power_nets if not n_.startswith(("N1_", "N2_", "N3_", "N4_"))]
MAINBOARD_ONLY.default_class_nets = [n_ for n_ in MAINBOARD.default_class_nets if not n_.startswith(("N1_", "N2_", "N3_", "N4_"))]
