# SPDX-License-Identifier: CERN-OHL-S-2.0 (hardware description, see hardware/NOTICE)
"""SDP810-Trägerplatine: Ersatz für die Drucksensorplatine DTH-0004-0738-09, falls deren SDP1000 ausfallen.

Übernommen aus P300-ESP32/hw/sdp810carrier.py (Nutzer 14.11.2026) und an das Mainboard V4 angepasst.
Eigene Platine (2 Lagen). Bestückt werden nur C1/C2 und J70; die beiden SDP810 beschafft und lötet der Nutzer
selbst (Nutzer 14.11.2026: "Die Sensoren wollte ich ja extra holen"), sie stehen deshalb ohne LCSC-Nummer in der
Stückliste.
Maße 80 x 40 mm mit 3 Löchern Ø 4 mm wie das Original (P300-ESP32 docs/neue-steuerung.md, Mechanik): Lochabstand
72,5 mm auf der Seite mit zwei Löchern, Lochmitten 3,7 mm vom Rand (Messschieber am Original, Nutzer 05.12.2026;
Scan 300 dpi: 72,2 mm / 3,4-3,8 mm). Bis 05.12.2026 standen hier 70 mm / 5 mm, die gefertigte Platine passt nicht.
Anschluss über ein 2x5-Flachbandkabel 1:1 an J20 des Mainboards. Seit 14.11.2026 hängen beide SDP810 hinter dem
TCA9548A: Abluft auf Kanal 7 (gemeinsam mit Sensor-Port 1/J30), Zuluft auf Kanal 6 (mit Port 3/J32). Pull-ups und
ESD-Schutz sitzen an J30/J32 auf dem Mainboard (R100/R101, R104/R105, U30/U32).
Pinbelegung SDP810: 1 SCL, 2 VDD, 3 GND, 4 SDA (Datenblatt SDP8xx-Digital V1.1, Tabelle 1 und Abb. 3).
Koordinaten in mm, Ursprung oben links.
"""
from boards import Board, Part

HOLE = "MountingHole:MountingHole_3.7mm"
C_SMD = "p300:C_0805_Disc_P5.08mm_Combo"  # SMD 0805 (bestückt) oder bedrahtet RM 5,08 (Nutzer 15.11.2026)

parts = []
HOLES = ((3.75, 3.7), (76.25, 3.7), (40.0, 36.3))
for i, (x, y) in enumerate(HOLES, 1):
    parts.append(Part("H%d" % i, "Ø4", None, HOLE, x, y, order="mounting hole, NPTH"))
# Wie auf der Originalplatine (Fotos P300-ESP32 docs/images/2026-10-31-drucksensorplatine-*.jpg) stehen die Sensoren
# um 180° gegeneinander gedreht; J70 dazwischen, damit die Schläuche frei bleiben. J70 hieß bis 15.11.2026 J1 (umbenannt, Verwechslung mit dem
# 230-V-Stecker J1 des Mainboards, Nutzer).
for ref, x, rot, scl, sda, label in (("U1", 15.5, 0, "SCL_EXH", "SDA_EXH", "exhaust, TCA9548A ch 7"),
                                     ("U2", 64.5, 180, "SCL_SUP", "SDA_SUP", "supply, TCA9548A ch 6")):
    parts.append(Part(ref, "SDP810-125Pa", "Connector_Generic:Conn_01x04", "p300:Sensirion_SDP8xx_Tube", x, 22.1, rot,
                      {"1": scl, "2": "+3V3", "3": "GND", "4": sda},
                      order="Sensirion SDP810-125Pa (LCSC C153055), THT, differential pressure %s, I2C 0x25 - "
                            "sourced and hand-soldered by the user, not assembled" % label))
parts.append(Part("C1", "100n", "Device:C", C_SMD, 15.5, 33.4, 0, {"1": "+3V3", "2": "GND"},
                  order="MLCC X7R 100 nF 0805 (footprint also takes a THT capacitor, pitch 5.08)", lcsc="C49678"))
parts.append(Part("C2", "100n", "Device:C", C_SMD, 64.5, 10.8, 180, {"1": "+3V3", "2": "GND"},
                  order="MLCC X7R 100 nF 0805 (footprint also takes a THT capacitor, pitch 5.08)", lcsc="C49678"))
parts.append(Part("J70", "SDP810 x2", "Connector_Generic:Conn_02x05_Odd_Even",
                  "Connector_IDC:IDC-Header_2x05_P2.54mm_Vertical", 37.73, 12.1, 0,
                  {"1": "GND", "2": "SDA_EXH", "3": "GND", "4": "SDA_SUP", "5": "+3V3", "6": "+3V3",
                   "7": "SCL_SUP", "8": "GND", "9": "SCL_EXH", "10": "GND"},  # wie J20 des Mainboards
                  order="Amphenol 75869-101LF box header 2x5, 2.54 mm, ribbon cable 1:1 to mainboard J20",
                  lcsc="C598984"))
for p in parts:
    p.group = "SDP810 carrier"

SDP810_CARRIER = Board(
    name="sdp810-carrier",
    title="SDP810 carrier (replacement for pressure board)",
    description="2x SDP810 for P300 mainboard J20, 80 x 40 mm like DTH-0004-0738-09",
    size=(80.0, 40.0),
    power_nets=["GND", "+3V3"],
    parts=parts,
    texts=[(6.0, 11.3, "EXHAUST (ch 7)", 0.8, "F"), (55.0, 32.8, "SUPPLY (ch 6)", 0.8, "F"),
           (30.5, 4.6, "J70 -> mainboard J20 (1:1)", 0.8, "F"), (60.0, 37.6, "P300 SDP810 carrier", 0.8, "F")],
)
SDP810_CARRIER.groups = [("SDP810 carrier", "Replacement for the original pressure board. J70 -> mainboard J20 via 2x5 ribbon 1:1.\n"
                          "U1 exhaust (TCA9548A ch 7), U2 supply (ch 6), both SDP810-125Pa at 3.3 V; pull-ups on the mainboard.", 260)]
# Kupfer frei um die Löcher (ob dort Metallbolzen auf Schutzleiter sitzen, ist unbekannt)
SDP810_CARRIER.route_keepouts = [(x - 4.0, y - 4.0, x + 4.0, y + 4.0) for x, y in HOLES]
SDP810_CARRIER.power_symbols = {"GND": "power:GND", "+3V3": "power:+3V3"}
# Referenzen der oberen Löcher unter das Loch (darüber läge der Text außerhalb der Platine)
SDP810_CARRIER.ref_pos = {"H1": (3.75, 8.3), "H2": (76.25, 8.3),
                          "C1": (15.5, 35.9), "C2": (64.5, 8.3),
                          "U1": (19.5, 11.3), "U2": (68.5, 32.8)}  # C-Beschriftung weg vom Sensorgehäuse (Nutzer 15.11.2026)
# 3D-Ansicht (Doku): eigenes vereinfachtes Modell des SDP81x (Maße Datenblatt Abb. 2, hardware/3dmodels/own)
SDP810_CARRIER.models_vendor = {"Sensirion_SDP8xx_Tube": ("own/Sensirion_SDP81x.wrl",)}
