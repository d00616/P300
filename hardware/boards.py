# SPDX-License-Identifier: CERN-OHL-S-2.0 (hardware description, see hardware/NOTICE)
"""Bauteile, Netze und Platzierung der Platinen. Quelle für hw/generate.py.

Koordinaten in mm, Ursprung oben links auf der Platine, Drehung in Grad.
side="B": Bauteil sitzt auf der Unterseite.
"""
from dataclasses import dataclass, field


@dataclass
class Part:
    ref: str
    value: str
    symbol: str  # None = nur Platine (z. B. Befestigungsloch)
    footprint: str
    x: float
    y: float
    rot: float = 0
    nets: dict = field(default_factory=dict)  # Pin (Nummer oder Name) -> Netz
    side: str = "F"
    order: str = ""  # Stücklistenhinweis
    lcsc: str = ""  # LCSC-Teilenummer für die Bestückung (leer = nicht vom Bestücker)


@dataclass
class Board:
    name: str
    title: str
    description: str
    size: tuple
    parts: list
    power_nets: list
    texts: list = field(default_factory=list)  # (x, y, Text, Größe, Seite)


BOARDS = []

# Mainboard V3 with the sensor nodes in its panel (mainboard.py)
from mainboard import MAINBOARD, MAINBOARD_ONLY, SENSOR_NODE  # noqa: E402

BOARDS.append(SENSOR_NODE)  # before the mainboard: its panel takes over the tracks
BOARDS.append(MAINBOARD)
BOARDS.append(MAINBOARD_ONLY)  # derived from the routed mainboard panel, without the sensor nodes

# further boards only if their description is present (taken over separately)
try:
    from sdp810carrier import SDP810_CARRIER  # noqa: E402
    BOARDS.append(SDP810_CARRIER)
except ImportError:
    pass
