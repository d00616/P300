#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0 (Werkzeug; die erzeugten Platinendaten stehen unter CERN-OHL-S-2.0)
"""Erzeugt die KiCad-Projekte (Schaltplan, Platine, Fertigungsdaten) aus boards.py.

Aufruf (KiCad 9 mit Python-Modul pcbnew):
    python3 hw/generate.py [--freerouting /pfad/freerouting.jar] [--notiz "was geändert wurde"] [board ...]

Ohne --freerouting entsteht die Platine platziert, aber ungeroutet (Leiterbahnen dann
in KiCad von Hand ziehen oder Freerouting separat laufen lassen).

Ablauf je Platine:
  1. Schaltplan: Symbole aus den KiCad-Bibliotheken, Verbindungen über Netz-Labels
  2. Platine: Footprints platzieren, Netze zuweisen, Freerouting, GND-Flächen
  3. ERC/DRC mit kicad-cli, Gerber/Bohrdaten/Stückliste nach <board>/fabrication/
"""
import argparse
import csv
import math
import os
import re
import shutil
import subprocess
import sys
import uuid

import pcbnew

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import boards  # noqa: E402

SYMBOL_DIR = "/usr/share/kicad/symbols"
FOOTPRINT_DIR = "/usr/share/kicad/footprints"
GRID = 2.54
ORIGIN = (100.0, 70.0)  # Platinenursprung im KiCad-Koordinatensystem; y 70 statt 100 (14.11.2026): auf A4 sonst unten im Schriftfeld
REUSE_SES = False  # --reuse-ses
RERUN = 0  # Nachläufe des Autorouters auf der gerouteten Platine
# Schmalste Leiterbahn (Nutzer 15.11.2026): Freerouting verjüngt Bahnen an kleinen Pads (Sensor-Node: 0,12 mm am C216).
# 0,15 mm (5,9 mil) passt zu JLCPCB (4 Lagen ab 0,09 mm) und zu PCBWay mit 5/5 mil statt 4/4 mil (Aufpreis).
MIN_TRACK = 0.15


def uid():
    return str(uuid.uuid4())


def snap(value):
    return round(value / GRID) * GRID


# ---------------------------------------------------------------------------
# Symbolbibliothek
# ---------------------------------------------------------------------------
def balanced_block(text, start):
    depth = 0
    in_string = False
    i = start
    while i < len(text):
        c = text[i]
        if in_string:
            if c == "\\":
                i += 1
            elif c == '"':
                in_string = False
        elif c == '"':
            in_string = True
        elif c == "(":
            depth += 1
        elif c == ")":
            depth -= 1
            if depth == 0:
                return text[start:i + 1]
        i += 1
    raise ValueError("unbalancierter Block")


class Symbol:
    _cache = {}

    def __init__(self, lib_id):
        self.lib_id = lib_id
        lib, name = lib_id.split(":")
        path = os.path.join(SYMBOL_DIR, lib + ".kicad_sym")
        text = self._cache.setdefault(path, open(path, encoding="utf-8").read())
        match = re.search(r'^\t\(symbol "%s"\s*$' % re.escape(name), text, re.M)
        if not match:
            raise KeyError(lib_id)
        block = balanced_block(text, match.start() + 1)
        parent = re.search(r'\(extends "([^"]+)"\)', block[:500])
        if parent:
            # Abgeleitetes Symbol: Grafik und Pins des Basissymbols übernehmen, umbenannt
            base = parent.group(1)
            base_match = re.search(r'^\t\(symbol "%s"\s*$' % re.escape(base), text, re.M)
            block = balanced_block(text, base_match.start() + 1)
            block = block.replace('(symbol "%s"' % base, '(symbol "%s"' % name, 1)
            block = block.replace('(symbol "%s_' % base, '(symbol "%s_' % name)
        self.definition = block.replace('(symbol "%s"' % name, '(symbol "%s"' % lib_id, 1)
        self.pins = {}  # Nummer -> (x, y, Winkel, Name, Typ)
        for m in re.finditer(r"\(pin (\w+) \w+", block):
            pin = balanced_block(block, m.start())
            at = re.search(r"\(at ([-\d.]+) ([-\d.]+) ([-\d.]+)\)", pin)
            pin_name = re.search(r'\(name "([^"]*)"', pin).group(1)
            number = re.search(r'\(number "([^"]*)"', pin).group(1)
            self.pins[number] = (float(at.group(1)), float(at.group(2)), int(float(at.group(3))), pin_name,
                                 m.group(1))
        self.power = "(power)" in block[:300]

    def number_for(self, pin):
        """Pin per Nummer oder Name finden."""
        if pin in self.pins:
            return pin
        numbers = [number for number, data in self.pins.items() if data[3] == pin]
        if len(numbers) > 1:  # z. B. VDD an mehreren Pins: über den Namen würde nur einer verbunden
            raise KeyError("%s: Pinname %s kommt mehrfach vor (%s), Pinnummern verwenden"
                           % (self.lib_id, pin, ", ".join(numbers)))
        if numbers:
            return numbers[0]
        raise KeyError("%s: Pin %s nicht gefunden" % (self.lib_id, pin))

    def extent(self):
        """Ausdehnung aus Pins und Grafik (Rechtecke, Linien, Kreise)."""
        xs = [p[0] for p in self.pins.values()] or [0]
        ys = [p[1] for p in self.pins.values()] or [0]
        for m in re.finditer(r"\((?:start|end|xy|center|mid) ([-\d.]+) ([-\d.]+)\)", self.definition):
            xs.append(float(m.group(1)))
            ys.append(float(m.group(2)))
        return min(xs), max(xs), min(ys), max(ys)


# ---------------------------------------------------------------------------
# Schaltplan
# ---------------------------------------------------------------------------
def effects(hide=False, justify=None):
    text = "(effects (font (size 1.27 1.27))"
    if justify:
        text += " (justify %s)" % justify
    if hide:
        text += " (hide yes)"
    return text + ")"


def write_schematic(board, path):
    root = uid()
    project = board.name
    symbols = {}
    items = []

    def symbol_instance(lib_id, ref, value, footprint, x, y, in_bom=True, rot=0, fields=None):
        sym = symbols.setdefault(lib_id, Symbol(lib_id))
        minx, maxx, miny, maxy = sym.extent()
        prop_rot = rot
        if fields:  # (Referenz-Position, Wert-Position) vorgegeben, Text immer waagerecht
            ref_at, val_at = fields
            prop_rot = 0 if rot in (0, 180) else 90
        elif rot == 90:
            # waagerechter Zweipol: Referenz oben, Wert unten
            ref_at, val_at = (x, y - 3.81), (x, y + 3.81)
        else:
            ref_at, val_at = (x, y - maxy - 2.54), (x, y - miny + 2.54)
        pins = "".join('\n\t\t(pin "%s" (uuid "%s"))' % (n, uid()) for n in sym.pins)
        items.append(
            '\t(symbol (lib_id "%s") (at %.2f %.2f %d) (unit 1) (exclude_from_sim no) (in_bom %s) (on_board %s)'
            ' (dnp no) (uuid "%s")\n'
            '\t\t(property "Reference" "%s" (at %.2f %.2f %d) %s)\n'
            '\t\t(property "Value" "%s" (at %.2f %.2f %d) %s)\n'
            '\t\t(property "Footprint" "%s" (at %.2f %.2f 0) %s)\n'
            '\t\t(property "Datasheet" "" (at %.2f %.2f 0) %s)%s\n'
            '\t\t(instances (project "%s" (path "/%s" (reference "%s") (unit 1))))\n\t)'
            % (lib_id, x, y, rot, "yes" if in_bom else "no", "yes" if in_bom else "no", uid(),
               ref, ref_at[0], ref_at[1], prop_rot, effects(hide=ref.startswith("#")),
               value, val_at[0], val_at[1], prop_rot, effects(),
               footprint, x, y, effects(hide=True),
               x, y, effects(hide=True), pins,
               project, root, ref))
        return sym

    def label(net, x, y, angle):
        justify = "left bottom" if angle in (0, 90) else "right bottom"
        items.append('\t(label "%s" (at %.2f %.2f %d) (fields_autoplaced yes) %s (uuid "%s"))'
                     % (net, x, y, angle, effects(justify=justify), uid()))

    def pin_point(sym, number, x, y, rot=0):
        px, py, angle = sym.pins[number][:3]
        if rot == 90:
            px, py, angle = -py, px, angle + 90
        return x + px, y - py, (angle + 180) % 360

    two_pole = set(getattr(board, "horizontal_symbols", []))

    power_symbols = getattr(board, "power_symbols", {})
    driven = set()
    pwr_count = [0]

    def power_port(net, px, py, angle):
        """Versorgungssymbol an einen Pin setzen, Grafik zeigt vom Bauteil weg."""
        lib_id = power_symbols[net]
        pwr_count[0] += 1
        sym = symbols.setdefault(lib_id, Symbol(lib_id))
        base = 270 if net == "GND" else 90  # Richtung der Grafik ungedreht
        rot = (angle - base) % 360
        items.append(
            '\t(symbol (lib_id "%s") (at %.2f %.2f %d) (unit 1) (exclude_from_sim no) (in_bom no) (on_board yes)'
            ' (dnp no) (uuid "%s")\n'
            '\t\t(property "Reference" "#PWR%03d" (at %.2f %.2f 0) %s)\n'
            '\t\t(property "Value" "%s" (at %.2f %.2f 0) %s)\n'
            '\t\t(property "Footprint" "" (at %.2f %.2f 0) %s)\n'
            '\t\t(property "Datasheet" "" (at %.2f %.2f 0) %s)\n'
            '\t\t(pin "1" (uuid "%s"))\n'
            '\t\t(instances (project "%s" (path "/%s" (reference "#PWR%03d") (unit 1))))\n\t)'
            % (lib_id, px, py, rot, uid(), pwr_count[0], px, py, effects(hide=True),
               net, px + (2.54 if angle in (0, 180) else 0), py + (-3.81 if angle == 90 else 3.81 if angle == 270 else 0),
               effects(), px, py, effects(hide=True), px, py, effects(hide=True), uid(),
               project, root, pwr_count[0]))

    def connect(net, px, py, angle, dense=False):
        # Bei eng stehenden Pins (Stecker, ICs) Netznamen statt Versorgungssymbol, sonst überlappen sie
        if net in power_symbols and not (dense and angle in (0, 180)):
            power_port(net, px, py, angle)
        else:
            label(net, px, py, angle)

    def place_part(part, x, y):
        sym = symbols.setdefault(part.symbol, Symbol(part.symbol))
        rot = 90 if part.symbol in two_pole else 0
        symbol_instance(part.symbol, part.ref, part.value, part.footprint, x, y, rot=rot)
        used = set()
        for pin, net in part.nets.items():
            number = sym.number_for(pin)
            used.add(number)
            px, py, angle = pin_point(sym, number, x, y, rot)
            connect(net, px, py, angle, dense=len(sym.pins) > 3)
            if sym.pins[number][4] == "power_out":
                driven.add(net)
        for number in sym.pins:
            if number not in used:
                px, py, _ = pin_point(sym, number, x, y, rot)
                items.append('\t(no_connect (at %.2f %.2f) (uuid "%s"))' % (px, py, uid()))

    def footprint_size(part):
        """Platzbedarf eines Symbols inklusive Netznamen an den Pins."""
        sym = symbols.setdefault(part.symbol, Symbol(part.symbol))
        rot = 90 if part.symbol in two_pole else 0
        minx, maxx, miny, maxy = sym.extent()
        if rot == 90:
            minx, maxx, miny, maxy = -maxy, -miny, minx, maxx
            miny, maxy = min(miny, -5.0), max(maxy, 5.0)
        left = right = top = bottom = 0.0
        for pin, net in part.nets.items():
            number = sym.number_for(pin)
            length = 3.0 if (net in power_symbols and len(sym.pins) <= 3) else 1.27 * len(net) * 0.75 + 2.5
            px, py, angle = pin_point(sym, number, 0, 0, rot)
            if angle == 0:
                right = max(right, length)
            elif angle == 180:
                left = max(left, length)
            elif angle == 90:
                top = max(top, length)
            else:
                bottom = max(bottom, length)
        width = max((maxx - minx) + left + right, 1.27 * 0.75 * max(len(part.value), len(part.ref)) + 4) + 8
        height = (maxy - miny) + top + bottom + 12
        return width, height, minx - left, maxy + top

    # ------------------------------------------------------------------------------------------------------------
    # Verdrahtete Darstellung (12.11.2026): Zweipole (R, C, D, LED, Sicherung ...) hängen mit Linien an den Pins ihrer
    # ICs/Stecker. Je Pin eine Kette nach außen: Querglieder gegen eine Versorgung senkrecht an einem Knoten (GND nach
    # unten, sonst nach oben), Längsglieder waagerecht in der Leitung; am Ende der Netzname, wenn das Netz woanders
    # weitergeht. Die Ketten eines Bauteils werden über Zwischenspuren auf eigene Zeilen aufgefächert.
    # ------------------------------------------------------------------------------------------------------------
    net_pins = {}
    for _p in board.parts:
        if _p.symbol:
            for _net in _p.nets.values():
                net_pins[_net] = net_pins.get(_net, 0) + 1

    def rotated(px, py, rot):
        """Pin-Versatz aus Bibliothekskoordinaten (y nach oben) in Blattkoordinaten bei Symboldrehung rot."""
        for _ in range((rot // 90) % 4):
            px, py = -py, px
        return px, -py

    def is_two_pole(part):
        sym = symbols.setdefault(part.symbol, Symbol(part.symbol))
        return len(sym.pins) == 2 and len(part.nets) == 2 and not re.match(r"^(J|TP|PS|BZ)\d", part.ref)

    class Unit:
        def __init__(self):
            self.ops = []
            self.box = [0.0, 0.0, 0.0, 0.0]

        def ext(self, x, y):
            b = self.box
            b[0], b[1], b[2], b[3] = min(b[0], x), min(b[1], y), max(b[2], x), max(b[3], y)

        def add(self, *op):
            self.ops.append(op)

        def merge(self, other, dx, dy):
            for op in other.ops:
                self.ops.append(("shift", dx, dy, op))
            self.ext(other.box[0] + dx, other.box[1] + dy)
            self.ext(other.box[2] + dx, other.box[3] + dy)

        def emit(self, ox, oy):
            for op in self.ops:
                dx, dy = ox, oy
                while op[0] == "shift":
                    dx, dy, op = dx + op[1], dy + op[2], op[3]
                kind = op[0]
                if kind == "wire":
                    items.append('\t(wire (pts (xy %.2f %.2f) (xy %.2f %.2f)) (stroke (width 0) (type default)) (uuid "%s"))'
                                 % (op[1] + dx, op[2] + dy, op[3] + dx, op[4] + dy, uid()))
                elif kind == "junction":
                    items.append('\t(junction (at %.2f %.2f) (diameter 0) (color 0 0 0 0) (uuid "%s"))'
                                 % (op[1] + dx, op[2] + dy, uid()))
                elif kind == "label":
                    label(op[1], op[2] + dx, op[3] + dy, op[4])
                elif kind == "power":
                    power_port(op[1], op[2] + dx, op[3] + dy, op[4])
                elif kind == "connect":
                    connect(op[1], op[2] + dx, op[3] + dy, op[4], dense=op[5])
                elif kind == "nc":
                    items.append('\t(no_connect (at %.2f %.2f) (uuid "%s"))' % (op[1] + dx, op[2] + dy, uid()))
                elif kind == "sym":
                    part, x, y, rot, fields = op[1:]
                    if fields:
                        fields = tuple((fx + dx, fy + dy) for fx, fy in fields)
                    symbol_instance(part.symbol, part.ref, part.value, part.footprint, x + dx, y + dy, rot=rot,
                                    fields=fields)

    def part_text_w(part):
        return 1.0 * max(len(part.ref), len(part.value)) + 1.0

    def place_two_pole(unit, part, net, x, y, direction):
        """Zweipol mit dem Pin an Netz net auf (x, y), der andere Pin in Richtung direction (dx, dy). Liefert den
        Punkt des anderen Pins und dessen Netz."""
        sym = symbols.setdefault(part.symbol, Symbol(part.symbol))
        near = next(sym.number_for(pin) for pin, n in part.nets.items() if n == net)
        far = next(num for num in sym.pins if num != near)
        other = next(n for pin, n in part.nets.items() if sym.number_for(pin) == far)
        for rot in (0, 90, 180, 270):
            nx, ny = rotated(sym.pins[near][0], sym.pins[near][1], rot)
            fx, fy = rotated(sym.pins[far][0], sym.pins[far][1], rot)
            vx, vy = fx - nx, fy - ny
            if abs(vx * direction[1] - vy * direction[0]) < 0.01 and vx * direction[0] + vy * direction[1] > 0:
                break
        cx, cy = x - nx, y - ny
        if direction[1] == 0:  # waagerecht: Referenz über, Wert unter dem Bauteil
            fields = ((cx, cy - 3.3), (cx, cy + 3.3))
        else:  # senkrecht: beide rechts daneben
            off = 2.2 + part_text_w(part) / 2
            fields = ((cx + off, cy - 1.27), (cx + off, cy + 1.27))
        unit.add("sym", part, cx, cy, rot, fields)
        return (x + vx, y + vy), other

    def chain(unit, net, x, y, dx, pool, extra_local=0):
        """Kette für Netz net ab Punkt (x, y) in Richtung dx (+1 rechts, -1 links). pool: noch freie Zweipole."""
        mine = [p for p in pool if net in p.nets.values() and len(set(p.nets.values())) == 2]
        for p in mine:
            pool.remove(p)

        def other_net(p):
            return next(n for n in p.nets.values() if n != net)
        shunts = [p for p in mine if other_net(p) in power_symbols]
        series = [p for p in mine if other_net(p) not in power_symbols]
        named = (net_pins.get(net, 0) > 1 + len(mine) + extra_local  # das Netz geht woanders weiter
                 or net in board.power_nets)  # Versorgungsnetz ohne Symbol: Name für PWR_FLAG nötig
        if not mine:
            if named:
                unit.add("wire", x, y, x + dx * 2.54, y)
                unit.add("label", net, x + dx * 2.54, y, 0 if dx > 0 else 180)
                unit.ext(x + dx * (2.54 + len(net) * 1.0 + 2), y)
            return
        cx = x
        gap = 5.08
        if named:  # Netzname am Anfang der Leitung
            unit.add("label", net, x + dx * 1.27, y, 0 if dx > 0 else 180)
            gap += snap(len(net) * 1.0 + 1.27)
        branches = [(p, True) for p in shunts] + [(p, False) for p in series[1:]]
        for i, (p, is_shunt) in enumerate(branches):
            tw = snap(part_text_w(p) + 2.54)
            nx = cx + dx * (gap + (tw if dx < 0 else 0))
            unit.add("wire", cx, y, nx, y)
            cx = nx
            gap = 5.08 + (tw if dx > 0 else 0)
            up = is_shunt and other_net(p) != "GND"
            (fx, fy), other = place_two_pole(unit, p, net, cx, y, (0, -1 if up else 1))
            if is_shunt:
                unit.add("power", other, fx, fy, 90 if up else 270)
                unit.ext(cx, fy + (-6.5 if up else 6.5))
            else:  # weiteres Längsglied als Abzweig nach unten, Netzname am Ende
                unit.add("label", other, fx, fy, 270)
                unit.ext(cx, fy + len(other) * 1.0 + 3)
            if i < len(branches) - 1 or series:
                unit.add("junction", cx, y)
            unit.ext(cx + (part_text_w(p) + 3 if dx > 0 else -2), y)
        if series:
            p = series[0]
            pad = max(0.0, snap((part_text_w(p) - 7.62) / 2))
            nx = cx + dx * (gap + pad)
            unit.add("wire", cx, y, nx, y)
            (fx, fy), other = place_two_pole(unit, p, net, nx, y, (dx, 0))
            unit.ext(fx, y - 4.5)
            unit.ext(fx, y + 4.5)
            if pad:
                unit.add("wire", fx, fy, fx + dx * pad, fy)
                fx += dx * pad
            chain(unit, other, fx, fy, dx, pool)

    def anchor_unit(part, pool):
        """IC/Stecker mit seinen Ketten. Pins ohne Kette wie bisher (Netzname bzw. Versorgungssymbol)."""
        unit = Unit()
        sym = symbols.setdefault(part.symbol, Symbol(part.symbol))
        unit.add("sym", part, 0.0, 0.0, 0, None)
        minx, maxx, miny, maxy = sym.extent()
        unit.ext(minx - 2, -maxy - 6)
        unit.ext(maxx + 2, -miny + 6)
        dense = True  # seitliche Pins immer mit Netznamen, Versorgungssymbole überlappen sonst am Stecker
        used, sides = set(), {0: [], 180: []}
        for pin, net in part.nets.items():
            number = sym.number_for(pin)
            used.add(number)
            px, py, angle = pin_point(sym, number, 0, 0, 0)
            if sym.pins[number][4] == "power_out":
                driven.add(net)
            if angle in sides and net not in power_symbols and any(net in q.nets.values() for q in pool):
                sides[angle].append((py, px, net))
                continue
            unit.add("connect", net, px, py, angle, dense)
            length = 4.0 if net in power_symbols and not (dense and angle in (0, 180)) else len(net) * 1.0 + 2.5
            unit.ext(px + (length if angle == 0 else -length if angle == 180 else 0),
                     py + (-length if angle == 90 else length if angle == 270 else 0))
        for number in sym.pins:
            if number not in used:
                px, py, _ = pin_point(sym, number, 0, 0, 0)
                unit.add("nc", px, py)
        for angle, pins in sides.items():
            if not pins:
                continue
            dx = 1 if angle == 0 else -1
            pins.sort()
            subs = []
            for py, px, net in pins:
                sub = Unit()
                chain(sub, net, 0.0, 0.0, dx, pool)
                subs.append(sub)
            # Zeilen stapeln (Abstand nach Höhe der Ketten), Stapel um die Pins zentrieren
            rows = [0.0]
            for a, b in zip(subs, subs[1:]):
                rows.append(rows[-1] + max(2.54, snap(a.box[3] - b.box[1] + 2.54)))
            shift = snap((sum(p[0] for p in pins) / len(pins) - sum(rows) / len(rows)) / 2) * 2
            rows = [r + shift for r in rows]
            base = max(abs(b) for b in ((unit.box[2],) if dx > 0 else (unit.box[0],))) + 2.54
            base = snap(base / 2) * 2
            ups = [i for i, (py, _, _) in enumerate(pins) if rows[i] <= py]
            n = len(pins)
            lanes = max(len(ups), n - len(ups))
            start = dx * (base + 2.54 * (lanes + 1))
            for i, ((py, px, net), sub) in enumerate(zip(pins, subs)):
                lane = dx * (base + 2.54 * ((i + 1) if i in ups else (n - i)))
                if abs(rows[i] - py) < 0.01:
                    unit.add("wire", px, py, start, py)
                else:
                    unit.add("wire", px, py, lane, py)
                    unit.add("wire", lane, py, lane, rows[i])
                    unit.add("wire", lane, rows[i], start, rows[i])
                unit.merge(sub, start, rows[i])
        return unit

    def free_unit(part, pool):
        """Kette ohne IC/Stecker in der Gruppe (z. B. Vorwiderstand + LED): beginnt mit dem Netznamen links."""
        unit = Unit()
        nets = [n for n in part.nets.values() if n not in power_symbols]
        # Anfang: das Netz, das nach außen führt (an dem kein weiterer freier Zweipol hängt), sonst das erste
        start = next((n for n in nets if not any(n in q.nets.values() for q in pool if q is not part)), nets[0])
        unit.add("label", start, 0.0, 0.0, 180)
        unit.ext(-(len(start) * 1.0 + 3), -4.5)
        unit.ext(0, 4.5)
        chain(unit, start, 0.0, 0.0, 1, pool, extra_local=-1)
        return unit

    def single_unit(part):
        unit = Unit()
        w, h, ox, oy = footprint_size(part)
        sym = symbols.setdefault(part.symbol, Symbol(part.symbol))
        rot = 90 if part.symbol in two_pole else 0
        unit.add("sym", part, 0.0, 0.0, rot, None)
        used = set()
        for pin, net in part.nets.items():
            number = sym.number_for(pin)
            used.add(number)
            px, py, angle = pin_point(sym, number, 0, 0, rot)
            unit.add("connect", net, px, py, angle, len(sym.pins) > 3)
            if sym.pins[number][4] == "power_out":
                driven.add(net)
        for number in sym.pins:
            if number not in used:
                px, py, _ = pin_point(sym, number, 0, 0, rot)
                unit.add("nc", px, py)
        unit.box = [ox, -oy, ox + w - 10, -oy + h - 10]
        return unit

    def group_units(members):
        pool = [p for p in members if is_two_pole(p)
                and any(n not in power_symbols for n in p.nets.values())]
        units = []
        # Stecker zuerst: ihre Beschaltung (Pull-ups, Teiler, Schutz) gehört an den Stecker, nicht an das IC dahinter
        for part in sorted(members, key=lambda q: not q.ref.startswith("J")):
            if part in pool or is_two_pole(part):
                continue
            sym = symbols.setdefault(part.symbol, Symbol(part.symbol))
            units.append(anchor_unit(part, pool) if len(sym.pins) > 1 else single_unit(part))
        while pool:
            units.append(free_unit(pool[0], pool))
        for part in members:  # Zweipole nur an Versorgungen (Abblockkondensatoren)
            if is_two_pole(part) and all(n in power_symbols for n in part.nets.values()):
                unit = Unit()  # senkrecht zwischen den Versorgungssymbolen, GND unten
                top = next((n for n in part.nets.values() if n != "GND"), "GND")
                (fx, fy), other = place_two_pole(unit, part, top, 0.0, 0.0, (0, 1))
                unit.add("power", top, 0.0, 0.0, 90)
                unit.add("power", other, fx, fy, 270 if other == "GND" else 90)
                unit.ext(-2, -6.5)
                unit.ext(part_text_w(part) + 4, fy + 6.5)
                units.append(unit)
        return units

    def text(content, x, y, size=1.27, bold=False):
        items.append('\t(text "%s" (exclude_from_sim no) (at %.2f %.2f 0) (effects (font (size %.2f %.2f)%s)'
                     ' (justify left top)) (uuid "%s"))'
                     % (content.replace('"', "'"), x, y, size, size, " (bold yes)" if bold else "", uid()))

    groups = getattr(board, "groups", None)
    if groups:
        # Funktionsblöcke mit Rahmen, Überschrift und Erklärung
        page_w = {"A3": 420, "A2": 594, "A1": 841, "A0": 1189}[getattr(board, "paper", "A1")]
        block_x, block_y, shelf_h = 15.0, 15.0, 0.0
        for title, description, max_w in groups:
            members = [p for p in board.parts if p.symbol and getattr(p, "group", None) == title]
            # Zeilen innerhalb des Blocks: verdrahtete Einheiten (IC/Stecker mit Ketten, freie Ketten, Einzelteile)
            rows, row, row_w = [], [], 0.0
            for unit in group_units(members):
                w = snap(unit.box[2] - unit.box[0] + 10)
                h = snap(unit.box[3] - unit.box[1] + 10)
                if row and row_w + w > max(max_w, 330):
                    rows.append(row)
                    row, row_w = [], 0.0
                row.append((unit, w, h, unit.box[0], -unit.box[1]))
                row_w += w
            if row:
                rows.append(row)
            desc_lines = description.split("\n")
            head = 8 + 3.2 * len(desc_lines)
            content_w = max([sum(e[1] for e in r) for r in rows] + [60.0])
            content_h = sum(max(e[2] for e in r) for r in rows)
            text_w = max([len(title) * 2.6] + [len(line) * 1.35 for line in desc_lines])
            bw, bh = max(content_w, text_w) + 10, content_h + head + 8
            if block_x + bw > page_w - 15:
                block_x, block_y = 15.0, block_y + shelf_h + 8
                shelf_h = 0.0
            items.append('\t(rectangle (start %.2f %.2f) (end %.2f %.2f) (stroke (width 0.3) (type dash))'
                         ' (fill (type none)) (uuid "%s"))' % (block_x, block_y, block_x + bw, block_y + bh, uid()))
            text(title, block_x + 3, block_y + 3, 2.5, True)
            for i, line in enumerate(desc_lines):
                text(line, block_x + 3, block_y + 8 + 3.2 * i, 1.5)
            cy = block_y + head + 4
            for r in rows:
                cx = block_x + 5
                rh = max(e[2] for e in r)
                for unit, w, h, ox, oy in r:
                    unit.emit(snap((cx - ox) / 2) * 2, snap((cy + oy + 2) / 2) * 2)
                    cx += w
                cy += rh
            block_x += bw + 8
            shelf_h = max(shelf_h, bh)
        flag_y = block_y + shelf_h + 15
    else:
        # Symbole in Spalten anordnen
        x_cursor, y_cursor, row_height = 30.0, 40.0, 0.0
        max_x = {"A3": 390.0, "A2": 560.0, "A1": 800.0}[getattr(board, "paper", "A3")]
        for part in board.parts:
            if part.symbol is None:
                continue
            sym = Symbol(part.symbol)
            symbols.setdefault(part.symbol, sym)
            minx, maxx, miny, maxy = sym.extent()
            width = (maxx - minx) + 45
            height = (maxy - miny) + 20
            if x_cursor + width > max_x:
                x_cursor = 30.0
                y_cursor += row_height
                row_height = 0.0
            place_part(part, snap(x_cursor - minx + 20), snap(y_cursor + maxy + 8))
            x_cursor += width
            row_height = max(row_height, height)
        flag_y = y_cursor + row_height + 20

    # PWR_FLAG für Versorgungsnetze ohne treibenden Ausgang
    for i, net in enumerate(n for n in board.power_nets if n not in driven):
        x, y = snap(30 + i * 20), snap(flag_y)
        sym = symbol_instance("power:PWR_FLAG", "#FLG%02d" % (i + 1), "PWR_FLAG", "", x, y, in_bom=False)
        px, py, angle = pin_point(sym, "1", x, y)
        connect(net, px, py, 270 if net in power_symbols and net != "GND" else angle)

    lib_symbols = "\n".join("\t\t" + s.definition.replace("\n", "\n\t") for s in symbols.values())
    text = (
        '(kicad_sch (version 20250114) (generator "p300-generate") (generator_version "9.0")\n'
        '\t(uuid "%s")\n\t(paper "%s")\n'
        '\t(title_block (title "%s") (company "P300-ESP32") (comment 1 "%s")'
        ' (comment 2 "Generated by hw/generate.py - edit hw/mainboard.py or hw/boards.py"))\n'
        '\t(lib_symbols\n%s\n\t)\n%s\n'
        '\t(sheet_instances (path "/" (page "1")))\n\t(embedded_fonts no)\n)\n'
        % (root, getattr(board, "paper", "A3"), board.title, board.description, lib_symbols, "\n".join(items)))
    with open(path, "w", encoding="utf-8") as f:
        f.write(text)


# ---------------------------------------------------------------------------
# Platine
# ---------------------------------------------------------------------------
def mm(x, y):
    return pcbnew.VECTOR2I_MM(ORIGIN[0] + x, ORIGIN[1] + y)


def add_line(board, layer, x1, y1, x2, y2, width=0.1):
    shape = pcbnew.PCB_SHAPE(board)
    shape.SetShape(pcbnew.SHAPE_T_SEGMENT)
    shape.SetStart(mm(x1, y1))
    shape.SetEnd(mm(x2, y2))
    shape.SetLayer(layer)
    shape.SetWidth(pcbnew.FromMM(width))
    board.Add(shape)


def place_labels(pcb, board, size=1.0, gap=0.4):
    """Lesbare Beschriftung für Stecker: „Referenz Funktion“ waagerecht, 1 mm, an der ersten freien Stelle rund um
    den Footprint (oben, unten, links, rechts, entlang verschoben, dann um 90° gedreht). Frei heißt: keine Pads (mit
    0,25 mm Abstand), kein anderer Bestückungsdruck, innerhalb der Platine und >= 0,5 mm vom Rand. Die kleine
    Referenz am Footprint wandert in den Bestückungsplan."""
    pat = re.compile(board.label_pattern)
    targets = [fp for fp in pcb.GetFootprints() if pat.match(fp.GetReference())]
    target_ids = {id(fp) for fp in targets}
    for fp in targets:
        fp.Reference().SetLayer(pcbnew.F_Fab)

    def rect(bb, m=0.0):
        return (pcbnew.ToMM(bb.GetLeft()) - m, pcbnew.ToMM(bb.GetTop()) - m,
                pcbnew.ToMM(bb.GetRight()) + m, pcbnew.ToMM(bb.GetBottom()) + m)
    obstacles = []
    for fp in pcb.GetFootprints():
        for pad in fp.Pads():
            obstacles.append(rect(pad.GetBoundingBox(), 0.25))
        for g in fp.GraphicalItems():
            if g.GetLayer() == pcbnew.F_SilkS:
                obstacles.append(rect(g.GetBoundingBox(), 0.15))
        for t in (fp.Reference(), fp.Value()):
            if t.GetLayer() == pcbnew.F_SilkS and t.IsVisible():
                obstacles.append(rect(t.GetBoundingBox(), 0.15))
    for d in pcb.GetDrawings():
        if d.GetLayer() == pcbnew.F_SilkS:
            obstacles.append(rect(d.GetBoundingBox(), 0.15))
    edges = [d for d in pcb.GetDrawings() if d.GetLayer() == pcbnew.Edge_Cuts]
    outline = pcbnew.SHAPE_POLY_SET()
    pcb.GetBoardPolygonOutlines(outline)

    def free(r):
        if any(not (r[2] <= o[0] or r[0] >= o[2] or r[3] <= o[1] or r[1] >= o[3]) for o in obstacles):
            return False
        for x, y in ((r[0], r[1]), (r[2], r[1]), (r[0], r[3]), (r[2], r[3]), ((r[0] + r[2]) / 2, (r[1] + r[3]) / 2)):
            if not outline.Contains(pcbnew.VECTOR2I(pcbnew.FromMM(x), pcbnew.FromMM(y))):
                return False
        e = (r[0] - 0.5, r[1] - 0.5, r[2] + 0.5, r[3] + 0.5)
        return not any(not (e[2] <= q[0] or e[0] >= q[2] or e[3] <= q[1] or e[1] >= q[3])
                       for q in (rect(d.GetBoundingBox()) for d in edges))

    placed, missing = 0, []

    # Stiftleisten mit ausgerichteter Beschriftung (board.label_aligned, z. B. {"J15": "left"}): der Wert enthält je
    # Pin einen Namen (durch Leerzeichen getrennt, in Pin-Reihenfolge); jeder Name steht genau neben seinem Pin,
    # die Referenz vor Pin 1. Seite left/right -> Text senkrecht, above/below -> waagerecht.
    aligned = getattr(board, "label_aligned", {})
    for fp in sorted(targets, key=lambda f: f.GetReference()):
        spec = aligned.get(fp.GetReference())
        if not spec:
            continue
        side, names, perp = (spec, None, False) if isinstance(spec, str) else (tuple(spec) + (None, False))[:3]
        part = next((p for p in board.parts if p.ref == fp.GetReference()), None)
        names = (names or (part.value if part else fp.GetValue())).split()
        pads = sorted(fp.Pads(), key=lambda q: int(q.GetNumber()) if q.GetNumber().isdigit() else 999)
        pads = [q for q in pads if q.GetNumber().isdigit()]
        pos = [(pcbnew.ToMM(q.GetPosition().x), pcbnew.ToMM(q.GetPosition().y)) for q in pads]
        if len(names) != len(pads) or len(pads) < 2:
            raise ValueError("label_aligned %s: %d Namen für %d Pins" % (fp.GetReference(), len(names), len(pads)))
        vertical = side in ("left", "right")
        pitch = (pos[1][1] - pos[0][1]) if vertical else (pos[1][0] - pos[0][0])
        asize = 0.75  # drei Zeichen (GND, D10) passen bei 0,75 mm mit Lücke in ein Raster von 2,54 mm
        off = 2.3    # Bestückungsdruck der Leiste (1,33 mm) + Abstand + halbe Schrifthöhe
        sgn = -1 if side in ("left", "above") else 1
        k = 1.25  # Referenz etwas weiter vor Pin 1 als ein Raster, damit sie nicht am ersten Namen klebt
        texts = [(fp.GetReference(), pos[0][0] - (0 if vertical else k * pitch), pos[0][1] - (k * pitch if vertical else 0))]
        texts += [(n, x, y) for n, (x, y) in zip(names, pos)]
        for txt, x, y in texts:
            item = pcbnew.PCB_TEXT(pcb)
            item.SetText(txt)
            item.SetLayer(pcbnew.F_SilkS)
            item.SetTextSize(pcbnew.VECTOR2I_MM(asize, asize))
            item.SetTextThickness(pcbnew.FromMM(asize * 0.15))
            item.SetHorizJustify(pcbnew.GR_TEXT_H_ALIGN_CENTER)
            item.SetVertJustify(pcbnew.GR_TEXT_V_ALIGN_CENTER)
            item.SetTextAngleDegrees((0 if vertical else 90) if perp else (90 if vertical else 0))
            o = off
            if perp:  # Text quer zur Leiste: Anfang 1,6 mm vom Pad, Mitte um die halbe Textlänge weiter
                item.SetPosition(pcbnew.VECTOR2I(0, 0))
                bb = rect(item.GetBoundingBox())
                o = 1.6 + ((bb[2] - bb[0]) if vertical else (bb[3] - bb[1])) / 2
            px, py = (x + sgn * o, y) if vertical else (x, y + sgn * o)
            item.SetPosition(pcbnew.VECTOR2I(pcbnew.FromMM(px), pcbnew.FromMM(py)))
            r = rect(item.GetBoundingBox())
            if not free(r):
                hit = [o for o in obstacles if not (r[2] <= o[0] or r[0] >= o[2] or r[3] <= o[1] or r[1] >= o[3])]
                print("Beschriftung %s: '%s' überdeckt %s" % (fp.GetReference(), txt,
                                                               ", ".join("(%.1f %.1f %.1f %.1f)" % o for o in hit[:3])))
            pcb.Add(item)
            obstacles.append(r)
        placed += 1

    _fixed = {r for r, w in getattr(board, "label_side", {}).items() if len(w) > 2}
    for fp in sorted(targets, key=lambda f: (f.GetReference() not in _fixed, f.GetReference())):
        if fp.GetReference() in aligned:
            continue
        part = next((p for p in board.parts if p.ref == fp.GetReference()), None)
        text = "%s %s" % (fp.GetReference(), part.value if part else fp.GetValue())
        text = getattr(board, "label_text", {}).get(fp.GetReference(), text)  # eigener Text, auch mehrzeilig
        item = pcbnew.PCB_TEXT(pcb)
        item.SetText(text)
        item.SetLayer(pcbnew.F_SilkS)
        item.SetTextSize(pcbnew.VECTOR2I_MM(size, size))
        item.SetTextThickness(pcbnew.FromMM(size * 0.15))
        item.SetHorizJustify(pcbnew.GR_TEXT_H_ALIGN_CENTER)
        item.SetVertJustify(pcbnew.GR_TEXT_V_ALIGN_CENTER)
        bb = fp.GetCourtyard(pcbnew.F_CrtYd).BBox()
        if bb.GetWidth() == 0:
            bb = fp.GetBoundingBox(False)
        x0, y0, x1, y1 = rect(bb)
        cx, cy = (x0 + x1) / 2, (y0 + y1) / 2
        found = None  # (Kosten, x, y, Rechteck, Größe, Winkel): die nächste freie Stelle, waagerecht/1 mm bevorzugt
        # Vorgabe je Stecker (board.label_side, z. B. {"J15": ("left", 90)}): nur diese Seite und dieser Winkel
        want = getattr(board, "label_side", {}).get(fp.GetReference())
        if want and len(want) > 2:  # feste Position (Mitte des Textes), ohne Suche; optional Schriftgröße
            if len(want) > 3:
                item.SetTextSize(pcbnew.VECTOR2I_MM(want[3], want[3]))
                item.SetTextThickness(pcbnew.FromMM(want[3] * 0.15))
            item.SetTextAngleDegrees(want[1])
            item.SetPosition(mm(*want[2]))
            pcb.Add(item)
            obstacles.append(rect(item.GetBoundingBox()))
            placed += 1
            continue
        variants = ((size, 0, 0.0), (size, 90, 4.0), (0.8, 0, 6.0), (0.8, 90, 10.0))
        if want:
            variants = [v for v in variants if v[1] == want[1]]
        for size_try, angle, penalty in variants:
            item.SetTextSize(pcbnew.VECTOR2I_MM(size_try, size_try))
            item.SetTextThickness(pcbnew.FromMM(size_try * 0.15))
            item.SetTextAngleDegrees(angle)
            item.SetPosition(mm(0, 0))
            tr = rect(item.GetBoundingBox())
            tw, th = tr[2] - tr[0], tr[3] - tr[1]
            for k in (0, 1, -1, 2, -2, 3, -3, 4, -4, 5, -5, 6, -6, 7, -7, 8, -8, 10, -10):
                for side, (px, py) in (("above", (cx + k, y0 - gap - th / 2)), ("below", (cx + k, y1 + gap + th / 2)),
                                       ("left", (x0 - gap - tw / 2, cy + k)), ("right", (x1 + gap + tw / 2, cy + k))):
                    if want and side != want[0]:
                        continue
                    r = (px - tw / 2, py - th / 2, px + tw / 2, py + th / 2)
                    cost = abs(k) + penalty
                    if (found is None or cost < found[0]) and free(r):
                        found = (cost, px, py, r, size_try, angle)
        if not found:
            missing.append(fp.GetReference())
            fp.Reference().SetLayer(pcbnew.F_SilkS)  # dann wenigstens die kleine Referenz behalten
            continue
        _, px, py, r, size_try, angle = found
        item.SetTextSize(pcbnew.VECTOR2I_MM(size_try, size_try))
        item.SetTextThickness(pcbnew.FromMM(size_try * 0.15))
        item.SetTextAngleDegrees(angle)
        item.SetPosition(pcbnew.VECTOR2I(pcbnew.FromMM(px), pcbnew.FromMM(py)))  # schon absolut
        pcb.Add(item)
        obstacles.append(r)
        placed += 1
    print("Beschriftung %s: %d Stecker%s" % (board.name, placed,
                                             ", ohne Platz: " + " ".join(missing) if missing else ""))


def dashed(pcb, pts, layer=pcbnew.F_SilkS, width=0.15, pattern=(1.0, 0.6), closed=True):
    """geschlossenen Linienzug pts (mm) mit Linienmuster zeichnen. pattern: abwechselnd Strich- und Lückenlängen
    in mm, z. B. (1,0, 0,6) gestrichelt, (0,2, 0,5) gepunktet, (2,0, 0,5, 0,2, 0,5) Strich-Punkt. Das Muster läuft
    über die Ecken weiter."""
    k, left = 0, pattern[0]  # k: Index im Muster, left: Rest des laufenden Elements
    for (xa, ya), (xb, yb) in zip(pts, pts[1:] + (pts[:1] if closed else [])):
        length = math.hypot(xb - xa, yb - ya)
        t = 0.0
        while t < length - 1e-6:
            step = min(left, length - t)
            if k % 2 == 0 and step > 0.05:
                f0, f1 = t / length, (t + step) / length
                add_line(pcb, layer, xa + (xb - xa) * f0, ya + (yb - ya) * f0,
                         xa + (xb - xa) * f1, ya + (yb - ya) * f1, width)
            t += step
            left -= step
            if left <= 1e-6:
                k = (k + 1) % len(pattern)
                left = pattern[k]


def add_option_frame(pcb, label, refs, margin, pattern=(1.0, 0.6), rect=False):
    """Rahmen um eine optionale Baugruppe (Nutzer 11.12.2026): ein geschlossener Umriss um die Bauteilflächen
    (Courtyard, sonst Umriss) der Referenzen refs, um margin mm vergrößert, im Bestückungsdruck mit Linienmuster
    pattern. Getrennt liegende Teile verbindet ein morphologisches Schließen (aufweiten, dann um dasselbe Maß
    schrumpfen), das Maß wächst, bis ein einziger Umriss übrig ist. label (oder None) oben links an den Umriss."""
    union = pcbnew.SHAPE_POLY_SET()
    # Einträge: Referenz, (Referenz, eigener Rand) oder eine Liste davon: deren Ecken als konvexe Hülle (gerade Kante
    # über mehrere Teile, z. B. C60 - F3 - C62 am J7-Rahmen, Nutzer 13.12.2026)
    hulls = [list(r) for r in refs if isinstance(r, list)]
    flat = [r for r in refs if not isinstance(r, list)] + [x for h in hulls for x in h]
    own = {r[0]: r[1] for r in flat if isinstance(r, tuple)}  # (Referenz, eigener Rand)
    corners = {}
    for fp in pcb.GetFootprints():
        ref = fp.GetReference()
        if ref not in {r[0] if isinstance(r, tuple) else r for r in flat}:
            continue
        m = pcbnew.FromMM(own.get(ref, margin))
        cy = fp.GetCourtyard(pcbnew.F_CrtYd)
        b = cy.BBox() if cy.OutlineCount() else fp.GetBoundingBox(False)
        corners[ref] = [(b.GetX() - m, b.GetY() - m), (b.GetRight() + m, b.GetY() - m),
                        (b.GetRight() + m, b.GetBottom() + m), (b.GetX() - m, b.GetBottom() + m)]
        r = pcbnew.SHAPE_POLY_SET()
        r.NewOutline()
        for x, y in corners[ref]:
            r.Append(int(x), int(y))
        union.BooleanAdd(r)
    for h in hulls:
        pts = sorted({p for x in h for p in corners.get(x[0] if isinstance(x, tuple) else x, [])})
        if len(pts) < 3:
            continue
        def half(seq):  # Andrew's monotone chain
            out = []
            for p in seq:
                while len(out) >= 2 and ((out[-1][0] - out[-2][0]) * (p[1] - out[-2][1]) -
                                         (out[-1][1] - out[-2][1]) * (p[0] - out[-2][0])) <= 0:
                    out.pop()
                out.append(p)
            return out[:-1]
        hull = half(pts) + half(pts[::-1])
        r = pcbnew.SHAPE_POLY_SET()
        r.NewOutline()
        for x, y in hull:
            r.Append(int(x), int(y))
        union.BooleanAdd(r)
    union.Simplify()
    if rect:  # ein achsparalleles Rechteck um alle Teile (I2C-Rahmen, Nutzer 13.12.2026)
        xs = [p[0] for c in corners.values() for p in c]
        ys = [p[1] for c in corners.values() for p in c]
        x0, y0 = pcbnew.ToMM(min(xs)) - ORIGIN[0], pcbnew.ToMM(min(ys)) - ORIGIN[1]
        x1, y1 = pcbnew.ToMM(max(xs)) - ORIGIN[0], pcbnew.ToMM(max(ys)) - ORIGIN[1]
        dashed(pcb, [(x0, y0), (x1, y0), (x1, y1), (x0, y1)], pattern=pattern, closed=True)
        return
    close = 0.0
    shape = union
    while shape.OutlineCount() > 1 and close < 20:
        close += 0.5
        shape = union.CloneDropTriangulation()
        shape.Inflate(pcbnew.FromMM(close), pcbnew.CORNER_STRATEGY_ALLOW_ACUTE_CORNERS, pcbnew.FromMM(0.01))
        shape.Deflate(pcbnew.FromMM(close), pcbnew.CORNER_STRATEGY_ALLOW_ACUTE_CORNERS, pcbnew.FromMM(0.01))
        shape.Simplify()
    o = shape.Outline(0)
    pts = [(pcbnew.ToMM(o.CPoint(k).x) - ORIGIN[0], pcbnew.ToMM(o.CPoint(k).y) - ORIGIN[1])
           for k in range(o.PointCount())]
    dashed(pcb, pts, pattern=pattern)
    if label:
        x, y = min(pts, key=lambda p: (p[1], p[0]))
        add_text(pcb, label, x + 0.3, y - 0.7, 0.8)


def add_text(board, text, x, y, size=1.0, layer=pcbnew.F_SilkS, angle=0):
    item = pcbnew.PCB_TEXT(board)
    item.SetText(text)
    item.SetPosition(mm(x, y))
    item.SetLayer(layer)
    item.SetTextSize(pcbnew.VECTOR2I_MM(size, size))
    item.SetTextThickness(pcbnew.FromMM(size * 0.15))
    item.SetHorizJustify(pcbnew.GR_TEXT_H_ALIGN_LEFT)
    item.SetTextAngleDegrees(angle)  # 90: Text läuft ab (x, y) nach oben
    if layer == pcbnew.B_SilkS:
        item.SetMirrored(True)
    board.Add(item)


def setup_rules(pcb):
    settings = pcb.GetDesignSettings()
    settings.m_CopperEdgeClearance = pcbnew.FromMM(0.3)  # Kupfer zur Platinenkante/Schlitz (JLCPCB: >= 0,3 mm)
    netsettings = settings.m_NetSettings
    default = netsettings.GetDefaultNetclass()
    default.SetTrackWidth(pcbnew.FromMM(0.3))
    default.SetClearance(pcbnew.FromMM(0.2))  # TQFP-48 (0,5 mm Raster)
    default.SetViaDiameter(pcbnew.FromMM(0.8))
    default.SetViaDrill(pcbnew.FromMM(0.4))
    power = pcbnew.NETCLASS("Power")
    power.SetTrackWidth(pcbnew.FromMM(0.8))
    power.SetClearance(pcbnew.FromMM(0.2))
    power.SetViaDiameter(pcbnew.FromMM(1.0))
    power.SetViaDrill(pcbnew.FromMM(0.5))
    netsettings.SetNetclass("Power", power)
    # schmale Versorgung (z. B. 3,3 V, wenige 100 mA): muss zwischen den Pins im 0,5-mm-Raster hindurch
    thin = pcbnew.NETCLASS("PowerThin")
    thin.SetTrackWidth(pcbnew.FromMM(0.5))  # bis ~1 A auf der Außenlage
    thin.SetClearance(pcbnew.FromMM(0.2))
    thin.SetViaDiameter(pcbnew.FromMM(0.8))
    thin.SetViaDrill(pcbnew.FromMM(0.4))
    netsettings.SetNetclass("PowerThin", thin)
    # 230-V-Netze: breite Leiterbahnen, großer Abstand (Richtwert, vor der Fertigung gegen die Norm prüfen)
    mains = pcbnew.NETCLASS("Netz")
    mains.SetTrackWidth(pcbnew.FromMM(1.5))
    mains.SetClearance(pcbnew.FromMM(1.4))  # Raster der Mini-Fit-Stecker; Kriechstrecken Netz->NV (>= 6 mm) per Layout/Schlitz
    mains.SetViaDiameter(pcbnew.FromMM(1.6))
    mains.SetViaDrill(pcbnew.FromMM(0.8))
    netsettings.SetNetclass("Netz", mains)
    return netsettings


MODEL_DIR = os.path.join(os.path.dirname(os.path.abspath(__file__)), "3dmodels")


def _step_bbox(path, rot=(0, 0, 0)):
    """Grobe Hüllbox eines STEP-Modells aus allen CARTESIAN_POINTs (mm), nach Drehung um X, dann Y, dann Z (Grad)."""
    pts = re.findall(r"CARTESIAN_POINT\s*\(\s*'[^']*'\s*,\s*\(\s*([-\d.Ee+]+)\s*,\s*([-\d.Ee+]+)\s*,\s*([-\d.Ee+]+)",
                     open(path, errors="ignore").read())
    out = []
    ax, ay, az = (math.radians(a) for a in rot)
    for a, b, c in pts:
        x, y, z = float(a), float(b), float(c)
        y, z = y * math.cos(ax) - z * math.sin(ax), y * math.sin(ax) + z * math.cos(ax)
        x, z = x * math.cos(ay) + z * math.sin(ay), -x * math.sin(ay) + z * math.cos(ay)
        x, y = x * math.cos(az) - y * math.sin(az), x * math.sin(az) + y * math.cos(az)
        out.append((x, y, z))
    xs, ys, zs = zip(*out)
    return min(xs), max(xs), min(ys), max(ys), min(zs), max(zs)


def _courtyard_local(fp):
    """Mitte und Größe des Courtyards im Footprint-Koordinatensystem (vor dem Platzieren), mm."""
    items = [g for g in fp.GraphicalItems() if g.GetLayer() == pcbnew.F_CrtYd]
    if not items:
        box = fp.GetBoundingBox(False)
    else:
        box = items[0].GetBoundingBox()
        for g in items[1:]:
            box.Merge(g.GetBoundingBox())
    x0, y0, x1, y1 = (pcbnew.ToMM(v) for v in (box.GetLeft(), box.GetTop(), box.GetRight(), box.GetBottom()))
    return (x0 + x1) / 2, (y0 + y1) / 2, x1 - x0, y1 - y0


def _write_box_wrl(path, w, l, h, color):
    """VRML-Quader (KiCad: 1 VRML-Einheit = 0,1 Zoll), Unterseite auf z = 0, Mitte im Ursprung."""
    s = 1 / 2.54
    hx, hy, hz = w / 2 * s, l / 2 * s, h * s
    p = [(-hx, -hy, 0), (hx, -hy, 0), (hx, hy, 0), (-hx, hy, 0), (-hx, -hy, hz), (hx, -hy, hz), (hx, hy, hz), (-hx, hy, hz)]
    faces = "0,3,2,1,-1,4,5,6,7,-1,0,1,5,4,-1,1,2,6,5,-1,2,3,7,6,-1,3,0,4,7,-1"
    with open(path, "w") as f:
        f.write("#VRML V2.0 utf8\n# Platzhalter (Hüllkörper), erzeugt von hw/generate.py\n"
                "Shape { appearance Appearance { material Material { diffuseColor %.2f %.2f %.2f } }\n"
                "geometry IndexedFaceSet { coord Coordinate { point [ %s ] } coordIndex [ %s ] } }\n"
                % (color + (", ".join("%.4f %.4f %.4f" % q for q in p), faces)))


# Herstellermodelle liegen nicht im Repository, sondern beim Nutzer: KiCad-Pfadvariable P300_3DMODELS (Einstellungen
# -> Pfade konfigurieren), Vorgabe ~/.local/share/kicad/p300-3dmodels. Ohne die Dateien bleibt das Bauteil in der
# 3D-Ansicht leer. Einträge mit "kicad/" (freie Modelle) und "own/" (eigene Nachbauten) liegen im Repository.
VENDOR_DIR = os.environ.get("P300_3DMODELS", os.path.expanduser("~/.local/share/kicad/p300-3dmodels"))


CATHODE_BAR_FPS = ("D_SOD-123", "LED_0805_2012Metric")


def mark_cathode(fp, name, width=0.3):
    """Dioden/LEDs: die dünne Klammer der Bibliothek an der Kathode (Pad 1) zusätzlich als gefüllten Balken nach außen
    drucken, wie das Band auf dem Bauteil (Nutzer 14.11.2026: Polung im Druck deutlich, auch für die Prüfung der
    Bestückungslage beim Bestücker)."""
    if name not in CATHODE_BAR_FPS:
        return
    lines = [g for g in fp.GraphicalItems() if isinstance(g, pcbnew.PCB_SHAPE) and g.GetLayer() == pcbnew.F_SilkS
             and g.GetShape() == pcbnew.SHAPE_T_SEGMENT
             and g.GetStart().x == g.GetEnd().x]
    pad1 = next(p for p in fp.Pads() if p.GetNumber() == "1")
    if not lines or pad1.GetPosition().x >= 0:
        raise ValueError("%s: Kathodenklammer nicht gefunden" % name)
    g = min(lines, key=lambda q: q.GetStart().x)  # senkrechte Linie an der Kathodenseite
    x, half = g.GetStart().x, g.GetWidth() // 2
    y0, y1 = sorted((g.GetStart().y, g.GetEnd().y))
    bar = pcbnew.PCB_SHAPE(fp)
    bar.SetShape(pcbnew.SHAPE_T_RECT)
    bar.SetStart(pcbnew.VECTOR2I(x - pcbnew.FromMM(width) + half, y0 - half))
    bar.SetEnd(pcbnew.VECTOR2I(x + half, y1 + half))
    bar.SetFilled(True)
    bar.SetWidth(0)
    bar.SetLayer(pcbnew.F_SilkS)
    fp.Add(bar)


def set_3d_model(fp, name, board):
    """3D-Modell für Footprints, deren Bibliotheksmodell fehlt oder ersetzt wird (board.models_vendor /
    board.models_placeholder). Herstellermodelle (STEP) werden über ihre Hüllbox auf die Courtyard-Mitte und z = 0
    ausgerichtet; Platzhalter sind Quader in der Courtyard-Größe mit der Höhe aus dem Datenblatt."""
    if board is None:
        return
    if fp.GetReference() in getattr(board, "dnp_refs", ()) or getattr(board, "_dnp_now", False):
        fp.Models().clear()  # nicht bestückt: in der 3D-Ansicht nichts zeigen
        return
    if getattr(board, "_hidden_now", False):
        fp.Models().clear()  # Alternative zur Standardbestückung (z. B. J2 statt J1): in 3D nicht zeigen
        return
    vendor = getattr(board, "models_vendor", {}).get(name)
    holder = getattr(board, "models_placeholder", {}).get(name)
    if not vendor and not holder:
        return
    cx, cy, w, l = _courtyard_local(fp)
    m = pcbnew.FP_3DMODEL()
    if vendor:
        in_repo = vendor[0].startswith(("kicad/", "own/"))
        path = os.path.join(MODEL_DIR if in_repo else VENDOR_DIR, vendor[0])
        if not os.path.exists(path):
            vendor = None
        elif vendor[0].startswith("own/"):  # eigene Modelle sind schon in Footprint-Koordinaten gebaut
            m.m_Filename = "${KIPRJMOD}/../3dmodels/" + vendor[0]
        else:
            # vendor = (Datei, Drehung (X, Y, Z) in Grad, z_auf_Nullpunkt): Herstellermodelle sind oft "Y oben" und
            # haben den Nullpunkt auf der Leiterplattenoberfläche (Pins ragen nach unten) -> dann z nicht verschieben
            rot = vendor[1] if len(vendor) > 1 else (0, 0, 0)
            keep_z = vendor[2] if len(vendor) > 2 else False
            # KiCad dreht Modelle mit umgekehrtem Vorzeichen gegenüber der Rechnung in _step_bbox (geprüft am Rendering)
            x0, x1, y0, y1, z0, z1 = _step_bbox(path, tuple(-v for v in rot))
            m.m_Filename = ("${KIPRJMOD}/../3dmodels/" if in_repo else "${P300_3DMODELS}/") + vendor[0]
            m.m_Rotation = pcbnew.VECTOR3D(*rot)
            m.m_Offset = pcbnew.VECTOR3D(cx - (x0 + x1) / 2, -cy - (y0 + y1) / 2, 0 if keep_z else -z0)
    if not vendor:
        if not holder:
            return
        h, color = holder
        os.makedirs(os.path.join(MODEL_DIR, "placeholder"), exist_ok=True)
        path = os.path.join(MODEL_DIR, "placeholder", name + ".wrl")
        _write_box_wrl(path, max(w - 0.5, 0.3), max(l - 0.5, 0.3), h, color)
        m.m_Filename = "${KIPRJMOD}/../3dmodels/placeholder/" + name + ".wrl"
        m.m_Offset = pcbnew.VECTOR3D(cx, -cy, 0)
    m.m_Scale = pcbnew.VECTOR3D(1, 1, 1)
    fp.Models().clear()
    fp.Models().push_back(m)


def add_qr(pcb, text, x0, y0, module):
    """QR-Code als Bestückungsdruck: helle Module (und 2 Module Ruhezone) weiß gedruckt, dunkle Module bleiben
    Lötstopplack -> normale Polarität, liest jedes Handy. Je Zeile zusammenhängende helle Module als ein Rechteck."""
    import segno
    qr = segno.make(text, error="l", micro=False)
    rows = [list(r) for r in qr.matrix_iter(scale=1, border=2)]
    for j, row in enumerate(rows):
        i = 0
        while i < len(row):
            if row[i]:  # dunkel
                i += 1
                continue
            k = i
            while k < len(row) and not row[k]:
                k += 1
            s = pcbnew.PCB_SHAPE(pcb)
            s.SetShape(pcbnew.SHAPE_T_RECT)
            s.SetLayer(pcbnew.F_SilkS)
            s.SetFilled(True)
            s.SetWidth(0)
            s.SetStart(mm(x0 + i * module, y0 + j * module))
            s.SetEnd(mm(x0 + k * module, y0 + (j + 1) * module))
            pcb.Add(s)
            i = k
    return len(rows) * module


def hatch_obstacles(pcb, margin=0.4):
    """Rechtecke (mm, Platinenkoordinaten), in denen die Schraffur aussetzt: Courtyards aller Bauteile, Pads,
    Texte und Grafik im Bestückungsdruck (QR-Code, Logo, Beschriftungen)."""
    def r(bb, m):
        return (pcbnew.ToMM(bb.GetLeft()) - ORIGIN[0] - m, pcbnew.ToMM(bb.GetTop()) - ORIGIN[1] - m,
                pcbnew.ToMM(bb.GetRight()) - ORIGIN[0] + m, pcbnew.ToMM(bb.GetBottom()) - ORIGIN[1] + m)
    out = []
    for fp in pcb.GetFootprints():
        crt = [g for g in fp.GraphicalItems() if g.GetLayer() == pcbnew.F_CrtYd]
        for g in crt:
            out.append(r(g.GetBoundingBox(), margin))
        for p in fp.Pads():
            out.append(r(p.GetBoundingBox(), margin))
        for g in fp.GraphicalItems():
            if g.GetLayer() == pcbnew.F_SilkS:
                out.append(r(g.GetBoundingBox(), margin))
        for tx in (fp.Reference(), fp.Value()):
            if tx.GetLayer() == pcbnew.F_SilkS and tx.IsVisible():
                out.append(r(tx.GetBoundingBox(), margin))
    for d in pcb.GetDrawings():
        if d.GetLayer() == pcbnew.F_SilkS:
            out.append(r(d.GetBoundingBox(), margin))
    return out


def add_hatch(pcb, x0, y0, x1, y1, pitch=1.2, width=0.15, obstacles=()):
    """Diagonale Schraffur (45°) im Bestückungsdruck, auf das Rechteck beschnitten und an Hindernissen unterbrochen."""
    w, h = x1 - x0, y1 - y0
    obs = [o for o in obstacles if not (o[2] <= x0 or o[0] >= x1 or o[3] <= y0 or o[1] >= y1)]
    k = -h
    while k < w:
        # Linie x = x0 + k + s, y = y1 - s, s in [s0, s1]
        s0, s1 = max(0.0, -k), min(h, w - k)
        cuts = []
        for ox0, oy0, ox1, oy1 in obs:  # Parameterbereich, in dem die Linie im Hindernis liegt
            a = max(ox0 - x0 - k, y1 - oy1)
            b = min(ox1 - x0 - k, y1 - oy0)
            if b > a:
                cuts.append((a, b))
        cuts.sort()
        s = s0
        for a, b in cuts + [(s1, s1)]:
            e = min(a, s1)
            if e - s > 0.3:
                add_line(pcb, pcbnew.F_SilkS, x0 + k + s, y1 - s, x0 + k + e, y1 - e, width)
            s = max(s, b)
            if s >= s1:
                break
        k += pitch


def add_keepout(pcb, rect):
    """Sperrfläche (Regelbereich): keine Leiterbahnen, Vias und Kupferflächen. rect = (x0, y0, x1, y1) oder Polygon."""
    if len(rect) == 4 and not isinstance(rect[0], (tuple, list)):
        x0, y0, x1, y1 = rect
        rect = [(x0, y0), (x1, y0), (x1, y1), (x0, y1)]
    keep = pcbnew.ZONE(pcb)
    layers = pcbnew.LSET()
    for layer in copper_layers(pcb):
        layers.AddLayer(layer)
    keep.SetLayerSet(layers)
    keep.SetIsRuleArea(True)
    keep.SetDoNotAllowTracks(True)
    keep.SetDoNotAllowVias(True)
    keep.SetDoNotAllowCopperPour(True)
    keep.SetDoNotAllowPads(False)
    keep.SetDoNotAllowFootprints(False)
    outline = keep.Outline()
    outline.NewOutline()
    for x, y in rect:
        outline.Append(mm(x, y))
    pcb.Add(keep)
    return keep


INNER = {"In1": pcbnew.In1_Cu, "In2": pcbnew.In2_Cu}


def copper_layers(pcb):
    return [pcbnew.F_Cu] + [INNER["In%d" % i] for i in range(1, pcb.GetCopperLayerCount() - 1)] + [pcbnew.B_Cu]


def fanout(pcb, board):
    """SMD-Pads der Flächen-Netze (board.fanout_nets) mit kurzem Stück und Via an die Innenlagen anbinden.

    Je Pad wird ein Via nach außen vom Bauteil weg gesetzt; ist dort kein Platz, die anderen Richtungen.
    Hindernisse: andere Pads, vorhandene Bahnen, Platinenkante, Schlitze und Sperrflächen."""
    nets = set(getattr(board, "fanout_nets", []))
    if not nets:
        return
    via_d, drill, gap, width = 0.6, 0.3, 0.2, 0.3
    obstacles = []  # (x0, y0, x1, y1, netname) in Platinenkoordinaten
    for fp in pcb.GetFootprints():
        for pad in fp.Pads():
            bb = pad.GetBoundingBox()
            obstacles.append((pcbnew.ToMM(bb.GetLeft()), pcbnew.ToMM(bb.GetTop()), pcbnew.ToMM(bb.GetRight()),
                              pcbnew.ToMM(bb.GetBottom()), pad.GetNetname(), pad))
    segs = [((pcbnew.ToMM(t.GetStart().x), pcbnew.ToMM(t.GetStart().y)),
             (pcbnew.ToMM(t.GetEnd().x), pcbnew.ToMM(t.GetEnd().y)), pcbnew.ToMM(t.GetWidth()) / 2, t.GetNetname())
            for t in pcb.GetTracks() if t.GetClass() == "PCB_TRACK"]
    # schon vorhandene Vias (fest vorgegebene) als Hindernis: (x, y, Netz, Radius)
    vias = [(pcbnew.ToMM(t.GetPosition().x), pcbnew.ToMM(t.GetPosition().y), t.GetNetname(),
             pcbnew.ToMM(t.GetWidth(pcbnew.F_Cu)) / 2) for t in pcb.GetTracks() if t.GetClass() == "PCB_VIA"]
    n_fixed = len(vias)
    w, h = board.size
    y0b = getattr(board, "outline_y0", 0)
    blocked = [(x0 + ORIGIN[0], y0 + ORIGIN[1], x1 + ORIGIN[0], y1 + ORIGIN[1]) for x0, y0, x1, y1 in
               list(getattr(board, "route_keepouts", [])) + list(getattr(board, "router_keepouts", []))
               + [(a - 0.5, b - 0.5, c + 0.5, d + 0.5) for a, b, c, d in getattr(board, "slots", [])]]
    plane = [(x + ORIGIN[0], y + ORIGIN[1]) for x, y in getattr(board, "gnd_zone", [])]

    def inside(pt, poly):
        x, y, c = pt[0], pt[1], False
        for (xa, ya), (xb, yb) in zip(poly, poly[1:] + poly[:1]):
            if (ya > y) != (yb > y) and x < (xb - xa) * (y - ya) / (yb - ya) + xa:
                c = not c
        return c

    def rect_dist(p, r):
        dx = max(r[0] - p[0], 0, p[0] - r[2])
        dy = max(r[1] - p[1], 0, p[1] - r[3])
        return math.hypot(dx, dy)

    def free(v, a, own):
        if not (ORIGIN[0] + 0.3 + via_d / 2 <= v[0] <= ORIGIN[0] + w - 0.3 - via_d / 2
                and ORIGIN[1] + y0b + 0.3 + via_d / 2 <= v[1] <= ORIGIN[1] + h - 0.3 - via_d / 2):
            return False
        if plane and not inside(v, plane):
            return False
        if any(rect_dist(v, r) < via_d / 2 + 0.3 for r in blocked):
            return False
        if any(math.hypot(v[0] - cx - ORIGIN[0], v[1] - cy - ORIGIN[1]) < r + via_d / 2  # runde Sperrflächen (Bolzen)
               for cx, cy, r in getattr(board, "keepout_circles", [])):
            return False
        for o in obstacles:
            if o[5] is own:
                continue
            if rect_dist(v, o) < via_d / 2 + gap - 0.02:
                return False
            # Stich vom Pad zum Via darf fremde Pads nicht berühren
            if o[4] != own.GetNetname() and min(rect_dist(q, o) for q in
                                               [(a[0] + (v[0] - a[0]) * k / 4, a[1] + (v[1] - a[1]) * k / 4)
                                                for k in range(5)]) < width / 2 + gap - 0.02:  # Rundung
                return False
        for s0, s1, hw, n in segs:
            if _seg_dist(v, v, s0, s1) < via_d / 2 + hw + gap:
                return False
        if any(_seg_dist(a, v, u[:2], u[:2]) < via_d / 2 + width / 2 + gap - 0.02 for u in vias if u[2] != own.GetNetname()):
            return False  # Stich an fremdem Via vorbei
        return all(math.hypot(v[0] - u[0], v[1] - u[1]) >= via_d / 2 + u[3] + gap for u in vias)

    skipped, shared = [], [0]
    for fp in pcb.GetFootprints():
        cx, cy = pcbnew.ToMM(fp.GetPosition().x), pcbnew.ToMM(fp.GetPosition().y)
        for pad in fp.Pads():
            if (pad.GetNetname() not in nets or pad.GetAttribute() != pcbnew.PAD_ATTRIB_SMD
                    or "%s.%s" % (fp.GetReference(), pad.GetNumber()) in getattr(board, "fanout_skip", [])):
                continue
            px, py = pcbnew.ToMM(pad.GetPosition().x), pcbnew.ToMM(pad.GetPosition().y)
            bb = pad.GetBoundingBox()
            hx = (pcbnew.ToMM(bb.GetRight()) - pcbnew.ToMM(bb.GetLeft())) / 2
            hy = (pcbnew.ToMM(bb.GetBottom()) - pcbnew.ToMM(bb.GetTop())) / 2
            ox, oy = px - cx, py - cy
            dirs = sorted(((1, 0), (-1, 0), (0, 1), (0, -1)), key=lambda d: -(d[0] * ox + d[1] * oy))
            done = False
            # vorhandenes Via gleichen Netzes in der Nähe mitbenutzen (z. B. zwei GND-Pads dicht nebeneinander)
            for u in sorted((u for u in vias if u[2] == pad.GetNetname()),
                            key=lambda u: math.hypot(u[0] - px, u[1] - py)):
                if math.hypot(u[0] - px, u[1] - py) > 1.8:
                    break
                ok = all(min(rect_dist((px + (u[0] - px) * k / 6, py + (u[1] - py) * k / 6), o) for k in range(7))
                         >= width / 2 + gap - 0.02 for o in obstacles if o[5] is not pad and o[4] != pad.GetNetname())
                ok = ok and not any(_seg_dist((px, py), u[:2], w2[:2], w2[:2]) < via_d / 2 + width / 2 + gap - 0.02
                                    for w2 in vias if w2[2] != pad.GetNetname())
                if ok:
                    t = pcbnew.PCB_TRACK(pcb)
                    t.SetStart(pcbnew.VECTOR2I_MM(px, py))
                    t.SetEnd(pcbnew.VECTOR2I_MM(u[0], u[1]))
                    t.SetWidth(pcbnew.FromMM(width))
                    t.SetLayer(pad.GetLayer() if pad.GetLayer() in (pcbnew.F_Cu, pcbnew.B_Cu) else pcbnew.F_Cu)
                    t.SetNet(pad.GetNet())
                    t.SetLocked(True)
                    pcb.Add(t)
                    segs.append(((px, py), u[:2], width / 2, pad.GetNetname()))
                    shared[0] += 1
                    done = True
                    break
            for dx, dy in (dirs if not done else []):
                for extra in (0.0, 0.4, 0.8):
                    reach = (hx if dx else hy) + gap + via_d / 2 + extra
                    v = (px + dx * reach, py + dy * reach)
                    if free(v, (px, py), pad):
                        t = pcbnew.PCB_TRACK(pcb)
                        t.SetStart(pcbnew.VECTOR2I_MM(px, py))
                        t.SetEnd(pcbnew.VECTOR2I_MM(*v))
                        t.SetWidth(pcbnew.FromMM(width))
                        t.SetLayer(pad.GetLayer() if pad.GetLayer() in (pcbnew.F_Cu, pcbnew.B_Cu) else pcbnew.F_Cu)
                        t.SetNet(pad.GetNet())
                        t.SetLocked(True)
                        pcb.Add(t)
                        via = pcbnew.PCB_VIA(pcb)
                        via.SetPosition(pcbnew.VECTOR2I_MM(*v))
                        via.SetWidth(pcbnew.FromMM(via_d))
                        via.SetDrill(pcbnew.FromMM(drill))
                        via.SetNet(pad.GetNet())
                        via.SetLocked(True)
                        pcb.Add(via)
                        vias.append((v[0], v[1], pad.GetNetname(), via_d / 2))
                        segs.append(((px, py), v, width / 2, pad.GetNetname()))
                        done = True
                        break
                if done:
                    break
            if not done:
                skipped.append("%s.%s" % (fp.GetReference(), pad.GetNumber()))
    print("Fanout %s: %d Vias, %d Pads an gemeinsamem Via%s" % (board.name, len(vias) - n_fixed, shared[0],
                                     ", ohne Platz: " + " ".join(skipped) if skipped else ""))


def anchor_fixed_tracks(pcb):
    """Gesperrte Leiterbahnen exakt anschließen: Enden auf die Pad-Mitte, Stützpunkt an jedem Pad, über das eine Bahn
    hinwegläuft, und an jedem T-Stück. Freerouting wertet eine Bahn nur als angeschlossen, wenn ein Stützpunkt genau
    auf dem Pin bzw. dem Ende der anderen Bahn liegt; wenige µm daneben (gerundete Koordinaten in mainboard.py)
    galten die festen Leitungen als offen, wurden ein zweites Mal geroutet (Rauten) und der Router wurde nie fertig."""
    tol = pcbnew.FromMM(0.05)
    pads = {}
    for fp in pcb.GetFootprints():
        for pad in fp.Pads():
            pads.setdefault(pad.GetNetname(), []).append(pad)
    tracks = [t for t in pcb.GetTracks() if t.GetClass() == "PCB_TRACK" and t.IsLocked()]
    moved = split = 0
    for t in tracks:
        for pad in pads.get(t.GetNetname(), []):
            if not pad.IsOnLayer(t.GetLayer()):
                continue
            c = pad.GetPosition()
            for get, put in ((t.GetStart, t.SetStart), (t.GetEnd, t.SetEnd)):
                if get() != c and (get() - c).EuclideanNorm() <= tol:
                    put(c)
                    moved += 1

    def split_at(t, pt):
        nonlocal split
        n = pcbnew.PCB_TRACK(pcb)
        n.SetStart(pt)
        n.SetEnd(t.GetEnd())
        n.SetWidth(t.GetWidth())
        n.SetLayer(t.GetLayer())
        n.SetNet(t.GetNet())
        n.SetLocked(True)
        pcb.Add(n)
        t.SetEnd(pt)
        tracks.append(n)
        split += 1

    i = 0
    while i < len(tracks):
        t = tracks[i]
        i += 1
        seg = pcbnew.SEG(t.GetStart(), t.GetEnd())
        points = [pad.GetPosition() for pad in pads.get(t.GetNetname(), []) if pad.IsOnLayer(t.GetLayer())]
        points += [pt for o in tracks if o is not t and o.GetLayer() == t.GetLayer() and o.GetNetname() == t.GetNetname()
                   for pt in (o.GetStart(), o.GetEnd())]
        for pt in points:
            if pt == t.GetStart() or pt == t.GetEnd():
                continue
            if (seg.Distance(pt) <= tol and (pt - t.GetStart()).EuclideanNorm() > tol
                    and (pt - t.GetEnd()).EuclideanNorm() > tol):
                split_at(t, pt)
                i -= 1  # das verkürzte Stück noch einmal prüfen
                break
    # Enden, die knapp neben dem Ende einer anderen festen Bahn desselben Netzes liegen, zusammenlegen
    for t in tracks:
        for get, put in ((t.GetStart, t.SetStart), (t.GetEnd, t.SetEnd)):
            for o in tracks:
                if o is t or o.GetLayer() != t.GetLayer() or o.GetNetname() != t.GetNetname():
                    continue
                for pt in (o.GetStart(), o.GetEnd()):
                    if pt != get() and (pt - get()).EuclideanNorm() <= tol:
                        put(pt)
                        moved += 1
    print("Feste Leiterbahnen angeschlossen: %d Enden auf Pad/Bahn gelegt, %d Stützpunkte eingefügt" % (moved, split))


def outline_segments(board):
    """Umrisslinien (x1, y1, x2, y2) in mm: Polygon minus Trennfräsungen (Stege bleiben) oder Rechteck."""
    segs = []
    w, h = board.size
    y0 = getattr(board, "outline_y0", 0)  # Platine nach oben erweitert (negative y)
    poly = getattr(board, "outline", None)  # Umriss als Polygon (z. B. mit abbrechbarer Trägerplatine)
    if poly and getattr(board, "panel_gaps", None):
        # Panel: Umriss minus Trennfräsungen (panel_gaps), die Stege (panel_tabs) bleiben stehen
        def rect_set(rects):
            s = pcbnew.SHAPE_POLY_SET()
            for x0, y0, x1, y1 in rects:
                s.NewOutline()
                for x, y in ((x0, y0), (x1, y0), (x1, y1), (x0, y1)):
                    s.Append(pcbnew.FromMM(x), pcbnew.FromMM(y))
            s.Simplify()
            return s
        shape = pcbnew.SHAPE_POLY_SET()
        shape.NewOutline()
        for x, y in poly:
            shape.Append(pcbnew.FromMM(x), pcbnew.FromMM(y))
        gaps = rect_set(board.panel_gaps)
        gaps.BooleanSubtract(rect_set(getattr(board, "panel_tabs", [])))
        shape.BooleanSubtract(gaps)
        chains = []
        for i in range(shape.OutlineCount()):
            chains.append(shape.Outline(i))
            chains += [shape.Hole(i, j) for j in range(shape.HoleCount(i))]
        for ch in chains:
            pts = [(pcbnew.ToMM(ch.CPoint(k).x), pcbnew.ToMM(ch.CPoint(k).y)) for k in range(ch.PointCount())]
            for (x1, y1), (x2, y2) in zip(pts, pts[1:] + pts[:1]):
                segs.append((x1, y1, x2, y2))
    elif poly:
        for (x1, y1), (x2, y2) in zip(poly, poly[1:] + poly[:1]):
            segs.append((x1, y1, x2, y2))
    else:
        for x1, y1, x2, y2 in ((0, y0, w, y0), (w, y0, w, h), (w, h, 0, h), (0, h, 0, y0)):
            segs.append((x1, y1, x2, y2))
    return segs


def build_pcb(board, path):
    pcb = pcbnew.BOARD()
    pcb.SetCopperLayerCount(getattr(board, "copper_layers", 2))
    for name, _net in getattr(board, "inner_planes", []):
        pcb.SetLayerType(INNER[name], pcbnew.LT_POWER)  # Versorgungslage: der Router legt dort keine Signale hin
    netsettings = setup_rules(pcb)
    if getattr(board, "default_track", None):  # z. B. Sensor-Node: 0,2 mm, damit der Router aus dem DFN-4 (0,3-mm-Pads) kommt
        netsettings.GetDefaultNetclass().SetTrackWidth(pcbnew.FromMM(board.default_track))
    nets = {}

    def net(name):
        if name not in nets:
            item = pcbnew.NETINFO_ITEM(pcb, name)
            pcb.Add(item)
            nets[name] = item
            if name in getattr(board, "default_class_nets", []):
                pass  # Versorgung mit wenig Strom auf engem Raum (z. B. Sensor-Nodes): normale Leiterbahnbreite
            elif name in getattr(board, "mains_nets", []):
                netsettings.SetNetclassPatternAssignment(name, "Netz")
            elif name in getattr(board, "thin_power_nets", []):
                netsettings.SetNetclassPatternAssignment(name, "PowerThin")
            elif name in board.power_nets:
                netsettings.SetNetclassPatternAssignment(name, "Power")
        return nets[name]

    for part in board.parts:
        lib, name = part.footprint.split(":")
        lib_dir = os.path.join(os.path.dirname(os.path.abspath(__file__)), "footprints") if lib == "p300" \
            else FOOTPRINT_DIR
        fp = pcbnew.FootprintLoad(os.path.join(lib_dir, lib + ".pretty"), name)
        if fp is None:
            raise KeyError(part.footprint)
        margin = getattr(part, "courtyard_margin", None)
        if margin is not None:
            # Sperrfläche knapp um das Gehäuse (F.Fab) neu anlegen, z. B. für Stiftleisten Stirn an Stirn
            fab = [g for g in fp.GraphicalItems() if g.GetLayer() == pcbnew.F_Fab]
            box = fab[0].GetBoundingBox()
            for g in fab[1:]:
                box.Merge(g.GetBoundingBox())
            for g in [g for g in fp.GraphicalItems() if g.GetLayer() == pcbnew.F_CrtYd]:
                fp.Remove(g)
            crt = pcbnew.PCB_SHAPE(fp)
            crt.SetShape(pcbnew.SHAPE_T_RECT)
            crt.SetStart(pcbnew.VECTOR2I(box.GetLeft() - pcbnew.FromMM(margin), box.GetTop() - pcbnew.FromMM(margin)))
            crt.SetEnd(pcbnew.VECTOR2I(box.GetRight() + pcbnew.FromMM(margin), box.GetBottom() + pcbnew.FromMM(margin)))
            crt.SetLayer(pcbnew.F_CrtYd)
            crt.SetWidth(pcbnew.FromMM(0.05))
            fp.Add(crt)
        board._dnp_now = part.ref in getattr(board, "dnp_refs", ())
        board._hidden_now = part.ref in getattr(board, "models_hidden", ())  # Referenz ist hier noch nicht gesetzt
        set_3d_model(fp, name, board)
        board._hidden_now = False
        mark_cathode(fp, name)
        board._dnp_now = False
        if part.ref in getattr(board, "dnp_refs", ()) and hasattr(fp, "SetDNP"):
            fp.SetDNP(True)
        if getattr(part, "strip_zones", False):
            # Sperrflächen aus dem Bibliotheks-Footprint entfernen (z. B. SHT4x: Aussparungen um die Pads nur 0,3 mm,
            # der Router kommt nicht heraus); Ersatz über board.route_keepouts
            for z in list(fp.Zones()):
                fp.Remove(z)
        fp.SetReference(part.ref)
        fp.SetValue(part.value)
        if getattr(board, "all_refs_to_fab", False) or getattr(part, "ref_fab", False) or (
                getattr(board, "small_refs_to_fab", False) and re.match(r"^(R|C|D|F|MB)\d+$", part.ref)
                and fp.GetAttributes() & pcbnew.FP_SMD):
            # Kleine SMD-Zweipole: Referenz in den Bestückungsplan (F.Fab) statt auf den Bestückungsdruck,
            # dort überlappen sie sonst; der Bestückungsplan liegt als PDF in fabrication/
            fp.Reference().SetLayer(pcbnew.F_Fab)
            if getattr(board, "refs_under_parts", False):
                # zusätzlich klein im Bestückungsdruck unter dem Bauteil (Nutzer 15.11.2026: unbestückte Platinen
                # sollen sich von Hand bestücken lassen): mittig, quer zur Pad-Achse, damit der Text zwischen die
                # Pads passt; nach dem Bestücken verdeckt ihn das Bauteil
                t = pcbnew.PCB_TEXT(fp, pcbnew.PCB_TEXT_TYPE_USER) if hasattr(pcbnew, "PCB_TEXT_TYPE_USER") else pcbnew.PCB_TEXT(fp)
                t.SetText(part.ref)
                t.SetLayer(pcbnew.F_SilkS)
                h = getattr(board, "refs_under_parts_size", 0.5)
                t.SetTextSize(pcbnew.VECTOR2I(pcbnew.FromMM(h * 0.9), pcbnew.FromMM(h)))
                t.SetTextThickness(pcbnew.FromMM(0.1))
                t.SetPosition(pcbnew.VECTOR2I(0, 0))
                t.SetTextAngleDegrees(90)
                t.SetKeepUpright(True)
                fp.Add(t)
                if part.ref[0] in "RCF":  # kurze Striche der Bibliotheks-Footprints würden den Text einrahmen
                    for g in [g for g in fp.GraphicalItems()
                              if g.GetLayer() == pcbnew.F_SilkS and g.GetClass() == "PCB_SHAPE"]:
                        fp.Remove(g)
        fp.SetPosition(mm(part.x, part.y))
        fp.SetOrientationDegrees(part.rot)
        pcb.Add(fp)
        if part.side == "B":
            fp.Flip(fp.GetPosition(), pcbnew.FLIP_DIRECTION_LEFT_RIGHT)
        sym = Symbol(part.symbol) if part.symbol else None
        for number, netname in getattr(part, "pad_nets", {}).items():
            # Pads, die nur im Footprint existieren (z. B. doppelte Relaiskontakte)
            for pad in [p for p in fp.Pads() if p.GetNumber() == number]:
                pad.SetNet(net(netname))
        for pin, netname in part.nets.items():
            number = sym.number_for(pin) if sym else pin
            pads = [p for p in fp.Pads() if p.GetNumber() == number]
            if not pads:
                raise KeyError("%s: Pad %s fehlt im Footprint" % (part.ref, number))
            for pad in pads:
                pad.SetNet(net(netname))

    auto_place(pcb, board)
    orient_fixed(pcb, board)
    # Leiterbahnen eines separat gerouteten Teilentwurfs übernehmen (z. B. Sensor-Node, mehrfach im Panel):
    # (Pfad, dx, dy, Netz-Zuordnung), gesperrt, damit der Autorouter sie stehen lässt
    for src_path, dx, dy, netmap in getattr(board, "import_tracks", []):
        if not os.path.exists(src_path):
            print("%s: %s fehlt, Leiterbahnen nicht übernommen" % (board.name, src_path))
            continue
        src = pcbnew.LoadBoard(src_path)
        off = pcbnew.VECTOR2I(pcbnew.FromMM(dx), pcbnew.FromMM(dy))  # ganzzahlig verschieben: keine Rundung je Punkt
        for t in src.GetTracks():
            net_name = netmap.get(t.GetNetname(), t.GetNetname())
            if t.GetClass() == "PCB_VIA":
                v = pcbnew.PCB_VIA(pcb)
                v.SetPosition(t.GetPosition() + off)
                v.SetWidth(t.GetWidth(pcbnew.F_Cu))
                v.SetDrill(t.GetDrill())
                v.SetNet(net(net_name))
                v.SetLocked(True)
                pcb.Add(v)
            else:
                n_t = pcbnew.PCB_TRACK(pcb)
                n_t.SetStart(t.GetStart() + off)
                n_t.SetEnd(t.GetEnd() + off)
                n_t.SetWidth(t.GetWidth())
                n_t.SetLayer(t.GetLayer())
                n_t.SetNet(net(net_name))
                n_t.SetLocked(True)
                pcb.Add(n_t)
    # Fest vorgegebene Leiterbahnen (z. B. 230 V), gesperrt, damit der Autorouter sie nicht ändert
    for netname, layer, width, points in getattr(board, "fixed_tracks", []):
        for (x1, y1), (x2, y2) in zip(points, points[1:]):
            t = pcbnew.PCB_TRACK(pcb)
            t.SetStart(mm(x1, y1))
            t.SetEnd(mm(x2, y2))
            t.SetWidth(pcbnew.FromMM(width))
            t.SetLayer(pcbnew.F_Cu if layer == "F" else pcbnew.B_Cu)
            t.SetNet(net(netname))
            t.SetLocked(True)
            pcb.Add(t)
    for netname, x, y, *size in getattr(board, "fixed_vias", []):  # optional (Durchmesser, Bohrung), sonst 1,2/0,6
        d, drill = size if size else (1.2, 0.6)
        v = pcbnew.PCB_VIA(pcb)
        v.SetPosition(mm(x, y))
        v.SetWidth(pcbnew.FromMM(d))
        v.SetDrill(pcbnew.FromMM(drill))
        v.SetNet(net(netname))
        v.SetLocked(True)
        pcb.Add(v)
    anchor_fixed_tracks(pcb)
    for x1, y1, x2, y2 in outline_segments(board):
        add_line(pcb, pcbnew.Edge_Cuts, x1, y1, x2, y2, 0.1)
    for x, y, text, size, layer, *angle in board.texts:  # optional 6. Wert: Winkel
        add_text(pcb, text, x, y, size, pcbnew.B_SilkS if layer == "B" else pcbnew.F_SilkS, *angle)
    for x0, y0, x1, y1, layer in getattr(board, "silk_fields", []):  # gefülltes Feld zum Beschriften (Stift)
        rect = pcbnew.PCB_SHAPE(pcb)
        rect.SetShape(pcbnew.SHAPE_T_RECT)
        rect.SetStart(mm(x0, y0))
        rect.SetEnd(mm(x1, y1))
        rect.SetFilled(True)
        rect.SetWidth(pcbnew.FromMM(0.1))
        rect.SetLayer(pcbnew.B_SilkS if layer == "B" else pcbnew.F_SilkS)
        pcb.Add(rect)
    for x1, y1, x2, y2 in getattr(board, "silk_lines", []):  # z. B. Umriss gesteckter Module
        add_line(pcb, pcbnew.F_SilkS, x1, y1, x2, y2, 0.15)
    for item in getattr(board, "silk_dashed", []):  # gestrichelter Rahmen (z. B. um zusammengehörige Stecker)
        if len(item) == 4 and not isinstance(item[0], tuple):  # Rechteck x0, y0, x1, y1
            x0, y0, x1, y1 = item
            for (xa, ya), (xb, yb) in (((x0, y0), (x1, y0)), ((x1, y0), (x1, y1)), ((x1, y1), (x0, y1)), ((x0, y1), (x0, y0))):
                length = math.hypot(xb - xa, yb - ya)
                n = max(1, int(round(length / 1.6)))  # Strich 1,0 mm, Lücke ~0,6 mm
                for k in range(n):
                    ta, tb = k / n, (k + 1.0 / 1.6) / n
                    add_line(pcb, pcbnew.F_SilkS, xa + (xb - xa) * ta, ya + (yb - ya) * ta,
                             xa + (xb - xa) * min(tb, 1.0), ya + (yb - ya) * min(tb, 1.0), 0.15)
        else:  # offener Linienzug aus Punkten (z. B. Rahmen, der sich eine Kante mit einem anderen teilt)
            dashed(pcb, list(item), closed=False)
    if getattr(board, "qr", None):
        add_qr(pcb, *board.qr)
    if getattr(board, "hatch", None):  # Warnschraffur (z. B. Rand des 230-V-Bereichs), unterbrochen an Bauteilen
        obst = hatch_obstacles(pcb)
        for x0, y0, x1, y1 in board.hatch:
            add_hatch(pcb, x0, y0, x1, y1, obstacles=obst)
    line = getattr(board, "hatch_border", [])
    for (xa, ya), (xb, yb) in zip(line, line[1:]):
        add_line(pcb, pcbnew.F_SilkS, xa, ya, xb, yb, 0.25)
    keep_rects = [(x0 - 0.5, y0 - 0.5, x1 + 0.5, y1 + 0.5) for x0, y0, x1, y1 in getattr(board, "slots", [])]
    keep_rects += list(getattr(board, "route_keepouts", []))  # z. B. Abstandszone zwischen Niederspannung und Netz
    for x0, y0, x1, y1 in getattr(board, "slots", []):
        # Frässchlitz (Innenkontur) für längere Kriechstrecken
        for a1, b1, a2, b2 in ((x0, y0, x1, y0), (x1, y0, x1, y1), (x1, y1, x0, y1), (x0, y1, x0, y0)):
            add_line(pcb, pcbnew.Edge_Cuts, a1, b1, a2, b2, 0.1)
    if getattr(board, "label_pattern", None):
        place_labels(pcb, board)
    for label, refs, margin, pattern, *opt in getattr(board, "option_frames", []):  # nach den Steckernamen: sie dürfen
        add_option_frame(pcb, label, refs, margin, pattern, *opt)  # den Rahmen kreuzen; label None: ohne Beschriftung
    for rect in keep_rects:
        add_keepout(pcb, rect)
    for cx, cy, r in getattr(board, "keepout_circles", []):  # z. B. um Befestigungsbolzen auf Schutzleiter
        add_keepout(pcb, [(cx + r * math.cos(2 * math.pi * i / 32), cy + r * math.sin(2 * math.pi * i / 32))
                          for i in range(32)])
    for ref, (rx, ry) in getattr(board, "ref_pos", {}).items():  # Referenz an fester Stelle (z. B. weg von Bruchkanten)
        fp = pcb.FindFootprintByReference(ref)
        if fp:
            fp.Reference().SetPosition(pcbnew.VECTOR2I(pcbnew.FromMM(ORIGIN[0] + rx), pcbnew.FromMM(ORIGIN[1] + ry)))
    for ref in getattr(board, "value_hidden", ()):  # Wert ausblenden (z. B. steht die Belegung schon im Bestückungsdruck)
        fp = pcb.FindFootprintByReference(ref)
        if fp:
            fp.Value().SetVisible(False)
    for ref, (rx, ry) in getattr(board, "value_pos", {}).items():  # Wert an fester Stelle (z. B. Netzname am Testpunkt)
        fp = pcb.FindFootprintByReference(ref)
        if fp:
            fp.Value().SetPosition(pcbnew.VECTOR2I(pcbnew.FromMM(ORIGIN[0] + rx), pcbnew.FromMM(ORIGIN[1] + ry)))
    w, h = board.size
    corners = getattr(board, "gnd_zone", ((0.5, 0.5), (w - 0.5, 0.5), (w - 0.5, h - 0.5), (0.5, h - 0.5)))
    for name, netname in getattr(board, "inner_planes", []):
        # Innenlage als durchgehende Fläche, nur im Niederspannungsbereich (gleicher Umriss wie die GND-Flächen)
        zone = pcbnew.ZONE(pcb)
        zone.SetLayer(INNER[name])
        zone.SetNet(net(netname))
        zone.SetLocalClearance(pcbnew.FromMM(0.3))
        zone.SetMinThickness(pcbnew.FromMM(0.25))
        zone.SetPadConnection(pcbnew.ZONE_CONNECTION_THERMAL)
        outline = zone.Outline()
        outline.NewOutline()
        for x, y in corners:
            outline.Append(mm(x, y))
        pcb.Add(zone)
    fanout(pcb, board)
    pcb.SynchronizeNetsAndNetClasses(True)  # Flächen werden in add_ground_planes gefüllt
    pcbnew.SaveBoard(path, pcb)
    return pcb


def _box(fp, margin):
    bb = fp.GetBoundingBox(False)
    return (pcbnew.ToMM(bb.GetX()) - ORIGIN[0] - margin, pcbnew.ToMM(bb.GetY()) - ORIGIN[1] - margin,
            pcbnew.ToMM(bb.GetRight()) - ORIGIN[0] + margin, pcbnew.ToMM(bb.GetBottom()) - ORIGIN[1] + margin)


def auto_place(pcb, board):
    """Teile mit part.auto in freie Flächen (board.pack_regions) setzen, möglichst nah an part.near.

    Einfaches Raster-Verfahren: Hindernisse sind alle bereits platzierten Footprints auf der Platine.
    Die Platzierung ist ein Vorschlag als Ausgangspunkt für das Layout in KiCad."""
    regions = getattr(board, "pack_regions", None)
    if not regions:
        return
    by_ref = {fp.GetReference(): fp for fp in pcb.GetFootprints()}
    auto = [p for p in board.parts if getattr(p, "auto", False)]
    auto_refs = {p.ref for p in auto}
    w, h = board.size
    obstacles = [_box(fp, 0.25) for ref, fp in by_ref.items()
                 if ref not in auto_refs and _box(fp, 0)[0] < w and _box(fp, 0)[1] < h
                 and _box(fp, 0)[3] > getattr(board, "outline_y0", 0)]
    obstacles += list(getattr(board, "keepouts", []))  # freizuhaltende Flächen, z. B. Ring um ein gestecktes Modul

    def free(b):
        return all(b[2] <= o[0] or b[0] >= o[2] or b[3] <= o[1] or b[1] >= o[3] for o in obstacles)

    skip_nets = set(getattr(board, "fanout_nets", [])) | {""}  # Flächen-Netze: Anbindung über Vias, nicht über Nähe

    def pad_list(fp):
        return [(q.GetNetname(), pcbnew.ToMM(q.GetPosition().x) - ORIGIN[0], pcbnew.ToMM(q.GetPosition().y) - ORIGIN[1])
                for q in fp.Pads()]

    placed = {ref for ref in by_ref if ref not in auto_refs}

    def partners(fp):
        """Positionen der Pads gleichen Netzes auf bereits platzierten Teilen, je Netz."""
        nets = {n for n, _, _ in pad_list(fp)} - skip_nets
        out = {n: [] for n in nets}
        for ref in placed:
            for n, x, y in pad_list(by_ref[ref]):
                if n in out:
                    out[n].append((x, y))
        return out

    for part in auto:
        fp = by_ref[part.ref]
        target, anchor_pad = None, None
        anchor = getattr(part, "near", None) or ""
        ref, _, pad = anchor.partition(".")  # "J9" = Mitte des Bauteils, "J9.3" = Pad 3
        if ref in by_ref and pad:
            pads = [q for q in by_ref[ref].Pads() if q.GetNumber() == pad]
            if pads:
                target = (pcbnew.ToMM(pads[0].GetPosition().x) - ORIGIN[0],
                          pcbnew.ToMM(pads[0].GetPosition().y) - ORIGIN[1])
                anchor_pad = (pads[0].GetNetname(), target)
        elif ref in by_ref:
            a = _box(by_ref[ref], 0)
            target = ((a[0] + a[2]) / 2, (a[1] + a[3]) / 2)
        two_pad = len(list(fp.Pads())) == 2
        rotations = (0, 90, 180, 270) if two_pad else (fp.GetOrientationDegrees(),)
        mates = partners(fp)
        best = None
        for window in (True, False):
          if best is not None:
              break
          for rot in rotations:
              fp.SetOrientationDegrees(rot)
              x0, y0, x1, y1 = _box(fp, 0.25)
              px, py = pcbnew.ToMM(fp.GetPosition().x) - ORIGIN[0], pcbnew.ToMM(fp.GetPosition().y) - ORIGIN[1]
              dx0, dy0, bw, bh = x0 - px, y0 - py, x1 - x0, y1 - y0
              offs = [(n, x - px, y - py) for n, x, y in pad_list(fp)]
              # Ausrichtung („Magnet“): Pad mit dem Netz des Ziel-Pads auf dessen x- oder y-Achse
              xs, ys = set(), set()
              if anchor_pad:
                  for n, ox, oy in offs:
                      if n == anchor_pad[0]:
                          xs.add(anchor_pad[1][0] - ox + dx0)
                          ys.add(anchor_pad[1][1] - oy + dy0)
              for rx0, ry0, rx1, ry1 in regions:
                  if target and window:  # zuerst nur im Umkreis des Ziels suchen
                      rx0, ry0 = max(rx0, target[0] - 25), max(ry0, target[1] - 25)
                      rx1, ry1 = min(rx1, target[0] + 25), min(ry1, target[1] + 25)
                  cands = []
                  y = ry0
                  while y + bh <= ry1:
                      x = rx0
                      while x + bw <= rx1:
                          cands.append((x, y))
                          x += 0.5
                      cands += [(ax, y) for ax in xs if rx0 <= ax <= rx1 - bw]
                      y += 0.5
                  x = rx0
                  while x + bw <= rx1:
                      cands += [(x, ay) for ay in ys if ry0 <= ay <= ry1 - bh]
                      x += 0.5
                  for x, y in cands:
                      cand = (x, y, x + bw, y + bh)
                      if not free(cand):
                          continue
                      cx, cy = x + bw / 2, y + bh / 2
                      if not target:
                          d = y * 1000 + x
                      else:
                          d = math.hypot(cx - target[0], cy - target[1])
                          fx, fy = x - dx0, y - dy0  # Bezugspunkt des Footprints
                          for n, ox, oy in offs:  # jedes Pad möglichst nah an seinen Partner
                              if mates.get(n):
                                  d += 0.5 * min(math.hypot(fx + ox - mx, fy + oy - my) for mx, my in mates[n])
                              if anchor_pad and n == anchor_pad[0] and (abs(fx + ox - anchor_pad[1][0]) < 0.01
                                                                        or abs(fy + oy - anchor_pad[1][1]) < 0.01):
                                  d -= 1.0  # ausgerichtet: leichter zu löten, gerade Leiterbahn
                      if best is None or d < best[0]:
                          best = (d, x, y, rot, dx0, dy0)
        if best is None:
            print("auto_place: kein Platz für %s" % part.ref)
            continue
        _, x, y, rot, dx0, dy0 = best
        fp.SetOrientationDegrees(rot)
        fp.SetPosition(mm(x - dx0, y - dy0))
        obstacles.append(_box(fp, 0.25))
        placed.add(part.ref)


def orient_fixed(pcb, board):
    """Fest platzierte Zweipole um 180° drehen, wenn ihre Pads dann näher an den Partner-Pads liegen."""
    # automatisch platzierte und ausdrücklich gedrehte Teile (part.keep_rot) bleiben, wie sie sind
    auto = {p.ref for p in board.parts if getattr(p, "auto", False) or getattr(p, "keep_rot", False)}
    skip_nets = set(getattr(board, "fanout_nets", [])) | {""}
    fps = list(pcb.GetFootprints())

    def cost(fp):
        c = 0.0
        for q in fp.Pads():
            n = q.GetNetname()
            if n in skip_nets:
                continue
            others = [(o.GetPosition().x, o.GetPosition().y) for f in fps if f is not fp for o in f.Pads()
                      if o.GetNetname() == n]
            if others:
                c += min(math.hypot(q.GetPosition().x - x, q.GetPosition().y - y) for x, y in others)
        return c

    mains_nets = set(getattr(board, "mains_nets", []))
    mains_parts = set(getattr(board, "mains_parts", {}))
    for fp in fps:
        ref = fp.GetReference()
        # nur Niederspannungs-Zweipole (R, C, D, F mit Nummer); nie Netzbauteile wie RV1, F1
        if (ref in auto or len(list(fp.Pads())) != 2 or not re.match(r"^(R|C|D|F)\d+$", ref)
                or ref in mains_parts or any(q.GetNetname() in mains_nets for q in fp.Pads())):
            continue
        before = cost(fp)
        rot = fp.GetOrientationDegrees()
        fp.SetOrientationDegrees(rot + 180)
        if cost(fp) >= before:
            fp.SetOrientationDegrees(rot)


def widen_tracks(pcb, min_width):
    """Leiterbahnen unter min_width (mm) auf min_width verbreitern (Verjüngungen von Freerouting an kleinen Pads)."""
    w = pcbnew.FromMM(min_width)
    n = 0
    for t in pcb.GetTracks():
        if t.GetClass() == "PCB_TRACK" and t.GetWidth() < w:
            t.SetWidth(w)
            n += 1
    if n:
        print("%d Leiterbahnen auf %.2f mm verbreitert" % (n, min_width))
    return n


def add_ground_planes(pcb, board):
    w, h = board.size
    gnd = pcb.FindNet("GND")
    for layer in (pcbnew.F_Cu, pcbnew.B_Cu):
        zone = pcbnew.ZONE(pcb)
        zone.SetLayer(layer)
        zone.SetNet(gnd)
        zone.SetLocalClearance(pcbnew.FromMM(0.4))
        zone.SetMinThickness(pcbnew.FromMM(0.25))
        zone.SetPadConnection(pcbnew.ZONE_CONNECTION_THT_THERMAL)  # SMD voll angebunden, THT mit Wärmefalle
        outline = zone.Outline()
        outline.NewOutline()
        corners = getattr(board, "gnd_zone", ((0.5, 0.5), (w - 0.5, 0.5), (w - 0.5, h - 0.5), (0.5, h - 0.5)))
        for x, y in corners:
            outline.Append(mm(x, y))
        pcb.Add(zone)
    # weitere Flächen, z. B. GND der abbrechbaren Trägerplatine (eigenes Netz): (Netz, Lagen, Polygon)
    for netname, layers, poly in getattr(board, "extra_zones", []):
        for layer in layers:
            zone = pcbnew.ZONE(pcb)
            zone.SetLayer(pcbnew.F_Cu if layer == "F" else pcbnew.B_Cu)
            zone.SetNet(pcb.FindNet(netname))
            zone.SetLocalClearance(pcbnew.FromMM(0.4))
            zone.SetMinThickness(pcbnew.FromMM(0.25))
            zone.SetPadConnection(pcbnew.ZONE_CONNECTION_THT_THERMAL)  # SMD voll angebunden, THT mit Wärmefalle
            outline = zone.Outline()
            outline.NewOutline()
            for x, y in poly:
                outline.Append(mm(x, y))
            pcb.Add(zone)
    pcbnew.ZONE_FILLER(pcb).Fill(pcb.Zones())
    if getattr(board, "stitch_islands", False):
        stitch_islands(pcb)


def stitch_islands(pcb, net_name="GND", via_d=0.6, drill=0.3):
    """GND-Inseln auf F/B ohne Via und ohne THT-Pad mit einem Via an die GND-Innenlage anbinden."""
    gnd_zones = [z for z in pcb.Zones() if not z.GetIsRuleArea() and z.GetNetname() == net_name]
    if not any(z.GetLayer() not in (pcbnew.F_Cu, pcbnew.B_Cu) for z in gnd_zones):
        return
    r = pcbnew.FromMM(via_d)
    offsets = [pcbnew.VECTOR2I(dx, dy) for dx, dy in ((0, 0), (r, 0), (-r, 0), (0, r), (0, -r))]

    def solid(polys, pt, idx=None):  # Punkt mit Rand via_d in der Füllung
        return all(polys.Contains(pt + o, idx) if idx is not None else polys.Contains(pt + o) for o in offsets)
    vias = [t.GetPosition() for t in pcb.GetTracks() if t.GetClass() == "PCB_VIA" and t.GetNetname() == net_name]
    tht = [p.GetPosition() for f in pcb.GetFootprints() for p in f.Pads()
           if p.GetNetname() == net_name and p.GetAttribute() == pcbnew.PAD_ATTRIB_PTH]
    added = 0
    for z in [z for z in pcb.Zones() if not z.GetIsRuleArea() and z.GetNetname() == net_name
              and z.GetLayer() in (pcbnew.F_Cu, pcbnew.B_Cu)]:
        polys = z.GetFilledPolysList(z.GetLayer())
        for i in range(polys.OutlineCount()):
            if any(polys.Contains(v, i) for v in vias + tht):
                continue
            # freie Stelle: innerhalb der Insel, mindestens via_d vom Inselrand, auf der Innenlage GND
            bb = polys.Outline(i).BBox()
            step = pcbnew.FromMM(0.5)
            spot = None
            for x in range(bb.GetLeft(), bb.GetRight(), step):
                for y in range(bb.GetTop(), bb.GetBottom(), step):
                    pt = pcbnew.VECTOR2I(x, y)
                    # auf allen GND-Lagen (oben, unten, Innenlage) mitten in der Fläche: kein fremdes Kupfer
                    if solid(polys, pt, i) and all(solid(zo.GetFilledPolysList(zo.GetLayer()), pt)
                                                   for zo in gnd_zones if zo is not z):
                        spot = pt
                        break
                if spot:
                    break
            if spot is None:
                continue
            v = pcbnew.PCB_VIA(pcb)
            v.SetPosition(spot)
            v.SetWidth(pcbnew.FromMM(via_d))
            v.SetDrill(pcbnew.FromMM(drill))
            v.SetNet(pcb.FindNet(net_name))
            pcb.Add(v)
            vias.append(spot)
            added += 1
    if added:
        pcbnew.ZONE_FILLER(pcb).Fill(pcb.Zones())
        print("GND-Inseln angebunden: %d Vias" % added)


def prune_redundant(pcb):
    """Überflüssige Autorouter-Leiterbahnen entfernen: Freerouting legt über fest vorgegebene (gesperrte) Leitungen
    teils eine zweite Bahn (Doppelte, Rauten, z. B. U7.18 -> U8.2). Entfernt werden nur ungesperrte Stücke, deren
    beide Enden schon ohne sie verbunden sind, und danach lose Enden. Netze mit Flächen (GND, +3V3) bleiben
    unberührt. Zur Sicherheit wird die Zahl offener Verbindungen vorher und nachher verglichen."""
    zone_nets = {z.GetNetname() for z in pcb.Zones() if not z.GetIsRuleArea()}
    pcb.BuildConnectivity()
    before = pcb.GetConnectivity().GetUnconnectedCount(False)
    layers = copper_layers(pcb)
    by_net = {}
    for t in pcb.GetTracks():
        by_net.setdefault(t.GetNetname(), []).append(t)
    pads = {}
    for fp in pcb.GetFootprints():
        for pad in fp.Pads():
            pads.setdefault(pad.GetNetname(), []).append(pad)
    removed = 0

    def at_pad(pad, pt):  # Bahnende am Pad: auch wenn es nur den Rand berührt (Pad-Rechteck plus halbe Bahnbreite)
        bb = pad.GetBoundingBox()
        bb.Inflate(pcbnew.FromMM(0.15))
        return bb.Contains(pt)

    for netname, items in by_net.items():
        tracks = [t for t in items if t.GetClass() == "PCB_TRACK"]
        if netname in zone_nets or not netname or not any(not t.IsLocked() for t in tracks):
            continue
        vias = [t for t in items if t.GetClass() == "PCB_VIA"]
        parent = {}

        def find(a):
            parent.setdefault(a, a)
            while parent[a] != a:
                parent[a] = parent[parent[a]]
                a = parent[a]
            return a

        def union(a, b):
            parent[find(a)] = find(b)

        def node(pt, layer, skip=None):
            """Knoten eines Bahnendes: Pad, Via, Mitte einer anderen Bahn derselben Lage oder der Punkt selbst."""
            key = ("pt", layer, pt.x // 2000, pt.y // 2000)
            for pad in pads.get(netname, []):
                if pad.IsOnLayer(layer) and pad.HitTest(pt):  # streng: nur sicher verbundene Enden gelten als Schleife
                    union(key, ("pad", id(pad)))
            for v in vias:
                if (v.GetPosition() - pt).EuclideanNorm() <= 2000:
                    union(key, ("via", id(v)))
            return key

        def on_segment(pt, t):
            a, b = t.GetStart(), t.GetEnd()
            if pt == a or pt == b:
                return False
            return pcbnew.SEG(a, b).Distance(pt) <= 2000  # exakt auf der Mittellinie (2 µm), nicht nur im Kupfer

        def connect(t, others):
            ka, kb = node(t.GetStart(), t.GetLayer()), node(t.GetEnd(), t.GetLayer())
            for o in others:  # T-Stück: Ende liegt mitten auf einer anderen Bahn derselben Lage
                if o is t or o.GetLayer() != t.GetLayer():
                    continue
                ko = ("pt", o.GetLayer(), o.GetStart().x // 2000, o.GetStart().y // 2000)
                if on_segment(t.GetStart(), o):
                    union(ka, ko)
                if on_segment(t.GetEnd(), o):
                    union(kb, ko)
            return ka, kb

        kept = [t for t in tracks if t.IsLocked()]
        for t in kept:
            ka, kb = connect(t, kept)
            union(ka, kb)
        for t in sorted((t for t in tracks if not t.IsLocked()), key=lambda t: t.GetLength()):
            ka, kb = connect(t, kept)
            if find(ka) == find(kb):
                pcb.Remove(t)
                removed += 1
            else:
                union(ka, kb)
                for o in kept:  # schon gelegte Bahnen, deren Ende mitten auf dieser liegt
                    if o.GetLayer() == t.GetLayer():
                        for pt in (o.GetStart(), o.GetEnd()):
                            if on_segment(pt, t):
                                union(node(pt, o.GetLayer()), ka)
                kept.append(t)
        changed = True
        while changed:  # lose Enden (ungesperrt, ein Ende an nichts)
            changed = False
            for t in [t for t in kept if not t.IsLocked()]:
                for pt in (t.GetStart(), t.GetEnd()):
                    if any(pad.IsOnLayer(t.GetLayer()) and at_pad(pad, pt) for pad in pads.get(netname, [])):
                        continue
                    if any((v.GetPosition() - pt).EuclideanNorm() <= v.GetWidth(t.GetLayer()) // 2 for v in vias):
                        continue
                    if any(o is not t and o.GetLayer() == t.GetLayer()
                           and pcbnew.SEG(o.GetStart(), o.GetEnd()).Distance(pt) <= o.GetWidth() // 2 for o in kept):
                        continue
                    pcb.Remove(t)
                    kept.remove(t)
                    removed += 1
                    changed = True
                    break
    # Vias ohne Lagenwechsel (Bahnen nur auf einer Lage, kein Flächen-Netz, nicht gesperrt): unnötige Bohrung
    dead = 0
    for netname, items in by_net.items():
        if netname in zone_nets or not netname:
            continue
        tracks = [t for t in pcb.GetTracks() if t.GetClass() == "PCB_TRACK" and t.GetNetname() == netname]
        for v in [t for t in items if t.GetClass() == "PCB_VIA" and not t.IsLocked()]:
            used = {t.GetLayer() for t in tracks
                    if pcbnew.SEG(t.GetStart(), t.GetEnd()).Distance(v.GetPosition()) <= v.GetWidth(t.GetLayer()) // 2}
            if len(used) < 2:
                pcb.Remove(v)
                dead += 1
    removed += dead
    pcb.BuildConnectivity()
    after = pcb.GetConnectivity().GetUnconnectedCount(False)
    print("Überflüssige Leiterbahnen entfernt: %d (offene Verbindungen %d -> %d)" % (removed, before, after))
    return after <= before


# Kosten eines Vias für Freerouting (14.11.2026, Nutzer: "sinnlose Durchkontaktierungen", z. B. an U7 Pin 16-20).
# Freerouting 2.5: Einstellung router.scoring.via_costs (RoutingCostSettings, Standard 50); höher = der Router nimmt
# eher einen Umweg auf derselben Lage als einen Lagenwechsel.
VIA_COSTS = 150


def restrict_layer(dsn, nets, layer):
    """Netze in der DSN in eine eigene Klasse mit (use_layer ...) verschieben: Freerouting routet sie nur auf dieser
    Lage (Specctra circuit/use_layer, von Freerouting 2.5 gelesen). Breite/Abstand/Via wie kicad_default."""
    text = open(dsn, encoding="utf-8").read()
    start = text.index("    (class kicad_default ")
    end = text.index("(circuit", start)
    names = text[start:end].split()
    keep = [n for n in names[2:] if n not in nets]
    missing = [n for n in nets if n not in names[2:]]
    if missing:
        raise RuntimeError("restrict_layer: Netze nicht in kicad_default: %s" % " ".join(missing))
    head = "    (class kicad_default " + " ".join(keep) + "\n      "
    body_end = text.index("\n    )\n", end) + len("\n    )\n")
    body = text[end:body_end]
    extra = "    (class top_only " + " ".join(nets) + "\n      " + body.replace(
        "(circuit\n", "(circuit\n        (use_layer %s)\n" % layer, 1)
    text = text[:start] + head + body + extra + text[body_end:]
    open(dsn, "w", encoding="utf-8").write(text)


def route(pcb_path, workdir, freerouting, board=None, rerun=False):
    """rerun=True: Nachlauf auf der schon gerouteten Platine (vorhandene Leiterbahnen bleiben, nur Rest routen)."""
    pcb = pcbnew.LoadBoard(pcb_path)
    name = board.name if board else "board"  # je Platine eigene Dateien (--reuse-ses darf nichts vertauschen)
    dsn = os.path.join(workdir, name + ".dsn")
    ses = os.path.join(workdir, name + ".ses")
    # Sperrflächen nur für den Router (z. B. 230-V-Bereich mit fest vorgegebenen Netzleitungen), danach wieder weg
    temp = [add_keepout(pcb, r) for r in (getattr(board, "router_keepouts", []) if board else [])]
    if not pcbnew.ExportSpecctraDSN(pcb, dsn):
        raise RuntimeError("DSN-Export fehlgeschlagen")
    # Mindestabstände zwischen Netzklassen (z. B. 230 V <-> Niederspannung) kennt der KiCad-Export nicht:
    # als Specctra-Regel class_class nachtragen, damit der Router sie einhält
    # Hinweis (12.11.2026): Freerouting 2.5 zählt fest vorgegebene Leitungen und die übernommenen Node-Netze teils als
    # "offen" (auch exakt angeschlossene), beendet deshalb nie mit 0 offenen Verbindungen und überspringt seine
    # Optimierungsstufe. Node-Netze aus der DSN zu nehmen änderte daran nichts. Offene Ursache.
    rules = getattr(board, "class_clearance", {}) if board else {}
    if rules:
        text = open(dsn, encoding="utf-8").read()
        extra = "".join("    (class_class (classes %s %s) (rule (clearance %d)))\n" % (a, b, round(d * 1000))
                        for (a, b), d in rules.items())
        pos = text.rindex("    (class ")
        pos = text.index("\n    )\n", pos) + len("\n    )\n")
        text = text[:pos] + extra + text[pos:]
        open(dsn, "w", encoding="utf-8").write(text)
    top_only = list(getattr(board, "top_only_nets", [])) if board else []
    if top_only:
        restrict_layer(dsn, top_only, "F.Cu")
    cmd = [freerouting] if freerouting.endswith(".AppImage") else ["java", "-jar", freerouting]  # AppImage oder .jar
    passes = str(getattr(board, "router_passes", 40)) if board else "40"
    if REUSE_SES and os.path.exists(ses) and not rerun:
        print("%s: vorhandenes Routing %s übernommen (ohne Freerouting)" % (board.name if board else "", ses))
    else:
        with open(os.path.join(workdir, "freerouting.log"), "w") as log:  # Fortschritt mitschreiben
            # Die Fanout-Stufe von Freerouting bleibt an: ohne sie ("--router.fanout.enabled=false", Versuch 12.11.2026)
            # blieben +12V und +5V an 12 bis 20 Stellen offen. Ihre ungenutzten Stich-Vias entfernt prune_redundant().
            subprocess.run(cmd + ["-de", dsn, "-do", ses, "--router.autorouter.max_passes=" + passes,
                                  "--router.scoring.via_costs=%d" % VIA_COSTS, "--gui.enabled=false"],
                           check=True, stdout=log, stderr=subprocess.STDOUT, timeout=3600)
    if not pcbnew.ImportSpecctraSES(pcb, ses):
        raise RuntimeError("SES-Import fehlgeschlagen")
    for zone in temp:
        pcb.Remove(zone)
    if not prune_redundant(pcb):  # Sicherheitsnetz: lieber die doppelten Bahnen behalten als eine Verbindung verlieren
        print("Aufräumen verworfen (hätte Verbindungen getrennt), Routing unverändert übernommen")
        pcb = pcbnew.LoadBoard(pcb_path)
        if not pcbnew.ImportSpecctraSES(pcb, ses):
            raise RuntimeError("SES-Import fehlgeschlagen")
    return pcb


def open_nets(pcb_path, workdir, skip=()):
    """Netze mit offenen Verbindungen laut KiCad-DRC (ohne die Netze in skip, z. B. Flächen-Netze vor dem Füllen)."""
    rpt = os.path.join(workdir, "open-nets.rpt")
    cli("pcb", "drc", "--severity-error", "-o", rpt, pcb_path)
    text = open(rpt, encoding="utf-8").read()
    m = re.search(r"\*\* Found \d+ unconnected pads \*\*(.*?)\*\* Found \d+ Footprint errors", text, re.S)
    nets = set(re.findall(r"\[([^\]]+)\] ", m.group(1))) if m else set()
    return sorted(n for n in nets if n not in skip and n != "unconnected_items")


def complete_open_nets(pcb_path, board, workdir, freerouting):
    """Abschluss-Lauf (13.11.2026): Netze, die Freerouting im Hauptlauf liegen lässt (jedes Mal ein anderes, zuletzt
    ganz +5V), allein routen. Freerouting 2.5 wertet vorhandene Leiterbahnen in der DSN nicht als Verbindung und
    würde sie im Nachlauf neu verlegen. Deshalb sieht es hier nur die offenen Netze; alles übrige Kupfer wird zur
    Sperrfläche (Bahn = Rechteck auf ihrer Lage, Via = Achteck auf allen Lagen), fremde Pads verlieren ihr Netz.
    Die neuen Bahnen werden danach in die echte Platine übernommen."""
    zone_nets = {net for _, net in getattr(board, "inner_planes", [])} | {"GND"}
    zone_nets |= {netname for netname, _, _ in getattr(board, "extra_zones", [])}
    todo = open_nets(pcb_path, workdir, zone_nets)
    if not todo:
        return pcbnew.LoadBoard(pcb_path)
    print("%s: Abschluss-Lauf für offene Netze: %s" % (board.name, " ".join(todo)))
    tmp = pcbnew.LoadBoard(pcb_path)
    gap = pcbnew.FromMM(0.02)
    shapes = []  # (Lagen, Punkte)
    foreign = [t for t in tmp.GetTracks() if t.GetNetname() not in todo]
    for t in foreign:
        if t.GetClass() == "PCB_VIA":
            c, r = t.GetPosition(), t.GetWidth(pcbnew.F_Cu) // 2 + gap
            pts = [(c.x + int(r * 1.0824 * math.cos(math.pi * (2 * k + 1) / 8)),
                    c.y + int(r * 1.0824 * math.sin(math.pi * (2 * k + 1) / 8))) for k in range(8)]
            shapes.append((copper_layers(tmp), pts))
        else:
            a, b, h = t.GetStart(), t.GetEnd(), t.GetWidth() // 2 + gap
            length = math.hypot(b.x - a.x, b.y - a.y)
            ux, uy = ((b.x - a.x) / length, (b.y - a.y) / length) if length else (1.0, 0.0)
            nx, ny = -uy * h, ux * h
            ax, ay, bx, by = a.x - ux * h, a.y - uy * h, b.x + ux * h, b.y + uy * h
            shapes.append(([t.GetLayer()], [(int(ax + nx), int(ay + ny)), (int(bx + nx), int(by + ny)),
                                           (int(bx - nx), int(by - ny)), (int(ax - nx), int(ay - ny))]))
    for fp in tmp.GetFootprints():
        for pad in fp.Pads():
            if pad.GetNetname() not in todo:
                pad.SetNetCode(0)
    for layers, pts in shapes:
        keep = pcbnew.ZONE(tmp)
        lset = pcbnew.LSET()
        for layer in layers:
            lset.AddLayer(layer)
        keep.SetLayerSet(lset)
        keep.SetIsRuleArea(True)
        keep.SetDoNotAllowTracks(True)
        keep.SetDoNotAllowVias(True)
        keep.SetDoNotAllowCopperPour(False)
        keep.SetDoNotAllowPads(False)
        keep.SetDoNotAllowFootprints(False)
        outline = keep.Outline()
        outline.NewOutline()
        for x, y in pts:
            outline.Append(x, y)
        tmp.Add(keep)
    for r in getattr(board, "router_keepouts", []):
        add_keepout(tmp, r)
    for t in foreign:
        tmp.Remove(t)
    dsn = os.path.join(workdir, board.name + "-rest.dsn")
    ses = os.path.join(workdir, board.name + "-rest.ses")
    tmp_path = os.path.join(workdir, board.name + "-rest.kicad_pcb")
    pcbnew.SaveBoard(tmp_path, tmp)
    tmp = pcbnew.LoadBoard(tmp_path)
    if not pcbnew.ExportSpecctraDSN(tmp, dsn):
        raise RuntimeError("DSN-Export (Abschluss-Lauf) fehlgeschlagen")
    top_only = [n for n in getattr(board, "top_only_nets", []) if n in todo]  # Lagenvorgabe auch im Abschluss-Lauf
    if top_only:
        restrict_layer(dsn, top_only, "F.Cu")
    cmd = [freerouting] if freerouting.endswith(".AppImage") else ["java", "-jar", freerouting]
    with open(os.path.join(workdir, "freerouting-rest.log"), "w") as log:
        subprocess.run(cmd + ["-de", dsn, "-do", ses, "--router.autorouter.max_passes=30",
                              "--router.scoring.via_costs=%d" % VIA_COSTS, "--gui.enabled=false"],
                       check=True, stdout=log, stderr=subprocess.STDOUT, timeout=3600)
    if not pcbnew.ImportSpecctraSES(tmp, ses):
        raise RuntimeError("SES-Import (Abschluss-Lauf) fehlgeschlagen")
    new = [(t.GetClass(), t.GetNetname(), t.GetLayer(), t.GetStart(), t.GetEnd(), t.GetPosition(),
            t.GetWidth(pcbnew.F_Cu) if t.GetClass() == "PCB_VIA" else t.GetWidth(),
            t.GetDrill() if t.GetClass() == "PCB_VIA" else 0)
           for t in tmp.GetTracks() if t.GetNetname() in todo]
    pcb = pcbnew.LoadBoard(pcb_path)
    old = [t for t in pcb.GetTracks() if t.GetNetname() in todo and not t.IsLocked()]
    for cls, netname, layer, start, end, pos, width, drill in new:
        net = pcb.FindNet(netname)
        if cls == "PCB_VIA":
            v = pcbnew.PCB_VIA(pcb)
            v.SetPosition(pcbnew.VECTOR2I(pos.x, pos.y))
            v.SetWidth(width)
            v.SetDrill(drill)
            v.SetNet(net)
            pcb.Add(v)
        else:
            t = pcbnew.PCB_TRACK(pcb)
            t.SetStart(pcbnew.VECTOR2I(start.x, start.y))
            t.SetEnd(pcbnew.VECTOR2I(end.x, end.y))
            t.SetWidth(width)
            t.SetLayer(layer)
            t.SetNet(net)
            pcb.Add(t)
    for t in old:
        pcb.Remove(t)
    pcbnew.SaveBoard(pcb_path, pcb)
    left = open_nets(pcb_path, workdir, zone_nets)
    print("%s: Abschluss-Lauf fertig, %d Bahnen/Vias übernommen%s" % (
        board.name, len(new), "; weiter offen: " + " ".join(left) if left else ""))
    return pcbnew.LoadBoard(pcb_path)


# ---------------------------------------------------------------------------
# Fertigungsdaten
# ---------------------------------------------------------------------------
def write_project(path):
    with open(path, "w", encoding="utf-8") as f:
        # Schwache Wärmefallen nur als Warnung: wo Leiterbahnen den zweiten Steg verdrängen, reicht einer (0,5 mm);
        # SMD-Pads hängen voll an der Fläche, THT-Pads an GND zusätzlich an der Innenlage. Eine eigene DRC-Regel
        # (min_resolved_spokes) wirkte in KiCad 9 nicht.
        f.write('{\n  "board": {"design_settings": {"rule_severities": {"starved_thermal": "warning"}}},\n'
                '  "meta": {"filename": "%s", "version": 3}\n}\n' % os.path.basename(path))
    # eigene Footprints (hw/footprints/p300.pretty) im Projekt bekannt machen
    with open(os.path.join(os.path.dirname(path), "fp-lib-table"), "w", encoding="utf-8") as f:
        f.write('(fp_lib_table\n  (version 7)\n  (lib (name "p300")(type "KiCad")'
                '(uri "${KIPRJMOD}/../footprints/p300.pretty")(options "")(descr "Eigene Footprints P300"))\n)\n')


def write_bom(board, path):
    groups = {}
    for part in board.parts:
        key = (part.value, part.footprint, part.order, getattr(part, "lcsc", ""))
        groups.setdefault(key, []).append(part.ref)
    with open(path, "w", newline="", encoding="utf-8") as f:
        writer = csv.writer(f, delimiter=";")
        writer.writerow(["Qty", "References", "Value", "Footprint", "LCSC", "Part / ordering note"])
        for (value, footprint, order, lcsc), refs in sorted(groups.items(), key=lambda g: g[1][0]):
            writer.writerow([len(refs), ", ".join(refs), value, footprint, lcsc, order])
        # lose Teile ohne Footprint (z. B. Steckbrücken): nur Stückliste/MPN-Stückliste, nicht JLC-BOM/CPL
        for refs, qty, maker, part_no, lcsc, desc in getattr(board, "extra_bom", []):
            writer.writerow([qty, refs, part_no, "", lcsc, desc])
    # Stückliste im Format des Bestückers JLCPCB (nur Teile mit LCSC-Nummer), dazu je Bestückungsvariante eine
    # eigene Datei ohne die dort weggelassenen Teile (board.variants: Name -> Referenzen)
    variants = {"": set(getattr(board, "bom_base_omit", ()))}  # Grund-Stückliste ohne diese Teile (z. B. Alternativen)
    variants.update({"-" + name: set(refs) for name, refs in getattr(board, "variants", {}).items()})
    for suffix, omit in variants.items():
        jlc = path.replace("-bom.csv", "-jlc-bom%s.csv" % suffix)
        with open(jlc, "w", newline="", encoding="utf-8") as f:
            writer = csv.writer(f)
            writer.writerow(["Comment", "Designator", "Footprint", "LCSC Part #"])
            for (value, footprint, order, lcsc), refs in sorted(groups.items(), key=lambda g: g[1][0]):
                keep = [r for r in refs if r not in omit]
                if lcsc and keep:
                    writer.writerow([value, ",".join(keep), footprint.split(":")[-1], lcsc])
    # Stückliste mit Herstellerteilenummern für Bestücker, die selbst beschaffen (z. B. NextPCB, PCBWay)
    mpn = getattr(board, "mpn_by_lcsc", {})
    mpn_ref = getattr(board, "mpn_by_ref", {})  # Teile ohne LCSC-Nummer, die trotzdem bestückt werden (z. B. F1)
    with open(path.replace("-bom.csv", "-bom-mpn.csv"), "w", newline="", encoding="utf-8") as f:
        writer = csv.writer(f)
        writer.writerow(["Designator", "Qty", "Manufacturer", "MPN", "Value", "Footprint", "LCSC", "Description"])
        for (value, footprint, order, lcsc), refs in sorted(groups.items(), key=lambda g: g[1][0]):
            if not lcsc:
                eigen = [mpn_ref[r] for r in refs if r in mpn_ref]
                if eigen:
                    writer.writerow([",".join(refs), len(refs), eigen[0][0], eigen[0][1], value,
                                     footprint.split(":")[-1], "", order])
                continue  # sonst nicht bestückt bzw. nicht vom Bestücker (Löcher, Stempellöcher, gesteckte Module)
            maker, part_no = mpn.get(lcsc, ("", ""))
            writer.writerow([",".join(refs), len(refs), maker, part_no, value, footprint.split(":")[-1], lcsc, order])
        for refs, qty, maker, part_no, lcsc, desc in getattr(board, "extra_bom", []):
            writer.writerow([refs, qty, maker, part_no, "", "", lcsc, desc])


def cli(*args):
    result = subprocess.run(["kicad-cli", *args], capture_output=True, text=True)
    return result.returncode, result.stdout + result.stderr


# Drehkorrektur KiCad -> JLCPCB je Footprint (Grad, gegen den Uhrzeigersinn): JLCPCB hat für manche Gehäuse eine
# andere Nulllage. Festgestellt in der Platzierungsvorschau des Mainboards (15.11.2026, Nutzer und Screenshot):
# Wannenstecker 90° verdreht (Nase im KiCad-Footprint links, bei JLCPCB unten), Stift- und Buchsenleisten 90° (J15,
# J19, U1A/U1B), KK-Stecker 180° (Nutzer), SOIC/TSSOP/TQFP 90° (U3, U7, U8, U9: Pin-1-Punkt von JLCPCB an der
# falschen Ecke), Varistoren 180° (Nutzer). Nicht geprüft: SOT-23-Familie, Mini-Fit, Relais, Netzteil, Sensoren; die prüft der JLCPCB-Techniker
# ("Teileplatzierung bestätigen").
JLC_ROTATION = [
    (r"^IDC-Header_", -90),
    (r"^Pin(Header|Socket)_1x", -90),
    (r"^Molex_KK-254_", 180),
    (r"^(SOIC|TSSOP|TQFP)-", -90),
    (r"^RV_Disc_", 180),  # Varistoren RV1-RV3 (Nutzer, Vorschau 15.11.2026)
    (r"^JST_SH_", 180),  # J16 RTC-Batterie (Nutzer, Vorschau 15.11.2026)
    # SOT-23, -5, -6: Pin 1 bei JLCPCB am anderen Ende (Nutzer: U214 und die gleichen Regler der anderen Nodes); die
    # übrigen SOT-23 wie in den bekannten Korrekturtabellen für JLCPCB (z. B. JLCKicadTools) ebenfalls 180°
    (r"^SOT-23(-\d+)?$", 180),
]
# Abweichungen einzelner Teile (LCSC-Nummer) von der Regel ihres Gehäuses: JLCPCB hat je Teil ein eigenes Modell.
# AP2112K (SOT-23-5): mit 180° lag das Modell quer und Pin 1 an der falschen Ecke (Vorschau 15.11.2026, U6, U214),
# während LM321 im selben Gehäuse (U4) mit 180° stimmte.
JLC_ROTATION_PART = {
    "C51118": -90,  # AP2112K-3.3TRG1
}
# Versatz (mm, KiCad-Richtung: x rechts, y unten) für Teile, deren JLCPCB-Modell nicht in der Mitte der Pads sitzt.
# Maßgeblich sind die Pins in den Bohrungen (Rückansicht der Vorschau), nicht der Körper: Beim IRM-10-12 (PS1) sitzt
# der Körper des JLCPCB-Modells 3 mm weiter von den Pins weg als im KiCad-Footprint (ragt in der Vorschau über die
# Unterkante); ein Versatz von (-1,55 | -3,05) setzte den Körper richtig, schob aber die Pins neben die Bohrungen
# (Rückansicht 15.11.2026). Daher kein Versatz: die Pins treffen bei der Mitte der Pads.
JLC_OFFSET_PART = {}


def write_cpl(base, fab, name, board):
    """Bestückungsdatei (CPL) im Format von JLCPCB: nur Teile mit LCSC-Nummer. Koordinaten wie in den Gerbern
    (absolut, y nach oben). Drehwinkel wie in KiCad; JLC zeigt die Lage in der Vorschau, dort ggf. korrigieren."""
    tmp = os.path.join(fab, name + "-pos.csv")
    cli("pcb", "export", "pos", "--format", "csv", "--units", "mm", "--side", "both", "-o", tmp, base + ".kicad_pcb")
    fitted = {p.ref for p in board.parts if getattr(p, "lcsc", "")}
    with open(tmp, encoding="utf-8") as f:
        rows = list(csv.DictReader(f))
    os.remove(tmp)
    # Durchsteckteile: KiCad legt den Bezugspunkt auf Pin 1, JLCPCB setzt das Bauteil mit seiner Mitte auf Mid X/Y
    # (Vorschau 15.11.2026: Wannen-, KK- und Mini-Fit-Stecker, Relais, Netzteil um den halben Pinabstand versetzt).
    # Dort die Mitte der Pads eintragen; SMD-Footprints haben den Bezugspunkt schon in der Mitte.
    centre = {}
    turn = {}
    lcsc = {p.ref: getattr(p, "lcsc", "") for p in board.parts}
    pcb = pcbnew.LoadBoard(base + ".kicad_pcb")
    for fp in pcb.GetFootprints():
        lib_name = str(fp.GetFPID().GetLibItemName())
        for pattern, offset in JLC_ROTATION:
            if re.match(pattern, lib_name):
                turn[fp.GetReference()] = offset
                break
        if lcsc.get(fp.GetReference()) in JLC_ROTATION_PART:
            turn[fp.GetReference()] = JLC_ROTATION_PART[lcsc[fp.GetReference()]]
        if fp.GetReference() in fitted and fp.GetAttributes() & pcbnew.FP_THROUGH_HOLE and len(fp.Pads()) > 1:
            box = fp.Pads()[0].GetBoundingBox()
            for pad in fp.Pads()[1:]:
                box.Merge(pad.GetBoundingBox())
            c = box.GetCenter()
            dx, dy = JLC_OFFSET_PART.get(lcsc.get(fp.GetReference()), (0.0, 0.0))
            centre[fp.GetReference()] = ("%.6f" % (pcbnew.ToMM(c.x) + dx), "%.6f" % -(pcbnew.ToMM(c.y) + dy))
    with open(os.path.join(fab, name + "-jlc-cpl.csv"), "w", newline="", encoding="utf-8") as f:
        writer = csv.writer(f)
        writer.writerow(["Designator", "Mid X", "Mid Y", "Layer", "Rotation"])
        for r in rows:
            if r["Ref"] in fitted:
                x, y = centre.get(r["Ref"], (r["PosX"], r["PosY"]))
                rot = (float(r["Rot"]) + turn.get(r["Ref"], 0) + 180) % 360 - 180  # -180 ... < 180
                writer.writerow([r["Ref"], x + "mm", y + "mm",
                                 "Top" if r["Side"] == "top" else "Bottom", "%.6f" % rot])


def export_gerbers(base, fab, gerber, name, board=None):
    os.makedirs(gerber)
    cli("pcb", "export", "gerbers", "--layers", "F.Cu,In1.Cu,In2.Cu,B.Cu,F.SilkS,B.SilkS,F.Mask,B.Mask,F.Paste,B.Paste,Edge.Cuts"
        if getattr(board, "copper_layers", 2) == 4 else "F.Cu,B.Cu,F.SilkS,B.SilkS,F.Mask,B.Mask,F.Paste,B.Paste,Edge.Cuts",
        "--subtract-soldermask", "-o", gerber, base + ".kicad_pcb")
    cli("pcb", "export", "drill", "--format", "excellon", "--excellon-separate-th", "-o", gerber + "/",
        base + ".kicad_pcb")
    shutil.make_archive(os.path.join(fab, name + "-gerber"), "zip", gerber)


def reuse_copper(path, board, workdir):
    """Leiterbahnen und Vias aus einer früheren, gebauten Fassung übernehmen statt neu zu routen (Nutzer 11.12.2026:
    ein vollständig neues Routing wäre ein Risiko gegenüber dem erprobten Board). board.reuse_copper = Pfad der
    .kicad_pcb relativ zu hardware/ (z. B. das Archiv einer gebauten Fassung). Übernommen wird alles, was dort nicht fest vorgegeben war (feste Leitungen
    erzeugt build_pcb aus der aktuellen Beschreibung), außer den Netzen mit den Präfixen board.reuse_skip_nets und
    Bahnen, deren Ende jetzt auf einem Pad eines anderen Netzes liegt. Was danach offen ist, routet der Abschluss-Lauf."""
    old = pcbnew.LoadBoard(os.path.join(os.path.dirname(os.path.abspath(__file__)), board.reuse_copper))
    pcb = pcbnew.LoadBoard(path)
    skip = tuple(getattr(board, "reuse_skip_nets", ()))
    areas = [tuple(pcbnew.FromMM(v + ORIGIN[i % 2]) for i, v in enumerate(a)) for a in getattr(board, "reuse_drop_areas", [])]
    zone_nets = {z.GetNetname() for z in pcb.Zones() if not z.GetIsRuleArea()}

    def in_area(p):
        return any(x0 <= p.x <= x1 and y0 <= p.y <= y1 for x0, y0, x1, y1 in areas)
    for t in list(pcb.GetTracks()):  # Fanout-Stiche von build_pcb: die alte Fassung bringt ihre eigenen mit
        if not t.IsLocked() and not (skip and t.GetNetname().startswith(skip)):
            pcb.Remove(t)
    pads = [p for fp in pcb.GetFootprints() for p in fp.Pads()]

    clearance = pcbnew.FromMM(0.2)

    def pad_conflict(item, net, layers):
        """Kupfer item berührt (oder kommt näher als 0,2 mm an) ein Pad eines anderen Netzes, z. B. weil ein
        Bauteil gedreht wurde"""
        for l_ in layers:
            shape = item.GetEffectiveShape(l_)
            for p in pads:
                if p.GetNetname() != net and p.IsOnLayer(l_) and p.GetEffectiveShape(l_).Collide(shape, clearance):
                    return True
        return False
    taken = dropped = 0
    for t in old.GetTracks():
        name = t.GetNetname()
        if t.IsLocked() or not name or (skip and name.startswith(skip)):
            continue
        net = pcb.FindNet(name)
        if net is None:
            dropped += 1
            continue
        ends = [t.GetPosition()] if t.GetClass() == "PCB_VIA" else [t.GetStart(), t.GetEnd()]
        if name not in zone_nets and any(in_area(e) for e in ends):  # Bereich neu verlegt (board.reuse_drop_areas)
            dropped += 1
            continue
        layers = list(t.GetLayerSet().Seq()) if t.GetClass() == "PCB_VIA" else [t.GetLayer()]
        if pad_conflict(t, name, [l_ for l_ in layers if pcbnew.IsCopperLayer(l_)]):
            dropped += 1
            continue
        c = t.Duplicate()
        c.SetNet(net)
        pcb.Add(c)
        taken += 1
    pcbnew.SaveBoard(path, pcb)  # kein prune_redundant: die alte Fassung war schon bereinigt
    print("%s: Leiterbahnen aus %s übernommen: %d, verworfen: %d" % (board.name, board.reuse_copper, taken, dropped))


_keep_alive = []


def derive_pcb(board, path):
    """Platine aus der fertigen Platine board.derive_from ableiten (Nutzer 11.12.2026: Mainboard auch ohne die
    Sensorknoten im Panel bestellbar). Entfernt Bauteile, die board.parts nicht enthält, Leiterbahnen, Vias und Flächen
    der Netze mit den Präfixen board.derive_drop_nets sowie alles, was ganz in board.derive_cut liegt (Sperrflächen,
    Beschriftung); zeichnet Umriss und Schlitze nach board neu. Bauteile mit geänderter Lage (z. B. Passmarken auf
    gekürzten Kantenschienen) werden verschoben. Leiterbahnen der übrigen Netze bleiben unverändert."""
    src = os.path.join(os.path.dirname(os.path.abspath(__file__)), board.derive_from, board.derive_from + ".kicad_pcb")
    pcb = pcbnew.LoadBoard(src)
    parts = {p.ref: p for p in board.parts}
    drop = tuple(getattr(board, "derive_drop_nets", ()))
    cut = getattr(board, "derive_cut", [])

    removed = []  # entfernte Objekte bis zum Speichern festhalten: sonst gibt Python sie frei (Absturz in KiCad 9)

    def remove(item):
        pcb.Remove(item)
        removed.append(item)

    def inside(box):  # Koordinaten der Platine (ohne ORIGIN) wie board.derive_cut
        x0, y0 = pcbnew.ToMM(box.GetX()) - ORIGIN[0], pcbnew.ToMM(box.GetY()) - ORIGIN[1]
        x1, y1 = x0 + pcbnew.ToMM(box.GetWidth()), y0 + pcbnew.ToMM(box.GetHeight())
        return any(a <= x0 and b <= y0 and x1 <= c and y1 <= d for a, b, c, d in cut)
    for fp in list(pcb.GetFootprints()):
        p = parts.get(fp.GetReference())
        if p is None:
            remove(fp)
            continue
        pos = fp.GetPosition()
        if p.x >= 135:  # automatisch platziert (Ablage neben der Platine): Lage aus der Quelle behalten
            continue
        if abs(pcbnew.ToMM(pos.x) - ORIGIN[0] - p.x) > 0.01 or abs(pcbnew.ToMM(pos.y) - ORIGIN[1] - p.y) > 0.01:
            fp.SetPosition(mm(p.x, p.y))
    for t in list(pcb.GetTracks()):
        if drop and t.GetNetname().startswith(drop):
            remove(t)
    for z in list(pcb.Zones()):
        if (drop and z.GetNetname().startswith(drop)) or inside(z.GetBoundingBox()):
            remove(z)
    for d in list(pcb.GetDrawings()):
        if d.GetLayer() == pcbnew.Edge_Cuts or inside(d.GetBoundingBox()):
            remove(d)
    for x1, y1, x2, y2 in outline_segments(board):
        add_line(pcb, pcbnew.Edge_Cuts, x1, y1, x2, y2, 0.1)
    for x0, y0, x1, y1 in getattr(board, "slots", []):
        for a1, b1, a2, b2 in ((x0, y0, x1, y0), (x1, y0, x1, y1), (x1, y1, x0, y1), (x0, y1, x0, y0)):
            add_line(pcb, pcbnew.Edge_Cuts, a1, b1, a2, b2, 0.1)
    pcbnew.ZONE_FILLER(pcb).Fill(pcb.Zones())
    pcbnew.SaveBoard(path, pcb)
    _keep_alive.append((pcb, removed))  # nie freigeben: die entfernten Objekte hängen noch an der alten Platine
    return pcbnew.LoadBoard(path)  # frisch geladen weiterarbeiten (Python-Wrapper der alten Platine sind unsicher)


def generate(board, freerouting, workdir, note=None):
    refs = [p.ref for p in board.parts]
    dupes = sorted({r for r in refs if refs.count(r) > 1})
    if dupes:
        raise SystemExit("%s: doppelte Referenzen: %s" % (board.name, ", ".join(dupes)))
    titles = {g[0] for g in getattr(board, "groups", [])}
    missing = sorted({p.group for p in board.parts if titles and getattr(p, "group", None) and p.group not in titles})
    if missing:  # sonst fehlen die Teile still im Schaltplan
        raise SystemExit("%s: Gruppen ohne Eintrag in board.groups: %s" % (board.name, ", ".join(missing)))
    out = os.path.join(os.path.dirname(os.path.abspath(__file__)), board.name)
    fab = os.path.join(out, "fabrication")  # Ausgabe englisch benannt (Nutzer 14.11.2026), vorher fertigung/
    if os.path.isdir(os.path.join(out, "fertigung")):
        shutil.rmtree(os.path.join(out, "fertigung"))
    os.makedirs(fab, exist_ok=True)
    base = os.path.join(out, board.name)
    write_project(base + ".kicad_pro")
    rules = getattr(board, "drc_rules", "")
    if rules:  # eigene DRC-Regeln (KiCad .kicad_dru)
        with open(base + ".kicad_dru", "w", encoding="utf-8") as f:
            f.write("(version 1)\n" + rules.strip() + "\n")
    elif os.path.exists(base + ".kicad_dru"):
        os.remove(base + ".kicad_dru")
    write_schematic(board, base + ".kicad_sch")
    derived = getattr(board, "derive_from", None)
    if derived:  # Variante aus einer fertig gerouteten Platine (z. B. Mainboard ohne Sensorknoten): Kupfer identisch
        pcb = derive_pcb(board, base + ".kicad_pcb")
    else:
        build_pcb(board, base + ".kicad_pcb")
    reuse = getattr(board, "reuse_copper", None)
    if derived:
        pass
    elif reuse:  # Leiterbahnen einer früheren, gebauten Fassung übernehmen, nur den Rest routen
        reuse_copper(base + ".kicad_pcb", board, workdir)
        pcb = complete_open_nets(base + ".kicad_pcb", board, workdir, freerouting) if freerouting \
            else pcbnew.LoadBoard(base + ".kicad_pcb")
    elif freerouting:
        pcb = route(base + ".kicad_pcb", workdir, freerouting, board)
        pcbnew.SaveBoard(base + ".kicad_pcb", pcb)
        if not REUSE_SES:
            pcb = complete_open_nets(base + ".kicad_pcb", board, workdir, freerouting)
    else:
        pcb = pcbnew.LoadBoard(base + ".kicad_pcb")
        print("%s: ohne Autorouter, Leiterbahnen fehlen noch" % board.name)
    if not derived:
        widen_tracks(pcb, MIN_TRACK)
        add_ground_planes(pcb, board)
        pcbnew.SaveBoard(base + ".kicad_pcb", pcb)
    # Nachlauf: Freerouting lässt je Lauf ein paar Verbindungen offen. Mit den fertigen Leiterbahnen (und Flächen)
    # noch einmal routen, dann muss es nur den Rest finden. Höchstens zweimal.
    # Abgeschaltet (12.11.2026, RERUN = 0): Freerouting 2.5 zählt beim Nachlauf die Flächenanbindungen als offen, setzt
    # erneut Stich-Vias und legt Bahnen doppelt über vorhandene (Rauten), ohne die offene Verbindung zu schließen.
    # Offene Verbindungen stattdessen in mainboard.py fest vorgeben (fixed_tracks).
    for attempt in range(RERUN):
        if not freerouting or REUSE_SES or derived:
            break
        pcb.BuildConnectivity()
        open_count = pcb.GetConnectivity().GetUnconnectedCount(False)
        if open_count == 0:
            break
        print("%s: %d offene Verbindungen, Nachlauf %d" % (board.name, open_count, attempt + 1))
        pcb = route(base + ".kicad_pcb", workdir, freerouting, board, rerun=True)
        pcbnew.ZONE_FILLER(pcb).Fill(pcb.Zones())
        if getattr(board, "stitch_islands", False):
            stitch_islands(pcb)
        pcbnew.SaveBoard(base + ".kicad_pcb", pcb)
    check_isolation(pcb, board)
    check_texts(pcb, board)
    # Schwache Wärmefallen nur als Warnung (SMD voll angebunden, THT an GND zusätzlich über die Innenlage). Erst nach
    # dem Speichern setzen: SaveBoard schreibt die Projektdatei neu.
    pro = base + ".kicad_pro"
    if os.path.exists(pro):
        import json
        data = json.load(open(pro, encoding="utf-8"))
        data.setdefault("board", {}).setdefault("design_settings", {}).setdefault("rule_severities", {})[
            "starved_thermal"] = "warning"
        json.dump(data, open(pro, "w", encoding="utf-8"), indent=2)

    code, erc = cli("sch", "erc", "--severity-error", "--exit-code-violations", "-o",
                    os.path.join(workdir, board.name + "-erc.rpt"), base + ".kicad_sch")
    print("ERC %s: %s" % (board.name, "ok" if code == 0 else "Fehler"))
    code, drc = cli("pcb", "drc", "--severity-error", "--exit-code-violations", "--schematic-parity", "-o",
                    os.path.join(workdir, board.name + "-drc.rpt"), base + ".kicad_pcb")
    print("DRC %s: %s" % (board.name, "ok" if code == 0 else "Fehler"))

    gerber = os.path.join(fab, "gerber")
    shutil.rmtree(gerber, ignore_errors=True)
    if os.path.exists(os.path.join(fab, board.name + "-gerber.zip")):
        os.remove(os.path.join(fab, board.name + "-gerber.zip"))
    if freerouting:
        export_gerbers(base, fab, gerber, board.name, board)
    cli("sch", "export", "pdf", "-o", os.path.join(fab, board.name + "-schematic.pdf"), base + ".kicad_sch")
    cli("pcb", "export", "pdf", "--layers", "F.Cu,F.SilkS,Edge.Cuts", "--mode-single", "-o",
        os.path.join(fab, board.name + "-top.pdf"), base + ".kicad_pcb")
    cli("pcb", "export", "pdf", "--layers", "F.Fab,F.SilkS,Edge.Cuts", "--mode-single", "-o",  # Bestückungsplan
        os.path.join(fab, board.name + "-assembly.pdf"), base + ".kicad_pcb")
    cli("pcb", "export", "pdf", "--layers", "B.Cu,B.SilkS,Edge.Cuts", "--mode-single", "--mirror", "-o",
        os.path.join(fab, board.name + "-bottom.pdf"), base + ".kicad_pcb")
    write_bom(board, os.path.join(fab, board.name + "-bom.csv"))
    write_cpl(base, fab, board.name, board)
    snapshot(board, out, fab, note)


def _seg_dist(a, b, c, d):
    """Abstand zweier Strecken a-b und c-d (0 bei Schnitt)."""
    def pt(p, q, r):
        dx, dy = r[0] - q[0], r[1] - q[1]
        l2 = dx * dx + dy * dy
        t = 0 if l2 == 0 else max(0, min(1, ((p[0] - q[0]) * dx + (p[1] - q[1]) * dy) / l2))
        return math.hypot(p[0] - q[0] - t * dx, p[1] - q[1] - t * dy)

    def cross(o, p, q):
        return (p[0] - o[0]) * (q[1] - o[1]) - (p[1] - o[1]) * (q[0] - o[0])
    if (cross(a, b, c) * cross(a, b, d) < 0) and (cross(c, d, a) * cross(c, d, b) < 0):
        return 0.0
    return min(pt(a, c, d), pt(b, c, d), pt(c, a, b), pt(d, a, b))


def _rect_segs(x0, y0, x1, y1):
    pts = [(x0, y0), (x1, y0), (x1, y1), (x0, y1)]
    return [(pts[i], pts[(i + 1) % 4]) for i in range(4)]


def check_texts(pcb, board):
    """Sichtbare Texte (Bestückungsdruck oben/unten und Bestückungsplan F.Fab) müssen ganz auf der Platine liegen."""
    outline = pcbnew.SHAPE_POLY_SET()
    pcb.GetBoardPolygonOutlines(outline)
    items = [(d, "") for d in pcb.GetDrawings() if isinstance(d, pcbnew.PCB_TEXT)]
    for fp in pcb.GetFootprints():
        items += [(t, fp.GetReference()) for t in [fp.Reference(), fp.Value()] + list(fp.GraphicalItems())
                  if isinstance(t, pcbnew.PCB_TEXT)]
    bad = []
    for t, ref in items:
        if t.GetLayer() not in (pcbnew.F_SilkS, pcbnew.B_SilkS, pcbnew.F_Fab) or not t.IsVisible():
            continue
        bb = t.GetBoundingBox()
        corners = ((bb.GetLeft(), bb.GetTop()), (bb.GetRight(), bb.GetTop()),
                   (bb.GetLeft(), bb.GetBottom()), (bb.GetRight(), bb.GetBottom()))
        if not all(outline.Contains(pcbnew.VECTOR2I(int(x), int(y))) for x, y in corners):
            bad.append(("%s '%s'" % (ref or "Text", t.GetShownText(False)), t.GetLayer() == pcbnew.F_Fab))
    silk = [n for n, fab in bad if not fab]
    fab = sum(1 for _, f in bad if f)
    # F.Fab (nur Bestückungsplan, wird nicht gefertigt) nur zählen: dort liegen Werte oft über Schlitzen/Bruchkanten
    print("Texte %s: Bestückungsdruck %s%s" % (board.name, "ok" if not silk else "außerhalb der Platine: " + "; ".join(silk),
                                               ", Bestückungsplan: %d Texte ragen über den Rand" % fab if fab else ""))


def check_isolation(pcb, board):
    """Luftstrecke Netz -> Niederspannung auf F.Cu/B.Cu nachrechnen (Pads als umschließendes Rechteck, also
    eher zu knapp gerechnet; Leiterbahnen mit halber Breite; GND-Fläche als Umriss).
    Netz = Pads der mains_nets und alle Pads der mains_parts außer den dort ausgenommenen (z. B. Relaisspule),
    auch unbeschaltete (Kontakte, Kabelbaum)."""
    limit = getattr(board, "isolation_mm", None)
    if not limit:
        return
    mains_nets = set(getattr(board, "mains_nets", []))
    mains_parts = getattr(board, "mains_parts", {})
    pe_nets = set(getattr(board, "pe_nets", []))  # Schutzleiter auf der Platine (z. B. Varistoren gegen PE)
    mains, low, pe_items = [], [], []
    for fp in pcb.GetFootprints():
        ref = fp.GetReference()
        for pad in fp.Pads():
            if pad.GetAttribute() == pcbnew.PAD_ATTRIB_NPTH:
                continue
            bb = pad.GetBoundingBox()
            item = ("%s.%s" % (ref, pad.GetNumber()),
                    _rect_segs(*(pcbnew.ToMM(v) for v in (bb.GetLeft(), bb.GetTop(), bb.GetRight(), bb.GetBottom()))), 0)
            net = pad.GetNetname()
            if net in pe_nets:
                pe_items.append(item)
            elif net in mains_nets or (ref in mains_parts and pad.GetNumber() not in mains_parts[ref]):
                mains.append(item)
            elif net:
                low.append(item)
    for t in pcb.GetTracks():
        a = (pcbnew.ToMM(t.GetStart().x), pcbnew.ToMM(t.GetStart().y))
        b = (pcbnew.ToMM(t.GetEnd().x), pcbnew.ToMM(t.GetEnd().y))
        item = ("Bahn " + t.GetNetname(), [(a, b)], pcbnew.ToMM(t.GetWidth()) / 2)
        if t.GetNetname() in pe_nets:
            pe_items.append(item)
        else:
            (mains if t.GetNetname() in mains_nets else low).append(item)
    zone = getattr(board, "gnd_zone", None)
    if zone:
        pts = [(x + ORIGIN[0], y + ORIGIN[1]) for x, y in zone]
        low.append(("GND-Fläche", [(pts[i], pts[(i + 1) % len(pts)]) for i in range(len(pts))], 0))
    # Befestigungsbolzen auf Schutzleiter: Metall (Bolzen, Scheibe) als Kreis um die Bohrung, Abstand zu Netzkupfer
    pe = getattr(board, "pe_bolts", {})  # Referenz -> Radius des Metalls in mm
    pe_limit = getattr(board, "pe_clearance_mm", None)
    if pe and pe_limit:
        pe_worst = {}
        for fp in pcb.GetFootprints():
            if fp.GetReference() not in pe:
                continue
            c = (pcbnew.ToMM(fp.GetPosition().x), pcbnew.ToMM(fp.GetPosition().y))
            for mn, msegs, mw in mains:
                d = min(_seg_dist(a, b, c, c) for a, b in msegs) - mw - pe[fp.GetReference()]
                if d < pe_limit and d < pe_worst.get((mn, fp.GetReference()), 1e9):
                    pe_worst[(mn, fp.GetReference())] = d
        # Schutzleiter-Kupfer auf der Platine (Pads, Bahnen) wie Bolzenmetall: >= pe_limit zu Netzkupfer
        for pn, psegs, pw in pe_items:
            for mn, msegs, mw in mains:
                d = min(_seg_dist(a, b, c, e) for a, b in msegs for c, e in psegs) - mw - pw
                if d < pe_limit and d < pe_worst.get((mn, pn), 1e9):
                    pe_worst[(mn, pn)] = d
        if pe_worst:
            print("Schutzleiter-Bolzen %s: %d Stellen unter %.1f mm" % (board.name, len(pe_worst), pe_limit))
            for (mn, ref), d in sorted(pe_worst.items(), key=lambda kv: kv[1])[:10]:
                print("  %.2f mm  %s <-> %s" % (d, mn, ref))
        else:
            print("Schutzleiter-Bolzen %s: ok (Netz -> Bolzen >= %.1f mm)" % (board.name, pe_limit))
    worst, pair = {}, {}
    for mn, msegs, mw in mains:
        for ln, lsegs, lw in low:
            d = min(_seg_dist(a, b, c, e) for a, b in msegs for c, e in lsegs) - mw - lw
            if d < limit and d < worst.get((mn, ln), 1e9):
                worst[(mn, ln)] = d
                pair[(mn, ln)] = (msegs, lsegs)  # genau dieses Stück (Namen wie "Bahn +12V" gibt es mehrfach)
    # Stellen, zwischen denen ein Frässchlitz liegt: Die Kriechstrecke führt um den Schlitz herum, dort reicht die
    # kleinere Luftstrecke slot_isolation_mm. Prüfung über die Verbindungslinie der nächstgelegenen Punkte.
    slot_limit = getattr(board, "slot_isolation_mm", None)
    slots = [(x0 + ORIGIN[0], y0 + ORIGIN[1], x1 + ORIGIN[0], y1 + ORIGIN[1])
             for x0, y0, x1, y1 in getattr(board, "slots", [])]

    def samples(segs):
        pts = []
        for a, b in segs:
            n = max(1, int(math.hypot(b[0] - a[0], b[1] - a[1]) / 0.25))
            pts += [(a[0] + (b[0] - a[0]) * k / n, a[1] + (b[1] - a[1]) * k / n) for k in range(n + 1)]
        return pts

    def through_slot(mn, ln):
        pa, pb = samples(pair[(mn, ln)][0]), samples(pair[(mn, ln)][1])
        p, q = min(((u, v) for u in pa for v in pb), key=lambda uv: math.hypot(uv[0][0] - uv[1][0], uv[0][1] - uv[1][1]))
        return any(min(_seg_dist(p, q, c, d) for c, d in _rect_segs(*r)) == 0.0 for r in slots)

    slotted = {}
    if slot_limit and slots:
        for key, d in list(worst.items()):
            if d >= slot_limit and through_slot(*key):
                slotted[key] = worst.pop(key)
    if worst:
        print("Isolation %s: %d Stellen unter %.1f mm" % (board.name, len(worst), limit))
        for (mn, ln), d in sorted(worst.items(), key=lambda kv: kv[1])[:15]:
            print("  %.2f mm  %s <-> %s" % (d, mn, ln))
    else:
        print("Isolation %s: ok (Netz -> Niederspannung >= %.1f mm)" % (board.name, limit))
    for (mn, ln), d in sorted(slotted.items(), key=lambda kv: kv[1]):
        print("  durch Schlitz getrennt (>= %.1f mm): %.2f mm  %s <-> %s" % (slot_limit, d, mn, ln))


def snapshot(board, out, fab, note=None):
    """Stand jedes Laufs unter hw/iterationen/ ablegen (per .gitignore nicht versioniert).
    kommentar.txt: was geändert wurde (--notiz); aenderung.diff: Design-Dateien gegenüber der vorigen Iteration."""
    import difflib
    import time
    stamp = time.strftime("%Y-%m-%d_%H%M%S")
    base = os.environ.get("P300_ITERATIONS_DIR")  # development history (animation videos) is kept outside this repo
    if not base:
        return
    root = os.path.join(base, board.name)
    previous = sorted(d for d in os.listdir(root) if os.path.isdir(os.path.join(root, d))) if os.path.isdir(root) else []
    target = os.path.join(root, stamp)
    os.makedirs(target)
    for name in os.listdir(out):
        if name.endswith((".kicad_sch", ".kicad_pcb", ".kicad_pro", ".kicad_dru")) and not name.startswith("_autosave"):
            shutil.copy2(os.path.join(out, name), target)
    for name in os.listdir(fab):
        if name.endswith((".pdf", ".csv")):
            shutil.copy2(os.path.join(fab, name), target)
    for src in (os.path.join(os.path.dirname(os.path.abspath(__file__)), "boards.py"),
                os.path.join(os.path.dirname(os.path.abspath(__file__)), "mainboard.py")):
        if os.path.exists(src):
            shutil.copy2(src, target)
    if note:
        with open(os.path.join(target, "kommentar.txt"), "w") as f:
            f.write(note.strip() + "\n")
    diff = []
    for name in ("mainboard.py", "boards.py"):
        old = next((os.path.join(root, d, name) for d in reversed(previous)
                    if os.path.exists(os.path.join(root, d, name))), None)
        new = os.path.join(target, name)
        if old and os.path.exists(new):
            diff += difflib.unified_diff(open(old).readlines(), open(new).readlines(),
                                         os.path.relpath(old, root), os.path.join(stamp, name))
    if diff:
        with open(os.path.join(target, "aenderung.diff"), "w") as f:
            f.writelines(diff)
    render_png(os.path.join(out, board.name + ".kicad_pcb"), os.path.join(target, "platine.png"))
    print("Iteration gespeichert: %s" % os.path.relpath(target))


def render_png(pcb, png):
    """Platinenansicht (Kupfer oben, Bestückungsdruck, Umriss) als PNG für die Animation."""
    svg = png[:-4] + ".svg"
    cli("pcb", "export", "svg", "--layers", "Edge.Cuts,F.Cu,F.SilkS,F.Fab", "--mode-single",
        "--page-size-mode", "2", "--exclude-drawing-sheet", "-o", svg, pcb)
    if os.path.exists(svg) and shutil.which("magick"):
        subprocess.run(["magick", "-density", "150", "-background", "white", svg, "-flatten", png],
                       stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        os.remove(svg)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--freerouting", help="Pfad zu freerouting.jar (optional)")
    parser.add_argument("--workdir", default=os.environ.get("TMPDIR", "/tmp"))
    parser.add_argument("--notiz", help="Kommentar zur Iteration (landet in hw/iterationen/.../kommentar.txt)")
    parser.add_argument("--reuse-ses", action="store_true",
                        help="letztes Routing (workdir/board.ses) übernehmen statt neu zu routen; nur bei unveränderter Platzierung")
    parser.add_argument("boards", nargs="*")
    args = parser.parse_args()
    global REUSE_SES
    REUSE_SES = args.reuse_ses
    os.makedirs(args.workdir, exist_ok=True)
    for board in boards.BOARDS:
        if not args.boards or board.name in args.boards:
            generate(board, args.freerouting, args.workdir, args.notiz)


if __name__ == "__main__":
    main()
