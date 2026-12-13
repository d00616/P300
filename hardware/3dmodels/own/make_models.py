#!/usr/bin/env python3
# SPDX-License-Identifier: CERN-OHL-S-2.0
"""Simple own 3D models (VRML) of parts without a free model, from the dimensions of the datasheets. Coordinates in
footprint coordinates (mm, origin pad 1, y down); KiCad VRML: 1 unit = 0.1 inch, y up.

    python3 hardware/3dmodels/own/make_models.py
"""
import os

S = 1 / 2.54
BLACK, TIN, GLASS, CLEAR, LABEL = (0.08, 0.08, 0.08), (0.75, 0.75, 0.72), (0.85, 0.9, 0.95), (0.9, 0.95, 1.0), (0.85, 0.85, 0.8)


def box(x0, y0, z0, x1, y1, z1, color, transparency=0.0):
    cx, cy, cz = (x0 + x1) / 2, -(y0 + y1) / 2, (z0 + z1) / 2
    return ("Transform { translation %.4f %.4f %.4f children Shape { appearance Appearance { material Material {"
            " diffuseColor %.2f %.2f %.2f transparency %.2f } } geometry Box { size %.4f %.4f %.4f } } }\n"
            % (cx * S, cy * S, cz * S, *color, transparency, abs(x1 - x0) * S, abs(y1 - y0) * S, abs(z1 - z0) * S))


def cyl_x(x0, x1, y, z, r, color, transparency=0.0):
    """cylinder along x (VRML cylinders run along y: rotate 90 deg about z)"""
    return ("Transform { translation %.4f %.4f %.4f rotation 0 0 1 1.5708 children Shape { appearance Appearance {"
            " material Material { diffuseColor %.2f %.2f %.2f transparency %.2f } } geometry Cylinder { radius %.4f"
            " height %.4f } } }\n" % ((x0 + x1) / 2 * S, -y * S, z * S, *color, transparency, r * S, abs(x1 - x0) * S))


def pin(x, y, d, length, color=TIN):
    return box(x - d / 2, y - d / 2, -length, x + d / 2, y + d / 2, 0, color)


def write(name, parts):
    path = os.path.join(os.path.dirname(os.path.abspath(__file__)), name)
    with open(path, "w") as f:
        f.write("#VRML V2.0 utf8\n# %s: own simplified model (hardware/3dmodels/own/make_models.py)\n" % name)
        f.write("".join(parts))
    print(path)


# Mean Well IRM-10-xx, case 222A (datasheet IRM-10-SPEC): 45.7 x 25.4 x 21.5 mm, pins 1.0 mm, 3.5 mm long.
# Footprint Converter_ACDC_MeanWell_IRM-10-xx_THT: pad 1 at (0, 0), body x -3.6..42.1, y -11.2..14.2.
write("MeanWell_IRM-10.wrl", [
    box(-3.6, -11.2, 0.0, 42.1, 14.2, 21.5, BLACK),
    box(4.0, -6.0, 21.5, 34.5, 9.0, 21.55, LABEL),           # label on top
    pin(0, 0, 1.0, 3.5), pin(0, 10.75, 1.0, 3.5), pin(38.5, 10.75, 1.0, 3.5), pin(38.5, 2.75, 1.0, 3.5),
])

# Littelfuse 646 fuse block with 5x20 fuse and clear cover 648 (datasheet 646 Series, rev. 08/16/22): pins at 0 and
# 22.6 mm, holder max. 25.8 long, 7.5 wide, 12 high, middle of the fuse 8.8 above the board; cover 26.6 x 9 x 14.5.
write("Littelfuse_646_648_fuse.wrl", [
    box(-1.6, -3.75, 0.0, 24.2, 3.75, 4.0, BLACK),            # moulded base
    box(-0.6, -2.6, 4.0, 2.2, 2.6, 11.0, TIN),                # clips (simplified as blocks)
    box(20.4, -2.6, 4.0, 23.2, 2.6, 11.0, TIN),
    cyl_x(1.3, 21.3, 0, 8.8, 2.5, GLASS, 0.3),                # glass tube
    cyl_x(1.3, 5.8, 0, 8.8, 2.55, TIN), cyl_x(16.8, 21.3, 0, 8.8, 2.55, TIN),  # end caps
    box(-2.0, -4.5, 0.0, 24.6, 4.5, 14.5, CLEAR, 0.75),       # clear cover 648
    pin(0, 0, 1.0, 3.0), pin(22.6, 0, 1.0, 3.0),
])


def cyl_z(x, y, z0, z1, r, color, transparency=0.0):
    """cylinder along z (VRML cylinders run along y: rotate 90 deg about x)"""
    return ("Transform { translation %.4f %.4f %.4f rotation 1 0 0 1.5708 children Shape { appearance Appearance {"
            " material Material { diffuseColor %.2f %.2f %.2f transparency %.2f } } geometry Cylinder { radius %.4f"
            " height %.4f } } }\n" % (x * S, -y * S, (z0 + z1) / 2 * S, *color, transparency, r * S, abs(z1 - z0) * S))


def round_z(x, y, z0, z1, r, color, n=32):
    """round body along z as a polygon mesh (IndexedFaceSet): KiCad does not render VRML Cylinder nodes"""
    import math
    pts, faces = [], []
    for z in (z0, z1):
        for k in range(n):
            a = 2 * math.pi * k / n
            pts.append(((x + r * math.cos(a)) * S, -(y + r * math.sin(a)) * S, z * S))
    for k in range(n):
        k1 = (k + 1) % n
        faces.append((k, n + k, n + k1, k1))                       # Mantel (Normalen nach außen, y gespiegelt)
    faces.append(tuple(range(n)))                                  # Boden
    faces.append(tuple(range(2 * n - 1, n - 1, -1)))               # Deckel
    return ("Shape { appearance Appearance { material Material { diffuseColor %.2f %.2f %.2f } } geometry"
            " IndexedFaceSet { solid FALSE coord Coordinate { point [ %s ] } coordIndex [ %s ] } }\n"
            % (*color, ", ".join("%.4f %.4f %.4f" % q for q in pts),
               ", ".join(", ".join(str(i) for i in f) + ", -1" for f in faces)))


# Sensirion SDP810/SDP811 (tube connection), datasheet SDP8xx-Digital V1.1, Fig. 2: body 29 x 18 mm, 10.25 mm high
# (pins to the board), two tube ports 12.6 mm apart on the long axis, 13.5 mm long, barb diameter 5.2 mm, collar 8 mm.
# Footprint p300:Sensirion_SDP8xx_Tube: origin in the middle of the sensor, long axis along x.
GREY = (0.55, 0.57, 0.6)
write("Sensirion_SDP81x.wrl", [
    box(-14.5, -9.0, 0.0, 14.5, 9.0, 10.25, BLACK),
    round_z(-6.3, 0, 10.25, 11.0, 4.0, GREY), round_z(6.3, 0, 10.25, 11.0, 4.0, GREY),       # collars, diameter 8
    round_z(-6.3, 0, 11.0, 21.0, 2.6, GREY), round_z(6.3, 0, 11.0, 21.0, 2.6, GREY),         # barbs, diameter 5.2
    round_z(-6.3, 0, 21.0, 23.75, 1.75, GREY), round_z(6.3, 0, 21.0, 23.75, 1.75, GREY),     # tip, diameter 3.5
])
