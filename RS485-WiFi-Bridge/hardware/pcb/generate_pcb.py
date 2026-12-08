#!/usr/bin/env python3
"""
MeterBridge PCB generator - single sided board for home fabrication
(CNC 3018 with diode laser + spindle, UV solder mask).

The whole board (parts, pads, tracks, labels) is described in this file and
every manufacturing file is generated from it:

  output/gerber/      RS-274X Gerber + Excellon (FlatCAM, KiCad viewer, or a fab house)
  output/laser/       G-code + PNG + SVG for the laser: copper etch mask, solder mask
                      openings, top / bottom marking, power test
  output/cnc/         G-code for the spindle: drilling, outline cut-out, and an
                      alternative isolation-milling job
  output/preview/     PNG previews and assembly drawings
  output/board.json   geometry for the enclosure generator
  output/BOM.csv

Coordinate system: millimetres, origin = bottom-left corner of the board seen
from the COMPONENT side (top). Copper is on the BOTTOM side. Every job that is
run with the copper side facing up (etch mask, solder mask, drilling, outline)
is mirrored automatically and uses the bottom-left corner of the board as seen
from the copper side as origin.

Requirements:  pip install shapely pillow
Run:           python generate_pcb.py [--max485-pitch 40.64] [--outline-tool 2.0] ...
"""

from __future__ import annotations

import argparse
import csv
import json
import math
import os
from dataclasses import dataclass, field

from PIL import Image, ImageDraw, ImageFont
from shapely import affinity
from shapely.geometry import (GeometryCollection, LineString, MultiLineString, MultiPolygon, Point, Polygon,
                              box)
from shapely.ops import unary_union


# =============================================================================
#  Parameters
# =============================================================================
ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
ap.add_argument("--out", default=os.path.join(os.path.dirname(os.path.abspath(__file__)), "output"))
ap.add_argument("--max485-pitch", type=float, default=40.64,
                help="distance between the two 4-pin rows of the MAX485 module, mm (measure yours!)")
ap.add_argument("--buck-pitch-x", type=float, default=40.0,
                help="LM2596 module: distance between IN and OUT pad columns, mm (measure yours!)")
ap.add_argument("--buck-pitch-y", type=float, default=17.8,
                help="LM2596 module: distance between + and - pads, mm (measure yours!)")
ap.add_argument("--rev", choices=("1.1", "1.0"), default="1.1",
                help="board revision: 1.1 = JP1 wire bridge + reset button SW1; 1.0 = 0R JP1, no button")
ap.add_argument("--clearance", type=float, default=0.5, help="copper pour clearance, mm")
ap.add_argument("--px-mm", type=float, default=50.0, help="PNG resolution for the laser images (px per mm)")
ap.add_argument("--laser-spot", type=float, default=0.08, help="laser line spacing for hatching, mm")
ap.add_argument("--drill", type=float, default=1.0, help="the one drill used for every hole, mm")
ap.add_argument("--laser-feed", type=float, default=1500, help="laser feed, mm/min")
ap.add_argument("--laser-power", type=int, default=800, help="laser S value for paint ablation (0..$30)")
ap.add_argument("--mask-power", type=int, default=1000, help="laser S value for solder mask ablation")
ap.add_argument("--mark-power", type=int, default=400, help="laser S value for marking (silk)")
ap.add_argument("--mark-feed", type=float, default=800, help="laser feed for marking, mm/min")
ap.add_argument("--drill-depth", type=float, default=1.9, help="drill depth, mm (board 1.6 mm)")
ap.add_argument("--spindle", type=int, default=1000, help="spindle S value")
ap.add_argument("--outline-tool", type=float, default=2.0, help="end mill diameter for the cut-out, mm")
ap.add_argument("--outline-depth", type=float, default=1.8, help="cut-out depth, mm")
ap.add_argument("--outline-step", type=float, default=0.2, help="cut-out depth per pass, mm (small: less pull on the tape)")
ap.add_argument("--outline-feed", type=float, default=200, help="cut-out feed, mm/min")
ap.add_argument("--tab-thickness", type=float, default=0.8, help="FR4 left in each of the 4 tabs, mm")
ap.add_argument("--iso-tool", type=float, default=0.2, help="V-bit effective width for isolation milling, mm")
ap.add_argument("--iso-depth", type=float, default=0.07, help="isolation milling depth, mm")
args = ap.parse_args()
# 1.1: JP1 is a wire bridge through 2 holes, reset button SW1 (R3, R4, C2 moved for it)
# 1.0: JP1 is a 0R 1206 on the copper side, no reset button
VERSION = args.rev
REV11 = VERSION == "1.1"

OUT = args.out
for d in ("gerber", "laser", "cnc", "preview"):
    os.makedirs(os.path.join(OUT, d), exist_ok=True)

# ---- board geometry ---------------------------------------------------------
PITCH = args.max485_pitch
M1X, MY = 26.0, 31.0          # MAX485 signal header column, module centre line
M2X = round(M1X + PITCH, 3)   # MAX485 power header column
W = round(M2X + 5.36, 3)      # board width (72.0 with the default pitch)
H = 72.0                      # 46 mm main area + 26 mm for the LM2596 step-down module
CORNER_R = 2.0
BOARD_T = 1.6

SX_IN, SX_OUT, SY0 = 8.0, 10.54, 24.0   # ESP-01 socket: inner column (antenna side), outer column
SY = [round(SY0 + i * 2.54, 3) for i in range(4)]
MYP = {k: round(MY + d, 3) for k, d in (("T0", 3.81), ("T1", 1.27), ("T2", -1.27), ("T3", -3.81))}

TRACK = 0.5
POWER = 0.8
RSW = 0.6

# =============================================================================
#  Board description
# =============================================================================


@dataclass
class Pad:
    ref: str
    num: str
    net: str
    x: float
    y: float
    shape: str          # circle | rect
    w: float
    h: float
    drill: float = 0.0  # 0 = SMD
    internal: bool = False  # connected only inside the part (e.g. SOT-223 tab)

    @property
    def tht(self):
        return self.drill > 0

    def poly(self, grow=0.0):
        if self.shape == "circle":
            return Point(self.x, self.y).buffer(self.w / 2 + grow, quad_segs=16)
        return box(self.x - self.w / 2 - grow, self.y - self.h / 2 - grow, self.x + self.w / 2 + grow,
                   self.y + self.h / 2 + grow)


@dataclass
class Part:
    ref: str
    value: str
    side: str           # top (THT body on the component side) | bottom (SMD on the copper side)
    pads: list
    body: Polygon | None = None
    label: tuple | None = None   # (x, y, text) for the marking layer
    note: str = ""
    links: list = field(default_factory=list)  # pad pairs connected by the part itself (0R jumper)


parts: list[Part] = []
holes = []      # (x, y, d) non plated mounting holes


def hdr(ref, num, net, x, y, square=False):
    return Pad(ref, num, net, x, y, "rect" if square else "circle", 1.8, 1.8, 1.0)


def term(ref, num, net, x, y, square=False):
    return Pad(ref, num, net, x, y, "rect" if square else "circle", 2.6, 2.6, 1.3)


def r1206(ref, net1, net2, x, y, vertical):
    """1206 footprint centred at (x, y). Pad 1 = left / top."""
    d = 1.475
    if vertical:
        return [Pad(ref, "1", net1, x, y + d, "rect", 1.75, 1.05), Pad(ref, "2", net2, x, y - d, "rect", 1.75, 1.05)]
    return [Pad(ref, "1", net1, x - d, y, "rect", 1.05, 1.75), Pad(ref, "2", net2, x + d, y, "rect", 1.05, 1.75)]


def rbox(cx, cy, w, h):
    return box(cx - w / 2, cy - h / 2, cx + w / 2, cy + h / 2)


# ESP-01 socket (2x4 female header). Module overhangs the LEFT board edge, antenna to the left.
# Seen from the top with the antenna to the left:
#   inner column (left), bottom->top:  GND, IO2, IO0, RX
#   outer column (right), bottom->top: TX,  EN,  RST, 3V3
esp_pads = [
    hdr("U2", "GND", "GND", SX_IN, SY[0], square=True),
    hdr("U2", "IO2", "IO2", SX_IN, SY[1]),
    hdr("U2", "IO0", "IO0", SX_IN, SY[2]),
    hdr("U2", "RX", "RX", SX_IN, SY[3]),
    hdr("U2", "TX", "TX", SX_OUT, SY[0]),
    hdr("U2", "EN", "EN", SX_OUT, SY[1]),
    hdr("U2", "RST", "RST", SX_OUT, SY[2]),
    hdr("U2", "3V3", "3V3", SX_OUT, SY[3]),
]
ESP_MOD = box(SX_OUT + 1.3 - 24.8, (SY[0] + SY[3]) / 2 - 7.15, SX_OUT + 1.3, (SY[0] + SY[3]) / 2 + 7.15)
parts.append(Part("U2", "ESP-01S (socket 2x4 female)", "top", esp_pads,
                  body=rbox((SX_IN + SX_OUT) / 2, (SY[0] + SY[3]) / 2, 5.08, 10.16), note="2x4 female header 2.54 mm"))

# MAX485 module: two 1x4 female headers
max_sig = [
    hdr("M1", "RO", "RO", M1X, MYP["T0"], square=True),
    hdr("M1", "RE", "IO0", M1X, MYP["T1"]),
    hdr("M1", "DE", "IO0", M1X, MYP["T2"]),
    hdr("M1", "DI", "TX", M1X, MYP["T3"]),
]
max_pwr = [
    hdr("M2", "VCC", "5V", M2X, MYP["T0"], square=True),
    hdr("M2", "B", "B", M2X, MYP["T1"]),
    hdr("M2", "A", "A", M2X, MYP["T2"]),
    hdr("M2", "GND", "GND", M2X, MYP["T3"]),
]
MAX_MOD = box(M1X - (44.0 - PITCH) / 2, MY - 7.0, M2X + (44.0 - PITCH) / 2, MY + 7.0)
parts.append(Part("M1", "MAX485 module RO/RE/DE/DI (1x4 female)", "top", max_sig, body=rbox(M1X, MY, 2.54, 10.16)))
parts.append(Part("M2", "MAX485 module VCC/B/A/GND (1x4 female)", "top", max_pwr, body=rbox(M2X, MY, 2.54, 10.16)))

# AMS1117-3.3, SOT-223 on the copper side. Seen from the top (through the board) the pin
# order is mirrored: VIN (3) left, VOUT (2) middle, GND (1) right, tab (VOUT) above.
U1X, U1Y = 19.0, 34.65
u1 = [
    Pad("U1", "3", "5V", U1X - 2.3, U1Y, "rect", 1.5, 2.0),
    Pad("U1", "2", "3V3", U1X, U1Y, "rect", 1.5, 2.0),
    Pad("U1", "1", "GND", U1X + 2.3, U1Y, "rect", 1.5, 2.0),
    Pad("U1", "TAB", "3V3", U1X, U1Y + 6.3, "rect", 3.8, 2.0, internal=True),
]
parts.append(Part("U1", "AMS1117-3.3 (SOT-223)", "bottom", u1, body=rbox(U1X, U1Y + 3.15, 6.5, 3.5),
                  links=[(u1[1], u1[3])]))   # the tab is VOUT inside the package

C1P, C1N = (12.0, 38.2), (9.5, 38.2)
parts.append(Part("C1", "47uF 16V electrolytic (D5, P2.5)", "top", [
    Pad("C1", "+", "5V", *C1P, "rect", 1.8, 1.8, 1.0), Pad("C1", "-", "GND", *C1N, "circle", 1.8, 1.8, 1.0)],
    body=Point((C1P[0] + C1N[0]) / 2, C1P[1]).buffer(2.5)))
if REV11:   # above the 5 V track, fed from the AMS1117 tab (= VOUT), to make room for SW1
    C2P, C2N = (16.1, 42.6), (13.6, 42.6)   # 6 mm from C1: room for D6.3 caps too
else:
    C2P, C2N = (20.5, 31.62), (20.5, 29.12)
parts.append(Part("C2", "47uF 16V electrolytic (D5, P2.5)", "top", [
    Pad("C2", "+", "3V3", *C2P, "rect", 1.8, 1.8, 1.0), Pad("C2", "-", "GND", *C2N, "circle", 1.8, 1.8, 1.0)],
    body=Point((C2P[0] + C2N[0]) / 2, (C2P[1] + C2N[1]) / 2).buffer(2.5)))
parts.append(Part("C3", "100nF 1206", "bottom", r1206("C3", "GND", "3V3", 13.4, 33.095, True)))
parts.append(Part("R1", "1k 1206", "bottom", r1206("R1", "RO", "RX", 29.8, 17.775, True)))
parts.append(Part("R2", "2k 1206 (1.8k-2.2k)", "bottom", r1206("R2", "RX", "GND", 22.0, 12.725, True)))
if REV11:
    # R3 stands across the RST track (EN below, 3V3 above), so RST can run on to the reset button.
    parts.append(Part("R3", "10k 1206", "bottom", r1206("R3", "3V3", "EN", 12.3, SY[2], True)))
    parts.append(Part("R4", "10k 1206", "bottom", r1206("R4", "3V3", "RST", 17.0, 30.35, True)))
    # SW1: 6x6 mm tact switch. Legs 6.5 mm apart are joined inside the switch, the 4.5 mm direction
    # is the contact: RST legs on the RST track, GND legs above the 3V3 track.
    SWX0, SWX1, SWY0, SWY1 = 14.6, 21.1, SY[2], round(SY[2] + 4.5, 3)
    sw = [Pad("SW1", "1", "RST", SWX0, SWY0, "circle", 1.8, 1.8, 1.0),
          Pad("SW1", "2", "RST", SWX1, SWY0, "circle", 1.8, 1.8, 1.0),
          Pad("SW1", "3", "GND", SWX0, SWY1, "circle", 1.8, 1.8, 1.0),
          Pad("SW1", "4", "GND", SWX1, SWY1, "circle", 1.8, 1.8, 1.0)]
    parts.append(Part("SW1", "Tact switch 6x6 mm, 4 pins THT (reset)", "top", sw,
                      body=rbox((SWX0 + SWX1) / 2, (SWY0 + SWY1) / 2, 6.0, 6.0), links=[(sw[0], sw[1]), (sw[2], sw[3])],
                      note="any 6x6 tact switch; legs 6.5 mm apart along the long side of the footprint"))
else:
    parts.append(Part("R3", "10k 1206", "bottom", r1206("R3", "EN", "3V3", 14.375, SY[1], False)))
    parts.append(Part("R4", "10k 1206", "bottom", r1206("R4", "RST", "3V3", 14.375, SY[2], False)))
# JP1 joins the ESP-01 ground island to the main pour, hopping over the TX track.
if REV11:   # two holes, a bare wire on the component side (v1.1+)
    JPX, JPD = 19.5, 2.54
    jp = [hdr("JP1", "1", "GND", JPX, SY0 + JPD), hdr("JP1", "2", "GND", JPX, SY0 - JPD)]
    parts.append(Part("JP1", "wire bridge (bare wire, 5.08 mm, component side)", "top", jp,
                      body=rbox(JPX, SY0, 1.0, 2 * JPD - 2.4), links=[(jp[0], jp[1])],
                      note="wire over the TX track, on the component side"))
else:                    # 0R 1206 on the copper side (v1.0)
    jp = r1206("JP1", "GND", "GND", 19.5, SY0, True)
    parts.append(Part("JP1", "0R 1206 (or wire bridge)", "bottom", jp, links=[(jp[0], jp[1])]))

# Screw terminals 5.08 mm, wire entry towards the bottom board edge
TY = 5.5
JB = (round(W - 27.0, 3), round(W - 21.92, 3), round(W - 16.84, 3))
JP = (round(W - 11.5, 3), round(W - 6.42, 3))
parts.append(Part("J2", "Screw terminal 3P 5.08 (RS485 B A GND)", "top", [
    term("J2", "B", "B", JB[0], TY, True), term("J2", "A", "A", JB[1], TY), term("J2", "GND", "GND", JB[2], TY)],
    body=box(JB[0] - 2.54, TY - 4.0, JB[2] + 2.54, TY + 3.6)))
parts.append(Part("J1", "Screw terminal 2P 5.08 (GND +12V)", "top", [
    term("J1", "GND", "GND", JP[0], TY, True), term("J1", "+12V", "VIN", JP[1], TY)],
    body=box(JP[0] - 2.54, TY - 4.0, JP[1] + 2.54, TY + 3.6)))
parts.append(Part("J3", "Pin header 1x2 2.54 (debug log)", "top", [
    hdr("J3", "IO2", "IO2", 6.0, 18.0, True), hdr("J3", "GND", "GND", 8.54, 18.0)],
    body=rbox(7.27, 18.0, 5.08, 2.54)))

# LM2596 step-down module (12 V -> 5 V), mounted on 4 header pins, components up.
# Orientation on the board: IN end on the RIGHT, the "+" pads along the edge facing the board centre
# (that is the module rotated 180 deg from the usual photo with IN on the left and "+" on top).
BCX, BCY = 43.5, 59.0
BPX, BPY = args.buck_pitch_x / 2, args.buck_pitch_y / 2
BUCK_OUTP = (round(BCX - BPX, 3), round(BCY - BPY, 3))
BUCK_INP = (round(BCX + BPX, 3), round(BCY - BPY, 3))
BUCK_MOD = rbox(BCX, BCY, 43.0, 21.0)
parts.append(Part("PS1", "LM2596 step-down module, SET TO 5.0 V (4 header pins)", "top", [
    Pad("PS1", "OUT+", "5V", *BUCK_OUTP, "circle", 2.4, 2.4, 1.3),
    Pad("PS1", "IN+", "12V", *BUCK_INP, "rect", 2.4, 2.4, 1.3),
    Pad("PS1", "OUT-", "GND", BCX - BPX, BCY + BPY, "circle", 2.4, 2.4, 1.3),
    Pad("PS1", "IN-", "GND", BCX + BPX, BCY + BPY, "circle", 2.4, 2.4, 1.3),
], body=BUCK_MOD, note="adjust the trimmer to 5.0 V BEFORE soldering it in"))
XE = round(W - 2.6, 3)        # 12 V riser along the right edge
# Reverse polarity protection: any 1 A axial diode (1N4007 / 1N400x / 1N5819 / 1N5822), DO-41, 10.16 mm.
# Without a diode: solder a wire between the two holes (no protection then!).
D1A_Y, D1K_Y = 11.5, 21.66
parts.append(Part("D1", "1N4007 (or 1N5819 / 1N5822 / any 1 A diode), axial, 10.16 mm", "top", [
    Pad("D1", "A", "VIN", XE, D1A_Y, "circle", 2.4, 2.4, 1.3),
    Pad("D1", "K", "12V", XE, D1K_Y, "rect", 2.4, 2.4, 1.3),
], body=rbox(XE, (D1A_Y + D1K_Y) / 2, 2.8, 5.4), note="band (cathode) towards the LM2596 / square pad"))

holes = [(3.5, 3.5, 3.2), (3.5, H - 3.5, 3.2), (W - 3.5, H - 3.5, 3.2), (38.5, 3.5, 3.2)]
HOLE_KEEPOUT = 3.3

# ---- tracks: (net, width, points) -------------------------------------------
XA, XB = round(W - 10.5, 3), round(W - 12.0, 3)
tracks = [
    ("TX", TRACK, [(SX_OUT, SY[0]), (24.2, SY[0]), (24.2, MYP["T3"]), (M1X, MYP["T3"])]),
] + ([
    ("EN", TRACK, [(SX_OUT, SY[1]), (12.3, SY[1]), (12.3, SY[2] - 1.475)]),
    ("RST", TRACK, [(SX_OUT, SY[2]), (21.1, SY[2])]),
    ("3V3", POWER, [(SX_OUT, SY[3]), (U1X, SY[3]), (U1X, U1Y)]),
    ("3V3", POWER, [(12.3, SY[2] + 1.475), (12.3, SY[3])]),
    ("3V3", POWER, [C2P, (U1X - 1.0, C2P[1]), (U1X - 1.0, U1Y + 6.3)]),   # C2 to the AMS1117 tab
] if REV11 else [
    ("EN", TRACK, [(SX_OUT, SY[1]), (12.9, SY[1])]),
    ("RST", TRACK, [(SX_OUT, SY[2]), (12.9, SY[2])]),
    ("3V3", POWER, [(SX_OUT, SY[3]), (15.85, SY[3])]),
    ("3V3", POWER, [(15.85, SY[1]), (15.85, SY[3])]),
    ("3V3", POWER, [(15.85, SY[3]), (U1X, SY[3]), (U1X, U1Y)]),
    ("3V3", POWER, [(U1X, SY[3]), C2P]),
]) + [
    ("VIN", POWER, [(JP[1], TY), (JP[1], 9.0), (XE, 9.0), (XE, D1A_Y)]),
    ("12V", POWER, [(XE, D1K_Y), (XE, BUCK_INP[1]), BUCK_INP]),
    ("5V", POWER, [BUCK_OUTP, (BUCK_OUTP[0], 38.2)]),
    ("5V", POWER, [(M2X, MYP["T0"]), (M2X, 38.2), C1P]),
    ("5V", POWER, [(U1X - 2.3, 38.2), (U1X - 2.3, U1Y)]),
    ("A", RSW, [(M2X, MYP["T2"]), (XA, MYP["T2"]), (XA, 9.5), (JB[1], 9.5), (JB[1], TY)]),
    ("B", RSW, [(M2X, MYP["T1"]), (XB, MYP["T1"]), (XB, 11.0), (JB[0], 11.0), (JB[0], TY)]),
    ("IO0", TRACK, [(SX_IN, SY[2]), (4.3, SY[2]), (4.3, 15.5), (27.9, 15.5), (27.9, MYP["T1"]), (M1X, MYP["T1"])]),
    ("IO0", TRACK, [(27.9, MYP["T2"]), (M1X, MYP["T2"])]),
    ("RX", TRACK, [(SX_IN, SY[3]), (3.0, SY[3]), (3.0, 14.2), (29.8, 14.2), (29.8, 16.3)]),
    ("RO", TRACK, [(29.8, 19.25), (29.8, MYP["T0"]), (M1X, MYP["T0"])]),
    ("IO2", TRACK, [(SX_IN, SY[1]), (6.0, SY[1]), (6.0, 18.0)]),
]

# ---- labels -------------------------------------------------------------------
# Copper labels are etched INTO the ground pour (negative text), written as seen from the
# copper side. Coordinates below are in copper-side view (x' = W - x).
copper_text = [
    ("B", W - JB[0], 1.4, 1.5, "center"),
    ("A", W - JB[1], 1.4, 1.5, "center"),
    ("GND", W - JB[2], 1.4, 1.5, "center"),
    ("GND", W - JP[0], 1.4, 1.3, "center"),
    ("+12V", W - JP[1], 1.4, 1.3, "center"),
    ("12V -> 5V", W - 11.0, 57.0, 1.6, "center"),
    ("METERBRIDGE V" + VERSION, W - 44.85, 21.2, 1.6, "center"),
    ("RS485 - WIFI", W - 44.85, 18.0, 1.4, "center"),
    ("LOG", W - 16.0, 19.0, 1.4, "center"),
]

# Marking (laser on the bare FR4 top side), top view
mark_top = []    # (text, x, y, h, anchor)
mark_lines = []  # polylines


def add_rect_outline(g):
    xs, ys = g.exterior.coords.xy
    mark_lines.append(list(zip(xs, ys)))


# =============================================================================
#  Stroke font (simple, laser / copper friendly). Grid 4 x 6, baseline 0.
# =============================================================================
O_ = [(1, 0), (0, 1), (0, 5), (1, 6), (3, 6), (4, 5), (4, 1), (3, 0), (1, 0)]
P_ = [(0, 0), (0, 6), (3, 6), (4, 5), (4, 4), (3, 3), (0, 3)]
FONT = {
    "0": [O_, [(0.6, 1), (3.4, 5)]], "1": [[(1, 5), (2, 6), (2, 0)], [(1, 0), (3, 0)]],
    "2": [[(0, 5), (1, 6), (3, 6), (4, 5), (4, 4), (0, 0), (4, 0)]],
    "3": [[(0, 6), (4, 6), (2, 3.5), (3, 3.5), (4, 2.5), (4, 1), (3, 0), (1, 0), (0, 1)]],
    "4": [[(3, 0), (3, 6), (0, 2), (4, 2)]],
    "5": [[(4, 6), (0, 6), (0, 3.5), (3, 3.5), (4, 2.5), (4, 1), (3, 0), (0, 0)]],
    "6": [[(3, 6), (1, 6), (0, 5), (0, 1), (1, 0), (3, 0), (4, 1), (4, 2.5), (3, 3.5), (0, 3.5)]],
    "7": [[(0, 6), (4, 6), (1.5, 0)]],
    "8": [[(1, 3.5), (0, 4.5), (0, 5), (1, 6), (3, 6), (4, 5), (4, 4.5), (3, 3.5), (1, 3.5), (0, 2.5), (0, 1), (1, 0),
           (3, 0), (4, 1), (4, 2.5), (3, 3.5)]],
    "9": [[(4, 3), (1, 3), (0, 4), (0, 5), (1, 6), (3, 6), (4, 5), (4, 1), (3, 0), (1, 0)]],
    "A": [[(0, 0), (0, 4), (2, 6), (4, 4), (4, 0)], [(0, 2.5), (4, 2.5)]],
    "B": [[(0, 0), (0, 6), (3, 6), (4, 5), (4, 4), (3, 3), (0, 3)], [(3, 3), (4, 2), (4, 1), (3, 0), (0, 0)]],
    "C": [[(4, 5), (3, 6), (1, 6), (0, 5), (0, 1), (1, 0), (3, 0), (4, 1)]],
    "D": [[(0, 0), (0, 6), (2.5, 6), (4, 4.5), (4, 1.5), (2.5, 0), (0, 0)]],
    "E": [[(4, 6), (0, 6), (0, 0), (4, 0)], [(0, 3), (3, 3)]],
    "F": [[(4, 6), (0, 6), (0, 0)], [(0, 3), (3, 3)]],
    "G": [[(4, 5), (3, 6), (1, 6), (0, 5), (0, 1), (1, 0), (3, 0), (4, 1), (4, 3), (2, 3)]],
    "H": [[(0, 0), (0, 6)], [(4, 0), (4, 6)], [(0, 3), (4, 3)]],
    "I": [[(1, 6), (3, 6)], [(2, 6), (2, 0)], [(1, 0), (3, 0)]],
    "J": [[(4, 6), (4, 1), (3, 0), (1, 0), (0, 1)]],
    "K": [[(0, 0), (0, 6)], [(4, 6), (0, 2)], [(1.3, 3.3), (4, 0)]],
    "L": [[(0, 6), (0, 0), (4, 0)]],
    "M": [[(0, 0), (0, 6), (2, 3), (4, 6), (4, 0)]],
    "N": [[(0, 0), (0, 6), (4, 0), (4, 6)]],
    "O": [O_], "P": [P_], "Q": [O_, [(2.5, 1.5), (4, 0)]], "R": [P_, [(2, 3), (4, 0)]],
    "S": [[(4, 5), (3, 6), (1, 6), (0, 5), (0, 4), (1, 3), (3, 3), (4, 2), (4, 1), (3, 0), (1, 0), (0, 1)]],
    "T": [[(0, 6), (4, 6)], [(2, 6), (2, 0)]],
    "U": [[(0, 6), (0, 1), (1, 0), (3, 0), (4, 1), (4, 6)]],
    "V": [[(0, 6), (2, 0), (4, 6)]],
    "W": [[(0, 6), (1, 0), (2, 3), (3, 0), (4, 6)]],
    "X": [[(0, 0), (4, 6)], [(0, 6), (4, 0)]],
    "Y": [[(0, 6), (2, 3), (4, 6)], [(2, 3), (2, 0)]],
    "Z": [[(0, 6), (4, 6), (0, 0), (4, 0)]],
    "+": [[(0, 3), (4, 3)], [(2, 1), (2, 5)]], "-": [[(0.5, 3), (3.5, 3)]], "/": [[(0, 0), (4, 6)]],
    ".": [[(1.7, 0), (2.3, 0)]], ":": [[(2, 1), (2, 1.4)], [(2, 4), (2, 4.4)]],
    "(": [[(3, 6), (2, 5), (2, 1), (3, 0)]], ")": [[(1, 6), (2, 5), (2, 1), (1, 0)]],
    ">": [[(0, 6), (4, 3), (0, 0)]], "<": [[(4, 6), (0, 3), (4, 0)]], "=": [[(0, 2), (4, 2)], [(0, 4), (4, 4)]],
    "_": [[(0, 0), (4, 0)]], "[": [[(3, 6), (1, 6), (1, 0), (3, 0)]], "]": [[(1, 6), (3, 6), (3, 0), (1, 0)]],
    " ": [],
}


def text_width(s, h):
    return (len(s) * 6 - 2) * h / 6


def text_strokes(s, x, y, h, anchor="left"):
    u = h / 6
    wdt = text_width(s, h)
    x0 = x - (wdt / 2 if anchor == "center" else wdt if anchor == "right" else 0)
    out = []
    for i, ch in enumerate(s.upper()):
        for pl in FONT.get(ch, FONT[" "]):
            out.append([(x0 + (i * 6 + px) * u, y + py * u) for px, py in pl])
    return out


# =============================================================================
#  Geometry
# =============================================================================
def rounded_rect(x0, y0, x1, y1, r):
    return box(x0 + r, y0 + r, x1 - r, y1 - r).buffer(r, quad_segs=16)


BOARD = rounded_rect(0, 0, W, H, CORNER_R)
all_pads = [p for pt in parts for p in pt.pads]
nets = sorted({p.net for p in all_pads})


def track_poly(pts, w):
    return LineString(pts).buffer(w / 2, quad_segs=12)


net_copper = {n: [] for n in nets}
for p in all_pads:
    net_copper[p.net].append(p.poly())
for net, w, pts in tracks:
    if net not in net_copper:
        raise SystemExit(f"track on unknown net {net}")
    net_copper[net].append(track_poly(pts, w))
net_geom = {n: unary_union(g) for n, g in net_copper.items()}

# ---- ground pour --------------------------------------------------------------
CL = args.clearance
others = unary_union([g for n, g in net_geom.items() if n != "GND"])
pour = BOARD.buffer(-0.5)
pour = pour.difference(others.buffer(CL, quad_segs=12))
for hx, hy, hd in holes:
    pour = pour.difference(Point(hx, hy).buffer(HOLE_KEEPOUT, quad_segs=24))
# thermal reliefs around through-hole ground pads
for p in all_pads:
    if p.net == "GND" and p.tht:
        ring = p.poly(0.45).difference(p.poly(0.0))
        r = max(p.w, p.h)
        spokes = unary_union([box(p.x - 0.35, p.y - r, p.x + 0.35, p.y + r),
                              box(p.x - r, p.y - 0.35, p.x + r, p.y + 0.35)])
        pour = pour.difference(ring.difference(spokes))
# negative copper text
copper_text_polys = []
label_hulls = []
for s, x, y, h, anc in copper_text:
    one = []
    for pl in text_strokes(s, x, y, h, anc):
        pl = [(W - px, py) for px, py in pl]   # copper view -> top view
        one.append(LineString(pl).buffer(0.13, quad_segs=6) if len(pl) > 1 else Point(pl[0]).buffer(0.13))
    copper_text_polys += one
    label_hulls.append(unary_union(one).convex_hull.buffer(0.3))
copper_text_geom = unary_union(copper_text_polys)
label_zone = unary_union(label_hulls)
pour = pour.buffer(-0.2, quad_segs=8).buffer(0.2, quad_segs=8)   # drop slivers narrower than 0.4 mm
pour = pour.difference(copper_text_geom)                          # text after that, so letters stay crisp

gnd_full = unary_union([pour, net_geom["GND"]])
gnd_parts = list(gnd_full.geoms) if isinstance(gnd_full, MultiPolygon) else [gnd_full]
gnd_pads = [p for p in all_pads if p.net == "GND"]
# keep the pour connected to ground, plus the small islands inside letters (A, B, D, O ...)
kept = [g for g in gnd_parts if any(g.intersects(p.poly()) for p in gnd_pads)
        or (g.area < 3.0 and g.within(label_zone))]
net_geom["GND"] = unary_union(kept)
COPPER = unary_union(list(net_geom.values()))

# =============================================================================
#  Checks (DRC + connectivity)
# =============================================================================
problems = []
names = list(net_geom)
for i in range(len(names)):
    for j in range(i + 1, len(names)):
        d = net_geom[names[i]].distance(net_geom[names[j]])
        if d < 0.35:
            problems.append(f"clearance {names[i]} <-> {names[j]} = {d:.3f} mm")

for n, g in net_geom.items():
    comps = list(g.geoms) if isinstance(g, MultiPolygon) else [g]
    pads = [p for p in all_pads if p.net == n and not p.internal]
    parent = list(range(len(comps)))

    def find(a):
        while parent[a] != a:
            parent[a] = parent[parent[a]]
            a = parent[a]
        return a

    def comp_of(p):
        for k, c in enumerate(comps):
            if c.intersects(p.poly()):
                return k
        return None

    for pt in parts:
        for a, b in pt.links:
            if a.net == n:
                ka, kb = comp_of(a), comp_of(b)
                if ka is not None and kb is not None:
                    parent[find(ka)] = find(kb)
    groups = {}
    for p in pads:
        k = comp_of(p)
        groups.setdefault(None if k is None else find(k), []).append(f"{p.ref}.{p.num}")
    if len(groups) > 1:
        problems.append(f"net {n} is split: " + " | ".join(", ".join(v) for v in groups.values()))

if not COPPER.within(BOARD.buffer(-0.3)):
    problems.append("copper too close to the board edge")
for hx, hy, hd in holes:
    if COPPER.intersects(Point(hx, hy).buffer(HOLE_KEEPOUT - 0.2)):
        problems.append(f"copper inside mounting hole keep-out at {hx},{hy}")
for s_, x_, y_, h_, a_ in copper_text:
    tg = unary_union([LineString([(W - px, py) for px, py in pl]).buffer(0.13) for pl in text_strokes(s_, x_, y_, h_, a_) if len(pl) > 1])
    if tg.intersects(others.buffer(0.25)):
        problems.append(f"copper text '{s_}' touches a signal")

print(f"Board {W} x {H} mm, {len(parts)} parts, {len(all_pads)} pads, nets: {', '.join(nets)}")
if problems:
    print("PROBLEMS:")
    for p in problems:
        print("  -", p)
else:
    print("DRC + connectivity: OK")

# =============================================================================
#  Helpers for output
# =============================================================================
def polys_of(g):
    if g.is_empty:
        return []
    if isinstance(g, Polygon):
        return [g]
    if isinstance(g, (MultiPolygon, GeometryCollection)):
        out = []
        for x in g.geoms:
            out += polys_of(x)
        return out
    return []


def outer_first(g):
    """Polygons sorted so that whatever sits inside a hole of another one is drawn after it."""
    return sorted(polys_of(g), key=lambda p: -Polygon(p.exterior).area)


def lines_of(g):
    if g.is_empty:
        return []
    if isinstance(g, LineString):
        return [list(g.coords)]
    if isinstance(g, (MultiLineString, GeometryCollection)):
        out = []
        for x in g.geoms:
            out += lines_of(x)
        return out
    return []


def mirror(g):
    """top view -> copper-side view"""
    return affinity.scale(g, xfact=-1, yfact=1, origin=(W / 2, 0))


def mirror_pts(pl):
    return [(W - x, y) for x, y in pl]


def rings_of(g):
    out = []
    for p in polys_of(g):
        out.append(list(p.exterior.coords))
        out += [list(r.coords) for r in p.interiors]
    return out


# =============================================================================
#  Gerber + Excellon
# =============================================================================
def gerber_header(f, name, polarity="Positive"):
    f.write(f"G04 MeterBridge {name} v{VERSION}*\n%FSLAX46Y46*%\n%MOMM*%\n")
    f.write(f"%TF.FileFunction,{name}*%\n%TF.FilePolarity,{polarity}*%\n%ADD10C,0.100000*%\n")


def gcoord(v):
    return int(round(v * 1e6))


def gerber_regions(f, geom):
    for p in outer_first(geom):
        f.write("%LPD*%\n")
        write_ring(f, p.exterior.coords)
        for r in p.interiors:
            f.write("%LPC*%\n")
            write_ring(f, r.coords)


def write_ring(f, coords):
    coords = list(coords)
    f.write("G36*\n")
    f.write(f"X{gcoord(coords[0][0])}Y{gcoord(coords[0][1])}D02*\nG01*\n")
    for x, y in coords[1:]:
        f.write(f"X{gcoord(x)}Y{gcoord(y)}D01*\n")
    f.write("G37*\n")


with open(os.path.join(OUT, "gerber", "MeterBridge-B_Cu.gbr"), "w") as f:
    gerber_header(f, "Copper,L1,Bot")
    gerber_regions(f, COPPER)
    f.write("M02*\n")

MASK_OPEN = unary_union([p.poly(0.08) for p in all_pads])
with open(os.path.join(OUT, "gerber", "MeterBridge-B_Mask.gbr"), "w") as f:
    gerber_header(f, "Soldermask,Bot", "Negative")
    gerber_regions(f, MASK_OPEN)
    f.write("M02*\n")

with open(os.path.join(OUT, "gerber", "MeterBridge-Edge_Cuts.gbr"), "w") as f:
    gerber_header(f, "Profile,NP")
    f.write("D10*\n")
    c = list(BOARD.exterior.coords)
    f.write(f"X{gcoord(c[0][0])}Y{gcoord(c[0][1])}D02*\nG01*\n")
    for x, y in c[1:]:
        f.write(f"X{gcoord(x)}Y{gcoord(y)}D01*\n")
    f.write("M02*\n")


def excellon(path, hole_list, plated):
    sizes = sorted({d for _, _, d in hole_list})
    with open(path, "w") as f:
        f.write(f"M48\n; MeterBridge v{VERSION} {'PTH' if plated else 'NPTH'}\nMETRIC,TZ\n")
        f.write(f"; #@! TF.FileFunction,{'Plated' if plated else 'NonPlated'},1,2,{'PTH' if plated else 'NPTH'}\n")
        for i, d in enumerate(sizes, 1):
            f.write(f"T{i}C{d:.3f}\n")
        f.write("%\nG90\nG05\n")
        for i, d in enumerate(sizes, 1):
            f.write(f"T{i}\n")
            for x, y, dd in hole_list:
                if dd == d:
                    f.write(f"X{x:.3f}Y{y:.3f}\n")
        f.write("M30\n")


pth = [(p.x, p.y, p.drill) for p in all_pads if p.tht]
excellon(os.path.join(OUT, "gerber", "MeterBridge-PTH.drl"), pth, True)
excellon(os.path.join(OUT, "gerber", "MeterBridge-NPTH.drl"), holes, False)

# =============================================================================
#  Laser jobs
# =============================================================================
def hatch(geom, spacing):
    minx, miny, maxx, maxy = geom.bounds
    segs = []
    y = miny + spacing / 2
    flip = False
    while y < maxy:
        inter = geom.intersection(LineString([(minx - 1, y), (maxx + 1, y)]))
        row = [ln for ln in lines_of(inter) if len(ln) >= 2]
        row.sort(key=lambda ln: min(ln[0][0], ln[-1][0]))
        row = [[(min(l[0][0], l[-1][0]), y), (max(l[0][0], l[-1][0]), y)] for l in row]
        if flip:
            row = [[b, a] for a, b in reversed(row)]
        segs += row
        y += spacing
        flip = not flip
    return segs


def write_laser_gcode(path, title, outlines, segments, power, feed, notes=()):
    with open(path, "w") as f:
        f.write(f"; MeterBridge v{VERSION} - {title}\n")
        f.write("; GRBL 1.1 laser mode required ($32=1). Origin X0 Y0 = board corner (see README).\n")
        for n in notes:
            f.write(f"; {n}\n")
        f.write(f"; power S{power}  feed F{feed:.0f}\nG21\nG90\nM5\nG0 X0 Y0\nM4 S0\n")
        cur = None
        for pl in outlines + segments:
            if len(pl) < 2:
                continue
            x, y = pl[0]
            if cur is None or math.hypot(cur[0] - x, cur[1] - y) > 1e-3:
                f.write(f"G0 X{x:.3f} Y{y:.3f}\n")
            f.write(f"G1 X{pl[1][0]:.3f} Y{pl[1][1]:.3f} S{power} F{feed:.0f}\n")
            for px, py in pl[2:]:
                f.write(f"G1 X{px:.3f} Y{py:.3f}\n")
            cur = pl[-1]
        f.write("M5\nG0 X0 Y0\nM2\n")


ETCH = BOARD.difference(COPPER)                 # copper to remove
ETCH_CV = mirror(ETCH)
# Crosses on the board corner (X0 Y0) and on the opposite one: they survive etching and are used to find the
# origin again. They sit on the cut line and in the waste copper, so the finished board does not show them.
ZERO_MARKS = unary_union([LineString(ln).buffer(0.2, cap_style=2) for cx, cy in ((0, 0), (W, H))
                          for ln in ([(cx - 3, cy), (cx + 3, cy)], [(cx, cy - 3), (cx, cy + 3)])])
if ZERO_MARKS.intersects(mirror(COPPER)):
    problems.append("a zero mark cuts into the copper")
write_laser_gcode(os.path.join(OUT, "laser", "1b_zero_marks.gcode"), "only the zero marks (copper side up)",
                  [], hatch(ZERO_MARKS, args.laser_spot), args.laser_power, args.laser_feed,
                  ["Already included in 1_copper_etch_mask.gcode. Use it only on a board burnt without them,",
                   "before the board is moved."])
write_laser_gcode(os.path.join(OUT, "laser", "1_copper_etch_mask.gcode"), "copper etch mask (copper side up)",
                  rings_of(mirror(COPPER).intersection(BOARD)),
                  hatch(ZERO_MARKS, args.laser_spot) + hatch(ETCH_CV, args.laser_spot),
                  args.laser_power, args.laser_feed,
                  ["Burns the paint where copper must be ETCHED AWAY.",
                   "Board: copper side UP, origin = bottom-left corner of the board outline."])

MASK_CV = mirror(MASK_OPEN)
write_laser_gcode(os.path.join(OUT, "laser", "3_soldermask_open_pads.gcode"),
                  "solder mask pad openings (copper side up)", rings_of(MASK_CV), hatch(MASK_CV, args.laser_spot * 0.8),
                  args.mask_power, args.laser_feed * 0.6,
                  ["Burns the cured solder mask off the pads. Run 2-4 times, clean with IPA."])

# ---- marking (silk) ---------------------------------------------------------
# top side (component side, bare FR4): outlines + labels, top view, NOT mirrored
for pt in parts:
    if pt.side == "top" and pt.body is not None:
        add_rect_outline(pt.body)
mark_top.append(("+", C1P[0] + 2.0, C1P[1] - 0.6, 1.2, "center"))
mark_top.append(("+", C2P[0] + 2.0, C2P[1] - 0.6, 1.2, "center") if REV11 else ("+", C2P[0] - 2.4, C2P[1] - 0.6, 1.2, "center"))
mark_lines.append([(x, y) for x, y in ESP_MOD.intersection(BOARD.buffer(-0.8)).exterior.coords])
for dy in (0.0, 0.25, 0.5):   # D1 cathode band
    mark_lines.append([(XE - 1.4, (D1A_Y + D1K_Y) / 2 + 1.6 + dy), (XE + 1.4, (D1A_Y + D1K_Y) / 2 + 1.6 + dy)])
mark_lines.append([(x, y) for x, y in MAX_MOD.exterior.coords])
mark_lines += text_strokes("<- ANTENNA", 0.8, 19.6, 1.0)
for i, n in enumerate(["GND", "IO2", "IO0", "RX"]):
    mark_top.append((n, SX_IN - 1.4, SY[i] - 0.5, 1.0, "right"))
for i, n in enumerate(["TX", "EN", "RST", "3V3"]):
    mark_top.append((n, SX_OUT + 1.4, SY[i] - 0.5, 1.0, "left"))
for k, n in zip(("T0", "T1", "T2", "T3"), ("RO", "RE", "DE", "DI")):
    mark_top.append((n, M1X + 1.5, MYP[k] - 0.5, 1.0, "left"))
for k, n in zip(("T0", "T1", "T2", "T3"), ("VCC", "B", "A", "GND")):
    mark_top.append((n, M2X - 1.5, MYP[k] - 0.5, 1.0, "right"))
mark_top += [
    ("ESP-01", 0.8, 36.0, 1.2, "left"),
    ("MAX485", (M1X + M2X) / 2, MY - 0.6, 1.4, "center"),
    ("B", JB[0], TY + 4.2, 1.3, "center"), ("A", JB[1], TY + 4.2, 1.3, "center"),
    ("GND", JB[2], TY + 4.2, 1.3, "center"), ("GND", JP[0], TY + 4.2, 1.3, "center"),
    ("+12V", JP[1], TY + 4.2, 1.3, "center"),
    ("OUT+", BUCK_OUTP[0] + 2.0, BUCK_OUTP[1] + 1.8, 1.1, "left"),
    ("IN+", BUCK_INP[0] - 2.0, BUCK_INP[1] + 1.8, 1.1, "right"),
    ("OUT-", BCX - BPX + 2.0, BCY + BPY - 2.9, 1.1, "left"),
    ("IN-", BCX + BPX - 2.0, BCY + BPY - 2.9, 1.1, "right"),
    ("LM2596  SET 5.0V FIRST!", BCX, BCY - 0.6, 1.4, "center"),
    ("12V IN", JP[1] - 2.5, TY + 6.2, 1.1, "center"),
    ("D1", XE - 2.0, (D1A_Y + D1K_Y) / 2 - 0.5, 1.1, "right"),
    ("IO2", 4.6, 17.5, 1.0, "right"), ("GND", 10.0, 17.5, 1.0, "left"),
    ("C1", 10.75, 41.3, 1.0, "center"),
] + ([("C2", (C2P[0] + C2N[0]) / 2, C2P[1] + 3.0, 1.0, "center"), ("JP1", 18.3, SY0 - 0.5, 1.0, "right"),
       ("RESET", (SWX0 + SWX1) / 2, SWY1 + 1.3, 1.0, "center")] if REV11
     else [("C2", C2P[0], 26.3, 1.0, "center")]) + [
    ("METERBRIDGE V" + VERSION, 9.0, 9.5, 1.6, "left"),
    ("RS485 <-> WIFI", 9.0, 7.0, 1.2, "left"),
    ("INV [ ]   MTR [ ]", 9.0, 4.2, 1.2, "left"),
]
for t in mark_top:
    mark_lines += text_strokes(*t)

write_laser_gcode(os.path.join(OUT, "laser", "4_marking_top.gcode"), "marking on the component side (top up)",
                  mark_lines, [], args.mark_power, args.mark_feed,
                  ["Board: component side UP, origin = bottom-left corner of the board."])

# bottom side (on the cured mask), copper-side view
mark_bot_text = []
for pt in parts:
    if pt.side != "bottom":
        continue
    xs = [p.x for p in pt.pads]
    ys = [p.y for p in pt.pads]
    cx, cy = W - sum(xs) / len(xs), sum(ys) / len(ys)
    val = {"U1": "AMS1117", "C3": "100N", "R1": "1K", "R2": "2K", "R3": "10K", "R4": "10K", "JP1": "0R"}[pt.ref]
    vertical = (max(ys) - min(ys)) > (max(xs) - min(xs))
    if pt.ref == "U1":
        mark_bot_text.append(("U1 AMS1117", cx, U1Y + 7.8, 1.0, "center"))
    elif pt.ref in ("R3", "R4"):
        mark_bot_text.append((pt.ref, cx, cy - 0.4, 0.8, "center"))   # between the pads
    elif pt.ref == "C3":
        mark_bot_text.append(("C3", cx, cy - 0.4, 0.8, "center"))            # between the pads
    elif vertical:
        mark_bot_text.append((f"{pt.ref} {val}", cx + 1.3, cy - 0.5, 0.9, "left"))
    else:
        mark_bot_text.append((f"{pt.ref} {val}", cx, cy + 1.3, 0.9, "center"))
mark_bot_lines = []
for t in mark_bot_text:
    mark_bot_lines += text_strokes(*t)
_mk = unary_union([LineString(pl).buffer(0.1) for pl in mark_bot_lines if len(pl) > 1])
if _mk.intersects(mirror(MASK_OPEN)):
    problems.append("bottom marking text runs over a pad")
write_laser_gcode(os.path.join(OUT, "laser", "5_marking_bottom.gcode"), "marking on the solder mask (copper side up)",
                  mark_bot_lines, [], args.mark_power, args.mark_feed,
                  ["Optional. Board: copper side UP, origin = bottom-left corner of the board."])

# ---- laser power test --------------------------------------------------------
test = []
with open(os.path.join(OUT, "laser", "0_power_test.gcode"), "w") as f:
    f.write("; MeterBridge - laser power test: 5 x 5 squares of 4 mm, rows = feed, columns = power\n")
    f.write("; Use it on a painted scrap piece to find the lowest power that removes the paint cleanly.\n")
    f.write("G21\nG90\nM5\nM4 S0\n")
    for r, feed in enumerate((600, 1000, 1500, 2000, 2500)):
        for c, pw in enumerate((200, 400, 600, 800, 1000)):
            x0, y0 = c * 6.0, r * 6.0
            f.write(f"; feed {feed} power {pw}\n")
            for seg in hatch(box(x0, y0, x0 + 4, y0 + 4), args.laser_spot):
                f.write(f"G0 X{seg[0][0]:.3f} Y{seg[0][1]:.3f}\nG1 X{seg[1][0]:.3f} Y{seg[1][1]:.3f} S{pw} F{feed}\n")
    f.write("M5\nG0 X0 Y0\nM2\n")

# =============================================================================
#  CNC jobs (spindle)
# =============================================================================
def cnc_header(f, title, notes=()):
    f.write(f"; MeterBridge v{VERSION} - {title}\n")
    for n in notes:
        f.write(f"; {n}\n")
    f.write("G21\nG90\nG94\n")


SAFE_Z = 2.0
def spindle_start(f):
    """Z0 was just set with the tool touching the copper: lift before anything else moves."""
    f.write(f"G0 Z5\nM3 S{args.spindle}\nG4 P2\n")


# drilling: copper side up, mirrored. All holes in one file with one drill (GRBL cannot re-zero Z during an M0
# pause, and one drill avoids the tool change). Leads that do not fit are opened up by hand afterwards.
pts = sorted([(W - x, y, d) for x, y, d in pth], key=lambda p: (round(p[1] / 5), p[0]))
big = sorted({p.ref for p in all_pads if p.tht and p.drill > args.drill + 1e-6})
with open(os.path.join(OUT, "cnc", "6_drill.gcode"), "w") as f:
    cnc_header(f, f"drilling {len(pts)} holes, all with the {args.drill:.1f} mm drill (copper side up)",
               ["Origin X0 Y0 = bottom-left corner of the board outline, Z0 = copper surface.",
                f"BEFORE starting: fit the {args.drill:.1f} mm drill and set Z0 on the copper.",
                f"Designed bigger ({', '.join(big)}): open them up by hand if a lead does not fit."])
    spindle_start(f)
    for x, y, _ in pts:
        f.write(f"G0 X{x:.3f} Y{y:.3f}\nG0 Z{SAFE_Z}\nG1 Z{-args.drill_depth:.2f} F60\nG0 Z{SAFE_Z}\n")
    f.write("M5\nG0 Z15\nG0 X0 Y0\nM2\n")


def ramp_contour(f, ring, depth_list, feed, tabs=None, tab_z=None):
    """Mills a closed ring at several depths. tabs: list of shapely geometries where Z stays at tab_z."""
    ring = list(LineString(ring).segmentize(0.5).coords) if tabs else list(ring)
    f.write(f"G0 X{ring[0][0]:.3f} Y{ring[0][1]:.3f}\nG0 Z{SAFE_Z}\n")
    for z in depth_list:
        f.write(f"G1 Z{z:.3f} F80\n")
        cur = z
        for a, b in zip(ring[:-1], ring[1:]):
            want = tab_z if tabs and z < tab_z and any(LineString([a, b]).intersects(t) for t in tabs) else z
            if want != cur:
                f.write(f"G1 Z{want:.3f} F80\n")
                cur = want
            f.write(f"G1 X{b[0]:.3f} Y{b[1]:.3f} F{feed}\n")
    f.write(f"G0 Z{SAFE_Z}\n")


tool_r = args.outline_tool / 2
depths = []
z = 0.0
while z > -args.outline_depth + 1e-6:
    z = max(z - args.outline_step, -args.outline_depth)
    depths.append(round(z, 3))
with open(os.path.join(OUT, "cnc", "7_holes_and_outline.gcode"), "w") as f:
    cnc_header(f, f"mounting holes + board cut-out, end mill {args.outline_tool} mm (copper side up)",
               ["Origin X0 Y0 = bottom-left corner of the board outline, Z0 = copper surface.",
                "Four tabs keep the board in place; cut them with a knife afterwards."])
    spindle_start(f)
    for hx, hy, hd in holes:
        r = hd / 2 - tool_r
        if r > 0.05:
            ring = list(Point(W - hx, hy).buffer(r, quad_segs=16).exterior.coords)
            ramp_contour(f, ring, depths, min(200, args.outline_feed))
        else:
            f.write(f"G0 X{W - hx:.3f} Y{hy:.3f}\nG0 Z{SAFE_Z}\nG1 Z{-args.outline_depth:.2f} F60\nG0 Z{SAFE_Z}\n")
    outline = mirror(BOARD).buffer(tool_r, quad_segs=16).exterior.coords
    tab_w = 3.0 + args.outline_tool
    tabs = [box(W / 2 - tab_w / 2, -10, W / 2 + tab_w / 2, H + 10), box(-10, H / 2 - tab_w / 2, W + 10, H / 2 + tab_w / 2)]
    ramp_contour(f, outline, depths, args.outline_feed, tabs=tabs, tab_z=-(BOARD_T - args.tab_thickness))
    f.write("M5\nG0 Z15\nG0 X0 Y0\nM2\n")

# isolation milling (alternative to the laser etch mask)
with open(os.path.join(OUT, "cnc", "alt_isolation_milling.gcode"), "w") as f:
    cnc_header(f, f"ALTERNATIVE to laser+etching: isolation milling, V-bit width {args.iso_tool} mm",
               ["Copper side up, origin = bottom-left corner of the board outline, Z0 = copper surface",
                "(use a height map / autolevel, the copper must be flat within 0.05 mm)."])
    spindle_start(f)
    cv = mirror(COPPER)
    for k in range(3):
        off = args.iso_tool / 2 + k * args.iso_tool * 0.6
        for ring in rings_of(cv.buffer(off, quad_segs=8).intersection(mirror(BOARD).buffer(-0.2))):
            if len(ring) < 3:
                continue
            f.write(f"G0 Z{SAFE_Z}\nG0 X{ring[0][0]:.3f} Y{ring[0][1]:.3f}\nG1 Z{-args.iso_depth:.3f} F60\n")
            for x, y in ring[1:]:
                f.write(f"G1 X{x:.3f} Y{y:.3f} F250\n")
    for t in copper_text:   # text: just follow the strokes
        for pl in text_strokes(*t):
            f.write(f"G0 Z{SAFE_Z}\nG0 X{pl[0][0]:.3f} Y{pl[0][1]:.3f}\nG1 Z{-args.iso_depth:.3f} F60\n")
            for x, y in pl[1:]:
                f.write(f"G1 X{x:.3f} Y{y:.3f} F250\n")
    f.write(f"G0 Z{SAFE_Z}\nM5\nG0 Z15\nG0 X0 Y0\nM2\n")

# =============================================================================
#  PNG + SVG
# =============================================================================
class Canvas:
    def __init__(self, ppm, x0, y0, x1, y1, bg):
        self.ppm, self.x0, self.y1 = ppm, x0, y1
        self.w, self.h = int(round((x1 - x0) * ppm)), int(round((y1 - y0) * ppm))
        self.img = Image.new("RGB", (self.w, self.h), bg)
        self.d = ImageDraw.Draw(self.img)

    def P(self, x, y):
        return ((x - self.x0) * self.ppm, (self.y1 - y) * self.ppm)

    def mask(self, geom):
        m = Image.new("L", (self.w, self.h), 0)
        md = ImageDraw.Draw(m)
        for p in outer_first(geom):
            md.polygon([self.P(x, y) for x, y in p.exterior.coords], fill=255)
            for r in p.interiors:
                md.polygon([self.P(x, y) for x, y in r.coords], fill=0)
        return m

    def fill(self, geom, color):
        self.img.paste(color, (0, 0), self.mask(geom))

    def line(self, pl, color, width_mm):
        self.d.line([self.P(x, y) for x, y in pl], fill=color, width=max(1, int(round(width_mm * self.ppm))),
                    joint="curve")

    def text(self, x, y, s, size_mm, color, anchor="mm"):
        font = ImageFont.load_default(size=max(8, int(size_mm * self.ppm)))
        self.d.text(self.P(x, y), s, fill=color, font=font, anchor=anchor)

    def save(self, path, dpi=None):
        self.img.save(path, dpi=(dpi, dpi) if dpi else None)


DPI = args.px_mm * 25.4

# laser images (1:1, black = laser ON), copper side views mirrored
img = Canvas(args.px_mm, 0, 0, W, H, (255, 255, 255))
img.fill(ETCH_CV, (0, 0, 0))
img.save(os.path.join(OUT, "laser", "1_copper_etch_mask.png"), DPI)
img = Canvas(args.px_mm, 0, 0, W, H, (255, 255, 255))
img.fill(MASK_CV, (0, 0, 0))
img.save(os.path.join(OUT, "laser", "3_soldermask_open_pads.png"), DPI)
img = Canvas(args.px_mm, 0, 0, W, H, (255, 255, 255))
for pl in mark_lines:
    img.line(pl, (0, 0, 0), 0.12)
img.save(os.path.join(OUT, "laser", "4_marking_top.png"), DPI)
img = Canvas(args.px_mm, 0, 0, W, H, (255, 255, 255))
for pl in mark_bot_lines:
    img.line(pl, (0, 0, 0), 0.12)
img.save(os.path.join(OUT, "laser", "5_marking_bottom.png"), DPI)
# printable photomask for the solder mask (alternative to laser ablation): pads opaque.
# Printed as is and laid TONER SIDE DOWN on the copper, it reads correctly -> top view here.
img = Canvas(args.px_mm, -3, -3, W + 3, H + 3, (255, 255, 255))
img.fill(MASK_OPEN, (0, 0, 0))
img.line(list(BOARD.exterior.coords), (0, 0, 0), 0.1)
img.save(os.path.join(OUT, "laser", "alt_soldermask_photomask_print.png"), DPI)


def svg_write(path, layers, mirror_view):
    with open(path, "w") as f:
        f.write(f'<svg xmlns="http://www.w3.org/2000/svg" width="{W}mm" height="{H}mm" viewBox="0 0 {W} {H}">\n')
        for geom, kind, color in layers:
            if kind == "fill":
                d = ""
                for ring in rings_of(geom):
                    d += "M" + " L".join(f"{x:.3f},{H - y:.3f}" for x, y in ring) + " Z "
                f.write(f'<path d="{d}" fill="{color}" fill-rule="evenodd" stroke="none"/>\n')
            else:
                for pl in geom:
                    pts = " ".join(f"{x:.3f},{H - y:.3f}" for x, y in pl)
                    f.write(f'<polyline points="{pts}" fill="none" stroke="{color}" stroke-width="0.1"/>\n')
        f.write("</svg>\n")


svg_write(os.path.join(OUT, "laser", "1_copper_etch_mask.svg"), [(ETCH_CV, "fill", "black")], True)
svg_write(os.path.join(OUT, "laser", "3_soldermask_open_pads.svg"), [(MASK_CV, "fill", "black")], True)
svg_write(os.path.join(OUT, "laser", "4_marking_top.svg"), [(mark_lines, "line", "black")], False)
svg_write(os.path.join(OUT, "laser", "5_marking_bottom.svg"), [(mark_bot_lines, "line", "black")], True)

# ---- previews ----------------------------------------------------------------
PPM = 20
FR4, CU, MASK, SILK = (196, 170, 110), (205, 127, 50), (30, 110, 60), (250, 250, 250)


def preview_copper_side():
    c = Canvas(PPM, -2, -2, W + 2, H + 2, (40, 40, 40))
    c.fill(mirror(BOARD), FR4)
    c.fill(mirror(COPPER), CU)
    for x, y, d in pth:
        c.fill(Point(W - x, y).buffer(d / 2), (40, 40, 40))
    for x, y, d in holes:
        c.fill(Point(W - x, y).buffer(d / 2), (40, 40, 40))
    c.text(W / 2, H + 1.0, "COPPER SIDE (as you see it when etching / soldering)", 1.2, (255, 255, 255))
    return c


def preview_bottom_assembly():
    c = Canvas(PPM, -2, -2, W + 2, H + 3, (40, 40, 40))
    c.fill(mirror(BOARD), MASK)
    c.fill(mirror(MASK_OPEN.intersection(COPPER)), (230, 200, 120))
    for x, y, d in pth:
        c.fill(Point(W - x, y).buffer(d / 2), (40, 40, 40))
    for x, y, d in holes:
        c.fill(Point(W - x, y).buffer(d / 2), (40, 40, 40))
    for pt in parts:
        if pt.side == "bottom":
            for p in pt.pads:
                c.fill(mirror(p.poly()), (230, 230, 230))
            if pt.body is not None:
                c.fill(mirror(pt.body), (20, 20, 20))
    for pl in mark_bot_lines:
        c.line(pl, SILK, 0.15)
    c.text(W / 2, H + 1.4, "SOLDER SIDE: SMD parts (copper side view)", 1.2, (255, 255, 255))
    return c


def preview_top_assembly():
    c = Canvas(PPM, -16, -2, W + 2, H + 3, (40, 40, 40))
    c.fill(BOARD, FR4)
    c.fill(COPPER, (180, 150, 95))  # copper seen through the board
    for x, y, d in pth:
        c.fill(Point(x, y).buffer(d / 2 + 0.3), (230, 200, 120))
        c.fill(Point(x, y).buffer(d / 2), (40, 40, 40))
    for x, y, d in holes:
        c.fill(Point(x, y).buffer(d / 2), (40, 40, 40))
    for pl in mark_lines:
        c.line(pl, (60, 30, 10), 0.15)
    # module footprints (where the plugged-in modules end up)
    c.line(list(ESP_MOD.exterior.coords), (90, 160, 255), 0.25)
    c.text(ESP_MOD.bounds[0] + 6, ESP_MOD.centroid.y, "ESP-01\n(antenna)", 1.2, (90, 160, 255))
    c.line(list(MAX_MOD.exterior.coords), (90, 160, 255), 0.25)
    c.text(W / 2, H + 1.4, "COMPONENT SIDE (top view)", 1.2, (255, 255, 255))
    return c


preview_copper_side().save(os.path.join(OUT, "preview", "copper_side.png"))
preview_bottom_assembly().save(os.path.join(OUT, "preview", "assembly_bottom_smd.png"))
preview_top_assembly().save(os.path.join(OUT, "preview", "assembly_top.png"))

# net-coloured debug view (top view through the board)
cv = Canvas(PPM, -2, -2, W + 2, H + 2, (30, 30, 30))
cv.fill(BOARD, (60, 60, 60))
palette = [(230, 80, 80), (80, 200, 80), (90, 140, 255), (240, 200, 60), (200, 100, 240), (60, 220, 220),
           (250, 140, 40), (255, 120, 180), (160, 220, 120), (140, 140, 255), (220, 220, 220), (120, 90, 60)]
for i, n in enumerate(sorted(net_geom)):
    col = (110, 110, 110) if n == "GND" else palette[i % len(palette)]
    cv.fill(net_geom[n], col)
for p in all_pads:
    cv.text(p.x, p.y, p.num if len(p.num) <= 3 else p.num[:3], 0.7, (0, 0, 0))
cv.save(os.path.join(OUT, "preview", "nets_top_view.png"))

# =============================================================================
#  1:1 paper template (A4, 300 dpi) to check holes and module positions
# =============================================================================
os.makedirs(os.path.join(OUT, "print"), exist_ok=True)
PDPI = 300
PPMM = PDPI / 25.4


def print_view(copper_side):
    c = Canvas(PPMM, -16, -2, W + 2, H + 2, (255, 255, 255))
    tf = mirror if copper_side else (lambda g: g)
    if copper_side:
        c.fill(mirror(COPPER), (215, 215, 215))
    else:
        for g in (ESP_MOD, MAX_MOD, BUCK_MOD):
            c.line(list(g.exterior.coords), (150, 150, 150), 0.2)
        for pl in mark_lines:
            c.line(pl, (0, 0, 0), 0.12)
    c.line(list(tf(BOARD).exterior.coords), (0, 0, 0), 0.25)
    for p in all_pads:
        g = tf(Point(p.x, p.y))
        if p.tht:
            c.line(list(tf(p.poly()).exterior.coords), (90, 90, 90), 0.1)
            c.fill(g.buffer(p.drill / 2), (0, 0, 0))
            c.fill(g.buffer(0.15), (255, 255, 255))     # centre mark for the drill / pin
        elif copper_side:
            c.line(list(mirror(p.poly()).exterior.coords), (0, 0, 0), 0.1)
    for hx, hy, hd in holes:
        g = tf(Point(hx, hy))
        c.fill(g.buffer(hd / 2), (0, 0, 0))
        c.fill(g.buffer(0.2), (255, 255, 255))
    return c.img


page = Image.new("RGB", (int(210 * PPMM), int(297 * PPMM)), (255, 255, 255))
pd = ImageDraw.Draw(page)
fnt = ImageFont.load_default(size=int(3.2 * PPMM))
fsm = ImageFont.load_default(size=int(2.4 * PPMM))
mm = lambda v: int(round(v * PPMM))
pd.text((mm(15), mm(8)), f"MeterBridge v{VERSION} - 1:1 fit check template ({W:g} x {H:g} mm)", fill=(0, 0, 0), font=fnt)
pd.text((mm(15), mm(14)), "Print at 100 % / ACTUAL SIZE (no 'fit to page'). The square below must measure exactly 20 mm.",
        fill=(0, 0, 0), font=fsm)
top = print_view(False)
page.paste(top, (mm(15), mm(22)))
pd.text((mm(15) + mm(18), mm(22) + top.height + mm(1)), "COMPONENT SIDE (top) - put the modules on it",
        fill=(0, 0, 0), font=fsm)
y2 = mm(22) + top.height + mm(9)
bot = print_view(True)
page.paste(bot, (mm(15), y2))
pd.text((mm(15) + mm(18), y2 + bot.height + mm(1)), "COPPER SIDE (mirrored) - as you see it when etching / soldering",
        fill=(0, 0, 0), font=fsm)
# scale check: 20 mm square + 100 mm ruler
sx, sy = mm(160), mm(22)
pd.rectangle([sx, sy, sx + mm(20), sy + mm(20)], outline=(0, 0, 0), width=3)
pd.text((sx, sy + mm(21)), "20 x 20 mm", fill=(0, 0, 0), font=fsm)
rx, ry = mm(100), y2 + bot.height + mm(10)
pd.line([rx, ry, rx + mm(100), ry], fill=(0, 0, 0), width=3)
for i in range(101):
    h = mm(4) if i % 10 == 0 else mm(2.5) if i % 5 == 0 else mm(1.5)
    pd.line([rx + mm(i), ry, rx + mm(i), ry - h], fill=(0, 0, 0), width=2)
    if i % 10 == 0:
        pd.text((rx + mm(i), ry + mm(1)), str(i), fill=(0, 0, 0), font=fsm, anchor="mt")
pd.text((rx - mm(85), ry - mm(3)), "ruler 0..100 mm  ->", fill=(0, 0, 0), font=fsm)
page.save(os.path.join(OUT, "print", "fit_check_1to1_A4.pdf"), resolution=PDPI)
page.save(os.path.join(OUT, "print", "fit_check_1to1_A4.png"), dpi=(PDPI, PDPI))

# ---- solder mask photomask film, A4, 4 copies (print on transparency, laser printer) ----
# Pads black (they stay uncured under the UV lamp and wash off), everything else clear.
# Top view: printed as is and laid TONER SIDE DOWN on the copper it lines up with the board.
# The zero crosses sit on the crosses etched at the board corners, for alignment.
def photomask_view():
    c = Canvas(PPMM, -5, -5, W + 5, H + 5, (255, 255, 255))
    c.fill(MASK_OPEN, (0, 0, 0))
    c.line(list(BOARD.exterior.coords), (0, 0, 0), 0.1)
    for cx, cy in ((W, 0), (0, H)):            # the copper-side crosses at (0,0) and (W,H), seen from the top
        c.line([(cx - 3, cy), (cx + 3, cy)], (0, 0, 0), 0.15)
        c.line([(cx, cy - 3), (cx, cy + 3)], (0, 0, 0), 0.15)
    return c.img


page = Image.new("RGB", (int(210 * PPMM), int(297 * PPMM)), (255, 255, 255))
pd = ImageDraw.Draw(page)
pd.text((mm(15), mm(8)), f"MeterBridge v{VERSION} - solder mask film (pads black = not exposed), 4 copies",
        fill=(0, 0, 0), font=fnt)
pd.text((mm(15), mm(14)), "Print at 100 % / ACTUAL SIZE on transparency, darkest toner. Put it TONER SIDE DOWN "
        "on the wet mask: then this text reads mirrored.", fill=(0, 0, 0), font=fsm)
pm = photomask_view()
for i in range(4):
    ox, oy = mm(15) + (i % 2) * (pm.width + mm(8)), mm(24) + (i // 2) * (pm.height + mm(12))
    page.paste(pm, (ox, oy))
    pd.text((ox + mm(5), oy + pm.height + mm(1)), f"copy {i + 1} - TONER SIDE TO THE COPPER", fill=(0, 0, 0), font=fsm)
sx, sy = mm(15), mm(24) + 2 * (pm.height + mm(12))
pd.rectangle([sx, sy, sx + mm(20), sy + mm(20)], outline=(0, 0, 0), width=3)
pd.text((sx + mm(23), sy + mm(8)), "this square must measure exactly 20 x 20 mm", fill=(0, 0, 0), font=fsm)
page.save(os.path.join(OUT, "print", "soldermask_film_A4.pdf"), resolution=PDPI)

# =============================================================================
#  BOM + board.json
# =============================================================================
with open(os.path.join(OUT, "BOM.csv"), "w", newline="") as f:
    wr = csv.writer(f)
    wr.writerow(["Ref", "Value / part", "Side", "Note"])
    for pt in parts:
        wr.writerow([pt.ref, pt.value, "component side (THT)" if pt.side == "top" else "copper side (SMD)", pt.note])
    wr.writerow(["H1-H4", "M3 screw 6 mm (self-tapping into the enclosure)", "", "4 pcs"])

board_json = {
    "version": VERSION, "width": W, "height": H, "thickness": BOARD_T, "corner_radius": CORNER_R,
    "holes": [{"x": x, "y": y, "d": d} for x, y, d in holes],
    "esp_module": dict(zip(("x0", "y0", "x1", "y1"), ESP_MOD.bounds)),
    "max_module": dict(zip(("x0", "y0", "x1", "y1"), MAX_MOD.bounds)),
    "esp_socket": dict(zip(("x0", "y0", "x1", "y1"), parts[0].body.bounds)),
    "terminals": [dict(ref=pt.ref, **dict(zip(("x0", "y0", "x1", "y1"), pt.body.bounds)))
                  for pt in parts if pt.ref in ("J1", "J2")],
    "caps": [dict(ref=pt.ref, x=pt.body.centroid.x, y=pt.body.centroid.y, d=5.0) for pt in parts if pt.ref in ("C1", "C2")],
    "buck_module": dict(zip(("x0", "y0", "x1", "y1"), BUCK_MOD.bounds)),
    "pth": [{"x": p.x, "y": p.y, "d": p.drill, "ref": p.ref, "pin": p.num} for p in all_pads if p.tht],
    "log_header": dict(zip(("x0", "y0", "x1", "y1"), [pt for pt in parts if pt.ref == "J3"][0].body.bounds)),
}
if REV11:
    board_json["reset_button"] = dict(x=(SWX0 + SWX1) / 2, y=(SWY0 + SWY1) / 2)
with open(os.path.join(OUT, "board.json"), "w") as f:
    json.dump(board_json, f, indent=2)

print(f"Written to {OUT}")
if problems:
    raise SystemExit(1)
