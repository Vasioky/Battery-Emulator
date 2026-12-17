#!/usr/bin/env python3
"""
SSR-Driver-4CH PCB generator - 4 channel driver for DC-DC solid state relays (SSR-xxDD),
3.3 V logic in (ESP32 / LilyGO T-CAN485), 12 V on the SSR inputs.

Single sided, through-hole parts only, made on a CNC 3018 by ISOLATION MILLING (V-bit),
then drilling and cutting out with the spindle.

One channel:
    +12V ---------------- J(out) pin "+"  -> SSR input (+), terminal 3
                          J(out) pin "-"  -> SSR input (-), terminal 4
                                |
                                C
    IN --[R 1k]--+------------- B   Q 2N2222 / PN2222A (TO-92, E-B-C)
                 |              E
              [R 10k]           |
                 |              |
    GND ---------+--------------+

  output/cnc/       1_isolation.gcode, 2_drill.gcode, 3_holes_and_outline.gcode
  output/gerber/    RS-274X + Excellon (FlatCAM, KiCad viewer, or a fab house)
  output/laser/     optional marking of the component side
  output/preview/   PNG previews
  output/print/     1:1 template (A4 PDF) to check the parts before milling
  output/BOM.csv

Coordinate system: millimetres, origin = bottom-left corner of the board seen from the
COMPONENT side (top). Copper is on the BOTTOM. Every CNC job runs with the copper side up,
so it is mirrored and its origin is the bottom-left corner of the board seen from the copper side.

Requirements:  pip install shapely pillow
Run:           python generate_pcb.py [--iso-tool 0.2] [--iso-depth 0.08] ...
"""

from __future__ import annotations

import argparse
import csv
import math
import os
from dataclasses import dataclass

from PIL import Image, ImageDraw, ImageFont
from shapely import affinity
from shapely.geometry import GeometryCollection, LineString, MultiLineString, MultiPolygon, Point, Polygon, box
from shapely.ops import unary_union

VERSION = "1.1"
NAME = "SSR-Driver-4CH"

ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
ap.add_argument("--out", default=os.path.join(os.path.dirname(os.path.abspath(__file__)), "output"))
ap.add_argument("--clearance", type=float, default=0.6, help="gap between copper of different nets, mm")
ap.add_argument("--iso-tool", type=float, default=0.2, help="V-bit cutting width at --iso-depth, mm")
ap.add_argument("--iso-depth", type=float, default=0.08, help="isolation milling depth, mm")
ap.add_argument("--iso-step", type=float, default=0.0,
                help="cut the isolation in steps of this depth (0 = all at once), mm")
ap.add_argument("--nohm-depth", type=float, default=0.15,
                help="depth of 1_isolation_no_heightmap.gcode (Z0 set once, no height map), mm")
ap.add_argument("--nohm-step", type=float, default=0.05,
                help="depth step of 1_isolation_no_heightmap.gcode, mm")
ap.add_argument("--iso-passes", type=int, default=3, help="isolation passes around the copper")
ap.add_argument("--iso-feed", type=float, default=250, help="isolation feed, mm/min")
ap.add_argument("--drill", type=float, default=1.2, help="the one drill used for every hole, mm")
ap.add_argument("--drill-depth", type=float, default=1.9, help="drill depth, mm (board 1.6 mm)")
ap.add_argument("--spindle", type=int, default=1000, help="spindle S value")
ap.add_argument("--outline-tool", type=float, default=1.0, help="end mill diameter for the cut-out, mm")
ap.add_argument("--outline-depth", type=float, default=1.8, help="cut-out depth, mm")
ap.add_argument("--outline-step", type=float, default=0.15, help="cut-out depth per pass, mm")
ap.add_argument("--outline-feed", type=float, default=150, help="cut-out feed, mm/min")
ap.add_argument("--tab-thickness", type=float, default=0.8, help="FR4 left in each of the 4 tabs, mm")
ap.add_argument("--mark-power", type=int, default=400, help="laser S value for the optional marking")
ap.add_argument("--mark-feed", type=float, default=800, help="laser feed for the optional marking, mm/min")
args = ap.parse_args()

OUT = args.out
for d in ("gerber", "cnc", "laser", "preview", "print"):
    os.makedirs(os.path.join(OUT, d), exist_ok=True)

# =============================================================================
#  Board geometry
# =============================================================================
W, H = 68.0, 46.0
CORNER_R = 2.0
BOARD_T = 1.6
N_CH = 4
CX = [12.0 + 13.0 * i for i in range(N_CH)]   # channel centre lines
YT = 40.5            # output terminals (wire entry towards the top edge)
YBUS = 43.7          # +12V bus along the top edge (under the terminal bodies)
YQ = 32.5            # transistors (E and C)
YQB = YQ - 2.2       # transistor base pad, bent forward (triangle)
YR1, YR0 = 27.0, 16.84   # resistor pads (10.16 mm pitch)
TY = 5.5             # input / power terminals (wire entry towards the bottom edge)
CH_NAMES = ["PRE", "POS", "NEG", "BMS"]   # channel 1..4: precharge, contactor +, contactor -, BMS power
P_IN = [14.58, 19.66, 24.74, 29.82]   # PRE, POS, NEG, BMS pins of J1
P_GND_SIG = 9.5                       # GND pin of J1
P_GND_PWR, P_12V = 52.0, 57.08        # J2
Y_JOG = [14.2, 12.4, 10.6, 8.8]       # where each IN track turns towards its pin (staircase, no crossings)
XR = 60.0            # +12V riser, D1 on it
D1A_Y, D1K_Y = 12.6, 22.76

SIG, PWR = 1.0, 1.6  # track widths

holes = [(3.5, 3.5, 3.2), (3.5, H - 3.5, 3.2), (W - 3.5, 3.5, 3.2), (W - 3.5, H - 3.5, 3.2)]
HOLE_KEEPOUT = 3.3


@dataclass
class Pad:
    ref: str
    num: str
    net: str
    x: float
    y: float
    shape: str   # circle | rect | oval (vertical, d wide, h tall)
    d: float
    drill: float
    h: float = 0.0

    def poly(self, grow=0.0):
        r = self.d / 2 + grow
        if self.shape == "circle":
            return Point(self.x, self.y).buffer(r, quad_segs=16)
        if self.shape == "oval":
            k = (self.h - self.d) / 2
            return LineString([(self.x, self.y - k), (self.x, self.y + k)]).buffer(r, quad_segs=16)
        return box(self.x - r, self.y - r, self.x + r, self.y + r)


@dataclass
class Part:
    ref: str
    value: str
    pads: list
    body: Polygon
    note: str = ""


def rbox(cx, cy, w, h):
    return box(cx - w / 2, cy - h / 2, cx + w / 2, cy + h / 2)


def term_pad(ref, num, net, x, y, square=False):
    return Pad(ref, num, net, x, y, "rect" if square else "circle", 3.4, args.drill)


def lead_pad(ref, num, net, x, y, square=False):
    return Pad(ref, num, net, x, y, "rect" if square else "circle", 2.8, args.drill)


def to92_pad(ref, num, net, x, y, d=2.6):
    # triangle footprint: the base leg is bent 2.2 mm towards the flat face, so all three pads can be big and round
    return Pad(ref, num, net, x, y, "circle", d, args.drill)


def terminal_body(x0, x1, y, entry_down):
    # 5.08 mm screw terminal (KF301 / DG301): 7.6 mm deep, pins 4.0 mm from the wire entry side
    return box(x0 - 2.54, y - 4.0, x1 + 2.54, y + 3.6) if entry_down else box(x0 - 2.54, y - 3.6, x1 + 2.54, y + 4.0)


def to92_body(cx, cy):
    """TO-92 seen from the top, flat face towards -y (towards the resistors)."""
    return Point(cx, cy + 0.6).buffer(2.4, quad_segs=24).intersection(box(cx - 3, cy - 1.3, cx + 3, cy + 4))


parts: list[Part] = []
tracks = []   # (net, width, points)

for i, cx in enumerate(CX):
    n = i + 1
    q, rb, rp, jo = f"Q{n}", f"R{n}", f"R{n + 4}", f"J{n + 2}"
    parts.append(Part(jo, f"Screw terminal 2P 5.08 (to the {CH_NAMES[i]} SSR input: + and -)", [
        term_pad(jo, "+", "12V", cx - 2.54, YT, True), term_pad(jo, "-", f"C{n}", cx + 2.54, YT)],
        terminal_body(cx - 2.54, cx + 2.54, YT, False)))
    parts.append(Part(q, "2N2222A / PN2222A (TO-92, E-B-C)", [
        to92_pad(q, "E", "GND", cx - 2.54, YQ), to92_pad(q, "B", f"B{n}", cx, YQB, 2.4), to92_pad(q, "C", f"C{n}", cx + 2.54, YQ)],
        to92_body(cx, YQ), "flat face towards the resistors, middle leg bent 2.2 mm forward; BC337 / S8050 (C-B-E): turn it 180 deg"))
    parts.append(Part(rb, "1k 0.25 W axial (10.16 mm)", [
        lead_pad(rb, "1", f"B{n}", cx, YR1), lead_pad(rb, "2", f"IN{n}", cx, YR0)], rbox(cx, (YR0 + YR1) / 2, 2.4, 6.4)))
    parts.append(Part(rp, "10k 0.25 W axial (10.16 mm)", [
        lead_pad(rp, "1", f"B{n}", cx - 5.08, YR1), lead_pad(rp, "2", "GND", cx - 5.08, YR0)],
        rbox(cx - 5.08, (YR0 + YR1) / 2, 2.4, 6.4)))
    tracks += [
        ("12V", PWR, [(cx - 2.54, YT), (cx - 2.54, YBUS)]),
        (f"C{n}", SIG, [(cx + 2.54, YQ), (cx + 2.54, YT)]),
        (f"B{n}", SIG, [(cx, YQB), (cx, YR1)]),
        (f"B{n}", SIG, [(cx - 5.08, YR1), (cx, YR1)]),
        (f"IN{n}", SIG, [(cx, YR0), (cx, Y_JOG[i]), (P_IN[i], Y_JOG[i]), (P_IN[i], TY)]),
    ]

parts.append(Part("J1", "Screw terminal 5P 5.08 (3P + 2P side by side): GND " + " ".join(CH_NAMES), [
    term_pad("J1", "GND", "GND", P_GND_SIG, TY, True)] + [term_pad("J1", CH_NAMES[k], f"IN{k + 1}", x, TY) for k, x in enumerate(P_IN)],
    terminal_body(P_GND_SIG, P_IN[-1], TY, True), "from the LilyGO: GND and the 4 GPIO outputs"))
parts.append(Part("J2", "Screw terminal 2P 5.08: GND +12V", [
    term_pad("J2", "GND", "GND", P_GND_PWR, TY, True), term_pad("J2", "+12V", "VIN", P_12V, TY)],
    terminal_body(P_GND_PWR, P_12V, TY, True), "the same 12 V supply as the LilyGO"))
parts.append(Part("D1", "1N4007 (any 1 A axial diode), 10.16 mm", [
    lead_pad("D1", "A", "VIN", XR, D1A_Y), lead_pad("D1", "K", "12V", XR, D1K_Y, True)],
    rbox(XR, (D1A_Y + D1K_Y) / 2, 2.8, 5.4), "reverse polarity protection; band (cathode) up, towards the square pad"))
tracks += [
    ("12V", PWR, [(CX[0] - 2.54, YBUS), (XR, YBUS), (XR, D1K_Y)]),
    ("VIN", PWR, [(P_12V, TY), (P_12V, 8.0), (XR, 8.0), (XR, D1A_Y)]),
]

# ---- copper labels: etched into the ground pour, written in copper-side view (x' = W - x) ----
copper_text = [("GND", W - P_GND_SIG, 1.4, 1.3, "center")]
copper_text += [(CH_NAMES[k], W - x, 1.4, 1.3, "center") for k, x in enumerate(P_IN)]
copper_text += [("GND", W - P_GND_PWR, 1.4, 1.3, "center"), ("+12V", W - P_12V, 1.4, 1.3, "center")]
copper_text += [(CH_NAMES[i], W - (cx + 5.6), 35.5, 1.4, "center") for i, cx in enumerate(CX)]
copper_text += [("SSR", W - 55.3, 27.0, 1.6, "center"), ("4CH", W - 55.3, 24.4, 1.6, "center"),
                ("V" + VERSION, W - 55.3, 21.8, 1.3, "center")]

# =============================================================================
#  Stroke font (grid 4 x 6, baseline 0) - same as the MeterBridge generator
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
#  Copper geometry
# =============================================================================
def rounded_rect(x0, y0, x1, y1, r):
    return box(x0 + r, y0 + r, x1 - r, y1 - r).buffer(r, quad_segs=16)


BOARD = rounded_rect(0, 0, W, H, CORNER_R)
all_pads = [p for pt in parts for p in pt.pads]
nets = sorted({p.net for p in all_pads})

net_copper = {n: [p.poly() for p in all_pads if p.net == n] for n in nets}
for net, w, pts in tracks:
    if net not in net_copper:
        raise SystemExit(f"track on unknown net {net}")
    net_copper[net].append(LineString(pts).buffer(w / 2, quad_segs=12))
net_geom = {n: unary_union(g) for n, g in net_copper.items()}

CL = args.clearance
others = unary_union([g for n, g in net_geom.items() if n != "GND"])
pour = BOARD.buffer(-0.8).difference(others.buffer(CL, quad_segs=12))
for hx, hy, hd in holes:
    pour = pour.difference(Point(hx, hy).buffer(HOLE_KEEPOUT, quad_segs=24))
for p in all_pads:   # thermal reliefs: GND pads are much easier to solder
    if p.net == "GND":
        ring = p.poly(0.5).difference(p.poly(0.0))
        r = max(p.d, p.h)
        spokes = unary_union([box(p.x - 0.4, p.y - r, p.x + 0.4, p.y + r), box(p.x - r, p.y - 0.4, p.x + r, p.y + 0.4)])
        pour = pour.difference(ring.difference(spokes))
copper_text_polys, label_hulls = [], []
for s, x, y, h, anc in copper_text:
    one = [LineString([(W - px, py) for px, py in pl]).buffer(0.15, quad_segs=6)
           for pl in text_strokes(s, x, y, h, anc) if len(pl) > 1]
    copper_text_polys += one
    label_hulls.append(unary_union(one).convex_hull.buffer(0.3))
copper_text_geom = unary_union(copper_text_polys)
label_zone = unary_union(label_hulls)
pour = pour.buffer(-0.3, quad_segs=8).buffer(0.3, quad_segs=8)   # no slivers narrower than 0.6 mm
pour = pour.difference(copper_text_geom)

gnd_full = unary_union([pour, net_geom["GND"]])
gnd_parts = list(gnd_full.geoms) if isinstance(gnd_full, MultiPolygon) else [gnd_full]
gnd_pads = [p for p in all_pads if p.net == "GND"]
kept = [g for g in gnd_parts if any(g.intersects(p.poly()) for p in gnd_pads) or (g.area < 3.0 and g.within(label_zone))]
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
        if d < min(CL, 0.7) - 0.15:     # TO-92 pads are 0.74 mm apart by design
            problems.append(f"clearance {names[i]} <-> {names[j]} = {d:.3f} mm")
        if d < args.iso_tool + 0.05:
            problems.append(f"gap {names[i]} <-> {names[j]} = {d:.3f} mm is too narrow for the {args.iso_tool} mm V-bit")
for n, g in net_geom.items():
    comps = list(g.geoms) if isinstance(g, MultiPolygon) else [g]
    groups = {}
    for p in all_pads:
        if p.net == n:
            k = next((k for k, c in enumerate(comps) if c.intersects(p.poly())), None)
            groups.setdefault(k, []).append(f"{p.ref}.{p.num}")
    if len(groups) > 1:
        problems.append(f"net {n} is split: " + " | ".join(", ".join(v) for v in groups.values()))
if not COPPER.within(BOARD.buffer(-0.5)):
    problems.append("copper too close to the board edge")
for hx, hy, hd in holes:
    if COPPER.intersects(Point(hx, hy).buffer(HOLE_KEEPOUT - 0.2)):
        problems.append(f"copper inside mounting hole keep-out at {hx},{hy}")
for s_, x_, y_, h_, a_ in copper_text:
    tg = unary_union([LineString([(W - px, py) for px, py in pl]).buffer(0.15) for pl in text_strokes(s_, x_, y_, h_, a_) if len(pl) > 1])
    if tg.intersects(others.buffer(0.3)):
        problems.append(f"copper text '{s_}' touches a signal")
bodies = [(pt.ref, pt.body) for pt in parts]
for i in range(len(bodies)):
    for j in range(i + 1, len(bodies)):
        if bodies[i][1].intersects(bodies[j][1]):
            problems.append(f"parts {bodies[i][0]} and {bodies[j][0]} overlap")
for ref, b in bodies:
    if not b.within(BOARD):
        problems.append(f"part {ref} sticks out of the board")
    for hx, hy, hd in holes:
        if b.intersects(Point(hx, hy).buffer(2.9)):   # M3 screw head 5.5 mm
            problems.append(f"part {ref} sits on the screw head at {hx},{hy}")

print(f"Board {W} x {H} mm, {len(parts)} parts, {len(all_pads)} pads, nets: {', '.join(nets)}")
if problems:
    print("PROBLEMS:")
    for p in problems:
        print("  -", p)
else:
    print("DRC + connectivity: OK")


# =============================================================================
#  Helpers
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
    return sorted(polys_of(g), key=lambda p: -Polygon(p.exterior).area)


def rings_of(g):
    out = []
    for p in polys_of(g):
        out.append(list(p.exterior.coords))
        out += [list(r.coords) for r in p.interiors]
    return out


def mirror(g):
    """top view -> copper-side view"""
    return affinity.scale(g, xfact=-1, yfact=1, origin=(W / 2, 0))


# =============================================================================
#  Gerber + Excellon
# =============================================================================
def gcoord(v):
    return int(round(v * 1e6))


def gerber_header(f, name):
    f.write(f"G04 {NAME} {name} v{VERSION}*\n%FSLAX46Y46*%\n%MOMM*%\n")
    f.write(f"%TF.FileFunction,{name}*%\n%TF.FilePolarity,Positive*%\n%ADD10C,0.100000*%\n")


def write_ring(f, coords):
    coords = list(coords)
    f.write(f"G36*\nX{gcoord(coords[0][0])}Y{gcoord(coords[0][1])}D02*\nG01*\n")
    for x, y in coords[1:]:
        f.write(f"X{gcoord(x)}Y{gcoord(y)}D01*\n")
    f.write("G37*\n")


with open(os.path.join(OUT, "gerber", f"{NAME}-B_Cu.gbr"), "w") as f:
    gerber_header(f, "Copper,L1,Bot")
    for p in outer_first(COPPER):
        f.write("%LPD*%\n")
        write_ring(f, p.exterior.coords)
        for r in p.interiors:
            f.write("%LPC*%\n")
            write_ring(f, r.coords)
    f.write("M02*\n")

with open(os.path.join(OUT, "gerber", f"{NAME}-Edge_Cuts.gbr"), "w") as f:
    gerber_header(f, "Profile,NP")
    c = list(BOARD.exterior.coords)
    f.write(f"D10*\nX{gcoord(c[0][0])}Y{gcoord(c[0][1])}D02*\nG01*\n")
    for x, y in c[1:]:
        f.write(f"X{gcoord(x)}Y{gcoord(y)}D01*\n")
    f.write("M02*\n")


def excellon(path, hole_list, plated):
    sizes = sorted({d for _, _, d in hole_list})
    with open(path, "w") as f:
        f.write(f"M48\n; {NAME} v{VERSION} {'PTH' if plated else 'NPTH'}\nMETRIC,TZ\n")
        for i, d in enumerate(sizes, 1):
            f.write(f"T{i}C{d:.3f}\n")
        f.write("%\nG90\nG05\n")
        for i, d in enumerate(sizes, 1):
            f.write(f"T{i}\n")
            for x, y, dd in hole_list:
                if dd == d:
                    f.write(f"X{x:.3f}Y{y:.3f}\n")
        f.write("M30\n")


pth = [(p.x, p.y, p.drill) for p in all_pads]
excellon(os.path.join(OUT, "gerber", f"{NAME}-PTH.drl"), pth, True)
excellon(os.path.join(OUT, "gerber", f"{NAME}-NPTH.drl"), holes, False)

# =============================================================================
#  CNC jobs (spindle), copper side up
# =============================================================================
SAFE_Z = 2.0


def cnc_header(f, title, notes=()):
    f.write(f"; {NAME} v{VERSION} - {title}\n")
    for n in notes:
        f.write(f"; {n}\n")
    f.write("G21\nG90\nG94\n")


def spindle_start(f):
    """Z0 was just set with the tool touching the copper: lift before anything else moves."""
    f.write(f"G0 Z5\nM3 S{args.spindle}\nG4 P2\n")


def nearest_order(paths):
    """Greedy nearest-neighbour ordering, so the machine does not zig-zag across the board."""
    left, out, cur = list(paths), [], (0.0, 0.0)
    while left:
        k = min(range(len(left)), key=lambda i: math.hypot(left[i][0][0] - cur[0], left[i][0][1] - cur[1]))
        pl = left.pop(k)
        out.append(pl)
        cur = pl[-1]
    return out


# 1. isolation milling
cv = mirror(unary_union([COPPER, copper_text_geom]))
iso_paths = []
for k in range(args.iso_passes):
    off = args.iso_tool / 2 + k * args.iso_tool * 0.6
    for ring in rings_of(cv.buffer(off, quad_segs=8).intersection(mirror(BOARD).buffer(-0.3))):
        if len(ring) >= 3:
            iso_paths.append(ring)
iso_paths = nearest_order(iso_paths)
text_paths = nearest_order([pl for t in copper_text for pl in text_strokes(*t) if len(pl) > 1])
milled = unary_union([LineString(r).buffer(args.iso_tool / 2) for r in iso_paths])
cleared_w = args.iso_tool / 2 + (args.iso_passes - 1) * args.iso_tool * 0.6 + args.iso_tool / 2

def depth_steps(depth, step):
    """[step, 2*step, ..., depth]; just [depth] when step is 0 or not smaller than depth."""
    if step <= 0 or step >= depth:
        return [depth]
    n = math.ceil(depth / step - 1e-9)
    return [round(depth * (k + 1) / n, 4) for k in range(n)]


def write_isolation(name, depth, step, heightmap):
    depths = depth_steps(depth, step)
    steps_txt = " + ".join(f"{depths[0]:.3f}" for _ in depths) if len(depths) > 1 else "one pass"
    if heightmap:
        z_note = ["Z0 = copper surface. Use a height map (Candle: Heightmap / bCNC: Autolevel), the copper",
                  "must be flat within 0.03 mm."]
    else:
        z_note = ["Z0 = copper surface, set ONCE in the middle of the board. NO height map: the board must be",
                  f"flat within +-{max(depth - 0.07, 0.01):.2f} mm (double-sided tape under the whole board)."]
    with open(os.path.join(OUT, "cnc", name), "w") as f:
        cnc_header(f, f"isolation milling, V-bit {args.iso_tool} mm wide at {depth} mm deep ({steps_txt}), "
                      f"{args.iso_passes} passes",
                   ["Copper side UP. Origin X0 Y0 = bottom-left corner of the board outline (copper side view)."]
                   + z_note
                   + [f"Each gap is cleared {cleared_w:.2f} mm wide from every copper edge.",
                      "Each path is cut at every depth before the bit lifts (no extra lifts).",
                      "Ends with the labels engraved into the ground copper."])
        spindle_start(f)
        for pl in iso_paths + text_paths:
            closed = len(pl) > 2 and math.dist(pl[0], pl[-1]) < 1e-6
            pts = list(pl)
            f.write(f"G0 Z{SAFE_Z}\nG0 X{pts[0][0]:.3f} Y{pts[0][1]:.3f}\n")
            for d in depths:
                f.write(f"G1 Z{-d:.3f} F60\n")
                f.write(f"G1 X{pts[1][0]:.3f} Y{pts[1][1]:.3f} F{args.iso_feed:.0f}\n")
                for x, y in pts[2:]:
                    f.write(f"G1 X{x:.3f} Y{y:.3f}\n")
                if not closed:  # open stroke: the next depth goes back the other way
                    pts.reverse()
        f.write(f"G0 Z{SAFE_Z}\nM5\nG0 Z15\nG0 X0 Y0\nM2\n")


write_isolation("1_isolation.gcode", args.iso_depth, args.iso_step, True)
write_isolation("1_isolation_no_heightmap.gcode", args.nohm_depth, args.nohm_step, False)

# 2. drilling, one drill for everything (GRBL cannot re-zero Z during M0); bigger leads are opened up by hand
pts = sorted([(W - x, y, d) for x, y, d in pth], key=lambda p: (round(p[1] / 5), p[0]))
big = sorted({p.ref for p in all_pads if p.drill > args.drill + 1e-6})
with open(os.path.join(OUT, "cnc", "2_drill.gcode"), "w") as f:
    cnc_header(f, f"drilling {len(pts)} holes, all with the {args.drill:.1f} mm drill (copper side up)",
               ["Origin X0 Y0 = bottom-left corner of the board outline, Z0 = copper surface.",
                f"BEFORE starting: fit the {args.drill:.1f} mm drill and set Z0 on the copper.",
                f"Designed bigger ({', '.join(big)}): open them up by hand." if big else "No hole needs opening up by hand."])
    spindle_start(f)
    for x, y, _ in pts:
        f.write(f"G0 X{x:.3f} Y{y:.3f}\nG0 Z{SAFE_Z}\nG1 Z{-args.drill_depth:.2f} F60\nG0 Z{SAFE_Z}\n")
    f.write("M5\nG0 Z15\nG0 X0 Y0\nM2\n")


# 3. mounting holes + cut-out
def ramp_contour(f, ring, depth_list, feed, tabs=None, tab_z=None):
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
depths, z = [], 0.0
while z > -args.outline_depth + 1e-6:
    z = max(z - args.outline_step, -args.outline_depth)
    depths.append(round(z, 3))
with open(os.path.join(OUT, "cnc", "3_holes_and_outline.gcode"), "w") as f:
    cnc_header(f, f"mounting holes + board cut-out, end mill {args.outline_tool} mm (copper side up)",
               ["Origin X0 Y0 = bottom-left corner of the board outline, Z0 = copper surface.",
                "Four tabs keep the board in place; cut them with a knife afterwards."])
    spindle_start(f)
    for hx, hy, hd in holes:
        r = hd / 2 - tool_r
        ring = list(Point(W - hx, hy).buffer(r, quad_segs=16).exterior.coords)
        ramp_contour(f, ring, depths, min(150, args.outline_feed))
    outline = mirror(BOARD).buffer(tool_r, quad_segs=16).exterior.coords
    tab_w = 3.0 + args.outline_tool
    tabs = [box(W / 2 - tab_w / 2, -10, W / 2 + tab_w / 2, H + 10), box(-10, H / 2 - tab_w / 2, W + 10, H / 2 + tab_w / 2)]
    ramp_contour(f, outline, depths, args.outline_feed, tabs=tabs, tab_z=-(BOARD_T - args.tab_thickness))
    f.write("M5\nG0 Z15\nG0 X0 Y0\nM2\n")

# =============================================================================
#  Marking of the component side (optional, laser), top view
# =============================================================================
mark_lines = []
for pt in parts:
    mark_lines.append(list(pt.body.exterior.coords))
mark_text = []
for i, cx in enumerate(CX):
    n = i + 1
    mark_text += [("E", cx - 2.54, YQ - 2.6, 0.9, "center"), ("B", cx - 1.3, YQB - 1.4, 0.9, "center"),
                  ("C", cx + 2.54, YQ - 2.6, 0.9, "center"),
                  (f"Q{n}", cx + 4.0, YQ + 1.6, 1.0, "left"),
                  ("+", cx - 2.54, YT - 5.2, 1.4, "center"), ("-", cx + 2.54, YT - 5.2, 1.4, "center"),
                  (CH_NAMES[i], cx, YT + 1.7, 1.6, "center")]
mark_text += [("GND", P_GND_SIG, TY + 4.6, 1.1, "center")]
mark_text += [(CH_NAMES[k], x, TY + 4.6, 1.1, "center") for k, x in enumerate(P_IN)]
mark_text += [("GND", P_GND_PWR, TY + 4.6, 1.1, "center"), ("+12V", P_12V, TY + 4.6, 1.1, "center"),
              ("D1", XR - 2.0, (D1A_Y + D1K_Y) / 2 - 0.5, 1.0, "right"),
              ("SSR DRIVER 4CH V" + VERSION, 30.0, 12.8, 1.2, "center")]
for dy in (0.0, 0.25, 0.5):   # D1 cathode band
    mark_lines.append([(XR - 1.4, (D1A_Y + D1K_Y) / 2 + 1.6 + dy), (XR + 1.4, (D1A_Y + D1K_Y) / 2 + 1.6 + dy)])
for t in mark_text:
    mark_lines += text_strokes(*t)


def vertical_text(s, cx, cy, h):
    """Text turned 90 deg (reads bottom to top), centred on (cx, cy): resistor values inside the body outline."""
    return [[(cx - (py - h / 2), cy + (px - text_width(s, h) / 2)) for px, py in pl] for pl in text_strokes(s, 0, 0, h)]


for i, cx in enumerate(CX):
    mark_lines += vertical_text(f"R{i + 1} 1K", cx, (YR0 + YR1) / 2, 1.0)
    mark_lines += vertical_text(f"R{i + 5} 10K", cx - 5.08, (YR0 + YR1) / 2, 1.0)

with open(os.path.join(OUT, "laser", "marking_top.gcode"), "w") as f:
    f.write(f"; {NAME} v{VERSION} - OPTIONAL marking on the component side (bare FR4)\n")
    f.write("; GRBL laser mode ($32=1). Component side UP, origin = bottom-left corner of the board.\n")
    f.write(f"G21\nG90\nM5\nG0 X0 Y0\nM4 S0\n")
    for pl in nearest_order([pl for pl in mark_lines if len(pl) > 1]):
        f.write(f"G0 X{pl[0][0]:.3f} Y{pl[0][1]:.3f}\nG1 X{pl[1][0]:.3f} Y{pl[1][1]:.3f} S{args.mark_power} F{args.mark_feed:.0f}\n")
        for x, y in pl[2:]:
            f.write(f"G1 X{x:.3f} Y{y:.3f}\n")
    f.write("M5\nG0 X0 Y0\nM2\n")


# =============================================================================
#  Pictures
# =============================================================================
class Canvas:
    def __init__(self, ppm, x0, y0, x1, y1, bg):
        self.ppm, self.x0, self.y1 = ppm, x0, y1
        self.w, self.h = int(round((x1 - x0) * ppm)), int(round((y1 - y0) * ppm))
        self.img = Image.new("RGB", (self.w, self.h), bg)
        self.d = ImageDraw.Draw(self.img)

    def P(self, x, y):
        return ((x - self.x0) * self.ppm, (self.y1 - y) * self.ppm)

    def fill(self, geom, color):
        m = Image.new("L", (self.w, self.h), 0)
        md = ImageDraw.Draw(m)
        for p in outer_first(geom):
            md.polygon([self.P(x, y) for x, y in p.exterior.coords], fill=255)
            for r in p.interiors:
                md.polygon([self.P(x, y) for x, y in r.coords], fill=0)
        self.img.paste(color, (0, 0), m)

    def line(self, pl, color, width_mm):
        self.d.line([self.P(x, y) for x, y in pl], fill=color, width=max(1, int(round(width_mm * self.ppm))), joint="curve")

    def text(self, x, y, s, size_mm, color, anchor="mm"):
        font = ImageFont.load_default(size=max(8, int(size_mm * self.ppm)))
        self.d.text(self.P(x, y), s, fill=color, font=font, anchor=anchor)


PPM = 20
FR4, CU = (196, 170, 110), (205, 127, 50)

c = Canvas(PPM, -2, -2, W + 2, H + 3, (40, 40, 40))
c.fill(mirror(BOARD), FR4)
c.fill(mirror(COPPER), CU)
for x, y, d in pth + holes:
    c.fill(Point(W - x, y).buffer(d / 2), (40, 40, 40))
c.text(W / 2, H + 1.4, "COPPER SIDE (as it comes off the CNC)", 1.2, (255, 255, 255))
c.img.save(os.path.join(OUT, "preview", "copper_side.png"))

c = Canvas(PPM, -2, -2, W + 2, H + 3, (40, 40, 40))
c.fill(mirror(BOARD), CU)
c.fill(milled.intersection(mirror(BOARD)), (120, 95, 60))
for pl in text_paths:
    c.line(pl, (120, 95, 60), args.iso_tool)
for x, y, d in pth + holes:
    c.fill(Point(W - x, y).buffer(d / 2), (40, 40, 40))
c.text(W / 2, H + 1.4, "ISOLATION MILLING: dark = milled away by the V-bit", 1.2, (255, 255, 255))
c.img.save(os.path.join(OUT, "preview", "isolation_milling.png"))

c = Canvas(PPM, -2, -2, W + 2, H + 3, (40, 40, 40))
c.fill(BOARD, FR4)
c.fill(COPPER, (180, 150, 95))
for x, y, d in pth:
    c.fill(Point(x, y).buffer(d / 2 + 0.3), (230, 200, 120))
    c.fill(Point(x, y).buffer(d / 2), (40, 40, 40))
for x, y, d in holes:
    c.fill(Point(x, y).buffer(d / 2), (40, 40, 40))
for pl in mark_lines:
    c.line(pl, (60, 30, 10), 0.15)
c.text(W / 2, H + 1.4, "COMPONENT SIDE (top view)", 1.2, (255, 255, 255))
c.img.save(os.path.join(OUT, "preview", "assembly_top.png"))

cvn = Canvas(PPM, -2, -2, W + 2, H + 2, (30, 30, 30))
cvn.fill(BOARD, (60, 60, 60))
palette = [(230, 80, 80), (80, 200, 80), (90, 140, 255), (240, 200, 60), (200, 100, 240), (60, 220, 220),
           (250, 140, 40), (255, 120, 180), (160, 220, 120), (140, 140, 255), (220, 220, 220), (120, 90, 60)]
for i, n in enumerate(sorted(net_geom)):
    cvn.fill(net_geom[n], (110, 110, 110) if n == "GND" else palette[i % len(palette)])
for p in all_pads:
    cvn.text(p.x, p.y, p.num[:3], 0.7, (0, 0, 0))
cvn.img.save(os.path.join(OUT, "preview", "nets_top_view.png"))

# ---- 1:1 paper template, A4 300 dpi ----
PDPI = 300
PPMM = PDPI / 25.4


def mm(v):
    return int(round(v * PPMM))


def print_view(copper_side):
    c = Canvas(PPMM, -2, -2, W + 2, H + 2, (255, 255, 255))
    tf = mirror if copper_side else (lambda g: g)
    if copper_side:
        c.fill(mirror(COPPER), (215, 215, 215))
    else:
        for pl in mark_lines:
            c.line(pl, (0, 0, 0), 0.12)
    c.line(list(tf(BOARD).exterior.coords), (0, 0, 0), 0.25)
    for p in all_pads:
        g = tf(Point(p.x, p.y))
        c.line(list(tf(p.poly()).exterior.coords), (90, 90, 90), 0.1)
        c.fill(g.buffer(p.drill / 2), (0, 0, 0))
        c.fill(g.buffer(0.15), (255, 255, 255))
    for hx, hy, hd in holes:
        g = tf(Point(hx, hy))
        c.fill(g.buffer(hd / 2), (0, 0, 0))
        c.fill(g.buffer(0.2), (255, 255, 255))
    return c.img


page = Image.new("RGB", (mm(210), mm(297)), (255, 255, 255))
pd = ImageDraw.Draw(page)
fnt = ImageFont.load_default(size=mm(3.2))
fsm = ImageFont.load_default(size=mm(2.4))
pd.text((mm(15), mm(8)), f"{NAME} v{VERSION} - 1:1 fit check template ({W:g} x {H:g} mm)", fill=(0, 0, 0), font=fnt)
pd.text((mm(15), mm(14)), "Print at 100 % / ACTUAL SIZE (no 'fit to page'). The square must measure exactly 20 mm.",
        fill=(0, 0, 0), font=fsm)
top = print_view(False)
page.paste(top, (mm(15), mm(22)))
pd.text((mm(15), mm(22) + top.height + mm(1)), "COMPONENT SIDE (top) - push the terminals / transistors through it",
        fill=(0, 0, 0), font=fsm)
y2 = mm(22) + top.height + mm(10)
bot = print_view(True)
page.paste(bot, (mm(15), y2))
pd.text((mm(15), y2 + bot.height + mm(1)), "COPPER SIDE (mirrored) - as it comes off the CNC", fill=(0, 0, 0), font=fsm)
sx, sy = mm(110), mm(22)
pd.rectangle([sx, sy, sx + mm(20), sy + mm(20)], outline=(0, 0, 0), width=3)
pd.text((sx, sy + mm(21)), "20 x 20 mm", fill=(0, 0, 0), font=fsm)
page.save(os.path.join(OUT, "print", "fit_check_1to1_A4.pdf"), resolution=PDPI)

# ---- solder mask film, A4, 4 copies (print on transparency, laser printer) ----
# Pads black: they stay uncured under the UV lamp and wash off; everything else is clear.
# Top view: printed as is and laid TONER SIDE DOWN on the copper, it lines up with the copper side.
# The board outline on the film goes over the edge of the milled board (apply the mask after the cut-out).
MASK_OPEN = unary_union([p.poly(0.1) for p in all_pads])


def photomask_view():
    c = Canvas(PPMM, -4, -4, W + 4, H + 4, (255, 255, 255))
    c.fill(MASK_OPEN, (0, 0, 0))
    c.line(list(BOARD.exterior.coords), (0, 0, 0), 0.15)
    for hx, hy, hd in holes:   # thin circles over the M3 holes, for alignment
        c.line(list(Point(hx, hy).buffer(hd / 2).exterior.coords), (0, 0, 0), 0.12)
    for cx_, cy_ in ((-2.5, -2.5), (W + 2.5, -2.5), (-2.5, H + 2.5), (W + 2.5, H + 2.5)):   # corner ticks
        c.line([(cx_ - 1.2, cy_), (cx_ + 1.2, cy_)], (0, 0, 0), 0.12)
        c.line([(cx_, cy_ - 1.2), (cx_, cy_ + 1.2)], (0, 0, 0), 0.12)
    return c.img


page = Image.new("RGB", (mm(210), mm(297)), (255, 255, 255))
pd = ImageDraw.Draw(page)
pd.text((mm(15), mm(8)), f"{NAME} v{VERSION} - solder mask film (pads black = not exposed), 4 copies",
        fill=(0, 0, 0), font=fnt)
pd.text((mm(15), mm(14)), "Print at 100 % / ACTUAL SIZE on transparency, darkest toner. Lay it TONER SIDE DOWN "
        "on the wet mask: then this text reads mirrored.", fill=(0, 0, 0), font=fsm)
pm = photomask_view()
for i in range(4):
    ox, oy = mm(15) + (i % 2) * (pm.width + mm(10)), mm(24) + (i // 2) * (pm.height + mm(12))
    page.paste(pm, (ox, oy))
    pd.text((ox + mm(4), oy + pm.height + mm(1)), f"copy {i + 1} - TONER SIDE TO THE COPPER", fill=(0, 0, 0), font=fsm)
sx, sy = mm(15), mm(24) + 2 * (pm.height + mm(12))
pd.rectangle([sx, sy, sx + mm(20), sy + mm(20)], outline=(0, 0, 0), width=3)
pd.text((sx + mm(23), sy + mm(8)), "this square must measure exactly 20 x 20 mm", fill=(0, 0, 0), font=fsm)
page.save(os.path.join(OUT, "print", "soldermask_film_A4.pdf"), resolution=PDPI)
page.save(os.path.join(OUT, "print", "soldermask_film_A4.png"), dpi=(PDPI, PDPI))

# ---- BOM ----
with open(os.path.join(OUT, "BOM.csv"), "w", newline="") as f:
    wr = csv.writer(f)
    wr.writerow(["Ref", "Value / part", "Note"])
    for pt in sorted(parts, key=lambda p: (p.ref[0], int(p.ref[1:]))):
        wr.writerow([pt.ref, pt.value, pt.note])
    wr.writerow(["H1-H4", "M3 screw + 5 mm standoff", "4 pcs"])

print(f"Written to {OUT}")
if problems:
    raise SystemExit(1)
