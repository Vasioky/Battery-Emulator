#!/usr/bin/env python3
"""
MeterBridge 3D printed enclosure (base + lid) generated from ../pcb/output/board.json.

Outputs (./output):
  enclosure_base.stl / .step   print floor down, no supports
  enclosure_lid.stl  / .step   STL is already flipped (top face on the bed)
  pcb_model.step               simplified board with modules, for checking in Fusion 360
  assembly.step                base + board + lid in place (open it in Fusion 360)

Requirements:  pip install cadquery
Run:           python generate_enclosure.py
"""

import json
import os

import cadquery as cq

HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.join(HERE, "output")
os.makedirs(OUT, exist_ok=True)
B = json.load(open(os.path.join(HERE, "..", "pcb", "output", "board.json")))

W, H, PCB_T = B["width"], B["height"], B["thickness"]
ESP = B["esp_module"]
MAXM = B["max_module"]

# ---- parameters ---------------------------------------------------------------
WALL = 2.0
FLOOR = 2.0
STANDOFF = 5.0          # PCB bottom above the floor (SMD parts + solder joints underneath)
SIDE_CLR = 3.0          # board edge to wall
ESP_CLR = 1.5           # ESP-01 antenna end to wall
TOP = 32.0              # wall height (lid sits on top)
LID_T = 2.0
LIP_H, LIP_T, LIP_GAP = 3.0, 1.2, 0.3
TOWER_R, TOWER_OFF = 4.5, 1.0   # lid screw columns at the outer corners
PILOT = 2.5             # M3 self-tapping screw into PLA/PETG
LID_HOLE, LID_CB, LID_CB_D = 3.4, 6.2, 1.0
STANDOFF_R = 3.0
EAR_L, EAR_W, EAR_T, EAR_HOLE = 9.0, 14.0, 3.0, 4.5

Z_PCB = FLOOR + STANDOFF                   # board bottom
Z_PCB_TOP = Z_PCB + PCB_T

# cavity in board coordinates
cx0 = ESP["x0"] - ESP_CLR
cx1 = W + SIDE_CLR
cy0 = -SIDE_CLR
cy1 = H + SIDE_CLR
towers = [(cx0 - TOWER_OFF, cy0 - TOWER_OFF), (cx1 + TOWER_OFF, cy0 - TOWER_OFF),
          (cx1 + TOWER_OFF, cy1 + TOWER_OFF), (cx0 - TOWER_OFF, cy1 + TOWER_OFF)]


def rbox(x0, y0, x1, y1, z0, z1, r=0.0):
    s = cq.Workplane("XY").box(x1 - x0, y1 - y0, z1 - z0, centered=False).translate((x0, y0, z0))
    if r > 0:
        s = s.edges("|Z").fillet(r)
    return s


def cyl(x, y, r, z0, z1):
    return cq.Workplane("XY").circle(r).extrude(z1 - z0).translate((x, y, z0))


# =============================================================================
#  Base
# =============================================================================
base = rbox(cx0 - WALL, cy0 - WALL, cx1 + WALL, cy1 + WALL, 0, TOP, 3.0)
for tx, ty in towers:
    base = base.union(cyl(tx, ty, TOWER_R, 0, TOP))
mid_y = (cy0 + cy1) / 2
# mounting ears (screw the box to a wall / cabinet)
base = base.union(rbox(cx0 - WALL - EAR_L, mid_y - EAR_W / 2, cx0 - WALL + 1, mid_y + EAR_W / 2, 0, EAR_T, 2.0))
base = base.union(rbox(cx1 + WALL - 1, mid_y - EAR_W / 2, cx1 + WALL + EAR_L, mid_y + EAR_W / 2, 0, EAR_T, 2.0))
base = base.cut(cyl(cx0 - WALL - EAR_L / 2, mid_y, EAR_HOLE / 2, -1, EAR_T + 1))
base = base.cut(cyl(cx1 + WALL + EAR_L / 2, mid_y, EAR_HOLE / 2, -1, EAR_T + 1))
# cavity
base = base.cut(rbox(cx0, cy0, cx1, cy1, FLOOR, TOP + 1, 1.0))
# give the towers back their inner part, then drill them
for tx, ty in towers:
    base = base.union(cyl(tx, ty, TOWER_R, 0, TOP))
    base = base.cut(cyl(tx, ty, PILOT / 2, TOP - 14, TOP + 1))
# PCB standoffs
for h in B["holes"]:
    base = base.union(cyl(h["x"], h["y"], STANDOFF_R, FLOOR - 0.1, Z_PCB))
    base = base.cut(cyl(h["x"], h["y"], PILOT / 2, FLOOR + 0.6, Z_PCB + 1))
# wire slot in front of the screw terminals (front wall = y0 side)
tx0 = min(t["x0"] for t in B["terminals"]) - 1.0
tx1 = max(t["x1"] for t in B["terminals"]) + 1.0
base = base.cut(rbox(tx0, cy0 - WALL - 1, tx1, cy0 + 0.5, Z_PCB_TOP - 0.6, Z_PCB_TOP + 9.0, 0))
# small label recess on the front
base = base.cut(cq.Workplane("XZ").workplane(offset=-(cy0 - WALL))
                .center((cx0 + tx0) / 2, TOP / 2).text("MeterBridge", 6, -0.6, kind="bold"))

# =============================================================================
#  Lid (modelled in place, sitting on the walls)
# =============================================================================
lid = rbox(cx0 - WALL, cy0 - WALL, cx1 + WALL, cy1 + WALL, TOP, TOP + LID_T, 3.0)
for tx, ty in towers:
    lid = lid.union(cyl(tx, ty, TOWER_R, TOP, TOP + LID_T))
lip = rbox(cx0 + LIP_GAP, cy0 + LIP_GAP, cx1 - LIP_GAP, cy1 - LIP_GAP, TOP - LIP_H, TOP, 1.0)
lip = lip.cut(rbox(cx0 + LIP_GAP + LIP_T, cy0 + LIP_GAP + LIP_T, cx1 - LIP_GAP - LIP_T, cy1 - LIP_GAP - LIP_T,
                   TOP - LIP_H - 1, TOP + 1, 0.5))
for tx, ty in towers:
    lip = lip.cut(cyl(tx, ty, TOWER_R + 0.4, TOP - LIP_H - 1, TOP + 1))
lid = lid.union(lip)
for tx, ty in towers:
    lid = lid.cut(cyl(tx, ty, LID_HOLE / 2, TOP - 5, TOP + LID_T + 1))
    lid = lid.cut(cyl(tx, ty, LID_CB / 2, TOP + LID_T - LID_CB_D, TOP + LID_T + 1))
lid = lid.cut(cq.Workplane("XY").workplane(offset=TOP + LID_T).center((cx0 + cx1) / 2, (cy0 + cy1) / 2 + 6)
              .text("MeterBridge", 8, -0.6, kind="bold"))
lid = lid.cut(cq.Workplane("XY").workplane(offset=TOP + LID_T).center((cx0 + cx1) / 2, (cy0 + cy1) / 2 - 6)
              .text("RS485 <-> WiFi", 5, -0.6))

# =============================================================================
#  Simplified board model
# =============================================================================
pcb = rbox(0, 0, W, H, Z_PCB, Z_PCB_TOP, B["corner_radius"])
for h in B["holes"]:
    pcb = pcb.cut(cyl(h["x"], h["y"], h["d"] / 2, Z_PCB - 1, Z_PCB_TOP + 1))
s = B["esp_socket"]
parts = [
    ("esp_socket", rbox(s["x0"], s["y0"], s["x1"], s["y1"], Z_PCB_TOP, Z_PCB_TOP + 8.5), (20, 20, 20)),
    ("esp01", rbox(ESP["x0"], ESP["y0"], ESP["x1"], ESP["y1"], Z_PCB_TOP + 8.5, Z_PCB_TOP + 9.5), (20, 20, 120)),
    ("max485", rbox(MAXM["x0"], MAXM["y0"], MAXM["x1"], MAXM["y1"], Z_PCB_TOP + 8.5, Z_PCB_TOP + 10.1),
     (20, 40, 160)),
    ("max485_terminal", rbox(MAXM["x1"] - 12.0, MAXM["y0"] + 2.0, MAXM["x1"] - 4.0, MAXM["y1"] - 2.0,
                             Z_PCB_TOP + 10.1, Z_PCB_TOP + 20.1), (40, 170, 70)),
]
bk = B["buck_module"]
parts.append(("lm2596", rbox(bk["x0"], bk["y0"], bk["x1"], bk["y1"], Z_PCB_TOP + 2.5, Z_PCB_TOP + 4.1), (30, 60, 170)))
parts.append(("lm2596_parts", rbox(bk["x0"] + 3, bk["y0"] + 2, bk["x1"] - 3, bk["y1"] - 2, Z_PCB_TOP + 4.1,
                                   Z_PCB_TOP + 16.5), (40, 40, 40)))
for t in B["terminals"]:
    parts.append((t["ref"], rbox(t["x0"], t["y0"], t["x1"], t["y1"], Z_PCB_TOP, Z_PCB_TOP + 10.0), (40, 90, 200)))
for c in B["caps"]:
    parts.append((c["ref"], cyl(c["x"], c["y"], c["d"] / 2, Z_PCB_TOP, Z_PCB_TOP + 11.0), (30, 30, 30)))
lh = B["log_header"]
parts.append(("J3", rbox(lh["x0"], lh["y0"], lh["x1"], lh["y1"], Z_PCB_TOP, Z_PCB_TOP + 8.5), (20, 20, 20)))

# collision check: every part must stay inside the cavity and under the lid
cavity = rbox(cx0, cy0, cx1, cy1, FLOOR, TOP - LIP_H)
problems = []
for name, solid, _ in parts:
    bb = solid.val().BoundingBox()
    if bb.zmax > TOP - 0.5:
        problems.append(f"{name} too tall: top at {bb.zmax:.1f} mm, lid at {TOP} mm")
    if solid.cut(cavity).val().Volume() > 1e-3:
        problems.append(f"{name} sticks out of the cavity")
    if solid.intersect(base).val().Volume() > 1e-3:
        problems.append(f"{name} collides with the base")

# =============================================================================
#  3D printed fit-test plate: same outline and holes as the PCB
# =============================================================================
HOLE_EXTRA = 0.4    # printed holes come out smaller
PLATE_T = 0.6       # as thin as practical: 3 layers of 0.2 mm (only for checking holes and positions)
ENGRAVE = 0.2       # one layer
plate = rbox(0, 0, W, H, 0, PLATE_T, B["corner_radius"])
for p in B["pth"]:
    plate = plate.cut(cyl(p["x"], p["y"], (p["d"] + HOLE_EXTRA) / 2, -1, PLATE_T + 1))
for h in B["holes"]:
    plate = plate.cut(cyl(h["x"], h["y"], (h["d"] + 0.2) / 2, -1, PLATE_T + 1))
for key in ("esp_module", "max_module", "buck_module"):
    m = B[key]
    x0, y0, x1, y1 = max(m["x0"], 0.6), max(m["y0"], 0.6), min(m["x1"], W - 0.6), min(m["y1"], H - 0.6)
    frame = rbox(x0, y0, x1, y1, PLATE_T - ENGRAVE, PLATE_T + 1).cut(rbox(x0 + 0.6, y0 + 0.6, x1 - 0.6, y1 - 0.6,
                                                                          -1, PLATE_T + 2))
    plate = plate.cut(frame)
plate = plate.cut(cq.Workplane("XY").workplane(offset=PLATE_T).center(14, 9).text("TOP", 5, -ENGRAVE, kind="bold"))

# =============================================================================
#  Export
# =============================================================================
cq.exporters.export(base, os.path.join(OUT, "enclosure_base.step"))
cq.exporters.export(base, os.path.join(OUT, "enclosure_base.stl"), tolerance=0.02, angularTolerance=0.1)
cq.exporters.export(lid, os.path.join(OUT, "enclosure_lid.step"))
cq.exporters.export(plate, os.path.join(OUT, "pcb_fit_test_plate.stl"), tolerance=0.02, angularTolerance=0.1)
lid_print = lid.rotate((0, 0, 0), (1, 0, 0), 180).translate((0, 0, TOP + LID_T))
cq.exporters.export(lid_print, os.path.join(OUT, "enclosure_lid.stl"), tolerance=0.02, angularTolerance=0.1)

pcb_asm = cq.Assembly(name="MeterBridge_PCB")
pcb_asm.add(pcb, name="pcb", color=cq.Color(0.1, 0.45, 0.2))
for name, solid, rgb in parts:
    pcb_asm.add(solid, name=name, color=cq.Color(*(c / 255 for c in rgb)))
pcb_asm.export(os.path.join(OUT, "pcb_model.step"))

asm = cq.Assembly(name="MeterBridge")
asm.add(base, name="enclosure_base", color=cq.Color(0.85, 0.85, 0.85))
asm.add(pcb_asm, name="pcb_assembly")
asm.add(lid, name="enclosure_lid", color=cq.Color(0.6, 0.6, 0.65, 0.5))
asm.export(os.path.join(OUT, "assembly.step"))

bb = base.val().BoundingBox()
print(f"Base outside: {bb.xlen:.1f} x {bb.ylen:.1f} x {bb.zlen:.1f} mm (+ lid {LID_T} mm)")
print(f"Cavity: {cx1 - cx0:.1f} x {cy1 - cy0:.1f} mm, board at z={Z_PCB} mm")
if problems:
    print("PROBLEMS:")
    for p in problems:
        print("  -", p)
    raise SystemExit(1)
print("Fit check: OK")
print(f"Written to {OUT}")
