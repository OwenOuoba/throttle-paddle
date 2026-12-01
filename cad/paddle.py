"""Hand-throttle paddle (AS5600 + diametric magnet + torsion spring) - parametric build123d model.

Frame: X = towards the right grip (blade direction), Y = away from the driver (0 = back face of the
steering-wheel plate), Z = up. Pivot axis is vertical at (0, A). All dimensions in mm.

Usage (from the repo root):  python cad/paddle.py [out_dir] [adafruit_6357.step]
Defaults: out_dir = cad/build, board model = third_party/adafruit_6357/6357_AS5600.step
Outputs: print-ready STLs, STEP files, an interference/contact report on the console, and parts.json
(meshes for the 3D viewer).
"""
import math, json, base64, sys, os, struct
from build123d import *

HERE = os.path.dirname(os.path.abspath(__file__))
OUT = sys.argv[1] if len(sys.argv) > 1 else os.path.join(HERE, "build")
BOARD_STEP = sys.argv[2] if len(sys.argv) > 2 else os.path.join(HERE, "..", "third_party", "adafruit_6357", "6357_AS5600.step")
os.makedirs(OUT, exist_ok=True)

# ---------------------------------------------------------------- parameters
A = 22.0                      # pivot axis distance from the wheel plate
THETA_REST, THETA_FULL = 22.0, 0.0   # paddle angle (deg, CCW from +X seen from above)
PRELOAD = 30.0                # spring preload at rest (deg), middle anchor hole

BRG_OD, BRG_ID, BRG_W = 16.0, 5.0, 5.0     # 625-2RS
BRG_POCKET_R = 8.05                         # press fit, tune for your printer
FLOOR_T = 4.0
STANDOFF_H = 3.0
PCB_Z = FLOOR_T + STANDOFF_H               # bottom of PCB
CHIP_TOP = PCB_Z + 3.07                    # from Adafruit 6357 STEP
GAP = 1.5                                  # magnet to chip air gap
MAG_D, MAG_H = 6.0, 2.5                    # Radial Magnets 8995
CAP_R = 6.0
CAP_BOT = CHIP_TOP + GAP
MAG_POCKET = MAG_H + 0.1
CAP_WEB = 0.8
HEAD_AF, HEAD_H = 8.0, 3.5                 # DIN 933 M5 hex head
CAP_SOCKET = 3.0
HEAD_BOT = CAP_BOT + MAG_POCKET + CAP_WEB
CAP_TOP = HEAD_BOT + CAP_SOCKET
HEAD_TOP = HEAD_BOT + HEAD_H               # under-head face, sits on bearing B inner race
BSHELF_BOT = HEAD_TOP
SHOULDER = 1.5
BSHELF_TOP = BSHELF_BOT + BRG_W + SHOULDER
BOSS_BOT = BSHELF_BOT + BRG_W              # hub boss rests on bearing B inner race
HUB_BOT = BSHELF_TOP + 0.6
HUB_H = 24.0
HUB_TOP = HUB_BOT + HUB_H
HUB_R = 13.0
WASHER_T = 1.0
SPRING_BOT = HUB_TOP + WASHER_T
SPRING_L, WIRE_D, SPRING_ID = 10.67, 1.52, 7.26   # Century Spring TO-1122CS
SPRING_RM = (SPRING_ID + WIRE_D) / 2
SPRING_TOP = SPRING_BOT + SPRING_L
TSHELF_BOT = SPRING_TOP + 0.76
TSHELF_T = 7.0
TSHELF_TOP = TSHELF_BOT + TSHELF_T

NYLOC_Z0 = HUB_BOT + 3.0
NYLOC_H = 5.0
STUB_LEN = 16.0
TOPBOLT_LEN = 25.0
TOP_CAVITY_Z0 = HUB_TOP - BRG_W - 4.0

BX0, BX1, BY1 = -25.0, 16.0, 36.0          # base outline
SIDE_T = 6.0
LEG_LOW_Z = SPRING_BOT + WIRE_D / 2
LEG_UP_Z = SPRING_TOP - WIRE_D / 2

print(f"Z: chip {CHIP_TOP:.2f} magnet {CAP_BOT:.2f} bshelf {BSHELF_BOT:.2f}-{BSHELF_TOP:.2f} "
      f"hub {HUB_BOT:.2f}-{HUB_TOP:.2f} spring {SPRING_BOT:.2f}-{SPRING_TOP:.2f} "
      f"tshelf {TSHELF_BOT:.2f}-{TSHELF_TOP:.2f}")

# ---------------------------------------------------------------- helpers
def box(x0, x1, y0, y1, z0, z1):
    return Pos(x0, y0, z0) * Box(x1 - x0, y1 - y0, z1 - z0, align=(Align.MIN, Align.MIN, Align.MIN))

def cyl(r, z0, z1, x=0.0, y=0.0):
    return Pos(x, y, z0) * Cylinder(r, z1 - z0, align=(Align.CENTER, Align.CENTER, Align.MIN))

def hexp(af, z0, z1, x=0.0, y=0.0, rot=30.0):
    return Pos(x, y, z0) * Rot(0, 0, rot) * extrude(RegularPolygon(af / math.sqrt(3), 6), amount=z1 - z0)

def ycyl(r, y0, y1, x, z):
    return Pos(x, y0, z) * Rot(-90, 0, 0) * Cylinder(r, y1 - y0, align=(Align.CENTER, Align.CENTER, Align.MIN))

def yhex(af, y0, y1, x, z, rot=0.0):
    return Pos(x, y0, z) * Rot(-90, 0, 0) * Rot(0, 0, rot) * extrude(RegularPolygon(af / math.sqrt(3), 6), amount=y1 - y0)

def polar(r, deg):
    return r * math.cos(math.radians(deg)), r * math.sin(math.radians(deg))

def at_axis(shape):
    return Pos(0, A, 0) * shape

def paddle_tf(shape, theta=THETA_REST):
    return Pos(0, A, 0) * Rot(0, 0, theta) * shape

# ---------------------------------------------------------------- spring leg geometry
# Right-hand wound: viewed from above, the wire turns CW going down. Winding tighter = bottom leg CW.
PSI_LOW = 150.0                                  # lower-leg direction at rest (world, deg)
ALPHA_LOW = PSI_LOW + 90.0                        # where the lower leg leaves the coil
PSI_UP = PSI_LOW - 180.0 + PRELOAD               # upper-leg direction for a given preload
BETA_UP = PSI_UP - 90.0
CONTACT = 1.5 + WIRE_D / 2                        # M3 screw radius + wire radius

def leg_peg_center(base_angle, psi, side, radius):
    """Centre of a round pin of given contact offset touching a tangential leg, at distance `radius`."""
    bx, by = polar(SPRING_RM, base_angle)
    dx, dy = math.cos(math.radians(psi)), math.sin(math.radians(psi))
    nx, ny = (-dy, dx) if side == "left" else (dy, -dx)
    ox, oy = bx + CONTACT * nx, by + CONTACT * ny
    # |o + t d| = radius
    b = ox * dx + oy * dy
    c = ox * ox + oy * oy - radius * radius
    t = -b + math.sqrt(b * b - c)
    return ox + t * dx, oy + t * dy

PEG_R = 10.5
peg_world = leg_peg_center(ALPHA_LOW, PSI_LOW, "left", PEG_R)        # pushes lower leg CW on pull
peg_local_deg = math.degrees(math.atan2(peg_world[1], peg_world[0])) - THETA_REST
ANCHOR_R = 12.0
anchor_holes = []
for pre in (20.0, 30.0, 40.0):
    psi = PSI_LOW - 180.0 + pre
    anchor_holes.append(leg_peg_center(psi - 90.0, psi, "right", ANCHOR_R))
print("peg local angle", round(peg_local_deg, 1), "anchor holes", [tuple(round(v, 2) for v in h) for h in anchor_holes])

# ---------------------------------------------------------------- BASE (printed)
base = (box(BX0, BX1, 0, 5, 0, TSHELF_TOP)                       # back plate (against wheel)
        + box(BX0, BX1, 0, BY1, 0, FLOOR_T)                       # sensor floor
        + box(BX0, BX1, 0, BY1, BSHELF_BOT, BSHELF_TOP)           # bottom shelf (bearing B)
        + box(BX0, BX1, 0, BY1, TSHELF_BOT, TSHELF_TOP)           # top shelf (fixed pin)
        + box(BX0, BX0 + SIDE_T, 0, BY1, 0, TSHELF_TOP))          # side wall (stops)
# sensor standoffs
BOARD_HOLES = [(sx * 10.16, A + sy * 6.35) for sx in (-1, 1) for sy in (-1, 1)]
for hx, hy in BOARD_HOLES:
    base += cyl(2.6, FLOOR_T - 0.01, PCB_Z, hx, hy)
# round the free corner
corner = box(BX1 - 10, BX1 + 1, BY1 - 10, BY1 + 1, -1, TSHELF_TOP + 1) - cyl(10, -2, TSHELF_TOP + 2, BX1 - 10, BY1 - 10)
base -= corner
# bearing B pocket (from below) + shoulder hole
base -= at_axis(cyl(BRG_POCKET_R, BSHELF_BOT - 0.01, BSHELF_BOT + BRG_W))
base -= at_axis(cyl(6.0, BSHELF_BOT, BSHELF_TOP + 0.01))
# top shelf: M5 clearance + nut trap from below
base -= at_axis(cyl(2.65, TSHELF_BOT - 0.01, TSHELF_TOP + 0.01))
base -= at_axis(hexp(8.1, TSHELF_BOT - 0.01, TSHELF_BOT + 4.2, rot=0))
# spring anchor holes (M3 self-tapping, from the top)
for hx, hy in anchor_holes:
    base -= cyl(1.3, TSHELF_BOT - 0.01, TSHELF_TOP + 0.01, hx, A + hy)
# sensor board screws: M2.5 holes + nut pockets under the floor
for hx, hy in BOARD_HOLES:
    base -= cyl(1.4, -0.01, PCB_Z + 0.01, hx, hy)
    base -= hexp(5.15, -0.01, 2.2, hx, hy, rot=0)
# cable window in the side wall
base -= box(BX0 - 1, BX0 + SIDE_T + 1, 8, 30, FLOOR_T + 1, BSHELF_BOT - 2)
# stop pocket = volume swept by the paddle tail between full (0 deg) and rest (22 deg)
TAIL = (-22.0, -11.0, -3.0, 3.0)
pocket = None
steps = 45
for i in range(steps + 1):
    th = THETA_FULL + (THETA_REST - THETA_FULL) * i / steps
    piece = paddle_tf(box(-22.6, -12.0, TAIL[2], TAIL[3], HUB_BOT - 0.6, HUB_TOP + 2.8), th)
    pocket = piece if pocket is None else pocket + piece
base -= pocket
# wheel mounting: 4x M4 through the back plate, nut pockets on the inside face
MOUNT = [(-15.0, 11.0), (9.0, 11.0), (-15.0, 42.0), (9.0, 42.0)]
for mx, mz in MOUNT:
    base -= ycyl(2.2, -0.01, 5.01, mx, mz)
    base -= yhex(7.1, 5.0 - 3.4, 5.01, mx, mz, rot=0)
base = base.clean() if hasattr(base, "clean") else base

# ---------------------------------------------------------------- PADDLE HUB (printed, local frame)
hub = (cyl(HUB_R, HUB_BOT, HUB_TOP)
       + cyl(4.0, BOSS_BOT, HUB_BOT + 0.01)                  # boss bearing on inner race B
       + box(11.0, 40.0, -4.0, 4.0, HUB_BOT, HUB_TOP)        # arm the blade bolts to
       + box(TAIL[0], TAIL[1], TAIL[2], TAIL[3], HUB_BOT, HUB_TOP))   # stop tail
hub -= cyl(2.75, BOSS_BOT - 0.01, TOP_CAVITY_Z0 + 0.01)          # stub bolt clearance
hub -= hexp(8.2, NYLOC_Z0, NYLOC_Z0 + NYLOC_H + 0.4, rot=30)      # nyloc pocket (flats facing X)
hub -= box(-4.1, 4.1, 0, HUB_R + 2, NYLOC_Z0, NYLOC_Z0 + NYLOC_H + 0.4)   # side slot, opens to local +Y
hub -= cyl(4.0, TOP_CAVITY_Z0, HUB_TOP - BRG_W + 0.01)           # top bolt tip cavity
hub -= cyl(BRG_POCKET_R, HUB_TOP - BRG_W, HUB_TOP + 0.01)        # bearing A pocket (from top)
px, py = polar(PEG_R, peg_local_deg)
hub -= cyl(1.3, HUB_TOP - 7.0, HUB_TOP + 0.01, px, py)            # peg screw (M3) hole
BLADE_Z = (HUB_BOT + HUB_TOP) / 2
for bx in (20.0, 34.0):
    hub -= ycyl(1.65, -4.01, 4.01, bx, BLADE_Z)
    hub -= yhex(5.6, -4.01, -4.0 + 2.6, bx, BLADE_Z, rot=0)        # M3 nut pocket on the front face

# ---------------------------------------------------------------- BLADE (printed flat, local frame)
prof = [(14, HUB_BOT + 0.4), (33, HUB_BOT + 0.4), (44, 12), (88, 12), (95, 19), (95, 61), (88, 68),
        (44, 68), (33, HUB_TOP - 0.4), (14, HUB_TOP - 0.4)]
blade = Pos(0, 10.0, 0) * extrude(Plane.XZ * Polygon(*prof, align=None), amount=6.0)
bb = blade.bounding_box()
assert abs(bb.min.Y - 4.0) < 1e-6 and abs(bb.max.Y - 10.0) < 1e-6, bb
blade += box(91.0, 95.0, 10.0, 14.0, 19.0, 61.0)                 # finger lip
for bx in (20.0, 34.0):
    blade -= ycyl(1.65, 3.99, 10.01, bx, BLADE_Z)
    blade -= ycyl(3.0, 10.0 - 2.0, 10.01, bx, BLADE_Z)            # counterbore for M3 heads

# ---------------------------------------------------------------- MAGNET CAP (printed)
cap = cyl(CAP_R, CAP_BOT, CAP_TOP)
cap -= cyl(MAG_D / 2 + 0.075, CAP_BOT - 0.01, CAP_BOT + MAG_POCKET)
cap -= hexp(HEAD_AF + 0.1, HEAD_BOT, CAP_TOP + 0.01, rot=30)
cap = at_axis(cap)

# ---------------------------------------------------------------- hardware (bought)
def bearing(z0):
    outer = cyl(BRG_OD / 2, z0, z0 + BRG_W) - cyl(6.4, z0 - 1, z0 + BRG_W + 1)
    inner = cyl(4.2, z0, z0 + BRG_W) - cyl(BRG_ID / 2, z0 - 1, z0 + BRG_W + 1)
    seal = cyl(6.4, z0 + 0.25, z0 + BRG_W - 0.25) - cyl(4.2, z0, z0 + BRG_W)
    return at_axis(outer + inner), at_axis(seal)

def hex_bolt(head_z, length, head_down):
    """DIN 933 M5. head_z = under-head face Z."""
    if head_down:
        head = hexp(HEAD_AF, head_z - HEAD_H, head_z, rot=30)
        shank = cyl(2.5, head_z, head_z + length)
    else:
        head = hexp(HEAD_AF, head_z, head_z + HEAD_H, rot=30)
        shank = cyl(2.5, head_z - length, head_z)
    return head + shank

def nut(z0, h=4.0, af=8.0, rot=30):
    return hexp(af, z0, z0 + h, rot=rot) - cyl(2.5, z0 - 1, z0 + h + 1)

def m3_screw(z_under_head, length, head_up=True):
    if head_up:
        return cyl(2.75, z_under_head, z_under_head + 3.0) + cyl(1.5, z_under_head - length, z_under_head)
    return cyl(2.75, z_under_head - 3.0, z_under_head) + cyl(1.5, z_under_head, z_under_head + length)

def washer(z0, od=9.0):
    return at_axis(cyl(od / 2, z0, z0 + WASHER_T) - cyl(2.65, z0 - 1, z0 + 2))

def spring():
    turns = 6.0 + PRELOAD / 360.0
    h = SPRING_L - WIRE_D
    pitch = h / turns
    path = Helix(pitch, h, SPRING_RM, center=(0, 0, SPRING_BOT + WIRE_D / 2))
    path = Wire((Rot(0, 0, ALPHA_LOW) * path).edges())
    start = path @ 0
    prof = Plane(origin=start, z_dir=path % 0) * Circle(WIRE_D / 2)
    coil = sweep(prof, path=path, is_frenet=True)
    assert coil.volume > 250, coil.volume
    # legs (tangential, cut to length)
    def leg(base_deg, psi, z, length):
        bx, by = polar(SPRING_RM, base_deg)
        d = Vector(math.cos(math.radians(psi)), math.sin(math.radians(psi)), 0)
        p0 = Vector(bx, by, z)
        return Plane(origin=p0, z_dir=d) * Cylinder(WIRE_D / 2, length, align=(Align.CENTER, Align.CENTER, Align.MIN))
    return (at_axis(coil), at_axis(leg(ALPHA_LOW, PSI_LOW, LEG_LOW_Z, 15.0)),
            at_axis(leg(BETA_UP, PSI_UP, LEG_UP_Z, 15.0)))

def magnet():
    full = cyl(MAG_D / 2, CAP_BOT + 0.05, CAP_BOT + 0.05 + MAG_H)
    half = box(-5, 5, 0, 5, CAP_BOT - 1, CAP_BOT + MAG_H + 1)
    north = at_axis(full & half)
    south = at_axis(full - half)
    return north, south

# ---------------------------------------------------------------- assemble
parts = []          # (id, name, shape, color, step, explode vector, group)

def add(pid, name, shape, color, step, explode, kind="hw", opacity=1.0):
    parts.append(dict(id=pid, name=name, shape=shape, color=color, step=step, explode=explode,
                      kind=kind, opacity=opacity))

up = lambda d: (0, 0, d)
th = math.radians(THETA_REST)
rear_local = (-math.sin(th), math.cos(th), 0.0)       # paddle local +Y in world
def rear(d, extra=(0, 0, 0)):
    return (rear_local[0] * d + extra[0], rear_local[1] * d + extra[1], extra[2])
HUB_IN = (55.0, 0.0, 6.0)                                # paddle slides in from the open side
def with_hub(v):
    return (HUB_IN[0] + v[0], HUB_IN[1] + v[1], HUB_IN[2] + v[2])

wheel = box(-45, 45, -4, 0, -15, 85)
add("wheel", "Steering wheel plate (mech team)", wheel, "#9aa4b1", 0, (0, -25, 0), kind="ref", opacity=0.25)
add("base", "Base (printed)", base, "#e9e4d8", 1, (0, 0, 0), kind="print")

brgB, brgB_seal = bearing(BSHELF_BOT)
add("brgB", "Bearing B 625-2RS (in base)", brgB, "#b8bec6", 2, up(-38))
add("brgB_seal", "Bearing B seal", brgB_seal, "#30343a", 2, up(-38))
add("topnut", "M5 nut (in top-shelf trap)", at_axis(nut(TSHELF_BOT, 4.0, rot=0)), "#8d949c", 2, up(-14))

hub_w = paddle_tf(hub)
add("hub", "Paddle hub (printed)", hub_w, "#f08a24", 4, HUB_IN, kind="print")
brgA, brgA_seal = bearing(HUB_TOP - BRG_W)
add("brgA", "Bearing A 625-2RS (in hub)", brgA, "#b8bec6", 3, with_hub(up(22)))
add("brgA_seal", "Bearing A seal", brgA_seal, "#30343a", 3, with_hub(up(22)))
peg = paddle_tf(Pos(px, py, 0) * m3_screw(HUB_TOP + 6.0, 6.0, head_up=True))
peg = paddle_tf(Pos(px, py, 0) * (cyl(1.5, HUB_TOP - 6.0, HUB_TOP + 6.0) + cyl(2.75, HUB_TOP + 6.0, HUB_TOP + 9.0)))
add("peg", "M3x12 peg screw (pushes lower leg)", peg, "#8d949c", 3, with_hub(up(30)))
nyloc = paddle_tf(nut(NYLOC_Z0, NYLOC_H - 1.2, rot=30) + (cyl(4.0, NYLOC_Z0 + NYLOC_H - 1.2, NYLOC_Z0 + NYLOC_H) - cyl(2.5, 0, 99)))
add("nyloc", "M5 nyloc nut (in hub slot)", nyloc, "#8d949c", 5, rear(30))
stub = at_axis(hex_bolt(HEAD_TOP, STUB_LEN, head_down=True))
add("stub", "M5x16 hex bolt (turns with paddle)", stub, "#a7adb4", 6, up(-55))
add("washer", "M5 small washer (9 mm OD)", washer(HUB_TOP), "#a7adb4", 7, (0, 40, 2))
coil_w, leg_lo_w, leg_up_w = spring()
add("spring", "Torsion spring TO-1122CS (coil)", coil_w, "#c9ced6", 7, (0, 55, 4))
add("leg_lo", "Spring lower leg (pushed by peg)", leg_lo_w, "#c9ced6", 7, (0, 55, 4))
add("leg_up", "Spring upper leg (held by anchor)", leg_up_w, "#c9ced6", 7, (0, 55, 4))
topbolt = at_axis(hex_bolt(TSHELF_TOP, TOPBOLT_LEN, head_down=False))
add("topbolt", "M5x25 hex bolt (fixed top pin)", topbolt, "#a7adb4", 8, up(48))
ax, ay = anchor_holes[1]
anchor = Pos(ax, A + ay, 0) * (cyl(1.5, TSHELF_TOP - 12.0, TSHELF_TOP) + cyl(2.75, TSHELF_TOP, TSHELF_TOP + 3.0))
add("anchor", "M3x12 anchor screw (sets preload)", anchor, "#8d949c", 9, up(30))
mN, mS = magnet()
add("magN", "Magnet 8995 (N half)", mN, "#d64545", 10, up(-62))
add("magS", "Magnet 8995 (S half)", mS, "#3b6fd6", 10, up(-62))
add("cap", "Magnet cap (printed)", cap, "#f2c94c", 10, up(-48), kind="print")

board = import_step(BOARD_STEP)
board = Pos(0, A, PCB_Z) * Rot(0, 0, 180) * Pos(-12.7, -8.89, 0) * board
bsol = board.solids()
pcb = max(bsol, key=lambda s: s.volume)
comps = [s for s in bsol if s is not pcb]
conn = [s for s in comps if s.bounding_box().size.Z > 2.5]
small = [s for s in comps if s.bounding_box().size.Z <= 2.5]
add("pcb", "Adafruit AS5600 board 6357", pcb, "#1f2a44", 11, (0, 60, 0))
add("pcb_conn", "STEMMA QT connectors", Compound(conn), "#f4f1e8", 11, (0, 60, 0))
add("pcb_parts", "AS5600 chip + parts", Compound(small), "#25272b", 11, (0, 60, 0))
for i, (hx, hy) in enumerate(BOARD_HOLES):
    s = cyl(1.25, -0.5, PCB_Z + PCB_Z - 4.5) + cyl(2.25, PCB_Z + 1.57, PCB_Z + 1.57 + 1.8)
    n = hexp(5.0, 0.2, 2.2, hx, hy, rot=0) - cyl(1.25, -1, 5, hx, hy)
    add(f"m25_{i}", "M2.5x10 screw + nut (board)", Pos(hx, hy, 0) * s + n, "#8d949c", 11, (0, 60, 6))

blade_w = paddle_tf(blade)
add("blade", "Paddle blade (printed, swappable)", blade_w, "#2f3640", 12, rear(45), kind="print")
for i, bx in enumerate((20.0, 34.0)):
    scr = paddle_tf(Pos(bx, 0, BLADE_Z) * Rot(90, 0, 0) * (Cylinder(1.5, 16, align=(Align.CENTER, Align.CENTER, Align.MIN)) +
          Pos(0, 0, -3.0) * Cylinder(2.75, 3.0, align=(Align.CENTER, Align.CENTER, Align.MIN))))
    add(f"m3b_{i}", "M3x16 screw + nut (blade)", scr, "#8d949c", 12, rear(62))
for i, (mx, mz) in enumerate(MOUNT):
    scr = Pos(mx, -4.0, mz) * Rot(-90, 0, 0) * (Cylinder(2.0, 12.0, align=(Align.CENTER, Align.CENTER, Align.MIN)) +
          Pos(0, 0, -2.8) * Cylinder(3.5, 2.8, align=(Align.CENTER, Align.CENTER, Align.MIN)))
    add(f"m4_{i}", "M4 screw + nut (to wheel)", scr, "#8d949c", 13, (0, -40, 0))

# ---------------------------------------------------------------- checks
def vol(a, b):
    try:
        return (a & b).volume
    except Exception:
        return -1
checks = {
    "hub_vs_base": vol(hub_w, base),
    "blade_vs_base": vol(blade_w, base),
    "hub_full_vs_base": vol(paddle_tf(hub, THETA_FULL), base),
    "blade_full_vs_base": vol(paddle_tf(blade, THETA_FULL), base),
    "cap_vs_base": vol(cap, base),
    "spring_vs_base": vol(Compound(coil_w.solids() + leg_lo_w.solids() + leg_up_w.solids()), base),
    "spring_vs_hub": vol(Compound(coil_w.solids() + leg_lo_w.solids() + leg_up_w.solids()), hub_w),
    "cap_vs_conn": vol(cap, Compound(conn)),
}
print("interference volumes (mm3):", {k: round(v, 3) for k, v in checks.items()})
get = lambda pid: parts[[p["id"] for p in parts].index(pid)]["shape"]
spr = Compound(get("spring").solids() + get("leg_lo").solids() + get("leg_up").solids())
print("spring volume (expect ~360 mm3):", round(spr.volume, 1))
print("gap peg->spring:", round(get("peg").distance_to(spr), 3),
      " gap anchor->spring:", round(get("anchor").distance_to(spr), 3),
      " gap magnet->chip:", round(get("magN").distance_to(Compound(small)), 3))
print("stop test: overlap at rest+1deg", round(vol(paddle_tf(hub, THETA_REST + 1), base), 2),
      " at full-1deg", round(vol(paddle_tf(hub, THETA_FULL - 1), base), 2))
print("blade vs wheel at full:", vol(paddle_tf(blade, THETA_FULL), wheel), " peg vs base:", vol(get("peg"), base))

# ---------------------------------------------------------------- exports
printed = {"base": base, "paddle_hub": hub, "paddle_blade": blade, "magnet_cap": cap}
def place_on_bed(shape, rot):
    s = rot * shape
    b = s.bounding_box()
    return Pos(-b.center().X, -b.center().Y, -b.min.Z) * s
print_orient = {
    "base": Rot(0, -90, 0),         # lie on the side wall (-X face down), no supports
    "paddle_hub": Rot(180, 0, 0),   # upside down, hub top face on the bed
    "paddle_blade": Rot(90, 0, 0),  # flat, finger lip up
    "magnet_cap": Rot(180, 0, 0),   # hex socket down
}
stl_dir = os.path.join(OUT, "print_stl")
os.makedirs(stl_dir, exist_ok=True)
for name, shp in printed.items():
    s = place_on_bed(shp, print_orient[name])
    export_stl(s, os.path.join(stl_dir, f"{name}.stl"), tolerance=0.01, angular_tolerance=0.1)
    export_step(paddle_tf(shp) if name in ("paddle_hub", "paddle_blade") else shp, os.path.join(OUT, f"{name}.step"))
    bb = s.bounding_box()
    print(f"{name}: print bbox {bb.size.X:.1f} x {bb.size.Y:.1f} x {bb.size.Z:.1f} mm, volume {shp.volume/1000:.1f} cm3")

asm_children = []
for p in parts:
    if p["kind"] == "ref":
        continue
    s = p["shape"]
    s = s if isinstance(s, (Solid, Compound)) else Compound(s.solids())
    s.label = p["name"]
    s.color = Color(p["color"])
    asm_children.append(s)
assembly = Compound(label="Throttle paddle assembly", children=asm_children)
export_step(assembly, os.path.join(OUT, "throttle_paddle_assembly.step"))

# viewer data
viewer = []
for p in parts:
    shp = p["shape"]
    verts, tris = shp.tessellate(0.03, 0.25)
    pos = struct.pack(f"<{len(verts)*3}f", *[c for v in verts for c in (v.X, v.Y, v.Z)])
    idx = struct.pack(f"<{len(tris)*3}I", *[i for t in tris for i in t])
    viewer.append(dict(id=p["id"], name=p["name"], color=p["color"], step=p["step"], explode=p["explode"],
                       kind=p["kind"], opacity=p["opacity"],
                       pos=base64.b64encode(pos).decode(), idx=base64.b64encode(idx).decode()))
meta = dict(axis=[0, A], z=dict(chip=CHIP_TOP, magnet=CAP_BOT, hub=[HUB_BOT, HUB_TOP],
                                spring=[SPRING_BOT, SPRING_TOP], top=TSHELF_TOP))
MOVES = {"hub", "blade", "peg", "nyloc", "stub", "cap", "magN", "magS", "leg_lo", "m3b_0", "m3b_1", "brgA", "brgA_seal"}
for v in viewer:
    v["moves"] = v["id"] in MOVES
with open(os.path.join(OUT, "parts.json"), "w") as f:
    NL = chr(10)
    f.write("[" + NL + ("," + NL).join(json.dumps(v, separators=(",", ":")) for v in viewer) + NL + "]" + NL)
print("viewer parts:", len(viewer), "json MB:", round(os.path.getsize(os.path.join(OUT, "parts.json")) / 1e6, 2))

# contact sanity: pins should touch the legs, not cut through them
for a_, b_ in (("peg", "leg_lo"), ("anchor", "leg_up"), ("spring", "topbolt"), ("spring", "washer"), ("spring", "topnut"),
               ("stub", "nyloc"), ("cap", "stub"), ("hub", "brgA"), ("base", "brgB"), ("hub", "stub"), ("hub", "topbolt"),
               ("blade", "hub"), ("peg", "hub")):
    print(f"overlap {a_}/{b_}: {round(vol(get(a_), get(b_)), 3)} mm3")
