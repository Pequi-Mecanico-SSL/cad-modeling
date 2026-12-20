"""Robot v5, complete, 4 wheels, built around a central divider.

Architecture (Gustavo, 20/12/2026): the divider is the structure. Everything of the lower floor hangs from its underside
(motor brackets with motors and encoders, kicker module, dribbler, ESCs); the upper floor sits on it. The bottom is only a
removable cover carrying the two optical (mouse) sensors, so taking the cover off opens the whole lower floor.

Checks run on simple envelopes of every part (fast booleans); the render and the STEP use the real vendor models
(A-Team OmniWheel from their Onshape, Nanotec DF45M STEP, GrabCAD 1404, Radxa ROCK 4D STEP) placed with the same
transforms, and `check_envelopes_match` asserts each real model sits inside its envelope.

Frame: floor at Z=0, robot centered on the Z axis, front along +X.
"""

import math
from itertools import combinations

from build123d import Align, Box, Color, Compound, Cylinder, Pos, Rot, Sphere, import_step

from parts import kicker as k
from sslcad import build, check_robot_envelope

ANGLES = (60.0, 135.0, 225.0, 300.0)
BLUE, GREY, BLACK = Color(0.2, 0.45, 0.75), Color(0.55, 0.6, 0.68), Color(0.15, 0.15, 0.15)
R_IN = 88.0

# --- bottom cover and divider ---
COVER_Z0, COVER_T = 3.0, 2.0  # 3 mm ground clearance
DIV_Z0, DIV_T = 56.0, 4.0  # central divider: everything below hangs from here
DIV_TOP = DIV_Z0 + DIV_T

# --- wheel + motor (radial frame) ---
WHEEL_D, WHEEL_W = 59.84, 10.0  # A-Team OmniWheel STEP
AXIS_Z = 30.0
R_WHEEL = math.sqrt(90.0**2 - (60.0 / 2) ** 2) - WHEEL_W / 2 - 0.5
WHEEL_GAP, BRACKET_T, BRACKET_FLANGE = 2.0, 4.0, 3.0
R_FLANGE = R_WHEEL - WHEEL_W / 2 - WHEEL_GAP - BRACKET_T
MOTOR_LEN, MOTOR_D, FLANGE_D, FLANGE_T, SHAFT_D, SHAFT_LEN = 21.6, 42.8, 43.2, 4.0, 4.0, 20.6  # DF45M datasheet
DF45M_STEP_FLANGE_Z = 4.0  # STEP: flange face at Z=4, body to Z=-17.6, shaft to Z=24.6, PCB tab toward -Y
TAB_FLIP = (True, False, False, False)  # clock the motor 180 deg so its cable tab points away from the dribbler
R_MOTOR_BACK = R_FLANGE - MOTOR_LEN
MAGNET_T, AIR_GAP = 2.5, 1.5
ENC_PCB = (2.6, 25.0, 25.0)  # assumed AS5047P module: thickness with chip, width, height
HOLDER_T = 2.0
R_ENC_BACK = R_MOTOR_BACK - MAGNET_T - AIR_GAP - ENC_PCB[0] - HOLDER_T

# --- dribbler: bar, bearings in side plates hung from the divider, 1404 on +Y, its encoder on -Y ---
BAR_Y0, BAR_Y1 = -32.0, 22.0  # asymmetric: ball stays at Y=0, the 1404 side is short so it clears the front wheel
SIDE_PLATE_T = 3.0
COUPLER_T = 2.0
M1404_D, M1404_L = 17.9, 14.63  # GrabCAD 1404 STEP (base face at Z=-0.13, bell top at 14.5)
MOUNT_T = 3.0
Y_1404_TOP = BAR_Y1 + SIDE_PLATE_T + COUPLER_T
Y_1404_BASE = Y_1404_TOP + M1404_L
DRIB_ENC_Y = BAR_Y0 - SIDE_PLATE_T - 1.5 - AIR_GAP

# --- ESCs and optical sensors ---
ESC = (36.0, 10.0, 46.0)  # standing ESC1 in its case: width x thickness x height, hung from the divider
PMW = dict(lens=(21.0, 19.0), lens_z=(2.4, 9.8), pcb=(28.0, 21.0), pcb_z=(9.8, 13.4))  # PMW3389 + LM19 lens, assumed

# --- upper floor ---
DECK_B_Z, DECK_T = 100.0, 3.0
TOP_Z, TOP_T = 145.0, 2.0  # vision pattern plate; robot height 147 < 150
SHELL_T, SHELL_Z0, SHELL_R = 1.5, 62.0, 89.8
BATTERY = (78.0, 39.5, 35.0)  # 6S 1100, largest of the CNHL Black V2 / Turnigy Graphene listings
CAP_D, CAP_L = 30.0, 35.0  # Chemi-Con ESMQ 1500 uF 200 V, 30 x 35, two, lying
KICKER_BOARD = (70.0, 100.0, 1.6, 12.0)  # x, y, PCB, tallest part: adapted A-Team board outline (target)
POWER_BOARD = (31.0, 55.0, 15.0)  # assumed: PTCs, XT30, blade fuse, switch (x, y, z)
STANDOFF = 2.0
ELRS = (26.0, 16.0, 6.0)  # assumed receiver; antenna not modeled
ROCK4D_STEP_BB = ((-20.80, -49.54, -3.50), (38.46, 38.24, 17.46))  # STEP bbox: board along Y


def _box(x0, x1, y0, y1, z0, z1):
    return Pos(x0, y0, z0) * Box(x1 - x0, y1 - y0, z1 - z0, align=(Align.MIN, Align.MIN, Align.MIN))


def _cyl_r(angle, r0, r1, d, z):
    return Rot(Z=angle) * Pos(X=(r0 + r1) / 2, Z=z) * Rot(Y=90) * Cylinder(d / 2, r1 - r0)


def _box_r(angle, r0, r1, t0, t1, z0, z1):
    return Rot(Z=angle) * _box(r0, r1, t0, t1, z0, z1)


def _named(shape, label, color):
    shape.label, shape.color = label, color
    return shape


def _plate(z0, t, label, wheel_cuts=True):
    d = Pos(Z=z0) * Cylinder(R_IN, t, align=(Align.CENTER, Align.CENTER, Align.MIN))
    d -= Pos(k.FRONT_X, -100, 0) * Box(50, 200, 300, align=(Align.MIN, Align.MIN, Align.MIN))
    if wheel_cuts:
        for a in ANGLES:
            d -= _box_r(a, R_WHEEL - WHEEL_W / 2 - 1.5, 100, -WHEEL_D / 2 - 1.5, WHEEL_D / 2 + 1.5, 0, 200)
    return _named(d, label, GREY)


# ---------------- lower floor (hung from the divider) ----------------
def wheel_module(i, a):
    tab_t = (21.0, 25.2) if TAB_FLIP[i] else (-25.2, -21.0)
    motor = (_cyl_r(a, R_MOTOR_BACK, R_FLANGE - FLANGE_T, MOTOR_D, AXIS_Z) + _cyl_r(a, R_FLANGE - FLANGE_T, R_FLANGE, FLANGE_D, AXIS_Z)
             + _cyl_r(a, R_FLANGE, R_FLANGE + SHAFT_LEN, SHAFT_D, AXIS_Z)
             + _box_r(a, R_FLANGE - 5.5, R_FLANGE - 3.2, *tab_t, AXIS_Z - 10, AXIS_Z + 10))  # STEP: PCB tab, cable exit
    out = [_named(_cyl_r(a, R_WHEEL - WHEEL_W / 2, R_WHEEL + WHEEL_W / 2, WHEEL_D, AXIS_Z), f"wheel_{i}", BLACK),
           _named(motor, f"motor_{i}", BLACK)]
    # bracket: plate between flange and wheel, top flange screwed to the divider (printed PA/PETG)
    br = _box_r(a, R_FLANGE, R_FLANGE + BRACKET_T, -26, 26, COVER_Z0 + COVER_T + 1.0, DIV_Z0)
    br += _box_r(a, R_FLANGE - 14.0, R_FLANGE + BRACKET_T, -26, 26, DIV_Z0 - BRACKET_FLANGE, DIV_Z0)
    br -= _cyl_r(a, R_FLANGE - 1, R_FLANGE + BRACKET_T + 1, 16.4, AXIS_Z)
    out.append(_named(br, f"bracket_{i}", BLUE))
    out.append(_named(_cyl_r(a, R_MOTOR_BACK - MAGNET_T, R_MOTOR_BACK, 6.0, AXIS_Z), f"magnet_{i}", Color(0.6, 0.1, 0.1)))
    pcb_r1 = R_MOTOR_BACK - MAGNET_T - AIR_GAP
    out.append(_named(_box_r(a, pcb_r1 - ENC_PCB[0], pcb_r1, -ENC_PCB[1] / 2, ENC_PCB[1] / 2, AXIS_Z - ENC_PCB[2] / 2, AXIS_Z + ENC_PCB[2] / 2),
                      f"encoder_{i}", Color(0.1, 0.5, 0.2)))
    # encoder holder: printed plate hung from the divider, PCB screwed on its outer face
    h = _box_r(a, R_ENC_BACK, R_ENC_BACK + HOLDER_T, -ENC_PCB[1] / 2, ENC_PCB[1] / 2, AXIS_Z - ENC_PCB[2] / 2, DIV_Z0)
    h += _box_r(a, R_ENC_BACK - 6, R_ENC_BACK + HOLDER_T, -ENC_PCB[1] / 2, ENC_PCB[1] / 2, DIV_Z0 - 3, DIV_Z0)
    out.append(_named(h, f"encoder_holder_{i}", BLUE))
    return out


def kicker(kick_dx=0.0, chip_dx=0.0):
    ears_top = k.STACK_TOP
    parts = list(k.kicker_module(ears_top - 3.0, kick_dx, chip_dx).children)  # ears at the top of the cradle
    for j, x in enumerate(k.ear_x()):
        for s in (-1, 1):
            c = Pos(x + k.EAR_W / 2, s * (k.CRADLE_Y + k.EAR_W / 2), ears_top) * Cylinder(3.5, DIV_Z0 - ears_top, align=(Align.CENTER, Align.CENTER, Align.MIN))
            parts.append(_named(c, f"kicker_hanger_{j}{'L' if s > 0 else 'R'}", BLUE))
    return parts


def dribbler():
    x, z = k.BAR_X, k.BAR_Z

    def yc(y0, y1, d):
        return Pos(x, (y0 + y1) / 2, z) * Rot(X=90) * Cylinder(d / 2, abs(y1 - y0))

    out = [_named(yc(BAR_Y0, BAR_Y1, k.BAR_DIAMETER), "dribbler_bar", Color(0.9, 0.5, 0.1))]
    for s, nm, y0 in ((1, "L", BAR_Y1), (-1, "R", BAR_Y0)):
        out.append(_named(_box(x - 14, x + 6, min(y0, y0 + s * SIDE_PLATE_T), max(y0, y0 + s * SIDE_PLATE_T), z - 9, DIV_Z0), f"dribbler_side_{nm}", BLUE))
    out.append(_named(yc(BAR_Y1 + SIDE_PLATE_T, Y_1404_TOP, 8.0), "dribbler_coupler", Color(0.75, 0.77, 0.8)))
    out.append(_named(yc(Y_1404_TOP, Y_1404_BASE, M1404_D), "dribbler_motor_1404", BLACK))
    out.append(_named(_box(x - 10, x + 6, Y_1404_BASE, Y_1404_BASE + MOUNT_T, z - 10, DIV_Z0), "dribbler_motor_mount", BLUE))
    out.append(_named(yc(BAR_Y0 - SIDE_PLATE_T - 1.5, BAR_Y0 - SIDE_PLATE_T, 6.0), "dribbler_magnet", Color(0.6, 0.1, 0.1)))
    yp = DRIB_ENC_Y
    out.append(_named(_box(x - ENC_PCB[1] / 2, x + ENC_PCB[1] / 2, yp - ENC_PCB[0], yp, z - ENC_PCB[2] / 2, z + ENC_PCB[2] / 2), "dribbler_encoder", Color(0.1, 0.5, 0.2)))
    # cap screwed to the -Y side plate; stops below the motor bracket's top flange
    out.append(_named(_box(x - 14, x + 6, yp - ENC_PCB[0] - HOLDER_T, yp - ENC_PCB[0], z - 9, DIV_Z0 - BRACKET_FLANGE - 0.5), "dribbler_encoder_cap", BLUE))
    return out


def bottom_cover():
    c = _plate(COVER_Z0, COVER_T, "bottom_cover")
    c -= Pos(k.WALL_X0 - k.STROKE - 6, -k.CRADLE_Y - 0.5, 0) * Box(k.BOB_X1 - k.WALL_X0 + k.STROKE + 7, 2 * k.CRADLE_Y + 1, 20, align=(Align.MIN, Align.MIN, Align.MIN))
    c -= Pos(k.BOB_X1, -k.WEDGE_W / 2 - 1, 0) * Box(40, k.WEDGE_W + 2, 20, align=(Align.MIN, Align.MIN, Align.MIN))
    return _named(c, "bottom_cover", GREY)


def _overlaps(a, obstacles):
    A = a.bounding_box()
    for o in obstacles:
        B = o.bounding_box()
        if A.max.X < B.min.X or B.max.X < A.min.X or A.max.Y < B.min.Y or B.max.Y < A.min.Y or A.max.Z < B.min.Z or B.max.Z < A.min.Z:
            continue
        i = a & o
        if i is not None and i.volume > 1e-3:
            return True
    return False


_ENV = Cylinder(87.5, 200, align=(Align.CENTER, Align.CENTER, Align.MIN))
_CACHE = {}


def _inside_footprint(cx, cy, ang, w, t, r=87.5):
    """All four corners of a w x t rectangle (rotated by ang) inside the radius r: cheap, no boolean."""
    c, s_ = math.cos(math.radians(ang)), math.sin(math.radians(ang))
    return all(math.hypot(cx + u * c - v * s_, cy + u * s_ + v * c) <= r for u in (-w / 2, w / 2) for v in (-t / 2, t / 2))


def _esc_box(cx, cy, ang):
    w, t, h = ESC
    return Pos(cx, cy, DIV_Z0 - h) * Rot(Z=ang) * Box(w, t, h, align=(Align.CENTER, Align.CENTER, Align.MIN))


def escs(obstacles):
    """One ESC per motor, as close to its motor as it fits; the dribbler ESC as close to the 1404 as it fits."""
    if "escs" not in _CACHE:
        placed, spots = [], []
        targets = [(R_MOTOR_BACK * math.cos(math.radians(a)), R_MOTOR_BACK * math.sin(math.radians(a)), a + 90) for a in ANGLES]
        for tx, ty, ang0 in targets:
            cands = []
            for cx in range(-87, 88, 3):
                for cy in range(-87, 88, 3):
                    d = math.hypot(cx - tx, cy - ty)
                    if d > 42:
                        continue
                    for dang in (0, 20, -20, 45, -45, 90):
                        if _inside_footprint(cx, cy, ang0 + dang, ESC[0], ESC[1]):
                            cands.append((d, cx, cy, ang0 + dang))
            cands.sort()
            for d, cx, cy, ang in cands:
                e = _esc_box(cx, cy, ang)
                if _overlaps(e, obstacles + placed):
                    continue
                placed.append(e)
                spots.append((cx, cy, ang % 180, round(d)))
                break
            else:
                spots.append(None)
        _CACHE["escs"] = spots
        print("ESC spots (x, y, angle, distance to its motor mm):", spots)
    out = [_named(_esc_box(cx, cy, ang), f"esc_{i}", Color(0.2, 0.7, 0.3)) for i, (cx, cy, ang, _) in enumerate(s for s in _CACHE["escs"] if s)]
    out.append(_named(DRIBBLER_ESC_BOX(), "esc_dribbler", Color(0.2, 0.7, 0.3)))
    return out


def DRIBBLER_ESC_BOX():
    """Dribbler ESC lying under the divider, over the kicker clamp and between the kicker hangers (46 along X)."""
    w, t, h = ESC
    x0 = k.ear_x()[0] + k.EAR_W + 1.0
    return _box(x0, x0 + h, -w / 2, w / 2, DIV_Z0 - 1.0 - t, DIV_Z0 - 1.0)


def pmw(x, y, label):
    lx, ly = PMW["lens"]
    px, py = PMW["pcb"]
    s = _box(x - lx / 2, x + lx / 2, y - ly / 2, y + ly / 2, *PMW["lens_z"]) + _box(x - px / 2, x + px / 2, y - py / 2, y + py / 2, *PMW["pcb_z"])
    return _named(s, label, Color(0.85, 0.65, 0.1))


def optical_sensors(obstacles):
    """Two PMW3389 on the cover, mirrored in Y, as far apart as they fit (better rotation estimate)."""
    obstacles = [o for o in obstacles if o.label != "bottom_cover"]  # the lens goes through a hole in the cover
    if "pmw" not in _CACHE:
        best = None
        for y in range(84, 10, -2):
            for x in range(-80, 70, 2):
                if not _inside_footprint(x, y, 0, PMW["pcb"][0], PMW["pcb"][1]):
                    continue
                a, b = pmw(x, y, "a"), pmw(x, -y, "b")
                if _overlaps(a, obstacles) or _overlaps(b, obstacles):
                    continue
                best = (x, y)
                break
            if best:
                break
        _CACHE["pmw"] = best
        print("optical sensors at (x, ±y):", best, f"-> {2 * best[1]} mm apart" if best else "")
    x, y = _CACHE["pmw"]
    return [pmw(x, y, "optical_sensor_L"), pmw(x, -y, "optical_sensor_R")]


# ---------------- upper floor (on the divider) ----------------
COLUMNS_DIV_B = [(-30, -60), (-30, 60), (45, -45), (45, 45), (-84, 0)]
COLUMNS_B_TOP = [(-60, -58), (-60, 58), (40, -55), (40, 55)]


def upper_floor():
    out = [_plate(DECK_B_Z, DECK_T, "deck_B"), _plate(TOP_Z, TOP_T, "top_plate", wheel_cuts=False)]
    for i, (x, y) in enumerate(COLUMNS_DIV_B):
        out.append(_named(Pos(x, y, DIV_TOP) * Cylinder(4.0, DECK_B_Z - DIV_TOP, align=(Align.CENTER, Align.CENTER, Align.MIN)), f"column_A_{i}", BLUE))
    for i, (x, y) in enumerate(COLUMNS_B_TOP):
        out.append(_named(Pos(x, y, DECK_B_Z + DECK_T) * Cylinder(4.0, TOP_Z - DECK_B_Z - DECK_T, align=(Align.CENTER, Align.CENTER, Align.MIN)), f"column_B_{i}", BLUE))
    za = DIV_TOP
    bx, by, bz = BATTERY
    out.append(_named(_box(-80, -80 + bx, -by / 2, by / 2, za, za + bz), "battery_6s_1100", Color(0.95, 0.85, 0.2)))
    for i, y in enumerate((-17.0, 17.0)):
        out.append(_named(Pos(20.0, y, za + CAP_D / 2) * Rot(Y=90) * Cylinder(CAP_D / 2, CAP_L), f"capacitor_{i}", Color(0.1, 0.1, 0.4)))
    px0 = 20.0 + CAP_L / 2 + 1.0
    out.append(_named(_box(px0, px0 + POWER_BOARD[0], -POWER_BOARD[1] / 2, POWER_BOARD[1] / 2, za + STANDOFF, za + STANDOFF + POWER_BOARD[2]), "power_board", Color(0.1, 0.4, 0.1)))
    zb = DECK_B_Z + DECK_T
    kx, ky, kt, kh = KICKER_BOARD
    out.append(_named(_box(-72, -72 + kx, -ky / 2, ky / 2, zb + 4, zb + 4 + kt + kh), "kicker_board", Color(0.1, 0.35, 0.1)))
    (mx0, my0, mz0), (mx1, my1, mz1) = ROCK4D_STEP_BB
    out.append(_named(_box(10, 10 + (mx1 - mx0), -(my1 - my0) / 2, (my1 - my0) / 2, zb + 5, zb + 5 + (mz1 - mz0)), "radxa_rock4d", Color(0.1, 0.1, 0.1)))
    out.append(_named(_box(-40, -40 + ELRS[0], 58, 58 + ELRS[1], zb, zb + ELRS[2]), "elrs_rx", Color(0.3, 0.3, 0.3)))
    shell = Pos(Z=SHELL_Z0) * (Cylinder(SHELL_R, TOP_Z + TOP_T - SHELL_Z0, align=(Align.CENTER, Align.CENTER, Align.MIN))
                               - Cylinder(SHELL_R - SHELL_T, 300, align=(Align.CENTER, Align.CENTER, Align.MIN)))
    shell -= Pos(k.FRONT_X, -100, 0) * Box(50, 200, 300, align=(Align.MIN, Align.MIN, Align.MIN))
    out.append(_named(shell, "shell", Color(0.92, 0.92, 0.92)))
    return out


def robot_envelopes(kick_dx=0.0, chip_dx=0.0):
    ch = [bottom_cover(), _plate(DIV_Z0, DIV_T, "divider")]
    for i, a in enumerate(ANGLES):
        ch += wheel_module(i, a)
    ch += kicker(kick_dx, chip_dx)
    ch += dribbler()
    ch += escs(list(ch))
    sensors = optical_sensors(list(ch))
    lx, ly = PMW["lens"]
    for sen in sensors:
        c = sen.bounding_box().center()
        ch[0] = _named(ch[0] - _box(c.X - lx / 2 - 0.3, c.X + lx / 2 + 0.3, c.Y - ly / 2 - 0.3, c.Y + ly / 2 + 0.3, 0, 20), "bottom_cover", GREY)
    ch += sensors
    ch += upper_floor()
    return ch


ALLOWED = {frozenset(p) for p in [("bobbin_chip", "coil_chip"), ("bobbin_kick", "coil_kick")]
           + [(f"wheel_{i}", f"motor_{i}") for i in range(4)]}  # motor shaft through the wheel hub


def interferences(children, tol=1e-2):
    bad = []
    for a, b in combinations(children, 2):
        if frozenset((a.label, b.label)) in ALLOWED:
            continue
        if _overlaps(a, [b]):
            i = a & b
            if i is not None and i.volume > tol:
                bad.append((a.label, b.label, round(i.volume, 1)))
    return bad


# ---------------- real models (render/STEP) ----------------
def _load(path, drop=()):
    s = import_step(path)
    if s.children and drop:
        return Compound(children=[c for c in s.children if not any(d in (c.label or "") for d in drop)])
    return s


def real_models():
    wheel = _load("imports/ateam/OmniWheel.step")
    motor = _load("imports/vendor/df45m024053-a2.step", drop=("Kabel",))  # the cable stub is flexible
    m1404 = _load("imports/vendor/1404/1404 motor.step")
    rock = _load("imports/vendor/radxa/rock4d.stp")
    out = []
    for i, a in enumerate(ANGLES):
        w = Rot(Z=a) * Pos(R_WHEEL, 0, AXIS_Z) * Rot(Z=-90) * Pos(0, WHEEL_W / 2, 0) * wheel
        w.label = f"wheel_{i}"
        m = Rot(Z=a) * Pos(R_FLANGE, 0, AXIS_Z) * Rot(Y=90) * Pos(0, 0, -DF45M_STEP_FLANGE_Z) * Rot(Z=180 if TAB_FLIP[i] else 0) * motor
        m.label = f"motor_{i}"
        out += [w, m]
    d = Pos(k.BAR_X, Y_1404_BASE, k.BAR_Z) * Rot(X=90) * Pos(0, 0, 0.13) * m1404
    d.label = "dribbler_motor_1404"
    (mx0, my0, mz0), (mx1, my1, mz1) = ROCK4D_STEP_BB
    r = Pos(10 - mx0, -(my0 + my1) / 2, DECK_B_Z + DECK_T + 5 - mz0) * rock
    r.label = "radxa_rock4d"
    return out + [d, r]


def check_envelopes_match(envs, reals, tol=0.6):
    by = {e.label: e.bounding_box() for e in envs}
    for r in reals:
        rb, eb = r.bounding_box(), by[r.label]
        for axis in "XYZ":
            lo, hi = getattr(rb.min, axis), getattr(rb.max, axis)
            elo, ehi = getattr(eb.min, axis), getattr(eb.max, axis)
            assert lo >= elo - tol and hi <= ehi + tol, f"{r.label} real {axis} [{lo:.1f},{hi:.1f}] outside envelope [{elo:.1f},{ehi:.1f}]"


MASS = {  # g, for the center of mass; most values are assumptions
    "wheel": 30, "motor": 110, "bracket": 15, "encoder": 4, "encoder_holder": 4, "magnet": 1,
    "coil": 105, "bobbin": 6, "cradle": 25, "clamp": 3, "dampers": 4, "plunger": 50, "stop": 2, "boot": 4, "wedge": 6,
    "kicker_hanger": 2, "dribbler": 8, "esc": 25, "bottom_cover": 60, "divider": 120, "deck": 70, "top_plate": 60,
    "column": 4, "battery": 200, "capacitor": 55, "power_board": 30, "kicker_board": 60, "radxa": 50, "elrs": 5,
    "shell": 110, "optical_sensor": 5,
}


def center_of_mass(children):
    W = X = Y = Z = 0.0
    for c in children:
        key = next((kk for kk in sorted(MASS, key=len, reverse=True) if kk in c.label), None)
        m = MASS.get(key, 5)
        p = c.bounding_box().center()
        W += m; X += m * p.X; Y += m * p.Y; Z += m * p.Z
    return W, X / W, Y / W, Z / W


if __name__ == "__main__":
    print(f"wheel r {R_WHEEL:.2f}, flange r {R_FLANGE:.2f}, motor back r {R_MOTOR_BACK:.2f}, encoder back r {R_ENC_BACK:.2f}")
    env = robot_envelopes()
    check_robot_envelope(Compound(children=robot_envelopes()))
    print("envelope 180 x 150: ok")
    print("interferences at rest:", interferences(env) or "none")
    for kdx, cdx in ((k.STROKE, 0.0), (0.0, k.STROKE_CHIP)):
        print(f"kick {kdx} / chip {cdx} out:", interferences(robot_envelopes(kdx, cdx)) or "none")
    W, X, Y, Z = center_of_mass(env)
    print(f"mass ~{W/1000:.2f} kg, center of mass ({X:.1f}, {Y:.1f}, {Z:.1f}) mm")
    reals = real_models()
    check_envelopes_match(env, reals)
    print("real models inside their envelopes: ok")
    swap = {r.label for r in reals}
    final = [c for c in robot_envelopes() if c.label not in swap] + reals
    ball = Pos(k.BALL_X, 0, k.BALL_R) * Sphere(k.BALL_R)
    ball.label, ball.color = "ball", Color(1.0, 0.5, 0.0)
    build(Compound(label="robot_v5", children=final + [ball]), "robot_v5")
