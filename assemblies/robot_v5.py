"""Robot v5 lower floor: 60 mm A-Team wheels on Nanotec DF45M (21.6 mm), AS5047P encoder behind each motor,
stacked flat-coil kicker (straight + chip), dribbler with a coaxial 1404 motor, battery and standing ESCs.
Builds the 4-wheel and the 3-wheel versions and checks envelope, interference at rest and with the kick/chip out.

Frame: floor at Z=0, robot centered on the Z axis, front along +X.
Usage: uv run assemblies/robot_v5.py [4|3]   (default: both)
"""

import math
import sys
from itertools import combinations

from build123d import Align, Box, Color, Compound, Cylinder, Part, Pos, Rot, Sphere

from parts import kicker as k
from sslcad import build, check_robot_envelope, instance

# --- base plate ---
PLATE_Z0, PLATE_T = 3.0, 4.0  # 3 mm ground clearance
PLATE_TOP = PLATE_Z0 + PLATE_T
PLATE_R = 88.0
UPPER_DECK_Z = 56.0  # lower floor ends here (deck carrying the kicker board and computer)

# --- wheel + motor module (radial frame: r outward, z up) ---
WHEEL_D, WHEEL_W = 60.0, 10.0  # A-Team 2025 TDP: 60 mm, 10 mm thick
AXIS_Z = WHEEL_D / 2
MARGIN = 0.5  # wheel corner to the 90 mm envelope
R_WHEEL = math.sqrt(90.0**2 - (WHEEL_D / 2) ** 2) - WHEEL_W / 2 - MARGIN
WHEEL_GAP = 2.0  # wheel inner face to bracket (adapter hub)
BRACKET_T = 4.0
R_FLANGE = R_WHEEL - WHEEL_W / 2 - WHEEL_GAP - BRACKET_T  # motor flange face (bolted to the bracket's inner face)
# Nanotec DF45M024053-A2, datasheet (reference/Nanotec_DF45M024053-A2.pdf): body 21.6 from the flange face,
# Ø42.8 max, flange Ø43.2 x 4, pilot Ø16 x 3.2, shaft Ø4 x 20.6, 3x M3 on Ø22
MOTOR_LEN, MOTOR_D = 21.6, 42.8  # datasheet
FLANGE_D, FLANGE_T = 43.2, 4.0  # datasheet
SHAFT_D, SHAFT_LEN = 4.0, 20.6  # datasheet
R_MOTOR_BACK = R_FLANGE - MOTOR_LEN
# AS5047P: diametral magnet Ø6 x 2.5 glued on the rotor back, 1.5 mm air gap (datasheet: 0.5-3 mm), module PCB
MAGNET_T, AIR_GAP = 2.5, 1.5  # datasheet range / assumed
ENC_PCB = (1.6 + 1.0, 25.0, 25.0)  # assumed: PCB + chip, square module
HOLDER_T = 2.0
R_ENC_BACK = R_MOTOR_BACK - MAGNET_T - AIR_GAP - ENC_PCB[0] - HOLDER_T  # same 8.5-9 mm depth as the planta

WHEEL_SETS = {4: (60.0, 135.0, 225.0, 300.0), 3: (60.0, 180.0, 300.0)}

# --- dribbler: Ø12 bar, bearings in printed side plates, T-Motor class 1404 2750KV coaxial on +Y ---
BAR_LEN = 56.0
BEARING = (10.0, 4.0)  # Ø x width, 4x10x4 bearing, assumed
SIDE_PLATE_T = 3.0
M1404 = (19.2, 13.1)  # RCInpower Smoox Plus 1404: Ø x length, store listing
MOTOR_MOUNT_T = 2.0

# --- battery and ESCs ---
BATTERY = (76.0, 35.0, 38.0)  # 6S 1100 mAh class, assumed (planta 04/12)
ESC = (36.0, 10.0, 46.0)  # standing ESC1 in its case: width x thickness x height, planta 04/12
ESC_Z0 = PLATE_TOP + 1.0


def _cyl_radial(angle, r0, r1, d, z):
    a = Rot(Z=angle)
    return a * Pos(X=(r0 + r1) / 2, Z=z) * Rot(Y=90) * Cylinder(d / 2, r1 - r0)


def _box_radial(angle, r0, r1, half_t, z0, z1):
    return Rot(Z=angle) * Pos(X=r0, Y=-half_t, Z=z0) * Box(r1 - r0, 2 * half_t, z1 - z0, align=(Align.MIN, Align.MIN, Align.MIN))


def wheel_module(i, angle):
    parts = []

    def add(p, label, color):
        p.label, p.color = label, color
        parts.append(p)

    add(_cyl_radial(angle, R_WHEEL - WHEEL_W / 2, R_WHEEL + WHEEL_W / 2, WHEEL_D, AXIS_Z), f"wheel_{i}", Color(0.25, 0.25, 0.25))
    motor = _cyl_radial(angle, R_MOTOR_BACK, R_FLANGE - FLANGE_T, MOTOR_D, AXIS_Z) + _cyl_radial(
        angle, R_FLANGE - FLANGE_T, R_FLANGE, FLANGE_D, AXIS_Z)
    motor += _cyl_radial(angle, R_FLANGE, R_FLANGE + SHAFT_LEN, SHAFT_D, AXIS_Z)
    add(motor, f"motor_{i}", Color(0.15, 0.15, 0.15))
    # bracket: plate between flange and wheel with a foot on the base plate (printed PETG/PA)
    br = _box_radial(angle, R_FLANGE, R_FLANGE + BRACKET_T, 26.0, PLATE_TOP, AXIS_Z + 26.0)
    br += _box_radial(angle, R_FLANGE - 14.0, R_FLANGE + BRACKET_T, 26.0, PLATE_TOP, PLATE_TOP + 4.0) - _cyl_radial(
        angle, R_FLANGE - 15, R_FLANGE + BRACKET_T + 1, MOTOR_D + 1.0, AXIS_Z)
    br -= _cyl_radial(angle, R_FLANGE - 1, R_FLANGE + BRACKET_T + 1, 16.4, AXIS_Z)  # pilot
    add(br, f"bracket_{i}", Color(0.2, 0.45, 0.75))
    add(_cyl_radial(angle, R_MOTOR_BACK - MAGNET_T, R_MOTOR_BACK, 6.0, AXIS_Z), f"magnet_{i}", Color(0.6, 0.1, 0.1))
    pcb_r1 = R_MOTOR_BACK - MAGNET_T - AIR_GAP
    add(_box_radial(angle, pcb_r1 - ENC_PCB[0], pcb_r1, ENC_PCB[1] / 2, AXIS_Z - ENC_PCB[2] / 2, AXIS_Z + ENC_PCB[2] / 2),
        f"encoder_{i}", Color(0.1, 0.5, 0.2))
    # encoder holder: printed post from the base plate holding the PCB from behind
    holder = _box_radial(angle, R_ENC_BACK, R_ENC_BACK + HOLDER_T, ENC_PCB[1] / 2, PLATE_TOP, AXIS_Z + ENC_PCB[2] / 2)
    holder += _box_radial(angle, R_ENC_BACK - 6, R_ENC_BACK + HOLDER_T, ENC_PCB[1] / 2, PLATE_TOP, PLATE_TOP + 3)
    add(holder, f"encoder_holder_{i}", Color(0.2, 0.45, 0.75))
    return parts


def dribbler():
    parts = []
    y0, y1 = -BAR_LEN / 2, BAR_LEN / 2
    bar = Pos(k.BAR_X, 0, k.BAR_Z) * Rot(X=90) * Cylinder(k.BAR_DIAMETER / 2, BAR_LEN)
    bar.label, bar.color = "dribbler_bar", Color(0.9, 0.5, 0.1)
    parts.append(bar)
    for s in (-1, 1):
        y = s * (BAR_LEN / 2 + SIDE_PLATE_T / 2)
        plate = Pos(k.BAR_X - 4, y, k.BAR_Z + 2) * Box(20.0, SIDE_PLATE_T, 22.0)
        plate.label, plate.color = f"dribbler_side_{'L' if s > 0 else 'R'}", Color(0.2, 0.45, 0.75)
        parts.append(plate)
    y_m = BAR_LEN / 2 + SIDE_PLATE_T + MOTOR_MOUNT_T
    motor = Pos(k.BAR_X, y_m + M1404[1] / 2, k.BAR_Z) * Rot(X=90) * Cylinder(M1404[0] / 2, M1404[1])
    motor.label, motor.color = "dribbler_motor_1404", Color(0.15, 0.15, 0.15)
    parts.append(motor)
    return parts


def base_plate(angles):
    plate = Pos(Z=PLATE_Z0) * Cylinder(PLATE_R, PLATE_T, align=(Align.CENTER, Align.CENTER, Align.MIN))
    plate -= Pos(k.FRONT_X, -100, 0) * Box(50, 200, 50, align=(Align.MIN, Align.MIN, Align.MIN))
    for a in angles:  # wheel slots
        plate -= _box_radial(a, R_WHEEL - WHEEL_W / 2 - 1.5, 100, WHEEL_D / 2 + 1.5, 0, 20)
    # kicker cutout (cradle floor sits below the plate) and chip lever slot
    plate -= Pos(k.WALL_X0 - 0.5, -k.CRADLE_Y - 0.5, 0) * Box(
        k.BOB_X1 - k.WALL_X0 + 1, 2 * k.CRADLE_Y + 1, 20, align=(Align.MIN, Align.MIN, Align.MIN))
    # slot for the chip wedge, which rides below the plate level up to the front
    plate -= Pos(k.BOB_X1, -k.WEDGE_W / 2 - 1, 0) * Box(40, k.WEDGE_W + 2, 20, align=(Align.MIN, Align.MIN, Align.MIN))
    plate.label, plate.color = "base_plate", Color(0.55, 0.6, 0.68)
    return plate


def robot(n, kick_dx=0.0, chip_dx=0.0, battery=None, escs=()):
    angles = WHEEL_SETS[n]
    children = [base_plate(angles)]
    for i, a in enumerate(angles):
        children += wheel_module(i, a)
    children += list(k.kicker_module(PLATE_TOP, kick_dx, chip_dx).children)
    children += dribbler()
    if battery is not None:
        children.append(battery)
    children += list(escs)
    return Compound(label=f"robot_v5_{n}", children=children)


def ball(kick_dx=0.0):
    b = Pos(k.BALL_X, 0, k.BALL_R) * Sphere(k.BALL_R)
    b.label, b.color = "ball", Color(1.0, 0.5, 0.0)
    return b


# pairs that touch by design (shared faces) or move through each other on purpose
ALLOWED = {
    frozenset(p) for p in [
        ("bobbin_chip", "coil_chip"), ("bobbin_kick", "coil_kick"),
        *[(f"wheel_{i}", f"motor_{i}") for i in range(4)],  # the motor shaft goes through the wheel hub
    ]
}


def interferences(children, tol=1e-2):
    bad = []
    for a, b in combinations(children, 2):
        if frozenset((a.label, b.label)) in ALLOWED:
            continue
        bba, bbb = a.bounding_box(), b.bounding_box()
        if (bba.max.X < bbb.min.X or bbb.max.X < bba.min.X or bba.max.Y < bbb.min.Y or bbb.max.Y < bba.min.Y
                or bba.max.Z < bbb.min.Z or bbb.max.Z < bba.min.Z):
            continue
        inter = a & b
        v = inter.volume if inter is not None else 0.0
        if v > tol:
            bad.append((a.label, b.label, round(v, 2)))
    return bad


def place_battery(n, obstacles):
    """Try the battery lengthwise behind the kicker, then crosswise, on the base plate. Returns (shape, where) or (None, why)."""
    bx, by, bz = BATTERY
    env = Cylinder(87.5, 200, align=(Align.CENTER, Align.CENTER, Align.MIN))
    obb = [(o, o.bounding_box()) for o in obstacles]
    tries = []
    for yaw in (0, 90):
        for dims in ((bx, by, bz), (bx, bz, by)):  # lying on either side
            for x in range(-86, 86, 3):
                for y in range(-86, 86, 3):
                    tries.append((f"yaw {yaw}, {dims[0]:.0f}x{dims[1]:.0f}x{dims[2]:.0f}, center ({x}, {y})",
                                  Pos(x, y, PLATE_TOP) * Rot(Z=yaw) * Box(*dims, align=(Align.CENTER, Align.CENTER, Align.MIN))))
    for where, b in tries:
        bb = b.bounding_box()
        if bb.max.Z > UPPER_DECK_Z or max(abs(bb.min.X), abs(bb.max.X), abs(bb.min.Y), abs(bb.max.Y)) > 88:
            pass
        if math.hypot(max(abs(bb.min.X), abs(bb.max.X)), max(abs(bb.min.Y), abs(bb.max.Y))) > 87.5 and (b - env).volume > 1e-3:
            continue
        hit = False
        for o, ob in obb:
            if ob.max.X < bb.min.X or bb.max.X < ob.min.X or ob.max.Y < bb.min.Y or bb.max.Y < ob.min.Y or ob.max.Z < bb.min.Z or bb.max.Z < ob.min.Z:
                continue
            i = b & o
            if i is not None and i.volume > 1e-3:
                hit = True
                break
        if not hit:
            b.label, b.color = "battery_6s_1100", Color(0.95, 0.85, 0.2)
            return b, where
    return None, "no place on the lower floor"


def place_escs(obstacles, count=5):
    """Greedy search for standing ESC envelopes on the lower floor."""
    w, t, h = ESC
    env = Cylinder(87.5, 200, align=(Align.CENTER, Align.CENTER, Align.MIN))
    placed = []
    for ang in range(0, 180, 15):
        for cx in range(-80, 70, 4):
            for cy in range(-80, 81, 4):
                if len(placed) >= count:
                    return placed
                e = Pos(cx, cy, ESC_Z0) * Rot(Z=ang) * Box(w, t, h, align=(Align.CENTER, Align.CENTER, Align.MIN))
                if (e - env).volume > 1e-3:
                    continue
                if any((e & o) is not None and (e & o).volume > 1e-3 for o in obstacles + placed):
                    continue
                e.label, e.color = f"esc_{len(placed)}", Color(0.2, 0.7, 0.3)
                placed.append(e)
    return placed


def _copy(shape):
    c = Part(shape.wrapped)
    c.label, c.color = shape.label, shape.color
    return c


def run(n):
    print(f"\n===== {n} rodas =====")
    print(f"wheel center r {R_WHEEL:.2f}, flange face r {R_FLANGE:.2f}, motor back r {R_MOTOR_BACK:.2f}, "
          f"encoder holder back r {R_ENC_BACK:.2f} (depth behind motor {R_MOTOR_BACK - R_ENC_BACK:.1f} mm)")
    base = robot(n)
    issues = interferences(base.children)
    print("interferences at rest:", issues or "none")
    obstacles = list(base.children)
    bat, where = place_battery(n, obstacles)
    print("battery:", where)
    if bat is not None:
        obstacles.append(bat)
    escs = place_escs(obstacles)
    print(f"standing ESCs placed on the lower floor: {len(escs)} of 5",
          [(round(e.center().X), round(e.center().Y)) for e in escs])
    full = robot(n, battery=bat, escs=escs)
    check_robot_envelope(full)
    # kick and chip out: moving parts against the dribbler, the plate and each other (the ball is meant to be hit)
    for kdx, cdx in ((k.STROKE, 0.0), (0.0, k.STROKE_CHIP)):
        # copies: a shape can only belong to one assembly, so reusing the ESCs would pull them out of `full`
        moved = robot(n, kdx, cdx, battery=_copy(bat) if bat is not None else None, escs=[_copy(e) for e in escs])
        issues = interferences(moved.children)
        print(f"kick {kdx} mm / chip {cdx} mm out:", issues or "none")
    full.children = list(full.children) + [ball()]
    build(full, f"robot_v5_{n}rodas")
    return full


if __name__ == "__main__":
    for n in [int(a) for a in sys.argv[1:]] or [4, 3]:
        run(n)
