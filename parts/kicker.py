"""Kicker module: two identical flat coils stacked (bottom = chip, top = straight kick), as TIGERs v2020 and RTT do.

Frame (module): robot frame, front = +X, floor at Z=0, module centered on Y=0. Every function returns its part
already in place in the robot; `print_orientation()` gives the export pose for 3D printing.

Coil electrical design: ../../solenoide/solenoide.py (`bobina_chata('22', 6, comp=56)`): AWG 22, 6 layers, 480 turns,
R ~1.94 ohm (A-Team v4.0 board wants >= 1.7), L ~1.23 mH (air core), 76 A peak at 181 V. Plunger: 3/4" x 1/4" (19.05 x 6.35 mm) flat bar, SAE 1020 steel behind,
aluminum in front, so no lathe is needed.
Assembly order (each step only screws, no glue except the coil varnish):
  1. wind both bobbins, varnish; 2. drop the chip bobbin, then the kick bobbin, into the cradle slots;
  3. screw the top clamp (2x M3); 4. slide the plungers in from the front; 5. screw the rear stops to the plunger
  tails (1x M3 each, behind the rear wall); 6. screw the kick boot (2x M3) and hook the return springs;
  7. mount the cradle on the base plate (4x M3) and the chip lever on its two pivot blocks (1x M3 shoulder screw).
"""

import math

from build123d import Align, Box, Color, Compound, Cylinder, Part, Pos, Rot

# --- ball and dribbler geometry that fixes the kicker (robot frame) ---
BALL_DIAMETER = 42.67  # rules, golf ball
BALL_R = BALL_DIAMETER / 2
FRONT_X = 72.0  # front flat of the robot (dribbler mouth)
BAR_DIAMETER = 12.0  # dribbling bar, TIGERs uses 11.5-12
BAR_CONTACT_DEG = 45.0  # bar touches the ball 45 deg above its center, from behind
BAR_X = 66.0  # bar axis; its front reaches FRONT_X
BAR_Z = BALL_R + (BALL_R + BAR_DIAMETER / 2) * math.sin(math.radians(BAR_CONTACT_DEG))
BALL_X = BAR_X + (BALL_R + BAR_DIAMETER / 2) * math.cos(math.radians(BAR_CONTACT_DEG))
KICK_FACE_X = BALL_X - BALL_R  # boot face touching the ball at rest
COVERAGE = (FRONT_X - (BALL_X - BALL_R)) / BALL_DIAMETER  # top-view fraction of the ball inside the robot

# --- plunger and coil ---
PLUNGER_W, PLUNGER_T = 19.05, 6.35  # 3/4" x 1/4" flat bar
CLEAR = 0.3  # plunger to bore, each side
BORE_W, BORE_T = PLUNGER_W + 2 * CLEAR, PLUNGER_T + 2 * CLEAR
WALL = 0.8  # bobbin tube wall
WIRE_D = 0.695  # AWG 22 + enamel
LAYERS = 6
TURNS_PER_LAYER = 80
WIND_LEN = 56.0
COIL_W = BORE_W + 2 * WALL + 2 * LAYERS * WIRE_D  # outside of the winding
COIL_T = BORE_T + 2 * WALL + 2 * LAYERS * WIRE_D
LIP = 0.5  # flange beyond the winding
FLANGE = 2.0
BOBBIN_LEN = WIND_LEN + 2 * FLANGE
FLANGE_W, FLANGE_T = COIL_W + 2 * LIP, COIL_T + 2 * LIP

STROKE = 20.0  # kick
STROKE_CHIP = STROKE  # identical plungers
STEEL_LEN = 50.0
BOOT_T = 3.0
GAP_BOOT = 1.0  # boot back to the coil front flange at rest

# --- cradle (printed) ---
FLOOR_Z = 2.0  # cradle floor underside: 2 mm ground clearance
FLOOR_T = 1.5
SIDE_T = 2.5
STOP_T = 3.0  # TPU damper on the rear wall
REAR_WALL_T = 3.0

# Stack: chip coil at the bottom, kick coil on top
BOB_X1 = KICK_FACE_X - BOOT_T - GAP_BOOT  # front flange face
BOB_X0 = BOB_X1 - BOBBIN_LEN
CHIP_Z0 = FLOOR_Z + FLOOR_T
KICK_Z0 = CHIP_Z0 + FLANGE_T
CHIP_AXIS_Z = CHIP_Z0 + FLANGE_T / 2
KICK_AXIS_Z = KICK_Z0 + FLANGE_T / 2
STACK_TOP = KICK_Z0 + FLANGE_T
WALL_X0 = BOB_X0 - REAR_WALL_T - STOP_T  # back face of the TPU damper, which sits behind the rear wall
# plunger at rest: steel tail sits STROKE + stop plate behind the damper
STOP_PLATE = (3.0, 24.0, 10.0)  # x, y, z of the aluminum stop screwed to the tail (bigger than the bore)
STEEL_X0 = WALL_X0 - STROKE  # kick steel tail at rest; its stop plate (behind it) hits the damper after STROKE
STEEL_X0_CHIP = WALL_X0 - STROKE_CHIP
ALU_X1 = KICK_FACE_X - BOOT_T  # plunger front at rest (both plungers)
MODULE_X0 = STEEL_X0 - STOP_PLATE[0]
CHIP_STEEL_OFFSET = STROKE - STROKE_CHIP  # chip steel sits this much closer to the coil center

# chip wedge: 45 deg face that touches the ball at the point whose normal points forward-up at 45 deg
CHIP_DEG = 45.0
CHIP_CONTACT_X = BALL_X - BALL_R * math.cos(math.radians(CHIP_DEG))
CHIP_CONTACT_Z = BALL_R - BALL_R * math.sin(math.radians(CHIP_DEG))
WEDGE_Z0 = 1.5  # ground clearance of the wedge
WEDGE_W = 24.0

M3 = 3.4

STEEL = Color(0.55, 0.57, 0.6)
ALU = Color(0.8, 0.82, 0.85)
COPPER = Color(0.78, 0.45, 0.2)
PRINT = Color(0.2, 0.45, 0.75)
TPU = Color(0.15, 0.15, 0.15)


def _box(x0, x1, y0, y1, z0, z1) -> Part:
    return Pos(x0, y0, z0) * Box(x1 - x0, y1 - y0, z1 - z0, align=(Align.MIN, Align.MIN, Align.MIN))


def bobbin(z0: float) -> Part:
    """Printed bobbin (PA, PC or PETG): rectangular tube with two flanges and a wire exit slot in the rear flange."""
    tube_w, tube_t = BORE_W + 2 * WALL, BORE_T + 2 * WALL
    zc = z0 + FLANGE_T / 2
    body = _box(BOB_X0, BOB_X1, -tube_w / 2, tube_w / 2, zc - tube_t / 2, zc + tube_t / 2)
    for x in (BOB_X0, BOB_X1 - FLANGE):
        body += _box(x, x + FLANGE, -FLANGE_W / 2, FLANGE_W / 2, z0, z0 + FLANGE_T)
    body -= _box(BOB_X0 - 1, BOB_X1 + 1, -BORE_W / 2, BORE_W / 2, zc - BORE_T / 2, zc + BORE_T / 2)
    # wire exit: slot from the tube to the flange edge, on the +Y side of the rear flange
    body -= _box(BOB_X0 - 1, BOB_X0 + FLANGE + 1, tube_w / 2 - 0.2, FLANGE_W / 2 + 1, zc - 0.6, zc + 0.6)
    return body


def winding(z0: float) -> Part:
    zc = z0 + FLANGE_T / 2
    w = _box(BOB_X0 + FLANGE, BOB_X1 - FLANGE, -COIL_W / 2, COIL_W / 2, zc - COIL_T / 2, zc + COIL_T / 2)
    tube_w, tube_t = BORE_W + 2 * WALL, BORE_T + 2 * WALL
    return w - _box(BOB_X0, BOB_X1, -tube_w / 2, tube_w / 2, zc - tube_t / 2, zc + tube_t / 2)


CRADLE_Y = FLANGE_W / 2 + SIDE_T
EAR_W = 8.0  # mounting ears on each side; robot_v5 puts them at the top of the cradle and hangs it from the divider
EAR_SETBACK = 14.0  # front ears stay behind the dribbler side plates


def ear_x():
    return (BOB_X0 - REAR_WALL_T + 2, BOB_X1 - EAR_SETBACK - EAR_W)


def cradle(plate_top_z: float) -> Part:
    """Printed cradle: floor, two side walls with flange slots, rear wall with plunger windows, 4 ears to the base plate."""
    x0, x1 = BOB_X0 - REAR_WALL_T, BOB_X1
    c = _box(x0, x1, -CRADLE_Y, CRADLE_Y, FLOOR_Z, STACK_TOP)
    # pocket for the bobbin stack
    c -= _box(BOB_X0, x1 + 1, -FLANGE_W / 2 - 0.2, FLANGE_W / 2 + 0.2, CHIP_Z0, STACK_TOP + 1)
    # windows for the plungers through the rear wall
    for zc in (CHIP_AXIS_Z, KICK_AXIS_Z):
        c -= _box(x0 - 1, BOB_X0, -BORE_W / 2 - 0.2, BORE_W / 2 + 0.2, zc - BORE_T / 2 - 0.2, zc + BORE_T / 2 + 0.2)
    # side windows over the windings: lighter, lets the varnished coils breathe
    for s in (-1, 1):
        c -= _box(BOB_X0 + FLANGE + 4, BOB_X1 - FLANGE - 4, s * CRADLE_Y - 3 if s > 0 else -CRADLE_Y - 1,
                  s * CRADLE_Y + 1 if s > 0 else -CRADLE_Y + 3, CHIP_Z0 + 3, STACK_TOP - 3)
    # mounting ears
    for s in (-1, 1):
        for x in ear_x():
            ear = _box(x, x + EAR_W, s * CRADLE_Y if s > 0 else -CRADLE_Y - EAR_W,
                       s * CRADLE_Y + EAR_W if s > 0 else -CRADLE_Y, plate_top_z, plate_top_z + 3)
            ear -= Pos(x + EAR_W / 2, s * (CRADLE_Y + EAR_W / 2), plate_top_z) * Cylinder(M3 / 2, 10)
            c += ear
    return c


def clamp() -> Part:
    """Printed top clamp: bar across the stack, 2x M3 into the side walls."""
    w = 8.0
    c = Part()
    for x in (BOB_X0 + FLANGE / 2 - w / 2 + 2, BOB_X1 - FLANGE / 2 - w / 2 - 4):
        bar = _box(x, x + w, -CRADLE_Y, CRADLE_Y, STACK_TOP, STACK_TOP + 2.5)
        for s in (-1, 1):
            bar -= Pos(x + w / 2, s * (CRADLE_Y - SIDE_T / 2), STACK_TOP - 1) * Cylinder(1.7, 6)
        c += bar
    return c


def dampers() -> Part:
    """Printed TPU 95A pad screwed on the back of the rear wall (2x M3), one window per plunger: the stop plates land here."""
    d = _box(WALL_X0, WALL_X0 + STOP_T, -CRADLE_Y, CRADLE_Y, CHIP_Z0, STACK_TOP)
    for zc in (CHIP_AXIS_Z, KICK_AXIS_Z):
        d -= _box(WALL_X0 - 1, WALL_X0 + STOP_T + 1, -BORE_W / 2 - 0.2, BORE_W / 2 + 0.2, zc - BORE_T / 2 - 0.2, zc + BORE_T / 2 + 0.2)
    return d


def plunger(axis_z: float, dx: float = 0.0, chip: bool = False) -> tuple[Part, Part, Part]:
    """Steel tail + aluminum front (pinned and epoxied) + aluminum stop plate screwed to the tail. dx = travel."""
    x0 = (STEEL_X0_CHIP if chip else STEEL_X0) + dx
    steel = _box(x0, x0 + STEEL_LEN, -PLUNGER_W / 2, PLUNGER_W / 2, axis_z - PLUNGER_T / 2, axis_z + PLUNGER_T / 2)
    front = ALU_X1
    alu = _box(x0 + STEEL_LEN, front + dx, -PLUNGER_W / 2, PLUNGER_W / 2, axis_z - PLUNGER_T / 2, axis_z + PLUNGER_T / 2)
    sx, sy, sz = STOP_PLATE
    stop = _box(x0 - sx, x0, -sy / 2, sy / 2, axis_z - sz / 2, axis_z + sz / 2)
    return steel, alu, stop


BOOT_Y = 15.0
BOOT_Z0 = CHIP_AXIS_Z + PLUNGER_T / 2 + 2.5  # clears the chip wedge
BOOT_Z1 = KICK_AXIS_Z + PLUNGER_T / 2  # flush with the top of the kick plunger


def boot(dx: float = 0.0) -> Part:
    """Kick boot: 3 mm aluminum plate (or printed PA-CF for tests) with a tab on top of the plunger, 2x M3."""
    x = KICK_FACE_X - BOOT_T + dx
    b = _box(x, x + BOOT_T, -BOOT_Y, BOOT_Y, BOOT_Z0, BOOT_Z1)
    return b


def chip_wedge(dx: float = 0.0) -> Part:
    """Chip boot: printed PA-CF (tests) or aluminum block screwed to the chip plunger front, 45 deg face toward the ball."""
    x_back = KICK_FACE_X - BOOT_T  # same plane as the kick boot back
    z1 = CHIP_AXIS_Z + PLUNGER_T / 2
    # face line through the contact point: x + z = CHIP_CONTACT_X + CHIP_CONTACT_Z (for 45 deg)
    c = CHIP_CONTACT_X + CHIP_CONTACT_Z
    # front cut at FRONT_X: the toe under the ball would otherwise reach x 75 and count in the 20% ball coverage
    big = _box(x_back, min(c - WEDGE_Z0 + 1, FRONT_X), -WEDGE_W / 2, WEDGE_W / 2, WEDGE_Z0, z1)
    cut = Pos(c, 0, 0) * Rot(Y=45) * Box(100, 100, 100, align=(Align.CENTER, Align.CENTER, Align.MIN))  # half-space x + z > c
    w = big - cut
    assert FRONT_X - c < CHIP_CONTACT_Z - 1.0  # the cut leaves at least 1 mm of 45 deg face below the contact point
    return Pos(dx, 0, 0) * w


def kicker_module(plate_top_z: float, kick_dx: float = 0.0, chip_dx: float = 0.0) -> Compound:
    parts = []

    def add(p, label, color):
        p.label, p.color = label, color
        parts.append(p)

    add(bobbin(CHIP_Z0), "bobbin_chip", PRINT)
    add(bobbin(KICK_Z0), "bobbin_kick", PRINT)
    add(winding(CHIP_Z0), "coil_chip", COPPER)
    add(winding(KICK_Z0), "coil_kick", COPPER)
    add(cradle(plate_top_z), "cradle", PRINT)
    add(clamp(), "clamp", PRINT)
    add(dampers(), "dampers", TPU)
    for name, z, dx, chip in (("kick", KICK_AXIS_Z, kick_dx, False), ("chip", CHIP_AXIS_Z, chip_dx, True)):
        steel, alu, stop = plunger(z, dx, chip)
        add(steel, f"plunger_{name}_steel", STEEL)
        add(alu, f"plunger_{name}_alu", ALU)
        add(stop, f"stop_{name}", ALU)
    add(boot(kick_dx), "boot_kick", ALU)
    add(chip_wedge(chip_dx), "wedge_chip", ALU)
    return Compound(label="kicker", children=parts)


if __name__ == "__main__":
    from sslcad import build

    print(f"ball x {BALL_X:.2f}, bar z {BAR_Z:.2f}, kick face x {KICK_FACE_X:.2f}, coverage {COVERAGE:.1%}")
    print(f"coil outside {COIL_W:.2f} x {COIL_T:.2f}, flange {FLANGE_W:.2f} x {FLANGE_T:.2f}, stack top z {STACK_TOP:.2f}")
    print(f"kick axis z {KICK_AXIS_Z:.2f}, chip axis z {CHIP_AXIS_Z:.2f}, module x {MODULE_X0:.2f} .. {KICK_FACE_X:.2f}")
    m = kicker_module(7.0)
    for c in m.children:
        assert c.is_valid, c.label
    build(m, "kicker")
