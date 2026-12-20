"""1404 2750KV outrunner (RCInpower Smoox Plus class), the dribbler motor.

Frame: axis along Z, origin on the axis at the mounting face of the base (stator side), bell and shaft toward +Z.
Sources: store listings (Ø19.2 x 13.1 mm, 9 g, 4-6S, M2 mount on a 9 x 9 mm square, Ø1.5 mm shaft). Bell/base split,
boss and shaft lengths are assumed from photos of the class; a vendor STEP (e.g. GrabCAD "1404 motor" by
craftedkwads) needs a login.
"""

import math

from build123d import Color, Compound, Cylinder, Pos

DIAMETER = 19.2  # listing
LENGTH = 13.1  # listing, base face to bell top
BASE_D, BASE_T = 17.0, 2.5  # assumed
MOUNT_SQUARE = 9.0  # listing, 4x M2
BELL_D = DIAMETER
BOSS_D, BOSS_H = 5.0, 1.5  # assumed: hub on the bell top (T-mount, 2x M1.4 on Ø5 to clamp the coupler)
SHAFT_D, SHAFT_EXT = 1.5, 2.0  # listing / assumed


def mount_holes():
    s = MOUNT_SQUARE / 2
    return [(x * s / math.sqrt(1), y * s) for x in (-1, 1) for y in (-1, 1)]


def motor_1404() -> Compound:
    base = Pos(Z=BASE_T / 2) * Cylinder(BASE_D / 2, BASE_T)
    for x, y in mount_holes():
        base -= Pos(x, y, BASE_T / 2) * Cylinder(1.0, BASE_T + 1)
    base.label, base.color = "base", Color(0.2, 0.2, 0.22)
    bell_h = LENGTH - BASE_T - BOSS_H
    bell = Pos(Z=BASE_T + bell_h / 2) * Cylinder(BELL_D / 2, bell_h)
    bell += Pos(Z=LENGTH - BOSS_H / 2) * Cylinder(BOSS_D / 2, BOSS_H)
    bell.label, bell.color = "bell", Color(0.15, 0.35, 0.6)
    shaft = Pos(Z=LENGTH + SHAFT_EXT / 2) * Cylinder(SHAFT_D / 2, SHAFT_EXT)
    shaft.label, shaft.color = "shaft", Color(0.75, 0.77, 0.8)
    return Compound(label="motor_1404", children=[base, bell, shaft])


if __name__ == "__main__":
    from sslcad import build

    m = motor_1404()
    assert all(c.is_valid for c in m.children)
    bb = m.bounding_box()
    assert abs(bb.size.X - DIAMETER) < 0.05 and abs(bb.max.Z - (LENGTH + SHAFT_EXT)) < 0.05
    build(m, "motor_1404", export=False)
