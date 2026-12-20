"""A-Team style omni wheel (Ø60 x 10 mm, 21 O-ring rollers), our build of it.

Frame: axis along Z, origin at the wheel center on its mid-plane, motor side toward -Z.
Sources: A-Team 2025 TDP (Ø60 mm, 10 mm thick, 3D-printed base, aluminum cover plate, wheel adapter, 21 rollers);
our purchase list (O-ring NBR OD10 x ID6 x CS2 on Ø2 mm stainless pins, M2 screws and inserts). The A-Team Onshape
model (document 75f8983195cd6d66fab4fcd9, "OmniWheel") needs a login to export; the roller layout here is assumed:
two staggered rows, so 21 rollers of Ø10 fit on a 60 mm wheel.
"""

import math

from build123d import Color, Compound, Cylinder, Pos, Rot, Torus

DIAMETER = 60.0  # TDP
WIDTH = 10.0  # TDP
ROLLERS = 21  # TDP
ORING_OD, ORING_CS = 10.0, 2.0  # purchase list
ROLLER_CORE_D = 6.0  # assumed: printed spool under the O-ring (O-ring ID)
ROLLER_LEN = 4.0  # assumed
ROW_OFFSET = 2.6  # assumed: two rows, ±2.6 mm from the mid-plane
PITCH_R = DIAMETER / 2 - ORING_OD / 2  # roller axis radius
HUB_D = 44.0  # assumed: printed base inside the roller ring
PLATE_T = 1.5  # aluminum cover plates
BORE = 4.0  # motor shaft, via the adapter


def ateam_wheel() -> Compound:
    parts = []
    base = Cylinder(HUB_D / 2, WIDTH - 2 * PLATE_T) - Cylinder(BORE / 2 + 2.0, WIDTH)
    base.label, base.color = "base", Color(0.2, 0.2, 0.22)
    parts.append(base)
    for s in (-1, 1):
        plate = Pos(Z=s * (WIDTH / 2 - PLATE_T / 2)) * (Cylinder(HUB_D / 2 + 3.0, PLATE_T) - Cylinder(BORE / 2 + 2.0, 2 * PLATE_T))
        plate.label, plate.color = f"cover_{'out' if s > 0 else 'in'}", Color(0.75, 0.77, 0.8)
        parts.append(plate)
    adapter = Pos(Z=-WIDTH / 2) * (Cylinder(BORE / 2 + 2.0, WIDTH + 2.0) - Cylinder(BORE / 2, WIDTH + 3))
    adapter.label, adapter.color = "adapter", Color(0.75, 0.77, 0.8)
    parts.append(adapter)
    rollers = None
    for i in range(ROLLERS):
        a = 360.0 * i / ROLLERS
        z = ROW_OFFSET if i % 2 else -ROW_OFFSET
        # roller axis tangent to the pitch circle
        place = Rot(Z=a) * Pos(PITCH_R, 0, z) * Rot(X=90)
        oring = place * Torus((ORING_OD - ORING_CS) / 2, ORING_CS / 2)
        core = place * Cylinder(ROLLER_CORE_D / 2, ROLLER_LEN)
        r = oring + core
        rollers = r if rollers is None else rollers + r
    rollers.label, rollers.color = "rollers", Color(0.1, 0.1, 0.1)
    parts.append(rollers)
    return Compound(label="ateam_wheel", children=parts)


if __name__ == "__main__":
    from sslcad import build

    w = ateam_wheel()
    assert all(c.is_valid for c in w.children)
    bb = w.bounding_box()
    assert abs(bb.size.X - DIAMETER) < 0.2 and abs(bb.size.Y - DIAMETER) < 0.2, bb
    build(w, "ateam_wheel")
