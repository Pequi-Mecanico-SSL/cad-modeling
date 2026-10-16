"""XL4015 5 A buck converter module (6S to 5 V for the Raspberry Pi), from the store listing and photos in reference/xl4015.

Frame: PCB bottom at Z=0, component side up, origin at the board center, input on the -X side and the + pads on the +Y edge.
Values marked "photo" are scaled from reference/xl4015/top.jpg using the 54 mm board length (~±0.3 mm).
Only the tall parts are modeled; the wires solder into the corner pads from either side.
"""

from build123d import (
    Align,
    Box,
    BuildPart,
    BuildSketch,
    Circle,
    Color,
    Compound,
    Cylinder,
    Locations,
    Mode,
    Pos,
    Rectangle,
    Rot,
    extrude,
)

from sslcad import build

PCB_SIZE = (54.0, 24.0)  # datasheet
PCB_THICKNESS = 1.6  # assumed
HEIGHT = 17.0  # datasheet, overall
MOUNT_HOLES = [(-17.6, 9.7), (17.1, -10.2)]  # photo, diagonal
MOUNT_HOLE_DIAMETER = 3.0  # photo
WIRE_PADS = {"in+": (-25.1, 10.3), "in-": (-25.1, -10.4), "out+": (25.3, 10.3), "out-": (25.3, -10.4)}  # photo

CAP_CENTERS = [(-22.2, -0.2), (23.5, -0.6)]  # photo, both overhang the short edges slightly
CAP_DIAMETER = 10.0  # photo
CAP_HEIGHT = 10.5  # assumed, 220 uF 50 V SMD can
TRIMMER_CENTER = (-2.7, 9.4)  # photo
TRIMMER_SIZE = (9.5, 4.8, 10.0)  # datasheet, 3296W
COIL_CENTER = (6.4, -2.2)  # photo, toroid standing on edge with its axis along Y
COIL_DIAMETER = HEIGHT - PCB_THICKNESS  # the tallest part
COIL_WIDTH = 8.9  # photo
IC_CENTER = (-7.2, -3.6)  # photo, TO-263-5 including its leads
IC_SIZE = (10.2, 15.0, 4.6)  # photo


def pcb():
    with BuildPart() as part:
        with BuildSketch():
            Rectangle(*PCB_SIZE)
            with Locations(*MOUNT_HOLES):
                Circle(MOUNT_HOLE_DIAMETER / 2, mode=Mode.SUBTRACT)
        extrude(amount=PCB_THICKNESS)
    return part.part


def xl4015() -> Compound:
    board = pcb()
    board.label, board.color = "pcb", Color(0.1, 0.25, 0.6)
    up = (Align.CENTER, Align.CENTER, Align.MIN)
    top = PCB_THICKNESS

    caps = [Pos(x, y, top) * Cylinder(CAP_DIAMETER / 2, CAP_HEIGHT, align=up) for x, y in CAP_CENTERS]
    caps = caps[0] + caps[1]
    trimmer = Pos(*TRIMMER_CENTER, top) * Box(*TRIMMER_SIZE, align=up)
    coil = Pos(*COIL_CENTER, top + COIL_DIAMETER / 2) * Rot(X=90) * Cylinder(COIL_DIAMETER / 2, COIL_WIDTH)
    ic = Pos(*IC_CENTER, top) * Box(*IC_SIZE, align=up)

    children = [board]
    for part, label, color in (
        (caps, "capacitors", Color(0.75, 0.75, 0.78)),
        (trimmer, "trimmer", Color(0.2, 0.35, 0.85)),
        (coil, "coil", Color(0.85, 0.5, 0.2)),
        (ic, "ic", Color(0.15, 0.15, 0.15)),
    ):
        part.label, part.color = label, color
        children.append(part)
    return Compound(label="xl4015", children=children)


if __name__ == "__main__":
    m = xl4015()
    assert all(c.is_valid for c in m.children)
    bb = m.children[0].bounding_box()
    assert abs(bb.size.X - PCB_SIZE[0]) < 1e-6 and abs(bb.size.Y - PCB_SIZE[1]) < 1e-6
    assert abs(m.bounding_box().max.Z - HEIGHT) < 1e-6
    build(m, "xl4015")
