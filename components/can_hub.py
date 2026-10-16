"""CAN star hub, hand-built on perfboard: five 2-pin JST-XH headers (the CAN HAT and the four ESCs) wired in parallel underneath.

Frame: PCB bottom at Z=0, component side up, origin at the board center, headers in a row along X.
Everything sits on the 2.54 mm perfboard grid, so the render's top view doubles as the build guide.
Header and plug dimensions come from the JST XH datasheet in reference/jst_xh.
"""

from build123d import (
    Align,
    Box,
    BuildPart,
    BuildSketch,
    Circle,
    Color,
    Compound,
    GridLocations,
    Locations,
    Mode,
    Pos,
    Rectangle,
    extrude,
)

from sslcad import build

GRID = 2.54  # perfboard pitch
HOLES = (20, 8)  # perfboard holes along X and Y
PCB_SIZE = (HOLES[0] * GRID, HOLES[1] * GRID)
PCB_THICKNESS = 1.6
PERF_HOLE_DIAMETER = 1.0  # assumed

HEADER_COUNT = 5
HEADER_SPACING = 4 * GRID  # leaves room for fingers between the plugs
PIN_ROW_Y = 1.5 * GRID
MOUNT_HOLES = [(-5.5 * GRID, -2.5 * GRID), (5.5 * GRID, -2.5 * GRID)]  # drilled out on perfboard holes
MOUNT_HOLE_DIAMETER = 3.2  # M3 clearance

# JST B2B-XH-A top-entry header and its mated XHP-2 plug
HEADER_SIZE = (7.4, 5.75, 7.0)  # datasheet
HEADER_PIN_TO_FRONT = 2.35  # datasheet, pin row to the -Y face
PIN_PITCH = 2.5  # datasheet, close enough to land on the 2.54 grid
PIN_TAIL = 3.4 - PCB_THICKNESS  # datasheet, below the board
PLUG_SIZE = (7.3, 5.7)  # datasheet
MATED_HEIGHT = 9.8  # datasheet, above the board
WIRE_CLEARANCE = 10.0  # assumed, above the plugs for the wires to bend
SOLDER_SIDE_DEPTH = 2.5  # assumed, pin tails plus the two bus wires underneath


def header_centers() -> list[tuple[float, float]]:
    first = -(HEADER_COUNT - 1) / 2 * HEADER_SPACING
    return [(first + i * HEADER_SPACING, PIN_ROW_Y) for i in range(HEADER_COUNT)]


def pcb():
    with BuildPart() as part:
        with BuildSketch():
            Rectangle(*PCB_SIZE)
            with GridLocations(GRID, GRID, *HOLES):
                Circle(PERF_HOLE_DIAMETER / 2, mode=Mode.SUBTRACT)
            with Locations(*MOUNT_HOLES):
                Circle(MOUNT_HOLE_DIAMETER / 2, mode=Mode.SUBTRACT)
        extrude(amount=PCB_THICKNESS)
    return part.part


def _row(size: tuple[float, float, float], z: float, y_min: float):
    boxes = [Pos(x, y_min, z) * Box(*size, align=(Align.CENTER, Align.MIN, Align.MIN)) for x, _ in header_centers()]
    return sum(boxes[1:], boxes[0])


def wire_keepout():
    """Space above the plugs for the wires leaving them."""
    return _row((*PLUG_SIZE, WIRE_CLEARANCE), PCB_THICKNESS + MATED_HEIGHT, PIN_ROW_Y - HEADER_PIN_TO_FRONT)


def can_hub() -> Compound:
    board = pcb()
    board.label, board.color = "pcb", Color(0.75, 0.6, 0.35)
    front = PIN_ROW_Y - HEADER_PIN_TO_FRONT
    headers = _row(HEADER_SIZE, PCB_THICKNESS, front)
    plugs = _row((*PLUG_SIZE, MATED_HEIGHT - HEADER_SIZE[2]), PCB_THICKNESS + HEADER_SIZE[2], front)
    span = (HEADER_COUNT - 1) * HEADER_SPACING + HEADER_SIZE[0]
    solder = Pos(0, PIN_ROW_Y, 0) * Box(span, 2 * GRID, SOLDER_SIDE_DEPTH, align=(Align.CENTER, Align.CENTER, Align.MAX))

    children = [board]
    for part, label, color in (
        (headers, "headers", Color(0.95, 0.95, 0.92)),
        (plugs, "plugs", Color(0.85, 0.85, 0.8)),
        (solder, "solder_side", Color(0.7, 0.7, 0.72)),
    ):
        part.label, part.color = label, color
        children.append(part)
    return Compound(label="can_hub", children=children)


if __name__ == "__main__":
    hub = can_hub()
    assert all(c.is_valid for c in hub.children)
    bb = hub.children[0].bounding_box()
    assert abs(bb.size.X - PCB_SIZE[0]) < 1e-6 and abs(bb.size.Y - PCB_SIZE[1]) < 1e-6
    hb = hub.children[1].bounding_box()
    assert hb.min.X > -PCB_SIZE[0] / 2 and hb.max.Y < PCB_SIZE[1] / 2, "a header hangs off the board"
    # Pins and mounting holes land on perfboard holes
    for x, y in [*MOUNT_HOLES, *((cx + dx, cy) for cx, cy in header_centers() for dx in (-GRID / 2, GRID / 2))]:
        for v, n in ((x, HOLES[0]), (y, HOLES[1])):
            i = v / GRID + (n - 1) / 2
            assert abs(i - round(i)) < 1e-9, f"({x}, {y}) is off the grid"
    # Screw heads (M3, Ø5.5) clear the headers
    for x, y in MOUNT_HOLES:
        assert y + 5.5 / 2 < hb.min.Y
    assert SOLDER_SIDE_DEPTH > PIN_TAIL
    build(hub, "can_hub")
