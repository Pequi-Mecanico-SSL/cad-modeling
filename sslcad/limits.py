"""RoboCup SSL robot size rules. Units are mm, robot centered on the Z axis with the floor at Z=0."""

from build123d import Align, Compound, Cylinder, Shape

ROBOT_MAX_DIAMETER = 180.0
ROBOT_MAX_HEIGHT = 150.0


def check_robot_envelope(shape: Shape, tol: float = 1e-3) -> None:
    """Raise if any material lies outside the 180 mm x 150 mm robot cylinder."""
    envelope = Cylinder(
        ROBOT_MAX_DIAMETER / 2, ROBOT_MAX_HEIGHT, align=(Align.CENTER, Align.CENTER, Align.MIN)
    )
    # solid by solid: one boolean on a compound of touching solids can drop a solid whole (seen with a part
    # resting on its PCB: the cut kept all of it "outside")
    r2 = (ROBOT_MAX_DIAMETER / 2) ** 2
    parts = []
    for s in shape.solids():
        b = s.bounding_box()
        corners = [(x, y) for x in (b.min.X, b.max.X) for y in (b.min.Y, b.max.Y)]
        if b.min.Z >= 0 and b.max.Z <= ROBOT_MAX_HEIGHT and all(x * x + y * y <= r2 for x, y in corners):
            continue
        cut = s - envelope
        if cut is not None and cut.volume > tol:
            parts.append(cut)
    outside = Compound(parts)
    if outside.volume > tol:
        bb = outside.bounding_box()
        raise ValueError(
            f"{outside.volume:.2f} mm^3 outside the robot envelope, "
            f"between ({bb.min.X:.1f}, {bb.min.Y:.1f}, {bb.min.Z:.1f}) "
            f"and ({bb.max.X:.1f}, {bb.max.Y:.1f}, {bb.max.Z:.1f})"
        )
