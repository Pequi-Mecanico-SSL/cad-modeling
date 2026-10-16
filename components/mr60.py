"""Amass MR60PB-M 3-pin motor phase connector (PCB male), from the team's candidate STEP.

Frame: the STEP's own; contacts along Y, pins toward -Z with their roots at Z=0, mating face toward +Z.
"""

from build123d import Color, Shape

from sslcad import build, instance, load_step

STEP = "mechanics/references/candidates/mr60pb-m-g-y-3pin"

PIN_PITCH = 5.6  # STEP
PIN_DIAMETER = 3.0  # STEP
PIN_LENGTH = 3.4  # STEP
FLANGE_SIZE = (9.1, 20.3)  # STEP
HEIGHT = 13.9  # STEP, pin roots to mating face
MATING_CLEARANCE = 30.0  # assumed, female plug plus the motor cable bend


def mr60() -> Shape:
    c = instance(load_step(STEP))
    c.label, c.color = "mr60", Color(0.95, 0.75, 0.1)
    return c


if __name__ == "__main__":
    c = mr60()
    assert c.is_valid
    bb = c.bounding_box()
    assert abs(bb.size.X - FLANGE_SIZE[0]) < 1e-6 and abs(bb.size.Y - FLANGE_SIZE[1]) < 1e-6
    assert abs(bb.min.Z + PIN_LENGTH) < 1e-6 and abs(bb.max.Z - HEIGHT) < 1e-6
    build(c, "mr60", export=False)
