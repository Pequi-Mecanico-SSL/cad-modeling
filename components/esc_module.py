"""ESC as mounted in the robot: the B-G431B-ESC1 with its male XT90I on the battery pads and its MR60 on the motor pads.

Frame: the ESC's (components.esc). The XT90I leaves the -Y edge and the MR60 the +Y edge, both mating outward.
"""

from build123d import Align, Box, Compound, Pos, Rot

from components import esc as e
from components import mr60 as m
from components import xt90i as x
from sslcad import build, instance

# The ESC is the load, so it gets the male side; the cups' flat faces lie on the pads
XT90I_ON_ESC = Pos(0, -e.ESC_SIZE[1] / 2, e.PCB_THICKNESS) * Rot(X=90)
# Pins lying on the pads with their roots at the board edge, contacts along X
MR60_X = sum(px for px, _ in e.MOTOR_PADS) / len(e.MOTOR_PADS)
MR60_ON_ESC = Pos(MR60_X, e.ESC_SIZE[1] / 2, e.PCB_THICKNESS + m.PIN_DIAMETER / 2) * Rot(X=-90) * Rot(Z=90)


def esc_module(with_stlink: bool = True) -> Compound:
    return Compound(
        label="esc_module",
        children=[e.esc(with_stlink), instance(x.xt90i(), XT90I_ON_ESC), instance(m.mr60(), MR60_ON_ESC)],
    )


def _pad(center: tuple[float, float], size: tuple[float, float]):
    return Pos(*center, e.PCB_THICKNESS) * Box(*size, 0.2, align=(Align.CENTER, Align.CENTER, Align.MIN))


if __name__ == "__main__":
    module = esc_module()
    board, xt90i, mr60 = module.children
    contacts = instance(xt90i.children[1], xt90i.location)
    for pad in e.POWER_PADS:
        assert (o := contacts & _pad(pad, e.POWER_PAD_SIZE)) and o.volume > 0.1, f"no XT90I cup on the pad at {pad}"
    for pad in e.MOTOR_PADS:
        assert (o := mr60 & _pad(pad, e.MOTOR_PAD_SIZE)) and o.volume > 0.1, f"no MR60 pin on the pad at {pad}"

    connectors = [instance(c, xt90i.location) for c in xt90i.children] + [mr60]
    for part in board.children:
        placed = instance(part, board.location)
        for c in connectors:
            clash = c & placed
            assert clash is None or clash.volume < 1e-3, f"{c.label} hits {part.label}"
    build(module, "esc_module", export=False)
