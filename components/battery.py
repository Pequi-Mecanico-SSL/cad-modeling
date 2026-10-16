"""GNB (Gaoneng) 6S 1500 mAh 160C LiHV battery, from the RaceDayQuads and Pyrodrone listings and the photos in reference/battery.

Frame: pack centered on the Z axis, bottom at Z=0, length along X, leads leaving the +X end face.
The listings disagree on the cross-section (41 x 38 vs 39 x 38 mm), so the pack uses the larger value of each.
The leads are flexible and not modeled; LEAD_EXIT is the space the wire roots need before they can bend.
"""

from build123d import Align, Box, Color, Compound, Pos, fillet

from sslcad import build

PACK_SIZE = (80.0, 39.0, 41.0)  # datasheet, larger value of the two listings for each side
EDGE_RADIUS = 3.0  # photo, rounded end caps
WEIGHT = 231.0  # datasheet, g

DISCHARGE_LEAD_LENGTH = 85.0  # datasheet, 12 AWG to the XT60 female
BALANCE_LEAD_LENGTH = 40.0  # datasheet, to the 7-pin JST-XH plug
LEAD_EXIT = (12.0, 20.0, 14.0)  # photo; out of the end face, across, and down from the top
LEAD_EXIT_TOP_GAP = 3.0  # photo, from the top of the pack to the top of the leads


def battery() -> Compound:
    pack = Box(*PACK_SIZE, align=(Align.CENTER, Align.CENTER, Align.MIN))
    pack = fillet(pack.edges(), EDGE_RADIUS)
    pack.label, pack.color = "pack", Color(0.95, 0.85, 0.2)

    top = PACK_SIZE[2] - LEAD_EXIT_TOP_GAP
    leads = Pos(PACK_SIZE[0] / 2, 0, top) * Box(*LEAD_EXIT, align=(Align.MIN, Align.CENTER, Align.MAX))
    leads.label, leads.color = "lead_exit", Color(0.8, 0.15, 0.1)
    return Compound(label="battery", children=[pack, leads])


if __name__ == "__main__":
    b = battery()
    assert all(c.is_valid for c in b.children)
    bb = b.children[0].bounding_box()
    assert all(abs(s - e) < 1e-6 for s, e in zip((bb.size.X, bb.size.Y, bb.size.Z), PACK_SIZE))
    assert abs(bb.min.Z) < 1e-6
    build(b, "battery")
