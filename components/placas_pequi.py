"""Our single-sided boards (KiCad projects in pequi-ssl/placas): AS5047P encoder, CAN bridge, power board.

Each board comes from reference/placas/<board>.json (footprint courtyards exported from KiCad by
placas/exportar_3d.py) with every footprint as a box of its courtyard and the height below.
Frame: x = kicad x, y = kicad y, board from Z=0 to PCB_T, copper side (F, SMD parts) at Z<0, THT bodies (B side)
above Z=PCB_T: the board as mounted, copper side down and bodies up. Keeping y = kicad y is what makes this frame
right-handed with Z toward the B side (seen from above, the board looks mirrored against KiCad's front view).
"""

import json
from pathlib import Path

from build123d import Align, Box, Color, Compound, Polygon, Pos, Rot, extrude

PCB_T = 1.6
REF = Path(__file__).resolve().parent.parent / "reference" / "placas"

HEIGHT = {  # mm off the board
    "Fuse_Bourns_MF-RG500": 22.0,  # assumed: radial MF-R500 standing
    "AMASS_XT30PW-F_1x02_P2.50mm_Horizontal": 10.2,  # assumed: XT30 right-angle housing height
    "PinSocket_2x14_P2.54mm_Vertical": 8.5,  # 2.54 mm female header, standard height
    "PinHeader_2x14_P2.54mm_Horizontal": 5.1,  # two rows of a right-angle header (plugs added in the assembly)
    "PinHeader_1x07_P2.54mm_Vertical": 22.0,  # assumed: header 8.5 + Dupont housing + wire bend
    "MinIMU-9 v5": 4.72,  # Pololu drawing: 2.5 header plastic + 1.02 PCB + 1.2 parts
    "PMW3389DM-T3QU": 2.41,  # datasheet Figure 5: top of package 9.81, top of PCB 7.40 over the surface
    "SOT-23-5": 1.45, "R_1206_3216Metric": 0.7,
    "L_7.3x7.3_H4.5": 4.5,  # footprint name
    "SOT-23-6": 1.45, "SOIC-8_3.9x4.9mm_P1.27mm": 1.75, "TSSOP-14_4.4x5mm_P0.65mm": 1.2,  # datasheet
    "C_1206_3216Metric": 1.8, "C_0805_2012Metric": 1.4, "R_0805_2012Metric": 0.6,  # assumed
}
SKIP = ("MountingHole", "TestPoint", "SolderJumper", "SolderWire")


def board(name: str, without=(), up: str = "B") -> Compound:
    """up="B": THT bodies (B side) up, copper side down (frame y = kicad y). up="F": top side up, as seen in KiCad's
    front view (frame y = -kicad y); for boards assembled on the top (JLC) and mounted that way."""
    d = json.loads((REF / f"{name}.json").read_text())
    w, h = d["size"]
    if len(d.get("outline", [])) > 4:  # not a rectangle (the hat is an L)
        pcb = extrude(Polygon(*[(x, y) for x, y in d["outline"]], align=None), PCB_T)
    else:
        pcb = Box(w, h, PCB_T, align=(Align.MIN, Align.MIN, Align.MIN))
    pcb.label, pcb.color = "pcb", Color(0.75, 0.55, 0.2)
    kids = [pcb]
    for p in d["parts"]:
        if p["footprint"].startswith(SKIP) or p["ref"] in without:
            continue
        x0, y0, x1, y1 = p["box"]
        top = p["side"] == "B"
        bx = Pos((x0 + x1) / 2, (y0 + y1) / 2, PCB_T if top else 0) * Box(
            x1 - x0, y1 - y0, HEIGHT[p["footprint"]], align=(Align.CENTER, Align.CENTER, Align.MIN if top else Align.MAX))
        bx.label, bx.color = p["ref"], Color(0.2, 0.2, 0.2) if top else Color(0.1, 0.3, 0.1)
        kids.append(bx)
    if up == "F":
        kids = [Pos(0, 0, PCB_T) * Rot(X=180) * k for k in kids]
    c = Compound(children=kids)
    c.label = name
    return c


def size(name: str) -> tuple[float, float]:
    return tuple(json.loads((REF / f"{name}.json").read_text())["size"])


if __name__ == "__main__":
    for n in ("as5047p", "hat", "energia", "pmw3389"):
        b = board(n)
        assert b.is_valid
        bb = b.bounding_box()
        print(n, [round(v, 2) for v in (bb.min.X, bb.max.X, bb.min.Y, bb.max.Y, bb.min.Z, bb.max.Z)])
