"""Our single-sided boards (KiCad projects in pequi-ssl/placas): AS5047P encoder, CAN bridge, power board, kicker board.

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
    "Fuse_Bourns_MF-R400": 24.8,  # Bourns MF-R400 em pé (mfr.pdf: corpo 14,4 x 24,8 mm)
    "Fuse_Bourns_MF-RG500": 24.8,  # o mesmo nas placas antigas
    "PinSocket_2x14_P2.54mm_Vertical": 8.5,  # 2.54 mm female header, standard height
    "PinHeader_2x14_P2.54mm_Horizontal": 5.1,  # two rows of a right-angle header (plugs added in the assembly)
    "PinHeader_1x07_P2.54mm_Vertical": 22.0,  # assumed: header 8.5 + Dupont housing + wire bend
    "MinIMU-9 v5": 4.72,  # Pololu drawing: 2.5 header plastic + 1.02 PCB + 1.2 parts
    "PMW3389DM-T3QU": 2.41,  # datasheet Figure 5: top of package 9.81, top of PCB 7.40 over the surface
    "SOT-23-5": 1.45, "R_1206_3216Metric": 0.7,
    "L_7.3x7.3_H4.5": 4.5,  # footprint name
    "SOT-23-6": 1.45, "SOIC-8_3.9x4.9mm_P1.27mm": 1.75, "TSSOP-14_4.4x5mm_P0.65mm": 1.2,  # datasheet
    "C_1206_3216Metric": 1.8, "C_0805_2012Metric": 1.4, "R_0805_2012Metric": 0.6,  # assumed
    # chute (kicker board)
    "ETD29_14P_Horizontal": 26.0,  # assumed envelope of the hand-wound ETD29 (pequi-ssl/placas/modelos_3d.py)
    "CP_Radial_D10.0mm_P5.00mm": 20.0,  # assumed 470 uF 35 V, 10 x 16-20
    "JST_XH_B2B-XH-A_1x02_P2.50mm_Vertical": 12.0, "JST_XH_B3B-XH-A_1x03_P2.50mm_Vertical": 12.0,  # assumed: mated plug + wires
    "TO-263-2": 4.6, "Texas_HSOP-8-1EP_3.9x4.9mm_P1.27mm": 1.7, "HVSSOP-8-1EP_3x3mm_P0.65mm_TI_DGN0008C": 1.1, "LQFP-100_14x14mm_P0.5mm": 1.6, "TDSON-8-1": 1.1,  # datasheet
    "MSOP-10-1EP_3x3mm_P0.5mm_EP1.68x1.88mm": 1.1, "SOT-363_SC-70-6": 1.1, "SOT-23": 1.2,  # datasheet
    "D_SMA": 2.4, "D_SMB": 2.5, "D_SMC": 2.6, "D_SOD-123F": 1.1, "Crystal_SMD_3225-4Pin_3.2x2.5mm": 0.8,  # datasheet
    "SW_Push_1P1T_XKB_TS-1187A": 1.5, "R_2512_6332Metric": 0.7,  # datasheet
    "C_0603_1608Metric": 0.9, "R_0603_1608Metric": 0.5, "L_0603_1608Metric": 0.9, "Fuse_0603_1608Metric": 0.9,  # assumed
    "R_0402_1005Metric": 0.4, "Fio_SMD_1x02_P2.6mm": 0.1,  # kicker: R121 0402, kill wire pads (bottom side)
    "LED_0603_1608Metric": 0.8, "LED_0805_2012Metric": 1.0,  # assumed
    "TO-252-2": 2.4, "D_SOD-123": 1.35, "D_SOD-323": 1.1,  # datasheet (IRFR420 DPAK, BZT52 SOD-123, zener SOD-323)
    "L_Coilcraft_XAL7070": 7.1,  # kicker 3V3 buck inductor (Coilcraft XAL7070, 7.1 mm max)
    "R_Cimento_5W_Vertical": 30.0,
    # esc2_roda (STSPIN32G4 wheel ESC)
    "L_Sunlord_SWPA4030S": 3.0, "QFN-64-1EP_9x9mm_P0.5mm_EP4.1x4.1mm": 1.0, "VSON-8_3.3x3.3mm_P0.65mm_NexFET": 1.05,
    "TSSOP-8_4.4x3mm_P0.65mm": 1.2, "C_0402_1005Metric": 0.55,
    # carrier (CM5): o courtyard do DF40 A+B é o contorno da CM5 (40 x 55): módulo + pilha de 1,5 mm; o dissipador é à parte
    "DF40C-200DS-D4-OK": 4.7, "M2_NGFF_KEY_E_1": 4.2,  # assumed: cartão 2230 no espaçador
    "FH35C_31P_0_6SHW": 1.2, "U.FL_Hirose_U.FL-R-SMT-1_Vertical": 1.25, "USB_C_Receptacle_HRO_TYPE-C-31-M-12": 3.31,  # datasheet / assumed (FH35C)
    "Wio-LR2021_V1": 2.8,  # Seeed: 17,07 x 10,42 x 2,8
    "LGA-14_3x2.5mm_P0.5mm_LayoutBorder3x4y": 0.86, "WSON-12-1EP_3x3mm_P0.5mm_EP1.5x2.5mm": 0.8, "SOT-323_SC-70": 1.1,  # datasheet
    "JST_SH_SM02B-SRSS-TB_1x02-1MP_P1.00mm_Horizontal": 5.0,  # assumed: com o plugue  # datasheet / IPC max  # Yageo SQM500 vertical: 25 mm body 4-5 mm off the board (dump resistors R108/R125)
    "CP_Radial_D30.0mm_P10.00mm_SnapIn": 27.0,  # 680 uF 200 V, lata de 25 mm + tolerância
    "Molex_Micro-Fit_3.0_43045-0412_2x02_P3.00mm_Vertical": 25.0,  # assumed: plugue encaixado + curva dos fios (face de baixo)
    "PinHeader_1x07_P2.54mm_Vertical_SMD_Pin1Left": 22.0,  # assumed: como o THT: Dupont + curva dos fios (face de baixo)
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
    for n in ("as5047p", "hat", "energia", "pmw3389", "chute", "esc2_roda", "esc2_driblador", "carrier"):
        b = board(n)
        assert b.is_valid
        bb = b.bounding_box()
        print(n, [round(v, 2) for v in (bb.min.X, bb.max.X, bb.min.Y, bb.max.Y, bb.min.Z, bb.max.Z)])
