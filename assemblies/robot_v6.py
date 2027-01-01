"""Robot v6 (integrated): the v5 lower floor unchanged, the battery in the middle floor and deck B replaced by the round
Radxa CM5 carrier board (pequi-ssl/placas/carrier, routed board of 01/01/2027): kicker charger and its 4 x 680 uF / 200 V
snap-in capacitors standing on top, dribbler/kicker STSPIN32G4, LR2021 radio (U.FL, external antennas: not modelled),
IMU, M.2 key E slot and camera connector. The battery pigtail is soldered on the carrier (no separate power board). The
4 Micro-Fit of the wheel ESCs and the 2 optical sensor headers are on its bottom side.

uv run assemblies/robot_v6.py [esc1]
"""

import json
import math
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).parent))
from build123d import Align, Color, Compound, Cylinder, Pos, Rot, Sphere  # noqa: E402

import robot_v5 as v5  # noqa: E402
from components import placas_pequi as pq  # noqa: E402
from parts import kicker as k  # noqa: E402
from sslcad import build, check_robot_envelope  # noqa: E402

CARRIER_Z0, CARRIER_T = v5.DECK_B_Z, 1.6
WHEEL_CUTS = False  # 27/12: a carrier fica 40 mm acima do topo das rodas; sem os cortes ganha ~32 cm² nas bordas
ZC = CARRIER_Z0 + CARRIER_T  # carrier top
GREEN, DARK = Color(0.1, 0.4, 0.15), Color(0.12, 0.12, 0.12)

# blocks that are not parts of the carrier board: (x0, x1, y0, y1, height over the carrier top), robot frame (x forward)
TOP = {
    "cm5_heatsink": (8.0, 48.0, -18.0, 22.0, 16.7),  # assumed 40 x 40 x 12 heatsink on the CM5 (4.7 mm over the carrier)
    "m2_card": (0.5, 27.6, 30.0, 52.0, 4.2),  # (the part outside the socket) M.2 2230 key E Wi-Fi/Bluetooth card, from J307 to the screw H210
}
CAP_D, CAP_H = 30.0, 27.0  # 680 uF 200 V snap-in (25 mm can + tolerance)
SCREWS = v5.COLUMNS_DIV_B + v5.COLUMNS_B_TOP  # M3 through the carrier
KEEP_V5 = ("battery_6s", "column_A", "top_plate", "shell",
           "camera_board", "camera_lens", "camera_bracket")


_BOX = {p["ref"]: p["box"] for p in
        json.loads((Path(__file__).parents[1] / "reference" / "placas" / "carrier.json").read_text())["parts"]}
CAPS = [f"C80{i}" for i in range(1, 5)]


def carrier_parts():
    """Peças da carrier real (placas/carrier, exportar_cad.py): KiCad (X, Y) -> robô (X - 100, 100 - Y)."""
    bd = pq.board("carrier", without=CAPS, up="F")
    kids = [Pos(-100, 100, CARRIER_Z0) * k for k in bd.children if k.label != "pcb"]
    return Compound(children=kids)


def carrier():
    d = v5._plate(CARRIER_Z0, CARRIER_T, "carrier", wheel_cuts=WHEEL_CUTS)
    for x, y in SCREWS:
        d -= Pos(x, y, CARRIER_Z0 - 1) * Cylinder(1.7, CARRIER_T + 2, align=(Align.CENTER, Align.CENTER, Align.MIN))
    d.color = GREEN
    return d


def cap(ref):
    """Snap-in can standing on the carrier, at the centre of its courtyard."""
    x0, y0, x1, y1 = _BOX[ref]
    return Pos((x0 + x1) / 2 - 100, 100 - (y0 + y1) / 2, ZC) * Cylinder(CAP_D / 2, CAP_H, align=(Align.CENTER, Align.CENTER, Align.MIN))


def camera_fpc():
    """FPC from the camera's lower edge down to the FH35C (J309), which sits beside the IGBTs (robot y ~13..19): down
    to 8 mm over the carrier (IGBTs are 4.6 mm), sideways to the connector, down onto it."""
    xb = v5.CAM_X - v5.CAM_BOARD[0] / 2 * math.sin(math.radians(v5.CAM_TILT)) - 1.0
    zb = v5.CAM_Z - v5.CAM_BOARD[0] / 2 * math.cos(math.radians(v5.CAM_TILT)) - 0.5
    jx0, jy0, jx1, jy1 = _BOX["J309"]
    rx0, rx1, ry0, ry1 = jx0 - 100, jx1 - 100, 100 - jy1, 100 - jy0  # robot frame
    zf = ZC + 8.0
    return (v5._box(xb - 0.3, xb, -5.5, 5.5, zf, zb)
            + v5._box(min(xb - 0.3, rx0), max(xb, rx1), -5.5, ry1, zf - 0.3, zf)
            + v5._box(rx0, rx1, ry0, ry1, ZC + 1.2, zf - 0.3))


def upper_floor():
    out = [c for c in v5.upper_floor() if c.label.startswith(KEEP_V5)]
    out.append(carrier())
    for k in carrier_parts().children:  # caixas separadas; entre si quem confere é a placa (sobreposições/DRC)
        out.append(v5._named(k, f"carrier_{k.label}", GREEN))
    x0, x1, y0, y1, h = TOP["cm5_heatsink"]
    out.append(v5._named(v5._box(x0, x1, y0, y1, ZC + 4.7, ZC + h), "cm5_heatsink", DARK))
    x0, x1, y0, y1, h = TOP["m2_card"]
    out.append(v5._named(v5._box(x0, x1, y0, y1, ZC + 2.4, ZC + h), "m2_card", DARK))
    for c in CAPS:
        out.append(v5._named(cap(c), f"capacitor_{c}", Color(0.1, 0.1, 0.4)))
    out.append(v5._named(camera_fpc(), "camera_fpc", Color(0.85, 0.6, 0.1)))
    for i, (x, y) in enumerate(v5.COLUMNS_B_TOP):
        zc1 = v5.TOP_Z - v5.HAT_MAGNET[1]
        out.append(v5._named(Pos(x, y, ZC) * Cylinder(4.0, zc1 - ZC, align=(Align.CENTER, Align.CENTER, Align.MIN)),
                             f"column_B_{i}", v5.BLUE))
    return out


def interferences(children, tol=1e-2):
    """A do robot_v5, sem comparar peças da carrier entre si (27/12: a carrier inteira como um composto só, testada
    contra cada peça três vezes, encheu 46 GB de memória)."""
    car = [c for c in children if c.label.startswith("carrier_")]
    resto = [c for c in children if not c.label.startswith("carrier_")]
    bad = v5.interferences(resto, tol)
    for c in resto:
        cb = c.bounding_box()
        for q in car:
            if q.bounding_box().overlaps(cb):
                i = q & c
                if i is not None and i.volume > tol:
                    bad.append((q.label, c.label, round(i.volume, 1)))
    return bad


_UPPER = []


def robot_envelopes(kick_dx=0.0, chip_dx=0.0):
    """O andar de cima não muda com o chute: montado uma vez (refazer a cada chamada enchia a memória)."""
    if not _UPPER:
        _UPPER.extend(upper_floor())
    ch = [c for c in v5.robot_envelopes(kick_dx, chip_dx) if c.bounding_box().max.Z <= v5.DIV_TOP + 1e-6
          or c.label in ("bottom_cover", "divider")]
    return ch + _UPPER


v5.MASS.update({"carrier_": 0.45, "carrier": 70, "cm5_heatsink": 25, "carrier_U201": 20, "carrier_L502": 60,
                "m2_card": 4, "capacitor": 28})


if __name__ == "__main__":
    env = robot_envelopes()
    check_robot_envelope(Compound(children=env))
    print("envelope 180 x 150: ok")
    print("interferences at rest:", interferences(env) or "none")
    print("columns not on solid plate:", v5.columns_on_plates(env) or "none")
    assert not v5.columns_on_plates(env)
    cov, front = v5.ball_coverage(env)
    print(f"ball coverage {cov:.1%} (hull front x {front:.2f})")
    assert cov <= 0.20
    for kdx, cdx in ((k.STROKE, 0.0), (0.0, k.STROKE_CHIP)):
        print(f"kick {kdx} / chip {cdx} out:", interferences(robot_envelopes(kdx, cdx)) or "none")
    W, X, Y, Z = v5.center_of_mass(env)
    print(f"mass ~{W/1000:.2f} kg, center of mass ({X:.1f}, {Y:.1f}, {Z:.1f}) mm")
    # planning data for the carrier board (KiCad frame = robot x, -y; origin at the robot centre)
    out = Path(__file__).parents[1] / "reference" / "carrier_v6.json"
    out.write_text(json.dumps({"z0": CARRIER_Z0, "t": CARRIER_T, "screws": SCREWS, "top": TOP,
                               "r_in": v5.R_IN, "front_x": k.FRONT_X, "wheel_angles": v5.ANGLES,
                               "wheel_cut": [v5.R_WHEEL - v5.WHEEL_W / 2 - 1.5, v5.WHEEL_D / 2 + 1.5], "wheel_cuts": WHEEL_CUTS}, indent=1))
    ball = Pos(k.BALL_X, 0, k.BALL_R) * Sphere(k.BALL_R)
    ball.label, ball.color = "ball", Color(1.0, 0.5, 0.0)
    build(Compound(label="robot_v6", children=env + [ball]), "robot_v6")
