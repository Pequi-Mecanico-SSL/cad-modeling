"""Robot v6 (integrated): the v5 lower floor and middle floor (battery, power board) unchanged; deck B becomes the
round Radxa CM5 carrier board (pequi-ssl/placas/carrier), with the kicker charger, the dribbler/kicker STSPIN32G4, the
LR2021 radio, the IMU, an M.2 key E slot and the camera connector on it. The 10 x 330 uF / 200 V kicker capacitors lie
under the carrier (bodies hanging into the middle floor, leads soldered from the top), where the v5 1500 uF pair was.
Block sizes are planning envelopes (see placas/carrier/PLANO.md), not the routed board yet.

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
ZC = CARRIER_Z0 + CARRIER_T  # carrier top
GREEN, DARK = Color(0.1, 0.4, 0.15), Color(0.12, 0.12, 0.12)

# top-side blocks: (x0, x1, y0, y1, height over the carrier top), robot frame (x forward)
TOP = {
    "cm5": (-50.0, -10.0, -27.5, 27.5, 4.7),  # Radxa CM5 55 x 40 on DF40 (1.5 stack + 1.2 PCB + 2.0 parts)
    "cm5_heatsink": (-50.0, -10.0, -20.0, 20.0, 16.7),  # assumed 40 x 40 x 12 heatsink over the SoC
    "m2_card": (-45.0, -15.0, 29.5, 51.5, 4.0),  # M.2 2230 key E (plan B radio), connector + card
    "radio_lr2021": (-70.0, -54.0, -7.0, 7.0, 2.5),  # LR2021 chip-down + RF switches, shield can
    "antenna_2g4": (-84.0, -72.0, 9.0, 21.0, 1.5),  # chip antenna + its ground keep-out (back edge)
    "antenna_subghz": (-84.0, -72.0, -21.0, -9.0, 1.5),
    "imu": (-6.0, 0.0, -3.0, 3.0, 1.0),  # LSM6DSV16X near the robot centre
    "power_dcdc": (-8.0, 8.0, -45.0, -28.0, 5.0),  # 6S -> 4 V (CM5), 5 V, 3.3 V
    "kicker_charger": (10.0, 50.0, -20.0, 20.0, 30.0),  # ETD29 flyback, IGBTs, dump resistors (tallest 30)
    "dribbler_stage": (30.0, 56.0, 22.0, 44.0, 3.0),  # STSPIN32G4 + bridge + shunts (dribbler and kicker MCU)
    "csi_connector": (50.0, 56.0, -6.0, 6.0, 1.2),  # FH35C 31 pin 0.3 mm, right under the camera
}
# capacitors under the carrier, lying: (x0, x1, y0, y1) of body + lead bend; axis along the long side
CAP_D, CAP_GAP = 18.0, 2.5  # 2,5 mm sob a placa: terminais THT acima do banco cortados a <= 1,5 mm
# vagas usadas pela carrier (placas/carrier/placa.py, BANCO): a vaga (-1..32,5, 20..38,8) saiu (as ilhas caíam no dribbler
# e na fonte de 4,1 V); entrou a (-62..-28,5, 20,5..39,3), ao lado da bateria
CAPS = [(-1.0, 32.5, 0.5, 19.3), (-62.0, -28.5, 20.5, 39.3), (-27.5, -8.7, 20.5, 54.0), (-8.0, 25.5, 39.5, 58.3),
        (-25.0, 8.5, 59.0, 77.8)]
CAPS += [(x0, x1, -y1, -y0) for x0, x1, y0, y1 in CAPS]
SCREWS = v5.COLUMNS_DIV_B + v5.COLUMNS_B_TOP  # M3 through the carrier
KEEP_V5 = ("battery", "power_board", "battery_pigtail", "power_standoff", "column_A", "top_plate", "shell",
           "camera_board", "camera_lens", "camera_bracket")


def carrier_parts():
    """Peças da carrier real (placas/carrier, exportar_cad.py): KiCad (X, Y) -> robô (X - 100, 100 - Y)."""
    bd = pq.board("carrier", up="F")
    kids = [Pos(-100, 100, CARRIER_Z0) * k for k in bd.children if k.label != "pcb"]
    return Compound(children=kids)


def carrier():
    d = v5._plate(CARRIER_Z0, CARRIER_T, "carrier")
    for x, y in SCREWS:
        d -= Pos(x, y, CARRIER_Z0 - 1) * Cylinder(1.7, CARRIER_T + 2, align=(Align.CENTER, Align.CENTER, Align.MIN))
    d.color = GREEN
    return d


def cap(x0, x1, y0, y1):
    """Radial can lying under the carrier, axis along the long side, top of the can CAP_GAP under the board."""
    zc = CARRIER_Z0 - CAP_GAP - CAP_D / 2
    if x1 - x0 > y1 - y0:
        return Pos((x0 + x1) / 2, (y0 + y1) / 2, zc) * Rot(Y=90) * Cylinder(CAP_D / 2, x1 - x0)
    return Pos((x0 + x1) / 2, (y0 + y1) / 2, zc) * Rot(X=90) * Cylinder(CAP_D / 2, y1 - y0)


def camera_fpc():
    """FPC from the camera's lower edge down to the FH35C (J309), which sits beside the IGBTs (robot y ~13..19): down
    to 8 mm over the carrier (IGBTs are 4.6 mm), sideways to the connector, down onto it."""
    xb = v5.CAM_X - v5.CAM_BOARD[0] / 2 * math.sin(math.radians(v5.CAM_TILT)) - 1.0
    zb = v5.CAM_Z - v5.CAM_BOARD[0] / 2 * math.cos(math.radians(v5.CAM_TILT)) - 0.5
    j = next(q for q in json.loads((Path(__file__).parents[1] / "reference" / "placas" / "carrier.json").read_text())["parts"]
             if q["ref"] == "J309")
    jx0, jy0, jx1, jy1 = j["box"]
    rx0, rx1, ry0, ry1 = jx0 - 100, jx1 - 100, 100 - jy1, 100 - jy0  # robot frame
    zf = ZC + 8.0
    return (v5._box(xb - 0.3, xb, -5.5, 5.5, zf, zb)
            + v5._box(min(xb - 0.3, rx0), max(xb, rx1), -5.5, ry1, zf - 0.3, zf)
            + v5._box(rx0, rx1, ry0, ry1, ZC + 1.2, zf - 0.3))


def upper_floor():
    out = [c for c in v5.upper_floor() if c.label.startswith(KEEP_V5) and not c.label.startswith("capacitor")]
    out.append(carrier())
    for k in carrier_parts().children:  # caixas separadas; entre si quem confere é a placa (sobreposições/DRC)
        out.append(v5._named(k, f"carrier_{k.label}", GREEN))
    x0, x1, y0, y1, h = TOP["cm5_heatsink"]
    out.append(v5._named(v5._box(x0, x1, y0, y1, ZC + TOP["cm5"][4], ZC + h), "cm5_heatsink", DARK))
    for i, c in enumerate(CAPS):
        out.append(v5._named(cap(*c), f"capacitor_{i}", Color(0.1, 0.1, 0.4)))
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


v5.MASS.update({"carrier_": 0.45, "carrier": 70, "cm5_heatsink": 25, "cm5": 20, "m2_card": 4, "radio": 3, "antenna": 1, "imu": 1,
                "power_dcdc": 8, "kicker_charger": 75, "dribbler_stage": 4, "csi": 1, "capacitor": 12})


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
    out.write_text(json.dumps({"z0": CARRIER_Z0, "t": CARRIER_T, "screws": SCREWS, "top": TOP, "caps_under": CAPS,
                               "r_in": v5.R_IN, "front_x": k.FRONT_X, "wheel_angles": v5.ANGLES,
                               "wheel_cut": [v5.R_WHEEL - v5.WHEEL_W / 2 - 1.5, v5.WHEEL_D / 2 + 1.5]}, indent=1))
    ball = Pos(k.BALL_X, 0, k.BALL_R) * Sphere(k.BALL_R)
    ball.label, ball.color = "ball", Color(1.0, 0.5, 0.0)
    build(Compound(label="robot_v6", children=env + [ball]), "robot_v6")
