"""Exports every part of the kicker module that we make, one file each, laid flat for printing or as a cut list.

uv run parts/kicker_print.py  ->  out/kicker_pecas/<name>.step/.stl and a cut list for the metal parts.
"""

from build123d import Pos, Rot, export_step, export_stl

from parts import kicker as k
from sslcad.io import OUT_DIR

PLATE_TOP = 7.0  # base plate top in robot_v5; only moves the cradle ears

PRINTED = {  # name: (shape, quantity per robot, material, how it sits on the bed)
    "carretel": (Rot(Y=-90) * k.bobbin(k.CHIP_Z0), 2, "PA ou PC (PETG para teste)", "em pé sobre a flange"),
    "berco": (k.cradle(PLATE_TOP), 1, "PA-CF ou PETG", "fundo na mesa"),
    "barra_de_aperto": (k.clamp(), 1, "PETG", "deitada"),
    "amortecedor_tpu": (k.dampers(), 1, "TPU 95A", "deitado"),
    "cunha_chute_alto_teste": (Rot(X=90) * k.chip_wedge(), 1, "PA-CF para teste; definitiva em alumínio", "face lateral na mesa"),
    "bota_chute_teste": (k.boot(), 1, "PA-CF para teste; definitiva em alumínio 3 mm", "deitada"),
}

METAL = [
    ("Êmbolo, parte de aço", 2, f'barra chata SAE 1020 3/4" x 1/4" ({k.PLUNGER_W} x {k.PLUNGER_T} mm), {k.STEEL_LEN:.0f} mm; '
     "furo axial Ø3 x 8 na frente (pino), furo M3 roscado axial atrás (batente)"),
    ("Êmbolo, parte de alumínio", 2, f'barra chata de alumínio 3/4" x 1/4", {k.ALU_X1 - (k.STEEL_X0 + k.STEEL_LEN):.0f} mm; '
     "furo axial Ø3 x 8 atrás (pino), 2 furos M3 roscados em cima na frente (bota ou cunha)"),
    ("Pino de união aço-alumínio", 2, "pino de aço Ø3 x 16 mm, colado com epóxi"),
    ("Batente traseiro", 2, f"alumínio {k.STOP_PLATE[0]:.0f} x {k.STOP_PLATE[1]:.0f} x {k.STOP_PLATE[2]:.0f} mm, furo Ø3,4 no centro"),
    ("Bota do chute", 1, f"alumínio 3 mm, {2 * k.BOOT_Y:.0f} x {k.BOOT_Z1 - k.BOOT_Z0:.1f} mm, com aba de 12 mm dobrada"),
    ("Cunha do chute alto", 1, "alumínio, fresada pelo arquivo cunha_chute_alto_teste.step"),
    ("Fio de cobre esmaltado AWG 22, classe 180 °C", 2, f"{k.LAYERS} camadas x {k.TURNS_PER_LAYER} espiras = {k.LAYERS * k.TURNS_PER_LAYER} espiras por bobina"),
]

if __name__ == "__main__":
    out = OUT_DIR / "kicker_pecas"
    out.mkdir(parents=True, exist_ok=True)
    lines = ["# Peças do módulo de chute\n", "| Peça | Qtd. por robô | Material | Na mesa |", "| --- | --- | --- | --- |"]
    for name, (shape, qty, mat, how) in PRINTED.items():
        assert shape.is_valid, name
        bb = shape.bounding_box()
        flat = Pos(-bb.center().X, -bb.center().Y, -bb.min.Z) * shape
        export_step(flat, out / f"{name}.step")
        export_stl(flat, out / f"{name}.stl", tolerance=0.01, angular_tolerance=0.1)
        lines.append(f"| {name} | {qty} | {mat} | {how} |")
        print(f"{name}: {bb.size.X:.1f} x {bb.size.Y:.1f} x {bb.size.Z:.1f} mm, {qty}x")
    lines += ["", "## Peças de metal e material", "", "| Peça | Qtd. por robô | Como fazer |", "| --- | --- | --- |"]
    lines += [f"| {a} | {b} | {c} |" for a, b, c in METAL]
    (out / "LISTA.md").write_text("\n".join(lines) + "\n")
    print(f"-> {out}")
