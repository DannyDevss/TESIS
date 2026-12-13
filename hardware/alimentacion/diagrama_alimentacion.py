import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle, Circle, Polygon, FancyBboxPatch
import numpy as np
"""Diagrama de alimentación del robot (precarga casera, fusible, ramas de motores y lógica).

Uso: python3 diagrama_alimentacion.py [salida.jpg]
Sin argumento escribe circuito_alimentacion.jpg junto a este script.
"""
import sys
from pathlib import Path

OUT = sys.argv[1] if len(sys.argv) > 1 else str(Path(__file__).with_name("circuito_alimentacion.jpg"))
fig, ax = plt.subplots(figsize=(20, 11.5), dpi=150)
ax.set_xlim(0, 20); ax.set_ylim(-1.6, 10); ax.set_aspect("equal"); ax.axis("off")
fig.patch.set_facecolor("white")

LW = 2.2
RED, BLK, GRY, BLU, ORG = "#c0392b", "#222222", "#666666", "#1f5f8b", "#d35400"
YT, YG = 7.0, 1.5   # rail + y rail GND

def line(xs, ys, c=BLK, lw=LW, **k): ax.plot(xs, ys, color=c, lw=lw, solid_capstyle="round", **k)
def dot(x, y, c=BLK): ax.add_patch(Circle((x, y), 0.07, color=c, zorder=5))
def txt(x, y, s, size=11, c=BLK, **k): ax.text(x, y, s, fontsize=size, color=c, **k)

def resistor_h(x0, x1, y, c=BLK):
    n = 6; xs = np.linspace(x0 + 0.15, x1 - 0.15, 2 * n + 1)
    ys = [y] + [y + (0.18 if i % 2 else -0.18) for i in range(1, 2 * n)] + [y]
    line([x0, x0 + 0.15], [y, y], c); line(xs, ys, c); line([x1 - 0.15, x1], [y, y], c)

def resistor_v(x, y0, y1, c=BLK):
    n = 5; ys = np.linspace(y0 + 0.15, y1 - 0.15, 2 * n + 1)
    xs = [x] + [x + (0.15 if i % 2 else -0.15) for i in range(1, 2 * n)] + [x]
    line([x, x], [y0, y0 + 0.15], c); line(xs, ys, c); line([x, x], [y1 - 0.15, y1], c)

def ground(x, y):
    line([x, x], [y, y - 0.25])
    for i, w in enumerate([0.35, 0.22, 0.09]):
        line([x - w, x + w], [y - 0.25 - i * 0.12] * 2, lw=1.8)

# ---------------- Batería ----------------
bx = 1.2
line([bx, bx], [YG, 3.3]); line([bx, bx], [5.2, YT])
for i, yy in enumerate(np.linspace(3.4, 5.0, 4)):
    w = 0.45 if i % 2 == 0 else 0.25
    line([bx - w, bx + w], [yy, yy], lw=3 if w > 0.3 else 2.2)
txt(bx + 0.55, 5.0, "+", 14, RED, weight="bold"); txt(bx + 0.55, 3.25, "−", 14, weight="bold")
txt(bx + 0.75, 4.2, "BATERÍA\n13S Li-ion\n39–54,6 V", 11, weight="bold", ha="left", va="center")
line([bx, 1.9], [YT, YT], RED); line([bx, 1.9], [YG, YG])

# ---------------- XT60 ----------------
for yy, c in [(YT, RED), (YG, BLK)]:
    ax.add_patch(Rectangle((1.9, yy - 0.22), 0.7, 0.44, fill=False, ec=c, lw=1.8))
    line([2.25, 2.25], [yy - 0.22, yy + 0.22], c, lw=1.2, ls="--")
txt(2.25, YT + 0.38, "XT60", 11, ha="center", weight="bold")
txt(2.25, YG + 0.38, "XT60", 10, GRY, ha="center")

# ---------------- Fusible ----------------
line([2.6, 3.3], [YT, YT], RED)
ax.add_patch(Rectangle((3.3, YT - 0.2), 1.0, 0.4, fill=False, ec=BLK, lw=2))
line([3.3, 4.3], [YT, YT], lw=1.4)
txt(3.8, YT + 0.38, "FUSIBLE", 11, ha="center", weight="bold")
txt(3.8, YT - 0.45, "25 A · DC ≥ 60 V\ngPV 10×38 (riel DIN)\npegado a la batería", 9, GRY, ha="center", va="top")
line([4.3, 5.2], [YT, YT], RED)

# ---------------- Interruptor principal ----------------
A, B = 5.2, 9.6
dot(A, YT, RED)
line([A, 6.4], [YT, YT], RED)
ax.add_patch(Circle((6.5, YT), 0.1, fill=False, ec=BLK, lw=2))
ax.add_patch(Circle((8.3, YT), 0.1, fill=False, ec=BLK, lw=2))
line([6.58, 8.15], [YT + 0.05, YT + 0.75])
line([8.4, B], [YT, YT], RED)
dot(B, YT, RED)
txt(7.4, YT + 1.05, "INTERRUPTOR PRINCIPAL", 11.5, ha="center", weight="bold")
txt(7.4, YT + 0.82, "DC ≥ 60 V (ideal 80 V)  ·  I > fusible", 9.5, GRY, ha="center")

# ---------------- Rama de precarga ----------------
YP = 5.4
line([A, A], [YT, YP], ORG); line([A, 5.7], [YP, YP], ORG)
# pulsador NA
ax.add_patch(Circle((5.8, YP), 0.1, fill=False, ec=BLK, lw=2))
ax.add_patch(Circle((6.8, YP), 0.1, fill=False, ec=BLK, lw=2))
line([5.65, 6.95], [YP + 0.35, YP + 0.35]); line([6.3, 6.3], [YP + 0.35, YP + 0.7])
line([6.1, 6.5], [YP + 0.7, YP + 0.7])
txt(6.3, YP - 0.5, "PULSADOR\n(momentáneo NA)", 10, ha="center", va="top", weight="bold")
line([6.9, 7.4], [YP, YP], ORG)
resistor_h(7.4, 8.9, YP, ORG)
txt(8.15, YP - 0.5, "R = 22 Ω\n10 W cerámica", 10, ORG, ha="center", va="top", weight="bold")
line([8.9, B], [YP, YP], ORG); line([B, B], [YP, YT], ORG)
txt(7.35, 4.0, "Precarga: pico ≈ 2,5 A · τ ≈ 66 ms (≈3000 µF supuestos)",
    9, ORG, ha="center", style="italic")

# ---------------- Bus ----------------
line([B, 17.0], [YT, YT], RED, lw=3)
txt(13.2, YT + 0.6, "Cables: 12 AWG silicona hasta la distribución · 16–18 AWG a cada driver", 9, GRY, ha="center")
txt(14.0, YT + 0.25, "BUS +  (39–54,6 V)", 11, RED, ha="center", weight="bold")
line([1.9 + 0.7, 19.1], [YG, YG], BLK, lw=3)
txt(14.0, YG - 0.45, "GND común (DC-DC no aislado → referencia para el CAN)", 10, BLK, ha="center")
line([1.2, 1.9], [YG, YG])

# ---------------- Indicador LED ----------------
xl = 10.6
dot(xl, YT, RED); line([xl, xl], [YT, 5.9])
resistor_v(xl, 4.6, 5.9)
line([xl, xl], [4.6, 4.2])
ax.add_patch(Polygon([[xl - 0.25, 4.2], [xl + 0.25, 4.2], [xl, 3.75]], closed=True, fc="#f4d03f", ec=BLK, lw=1.8))
line([xl - 0.25, xl + 0.25], [3.75, 3.75])
for d in [0, 0.22]:
    ax.annotate("", xy=(xl + 0.65, 4.25 - d), xytext=(xl + 0.32, 4.0 - d),
                arrowprops=dict(arrowstyle="->", color=BLK, lw=1.3))
line([xl, xl], [3.75, YG]); dot(xl, YG)
txt(xl - 0.3, 5.25, "10 kΩ", 10, ha="right")
txt(xl - 0.3, 3.95, "LED\n(opcional)", 9.5, ha="right", va="center")

# ---------------- Condensador de bus ----------------
xc = 12.2
dot(xc, YT, RED); line([xc, xc], [YT, 4.45])
line([xc - 0.4, xc + 0.4], [4.45, 4.45], lw=3)
th = np.linspace(np.pi * 0.15, np.pi * 0.85, 30)
ax.plot(xc + 0.55 * np.cos(th) * 0.75, 3.75 + 0.45 * np.sin(th) - 0.05, color=BLK, lw=3)
txt(xc + 0.3, 4.55, "+", 12, RED, weight="bold")
line([xc, xc], [4.05, YG]); dot(xc, YG)
txt(xc + 0.2, 3.4, "C bus\n470–1000 µF\n100 V", 9, ha="left", va="top", weight="bold")

# ---------------- Drivers ----------------
xd = 14.7
dot(xd, YT, RED); line([xd, xd], [YT, 5.6])
ax.add_patch(FancyBboxPatch((13.75, 2.6), 1.9, 3.0, boxstyle="round,pad=0.05", fc="#fdecea", ec=RED, lw=2))
txt(xd, 4.6, "8 × drivers\nGIM6010-8", 11.5, ha="center", va="center", weight="bold")
txt(xd, 3.45, "15–48 V nom. · 72 V máx\n(XT30 c/u, sin protección\nde polaridad inversa)\ndc_max_positive_current\n2,5 A c/u → Σ 20 A < 25 A", 8, GRY, ha="center", va="center")
line([xd, xd], [2.6, YG]); dot(xd, YG)

# ---------------- DC-DC + lógica ----------------
xdc = 17.0
dot(xdc, YT, RED); line([xdc, xdc], [YT, 6.0])
ax.add_patch(FancyBboxPatch((16.2, 4.4), 1.6, 1.6, boxstyle="round,pad=0.05", fc="#eaf2f8", ec=BLU, lw=2))
txt(17.0, 5.45, "DC-DC", 11.5, ha="center", va="center", weight="bold", c=BLU)
txt(17.0, 4.85, "in ≤ 72–75 V\nout 12 V ≥ 30 W", 8.5, ha="center", va="center", c=BLU)
line([xdc, xdc], [4.4, YG]); dot(xdc, YG)
# ON/OFF
line([17.8, 18.3], [4.7, 4.7], BLU, lw=1.4, ls="--")
txt(18.35, 4.7, "ON/OFF\nremoto", 8.5, BLU, va="center")
# salida 12 V a pi3hat
line([17.8, 18.6], [5.6, 5.6], BLU)
ax.add_patch(Circle((18.7, 5.6), 0.08, fill=False, ec=BLK, lw=1.8))
ax.add_patch(Circle((19.3, 5.6), 0.08, fill=False, ec=BLK, lw=1.8))
line([18.76, 19.25], [5.63, 5.95], lw=1.8)
txt(19.0, 6.15, "SW 12 V", 8.5, ha="center", weight="bold")
line([19.38, 19.6], [5.6, 5.6], BLU); line([19.6, 19.6], [5.6, 3.65], BLU)
ax.add_patch(FancyBboxPatch((18.3, 2.35), 1.6, 1.3, boxstyle="round,pad=0.05", fc="#eaf2f8", ec=BLU, lw=2))
txt(19.1, 3.2, "pi3hat", 11, ha="center", va="center", weight="bold", c=BLU)
txt(19.1, 2.7, "→ Raspberry Pi", 8.5, ha="center", va="center", c=BLU)
line([19.1, 19.1], [2.35, YG]); dot(19.1, YG)
txt(18.95, 6.55, "usar SW 12 V  o  ON/OFF", 8, GRY, ha="center")

# ---------------- Título ----------------
txt(0.2, 9.55, "Robot RMD — Alimentación con precarga (reemplazo casero del XT90-S)", 17, weight="bold")
txt(0.2, 9.05, "Batería 13S con XT60 · Rama de motores y rama de lógica separadas · 2026-11-08",
    11, GRY)

# ---------------- Procedimiento ----------------
proc = ("ENCENDIDO:  1) Conectar XT60 con el principal ABIERTO y la lógica APAGADA   "
        "2) Mantener el pulsador 1–2 s (el LED se enciende)   "
        "3) Con el pulsador apretado, cerrar el principal\n                     4) Soltar el pulsador   5) Encender la lógica\n"
        "APAGADO:   1) Motores a idle (por CAN)   2) shutdown en la Raspberry   3) Abrir el principal   "
        "·   Nunca cortar con motores girando (regeneración: el driver admite máx. 72 V)")
ax.add_patch(FancyBboxPatch((0.2, -1.5), 19.6, 1.35, boxstyle="round,pad=0.05", fc="#f7f7f7", ec=GRY, lw=1.2))
txt(0.4, -0.82, proc, 10, va="center", linespacing=1.7)

fig.savefig(OUT, dpi=150, bbox_inches="tight", pad_inches=0.25,
            pil_kwargs={"quality": 95})
print("ok", OUT)
