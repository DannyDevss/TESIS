"""Diagrama de alimentación con precarga AUTOMÁTICA gobernada por una ESP32-S3.

Pines = los de firmware/esp32_alimentacion/config.h (fuente de verdad).

Potencia: batería 13S -> XT60 -> fusible 25 A -> contactor K1 (bobina 12 V)
con la rama de precarga K2 (relé del módulo de 5 V) + 22 Ω en paralelo.
Control: LiPo 3S (lógica) -> pi3hat y bobina de K1 (vía MOSFET). La ESP32 y el
módulo de relés toman 5 V de la salida de 5 V de la pi3hat (la misma que alimenta la Pi). La ESP32 lee V_BAT y V_BUS con divisores 180k/10k
(mismo factor 19 que esp32_bridge_node.py) y decide cuándo cerrar K1.

Uso: python3 diagrama_alimentacion_esp32.py [salida.png]
Sin argumento escribe circuito_alimentacion_esp32.png junto a este script.
"""
import sys
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
from matplotlib.patches import Circle, FancyBboxPatch, Polygon, Rectangle  # noqa: E402
import numpy as np  # noqa: E402

OUT = sys.argv[1] if len(sys.argv) > 1 else str(
    Path(__file__).with_name("circuito_alimentacion_esp32.png"))

fig, ax = plt.subplots(figsize=(22, 20.6), dpi=150)
ax.set_xlim(0, 22); ax.set_ylim(-7.0, 13.6); ax.set_aspect("equal"); ax.axis("off")
fig.patch.set_facecolor("white")

LW = 2.2
RED, BLK, GRY, BLU, ORG, GRN, PUR = ("#c0392b", "#222222", "#666666", "#1f5f8b",
                                     "#d35400", "#1e8449", "#7d3c98")
CYA = "#0f9fb0"         # +5 V (salida de la pi3hat): alimentación, no señal
FILL = {PUR: "#f4ecf7", GRN: "#e9f7ef", CYA: "#e3f6f8"}
YT, YG = 11.0, 7.0      # rail + de potencia / GND común
YP = 9.4                # rama de precarga
YL, YLG = 5.4, 0.6      # rail +12 V de lógica / GND de lógica


def line(xs, ys, c=BLK, lw=LW, **k):
    ax.plot(xs, ys, color=c, lw=lw, solid_capstyle="round", **k)


def dot(x, y, c=BLK):
    ax.add_patch(Circle((x, y), 0.07, color=c, zorder=5))


def txt(x, y, s, size=11, c=BLK, **k):
    ax.text(x, y, s, fontsize=size, color=c, **k)


def box(x0, y0, w, h, fc, ec, lw=2):
    ax.add_patch(FancyBboxPatch((x0, y0), w, h, boxstyle="round,pad=0.05",
                                fc=fc, ec=ec, lw=lw))


def resistor_h(x0, x1, y, c=BLK):
    n = 6; xs = np.linspace(x0 + 0.15, x1 - 0.15, 2 * n + 1)
    ys = [y] + [y + (0.18 if i % 2 else -0.18) for i in range(1, 2 * n)] + [y]
    line([x0, x0 + 0.15], [y, y], c); line(xs, ys, c); line([x1 - 0.15, x1], [y, y], c)


def resistor_v(x, y0, y1, c=BLK, n=5):
    ys = np.linspace(y0 + 0.12, y1 - 0.12, 2 * n + 1)
    xs = [x] + [x + (0.14 if i % 2 else -0.14) for i in range(1, 2 * n)] + [x]
    line([x, x], [y0, y0 + 0.12], c); line(xs, ys, c); line([x, x], [y1 - 0.12, y1], c)


def battery_v(x, y0, y1, label, c=BLK):
    """Batería vertical: + arriba."""
    mid = (y0 + y1) / 2
    line([x, x], [y0, mid - 0.8]); line([x, x], [mid + 0.8, y1])
    for i, yy in enumerate(np.linspace(mid - 0.7, mid + 0.7, 4)):
        w = 0.45 if i % 2 else 0.25
        line([x - w, x + w], [yy, yy], lw=3 if w > 0.3 else 2.2)
    txt(x - 0.6, mid + 0.7, "+", 14, RED, weight="bold", ha="center", va="center")
    txt(x - 0.6, mid - 0.7, "−", 14, weight="bold", ha="center", va="center")
    txt(x + 0.65, mid, label, 10.5, c, weight="bold", ha="left", va="center")


def contact_no(x0, x1, y, c=BLK):
    """Contacto normalmente abierto horizontal entre x0 y x1."""
    ax.add_patch(Circle((x0 + 0.1, y), 0.1, fill=False, ec=c, lw=2))
    ax.add_patch(Circle((x1 - 0.1, y), 0.1, fill=False, ec=c, lw=2))
    line([x0 + 0.18, x1 - 0.25], [y + 0.05, y + 0.6], c)


def tag_len(s, to="right"):
    """Largo total de una etiqueta (cuerpo + punta/s)."""
    return 0.2 + 0.13 * len(s) + (0.4 if to == "both" else 0.2)


def net_tag(x, y, s, c=PUR, to="right", ls="-"):
    """Etiqueta de red (flag). `to` = hacia dónde apunta la punta (sentido de la
    señal: la punta mira hacia el destino). "both" = bidireccional; en ese caso
    x es la punta izquierda. ls="--" = enlace de comunicación."""
    w, h = 0.2 + 0.13 * len(s), 0.36
    if to == "both":
        pts = [[x, y], [x + 0.2, y - h / 2], [x + 0.2 + w, y - h / 2], [x + 0.4 + w, y],
               [x + 0.2 + w, y + h / 2], [x + 0.2, y + h / 2]]
        tx = x + 0.2 + w / 2
    elif to == "right":
        pts = [[x, y - h / 2], [x + w, y - h / 2], [x + w + 0.2, y], [x + w, y + h / 2],
               [x, y + h / 2]]
        tx = x + w / 2
    else:
        pts = [[x, y - h / 2], [x - w, y - h / 2], [x - w - 0.2, y], [x - w, y + h / 2],
               [x, y + h / 2]]
        tx = x - w / 2
    ax.add_patch(Polygon(pts, closed=True, fc=FILL.get(c, "#f4ecf7"), ec=c, lw=1.5,
                         ls=ls, zorder=4))
    txt(tx, y, s, 9, c, ha="center", va="center", weight="bold", zorder=6)


def gnd(x, y):
    """Símbolo de tierra con su conexión arriba en (x, y) = GND común."""
    line([x, x], [y, y - 0.12])
    for i, w in enumerate((0.22, 0.14, 0.06)):
        line([x - w, x + w], [y - 0.12 - 0.08 * i] * 2, lw=1.8)


def diode_v(x, y0, y1, c=BLK, up=True, r=0.2):
    """Diodo vertical entre y0 (abajo) e y1 (arriba). up=True: cátodo arriba."""
    ym = (y0 + y1) / 2
    line([x, x], [y0, ym - r], c); line([x, x], [ym + r, y1], c)
    s = 1 if up else -1
    ax.add_patch(Polygon([[x - r, ym - s * r], [x + r, ym - s * r], [x, ym + s * r]],
                         closed=True, fc=c, ec=c))
    line([x - r, x + r], [ym + s * r, ym + s * r], c)


# =====================================================================
# POTENCIA
# =====================================================================
box(0.15, 6.25, 21.7, 6.55, "#fffdfc", "#e6b0aa", lw=1.2)
txt(0.35, 12.45, "POTENCIA (39–54,6 V)", 12, RED, weight="bold")

bx = 1.2
battery_v(bx, YG, YT, "BATERÍA\n13S Li-ion\n39–54,6 V")
line([bx, 1.9], [YT, YT], RED); line([bx, 1.9], [YG, YG])

for yy, c in [(YT, RED), (YG, BLK)]:
    ax.add_patch(Rectangle((1.9, yy - 0.22), 0.7, 0.44, fill=False, ec=c, lw=1.8))
    line([2.25, 2.25], [yy - 0.22, yy + 0.22], c, lw=1.2, ls="--")
txt(2.25, YT + 0.38, "XT60", 10.5, ha="center", weight="bold")

line([2.6, 3.1], [YT, YT], RED)
ax.add_patch(Rectangle((3.1, YT - 0.2), 1.0, 0.4, fill=False, ec=BLK, lw=2))
line([3.1, 4.1], [YT, YT], lw=1.4)
txt(3.6, YT + 0.38, "F1", 11, ha="center", weight="bold")
txt(3.6, YT - 0.4, "25 A · DC ≥ 60 V\ngPV 10×38", 8.5, GRY, ha="center", va="top")

# Divisor V_BAT (antes del contactor)
xvb = 4.7
line([4.1, xvb], [YT, YT], RED); dot(xvb, YT, RED)
line([xvb, xvb], [YT, 10.5]); resistor_v(xvb, 9.45, 10.5)
dot(xvb, 9.25); line([xvb, xvb], [9.45, 9.25]); resistor_v(xvb, 8.0, 9.05)
line([xvb, xvb], [9.25, 9.05]); line([xvb, xvb], [8.0, YG]); dot(xvb, YG)
txt(xvb - 0.25, 9.95, "180 k", 8.5, ha="right", va="center")
txt(xvb - 0.25, 8.5, "10 k", 8.5, ha="right", va="center")
line([xvb, xvb - 0.35], [9.25, 9.25], PUR, lw=1.6)
net_tag(xvb - 0.35, 9.25, "V_BAT", to="left")

# Nodos A (entrada contactor) y B (bus)
A, B = 5.4, 10.0
line([xvb, A], [YT, YT], RED); dot(A, YT, RED)

# K1: contactor principal
line([A, 6.6], [YT, YT], RED)
contact_no(6.6, 8.6, YT)
line([8.6, B], [YT, YT], RED); dot(B, YT, RED)
txt(7.6, YT + 1.0, "K1 · CONTACTOR PRINCIPAL", 11, ha="center", weight="bold")
txt(7.6, YT + 0.75, "DC ≥ 60 V · ≥ 50 A · bobina 12 V (tipo ZJW100A)", 8.5, GRY,
    ha="center")

# Rama de precarga: K2 + R
line([A, A], [YT, YP], ORG); line([A, 6.1], [YP, YP], ORG)
contact_no(6.1, 7.3, YP, ORG)
txt(6.7, YP - 0.4, "K2 · relé de precarga\n(contacto NA del módulo 5 V)", 8.5, ORG,
    ha="center", va="top", weight="bold")
line([7.3, 7.7], [YP, YP], ORG)
resistor_h(7.7, 9.2, YP, ORG)
txt(8.45, YP + 0.35, "R_pre 22 Ω 10 W (o PTC)", 8.5, ORG, ha="center", weight="bold")
line([9.2, B], [YP, YP], ORG); line([B, B], [YP, YT], ORG)
txt(7.6, 8.15, "pico ≈ 2,5 A · τ ≈ 66 ms (≈3000 µF supuestos)", 8.5, ORG,
    ha="center", style="italic")

# Bus
line([B, 16.3], [YT, YT], RED, lw=3)
txt(13.3, YT + 0.3, "BUS +", 11, RED, ha="center", weight="bold")
line([2.6, 16.3], [YG, YG], BLK, lw=3)
line([bx, 1.9], [YG, YG])
txt(9.0, YG - 0.38, "GND COMÚN (negativo 13S = negativo LiPo = referencia del CAN y de los ADC)",
    9.5, ha="center", weight="bold")

# Divisor V_BUS
# (corrido a x = 11.4 con un tramo corto: la etiqueta ya no pisa la línea
# naranja de la precarga en x = 10)
xvs = 11.4
dot(xvs, YT, RED)
line([xvs, xvs], [YT, 10.5]); resistor_v(xvs, 9.45, 10.5)
dot(xvs, 9.25); line([xvs, xvs], [9.45, 9.25]); resistor_v(xvs, 8.0, 9.05)
line([xvs, xvs], [9.25, 9.05]); line([xvs, xvs], [8.0, YG]); dot(xvs, YG)
txt(xvs + 0.25, 9.95, "180 k", 8.5, va="center")
txt(xvs + 0.25, 8.5, "10 k", 8.5, va="center")
line([xvs, xvs - 0.15], [9.25, 9.25], PUR, lw=1.6)
net_tag(xvs - 0.15, 9.25, "V_BUS", to="left")

# Condensador de bus
xc = 12.6
dot(xc, YT, RED); line([xc, xc], [YT, 9.2])
line([xc - 0.4, xc + 0.4], [9.2, 9.2], lw=3)
th = np.linspace(np.pi * 0.15, np.pi * 0.85, 30)
ax.plot(xc + 0.55 * np.cos(th) * 0.75, 8.5 + 0.45 * np.sin(th) - 0.05, color=BLK, lw=3)
txt(xc + 0.3, 9.3, "+", 12, RED, weight="bold")
line([xc, xc], [8.8, YG]); dot(xc, YG)
txt(xc + 0.2, 8.4, "C_bus\n470–1000 µF\n100 V", 8.5, ha="left", va="top", weight="bold")

# Drivers
xd = 15.2
dot(xd, YT, RED); line([xd, xd], [YT, 10.2])
box(14.2, 7.6, 2.0, 2.6, "#fdecea", RED)
txt(xd, 9.55, "8 × drivers\nGIM6010-8", 11, ha="center", va="center", weight="bold")
txt(xd, 8.4, "72 V máx · sin protección\nde polaridad inversa\n2,5 A c/u → Σ 20 A", 8,
    GRY, ha="center", va="center")
line([xd, xd], [7.6, YG]); dot(xd, YG)
line([16.2, 16.9], [8.9, 8.9], GRN, lw=1.6, ls="--")
txt(17.0, 8.9, "CAN ↔ pi3hat", 9, GRN, va="center", weight="bold")

# Avisos de potencia
box(17.0, 10.05, 4.7, 2.45, "#fef9e7", "#d4ac0d", lw=1.4)
txt(17.2, 12.25, "OJO EN POTENCIA", 10.5, "#9a7d0a", weight="bold", va="top")
txt(17.2, 11.85,
    "• K2 casi nunca ABRE con corriente: se abre\n"
    "   con K1 ya cerrado (≈ 0 V entre contactos).\n"
    "   Pero si la precarga aborta, abre ≈ 54 V:\n"
    "   el relé de 5 V suele ser de 30 VDC →\n"
    "   verificar o usar relé/MOSFET ≥ 60 VDC.\n"
    "• Nunca abrir K1 con motores girando.\n"
    "• Divisores ×19: 54,6 V → 2,87 V en el ADC.",
    8.3, BLK, va="top", linespacing=1.35)

# =====================================================================
# LÓGICA Y CONTROL
# =====================================================================
box(0.15, -2.05, 21.7, 8.15, "#f8fbfd", "#a9cce3", lw=1.2)
txt(21.65, 5.8, "LÓGICA Y CONTROL (LiPo 3S, 9–12,6 V)", 12, BLU, weight="bold", ha="right")

# Unión de masas
line([0.55, 0.55], [YLG, 6.55], BLK, lw=2.4); dot(0.55, YLG)
line([0.55, 3.0], [6.55, 6.55], BLK, lw=2.4); line([3.0, 3.0], [6.55, YG], BLK, lw=2.4)
dot(3.0, YG)
txt(0.4, 3.0, "masa común", 8.5, rotation=90, ha="right", va="center", weight="bold")

bl = 1.6
battery_v(bl, YLG, YL, "LiPo 3S\n11,1 V\n4000–5000\nmAh", c=BLU)
line([bl, 2.2], [YL, YL], BLU)
line([0.55, 21.5], [YLG, YLG], BLK, lw=2.6)

ax.add_patch(Rectangle((2.2, YL - 0.18), 0.8, 0.36, fill=False, ec=BLK, lw=2))
line([2.2, 3.0], [YL, YL], lw=1.4)
txt(2.6, YL + 0.33, "F2 5 A", 9.5, ha="center", weight="bold")
line([3.0, 3.5], [YL, YL], BLU)

box(3.5, 4.7, 1.7, 1.2, "#eaf2f8", BLU)
txt(4.35, 5.45, "Corte bajo V", 9.5, BLU, ha="center", va="center", weight="bold")
txt(4.35, 5.0, "XH-M609 ≈ 10,5 V", 8, BLU, ha="center", va="center")
line([4.35, 4.35], [4.7, YLG], BLK, lw=1.6); dot(4.35, YLG)
line([5.25, 5.7], [YL, YL], BLU)

# SW0: interruptor de lógica
contact_no(5.7, 6.7, YL)
txt(6.2, YL - 0.35, "SW0\nlógica", 8.5, ha="center", va="top", weight="bold")
line([6.7, 20.0], [YL, YL], BLU, lw=2.6)
txt(13.0, YL + 0.2, "+12 V LÓGICA", 10, BLU, ha="center", weight="bold")

# +5 V desde la salida de 5 V de la pi3hat (etiqueta de red 5V_PI3HAT)
net_tag(6.78, 3.25, "5V_PI3HAT", c=CYA)
line([8.35, 10.3], [3.25, 3.25], CYA)
txt(9.3, 3.35, "+5 V", 8.5, CYA, weight="bold")

# Módulo de relés (bobina K2)
box(7.7, 1.2, 1.4, 1.35, "#fdf2e9", ORG)
txt(8.4, 2.2, "Módulo\nrelé 5 V", 9, ORG, ha="center", va="center", weight="bold")
txt(8.4, 1.5, "bobina K2\n(contacto ↑)", 7.5, ORG, ha="center", va="center")
line([8.35, 8.35], [3.25, 2.55], CYA); dot(8.35, 3.25, CYA)
line([8.0, 8.0], [1.2, YLG], BLK, lw=1.6); dot(8.0, YLG)
line([9.1, 10.3], [1.8, 1.8], GRN, lw=1.6)
txt(9.7, 1.9, "IN", 8, GRN, ha="center", weight="bold")

# ESP32
box(10.3, 1.0, 3.2, 3.85, "#e9f7ef", GRN)
txt(11.9, 4.45, "ESP32-S3", 13, GRN, ha="center", va="center", weight="bold")
txt(11.9, 4.1, "(luz: GPIO21)", 7.5, GRN, ha="center", va="center")
pins_l = [(3.25, "5V"), (2.75, "GPIO4 ← V_BAT"), (2.3, "GPIO5 ← V_BUS"),
          (1.8, "GPIO15 → K2"), (1.35, "GND")]
for yy, s in pins_l:
    txt(10.4, yy, s, 7.8, ha="left", va="center")
pins_r = [(3.7, "GPIO14 → BUZ"), (3.25, "GPIO13 → LED_PI"), (2.75, "GPIO16 → K1"), (2.3, "GPIO17 ← SW1"), (1.8, "USB ↔ Pi"),
          (1.35, "GPIO18 → LED")]
for yy, s in pins_r:
    txt(13.4, yy, s, 7.8, ha="right", va="center")
# Entradas analógicas: la punta mira hacia la ESP32 (sentido de la señal)
net_tag(10.3 - tag_len("V_BAT"), 2.75, "V_BAT", to="right")
net_tag(10.3 - tag_len("V_BUS"), 2.3, "V_BUS", to="right")
line([10.6, 10.6], [1.0, YLG], BLK, lw=1.6); dot(10.6, YLG)
txt(11.9, 0.85, "ADC: 100 nF a GND en cada entrada", 7.5, GRY, ha="center", va="top")

# SW1: BOTÓN de encendido tipo PC (pulsador NA momentáneo a GND, pull-up interno).
# Pulsación corta estando desarmado -> arma; mantener 3 s estando armado -> apaga.
# SW1 es ENTRADA: punta hacia la ESP32. LED_BTN es SALIDA: punta hacia afuera.
line([13.5, 13.6], [2.3, 2.3], GRN, lw=1.6)
net_tag(13.6 + tag_len("SW1", "left"), 2.3, "SW1", c=GRN, to="left")
line([13.5, 13.75], [1.35, 1.35], GRN, lw=1.6)
net_tag(13.75, 1.35, "LED_BTN", c=GRN)
xs1 = 6.1
net_tag(xs1 + 0.25, 3.75, "SW1", c=GRN, to="left")
line([xs1 + 0.25, xs1], [3.75, 3.75], GRN, lw=1.6)
line([xs1, xs1], [3.75, 3.05], GRN, lw=1.6)
ax.add_patch(Circle((xs1, 2.95), 0.09, fill=False, ec=BLK, lw=1.8))
ax.add_patch(Circle((xs1, 2.25), 0.09, fill=False, ec=BLK, lw=1.8))
line([xs1 + 0.3, xs1 + 0.3], [2.1, 3.1], lw=2)          # contacto móvil
line([xs1 + 0.3, xs1 + 0.65], [2.6, 2.6], lw=1.8)       # vástago
line([xs1 + 0.65, xs1 + 0.65], [2.42, 2.78], lw=2)      # botón
line([xs1, xs1], [2.16, YLG], BLK, lw=1.6); dot(xs1, YLG)
txt(xs1 - 0.25, 2.8, "SW1", 9.5, weight="bold", ha="right", va="center")
txt(xs1 - 0.25, 2.5, "BOTÓN ARMAR\n(pulsador NA\nmomentáneo,\npull-up interno)",
    7.8, ha="right", va="top")

# LED del botón (opcional): LED_BTN -> R 330 Ω -> LED -> GND  (≈ 4 mA a 3,3 V)
yld = 1.95
net_tag(2.0, yld, "LED_BTN", c=GRN)
xl = 3.7
line([2.0 + tag_len("LED_BTN"), xl], [yld, yld], GRN, lw=1.6)
resistor_v(xl, 1.38, yld, GRN, n=3)
diode_v(xl, YLG, 1.38, BLK, up=False, r=0.14)
dot(xl, YLG)
for dy in (0.0, 0.17):                                   # flechas de luz
    ax.annotate("", xy=(xl + 0.42, 1.08 + dy), xytext=(xl + 0.18, 0.92 + dy),
                arrowprops=dict(arrowstyle="->", color=BLK, lw=1.1))
txt(xl - 0.22, 1.66, "330 Ω", 7.8, ha="right", va="center")
txt(xl - 0.22, 1.0, "LED del botón\n(opc.; omitir R si\nel botón ya la trae)", 7,
    ha="right", va="center")

# Driver de la bobina de K1: MOSFET + diodo
xk = 16.6
dot(xk, YL, BLU); line([xk, xk], [YL, 4.95], BLU)
ax.add_patch(Rectangle((xk - 0.45, 3.85), 0.9, 1.1, fill=False, ec=BLK, lw=2))
ax.plot([xk - 0.3, xk + 0.3], [3.95, 4.85], color=BLK, lw=1.6)
txt(xk - 0.6, 4.55, "bobina\nK1", 8.5, ha="right", va="center", weight="bold")
txt(xk - 0.6, 3.95, "(contacto ↑\nen potencia)", 7.3, GRY, ha="right", va="center")
xdd = 17.6
line([xk, xdd], [4.95, 4.95]); line([xk, xdd], [3.6, 3.6])
diode_v(xdd, 3.6, 4.95)
txt(xdd + 0.3, 4.3, "D1 1N5408\n(rueda libre)", 8, va="center")
line([xk, xk], [3.85, 3.6]); dot(xk, 3.6)
# MOSFET (símbolo simplificado)
line([xk, xk], [3.6, 2.9])
line([xk - 0.25, xk - 0.25], [2.15, 2.9], lw=2.4)
line([xk - 0.25, xk], [2.9, 2.9]); line([xk - 0.25, xk], [2.15, 2.15])
line([xk - 0.45, xk - 0.45], [2.25, 2.8], lw=2)
line([xk, xk], [2.15, YLG]); dot(xk, YLG)
# flecha de cuerpo hacia el canal = MOSFET de canal N (cuerpo unido a la fuente)
ax.annotate("", xy=(xk - 0.25, 2.525), xytext=(xk, 2.525),
            arrowprops=dict(arrowstyle="-|>", color=BLK, lw=1.6, mutation_scale=12))
line([xk, xk], [2.525, 2.15])
txt(xk + 0.2, 2.4, "Q1 IRLZ44N\n(canal N,\nnivel lógico)", 8, va="center", weight="bold")
# Señal GPIO16 -> puerta de Q1: todo el tramo es la misma señal (verde)
line([13.5, 14.8], [2.75, 2.75], GRN, lw=1.6)
resistor_h(14.8, 15.6, 2.75, GRN)
line([15.6, xk - 0.45], [2.75, 2.75], GRN, lw=1.6)
line([xk - 0.45, xk - 0.45], [2.75, 2.55], GRN, lw=1.6)
txt(15.2, 3.0, "100 Ω", 8, ha="center")
dot(15.75, 2.75, GRN); line([15.75, 15.75], [2.75, 2.25], GRN, lw=1.6)
resistor_v(15.75, 1.15, 2.25, GRN)
line([15.75, 15.75], [1.15, YLG]); dot(15.75, YLG)
txt(15.95, 1.5, "10 k", 8, ha="left", va="center")

# ---------------------------------------------------------------------
# Indicadores y buzzer (en el panel): conectados por etiquetas de red.
# El símbolo de tierra = GND común.
# ---------------------------------------------------------------------
for yy, s_ in [(3.7, "BUZ"), (3.25, "LED_PI")]:
    line([13.5, 13.75], [yy, yy], GRN, lw=1.6)
    net_tag(13.75, yy, s_, c=GRN)

txt(0.9, -0.25, "INDICADORES Y BUZZER\n(en el panel del robot)", 10, BLU,
    weight="bold", va="center")

# LED "Pi lista": LED_PI -> 330 Ω -> LED -> GND
yt = 0.05
net_tag(5.2, yt, "LED_PI", c=GRN)
xp = 6.9
line([5.2 + tag_len("LED_PI"), xp], [yt, yt], GRN, lw=1.6)
resistor_v(xp, -0.65, yt, GRN, n=3)
diode_v(xp, -1.4, -0.65, BLK, up=False, r=0.14)
for dy in (0.0, 0.17):
    ax.annotate("", xy=(xp + 0.42, -0.93 + dy), xytext=(xp + 0.18, -1.09 + dy),
                arrowprops=dict(arrowstyle="->", color=BLK, lw=1.1))
gnd(xp, -1.4)
txt(xp - 0.22, -0.3, "330 Ω", 7.8, ha="right", va="center")
txt(xp + 0.6, -0.55, "LED «Pi lista»\nlento = arrancando\nfijo = lista\nrápido = sin comunicación",
    7.6, va="center")

# Buzzer: +5 V -> BZ1 -> Q2 (NPN) -> GND; base desde BUZ por 1 kΩ
xb = 12.6                       # columna del buzzer / colector
net_tag(xb - 0.35 - tag_len("5V_PI3HAT"), yt, "5V_PI3HAT", c=CYA)
line([xb - 0.35, xb], [yt, yt], CYA, lw=1.6); dot(xb, yt, CYA)
line([xb, xb], [yt, -0.1], CYA, lw=1.6)
ax.add_patch(Rectangle((xb - 0.28, -0.6), 0.56, 0.5, fill=False, ec=BLK, lw=2))
txt(xb, -0.35, "BZ", 8.5, ha="center", va="center", weight="bold")
txt(xb - 0.4, -0.2, "+", 10, RED, ha="center", va="center", weight="bold")
# diodo de rueda libre (solo buzzer magnético), cátodo a +5 V
xdz = xb + 0.75
line([xb, xdz], [yt, yt], CYA, lw=1.6, ls=":")
line([xb, xdz], [-0.75, -0.75], lw=1.4, ls=":")
diode_v(xdz, -0.75, yt, BLK, up=True, r=0.13)
txt(xdz + 0.25, -0.33, "1N4148\n(solo si es\nmagnético)", 7.3, GRY, va="center")
line([xb, xb], [-0.6, -0.85])
dot(xb, -0.75)
# NPN: base vertical, colector arriba, emisor con flecha hacia afuera
xbb = xb - 0.3
line([xbb, xbb], [-1.3, -0.85], lw=2.6)
line([xbb, xb], [-0.95, -0.85])                       # colector
ax.annotate("", xy=(xb, -1.42), xytext=(xbb, -1.2),
            arrowprops=dict(arrowstyle="-|>", color=BLK, lw=1.6, mutation_scale=11))
line([xb, xb], [-1.42, -1.55]); gnd(xb, -1.55)
txt(xb + 0.2, -1.2, "Q2 2N2222\n/ BC337", 7.8, va="center", weight="bold")
# base: BUZ -> 1 kΩ
yb_ = -1.075
net_tag(9.55, yb_, "BUZ", c=GRN)
x0r = 9.55 + tag_len("BUZ")
line([x0r, 10.9], [yb_, yb_], GRN, lw=1.6)
resistor_h(10.9, 11.8, yb_, GRN)
line([11.8, xbb], [yb_, yb_], GRN, lw=1.6)
txt(11.35, yb_ + 0.3, "1 kΩ", 7.8, ha="center")
txt(14.6, -0.55, "BZ1: buzzer 5 V\n(activo o pasivo:\nver BUZZER_PASIVO\nen config.h)", 7.6, GRY, va="top")

# pi3hat + Raspberry
xph = 19.7
dot(xph, YL, BLU); line([xph, xph], [YL, 4.4], BLU)
box(18.9, 2.6, 1.6, 1.8, "#eaf2f8", BLU)
txt(xph, 3.75, "pi3hat", 10.5, BLU, ha="center", va="center", weight="bold")
txt(xph, 3.15, "8–54 V\n→ Raspberry Pi\n(5 V del header)", 8, BLU, ha="center", va="center")
line([18.9, 18.75], [3.0, 3.0], CYA, lw=1.6)
net_tag(18.75, 3.0, "5V_PI3HAT", c=CYA, to="left")
line([xph, xph], [2.6, YLG]); dot(xph, YLG)
line([20.5, 21.1], [3.4, 3.4], GRN, lw=1.6, ls="--")
txt(21.15, 3.4, "CAN\n(a los\ndrivers)", 7.8, GRN, va="center")
# USB serie Raspberry <-> ESP32: enlace de comunicación (punteado, bidireccional)
line([13.5, 13.75], [1.8, 1.8], GRN, lw=1.6, ls="--")
net_tag(13.75, 1.8, "USB_PI", c=GRN, to="both", ls="--")
xu = 20.25                                   # sale de la Raspberry (bajo la pi3hat)
line([xu, xu], [2.6, 2.2], GRN, lw=1.6, ls="--")
line([xu, xu + 0.1], [2.2, 2.2], GRN, lw=1.6, ls="--")
net_tag(xu + 0.1, 2.2, "USB_PI", c=GRN, to="both", ls="--")
txt(19.95, 1.9, "Raspberry ↔ ESP32\n(USB serie,\nesp32_bridge_node):\nestado, V_BAT,\npedido de apagado",
    7.6, GRN, ha="left", va="top")

# =====================================================================
# Títulos, leyenda y secuencia
# =====================================================================
txt(0.2, 13.3, "Robot — Alimentación con precarga automática (ESP32-S3 + relé K2 + contactor K1)",
    17, weight="bold")
txt(0.2, 12.85, "Batería 13S con XT60 · lógica en LiPo 3S separada · masa común · 2026-12-13",
    11, GRY)

seq = "\n".join([
    "ENCENDIDO  (botón SW1: PULSACIÓN CORTA estando desarmado)",
    "  1) Conectar XT60 y encender SW0: arranca la pi3hat, y con sus 5 V la Raspberry y la ESP32-S3. K1 y K2 abiertos.",
    "  2) Pulsación corta de SW1 (con el LED «Pi lista» fijo): la ESP32-S3 cierra K2 (GPIO15). El bus se carga a través de R_pre.  (LED parpadea lento)",
    "  3) Espera V_BUS ≥ 0,9·V_BAT (≈ 5τ ≈ 0,35 s). Si en 1 s no llega → ABORTA (cortocircuito o carga): abre K2 y espera 30 s.",
    "  4) Cierra K1 (GPIO16 → Q1). 5) Tras 100 ms abre K2. Bus listo; avisa por USB a la Pi.  (LED fijo)",
    "APAGADO  (MANTENER SW1 3 s estando armado, o pedido de la Pi):  la Pi deja los motores en IDLE por CAN y responde → abre K1",
    "§(si la Pi no responde en 15 s, abre igual) → shutdown Pi → SW0.",
    "LÍMITES:  3 fallas seguidas → BLOQUEO (se quita manteniendo SW1 3 s); 30 s de espera entre intentos (R de 10 W: ≈ 5 J por carga).",
    "§Al arrancar la ESP32-S3, K1 y K2 SIEMPRE abiertos.",
    "BOTÓN:  antirrebote por software (≈ 50 ms). Pulsación corta estando armado = nada (evita apagados accidentales);",
    "§durante el apagado = lo cancela.  LED: lento = precargando · fijo = armado · medio = apagando · rápido = falla/bloqueo.",
    "INDICADORES:  sin la Pi lista no se puede armar (un toque antes de tiempo = bip de aviso, no es falla).",
    "§BUZZER: 1 bip = encendido · 3 ascendentes = armado · 2 descendentes = apagado · 3 largos = error (bloqueo: cada 10 s).",
    "5 V DE LA PI3HAT:  verificar que su salida alcance para Pi 4B (hasta ≈ 3 A) + ESP32-S3 (≈ 0,25 A) + módulo de relé (≈ 0,08 A).",
    "§Si la ESP32-S3 va además por USB a la Pi, ya recibe 5 V por el USB: no conectar también su pin 5V",
    "§sin revisar que la placa tenga diodo (riesgo de alimentar en contra).",
]).replace("\n§", "\n                  ")
box(0.15, -6.9, 21.7, 4.6, "#f7f7f7", GRY, lw=1.2)
txt(0.4, -4.6, seq, 9.3, va="center", linespacing=1.6, family="DejaVu Sans")

# ---------------------------------------------------------------------
# Leyenda de líneas. Convención de esquema eléctrico (IEC 60617): todo
# cable físico es línea CONTINUA; el punteado se reserva para enlaces de
# comunicación (CAN, USB). No se usa la convención ISA-5.1 (señal eléctrica
# punteada) porque esa norma es para diagramas de instrumentación (P&ID).
# ---------------------------------------------------------------------
lx0, ly0, lw_, lh = 15.0, -6.25, 6.75, 3.3
box(lx0, ly0, lw_, lh, "#ffffff", GRY, lw=1.2)
txt(lx0 + 0.15, ly0 + lh - 0.2, "CONVENCIÓN DE LÍNEAS", 9.5, weight="bold", va="center")
ley = [
    (dict(c=RED, lw=3), "Potencia + (13S, 39–54,6 V)"),
    (dict(c=BLK, lw=3), "GND común"),
    (dict(c=ORG), "Rama de precarga (K2 + R_pre)"),
    (dict(c=BLU, lw=2.6), "+12 V lógica (LiPo 3S)"),
    (dict(c=CYA), "+5 V (salida de la pi3hat)"),
    (dict(c=GRN, lw=1.6), "Señal digital de la ESP32 (GPIO)"),
    (dict(c=PUR, lw=1.6), "Medición analógica (divisor → ADC)"),
    (dict(c=GRN, lw=1.6, ls="--"), "Enlace de comunicación (CAN, USB)"),
    (dict(c=BLK, lw=1.4), "Negro fino: conexiones internas de cada circuito"),
    ("tag", "Etiqueta: mismo nombre = mismo cable; punta = sentido"),
    (None, "K1, K2: bobina en LÓGICA, contacto en POTENCIA"),
]
for i, (sty, s) in enumerate(ley):
    yy = ly0 + lh - 0.5 - i * 0.262
    if sty == "tag":
        net_tag(lx0 + 0.2, yy, "X", c=PUR)
        net_tag(lx0 + 0.95, yy, "X", c=GRN, to="both", ls="--")
    elif sty is not None:
        line([lx0 + 0.2, lx0 + 1.4], [yy, yy], **sty)
    txt(lx0 + 1.8, yy, s, 8, va="center")

fig.savefig(OUT, dpi=150, bbox_inches="tight", pad_inches=0.25)
print("ok", OUT)
