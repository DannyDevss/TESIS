"""Figura de 4 paneles con los esquemas simplificados de las alternativas de encendido
(limitación de la corriente de irrupción) para el Marco Teórico.

(a) Precarga con resistencia fija o PTC   (b) NTC con relé de puenteo
(c) Conector antichispa (XT90-S)          (d) Interruptor con MOSFET

Uso: python3 figura_alternativas_precarga.py [salida.png]
Sin argumento escribe alternativas_precarga.png junto a este script.
"""
import sys
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle, Circle, Polygon
import numpy as np

OUT = sys.argv[1] if len(sys.argv) > 1 else str(Path(__file__).with_name("alternativas_precarga.png"))
plt.rcParams["font.family"] = ["Times New Roman", "Liberation Serif", "DejaVu Serif"]

LW = 1.8
BLK, RED, GRY, BLU = "#222222", "#c0392b", "#666666", "#1f5f8b"
YT, YB = 3.6, 0.8          # riel positivo y negativo
XBAT, XC, XL = 0.9, 7.3, 8.3


class Panel:
    def __init__(self, ax):
        self.ax = ax
        ax.set_xlim(0, 10); ax.set_ylim(-0.35, 5.6); ax.set_aspect("equal"); ax.axis("off")

    def line(self, xs, ys, c=BLK, lw=LW, **k):
        self.ax.plot(xs, ys, color=c, lw=lw, solid_capstyle="round", **k)

    def dot(self, x, y, c=BLK, r=0.07):
        self.ax.add_patch(Circle((x, y), r, color=c, zorder=5))

    def txt(self, x, y, s, size=10, c=BLK, **k):
        self.ax.text(x, y, s, fontsize=size, color=c, **k)

    # ---- componentes ----
    def battery(self):
        x = XBAT
        self.line([x, x], [YB, 1.75]); self.line([x, x], [2.65, YT], RED)
        for i, yy in enumerate(np.linspace(1.8, 2.6, 4)):
            w = 0.38 if i % 2 else 0.2
            self.line([x - w, x + w], [yy, yy], lw=2.6 if w > 0.3 else 1.8)
        self.txt(x - 0.55, 2.55, "+", 11, RED, weight="bold", ha="center")
        self.txt(x - 0.55, 1.65, "−", 11, weight="bold", ha="center")
        self.txt(x + 0.45, 2.2, "Batería\n13S", 9, ha="left", va="center")

    def bus_and_load(self, x_from_top, x_from_bot):
        self.line([x_from_top, XL], [YT, YT], RED)
        self.line([x_from_bot, XL], [YB, YB])
        # condensador del bus
        self.dot(XC, YT, RED); self.dot(XC, YB)
        self.line([XC, XC], [YT, 2.33], RED); self.line([XC, XC], [2.07, YB])
        self.line([XC - 0.32, XC + 0.32], [2.33, 2.33], lw=2.4)
        self.line([XC - 0.32, XC + 0.32], [2.07, 2.07], lw=2.4)
        self.txt(XC - 0.42, 2.2, "C$_{bus}$", 9, ha="right", va="center")
        # carga
        self.ax.add_patch(Rectangle((XL, YB - 0.05), 1.5, YT - YB + 0.1, fill=False, ec=BLK, lw=LW))
        self.txt(XL + 0.75, 2.2, "Contro-\nladores\n+\nmotores", 8.5, ha="center", va="center")

    def resistor(self, x0, x1, y, c=BLK, n=5):
        xs = np.linspace(x0 + 0.12, x1 - 0.12, 2 * n + 1)
        ys = [y] + [y + (0.15 if i % 2 else -0.15) for i in range(1, 2 * n)] + [y]
        self.line([x0, x0 + 0.12], [y, y], c); self.line(xs, ys, c); self.line([x1 - 0.12, x1], [y, y], c)

    def thermistor(self, x0, x1, y, label, c=BLK):
        self.resistor(x0, x1, y, c)
        xm = (x0 + x1) / 2
        self.line([xm - 0.55, xm + 0.45], [y - 0.38, y + 0.38], c, lw=1.2)
        self.line([xm - 0.75, xm - 0.55], [y - 0.38, y - 0.38], c, lw=1.2)
        self.txt(xm + 0.5, y + 0.3, label, 8.5, c, ha="left", va="bottom")

    def switch(self, x0, x1, y, c=BLK):
        self.dot(x0, y, c, 0.06); self.dot(x1, y, c, 0.06)
        self.line([x0, x1 - 0.05], [y, y + 0.42], c)

    def pushbutton(self, x0, x1, y, c=BLK):
        self.dot(x0, y, c, 0.06); self.dot(x1, y, c, 0.06)
        self.line([x0 - 0.05, x1 + 0.05], [y + 0.25, y + 0.25], c)
        xm = (x0 + x1) / 2
        self.line([xm, xm], [y + 0.25, y + 0.5], c)
        self.line([xm - 0.15, xm + 0.15], [y + 0.5, y + 0.5], c)

    def title(self, s):
        self.txt(5, -0.05, s, 11.5, ha="center", va="center", weight="bold")


fig, axs = plt.subplots(2, 2, figsize=(13, 8.2), dpi=300)
fig.patch.set_facecolor("white")
plt.subplots_adjust(left=0.01, right=0.99, top=0.99, bottom=0.01, wspace=0.04, hspace=0.06)
pa, pb, pc, pd = (Panel(a) for a in axs.flat)

# ---------------- (a) Precarga con R o PTC ----------------
p = pa
p.battery()
p.line([XBAT, 2.4], [YT, YT], RED); p.dot(2.4, YT, RED)
p.line([2.4, 3.3], [YT, YT], RED); p.switch(3.3, 4.6, YT); p.line([4.6, 6.2], [YT, YT], RED)
p.txt(3.95, YT - 0.3, "Interruptor principal", 8.5, ha="center", va="top")
p.line([2.4, 2.4], [YT, 4.7], RED); p.line([2.4, 2.8], [4.7, 4.7], RED)
p.pushbutton(2.8, 3.5, 4.7); p.line([3.5, 4.1], [4.7, 4.7], RED)
p.thermistor(4.1, 5.5, 4.7, "R o PTC")
p.line([5.5, 6.2], [4.7, 4.7], RED); p.line([6.2, 6.2], [4.7, YT], RED); p.dot(6.2, YT, RED)
p.txt(3.15, 5.3, "Pulsador", 8.5, ha="center")
p.line([XBAT, XC], [YB, YB])
p.bus_and_load(6.2, XBAT)
p.title("(a) Precarga con resistencia fija o termistor PTC")

# ---------------- (b) NTC con relé de puenteo ----------------
p = pb
p.battery()
p.line([XBAT, 2.6], [YT, YT], RED); p.dot(2.6, YT, RED)
p.line([2.6, 3.3], [YT, YT], RED); p.thermistor(3.3, 5.3, YT, "NTC  (−t°)")
p.line([5.3, 6.2], [YT, YT], RED); p.dot(6.2, YT, RED)
p.line([2.6, 2.6], [YT, 4.8], RED); p.line([2.6, 3.7], [4.8, 4.8], RED)
p.switch(3.7, 4.9, 4.8); p.line([4.9, 6.2], [4.8, 4.8], RED); p.line([6.2, 6.2], [4.8, YT], RED)
p.txt(4.3, 5.35, "Contacto del relé K (puentea al NTC)", 8.5, ha="center")
p.line([XBAT, XC], [YB, YB])
p.bus_and_load(6.2, XBAT)
p.title("(b) Termistor NTC con relé de puenteo")

# ---------------- (c) Conector antichispa XT90-S ----------------
p = pc
p.battery()
p.line([XBAT, 2.6], [YT, YT], RED); p.dot(2.6, YT, RED)
# pin principal (rail)
p.line([2.6, 4.7], [YT, YT], RED)
p.ax.add_patch(Circle((4.7, YT), 0.09, fill=False, ec=BLK, lw=1.4))
p.ax.add_patch(Circle((5.35, YT), 0.09, fill=False, ec=BLK, lw=1.4))
p.line([5.44, 6.2], [YT, YT], RED); p.dot(6.2, YT, RED)
p.txt(5.02, YT - 0.5, "Pin principal", 8.5, ha="center", va="top")
# pin antichispa (rama superior, contacta primero)
p.line([2.6, 2.6], [YT, 4.7], RED); p.line([2.6, 3.0], [4.7, 4.7], RED)
p.resistor(3.0, 4.4, 4.7); p.txt(3.7, 4.42, "R integrada", 8.5, ha="center", va="top")
p.line([4.4, 4.95], [4.7, 4.7], RED)
p.ax.add_patch(Circle((4.95, 4.7), 0.09, fill=False, ec=BLK, lw=1.4))
p.ax.add_patch(Circle((5.2, 4.7), 0.09, fill=False, ec=BLK, lw=1.4))
p.line([5.29, 6.2], [4.7, 4.7], RED); p.line([6.2, 6.2], [4.7, YT], RED)
p.txt(5.3, 4.92, "Pin antichispa (contacta primero)", 8.5, ha="center", va="bottom")
p.ax.add_patch(Rectangle((4.45, YT - 0.38), 1.17, 1.6, fill=False, ec=BLU, lw=1.2, ls="--"))
p.txt(4.4, YT + 0.42, "XT90-S", 9, BLU, ha="right", va="center", weight="bold")
p.line([XBAT, XC], [YB, YB])
p.bus_and_load(6.2, XBAT)
p.title("(c) Conector antichispa (XT90-S)")

# ---------------- (d) Interruptor con MOSFET ----------------
p = pd
p.battery()
p.line([XBAT, XC], [YT, YT], RED)
p.bus_and_load(XBAT, 5.0)
# MOSFET canal N en el negativo (lado bajo)
xs_, xd_ = 4.0, 5.0
p.line([XBAT, xs_], [YB, YB]); p.dot(xs_, YB, r=0.05); p.dot(xd_, YB, r=0.05)
p.line([xs_, xs_], [YB, 1.25]); p.line([xd_, xd_], [YB, 1.25])
for a, b in [(xs_, 4.25), (4.38, 4.62), (4.75, xd_)]:
    p.line([a, b], [1.25, 1.25], lw=2.4)
p.line([4.5, 4.5], [1.25, 1.05], lw=1.2)
p.ax.add_patch(Polygon([[4.43, 1.12], [4.57, 1.12], [4.5, 1.25]], color=BLK))
p.line([xs_ + 0.05, xd_ - 0.05], [1.45, 1.45], lw=2.0)
p.line([4.5, 4.5], [1.45, 1.95])
p.txt(5.1, 1.3, "MOSFET", 8.5, ha="left", va="center")
# control de arranque suave + botón
p.ax.add_patch(Rectangle((3.4, 1.95), 2.2, 0.75, fill=False, ec=BLU, lw=1.4))
p.txt(4.5, 2.32, "Control\n(arranque suave)", 8.5, BLU, ha="center", va="center")
p.line([3.4, 2.9], [2.32, 2.32], BLU); p.pushbutton(2.3, 2.9, 2.32, BLU)
p.txt(2.6, 2.95, "Botón", 8.5, BLU, ha="center")
p.title("(d) Interruptor electrónico con MOSFET")

fig.savefig(OUT, dpi=300, facecolor="white")
print("Escrito:", OUT)
