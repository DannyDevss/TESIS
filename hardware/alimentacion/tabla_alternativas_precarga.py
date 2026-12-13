"""Tabla comparativa de las alternativas de encendido (corriente de irrupción) como imagen,
para el Marco Teórico. Acompaña a figura_alternativas_precarga.py.

Uso: python3 tabla_alternativas_precarga.py [salida.png]
Sin argumento escribe tabla_alternativas_precarga.png junto a este script.
"""
import sys
import textwrap
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle

OUT = sys.argv[1] if len(sys.argv) > 1 else str(Path(__file__).with_name("tabla_alternativas_precarga.png"))
plt.rcParams["font.family"] = ["Times New Roman", "Liberation Serif", "DejaVu Serif"]

ENCABEZADO = ["Alternativa", "Funcionamiento", "Ventajas", "Desventajas", "Evaluación"]
FILAS = [
    ["Conexión directa",
     "La batería se conecta al bus sin limitación.",
     "Sin costo ni componentes adicionales.",
     "No limita la corriente de irrupción ni el sobrevoltaje; genera arco; el fabricante la desaconseja.",
     "Descartada"],
    ["Precarga con resistencia fija",
     "Un pulsador carga el bus a través de una resistencia; luego se cierra el interruptor principal.",
     "Bajo costo, simple, componentes disponibles.",
     "Depende de la secuencia del operador; ante una falla la resistencia se sobrecalienta y se daña.",
     "Descartada"],
    ["Conector antichispa (XT90-S)",
     "Una resistencia integrada hace contacto antes que los terminales principales.",
     "No requiere secuencia; bajo costo; ampliamente usado.",
     "No funciona como interruptor; se desgasta con cada conexión.",
     "Alternativa válida"],
    ["Termistor NTC",
     "Su resistencia es alta en frío y baja al calentarse por la corriente.",
     "Un solo componente; automático.",
     "Se calienta en régimen continuo; requiere relé de puenteo; no limita si se reinicia en caliente.",
     "Descartada"],
    ["Termistor PTC autoprotegido",
     "Actúa como resistencia de precarga; ante una falla aumenta su resistencia y limita la corriente.",
     "Autoprotegido; bajo costo; conserva el interruptor principal.",
     "Depende de la secuencia del operador; disponibilidad limitada en Chile.",
     "Seleccionada"],
    ["Interruptor antichispa electrónico",
     "Un MOSFET carga el bus de forma gradual y se acciona con un botón.",
     "Integra precarga y encendido; sin arco.",
     "Máximo 60 V (poco margen); si falla en cortocircuito no permite apagar.",
     "Descartada"],
    ["Controlador activo (hot-swap)",
     "Un circuito integrado controla un MOSFET con arranque suave y límite de corriente.",
     "Alto desempeño; configurable; amplio rango de voltaje.",
     "Requiere diseñar y fabricar una placa; complejidad excesiva para TRL3.",
     "Descartada"],
    ["Contactor con precarga",
     "Una resistencia y un temporizador cargan el bus; luego cierra un contactor DC.",
     "Automático; robusto.",
     "Alto costo; la bobina consume energía en forma permanente.",
     "Descartada"],
]
SELECCIONADA = 4                       # índice de la fila elegida (se resalta)

ANCHOS = [2.3, 3.6, 3.0, 3.9, 1.6]     # pulgadas por columna
CHARS = [27, 44, 36, 48, 16]           # caracteres por línea al ajustar el texto
FS = 10.5
LINEA = 0.205                          # alto de una línea (pulgadas)
PAD = 0.09
BORDE, GRIS, VERDE = "#222222", "#e6e6e6", "#e3f1e6"


def ajustar(texto, n):
    return textwrap.wrap(texto, n, break_on_hyphens=False) or [""]


celdas = [[ajustar(t, CHARS[j]) for j, t in enumerate(f)] for f in [ENCABEZADO] + FILAS]
altos = [max(len(c) for c in fila) * LINEA + 2 * PAD for fila in celdas]
W, H = sum(ANCHOS), sum(altos)

fig = plt.figure(figsize=(W + 0.1, H + 0.1), dpi=300)
ax = fig.add_axes([0, 0, 1, 1]); ax.set_xlim(-0.05, W + 0.05); ax.set_ylim(H + 0.05, -0.05); ax.axis("off")

y = 0.0
for i, (fila, alto) in enumerate(zip(celdas, altos)):
    fondo = GRIS if i == 0 else (VERDE if i - 1 == SELECCIONADA else "white")
    negrita = i == 0 or i - 1 == SELECCIONADA
    x = 0.0
    for j, lineas in enumerate(fila):
        ax.add_patch(Rectangle((x, y), ANCHOS[j], alto, fc=fondo, ec=BORDE, lw=0.8))
        centrado = i == 0 or j == 4
        ax.text(x + (ANCHOS[j] / 2 if centrado else PAD), y + alto / 2, "\n".join(lineas),
                fontsize=FS, ha="center" if centrado else "left", va="center",
                weight="bold" if (negrita and (i == 0 or j in (0, 4))) else "normal",
                linespacing=1.25)
        x += ANCHOS[j]
    y += alto

fig.savefig(OUT, dpi=300, facecolor="white")
print("Escrito:", OUT)
