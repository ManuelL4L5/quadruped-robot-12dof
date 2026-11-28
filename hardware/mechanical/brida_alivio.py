# -*- coding: utf-8 -*-
"""Esquema del alivio de tension del cable con una brida (zip tie) en la salida del servo."""
import os

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.patches import FancyBboxPatch, PathPatch, Rectangle
from matplotlib.path import Path
import numpy as np

AQUI = os.path.dirname(os.path.abspath(__file__))
plt.rcParams.update({'font.size': 9, 'font.family': 'DejaVu Sans'})
AZUL, NARANJA, GRIS, VERDE, ROJO, NEGRO = '#2f5f9e', '#d9822b', '#7a7a7a', '#3f8f4f', '#c05050', '#222'


def servo(ax, x0, y0):
    """Servo visto de lado (cuerpo vertical, conector arriba). Devuelve el punto de salida del cable."""
    ax.add_patch(Rectangle((x0, y0), 25, 45, fc=NARANJA, alpha=0.35, ec=NARANJA, lw=1.2))
    ax.text(x0 + 12.5, y0 + 20, 'servo\nST3215', ha='center', va='center', fontsize=8, color='#7a4a1a')
    for dx in (5, 14):
        ax.add_patch(Rectangle((x0 + dx, y0 + 45), 6, 4, fc='#eee', ec=NEGRO, lw=1))
    ax.text(x0 + 12.5, y0 + 52.5, 'conectores', ha='center', fontsize=7.5)
    return x0 + 8, y0 + 49


def cable(ax, puntos, color=NEGRO):
    verts = np.array(puntos)
    codes = [Path.MOVETO] + [Path.CURVE4] * (len(verts) - 1)
    ax.add_patch(PathPatch(Path(verts, codes), fc='none', ec=color, lw=3.2, capstyle='round'))


def pared(ax, x0, y0, alto, ranuras=()):
    ax.add_patch(Rectangle((x0, y0), 4, alto, fc=GRIS, alpha=0.5, ec=GRIS))
    for y in ranuras:
        ax.add_patch(Rectangle((x0 - 0.5, y), 5, 2, fc='white', ec=GRIS))


fig, (a, b, c) = plt.subplots(1, 3, figsize=(12.5, 5.2), gridspec_kw=dict(width_ratios=(1, 1, 0.9)))

# ---------------- (a) sin brida
sx, sy = servo(a, 20, 5)
cable(a, [(sx, sy), (sx, sy + 12), (sx + 10, sy + 20), (sx + 30, sy + 30)])
a.annotate('', xy=(sx + 42, sy + 38), xytext=(sx + 30, sy + 30), arrowprops=dict(arrowstyle='->', lw=2.2, color=ROJO))
a.text(sx + 30, sy + 44, 'tirón', color=ROJO, fontsize=9, weight='bold')
a.annotate('todo el tirón\nllega al conector', xy=(sx, sy + 2), xytext=(-2, sy + 30), fontsize=8, color=ROJO,
           arrowprops=dict(arrowstyle='->', color=ROJO, lw=1))
a.text(sx - 14, sy + 6, '✗', color=ROJO, fontsize=16, weight='bold')
a.set_title('Sin alivio de tensión', fontsize=10, color=ROJO)

# ---------------- (b) con brida
sx, sy = servo(b, 20, 5)
pared(b, 52, 5, 90, ranuras=(sy + 6, sy + 16))         # pared del soporte con dos ranuras
b.text(54, 100, 'pared del\nsoporte\nimpreso', ha='center', fontsize=7.5, color=GRIS)
# el cable sube, se apoya en la pared y sale hacia arriba
cable(b, [(sx, sy), (sx, sy + 6), (sx + 30, sy + 8), (sx + 41, sy + 11)])
cable(b, [(sx + 41, sy + 11), (sx + 41, sy + 30), (sx + 46, sy + 45), (sx + 62, sy + 60)])
# la brida: entra por una ranura, rodea el cable, sale por la otra y se cierra
brida = [(50, sy + 7), (44, sy + 7), (44, sy + 17), (50, sy + 17)]
b.plot(*zip(*brida), color=VERDE, lw=2.6, solid_capstyle='round')
b.plot([55.5, 57.5, 57.5, 55.5], [sy + 7, sy + 7, sy + 17, sy + 17], color=VERDE, lw=2.6)
b.add_patch(Rectangle((57, sy + 10), 3.5, 4, fc=VERDE, ec=VERDE))
b.text(62, sy + 12, 'brida\n(cierre)', fontsize=7.5, color=VERDE, va='center')
b.annotate('', xy=(sx + 74, sy + 68), xytext=(sx + 62, sy + 60), arrowprops=dict(arrowstyle='->', lw=2.2, color=ROJO))
b.text(sx + 62, sy + 74, 'tirón', color=ROJO, fontsize=9, weight='bold')
b.annotate('el tirón lo aguanta la brida\ny la pared; el conector no\nse entera', xy=(47, sy + 12), xytext=(-2, sy + 40),
           fontsize=8, color=VERDE, arrowprops=dict(arrowstyle='->', color=VERDE, lw=1))
b.text(sx - 14, sy + 6, '✓', color=VERDE, fontsize=16, weight='bold')
b.annotate('tramo flojo entre\nconector y brida', xy=(sx + 20, sy + 7), xytext=(sx + 12, sy + 24), fontsize=7, color=GRIS,
           ha='center', arrowprops=dict(arrowstyle='->', color=GRIS, lw=0.8))
b.set_title('Con brida a 10–15 mm de la salida', fontsize=10, color=VERDE)

for ax in (a, b):
    ax.set_xlim(-5, 100)
    ax.set_ylim(-14, 112)
    ax.set_aspect('equal')
    ax.axis('off')

# ---------------- (c) detalle: la pared vista de canto, con las dos ranuras
c.add_patch(Rectangle((0, 0), 40, 6, fc=GRIS, alpha=0.5, ec=GRIS))
c.text(20, -5, 'pared (canto), 4–6 mm', ha='center', fontsize=8, color=GRIS)
for x in (11, 26):
    c.add_patch(Rectangle((x, -0.5), 3, 7, fc='white', ec=GRIS))
c.text(12.5, 9.5, '3 × 1,5', ha='center', fontsize=7.5)
c.text(27.5, 9.5, '3 × 1,5', ha='center', fontsize=7.5)
c.annotate('', xy=(26, 12.5), xytext=(14, 12.5), arrowprops=dict(arrowstyle='<->', lw=0.9))
c.text(20, 14, '≈ 12', ha='center', fontsize=7.5)
c.add_patch(plt.Circle((20, 10.5), 3.2, fc=NEGRO, ec=NEGRO))
c.text(20, 10.5, 'cable', ha='center', va='center', fontsize=6, color='white')
# la brida: rectángulo alrededor del cable pasando por las ranuras
c.plot([12.5, 12.5, 27.5, 27.5], [-3, 15.5, 15.5, -3], color=VERDE, lw=2.6)
c.plot([12.5, 27.5], [-3, -3], color=VERDE, lw=2.6)
c.add_patch(Rectangle((26, -6), 5, 4.5, fc=VERDE, ec=VERDE))
c.text(33, -4, 'cierre', fontsize=7.5, color=VERDE, va='center')
c.text(20, 24, 'Brida de 2,5 mm: entra por una ranura,\nabraza el cable y sale por la otra.\nSmallDog las pone a 16 y 20 mm del eje\nde la rodilla, en el brazo de la horquilla.', ha='center', fontsize=8)
c.set_xlim(-6, 46)
c.set_ylim(-12, 34)
c.set_aspect('equal')
c.axis('off')
c.set_title('Detalle de las ranuras', fontsize=10)

fig.tight_layout()
ruta = os.path.join(AQUI, 'fig', 'brida_alivio.png')
fig.savefig(ruta, dpi=200)
print(ruta)
