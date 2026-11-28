# -*- coding: utf-8 -*-
"""Union del pie de TPU con la tibia de PETG: cupula + espiga + pasador M2 transversal."""
import math
import os

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.patches import Circle, Polygon, Rectangle, Wedge
import numpy as np

AQUI = os.path.dirname(os.path.abspath(__file__))
plt.rcParams.update({'font.size': 8.5, 'font.family': 'DejaVu Sans'})
AZUL, NARANJA, GRIS, VERDE, ROJO, TPU = '#2f5f9e', '#d9822b', '#7a7a7a', '#3f8f4f', '#c05050', '#444'

R = 13.0            # radio de la cupula
D_ESP, H_ESP = 14.0, 6.0     # espiga: diametro y altura
ANCHO_TIBIA = 20.0  # ancho de la tibia en el extremo (direccion Y)
PARED = 3.0
# Pata (como mecanismo_d.py): 90/95 desde el 2026-10-09 (antes 80/85). De pie, la cadera a 0,78·(L1 + L2) sobre el pie;
# en el extremo de la zancada el pie esta a S/2 por delante, con S = 100 mm de esqueleto.py escalado por (L1 + L2) / 165.
L1, L2, FRAC_PIE = 90.0, 95.0, 0.78
ZANCADA = 100.0 * (L1 + L2) / 165.0


def fmt(x, d=0):
    return f'{x:.{d}f}'.replace('.', ',')


def inclinacion_tibia(x, z):
    """Angulo de la tibia respecto a la vertical (grados, pie hacia delante) con el pie en (x, z) desde la cadera."""
    c2 = (x * x + z * z - L1 * L1 - L2 * L2) / (2 * L1 * L2)
    q2 = math.acos(max(-1.0, min(1.0, c2)))
    q1 = math.atan2(x, -z) - math.atan2(L2 * math.sin(q2), L1 + L2 * math.cos(q2))
    return math.degrees(q1 + q2)


H_PIE = FRAC_PIE * (L1 + L2)
ANG_PIE = inclinacion_tibia(0.0, -H_PIE)                 # 37,5° con 90/95 (37,4° con 80/85)
ANG_ZANCADA = inclinacion_tibia(ZANCADA / 2, -H_PIE)     # 53° (52° con S = 100 sin escalar)


def cota(ax, p, q, texto, desplaz=(0, 0), color='k', fs=7.5):
    p, q = np.array(p, float), np.array(q, float)
    ax.annotate('', xy=q, xytext=p, arrowprops=dict(arrowstyle='<->', color=color, lw=0.9, shrinkA=0, shrinkB=0))
    m = (p + q) / 2 + np.array(desplaz)
    ax.text(m[0], m[1], texto, fontsize=fs, color=color, ha='center', va='center', bbox=dict(fc='white', ec='none', pad=1))


fig, (a, b) = plt.subplots(1, 2, figsize=(11.5, 6.2))

# ---------------------------------------------------------------- (a) corte por el plano del pasador (vista de frente, Y-Z)
# tibia (PETG): hueca, paredes de 3 mm, termina en z = 0 (centro del pie); alojamiento de la espiga
a.add_patch(Rectangle((-ANCHO_TIBIA / 2, 0), ANCHO_TIBIA, 60, fc=AZUL, alpha=0.3, ec=AZUL, lw=1.2))
a.add_patch(Rectangle((-ANCHO_TIBIA / 2 + PARED, H_ESP + 3), ANCHO_TIBIA - 2 * PARED, 60 - H_ESP - 3, fc='white', ec=AZUL, lw=0.8))
a.add_patch(Rectangle((-D_ESP / 2 - 0.15, 0), D_ESP + 0.3, H_ESP, fc='white', ec=AZUL, lw=0.8))
a.text(0, 40, 'tibia\nPETG\n(hueca)', ha='center', va='center', fontsize=8, color=AZUL)
# pie (TPU): cupula r=13 con centro en el origen + espiga
a.add_patch(Wedge((0, 0), R, 180, 360, fc=TPU, ec='k'))
a.add_patch(Rectangle((-D_ESP / 2, 0), D_ESP, H_ESP, fc=TPU, ec='k'))
a.text(0, -7.5, 'pie TPU 95A', ha='center', va='center', fontsize=8, color='white', weight='bold')
# pasador M2 transversal: tornillo a traves de la pared, la espiga y un inserto en la pared opuesta
zp = 3.0
a.add_patch(Rectangle((-ANCHO_TIBIA / 2 - 1.5, zp - 1), ANCHO_TIBIA - PARED + 1.5, 2, fc='#999', ec='k', lw=0.8))
a.add_patch(Rectangle((-ANCHO_TIBIA / 2 - 3.5, zp - 1.9), 2, 3.8, fc='#777', ec='k', lw=0.8))            # cabeza
a.add_patch(Rectangle((ANCHO_TIBIA / 2 - PARED, zp - 2), PARED, 4, fc='#b58a3a', ec='#6a4a10', lw=0.8))  # inserto
a.annotate('tornillo M2 × 16:\natraviesa la pared, la espiga\ny rosca en el inserto', xy=(-ANCHO_TIBIA / 2 - 2.5, zp), xytext=(-40, 18),
           fontsize=7.5, arrowprops=dict(arrowstyle='->', lw=0.8))
a.annotate('inserto roscado M2\nen la pared de PETG', xy=(ANCHO_TIBIA / 2 - 1.5, zp), xytext=(20, 22), fontsize=7.5,
           arrowprops=dict(arrowstyle='->', lw=0.8))
a.annotate('espiga ⌀14 × 6:\nlleva el cortante\ny centra el pie', xy=(D_ESP / 2, H_ESP / 2 + 1.5), xytext=(22, 8), fontsize=7.5,
           arrowprops=dict(arrowstyle='->', lw=0.8))
a.annotate(f'cara plana en el\ncentro del pie (z = −{L2:.0f}):\naquí apoya la compresión', xy=(-D_ESP / 2 - 2, 0), xytext=(-44, -10.5),
           fontsize=7.5, arrowprops=dict(arrowstyle='->', lw=0.8))
a.plot(0, 0, 'w+', ms=9, mew=1.5)
a.text(1.5, 1.2, 'centro', fontsize=7, color='white')
cota(a, (-R, -R - 4), (R, -R - 4), '⌀26', (0, -3))
cota(a, (R + 4, 0), (R + 4, -R), 'r 13', (4, 0))
a.axhline(-R, color='k', lw=1)
a.text(30, -R - 3, 'suelo', fontsize=7.5)
a.set_xlim(-46, 46)
a.set_ylim(-22, 62)
a.set_aspect('equal')
a.set_xlabel('y (mm)')
a.set_ylabel('z (mm), desde el centro del pie')
a.set_title('Corte de frente: cúpula + espiga + pasador', fontsize=10)
a.grid(alpha=0.2)

# ---------------------------------------------------------------- (b) vista de lado: la cupula sirve en todo el rango de inclinacion
b.add_patch(Rectangle((-7, 0), 14, 40, fc=AZUL, alpha=0.3, ec=AZUL, lw=1.2))
b.text(0, 30, 'tibia', ha='center', fontsize=8, color=AZUL)
b.add_patch(Wedge((0, 0), R, 180, 360, fc=TPU, ec='k'))
b.plot(0, 0, 'w+', ms=9, mew=1.5)
for ang, col, txt in ((0, VERDE, 'recta'), (ANG_PIE, NARANJA, f'de pie ({fmt(ANG_PIE, 1)}°)'),
                      (ANG_ZANCADA, ROJO, f'zancada ({fmt(ANG_ZANCADA)}°)')):
    t = math.radians(ang)
    # tibia inclinada 'ang' hacia delante: el contacto queda bajo el centro; giro del dibujo = giro de la tibia
    px, pz = R * math.sin(-t), -R * math.cos(t)          # punto de la cupula que toca el suelo, en el marco de la tibia
    b.plot(px, pz, 'o', color=col, ms=6)
    b.plot([0, px], [0, pz], color=col, lw=1)
    zt = pz - 3.5                                         # rotulo a la izquierda del arco punteado (radio R + 4)
    b.text(-math.sqrt(max(0.0, (R + 4) ** 2 - (zt + 1.5) ** 2)) - 0.8, zt, txt, fontsize=7.5, color=col, ha='right')
b.add_patch(Wedge((0, 0), R + 4, 180, 270, fc='none', ec=GRIS, ls=':', lw=1))
b.text(-29, 6, 'contacto siempre\nsobre el TPU,\nhasta 90° (punteado)', fontsize=7.5, color=GRIS)
b.set_xlim(-30, 22)
b.set_ylim(-22, 44)
b.set_aspect('equal')
b.set_xlabel('x, adelante (mm), en el marco de la tibia')
b.set_title('De lado: media esfera basta', fontsize=10)
b.grid(alpha=0.2)

fig.tight_layout()
ruta = os.path.join(AQUI, 'fig', 'pie_union.png')
fig.savefig(ruta, dpi=200)
print(ruta)
