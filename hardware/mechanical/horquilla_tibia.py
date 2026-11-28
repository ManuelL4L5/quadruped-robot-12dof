# -*- coding: utf-8 -*-
"""Dibujo explicativo de la horquilla de la tibia sobre el servo de rodilla (ST3215)."""
import math
import os

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.patches import Circle, Polygon, Rectangle
import numpy as np

AQUI = os.path.dirname(os.path.abspath(__file__))
plt.rcParams.update({'font.size': 8.5, 'font.family': 'DejaVu Sans'})
AZUL, NARANJA, GRIS, VERDE, ROJO = '#2f5f9e', '#d9822b', '#7a7a7a', '#3f8f4f', '#c05050'

# ST3215
W_CASE, L_CASE, EJE = 35.0, 45.22, 10.11          # ancho (direccion del eje), largo, eje desde el extremo de salida
HUB_D, HUB_MAS, HUB_MENOS = 19.2, 20.30, 16.95    # discos: diametro y caras exteriores desde el plano medio
T_MOT, T_PAS = 2.50, 2.20                         # espesor de cada disco
ARO_D = 14.0                                      # circulo de 4 x M3
T_BRAZO = 4.0                                     # espesor de cada brazo de la horquilla
R_BRAZO = 14.0                                    # radio del extremo del brazo alrededor del disco
HOLGURA = 15.5                                    # radio libre que debe dejar el muslo alrededor del eje


def cota(ax, p, q, texto, desplaz=(0, 0), color='k', fs=8):
    p, q = np.array(p, float), np.array(q, float)
    ax.annotate('', xy=q, xytext=p, arrowprops=dict(arrowstyle='<->', color=color, lw=0.9, shrinkA=0, shrinkB=0))
    m = (p + q) / 2 + np.array(desplaz)
    ax.text(m[0], m[1], texto, fontsize=fs, color=color, ha='center', va='center', bbox=dict(fc='white', ec='none', pad=1))


fig, (a, b) = plt.subplots(1, 2, figsize=(11.5, 6.2), gridspec_kw=dict(width_ratios=(1.25, 1)))

# ---------------------------------------------------------------- (a) frente de la rodilla (mirando a lo largo del eje X)
# y horizontal (plano medio del servo en 0), z vertical (eje de rodilla en 0; la cadera queda arriba)
a.add_patch(Rectangle((-W_CASE / 2, -EJE), W_CASE, L_CASE, fc=NARANJA, alpha=0.35, ec=NARANJA, lw=1.2))
a.text(0, 22, 'servo de\nrodilla\nST3215', ha='center', va='center', fontsize=8, color='#7a4a1a')
# discos
a.add_patch(Rectangle((HUB_MAS - T_MOT, -HUB_D / 2), T_MOT, HUB_D, fc='#8a5a2a', ec='#5a3a1a'))
a.add_patch(Rectangle((-HUB_MENOS, -HUB_D / 2), T_PAS, HUB_D, fc='#8a5a2a', ec='#5a3a1a'))
a.text(HUB_MAS + 6.5, 13, 'disco\nmotriz', ha='center', fontsize=7.5, color='#5a3a1a')
a.text(-HUB_MENOS - 6.5, 13, 'disco\npasivo', ha='center', fontsize=7.5, color='#5a3a1a')
# muslo: agarra la carcasa por encima de la zona que barren los brazos
a.add_patch(Rectangle((-W_CASE / 2 - 4, HOLGURA + 1), W_CASE + 8, L_CASE - EJE - HOLGURA + 8, fc=GRIS, alpha=0.25, ec=GRIS))
a.text(0, 49.5, 'muslo (agarra la carcasa por arriba)', ha='center', fontsize=8, color=GRIS)
# brazos de la horquilla y tibia
brazo_mot = Rectangle((HUB_MAS, -R_BRAZO), T_BRAZO, 2 * R_BRAZO, fc=AZUL, alpha=0.6, ec=AZUL)
brazo_pas = Rectangle((-HUB_MENOS - T_BRAZO, -R_BRAZO), T_BRAZO, 2 * R_BRAZO, fc=AZUL, alpha=0.6, ec=AZUL)
a.add_patch(brazo_mot)
a.add_patch(brazo_pas)
# tibia: los dos brazos bajan y se juntan en una viga fina
y_ext_mot, y_ext_pas = HUB_MAS + T_BRAZO, -HUB_MENOS - T_BRAZO
tibia = Polygon([(y_ext_pas, -R_BRAZO), (y_ext_mot, -R_BRAZO), (y_ext_mot - 1, -26), (9, -50), (9, -78), (13, -86),
                 (-13, -86), (-9, -78), (-9, -50), (y_ext_pas + 1, -26)], closed=True, fc=AZUL, alpha=0.6, ec=AZUL)
a.add_patch(tibia)
a.add_patch(Rectangle((-HUB_MENOS, -R_BRAZO), HUB_MAS + HUB_MENOS, R_BRAZO - HUB_D / 2 - 1, fc='white', ec='none'))  # hueco entre brazos
a.text(0, -66, 'tibia', ha='center', fontsize=8, color='white', weight='bold')
a.add_patch(Circle((0, -99), 13, fc='#333', ec='k'))
a.text(0, -99, 'pie TPU\n⌀26', ha='center', va='center', fontsize=7, color='white')
# tornillos M3 (linea del eje de cada uno, a +-7 del eje)
for y0, s in ((HUB_MAS, +1), (-HUB_MENOS, -1)):
    for zz in (-ARO_D / 2, ARO_D / 2):
        a.plot([y0 + s * (T_BRAZO + 3), y0 - s * 4], [zz, zz], color='k', lw=1.4)
a.text(HUB_MAS + T_BRAZO + 4, -10.5, '4 × M3\nen ⌀14', fontsize=7, va='center')
# eje de rodilla
a.axhline(0, color='k', lw=0.8, ls='-.')
a.text(-W_CASE / 2 - 24, 1.5, 'eje de rodilla', fontsize=7.5)
# cotas
cota(a, (-HUB_MENOS, -R_BRAZO - 5), (HUB_MAS, -R_BRAZO - 5), 'luz entre brazos 37,25', (0, -4.5), AZUL)
cota(a, (y_ext_pas, -R_BRAZO - 14), (y_ext_mot, -R_BRAZO - 14), f'ancho exterior {HUB_MAS + HUB_MENOS + 2 * T_BRAZO:.2f}', (0, -4.5), AZUL)
cota(a, (-W_CASE / 2, 37), (W_CASE / 2, 37), 'carcasa 35,00', (0, 4))
cota(a, (0, 5), (HUB_MAS, 5), '20,30', (0, 4), '#5a3a1a', 7.5)
cota(a, (-HUB_MENOS, 8), (0, 8), '16,95', (0, 4), '#5a3a1a', 7.5)
cota(a, (HUB_MAS + T_BRAZO + 10, -R_BRAZO), (HUB_MAS + T_BRAZO + 10, R_BRAZO), f'brazo\n{2 * R_BRAZO:.0f}', (7, 0), AZUL, 7.5)
a.set_xlim(-48, 50)
a.set_ylim(-116, 56)
a.set_aspect('equal')
a.set_xlabel('y (mm)')
a.set_ylabel('z (mm), cadera hacia arriba')
a.set_title('Frente de la rodilla: la tibia agarra los DOS discos', fontsize=10)
a.grid(alpha=0.2)

# ---------------------------------------------------------------- (b) lado (mirando a lo largo del eje de rodilla)
th = np.linspace(0, 2 * math.pi, 100)
b.add_patch(Circle((0, 0), HUB_D / 2, fc='#c9a27a', ec='#5a3a1a'))
b.add_patch(Circle((0, 0), 2.5, fc='white', ec='#5a3a1a'))
for k in range(4):
    ang = math.radians(45 + 90 * k)
    b.add_patch(Circle((ARO_D / 2 * math.cos(ang), ARO_D / 2 * math.sin(ang)), 1.6, fc='white', ec='k'))
# brazo: cabeza redonda + cuerpo que baja y se afina
cab = [(R_BRAZO * math.cos(t), R_BRAZO * math.sin(t)) for t in np.linspace(0, math.pi, 40)]
brazo = Polygon(cab + [(-R_BRAZO, 0), (-11, -30), (-6, -70), (6, -70), (11, -30), (R_BRAZO, 0)], closed=True,
                fc=AZUL, alpha=0.35, ec=AZUL, lw=1.3)
b.add_patch(brazo)
# carcasa del servo (detras del brazo): 24.72 de ancho, sube hacia la cadera
b.add_patch(Rectangle((-24.72 / 2, -EJE), 24.72, L_CASE, fc=NARANJA, alpha=0.25, ec=NARANJA, ls='--'))
b.text(0, 26, 'carcasa del servo\n(detrás del brazo,\nsube al muslo)', ha='center', fontsize=7.5, color='#7a4a1a')
b.add_patch(Circle((0, 0), HOLGURA, fill=False, ec=ROJO, ls=':', lw=1.2))
b.text(HOLGURA + 2, -HOLGURA + 2, f'r = {HOLGURA:.1f}: el muslo no\ndebe invadir este círculo', fontsize=7, color=ROJO)
b.plot(0, 0, 'k+', ms=9)
cota(b, (0, 0), (0, R_BRAZO), f'R {R_BRAZO:.0f}', (5, 0), AZUL, 7.5)
cota(b, (-HUB_D / 2, -HUB_D / 2 - 3), (HUB_D / 2, -HUB_D / 2 - 3), '⌀19,2', (0, -3.5), '#5a3a1a', 7.5)
b.text(0, -78, 'el brazo baja y se\nune al otro en la viga', ha='center', fontsize=8, color=AZUL)
b.set_xlim(-38, 38)
b.set_ylim(-84, 44)
b.set_aspect('equal')
b.set_xlabel('x (mm)')
b.set_ylabel('z (mm)')
b.set_title('Un brazo visto de lado: cabeza redonda sobre el disco', fontsize=10)
b.grid(alpha=0.2)

fig.tight_layout()
ruta = os.path.join(AQUI, 'fig', 'horquilla_tibia.png')
fig.savefig(ruta, dpi=200)
print(ruta)
