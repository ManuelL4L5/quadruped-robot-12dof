# -*- coding: utf-8 -*-
"""Sensor de contacto del pie: un FSR en el techo del alojamiento de la espiga (cambios sobre pie_union.py).

Todo el empuje vertical del suelo pasa por la espiga y llega al FSR:
  - la cara plana del pie deja de apoyar en la tibia (luz de 1 mm);
  - el agujero del pasador M2 en la espiga pasa a ser un ojal, así que el pasador solo retiene;
  - colgado, el pie baja 0,25 mm y la espiga deja de tocar el FSR: sin apoyo la lectura es cero.
El FSR no necesita recorrido, así que no hay pieza que deslice ni se trabe con las cargas laterales.
"""
import os

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.patches import Circle, Rectangle, Wedge
import numpy as np

AQUI = os.path.dirname(os.path.abspath(__file__))
plt.rcParams.update({'font.size': 8.5, 'font.family': 'DejaVu Sans'})
AZUL, NARANJA, GRIS, VERDE, ROJO, TPU = '#2f5f9e', '#d9822b', '#7a7a7a', '#3f8f4f', '#c05050', '#444'

R = 13.0                     # radio de la cupula (igual que pie_union)
D_ESP, H_ESP = 14.0, 8.0     # espiga: diametro y altura (antes 6 mm: ahora guia ella sola)
HOLGURA = 0.25               # juego vertical: colgado, la espiga queda a 0,25 mm del FSR
LUZ = 1.0                    # la tibia termina 1 mm por encima de la cara plana del pie
ANCHO_TIBIA, PARED = 20.0, 3.0
FSR_D, FSR_ACT = 7.6, 5.1    # FSR 400: disco total y area activa
FSR_E = 0.35                 # espesor del FSR: medirlo con el pie de rey y usar ese valor en el rebaje
Z_PAS, D_PAS = 4.0, 2.0      # pasador M2 transversal
Z_TECHO = H_ESP + HOLGURA    # techo del alojamiento = cara sensible del FSR
GPIO = {'DI': 4, 'DD': 5, 'TI': 1, 'TD': 2}     # ADC1 del ESP32-S3 (cableado del 2026-11-17; antes DI 2, TI 4, TD 1)


def fmt(x, d=1):
    return f'{x:.{d}f}'.replace('.', ',')


def cota(ax, p, q, texto, desplaz=(0, 0), color='k', fs=7.5):
    p, q = np.array(p, float), np.array(q, float)
    ax.annotate('', xy=q, xytext=p, arrowprops=dict(arrowstyle='<->', color=color, lw=0.9, shrinkA=0, shrinkB=0))
    m = (p + q) / 2 + np.array(desplaz)
    ax.text(m[0], m[1], texto, fontsize=fs, color=color, ha='center', va='center', bbox=dict(fc='white', ec='none', pad=1))


fig, (a, b) = plt.subplots(1, 2, figsize=(12.5, 6.6), gridspec_kw=dict(width_ratios=[1.35, 1]))

# ---------------------------------------------------------------- (a) corte por el plano del pasador (vista de frente, Y-Z)
alto = 60.0
# tibia (PETG): empieza en z = LUZ; paredes de 3 mm; techo macizo de 3 mm sobre el alojamiento
a.add_patch(Rectangle((-ANCHO_TIBIA / 2, LUZ), ANCHO_TIBIA, alto - LUZ, fc=AZUL, alpha=0.3, ec=AZUL, lw=1.2))
z_hueco = Z_TECHO + FSR_E + 3.0
a.add_patch(Rectangle((-ANCHO_TIBIA / 2 + PARED, z_hueco), ANCHO_TIBIA - 2 * PARED, alto - z_hueco, fc='white', ec=AZUL, lw=0.8))
a.add_patch(Rectangle((-D_ESP / 2 - 0.15, LUZ), D_ESP + 0.3, Z_TECHO - LUZ, fc='white', ec=AZUL, lw=0.8))
a.text(0, 42, 'tibia\nPETG\n(hueca)', ha='center', va='center', fontsize=8, color=AZUL)
# rebaje del FSR en el techo y canal de la cola hacia el hueco de la tibia
a.add_patch(Rectangle((-FSR_D / 2 - 0.2, Z_TECHO), FSR_D + 0.4, FSR_E, fc='white', ec=AZUL, lw=0.6))
a.add_patch(Rectangle((FSR_D / 2 - 1.0, Z_TECHO), 2.0, z_hueco - Z_TECHO, fc='white', ec=AZUL, lw=0.6))
# FSR: disco y area activa
a.add_patch(Rectangle((-FSR_D / 2, Z_TECHO), FSR_D, FSR_E, fc=NARANJA, ec='#8a4a10', lw=0.8))
a.add_patch(Rectangle((-FSR_ACT / 2, Z_TECHO), FSR_ACT, FSR_E, fc=ROJO, ec='none'))
# cables del FSR subiendo por el hueco
for dx, col in ((0.0, ROJO), (0.9, 'k')):
    a.plot([FSR_D / 2 + dx - 0.4, FSR_D / 2 + dx - 0.4, 3.0 + dx], [Z_TECHO + FSR_E, z_hueco + 2, alto - 4], color=col, lw=1.1)
# pie (TPU): cupula r = 13 con centro en el origen + espiga mas alta, colgada (tocando el pasador por arriba)
a.add_patch(Wedge((0, 0), R, 180, 360, fc=TPU, ec='k'))
a.add_patch(Rectangle((-D_ESP / 2, 0), D_ESP, H_ESP, fc=TPU, ec='k'))
a.text(0, -7.5, 'pie TPU 95A', ha='center', va='center', fontsize=8, color='white', weight='bold')
# ojal en la espiga: el pasador apoya en su borde superior al colgar; abajo queda HOLGURA + 0,2 de margen
z_ojal0, z_ojal1 = Z_PAS - D_PAS / 2 - HOLGURA - 0.2, Z_PAS + D_PAS / 2
a.add_patch(Rectangle((-D_ESP / 2, z_ojal0), D_ESP, z_ojal1 - z_ojal0, fc='white', ec='k', lw=0.6))
# pasador M2 transversal (tornillo + inserto), como en pie_union
a.add_patch(Rectangle((-ANCHO_TIBIA / 2 - 1.5, Z_PAS - 1), ANCHO_TIBIA - PARED + 1.5, 2, fc='#999', ec='k', lw=0.8))
a.add_patch(Rectangle((-ANCHO_TIBIA / 2 - 3.5, Z_PAS - 1.9), 2, 3.8, fc='#777', ec='k', lw=0.8))
a.add_patch(Rectangle((ANCHO_TIBIA / 2 - PARED, Z_PAS - 2), PARED, 4, fc='#b58a3a', ec='#6a4a10', lw=0.8))

a.annotate(f'FSR 400 (disco ⌀{fmt(FSR_D)}, zona activa ⌀{fmt(FSR_ACT)})\nen un rebaje del techo, al ras:\nla cara plana de la espiga lo aprieta',
           xy=(-1.5, Z_TECHO + FSR_E / 2), xytext=(-47, 31), fontsize=7.5, color='#8a4a10',
           arrowprops=dict(arrowstyle='->', color='#8a4a10', lw=0.8))
a.annotate('canal de 2 mm: la cola del FSR\nsube al hueco de la tibia', xy=(FSR_D / 2, Z_TECHO + 2.2), xytext=(15, 25),
           fontsize=7.5, arrowprops=dict(arrowstyle='->', lw=0.8))
a.annotate(f'colgado, la espiga queda a {fmt(HOLGURA, 2)} mm\ndel FSR: sin apoyo, lectura cero',
           xy=(-4.5, H_ESP + HOLGURA / 2), xytext=(-47, 17), fontsize=7.5,
           arrowprops=dict(arrowstyle='->', lw=0.8))
a.annotate(f'ojal {fmt(D_PAS + 0.2)} × {fmt(z_ojal1 - z_ojal0, 2)} en la espiga:\nel pasador solo retiene el pie,\nya no carga la compresión',
           xy=(-D_ESP / 2 + 1.0, Z_PAS - 1.6), xytext=(-47, 4.5), fontsize=7.5, arrowprops=dict(arrowstyle='->', lw=0.8))
a.annotate(f'luz de {LUZ:.0f} mm: la cara plana del pie\nya no apoya en la tibia, así que\ntodo el empuje pasa por el FSR',
           xy=(-D_ESP / 2 - 1.2, LUZ / 2), xytext=(-47, -14), fontsize=7.5, arrowprops=dict(arrowstyle='->', lw=0.8))
a.annotate(f'espiga ⌀{D_ESP:.0f} × {H_ESP:.0f}\n(antes × 6): ahora\nguía ella sola', xy=(D_ESP / 2, 6.5), xytext=(17, 10),
           fontsize=7.5, arrowprops=dict(arrowstyle='->', lw=0.8))
a.annotate('2 cables finos\nhacia la rodilla', xy=(4.0, alto - 6), xytext=(15, 52), fontsize=7.5,
           arrowprops=dict(arrowstyle='->', lw=0.8))
a.plot(0, 0, 'w+', ms=9, mew=1.5)
cota(a, (-R, -R - 4), (R, -R - 4), '⌀26 (sin cambios)', (0, -3))
a.axhline(-R, color='k', lw=1)
a.text(24, -R - 3, 'suelo', fontsize=7.5)
a.set_xlim(-50, 40)
a.set_ylim(-22, 62)
a.set_aspect('equal')
a.set_xlabel('y (mm)')
a.set_ylabel('z (mm), desde el centro del pie')
a.set_title('Corte de frente: el FSR en el techo del alojamiento', fontsize=10)
a.grid(alpha=0.2)

# ---------------------------------------------------------------- (b) conexion al ESP32-S3 y lectura
b.set_xlim(0, 100)
b.set_ylim(0, 100)
b.axis('off')
b.set_title('Conexión y lectura (una por pie)', fontsize=10)
x0 = 22
b.plot([x0 - 8, x0 + 8], [92, 92], color='k', lw=1.5)
b.text(x0, 95, '3V3 del ESP32-S3', ha='center', fontsize=8)
b.plot([x0, x0], [92, 84], color='k', lw=1.2)
b.add_patch(Rectangle((x0 - 4, 70), 8, 14, fc=NARANJA, alpha=0.6, ec='#8a4a10'))
b.text(x0 + 6, 77, 'FSR del pie\n(≈ abierto en vacío,\nunos kΩ apretado)', fontsize=7.5, va='center')
b.plot([x0, x0], [70, 58], color='k', lw=1.2)
b.plot(x0, 60, 'ko', ms=4)
b.plot([x0, x0 + 26], [60, 60], color='k', lw=1.2)
b.text(x0 + 27, 60, 'entrada ADC1', va='center', fontsize=8)
b.plot([x0, x0], [58, 50], color='k', lw=1.2)
b.add_patch(Rectangle((x0 - 3, 36), 6, 14, fc='white', ec='k'))
b.text(x0 - 5, 43, '10 kΩ', ha='right', va='center', fontsize=8)
b.plot([x0, x0], [36, 28], color='k', lw=1.2)
b.plot([x0 + 12, x0 + 12], [60, 47], color='k', lw=1.0)
b.plot([x0 + 8, x0 + 16], [47, 47], color='k', lw=1.6)
b.plot([x0 + 8, x0 + 16], [45, 45], color='k', lw=1.6)
b.plot([x0 + 12, x0 + 12], [45, 28], color='k', lw=1.0)
b.text(x0 + 17, 46, '100 nF', va='center', fontsize=8)
b.plot([x0 - 8, x0 + 20], [28, 28], color='k', lw=1.5)
b.text(x0 + 6, 24.5, 'GND', ha='center', fontsize=8)
filas = '\n'.join(f'  {p}: GPIO{g}' for p, g in GPIO.items())
b.text(62, 92, 'Pie → entrada', fontsize=8.5, weight='bold', va='top')
b.text(62, 87, filas, fontsize=8.5, va='top', family='DejaVu Sans Mono')
b.text(58, 50, 'Entradas del ADC1, tal como\nquedaron cableadas (17-11).\nEl bus trasero va en\nGPIO17/18 y la IMU en 10–14.', fontsize=7.5, va='top', color=GRIS)
b.text(2, 17, 'Lectura discreta, como pide el profesor: contacto = 1 si la tensión pasa\n'
              'un umbral de subida y vuelve a 0 bajo uno de bajada (histéresis).\n'
              'Calibrar colgando pesos conocidos del pie. De regalo, la lectura analógica\n'
              'muestra cómo se reparte el peso entre las patas al mover la base.',
       fontsize=7.8, va='top')
b.text(2, 3, 'Si se rompe un cable, la resistencia de 10 kΩ deja la entrada en 0 V: «sin contacto».',
       fontsize=7.5, color=GRIS)

fig.tight_layout()
ruta = os.path.join(AQUI, 'fig', 'pie_contacto.png')
fig.savefig(ruta, dpi=200)
print(ruta)
