# -*- coding: utf-8 -*-
"""Propuesta de distribucion de la electronica en el cuerpo, a escala sobre el esqueleto.

Ejes del robot: X adelante, Y izquierda, Z arriba; origen en el centro del cuerpo, a la altura de los
ejes de abduccion. Cotas del esqueleto: D_x = 200, w_r = 45; servos de abduccion tumbados con el cuerpo
hacia el centro (ver RA-Proyecto-Esqueleto-Pata).
"""
import os

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.patches import Circle, Rectangle

AQUI = os.path.dirname(os.path.abspath(__file__))
plt.rcParams.update({'font.size': 8, 'font.family': 'DejaVu Sans'})
AZUL, NARANJA, GRIS, VERDE, ROJO, MORADO = '#2f5f9e', '#d9822b', '#7a7a7a', '#3f8f4f', '#c05050', '#7b4fa0'

DX, WR = 200.0, 45.0
SL, SW, SH, SE = 45.22, 24.72, 35.0, 10.11          # ST3215
HUB_MAS, HUB_MENOS, T_BRAZO = 20.30, 16.95, 4.0
X_BRAZO_INT = DX / 2 - HUB_MENOS                     # cara del disco pasivo (brazo interior de la horquilla)
BAHIA_X = X_BRAZO_INT - T_BRAZO - 3.0                # bahia central libre: hasta 3 mm del brazo interior
PARED_Y = 58.0                                       # cara interior de las paredes laterales
Z_FONDO = -17.5                                      # cara de abajo del suelo del cuerpo (placa de 2,5 mm)
# Pata, para la altura de pie (como mecanismo_d.py): 90/95 desde el 2026-10-09 (antes 80/85). De pie, el eje de cadera
# queda D_Z bajo el de abduccion y 0,78·(L1 + L2) sobre el centro del pie, y el suelo R_PIE mas abajo.
L1, L2, FRAC_PIE, D_Z, R_PIE = 90.0, 95.0, 0.78, 30.0, 13.0
Z_SUELO = -(D_Z + FRAC_PIE * (L1 + L2) + R_PIE)


def caja(ax, x0, x1, y0, y1, texto, color, alpha=0.3, ls='-', fs=7, peso='normal', txtcolor=None):
    ax.add_patch(Rectangle((x0, y0), x1 - x0, y1 - y0, fc=color, alpha=alpha, ec=color, lw=1.2, ls=ls))
    if texto:
        ax.text((x0 + x1) / 2, (y0 + y1) / 2, texto, ha='center', va='center', fontsize=fs,
                color=txtcolor or 'black', weight=peso)


def servos_abduccion(ax):
    for sx in (1, -1):
        for sy in (1, -1):
            x0, x1 = sx * DX / 2 - SH / 2, sx * DX / 2 + SH / 2
            y_ext, y_int = sy * (WR + SE), sy * (WR - (SL - SE))
            caja(ax, min(x0, x1), max(x0, x1), min(y_ext, y_int), max(y_ext, y_int), 'servo\nabd.', NARANJA, 0.35)
            y_con = sy * (WR - (SL - SE) - 6)
            caja(ax, min(x0, x1), max(x0, x1), min(y_int, y_con), max(y_int, y_con), '', GRIS, 0.25, '--')
            ax.plot(sx * DX / 2, sy * WR, 'o', color=ROJO, ms=4)
            # brazo interior de la horquilla: barre alrededor del eje de abduccion
            xb0, xb1 = sx * (X_BRAZO_INT - T_BRAZO), sx * X_BRAZO_INT
            ax.add_patch(Rectangle((min(xb0, xb1), sy * WR - 22 if sy > 0 else sy * WR - 22), T_BRAZO, 44,
                                   fc='none', ec=ROJO, hatch='////', lw=0.8))


fig, (a, b, c) = plt.subplots(3, 1, figsize=(9.2, 15.5), gridspec_kw=dict(height_ratios=(1, 1, 0.75)))

# ============================================================ (a) nivel inferior: suelo del cuerpo
for ax in (a, b):
    ax.add_patch(Rectangle((-DX / 2 - SH / 2, -PARED_Y), DX + SH, 2 * PARED_Y, fc='#f4f6f9', ec=GRIS, lw=1.2))
    ax.add_patch(Rectangle((-BAHIA_X, -PARED_Y), 2 * BAHIA_X, 2 * PARED_Y, fc='none', ec=AZUL, lw=0.8, ls=':'))
    servos_abduccion(ax)
    ax.axhline(0, color=GRIS, lw=0.5, ls='-.')
    ax.axvline(0, color=GRIS, lw=0.5, ls='-.')

caja(a, -54, 54, -17.25, 17.25, 'batería 3S 2200 mAh\n108 × 34,5 × 25 · 183 g', VERDE, 0.35, fs=7.5, peso='bold')
caja(a, -21, 21, 21, 54, 'adaptador\nbus IZQ\n42 × 33', AZUL, 0.3)
caja(a, -21, 21, -54, -21, 'adaptador\nbus DER\n42 × 33', AZUL, 0.3)
caja(a, -74, -60, -20, 20, 'nodo\nP+/P−', MORADO, 0.3, fs=6.5)
caja(a, -74, -30, 30, 54, 'XT60 + fusible\nprincipal 30 A', ROJO, 0.25, fs=6.5)
caja(a, -74, -30, -54, -30, 'C1 1000 µF\n+ TVS', MORADO, 0.2, fs=6.5)
caja(a, 26, 61, -54, -30, 'Matek BEC\n35 × 24', NARANJA, 0.3, fs=6.5)
caja(a, 26, 61, 30, 54, 'F2 5 A + C2\n(rama lógica)', MORADO, 0.2, fs=6.5)
a.annotate('brazo interior de la horquilla de abducción:\nzona que barre al girar (no poner nada)', xy=(-81, -45),
           xytext=(-60, -78), fontsize=7, color=ROJO, arrowprops=dict(arrowstyle='->', color=ROJO, lw=0.8))
a.annotate(f'bahía central libre: {2 * BAHIA_X:.0f} × {2 * PARED_Y:.0f} mm', xy=(BAHIA_X, 50), xytext=(40, 70),
           fontsize=7, color=AZUL, arrowprops=dict(arrowstyle='->', color=AZUL, lw=0.8))
a.text(0, -66, 'conectores de los servos de abducción hacia el centro (gris discontinuo: 6 mm para el cable)',
       ha='center', fontsize=6.5, color=GRIS)
a.set_title('Nivel inferior (suelo del cuerpo, z ≈ −15 a +10): peso abajo y al centro', fontsize=10)

# ============================================================ (b) nivel superior: cubierta de la Pi
caja(b, -54, 54, -17.25, 17.25, '', VERDE, 0.08, '--')
caja(b, -42.5, 42.5, -28, 28, '', AZUL, 0.3)
b.text(0, 17, 'Raspberry Pi 5  85 × 56', ha='center', va='center', fontsize=8, weight='bold')
for hx in (-39.0, 19.0):
    for hy in (-24.5, 24.5):
        b.add_patch(Circle((hx, hy), 1.4, fc='white', ec='k', lw=0.8))
caja(b, 42.5, 45.5, -28, 28, '', AZUL, 0.5)
b.text(47, -34, 'USB-A / Ethernet\n(sobresalen 3 mm)', fontsize=6.5, ha='center', color=AZUL)
caja(b, -20, 42.7, 30, 55.4, 'ESP32-S3-DevKitC-1  62,7 × 25,4\n(sin agujeros: va en zócalo o con clip)', VERDE, 0.3, fs=6.5)
b.annotate('USB a la Pi\n(cable corto)', xy=(42.7, 42), xytext=(58, 66), fontsize=6.5, arrowprops=dict(arrowstyle='->', lw=0.8))
caja(b, -13, 13, -7.5, 7.5, 'IMU', MORADO, 0.45, fs=7, peso='bold')
b.text(0, -12, 'ICM-20948, 26 × 15, bajo la Pi', ha='center', fontsize=6, color=MORADO)
caja(b, -40, 22.7, -55.4, -30, 'libre: paso de cables\n(o cámara, futuro)', GRIS, 0.1, '--', fs=6.5)
b.text(0, -73, 'Pi sobre separadores M2,5 de ~10 mm: debajo cabe la IMU; agujeros ⌀2,7 en patrón 58 × 49, a 3,5 mm de los bordes',
       ha='center', fontsize=6.5, color=GRIS)
b.set_title('Nivel superior (cubierta, z ≈ +15 en adelante): cómputo', fontsize=10)

for ax in (a, b):
    ax.set_xlim(-128, 128)
    ax.set_ylim(-84, 84)
    ax.set_aspect('equal')
    ax.set_xlabel('x, adelante (mm)')
    ax.set_ylabel('y, izquierda (mm)')
    ax.grid(alpha=0.2)

# ============================================================ (c) corte lateral por el eje central
c.add_patch(Rectangle((-DX / 2 - SH / 2, Z_FONDO), DX + SH, 2.5, fc=GRIS, alpha=0.5, ec=GRIS))
c.text(95, -21.5, 'suelo 2,5 mm', fontsize=6.5, color=GRIS)
for sx in (1, -1):
    x0 = sx * DX / 2 - SH / 2
    caja(c, x0, x0 + SH, -SW / 2, SW / 2, 'servo\nabd.', NARANJA, 0.35, fs=6.5)
    c.plot(sx * DX / 2, 0, 'o', color=ROJO, ms=4)
caja(c, -54, 54, -15, 10, 'batería (25 mm)', VERDE, 0.35, fs=7)
c.add_patch(Rectangle((-BAHIA_X, 13), 2 * BAHIA_X, 2.5, fc=GRIS, alpha=0.5, ec=GRIS))
c.text(-BAHIA_X + 2, 17, 'cubierta', fontsize=6.5, color=GRIS)
for hx in (-39, 19):
    c.add_patch(Rectangle((hx - 1.5, 15.5), 3, 10, fc='#bbb', ec='k', lw=0.6))
caja(c, -13, 13, 15.5, 19, '', MORADO, 0.6)
c.text(0, 21.5, 'IMU', ha='center', fontsize=6, color=MORADO)
caja(c, -42.5, 42.5, 25.5, 27.1, '', AZUL, 0.6)
caja(c, 21, 45.5, 27.1, 43.5, 'puertos\n≈ 16', AZUL, 0.2, fs=6)
caja(c, -28, 12, 27.1, 38, 'disipador\nactivo', AZUL, 0.15, '--', fs=6)
c.plot([-60, 60], [52, 52], color=GRIS, lw=2)
c.text(62, 52, 'tapa (≈ +52): rejilla sobre el ventilador', fontsize=6.5, va='center', color=GRIS)
c.annotate('', xy=(-110, 52), xytext=(-110, -17.5), arrowprops=dict(arrowstyle='<->', lw=0.8))
c.text(-113, 31, '≈ 70 mm', rotation=90, ha='right', va='center', fontsize=7)
c.text(0, -34, f'de pie, el suelo queda en z = −{-Z_SUELO:.0f}: ≈ {Z_FONDO - Z_SUELO:.0f} mm de luz bajo el cuerpo', ha='center',
       fontsize=7, color=GRIS)
c.set_xlim(-128, 128)
c.set_ylim(-40, 62)
c.set_aspect('equal')
c.set_xlabel('x, adelante (mm)')
c.set_ylabel('z (mm)')
c.set_title('Corte lateral por el centro (alturas orientativas: ajustar con los STEP)', fontsize=10)
c.grid(alpha=0.2)

fig.tight_layout()
ruta = os.path.join(AQUI, 'fig', 'cuerpo_distribucion.png')
fig.savefig(ruta, dpi=190)
print(ruta, f'bahia central {2 * BAHIA_X:.0f} x {2 * PARED_Y:.0f} mm')
