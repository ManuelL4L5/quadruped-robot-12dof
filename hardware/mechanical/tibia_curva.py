# -*- coding: utf-8 -*-
"""Como curvar la tibia sin tocar la cinematica: el centro del pie se queda en la linea recta."""
import math
import os

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.patches import Circle, Polygon, Wedge
import numpy as np

AQUI = os.path.dirname(os.path.abspath(__file__))
plt.rcParams.update({'font.size': 8.5, 'font.family': 'DejaVu Sans'})
AZUL, NARANJA, GRIS, VERDE, ROJO = '#2f5f9e', '#d9822b', '#7a7a7a', '#3f8f4f', '#c05050'
FONDO = dict(fc='white', ec='none', pad=1)              # fondo de los rotulos que pasan sobre el borde del eje

L1, L2, R_PIE, HUB_D, R_BRAZO = 90.0, 95.0, 13.0, 19.2, 14.0   # patas de 90/95 (antes 80/85), como mecanismo_d.py
FRAC_PIE = 0.78         # de pie, la cadera queda a 0,78·(L1 + L2) sobre el centro del pie, que esta bajo la cadera
Z_HORQ = -22.0          # hasta donde llegan rectos los brazos de la horquilla
E = 10.0                # flecha maxima de la curva (mm)


def fmt(x, d=0):
    return f'{x:.{d}f}'.replace('.', ',')


def pose_de_pie():
    """Cadera respecto a la rodilla e inclinacion de la tibia (grados, pie hacia delante) en la pose de pie."""
    h = FRAC_PIE * (L1 + L2)
    a_ = math.acos((L1 * L1 + h * h - L2 * L2) / (2 * L1 * h))     # muslo respecto a la vertical
    cadera = (L1 * math.sin(a_), L1 * math.cos(a_))
    return cadera, math.degrees(math.atan2(cadera[0], h - cadera[1]))


def eje_tibia(desplaz_pie=0.0, e=E):
    """Linea media de la tibia: recta en la horquilla, luego un arco suave hasta el pie."""
    s = np.linspace(0, 1, 80)
    z = Z_HORQ + (-L2 - Z_HORQ) * s
    x = e * np.sin(math.pi * s) + desplaz_pie * s
    return np.concatenate([[0.0], x]), np.concatenate([[0.0], z])


def contorno(x, z, ancho_arriba=20.0, ancho_abajo=13.0):
    """Contorno del tubo alrededor de la linea media (ancho variable)."""
    t = np.linspace(0, 1, len(x))
    w = (ancho_arriba + (ancho_abajo - ancho_arriba) * t) / 2
    dx, dz = np.gradient(x), np.gradient(z)
    n = np.hypot(dx, dz)
    nx, nz = -dz / n, dx / n
    izq = np.column_stack([x + w * nx, z + w * nz])
    der = np.column_stack([x - w * nx, z - w * nz])
    return np.vstack([izq, der[::-1]])


def dibujar_tibia(ax, desplaz_pie=0.0, angulo=0.0, color=AZUL, mostrar_cuerda=True):
    x, z = eje_tibia(desplaz_pie)
    c, s = math.cos(math.radians(angulo)), math.sin(math.radians(angulo))
    rot = lambda px, pz: (c * px + s * pz, -s * px + c * pz)     # giro del pie hacia delante
    poly = np.array([rot(px, pz) for px, pz in contorno(x, z)])
    ax.add_patch(Polygon(poly, closed=True, fc=color, alpha=0.35, ec=color, lw=1.4))
    # horquilla: cabeza redonda sobre el disco
    ax.add_patch(Circle((0, 0), R_BRAZO, fc=color, alpha=0.35, ec=color, lw=1.2))
    ax.add_patch(Circle((0, 0), HUB_D / 2, fc='#c9a27a', ec='#5a3a1a'))
    ax.plot(0, 0, 'k+', ms=8)
    # pie: esfera centrada en el extremo de la linea media
    pie = rot(x[-1], z[-1])
    ax.add_patch(Circle(pie, R_PIE, fc='#333', ec='k'))
    if mostrar_cuerda:
        q = rot(0, -L2)
        ax.plot([0, q[0]], [0, q[1]], ls='--', color='k', lw=1)
    return pie


fig, (a, b, c) = plt.subplots(1, 3, figsize=(12.5, 6.0))

# ---------------- (a) bien: el pie vuelve a la linea recta
pie = dibujar_tibia(a)
z_flecha = (Z_HORQ - L2) / 2                            # z de la flecha maxima (mitad del arco)
a.annotate(f'línea recta rodilla → centro del pie:\nL2 = {L2:.0f} mm, igual que en el esqueleto', xy=(0, -50), xytext=(22, -20),
           fontsize=8, bbox=FONDO, arrowprops=dict(arrowstyle='->', lw=0.9))
a.annotate('flecha de la curva\n10–15 mm (hasta 20\nsin engordar la pared)', xy=(E + 5, z_flecha + 0.5), xytext=(30, z_flecha - 8.5),
           fontsize=8, color=AZUL, bbox=FONDO, arrowprops=dict(arrowstyle='->', color=AZUL, lw=0.9))
a.annotate('centro del pie\nSOBRE la línea', xy=pie, xytext=(24, -L2 - 13), fontsize=8, color=VERDE, weight='bold',
           arrowprops=dict(arrowstyle='->', color=VERDE, lw=1))
a.text(0, 22, 'eje de rodilla', ha='center', fontsize=8)
a.annotate('', xy=(-14, Z_HORQ), xytext=(-14, 0), arrowprops=dict(arrowstyle='<->', lw=0.8))
a.text(-16, -11, 'brazos\nrectos\n22', ha='right', va='center', fontsize=7.5)
a.set_title('✓ Así: curva libre, pie en la línea', fontsize=10, color=VERDE)

# ---------------- (b) mal: el pie se va de la linea (como el trazo a mano)
pie = dibujar_tibia(b, desplaz_pie=16.0, color=ROJO)
b.plot([0, pie[0]], [0, pie[1]], color=ROJO, lw=1.2)
d = math.hypot(*pie)
delta = math.degrees(math.atan2(pie[0], -pie[1]))
b.annotate(f'eslabón real: {fmt(d, 1)} mm\ninclinado δ = {delta:.0f}°', xy=(pie[0] / 2 + 2, pie[1] / 2), xytext=(26, -30),
           fontsize=8, color=ROJO, bbox=FONDO, arrowprops=dict(arrowstyle='->', color=ROJO, lw=0.9))
b.annotate('pie fuera de la línea', xy=pie, xytext=(28, -L2 - 15), fontsize=8, color=ROJO, weight='bold', bbox=FONDO,
           arrowprops=dict(arrowstyle='->', color=ROJO, lw=1))
b.text(-8, -L2 - 33, 'Funciona, pero L2 y el cero de la rodilla cambian:\nhay que arrastrar δ en la cinemática,\nel URDF, la calibración y el control.',
       fontsize=7.5, color=ROJO, ha='left', bbox=FONDO)
b.set_title('✗ Así no: el pie se desplaza de la línea', fontsize=10, color=ROJO)

for ax in (a, b):
    ax.set_xlim(-40, 62)
    ax.set_ylim(-L2 - 45, 30)
    ax.set_aspect('equal')
    ax.set_xlabel('x, adelante (mm)')
    ax.grid(alpha=0.2)
a.set_ylabel('z (mm)')

# ---------------- (c) la tibia buena en la pose de pie, con muslo y suelo
hip, ang = pose_de_pie()                                # cadera respecto a la rodilla e inclinacion de la tibia, de pie
c.plot([0, hip[0]], [0, hip[1]], color=GRIS, lw=6, alpha=0.5, solid_capstyle='round')
c.text(hip[0] - 4, hip[1] + 8, 'cadera', fontsize=8, ha='center')
ux, uz = hip[0] / math.hypot(*hip), hip[1] / math.hypot(*hip)
vx, vz = -uz, ux
esq = [(a_ * ux + b_ * vx, a_ * uz + b_ * vz) for a_, b_ in ((-10.11, -12.36), (35.11, -12.36), (35.11, 12.36), (-10.11, 12.36))]
c.add_patch(Polygon(esq, closed=True, fc=NARANJA, alpha=0.35, ec=NARANJA))
c.annotate('servo de\nrodilla', xy=(15 * ux + 7 * vx, 15 * uz + 7 * vz), xytext=(-40, 42), fontsize=7.5, color='#7a4a1a',
           arrowprops=dict(arrowstyle='->', color='#7a4a1a', lw=0.8))
pie = dibujar_tibia(c, angulo=-ang, mostrar_cuerda=False)      # pie hacia delante
c.axhline(pie[1] - R_PIE, color='k', lw=1)
c.fill_between([-45, 95], pie[1] - R_PIE - 8, pie[1] - R_PIE, color='#e8e8e8')
c.text(pie[0] + R_PIE + 3, pie[1] - R_PIE + 4, 'suelo', fontsize=8)
c.text(-30, -40, f'tibia inclinada {fmt(ang, 1)}°:\nla curva la endereza\nabajo, como el Unitree', fontsize=8, color=AZUL)
c.set_xlim(-45, 95)
c.set_ylim(pie[1] - R_PIE - 10, hip[1] + 15)
c.set_aspect('equal')
c.set_xlabel('x, adelante (mm)')
c.set_title('La tibia curva en la pose de pie', fontsize=10)
c.grid(alpha=0.2)

fig.tight_layout()
ruta = os.path.join(AQUI, 'fig', 'tibia_curva.png')
fig.savefig(ruta, dpi=200)
print(ruta)
