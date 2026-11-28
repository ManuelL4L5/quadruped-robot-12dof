# -*- coding: utf-8 -*-
"""Hub doble de patas en perfboard y circuito de una pata montado, a escala.

Figura 1 (hub_perfboard.png): hub doble DI + DD con conectores a 90°. Vista superior, vista inferior
espejada, corte transversal, esquema, ubicación en la cuna delantera, notas de armado y, en el panel (g), los
calibres de cable decididos el 2026-11-05. La lámina anterior (2026-10-19) está en anteriores/.
Figura 2 (pata_circuito.png): diagrama de bloques de la pata DI y vista lateral montada. Es la v1, con el
hub simple y conectores rectos; se rehace cuando se confirmen el hub doble y los buses.

Perfboard 5 x 7 cm de paso 2,54 mm; conectores Molex 5264 de 3 pines a 90° (paso 2,50 mm, 12 V en el
centro). Filas del hub doble: anillo de GND (0 y 16), pines de DI (2), 12 V de DI (6), GND central (8),
12 V de DD (10), pines de DD (14). Cotas del cuerpo y de la pata: esqueleto v1 y despiece.
"""
import math
import os

import matplotlib
matplotlib.use('Agg')
import matplotlib.patheffects as pe
import matplotlib.pyplot as plt
from matplotlib.lines import Line2D
from matplotlib.patches import Circle, FancyBboxPatch, Polygon, Rectangle, Wedge

AQUI = os.path.dirname(os.path.abspath(__file__))
FIG = os.path.join(AQUI, 'fig')
os.makedirs(FIG, exist_ok=True)
plt.rcParams.update({'font.size': 8.5, 'font.family': 'DejaVu Sans'})

P = 2.54
NC, NR = 15, 17
PLACA, BORDE, PAD, AGUJERO = '#2f6d45', '#1f4a2e', '#cdb56a', '#10181f'
ROJO, NEGRO, DATO, GRIS, AZUL, SERVO = '#d64541', '#2b2b2b', '#e3b505', '#7c848f', '#1f3b73', '#2e333b'
OCRE, NARANJA, UART = '#b08a00', '#d9822b', '#3b4f8f'
SOLD, CUERPO, ENCHUFE, CUNA = '#c9ccd1', '#f1efe8', '#ebe6da', '#8f73b3'
KAPTON = '#d98c1f'

# filas: anillo de GND (0 y 16), pines DI (2), 12 V DI (6), GND central (8), 12 V DD (10), pines DD (14)
F_GA, F_PI, F_VI, F_GM, F_VD, F_PD, F_GC = 0, 2, 6, 8, 10, 14, 16
# (columna del primer pin, conector, articulación, ID). Arriba, pata DI: GND, 12 V y DATA de izquierda a
# derecha. Abajo, pata DD, girados 180°: DATA, 12 V y GND.
ARRIBA = [(1, 'J1', 'ABD', 1), (6, 'J2', 'CAD', 2), (11, 'J3', 'ROD', 3)]
ABAJO = [(1, 'J4', 'ABD', 4), (6, 'J5', 'CAD', 5), (11, 'J6', 'ROD', 6)]
C_DI, C_DD = 6, 11                             # condensadores: DI entre las filas 6 y 8, DD entre la 8 y la 10
MONTAJE = [(10, 4), (4, 12)]                   # agujeros de 2,2 mm para M2 de nylon
GRUESOS = [(1, 6), (1, 8), (2, 8), (1, 10)]    # agrandar a 1,5 mm para el 18 AWG
# conector a 90°, aproximado (medir el real): ancho, fondo detrás de los pines, fondo delante, alto
CA, CF_ATRAS, CF_DELANTE, CH = 10.0, 2.0, 9.0, 6.5
Y0_ROBOT = 8 * P                               # la fila 8 cae sobre el eje del robot (y = 0)


def X(c, espejo=False):
    return (NC - 1 - c) * P if espejo else c * P


def Y(r):
    return -r * P


def pines(c, arriba):
    return list(zip((c, c + 1, c + 2), (NEGRO, ROJO, DATO) if arriba else (DATO, ROJO, NEGRO)))


def placa(ax, espejo=False, filas_x=None, cols_y=None):
    ax.add_patch(Rectangle((-P / 2, Y(NR - 1) - P / 2), NC * P, NR * P, fc=PLACA, ec=BORDE, lw=1.5, zorder=1))
    for c in range(NC):
        for r in range(NR):
            ax.add_patch(Circle((X(c, espejo), Y(r)), 0.8, fc=PAD, ec='none', zorder=1))
            ax.add_patch(Circle((X(c, espejo), Y(r)), 0.42, fc=AGUJERO, ec='none', zorder=1))
    if cols_y is not None:
        for c in range(NC):
            ax.text(X(c, espejo), cols_y, str(c), ha='center', va='center', fontsize=6.3, color='#555')
    if filas_x is not None:
        for r in range(NR):
            ax.text(filas_x, Y(r), str(r), ha='center', va='center', fontsize=6.3, color='#555')
    ax.set_aspect('equal')
    ax.axis('off')


def soldadura(ax, c, r, espejo=True):
    ax.add_patch(Circle((X(c, espejo), Y(r)), 0.95, fc=SOLD, ec='#8d9096', lw=0.6, zorder=6))


def linea(ax, pts, color, lw, espejo=True, z=4, **kw):
    ax.plot([X(c, espejo) for c, r in pts], [Y(r) for c, r in pts], color=color, lw=lw, solid_capstyle='round',
            solid_joinstyle='round', zorder=z, **kw)


def curva(ax, pts, color, lw, z=7, ls='-'):
    ax.plot([p[0] for p in pts], [p[1] for p in pts], color=color, lw=lw, zorder=z, ls=ls, solid_capstyle='round', solid_joinstyle='round')


def flecha(ax, pts, color, lw=2.0):
    ax.annotate('', pts[-1], pts[-2], arrowprops=dict(arrowstyle='-|>', color=color, lw=lw, mutation_scale=11, shrinkA=0, shrinkB=0))


def cota(ax, p0, p1, txt='', dxy=(0, 0), fs=7.2):
    ax.annotate('', p1, p0, arrowprops=dict(arrowstyle='<->', lw=0.7, color='#444', shrinkA=0, shrinkB=0))
    if txt:
        ax.text((p0[0] + p1[0]) / 2 + dxy[0], (p0[1] + p1[1]) / 2 + dxy[1], txt, ha='center', va='center', fontsize=fs, color='#333')


def nota(ax, txt, xy, xytext, fs=7.4, **kw):
    ax.annotate(txt, xy, xytext, fontsize=fs, va='center', arrowprops=dict(arrowstyle='->', lw=0.8, color=kw.pop('color_flecha', 'k')), **kw)


# ============================================================ figura 1: el hub doble
# (a)–(f) conservan el tamaño de la lámina del 2026-10-19 (18,6 in de alto con los márgenes por defecto); la tabla
# de cables (g) va debajo, con alto fijo en pulgadas.
ALTO_G, HUECO_G = 3.15, 0.6
H_FIG = 18.6 + ALTO_G + HUECO_G - 1.7
fig = plt.figure(figsize=(16, H_FIG))
gs = fig.add_gridspec(3, 2, height_ratios=(5.4, 4.0, 7.0), hspace=0.07, wspace=0.03,
                      top=1 - 0.12 * 18.6 / H_FIG, bottom=1 - 0.89 * 18.6 / H_FIG)
a, b = fig.add_subplot(gs[0, 0]), fig.add_subplot(gs[0, 1])
corte, esq = fig.add_subplot(gs[1, 0]), fig.add_subplot(gs[1, 1])
ubic, notas = fig.add_subplot(gs[2, 0]), fig.add_subplot(gs[2, 1])
cables = fig.add_axes((0.125, 1 - (0.89 * 18.6 + HUECO_G + ALTO_G) / H_FIG, 0.83, ALTO_G / H_FIG))

# ---- (a) vista superior
placa(a, filas_x=X(NC - 1) + 2.5, cols_y=13.8)
for fila, lista, s in ((F_PI, ARRIBA, 1), (F_PD, ABAJO, -1)):
    for c, j, art, sid in lista:
        xc, yp = X(c + 1), Y(fila)
        y_fr = yp + s * CF_DELANTE
        a.add_patch(Rectangle((xc - CA / 2, min(yp - s * CF_ATRAS, y_fr)), CA, CF_ATRAS + CF_DELANTE, fc=CUERPO, ec='#8a8a8a',
                              lw=1, alpha=0.93, zorder=5))
        a.add_patch(Rectangle((xc - CA / 2 + 0.9, min(y_fr, y_fr - s * 1.1)), CA - 1.8, 1.1, fc='#6b665c', zorder=6))
        for cc, col in pines(c, s > 0):
            a.add_patch(Rectangle((X(cc) - 0.45, yp - 0.45), 0.9, 0.9, fc=col, ec='k', lw=0.4, zorder=7))
        a.text(xc, yp + s * 4.7, f'{j} · {art}\nID {sid}', ha='center', va='center', fontsize=7, weight='bold', linespacing=1.15, zorder=7)
        a.annotate('', (xc, y_fr + s * 7.6), (xc, y_fr + s * 0.5), arrowprops=dict(arrowstyle='-|>', color=GRIS, lw=2.2, mutation_scale=12))
for col, r_mas in ((C_DI, F_VI), (C_DD, F_VD)):
    xc, y_mas, y_menos = X(col), Y(r_mas), Y(F_GM)
    yc = (y_mas + y_menos) / 2
    arriba_menos = y_menos > yc
    a.add_patch(Circle((xc, yc), 5.0, fc=AZUL, ec='k', lw=1, zorder=5))
    a.add_patch(Wedge((xc, yc), 5.0, (90 if arriba_menos else 270) - 30, (90 if arriba_menos else 270) + 30, fc='#aebfe3', ec='none', zorder=5))
    a.text(xc, y_mas, '+', ha='center', va='center', color='white', fontsize=11, weight='bold', zorder=7)
    a.text(xc, yc + (4.0 if arriba_menos else -4.0), '−', ha='center', va='center', color=AZUL, fontsize=12, weight='bold', zorder=7)
    a.text(xc, yc, '1000 µF', ha='center', va='center', color='white', fontsize=6, zorder=7)
for c, r in MONTAJE:
    a.add_patch(Circle((X(c), Y(r)), 1.9, fc='#ececec', ec='#666', lw=0.8, zorder=6))
    a.plot([X(c) - 1.1, X(c) + 1.1], [Y(r)] * 2, color='#666', lw=0.9, zorder=7)
    a.plot([X(c)] * 2, [Y(r) - 1.1, Y(r) + 1.1], color='#666', lw=0.9, zorder=7)
for c, r in GRUESOS:
    a.add_patch(Circle((X(c), Y(r)), 1.05, fill=False, ec='white', lw=1.3, zorder=7))
entradas = [([(-17, Y(3.1)), (X(2.6), Y(3.1)), (X(4), Y(4))], OCRE, 2.4),
            ([(-17, Y(3.9)), (X(0) - 2.4, Y(4)), (X(0), Y(4))], NEGRO, 2.0),
            ([(-17, Y(5.3)), (X(1) - 2.6, Y(6)), (X(1), Y(6))], ROJO, 4.6),
            ([(-17, Y(6.5)), (X(1) - 2.6, Y(8)), (X(1), Y(8))], NEGRO, 4.6),
            ([(-17, Y(9.5)), (X(1) + 0.2, Y(9.0)), (X(2), Y(8))], NEGRO, 4.6),
            ([(-17, Y(10.7)), (X(1) - 2.6, Y(10)), (X(1), Y(10))], ROJO, 4.6)]
for pts, col, lw in entradas:
    curva(a, pts, col, lw, z=8)
    a.plot(*pts[-1], 'o', color=col, mec='k', mew=0.5, ms=4.2, zorder=9)
a.text(-18.5, Y(3.5), 'DATA + GND, 22 AWG trenzados\n← adaptador DEL (un solo par)', ha='right', va='center', fontsize=7.6, color=OCRE)
a.text(-18.5, Y(5.9), '+12 V y GND de la pata DI, 18 AWG\n← su fusible de 10 A', ha='right', va='center', fontsize=7.6, color=ROJO)
a.text(-18.5, Y(10.1), '+12 V y GND de la pata DD, 18 AWG\n← su fusible de 10 A', ha='right', va='center', fontsize=7.6, color=ROJO)
nota(a, 'M2 de nylon', (X(4) - 1.7, Y(12) - 0.9), (-30, Y(13.6)))
nota(a, 'M2 de nylon', (X(10) + 1.7, Y(4) - 0.6), (43, Y(4.2)))
nota(a, 'conector a 90°: la abertura mira hacia\nfuera y el cable sale de lado, hacia su pata', (X(12) + 5.1, 2.4), (43, 8.2))
nota(a, 'condensadores de 1000 µF / 25 V:\nla franja (−) de los dos hacia la fila 8', (X(C_DD) + 4.6, Y(8.4)), (43, Y(9.3)))
a.text(X(7), 18.9, '↑ hacia la pata DI (lado izquierdo del robot)', ha='center', fontsize=9.5, weight='bold')
a.text(X(7), -56.7, '↓ hacia la pata DD (lado derecho del robot)', ha='center', fontsize=9.5, weight='bold')
a.text(-52, -61.2, '← atrás: ventana de bus', ha='left', fontsize=8, color='#555')
a.text(72, -61.2, 'adelante →', ha='right', fontsize=8, color='#555')
leyenda = [Line2D([], [], marker='s', ls='', color=NEGRO, mec='k', ms=7, label='GND'),
           Line2D([], [], marker='s', ls='', color=ROJO, mec='k', ms=7, label='12 V (pin central)'),
           Line2D([], [], marker='s', ls='', color=DATO, mec='k', ms=7, label='DATA'),
           Line2D([], [], marker='o', ls='', mfc='none', mec='#888', mew=1.3, ms=8, label='agujero a 1,5 mm (18 AWG)')]
a.legend(handles=leyenda, loc='lower left', bbox_to_anchor=(0.0, 0.07), fontsize=7.4, frameon=False,
         title='pines; abajo, girados 180°, el orden se invierte', title_fontsize=7.4, alignment='left')
a.set_xlim(-52, 72)
a.set_ylim(-63.5, 21.5)
a.set_title('(a) Vista superior, lado de componentes · 15 × 17 agujeros = 38,1 × 43,2 mm', fontsize=10.5)

# ---- (b) vista inferior espejada
placa(b, espejo=True, filas_x=X(0, True) + 2.5, cols_y=Y(NR - 1) - 5.3)
for fila, lista, s in ((F_PI, ARRIBA, 1), (F_PD, ABAJO, -1)):
    for c, j, _, _ in lista:
        xc, yp = X(c + 1, True), Y(fila)
        y_fr = yp + s * CF_DELANTE
        b.add_patch(Rectangle((xc - CA / 2, min(yp - s * CF_ATRAS, y_fr)), CA, CF_ATRAS + CF_DELANTE, fill=False, ec='#cfc8b4',
                              ls='--', lw=0.8, zorder=2))
        b.text(xc, yp + s * 7.9, j, ha='center', va='center', fontsize=7.5, weight='bold', color='#555')
for col, r in ((C_DI, 7), (C_DD, 9)):
    b.add_patch(Circle((X(col, True), Y(r)), 5.0, fill=False, ec='#9fb3d9', ls=':', lw=1.2, zorder=3))
for pts in ([(0, F_GA), (NC - 1, F_GA)], [(0, F_GC), (NC - 1, F_GC)], [(0, F_GA), (0, F_GC)], [(NC - 1, F_GA), (NC - 1, F_GC)],
            [(0, F_GM), (NC - 1, F_GM)]):
    linea(b, pts, NEGRO, 5.5)
for r in (F_VI, F_VD):
    linea(b, [(1, r), (NC - 2, r)], ROJO, 5.5)
for c, _, _, _ in ARRIBA:                      # puentes de 20 AWG, más finos que los buses de 18 AWG
    linea(b, [(c, F_PI), (c, F_GA)], NEGRO, 3.4)
    linea(b, [(c + 1, F_PI), (c + 1, F_VI)], ROJO, 3.4)
for c, _, _, _ in ABAJO:
    linea(b, [(c + 2, F_PD), (c + 2, F_GC)], NEGRO, 3.4)
    linea(b, [(c + 1, F_PD), (c + 1, F_VD)], ROJO, 3.4)
for lista, fila in ((ARRIBA, F_PI), (ABAJO, F_PD)):
    for c, _, _, _ in lista:
        for cc in (c, c + 1, c + 2):
            soldadura(b, cc, fila)
for pt in [(C_DI, F_VI), (C_DI, F_GM), (C_DD, F_GM), (C_DD, F_VD), (1, 6), (1, 8), (2, 8), (1, 10), (4, 4), (0, 4)]:
    soldadura(b, *pt)
ruta_dato = [(4, 4), (3.3, 3.0), (3, 2), (3.2, 1.05), (7.8, 1.05), (8, 2), (8.2, 1.05), (12.8, 1.05), (13, 2), (13.35, 1.05),
             (14.3, 1.8), (14.3, 14.2), (13.35, 14.95), (11.2, 14.95), (11, 14), (10.8, 14.95), (6.2, 14.95), (6, 14),
             (5.8, 14.95), (1.2, 14.95), (1, 14)]
# kapton de ~2 mm (a escala) bajo el DATA, sobre el cobre de GND; deja libres los pines de DATA (filas 2 y 14) y (4,4)
linea(b, [(3.2, 1.05), (14.0, 1.05), (14.0, 14.95), (1.2, 14.95)], KAPTON, 7.1, z=8, alpha=0.8)
linea(b, ruta_dato, DATO, 2.3, z=9, path_effects=[pe.Stroke(linewidth=3.8, foreground='white'), pe.Normal()])
for c, r in MONTAJE:
    b.add_patch(Circle((X(c, True), Y(r)), 2.0, fc='#ececec', ec='#777', ls='--', lw=0.8, alpha=0.95, zorder=7))
    b.add_patch(Circle((X(c, True), Y(r)), 1.1, fc=AGUJERO, ec='none', zorder=7))
for r, txt, col in ((F_GA, 'GND · fila 0', NEGRO), (F_VI, '+12 V DI · fila 6', ROJO), (F_GM, 'GND · fila 8', NEGRO),
                    (F_VD, '+12 V DD · fila 10', ROJO), (F_GC, 'GND · fila 16', NEGRO)):
    b.text(-3.9, Y(r), txt, ha='right', va='center', fontsize=8, color=col, weight='bold')
b.text(-3.9, Y(3.0), 'anillo de GND: filas 0 y 16\n+ columnas 0 y 14. Encierra\nlas dos islas de 12 V', ha='right', va='center', fontsize=7.3, color='#333')
nota(b, 'DATA: wire-wrap de 30 AWG sobre\nkapton de ~2 mm. Solo pasa sobre\nGND (filas 1 y 15, columna 14)', (X(14.3, True) - 0.3, Y(12.4)), (-3.9, Y(13.0)), fs=7.3,
     color=OCRE, ha='right')
nota(b, 'puentes de GND, 20 AWG:\n2 filas hacia el borde', (X(1, True) + 0.2, Y(1)), (41.5, Y(-1.2)), fs=7.3)
nota(b, 'puentes de 12 V, 20 AWG:\n4 filas hacia el centro', (X(2, True), Y(4.6)), (41.5, Y(4.4)), fs=7.3)
nota(b, 'entradas: los hilos llegan\npor arriba y aquí se\nsueldan sobre su bus', (X(1, True) + 0.9, Y(8.3)), (41.5, Y(9.6)), fs=7.3)
nota(b, 'separador de nylon\n(⌀ 4 mm como máximo)', (X(4, True) + 2.0, Y(12) - 0.4), (41.5, Y(14.6)), fs=7.3)
b.text(X(7, True), -50.5, 'Cobre desnudo, alambre sólido, soldado en cada pad: 18 AWG en buses, 20 AWG en puentes.\n'
       'Primero el anillo, las islas y los puentes; después la kapton, y el DATA (wire-wrap) al final.', ha='center',
       va='top', fontsize=7.6)
b.set_xlim(-46, 78)
b.set_ylim(-63.5, 21.5)
b.set_title('(b) Vista inferior, lado de soldaduras · ESPEJADA: la columna 0 queda a la derecha', fontsize=10.5)

# ---- (c) corte transversal por J1 y J4 (columna 2), visto desde adelante: la izquierda del robot a la derecha
ax = corte
ax.set_aspect('equal')
ax.axis('off')
yb = lambda r: Y0_ROBOT + Y(r)
zp0, zp1 = 18.4, 20.0
zc = zp1 + CH / 2
ax.plot([0, 0], [-8, 53], color='#9aa3ad', lw=0.9, ls='-.', zorder=1)
ax.add_patch(Rectangle((-26, 12.4), 52, 3.0, fc=CUNA, alpha=0.9, zorder=2))
ax.text(0, 13.9, 'placa superior de la cuna', ha='center', va='center', fontsize=6.3, color='white', zorder=3)
for yy in (yb(4), yb(12)):
    ax.add_patch(Rectangle((yy - 2, 15.4), 4, 3.0, fc='#ececec', ec='#777', lw=0.7, ls='--', zorder=2))
ax.add_patch(Rectangle((-NR * P / 2, zp0), NR * P, zp1 - zp0, fc=PLACA, ec=BORDE, zorder=4))
for r in (F_GA, F_VI, F_GM, F_VD, F_GC):
    ax.add_patch(Circle((yb(r), zp0 - 0.55), 0.5, fc=ROJO if r in (F_VI, F_VD) else NEGRO, zorder=4))
for r in (7, 9):
    ax.add_patch(Rectangle((yb(r) - 5, zp1), 10, 20, fill=False, ec=AZUL, lw=0.9, ls='--', zorder=3))
for s, pata in ((1, 'DI'), (-1, 'DD')):
    ax.add_patch(Rectangle((9.9 if s > 0 else -55.1, -8), 45.2, 20.36, fc=SERVO, ec='k', lw=0.6, zorder=2))
    ax.add_patch(Rectangle((s * 9.9 - (0 if s > 0 else 1.7), 1.9), 1.7, 4.2, fc=ENCHUFE, ec='#666', lw=0.6, zorder=3))
    ax.text(s * 33, 2.5, f'servo de abducción {pata}\n(su conector mira al centro)', ha='center', va='center', fontsize=6.8, color='white')
    curva(ax, [(s * 1.2, -1.5), (s * 5.2, 4.0), (s * 9.6, 4.0)], GRIS, 2.2, z=3, ls=(0, (3, 1.5)))
    ypin = s * yb(F_PI)
    y_fr = ypin + s * CF_DELANTE
    ax.add_patch(Rectangle((min(ypin - s * CF_ATRAS, y_fr), zp1), CF_ATRAS + CF_DELANTE, CH, fc=CUERPO, ec='#8a8a8a', lw=1, zorder=5))
    ax.add_patch(Rectangle((min(ypin + s * 2.6, y_fr), zp1 + 0.9), CF_DELANTE - 2.6, CH - 1.8, fc='#d8d2c2', ec='#8a8a8a', lw=0.6, zorder=5))
    ax.plot([ypin, ypin, ypin + s * 6.4], [zp0 - 1.2, zc, zc], color='#b8860b', lw=1.8, zorder=6)
    ax.add_patch(Polygon([(ypin - 1.0, zp0), (ypin + 1.0, zp0), (ypin, zp0 - 1.2)], fc=SOLD, ec='#8d9096', lw=0.5, zorder=6))
    e0, e1 = ypin + s * 3.1, y_fr + s * 7.8
    ax.add_patch(Rectangle((min(e0, e1), zp1 + 1.15), abs(e1 - e0), CH - 2.3, fc=ENCHUFE, ec='#6f6a60', lw=0.8, zorder=7))
    ax.add_patch(Polygon([(y_fr + s * 1.2, zp1 + CH - 1.15), (y_fr + s * 3.4, zp1 + CH - 1.15), (y_fr + s * 3.4, zp1 + CH - 0.55)],
                         fc=ENCHUFE, ec='#6f6a60', lw=0.6, zorder=7))
    ax.add_patch(Rectangle((min(ypin + s * 3.6, ypin + s * 7.8), zc - 0.4), 4.2, 0.8, fc=SOLD, ec='#8d9096', lw=0.4, zorder=8))
    cable = [(e1, zc), (e1 + s * 6, zc + 0.2), (e1 + s * 11, zc - 0.9), (e1 + s * 15, zc - 3.3), (e1 + s * 18.5, zc - 5.8)]
    curva(ax, cable[:-1], GRIS, 3.2, z=6)
    flecha(ax, cable[-2:], GRIS)
    ax.text(e1 + s * 20, zc - 7.6, f'hacia la pata {pata}', ha='center', va='top', fontsize=7.4, color='#555')
ax.text(0, -3.4, 'J1 y J4 llegan\npor el hueco central', ha='center', va='center', fontsize=6.2, color='#333')
cota(ax, (yb(F_PI) - CF_ATRAS - 1.6, zp1), (yb(F_PI) - CF_ATRAS - 1.6, zp1 + CH), '≈ 6,5', dxy=(-2.3, 0))
cota(ax, (NR * P / 2, zp1 + CH + 2.2), (yb(F_PI) + CF_DELANTE, zp1 + CH + 2.2))
ax.text(22.9, zp1 + CH + 2.9, 'vuelo ≈ 2,7', ha='center', va='bottom', fontsize=6.8, color='#333')
cota(ax, (yb(F_PI) + CF_DELANTE, zp1 + CH + 2.2), (yb(F_PI) + CF_DELANTE + 7.8, zp1 + CH + 2.2), 'enchufe ≈ 8', dxy=(0.6, -1.25), fs=6.8)
cota(ax, (-32.04, 33.0), (32.04, 33.0))
ax.text(0, 33.0, '≈ 64 de enchufe a enchufe', ha='center', va='center', fontsize=7.2, color='#333',
        bbox=dict(fc='white', ec='none', pad=1.0), zorder=6)
cota(ax, (-9.8, zp1 + 20), (-9.8, 50), '≈ 10', dxy=(-2.4, 0))
ax.plot([-60, 60], [50, 50], color='#a3adb9', lw=1.2, ls='--')
ax.text(60.5, 50, 'tapa (z = 50)', fontsize=7, color='#555', va='center')
ax.text(0.7, 52.6, 'eje del robot', fontsize=6.8, color='#777', va='top')
nota(ax, 'C DI y C DD, ⌀10 × ~20\n(columnas 6 y 11, fuera del corte)', (-5.2, 39.0), (-64, 45.5), fs=7)
nota(ax, 'pin doblado a 90°:\nse suelda por debajo', (yb(F_PI) + 0.3, zp0 + 0.8), (38, 44), fs=7)
nota(ax, 'enchufe del cable\ndel servo (5264)', (29.5, zp1 + CH - 1.2), (45, 31), fs=7)
nota(ax, 'perfboard de 1,6 mm sobre separadores\nde 3 mm (en las columnas 4 y 10)', (-18.5, zp0 + 0.8), (-64, 38.8), fs=7)
ax.text(24, zc - 2.6, 'z ≈ 23', fontsize=6.8, color='#555', ha='left', va='top')
ax.set_xlim(-66, 68)
ax.set_ylim(-9.5, 55)
ax.set_title('(c) Corte transversal por J1 y J4, visto desde adelante · mm · medidas del conector aproximadas', fontsize=10.5)

# ---- (d) esquema eléctrico
esq.axis('off')
yD1, yVI, yG, yVD, yD2 = 7.2, 6.0, 4.3, 2.6, 1.4
x0s, x1s = 1.4, 12.2
for yy, col in ((yVI, ROJO), (yG, NEGRO), (yVD, ROJO)):
    esq.plot([x0s, x1s], [yy, yy], color=col, lw=2.5)
esq.plot([x0s, x1s + 0.5, x1s + 0.5, 3.9], [yD1, yD1, yD2, yD2], color=OCRE, lw=1.6)
for yy, pata in ((yVI, 'DI'), (yVD, 'DD')):
    esq.add_patch(Rectangle((0.2, yy - 0.26), 1.2, 0.52, fc='white', ec=ROJO, lw=1.4))
    esq.text(0.8, yy, '10 A', ha='center', va='center', fontsize=7.5, color=ROJO)
    esq.text(0.0, yy, f'nodo P+ (pata {pata})', ha='right', va='center', fontsize=8)
esq.text(x0s - 0.15, yG, 'nodo P−\n(2 hilos)', ha='right', va='center', fontsize=8)
esq.text(x0s - 0.15, yD1 + 0.05, 'adaptador DEL', ha='right', va='center', fontsize=8)
esq.plot([x0s - 0.05, x0s - 0.05], [yD1 - 0.25, yG], color=NEGRO, lw=1, ls=':')
esq.text(x0s + 0.12, (yD1 + yVI) / 2 - 0.1, 'GND del par de datos', fontsize=6.6, va='center', color='#444')


def cond(ax, x, y_mas, y_menos, etiqueta):
    s = 1 if y_mas > y_menos else -1
    ym = (y_mas + y_menos) / 2
    ax.plot([x, x], [y_mas, ym + s * 0.18], color=ROJO, lw=1.6)
    ax.plot([x, x], [ym - s * 0.22, y_menos], color=NEGRO, lw=1.6)
    ax.plot([x - 0.4, x + 0.4], [ym + s * 0.18] * 2, color='k', lw=2.2)
    ax.add_patch(Wedge((x, ym - s * 0.72), 0.5, 55 if s > 0 else 235, 125 if s > 0 else 305, width=0.08, fc='k'))
    ax.text(x + 0.45, ym + s * 0.45, '+', fontsize=9, va='center')
    ax.text(x + 0.6, ym - s * 0.15, etiqueta, fontsize=7.2, va='center')
    for yy in (y_mas, y_menos):
        ax.plot(x, yy, 'o', color=ROJO if yy == y_mas else NEGRO, ms=4)


cond(esq, 2.5, yVI, yG, 'C DI\n1000 µF')
cond(esq, 2.5, yVD, yG, 'C DD\n1000 µF')
for cx, (_, j_ar, _, id_ar), (_, j_ab, _, id_ab) in zip((5.2, 7.7, 10.2), ARRIBA, ABAJO):
    esq.add_patch(Rectangle((cx - 0.6, 8.0), 1.2, 0.75, fc=CUERPO, ec='#666', lw=1))
    for dx, yy, col in ((-0.35, yG, NEGRO), (0.0, yVI, ROJO), (0.35, yD1, OCRE)):
        esq.plot([cx + dx] * 2, [8.0, yy], color=col, lw=1.3)
        esq.plot(cx + dx, yy, 'o', color=col, ms=3.8)
    esq.text(cx, 8.375, f'ID {id_ar}', ha='center', va='center', fontsize=7, color='#444')
    esq.text(cx, 8.95, j_ar, ha='center', fontsize=8, weight='bold')
    esq.add_patch(Rectangle((cx - 0.6, -0.15), 1.2, 0.75, fc=CUERPO, ec='#666', lw=1))
    for dx, yy, col in ((-0.35, yD2, OCRE), (0.0, yVD, ROJO), (0.35, yG, NEGRO)):
        esq.plot([cx + dx] * 2, [0.6, yy], color=col, lw=1.3)
        esq.plot(cx + dx, yy, 'o', color=col, ms=3.8)
    esq.text(cx, 0.225, f'ID {id_ab}', ha='center', va='center', fontsize=7, color='#444')
    esq.text(cx, -0.4, j_ab, ha='center', va='top', fontsize=8, weight='bold')
esq.text(x1s + 0.7, (yD1 + yD2) / 2, 'un solo\nbus DATA', fontsize=7.2, va='center', color=OCRE)
esq.text(-3.5, -1.25, 'Dos islas de 12 V, cada una detrás de su fusible de 10 A: un corto en una pata no apaga la otra.\n'
         'GND común. Los seis servos comparten el bus de datos, y el cable del adaptador lleva solo DATA y GND.',
         fontsize=7.8, va='top')
esq.set_xlim(-3.6, 14.2)
esq.set_ylim(-2.6, 9.7)
esq.set_title('(d) Esquema del hub doble (bus DEL)', fontsize=10.5)

# ---- (e) ubicación en la cuna delantera, vista desde arriba (x hacia adelante, y hacia la izquierda)
ax = ubic
ax.set_aspect('equal')
ax.axis('off')
XH0 = 82.65                                    # borde trasero del hub: centrado entre los brazos de la horquilla
xr = lambda c: XH0 + P / 2 + c * P
yr = lambda r: Y0_ROBOT + Y(r)
for x0, x1 in ((79.05, 83.05), (120.3, 124.3)):
    for s in (1, -1):
        ax.add_patch(Rectangle((x0, 27 if s > 0 else -63), x1 - x0, 36, fc='#e05050', alpha=0.18, ec='none', zorder=1))
        ax.add_patch(Rectangle((x0, 33 if s > 0 else -68), x1 - x0, 35, fill=False, ec='#8a929c', lw=0.7, ls='--', zorder=2))
ax.add_patch(Rectangle((73.5, -60), 5.5, 120, fc='#6f8fb5', alpha=0.5, ec='none', zorder=2))
ax.add_patch(Rectangle((73.5, -16), 5.5, 32, fc='white', ec='#3b5a80', lw=0.8, ls='--', zorder=3))
for s in (1, -1):
    ax.add_patch(Rectangle((82.5, 9.9 if s > 0 else -55.1), 35, 45.2, fc=SERVO, alpha=0.25, ec='#333', lw=0.6, ls='--', zorder=2))
    ax.add_patch(Rectangle((117.5, s * 45 - 9.6), 2.8, 19.2, fc='#c8cdd3', ec='#777', lw=0.5, zorder=2))
    ax.add_patch(Rectangle((96, 9.9 if s > 0 else -11.5), 8, 1.6, fc=ENCHUFE, ec='#555', lw=0.6, zorder=3))
ax.add_patch(Rectangle((79, -18), 5, 36, fc=CUNA, alpha=0.85, ec='none', zorder=3))
ax.add_patch(Rectangle((84, -26), 33.5, 52, fc=CUNA, alpha=0.45, ec='none', zorder=3))
ax.add_patch(Rectangle((117.5, -20), 3.5, 40, fc=CUNA, alpha=0.25, ec=CUNA, lw=0.6, hatch='////', zorder=3))
ax.add_patch(Rectangle((79, -8), XH0 + 5 - 79, 16, fc='white', ec='none', zorder=4))
ax.add_patch(Rectangle((XH0, -NR * P / 2), NC * P, NR * P, fc=PLACA, ec=BORDE, lw=1.2, alpha=0.92, zorder=5))
ax.add_patch(Rectangle((79, -8), XH0 + 5 - 79, 16, fill=False, ec='#5a3f86', lw=0.9, ls='--', zorder=9))
for fila, lista, s in ((F_PI, ARRIBA, 1), (F_PD, ABAJO, -1)):
    for c, j, _, _ in lista:
        xc, yp = xr(c + 1), yr(fila)
        y_fr = yp + s * CF_DELANTE
        ax.add_patch(Rectangle((xc - CA / 2, min(yp - s * CF_ATRAS, y_fr)), CA, CF_ATRAS + CF_DELANTE, fc=CUERPO, ec='#8a8a8a', lw=0.7, zorder=6))
        ax.add_patch(Rectangle((xc - 4.2, min(y_fr, y_fr + s * 7.8)), 8.4, 7.8, fc=ENCHUFE, ec='#6f6a60', lw=0.6, zorder=6))
        ax.text(xc, yp + s * 4.4, j, ha='center', va='center', fontsize=6.2, zorder=7)
for col, r in ((C_DI, 7), (C_DD, 9)):
    ax.add_patch(Circle((xr(col), yr(r)), 5, fc=AZUL, ec='k', lw=0.6, zorder=6))
for s in (1, -1):
    ax.add_patch(Rectangle((96, 9.9 if s > 0 else -11.5), 8, 1.6, fill=False, ec='#f4f1e8', lw=0.9, ls='--', zorder=9))
for k, ((c, r), col) in enumerate((((0, 4), NEGRO), ((4, 4), OCRE), ((1, 6), ROJO), ((1, 8), NEGRO), ((2, 8), NEGRO), ((1, 10), ROJO))):
    y_in = 3.2 - k * 1.1
    curva(ax, [(64, y_in), (80.0, y_in), (xr(c) - 1.2, (y_in + yr(r)) / 2), (xr(c), yr(r))], col, 1.2 if col == OCRE else 1.6, z=8)
    ax.plot(xr(c), yr(r), 'o', color=col, ms=2.6, zorder=9)
for s in (1, -1):
    ye = s * (yr(F_PI) + CF_DELANTE + 7.8)
    for pts in ([(xr(7), ye), (xr(7) + 2.5, s * 37.5), (113.5, s * 42), (121.8, s * 46)],
                [(xr(12), ye), (xr(12) + 1.5, s * 37), (119.2, s * 41.5), (122.6, s * 45)]):
        curva(ax, pts[:-1], GRIS, 2.2, z=8)
        flecha(ax, pts[-2:], GRIS, 1.8)
    curva(ax, [(xr(2), ye), (xr(2) + 0.4, s * 35.6), (xr(2) - 1.8, s * 37.2), (84.5, s * 34.5), (83.5, s * 28.5), (81.8, s * 20.5),
               (81.0, s * 12), (80.9, s * 5.5)], GRIS, 2.2, z=10)
    curva(ax, [(80.9, s * 5.5), (86, s * 4.6), (94, s * 5.2), (99.2, s * 8.2), (100, s * 9.9)], GRIS, 2.0, z=10, ls=(0, (3, 1.5)))
nota(ax, 'J1 y J4 vuelven por detrás\ndel hub y bajan por el paso\ncentral al conector del servo\nde abducción, que mira al\ncentro (hueco de 19,8 mm)',
     (84.0, 33.0), (41, 45), fs=7)
nota(ax, 'paso central: muesca en la\nviga superior que sigue bajo\nel borde trasero del hub. Por\naquí suben las entradas y\nbajan J1 y J4', (80.2, -6.5), (41, -20), fs=7)
nota(ax, 'ventana de bus', (75.5, -14.5), (41, -44), fs=7)
nota(ax, 'mazo de entrada: 2 pares\nde 18 AWG + DATA y GND\n(par de 22 AWG trenzado)', (68, -2.3), (41, 12), fs=7)
nota(ax, 'J2 y J3 → salida junto al eje de\nabducción (brida en la horquilla\na 16–20 mm del eje)', (121.5, 45.3), (130, 54), fs=7)
nota(ax, 'hub doble 38,1 × 43,2 mm\nsobre separadores de 3 mm', (118.5, 17.5), (130, 29), fs=7)
nota(ax, 'placa superior: alárgala a ~40 mm\nen X en la franja central (|y| < 20)', (119.5, -12), (130, 4), fs=7)
nota(ax, 'zona que barren los brazos de la\nhorquilla a la altura del hub: los\nenchufes quedan a ~1 mm en X.\nVerifica con tu horquilla real.',
     (122.3, -38), (130, -28), fs=7)
nota(ax, 'servo de abducción DD\n(debajo de la placa)', (110, -47), (130, -52), fs=7)
ax.text(41, 63.5, 'x: adelante →', ha='left', va='top', fontsize=8, color='#555')
ax.text(41, 59.3, 'y: ↑ izquierda (pata DI)', ha='left', va='top', fontsize=8, color='#555')
ax.set_xlim(40, 182)
ax.set_ylim(-66, 64)
ax.set_title('(e) Ubicación en la cuna delantera, vista desde arriba · mm · el hub trasero es igual, girado 180°', fontsize=10.5)

# ---- (f) medidas, armado, pruebas y buses
notas.axis('off')
txt = [
    ('Medidas para el diseño 3D', True),
    ('· Placa: 15 × 17 agujeros = 38,1 × 43,2 × 1,6 mm. Sale una por placa de 5 × 7 cm (18 × 24 agujeros).', False),
    ('· Conectores a 90° (medidas aproximadas: mide el tuyo): ~10 mm de ancho y ~6,5 de alto; sobresalen', False),
    ('   ~2,7 mm del borde. El enchufe suma ~8 mm y el cable sale horizontal, a ~3 mm sobre la placa.', False),
    ('· Lo más alto son los condensadores de pie, ⌀10 × ~20 mm: quedan ~10 mm hasta la tapa.', False),
    ('· Debajo: ~2 mm de soldaduras y buses. Separadores de 3 mm y 2 tornillos M2 de nylon en (10,4) y (4,12).', False),
    ('· Cuna: placa superior de ~40 mm en X en la franja central y paso central detrás del hub (panel e).', False),
    ('', False),
    ('Orden de armado', True),
    ('1. Corta la placa. Agranda a 1,5 mm (1,6), (1,8), (2,8) y (1,10), y a 2,2 mm los dos de fijación.', False),
    ('2. Antes de soldar los conectores: enchufa un cable de servo al adaptador y a un conector suelto, y mide', False),
    ('    qué pin es GND. La figura supone GND a la izquierda en los de arriba (a la derecha en los de abajo).', False),
    ('    Si sale al revés, en cada conector se intercambian el puente de GND y el hilo de DATA.', False),
    ('3. Conectores con la abertura hacia fuera y una gota de epoxi bajo el cuerpo: al enchufar, el empuje', False),
    ('    carga las soldaduras.', False),
    ('4. Abajo, alambre sólido de cobre desnudo. En 18 AWG: anillo de GND (filas 0 y 16, columnas 0 y 14),', False),
    ('    GND central (fila 8) e islas de 12 V (filas 6 y 10). En 20 AWG, los puentes: los de GND, 2 filas hacia', False),
    ('    el borde; los de 12 V, 4 hacia el centro.', False),
    ('5. Condensadores: los dos con la franja (−) hacia la fila 8.', False),
    ('6. Entradas de 18 AWG desde arriba, dobladas abajo sobre su bus. Luego, kapton de ~2 mm sobre el GND por', False),
    ('    las filas 1 y 15 y la columna 14, sin tapar los pines de DATA ni la entrada (4,4). Al final, el DATA en', False),
    ('    wire-wrap de 30 AWG encima de la kapton: solo cruza cobre de GND y lleva doble aislante.', False),
    ('7. Par DATA + GND del adaptador, 22 AWG trenzado: DATA en (4,4) y GND en (0,4); brida cerca de la placa.', False),
    ('', False),
    ('Pruebas antes de enchufar servos', True),
    ('· Sin energía, sin continuidad entre +DI y GND, +DD y GND, +DI y +DD (las islas van separadas), ni', False),
    ('   entre DATA y el resto.', False),
    ('· Fuente a 12 V y 2 A solo en +DI: 12 V en el pin central de J1–J3 y 0 V en J4–J6. Luego lo mismo con +DD.', False),
    ('· Recién entonces un servo (feetech.ps1 -Accion escanear), y después los demás.', False),
    ('', False),
    ('Buses', True),
    ('· Los buses son DEL (DI + DD, IDs 1–6, UART1) y TRAS (TI + TD, IDs 7–12, UART2): un solo DATA por hub', False),
    ('   y ningún cable de datos entre las cunas (decidido el 2026-10-19).', False),
    ('· El hub trasero es la misma placa girada 180°: su borde de arriba da a TD (IDs 10–12) y el de abajo', False),
    ('   a TI (7–9).', False),
    ('· El ID vive en el servo: cualquier servo de la pata funciona en cualquier conector de su borde. El orden', False),
    ('   J1–J3 solo ordena los cables.', False),
]
yy = 0.99
for linea_txt, titulo in txt:
    notas.text(0.0, yy, linea_txt, transform=notas.transAxes, fontsize=9.6 if titulo else 8.3, weight='bold' if titulo else 'normal', va='top')
    yy -= 0.033 if titulo else (0.0270 if linea_txt else 0.015)
notas.set_title('(f) Medidas, armado, pruebas y buses', fontsize=10.5)

# ---- (g) cables del hub, decididos el 2026-11-05
ax = cables
ax.axis('off')
ax.set_xlim(0, 1)
ax.set_ylim(0, 1)
LINEA = 0.150 / ALTO_G                         # una línea de 8,3 pt con interlineado 1,3, en fracción del alto de (g)
X_TRAMO, X_CABLE, X_POR_QUE = 0.055, 0.30, 0.625
FILAS_G = [
    ('entrada', 'Entradas de potencia\n(un par por pata)',
     '18 AWG aislado, +12 V y GND, desde su fusible\nde 10 A; entran por agujeros de 1,5 mm',
     'Llevan toda la corriente de su pata.'),
    ('bus', 'Buses de abajo: anillo de GND,\nGND central e islas de 12 V',
     'Cobre desnudo de 18 AWG, alambre sólido,\nsoldado en cada pad',
     'Cada isla lleva toda su pata, y el GND las dos.'),
    ('puente', 'Puentes a cada conector\n(12 V y GND)',
     'Cobre desnudo de 20 AWG, alambre sólido,\nsoldado en cada pad',
     'Un solo servo (2,7 A si se traba) en 5–10 mm; el límite es el contacto\n'
     'del 5264 (~3 A). El empuje al enchufar lo aguanta la gota de epoxi.'),
    ('dato', 'DATA debajo de la placa\n(une J1–J6 con la entrada)',
     'Wire-wrap de 30 AWG (núcleo sólido, aislado) sobre una tira\nde kapton de ~2 mm, por las filas 1 y 15 y la columna 14;\n'
     'se suelda al final',
     'Solo lleva mA. Fino porque pasa sobre el bus de 1 mm con 3 mm de separador.\n'
     'Solo sobre GND y con kapton: un corto con 12 V metería 12 V en la lógica\n'
     'del adaptador y de los servos. Al final, para no derretir el aislante.'),
    ('par', 'Par al adaptador DEL\n(DATA + GND)',
     '22 AWG multifilar, trenzado (24 AWG si el terminal del\nconector no acepta 22); brida cerca de la placa',
     'Solo lleva mA: a 1 Mbps y con este largo, el calibre no cambia la señal.\n'
     'Multifilar porque se dobla al montar y vibra al caminar.'),
    (None, 'Bus de datos',
     'Los DATA de J1–J6 puenteados y un solo par\npor hub hasta su adaptador',
     'Es un solo bus: cada servo responde a su ID. Dos pares al mismo adaptador\n'
     'no suman nada y meten más retorno de los servos por los GND finos.'),
]


def muestra(tipo, yc):
    x0, x1 = 0.008, 0.042
    if tipo in ('entrada', 'bus', 'puente'):
        lw = {'entrada': 4.6, 'bus': 5.5, 'puente': 3.4}[tipo]
        borde = [pe.Stroke(linewidth=lw + 1.4, foreground='#555'), pe.Normal()] if tipo == 'entrada' else []
        for dy, col in ((0.42 * LINEA, ROJO), (-0.42 * LINEA, NEGRO)):
            ax.plot([x0, x1], [yc + dy] * 2, color=col, lw=lw, solid_capstyle='round', path_effects=borde)
    elif tipo == 'dato':
        ax.plot([x0, x1], [yc] * 2, color=KAPTON, lw=7.1, alpha=0.8, solid_capstyle='round')
        ax.plot([x0, x1], [yc] * 2, color=DATO, lw=2.3, solid_capstyle='round',
                path_effects=[pe.Stroke(linewidth=3.8, foreground=OCRE), pe.Normal()])
    elif tipo == 'par':
        xs = [x0 + (x1 - x0) * k / 80 for k in range(81)]
        for fase, col in ((0.0, OCRE), (math.pi, NEGRO)):
            ax.plot(xs, [yc + 0.45 * LINEA * math.sin(2 * math.pi * (x - x0) / 0.0115 + fase) for x in xs], color=col, lw=1.6)


def fila_g(y, celdas, tipo=None, cabecera=False):
    n = max(c.count('\n') + 1 for c in celdas)
    alto = (n + 0.7) * LINEA
    if cabecera:
        ax.add_patch(Rectangle((0, y - alto), 1, alto, fc='#eef0f3', ec='none', zorder=0))
    for k, (x, c) in enumerate(zip((X_TRAMO, X_CABLE, X_POR_QUE), celdas)):
        ax.text(x, y - 0.35 * LINEA, c, ha='left', va='top', fontsize=8.3, linespacing=1.3,
                weight='bold' if cabecera or k == 0 else 'normal')
    if tipo:
        muestra(tipo, y - alto / 2)
    ax.plot([0, 1], [y - alto] * 2, color='#c9ccd1', lw=0.8)
    return y - alto


yg = fila_g(1.0, ('Tramo', 'Cable', 'Por qué'), cabecera=True)
for tipo, *celdas in FILAS_G:
    yg = fila_g(yg, celdas, tipo)
ax.text(0.0, yg - 0.35 * LINEA, 'Regla: no quites el GND de 18 AWG con el cable de datos puesto. Al armar, primero la potencia y al final '
        'los datos; al desarmar, al revés.', ha='left', va='top', fontsize=8.3, weight='bold', color='#b03030')
ax.set_title('(g) Cables del hub · decidido el 2026-11-05', fontsize=10.5)

fig.suptitle('Hub doble en perfboard (patas DI + DD) con conectores a 90°', fontsize=15, weight='bold', y=1 - 0.068 * 18.6 / H_FIG)
fig.text(0.5, 1 - 0.086 * 18.6 / H_FIG, 'Una placa por cuna. Cada pata conserva su 12 V detrás de su fusible de 10 A; el GND es común y los seis servos '
         'comparten un bus de datos.', ha='center', va='top', fontsize=10)
ruta1 = os.path.join(FIG, 'hub_perfboard.png')
fig.savefig(ruta1, dpi=160, bbox_inches='tight')
plt.close(fig)


# ============================================================ figura 2: la pata DI (v1)
# Hub simple de la v1, con conectores rectos. Muestra el esquema viejo: buses IZQ/DER con un hub simple por pata
# (el hub DI enlazado por DATA al TI). Desde el 2026-10-19 los buses son DEL/TRAS con un hub doble por cuna.
CONECTORES = [(1, 'J1 · ABD', 'servo ID 1'), (4, 'J2 · CAD', 'servo ID 2'), (7, 'J3 · ROD', 'servo ID 3')]
C_COND = 11


def caja(ax, x0, x1, y0, y1, texto, fc, ec, fs=8):
    ax.add_patch(FancyBboxPatch((x0, y0), x1 - x0, y1 - y0, boxstyle='round,pad=0.05,rounding_size=0.15', fc=fc, ec=ec, lw=1.3, zorder=3))
    ax.text((x0 + x1) / 2, (y0 + y1) / 2, texto, ha='center', va='center', fontsize=fs, zorder=4)


def tramo(ax, pts, color, lw=2, texto=None, pos=0.5, fs=7.3, dxy=(0, 0), ls='-'):
    xs, ys = [p[0] for p in pts], [p[1] for p in pts]
    ax.plot(xs[:-1] + [xs[-1]], ys[:-1] + [ys[-1]], color=color, lw=lw, zorder=2, ls=ls, solid_capstyle='round')
    ax.annotate('', xy=pts[-1], xytext=pts[-2], arrowprops=dict(arrowstyle='-|>', color=color, lw=lw, mutation_scale=13), zorder=2)
    if texto:
        k = min(int(pos * (len(pts) - 1)), len(pts) - 2)
        mx, my = (pts[k][0] + pts[k + 1][0]) / 2 + dxy[0], (pts[k][1] + pts[k + 1][1]) / 2 + dxy[1]
        ax.text(mx, my, texto, ha='center', va='center', fontsize=fs, color=color, bbox=dict(fc='white', ec='none', pad=0.8), zorder=5)


def barra(ax, A, B, ancho, fc, ec='#5a6776', alpha=1, z=3):
    dx, dz = B[0] - A[0], B[1] - A[1]
    L = math.hypot(dx, dz)
    nx, nz = -dz / L * ancho / 2, dx / L * ancho / 2
    ax.add_patch(Polygon([(A[0] + nx, A[1] + nz), (B[0] + nx, B[1] + nz), (B[0] - nx, B[1] - nz), (A[0] - nx, A[1] - nz)],
                         closed=True, fc=fc, ec=ec, alpha=alpha, lw=0.8, zorder=z))


fig = plt.figure(figsize=(15, 8.4))
gs = fig.add_gridspec(1, 2, width_ratios=(1, 1.08), wspace=0.04)
e, f = fig.add_subplot(gs[0, 0]), fig.add_subplot(gs[0, 1])

# ---- (a) bloques
e.axis('off')
caja(e, 0.0, 2.3, 8.7, 9.6, 'Batería 3S\n+ XT60', '#e7f1e5', '#3f8f4f')
caja(e, 3.1, 5.3, 8.7, 9.6, 'Fusible\nprincipal 30 A', '#fbe9e7', ROJO)
caja(e, 6.1, 8.5, 8.7, 9.6, 'Nodo P+ / P−', '#fbe9e7', ROJO)
caja(e, 9.5, 11.8, 8.7, 9.6, 'F2 5 A → VLOG\n(12 V de lógica)', '#fff4e0', NARANJA)
caja(e, 6.1, 8.5, 6.7, 7.5, 'Fusible 10 A\n(solo pata DI)', '#fbe9e7', ROJO)
caja(e, 0.0, 2.3, 6.7, 7.5, 'ESP32-S3\nUART1 (15/21)', '#eef0f7', UART)   # 17-11: así quedó soldado
caja(e, 0.0, 2.3, 4.6, 5.4, 'Adaptador IZQ\n(Waveshare)', '#eef0f7', UART)
caja(e, 3.9, 8.5, 3.9, 5.4, 'HUB DI  ·  C 1000 µF\nJ1   J2   J3\nsobre la cuna delantera', '#e4efe7', PLACA, fs=8.6)
caja(e, 9.5, 11.8, 3.9, 5.4, 'HUB TI\n(cuna trasera)', '#e4efe7', PLACA)
caja(e, 2.4, 4.6, 0.3, 1.3, 'ID 1 · abducción\n(en la cuna)', '#e6e8eb', SERVO, 7.8)
caja(e, 5.0, 7.2, 0.3, 1.3, 'ID 2 · cadera\n(en la horquilla)', '#e6e8eb', SERVO, 7.8)
caja(e, 7.6, 9.8, 0.3, 1.3, 'ID 3 · rodilla\n(en el muslo)', '#e6e8eb', SERVO, 7.8)
tramo(e, [(2.3, 9.15), (3.1, 9.15)], ROJO, 2.6)
tramo(e, [(5.3, 9.15), (6.1, 9.15)], ROJO, 2.6, '14 AWG', dxy=(0, 0.3))
tramo(e, [(7.3, 8.7), (7.3, 7.5)], ROJO, 2.4)
tramo(e, [(7.3, 6.7), (7.3, 5.4)], ROJO, 2.4, 'par 18 AWG\n+12 V y GND', dxy=(0.95, 0))
tramo(e, [(8.5, 9.15), (9.5, 9.15)], ROJO, 2.0)
tramo(e, [(10.65, 8.7), (10.65, 6.1), (1.9, 6.1), (1.9, 5.4)], NARANJA, 1.6, 'VLOG: alimenta la lógica del adaptador', pos=0.45, dxy=(0, 0.28))
tramo(e, [(0.9, 6.7), (0.9, 5.4)], UART, 1.6, 'UART\nTX-TX, RX-RX', dxy=(-0.02, 0))
tramo(e, [(2.3, 4.9), (3.9, 4.9)], OCRE, 2.0, 'DATA + GND\nsin 12 V', dxy=(0, -0.55))
tramo(e, [(8.5, 4.65), (9.5, 4.65)], OCRE, 2.0, 'DATA\n+ GND', dxy=(0, -0.55))
for xh, xs in ((4.8, 3.5), (6.2, 6.1), (7.6, 8.7)):
    tramo(e, [(xh, 3.9), (xs, 1.3)], GRIS, 2.0)
e.text(6.1, 2.55, 'el cable de 3 hilos de cada servo,\nuno por conector', ha='center', fontsize=7.6, color='#555',
       bbox=dict(fc='white', ec='none', pad=0.6), zorder=6)
e.legend(handles=[Line2D([], [], color=ROJO, lw=2.5, label='potencia de servos (12 V)'),
                  Line2D([], [], color=NARANJA, lw=2, label='12 V de lógica (VLOG)'),
                  Line2D([], [], color=OCRE, lw=2, label='bus de datos (DATA + GND)'),
                  Line2D([], [], color=UART, lw=2, label='UART ESP32 ↔ adaptador'),
                  Line2D([], [], color=GRIS, lw=2, label='cable de servo')],
         loc='lower left', bbox_to_anchor=(0.755, 0.0), fontsize=7.6, frameon=False)
e.set_xlim(-0.2, 13.6)
e.set_ylim(-0.2, 10.0)
e.set_title('(a) El circuito de una pata', fontsize=11)

# ---- (b) vista lateral de la pata DI montada (desde la izquierda del robot; X adelante), recortada
ax = f
ax.set_aspect('equal')
ax.axis('off')
# bandeja, cubierta y cuna (corte)
ax.add_patch(Rectangle((20, -17.5), 56, 2.5, fc='#6f8fb5', alpha=0.85, zorder=2))
ax.add_patch(Rectangle((20, 13), 53.5, 2.5, fc='#4e9e8a', alpha=0.85, zorder=2))
for x0, w, col in ((73.5, 2.5, '#6f8fb5'), (76, 3, '#8f73b3')):
    ax.add_patch(Rectangle((x0, -15), w, 9, fc=col, alpha=0.95, zorder=2))
    ax.add_patch(Rectangle((x0, 10), w, 3, fc=col, alpha=0.95, zorder=2))
for z0, z1 in ((12.4, 15.4), (-16, -12.4)):
    ax.add_patch(Rectangle((84, z0), 33.5, z1 - z0, fc='#8f73b3', alpha=0.95, zorder=2))
ax.add_patch(Rectangle((79, 9.4), 5, 6, fc='#8f73b3', alpha=0.95, zorder=2))
ax.add_patch(Rectangle((79, -16), 5, 6, fc='#8f73b3', alpha=0.95, zorder=2))
ax.text(46, 18.4, 'cubierta lógica', fontsize=7.5, color='#2e6d5e', ha='center')
ax.text(46, -21.5, 'bandeja · nivel de potencia', fontsize=7.5, color='#3b5a80', ha='center', va='top')
ax.text(46, -28, '(nodo, fusibles y adaptador, más atrás)', fontsize=7, color='#3b5a80', ha='center', va='top')
# servo de abduccion (detras del de cadera en esta vista) y disco
ax.add_patch(Rectangle((82.5, -12.36), 35, 24.72, fc='#59616d', ec='k', lw=0.6, zorder=3))
ax.add_patch(Rectangle((117.5, -9.6), 2.8, 19.2, fc='#c8cdd3', zorder=3))
# horquilla en contorno
for x0 in (79.05, 120.3):
    ax.add_patch(Rectangle((x0, -44), 4, 56, fill=False, ec='#8a929c', lw=0.9, ls='--', zorder=3))
ax.add_patch(Rectangle((79.05, -44), 45.25, 3.9, fill=False, ec='#8a929c', lw=0.9, ls='--', zorder=3))
# servo de cadera (delante), muslo y servo de rodilla
ax.add_patch(Rectangle((87.64, -40.11), 24.72, 45.22, fc=SERVO, ec='k', lw=0.6, alpha=0.92, zorder=4))
ax.add_patch(Circle((100, -30), 9.6, fc='#c8cdd3', ec='k', lw=0.6, zorder=5))
# Muslo de pie: cadera H en (100, -30) y pie bajo la cadera a 0,78·(L1 + L2), rodilla hacia atrás. L1 y L2 como en
# mecanica/mecanismo_d.py: 90/95 desde el 2026-10-09 (antes 80/85, con la rodilla fija en (48,5, -91,2)).
L1, L2, FRAC_PIE = 90.0, 95.0, 0.78
H = (100.0, -30.0)
h_pie = FRAC_PIE * (L1 + L2)
a_muslo = math.acos((L1 ** 2 + h_pie ** 2 - L2 ** 2) / (2 * L1 * h_pie))      # muslo respecto a la vertical
K = (H[0] - L1 * math.sin(a_muslo), H[1] - L1 * math.cos(a_muslo))           # (42,15, -98,945) con 90/95
u = ((H[0] - K[0]) / L1, (H[1] - K[1]) / L1)                                  # de la rodilla hacia la cadera
en_muslo = lambda s, d: (K[0] + s * u[0] - d * u[1], K[1] + s * u[1] + d * u[0])   # s desde la rodilla, d hacia arriba
barra(ax, H, K, 13, '#c3cad3', z=3)
barra(ax, en_muslo(-10.11, 0), en_muslo(35.11, 0), 24.72, SERVO, z=4)
ax.add_patch(Circle(K, 9.6, fc='#c8cdd3', ec='k', lw=0.6, zorder=5))
# hub: placa sobre separadores de 3 mm, columna 13 hacia la bandeja
x_h0, z_h = 83.0, 18.4
ax.add_patch(Rectangle((x_h0, z_h), 35.56, 1.6, fc=PLACA, ec=BORDE, zorder=6))
for xs in (x_h0 + 1.3, x_h0 + 34.2):
    ax.add_patch(Rectangle((xs - 0.8, 15.4), 1.6, 3.0, fc='#c9a44a', zorder=6))
colx = lambda c: x_h0 + 1.27 + (13 - c) * P
ax.add_patch(Rectangle((colx(C_COND) - 5, z_h + 1.6), 10, 21, fc=AZUL, ec='k', lw=0.6, zorder=6))
ax.text(colx(C_COND), z_h + 12, 'C', color='white', ha='center', va='center', fontsize=8, zorder=7)
enchufes = {}
for c, nombre, _ in CONECTORES:
    xc_ = colx(c)
    ax.add_patch(Rectangle((xc_ - 2.5, z_h + 1.6), 5, 6, fc='#f1efe8', ec='#8a8a8a', lw=0.6, zorder=6))
    ax.add_patch(Rectangle((xc_ - 2.3, z_h + 7.6), 4.6, 5.5, fc='#fafafa', ec='#8a8a8a', lw=0.6, zorder=6))
    enchufes[c] = (xc_, z_h + 13.1)
    ax.text(xc_, z_h + 24.5, nombre.split(' · ')[0], ha='center', fontsize=7.5, weight='bold', zorder=8)
# potencia y datos desde la bandeja, por la ventana de bus, hasta la columna 13 (por debajo del hub)
xe_h = colx(13)
curva(ax, [(22, 6.8), (60, 6.8), (71, 3.8), (80.4, 3.8), (81.5, 11), (82.2, z_h - 0.5), (xe_h, z_h - 0.5)], ROJO, 2.6)
curva(ax, [(22, 4.4), (60, 4.4), (71, 1.4), (80.0, 1.4), (81.0, 11), (81.6, z_h - 1.3), (xe_h, z_h - 1.3)], NEGRO, 2.6)
curva(ax, [(22, -7.5), (58, -3.0), (70, -1.4), (79.6, -1.4), (80.6, 11), (81.1, z_h - 2.0), (xe_h, z_h - 2.0)], DATO, 1.5)
curva(ax, [(xe_h, z_h - 2.6), (80.7, z_h - 2.6), (80.1, 9), (78.6, -4.0), (69, -5.2), (22, -12.0)], DATO, 1.5, ls=(0, (4, 2)))
ax.text(22, 9.3, 'par 18 AWG del nodo (fusible 10 A)', fontsize=7.3, color=ROJO)
ax.text(22, -5.0, 'DATA + GND del adaptador IZQ', fontsize=7.3, color=OCRE)
ax.text(22, -14.2, 'DATA + GND hacia el hub TI', fontsize=7.3, color=OCRE, va='top')
# cables de servo
x1, z1 = enchufes[1]
curva(ax, [(x1, z1), (x1 + 1.5, z1 + 6), (x1 + 4.5, z1 + 3), (x1 + 3.2, 13.6), (106, 9), (102, 7)], GRIS, 1.7, ls=(0, (3, 1.5)))
x2, z2 = enchufes[4]
curva(ax, [(x2, z2), (x2 + 2, z2 + 5), (116, z2 + 3.5), (119.8, 15), (123.2, 7), (122.4, -5), (116, 6.6), (108.5, 6.3)], GRIS, 2.0)
x3, z3 = enchufes[7]
# J3 rodea la cadera y baja pegado al muslo hasta el extremo del servo de rodilla (a 37,4 mm de la rodilla)
j3_muslo = [en_muslo(48.0, -0.8), en_muslo(37.4, 0.1)]
curva(ax, [(x3, z3), (x3 + 2, z3 + 8), (117.5, z3 + 6), (120.6, 14), (124.3, 5), (124.4, -8), (114, -24), (102, -36),
           (90, -45)] + j3_muslo, GRIS, 2.0)
for (xb, zb) in ((123.4, 0.8), (124.4, -2.5), (96, -41.5)):
    ax.plot([xb - 2.3, xb + 2.3], [zb + 1.6, zb - 1.6], color='#e05050', lw=2.3, zorder=9)
# etiquetas con lineas guia, en zonas libres
ax.annotate('hub DI 35,6 × 22,9 mm\nsobre separadores de 3 mm', (x_h0 + 20, z_h + 1.0), (30, 56), fontsize=8,
            arrowprops=dict(arrowstyle='->', lw=0.8))
ax.annotate('ventana de bus\n(mamparo + brida de la cuna)', (76.5, 2), (30, 36), fontsize=7.6, arrowprops=dict(arrowstyle='->', lw=0.8))
ax.annotate('J1 → ID 1 abducción: baja por detrás\ndel servo (su conector mira al centro)', (104, 8.5), (130, 58), fontsize=7.6,
            arrowprops=dict(arrowstyle='->', lw=0.8))
ax.annotate('J2 → ID 2 cadera y J3 → ID 3 rodilla:\nsalen junto al eje de abducción', (120.2, 14.5), (130, 34), fontsize=7.6,
            arrowprops=dict(arrowstyle='->', lw=0.8))
ax.annotate('bridas: en la horquilla a 16–20 mm\ndel eje, y en el muslo junto a la cadera', (124.2, -1), (130, 4), fontsize=7.6,
            color='#b03030', arrowprops=dict(arrowstyle='->', lw=0.8, color='#e05050'))
ax.annotate('servo ID 2 · cadera\n(delante del de abducción)', (108, -20), (130, -24), fontsize=7.6, arrowprops=dict(arrowstyle='->', lw=0.8))
ax.annotate('servo ID 1 · abducción\n(detrás, en la cuna)', (84, -8), (30, -48), fontsize=7.6, arrowprops=dict(arrowstyle='->', lw=0.8))
ax.annotate('J3 cruza la cadera por fuera\ny baja por el muslo', (0.7 * 90 + 0.3 * j3_muslo[0][0], 0.7 * -45 + 0.3 * j3_muslo[0][1]),
            (130, -52), fontsize=7.6, arrowprops=dict(arrowstyle='->', lw=0.8))
ax.annotate('servo ID 3 · rodilla (la tibia\nsigue desde aquí hacia el pie)', en_muslo(22.4, -9.2), (100, K[1] - 7.8), fontsize=7.6,
            arrowprops=dict(arrowstyle='->', lw=0.8))
ax.plot([20, 125], [50, 50], color='#a3adb9', lw=1.2, ls='--')
ax.text(125.5, 50, 'tapa (z = 50):\n~8 mm libres sobre C', fontsize=7, color='#555', va='center')
ax.set_xlim(16, 178)
ax.set_ylim(K[1] - 17, 66)                     # hasta debajo del servo de rodilla (-108 con 80/85)
ax.set_title('(b) Pata DI montada, vista desde la izquierda del robot (adelante →), cotas en mm', fontsize=11)

fig.suptitle('Circuito de una pata: de la batería y el adaptador a los tres servos', fontsize=14, weight='bold', y=0.99)
fig.text(0.5, 0.005, 'v1: hub simple con conectores rectos. El hub doble con conectores a 90° está en hub_perfboard.png; '
         'esta lámina se rehace al confirmar los buses.', ha='center', va='bottom', fontsize=9, color='#b03030')
ruta2 = os.path.join(FIG, 'pata_circuito.png')
fig.savefig(ruta2, dpi=160, bbox_inches='tight')
plt.close(fig)
print(ruta1)
print(ruta2)
