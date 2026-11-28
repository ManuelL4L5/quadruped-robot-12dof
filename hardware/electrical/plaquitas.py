# -*- coding: utf-8 -*-
"""Plaquitas de perfboard de la cubierta lógica, a escala: la de la rama lógica (C2) y la del tronco (C1 + D1).

Genera en fig/ plaquita_rama_logica.png y plaquita_tronco.png. Cada lámina trae la vista superior (lado de
componentes), la inferior espejada (lado de soldaduras), el esquema y las notas de armado.

Fuente: despiece del cuerpo v6 (mecanica/despiece_cuerpo_v6.html): puntos, uniones, postes y cables. FR-4 de
doble cara con agujeros metalizados, paso 2,54 mm. Agujeros en (columna, fila), con la fila 0 abajo. En el
robot, las columnas avanzan hacia adelante (+x) y las filas hacia la izquierda (+y), como en la vista desde
arriba del despiece. Las cotas de las figuras son mm relativos al agujero (0, 0).
"""
import math
import os

import matplotlib
matplotlib.use('Agg')
import matplotlib.patheffects as pe
import matplotlib.pyplot as plt
from matplotlib.lines import Line2D
from matplotlib.patches import Circle, Polygon, Rectangle, Wedge

AQUI = os.path.dirname(os.path.abspath(__file__))
FIG = os.path.join(AQUI, 'fig')
os.makedirs(FIG, exist_ok=True)
plt.rcParams.update({'font.size': 8.5, 'font.family': 'DejaVu Sans'})

P = 2.54
PLACA, BORDE, PAD, AGUJERO = '#2f6d45', '#1f4a2e', '#cdb56a', '#10181f'
ROJO, NEGRO, AZUL, SOLD = '#d64541', '#2b2b2b', '#1f3b73', '#c9ccd1'
TRONCO, BEC, VIOLETA, AVISO = '#8a9097', '#1f4f9c', '#8e5bd6', '#b03030'
AISLADO = [pe.Stroke(linewidth=5.4, foreground='#f4f4f4'), pe.Normal()]


class Placa:
    """Perfboard: agujeros (c, r) y contorno, en unidades de la rejilla."""

    def __init__(self, agujeros, contorno):
        self.agujeros = agujeros
        self.contorno = contorno
        cs = [c for c, _ in contorno]
        self.eje = min(cs) + max(cs)              # vista inferior espejada: c -> eje - c

    def xy(self, c, r, espejo=False):
        return ((self.eje - c) if espejo else c) * P, r * P

    def dibujar(self, ax, espejo=False):
        ax.add_patch(Polygon([self.xy(c, r, espejo) for c, r in self.contorno], closed=True, fc=PLACA, ec=BORDE,
                             lw=1.5, zorder=1))
        for c, r in self.agujeros:
            ax.add_patch(Circle(self.xy(c, r, espejo), 0.8, fc=PAD, ec='none', zorder=2))
            ax.add_patch(Circle(self.xy(c, r, espejo), 0.42, fc=AGUJERO, ec='none', zorder=2))
        filas = sorted({r for _, r in self.agujeros})
        y_cols = (max(filas) + 0.95) * P
        for c in sorted({c for c, _ in self.agujeros}):
            ax.text(self.xy(c, 0, espejo)[0], y_cols, str(c), ha='center', va='center', fontsize=6.8, color='#555')
        xs = [self.xy(c, r, espejo)[0] for c, r in self.agujeros]
        x_filas = (min(xs) - 0.95 * P) if espejo else (max(xs) + 0.95 * P)
        for r in filas:
            ax.text(x_filas, r * P, str(r), ha='center', va='center', fontsize=6.8, color='#555')
        ax.set_aspect('equal')
        ax.axis('off')


def soldaduras(ax, pl, pts, espejo=True):
    for c, r in pts:
        ax.add_patch(Circle(pl.xy(c, r, espejo), 0.62, fc=SOLD, ec='#8d9096', lw=0.6, zorder=6))


def enlace(ax, pl, pts, color, lw, espejo=True, aislado=False, z=4):
    xs, ys = zip(*[pl.xy(c, r, espejo) for c, r in pts])
    ax.plot(xs, ys, color=color, lw=lw, solid_capstyle='round', solid_joinstyle='round', zorder=z,
            path_effects=AISLADO if aislado else None)


def cable(ax, pts, color, lw, z=8, ls='-', punta=True, alpha=1.0):
    xs, ys = zip(*pts)
    ax.plot(xs, ys, color=color, lw=lw, ls=ls, zorder=z, alpha=alpha, solid_capstyle='round', solid_joinstyle='round')
    if punta:
        ax.plot(*pts[-1], 'o', color=color, mec='k', mew=0.5, ms=4.2, zorder=z + 1)


def tornillos(ax, pl, pts, espejo=False):
    for c, r in pts:
        x, y = pl.xy(c, r, espejo)
        if espejo:                                # abajo se ve el poste de ⌀4,6 de la cubierta
            ax.add_patch(Circle((x, y), 2.3, fc='#ececec', ec='#777', ls='--', lw=0.8, alpha=0.95, zorder=7))
            ax.add_patch(Circle((x, y), 1.1, fc=AGUJERO, ec='none', zorder=7))
        else:
            ax.add_patch(Circle((x, y), 1.9, fc='#ececec', ec='#666', lw=0.8, zorder=7))
            ax.plot([x - 1.1, x + 1.1], [y, y], color='#666', lw=0.9, zorder=8)
            ax.plot([x, x], [y - 1.1, y + 1.1], color='#666', lw=0.9, zorder=8)


def sin_soldar(ax, pl, pts, espejo=False):
    for c, r in pts:
        ax.plot(*pl.xy(c, r, espejo), marker='x', color='white', ms=4.6, mew=1.3, zorder=7)


def taladros(ax, pl, pts, espejo=False):
    for c, r in pts:
        ax.add_patch(Circle(pl.xy(c, r, espejo), 1.05, fill=False, ec='white', lw=1.3, zorder=7))


def condensador(ax, pl, centro, mas, menos, nombre, espejo=False, contorno=False):
    cx, cy = pl.xy(*centro, espejo)
    if contorno:
        ax.add_patch(Circle((cx, cy), 5.0, fill=False, ec='#9fb3d9', ls=':', lw=1.2, zorder=3))
        return
    mx, my = pl.xy(*menos, espejo)
    ang = math.degrees(math.atan2(my - cy, mx - cx))
    ax.add_patch(Circle((cx, cy), 5.0, fc=AZUL, ec='k', lw=1, zorder=5))
    ax.add_patch(Wedge((cx, cy), 5.0, ang - 32, ang + 32, fc='#aebfe3', ec='none', zorder=5))
    ax.text(*pl.xy(*mas, espejo), '+', ha='center', va='center', color='white', fontsize=11, weight='bold', zorder=7)
    ux, uy = (mx - cx) / P, (my - cy) / P
    ax.text(cx + 3.9 * ux, cy + 3.9 * uy, '−', ha='center', va='center', color=AZUL, fontsize=12, weight='bold', zorder=7)
    ax.text(cx, cy + 1.7, nombre, ha='center', va='center', color='white', fontsize=7, weight='bold', zorder=7)
    ax.text(cx, cy - 1.7, '1000 µF', ha='center', va='center', color='white', fontsize=6, zorder=7)


def nota(ax, txt, xy, xytext, fs=7.4, color='k', **kw):
    ax.annotate(txt, xy, xytext, fontsize=fs, va='center', color=color, zorder=12,
                arrowprops=dict(arrowstyle='->', lw=0.8, color=kw.pop('color_flecha', '#333'), shrinkA=2, shrinkB=1), **kw)


def rect(ax, x0, x1, y0, y1, fc, ec='#333', ls='-', z=3, lw=0.9):
    ax.add_patch(Rectangle((x0, y0), x1 - x0, y1 - y0, fc=fc, ec=ec, lw=lw, ls=ls, zorder=z))


def leyenda(ax, extra=(), **kw):
    h = [Line2D([], [], marker='x', ls='', color=PLACA, mew=1.5, ms=7, label='sin soldar'),
         Line2D([], [], marker='o', ls='', mfc='#ececec', mec='#666', ms=8, label='tornillo M2 × 8 al poste')]
    ax.legend(handles=h + list(extra), fontsize=7.3, frameon=False, **kw)


def esquema_cond(ax, x, y_mas, y_menos, etiqueta):
    ym = (y_mas + y_menos) / 2
    ax.plot([x, x], [y_mas, ym + 0.16], color=ROJO, lw=1.6)
    ax.plot([x, x], [ym - 0.2, y_menos], color=NEGRO, lw=1.6)
    ax.plot([x - 0.36, x + 0.36], [ym + 0.16] * 2, color='k', lw=2.2)
    ax.add_patch(Wedge((x, ym - 0.66), 0.46, 55, 125, width=0.08, fc='k'))
    ax.text(x + 0.42, ym + 0.42, '+', fontsize=9, va='center')
    ax.text(x + 0.6, ym - 0.1, etiqueta, fontsize=7.4, va='center')
    for yy, col in ((y_mas, ROJO), (y_menos, NEGRO)):
        ax.plot(x, yy, 'o', color=col, ms=4)


def notas_txt(ax, lineas, titulo):
    ax.axis('off')
    yy = 0.99
    for linea, tit in lineas:
        ax.text(0.0, yy, linea, transform=ax.transAxes, fontsize=9.4 if tit else 8.1, weight='bold' if tit else 'normal',
                va='top', color=AVISO if tit == 'aviso' else 'k')
        yy -= 0.054 if tit else (0.045 if linea else 0.022)
    ax.set_title(titulo, fontsize=10.5)


def lamina(alto, fila_arriba):
    fig = plt.figure(figsize=(15, alto))
    gs = fig.add_gridspec(2, 2, height_ratios=(fila_arriba, 4.6), hspace=0.1, wspace=0.04, top=0.9, bottom=0.03, left=0.02, right=0.98)
    return fig, [fig.add_subplot(gs[i, j]) for i in (0, 1) for j in (0, 1)]


def titulos(fig, titulo, sub):
    fig.suptitle(titulo, fontsize=15, weight='bold', y=0.985)
    fig.text(0.5, 0.952, sub, ha='center', va='top', fontsize=10)


# ============================================================ lámina 1: plaquita de la rama lógica (C2)
# Agujero (0, 0) en el robot: (20,67; −47,63). Oreja de una columna (c = −1) en las filas 3 y 4.
RAMA = Placa([(c, r) for c in range(10) for r in range(5)] + [(-1, 3), (-1, 4)],
             [(-0.5, -0.5), (9.5, -0.5), (9.5, 4.5), (-1.5, 4.5), (-1.5, 2.5), (-0.5, 2.5)])
R0 = (20.67, -47.63)
rm = lambda x, y: (x - R0[0], y - R0[1])          # robot → mm de la lámina
TOR_R = [(0, 3), (8, 2)]
VEC_R = [(-1, 3), (1, 3), (0, 2), (0, 4), (7, 2), (9, 2), (8, 1), (8, 3)]
SOBRE_TRONCO = [(8, 4), (9, 4)]
FILA_12V = [(c, 0) for c in range(10)]

fig, (a, b, c_esq, d_not) = lamina(8.8, 2.8)

# ---- (a) vista superior
ax = a
RAMA.dibujar(ax)
condensador(ax, RAMA, (3, 2), (4, 2), (2, 2), 'C2')
tornillos(ax, RAMA, TOR_R)
sin_soldar(ax, RAMA, VEC_R + SOBRE_TRONCO)
taladros(ax, RAMA, [(0, 0), (1, 4)])
y_bec0, y_bec1 = rm(0, -55.9)[1], rm(0, -54.3)[1]
rect(ax, rm(25, 0)[0], 19.0, y_bec0, y_bec1, BEC, ec='#173b75')
ax.plot([19.0, 21.5], [(y_bec0 + y_bec1) / 2] * 2, color=BEC, lw=3, ls=(0, (1.5, 1.2)))
ax.text(rm(25, 0)[0], y_bec0 - 0.9, 'BEC Matek de canto: IN y G en este extremo', ha='left', va='top', fontsize=7.2, color=BEC)
cable(ax, [(-9.5, -3.4), rm(18.8, -50), rm(20.1, -51.4), rm(21, -50.4), rm(20.9, -48.7), rm(20.67, -47.63)], ROJO, 4.6)
cable(ax, [rm(23.21, -47.63), rm(23.4, -49.8), rm(24.9, -52.2), rm(26.55, -53.7)], ROJO, 2.6, punta=False)
cable(ax, [rm(20.67, -45.09), rm(21.3, -47.2), rm(22.8, -50.5), rm(24.9, -52.6), rm(26.55, -53.7)], NEGRO, 2.6, z=9, punta=False)
for xy, col in (((0, 0), ROJO), ((1, 0), ROJO), ((0, 1), NEGRO)):
    ax.plot(*RAMA.xy(*xy), 'o', color=col, mec='k', mew=0.5, ms=4.2, zorder=10)
cable(ax, [(-15.0, 8.6), (-8.0, 9.6), (-3.2, 11.3), RAMA.xy(1, 4)], NEGRO, 4.6, z=10)
cable(ax, [RAMA.xy(9, 1), rm(44.8, -45), (27.0, 2.2)], ROJO, 2.0, z=3, ls=(0, (2, 1.4)), punta=False)
ax.plot(*RAMA.xy(9, 1), 'o', color=ROJO, mec='k', mew=0.5, ms=4.2, zorder=10)
ax.text(-10.0, -3.4, '12 V desde F2 (18 AWG): rabo del\nportafusibles, agujero de ⌀1,3 en (0,0)', ha='right', va='center', fontsize=7.4,
        color=ROJO)
ax.text(-15.6, 8.6, 'GND desde el nodo P− (18 AWG,\nentrada 4): agujero de ⌀1,3 en (1,4)', ha='right', va='center', fontsize=7.4)
ax.text(8.0, -3.9, 'IN (rojo) y G (negro) del BEC: 20 AWG de silicona,\n~2 y ~2,5 cm, por la cara de componentes', ha='left',
        va='center', fontsize=7.2)
ax.text(27.6, 2.2, 'VLOG (22 AWG): entra por abajo\nen (9,1) y baja al paso del tronco', ha='left', va='center', fontsize=7.4, color=ROJO)
nota(ax, 'M2 × 8 a los postes de 7 mm', RAMA.xy(8, 2), (27.6, 6.9), ha='left')
nota(ax, '(8,4) y (9,4) sin soldar: el tronco −\npasa 2,8 mm por debajo', RAMA.xy(9, 4), (27.6, 12.3), ha='left')
leyenda(ax, loc='lower left', bbox_to_anchor=(0.74, -0.02))
ax.text(-24.5, -11.0, '↑ izquierda del robot · adelante →', fontsize=7.6, color='#555')
ax.set_xlim(-25, 52)
ax.set_ylim(-12, 14.6)
ax.set_title('(a) Vista superior, lado de componentes · 10 × 5 agujeros + oreja = 27,9 × 12,7 mm', fontsize=10.5)

# ---- (b) vista inferior espejada
ax = b
RAMA.dibujar(ax, espejo=True)
condensador(ax, RAMA, (3, 2), (4, 2), (2, 2), 'C2', espejo=True, contorno=True)
enlace(ax, RAMA, FILA_12V, ROJO, 4.4)
enlace(ax, RAMA, [(4, 0), (4, 2)], ROJO, 4.4)
enlace(ax, RAMA, [(9, 0), (9, 1)], ROJO, 4.4)
enlace(ax, RAMA, [(0, 1), (1.05, 1.45), (2, 2)], NEGRO, 2.6, aislado=True, z=5)
enlace(ax, RAMA, [(1, 4), (1.55, 3.0), (2, 2)], NEGRO, 2.6, aislado=True, z=5)
soldaduras(ax, RAMA, FILA_12V + [(4, 1), (4, 2), (9, 1), (0, 1), (1, 4), (2, 2)])
tornillos(ax, RAMA, TOR_R, espejo=True)
sin_soldar(ax, RAMA, VEC_R + SOBRE_TRONCO, espejo=True)
x9, y9 = RAMA.xy(9, 1, True)
cable(ax, [(x9, y9), (x9 - 3.0, y9 - 0.4), (x9 - 6.5, y9 - 1.6)], ROJO, 2.0, z=9, punta=False)
ax.text(x9 - 7.2, y9 - 1.6, 'VLOG, 22 AWG o más grueso\n(sin F3, solo lo protege F2)', ha='right', va='center', fontsize=7.2, color=ROJO)
nota(ax, 'sobre el tronco −:\nsin soldar', RAMA.xy(8.5, 4.05, True), (-23.5, 12.4), ha='left')
nota(ax, 'debajo de cada tornillo va\nel poste (⌀4,6): ningún\nhilo por ahí', RAMA.xy(8, 2, True), (-23.5, 6.2), ha='left')
nota(ax, 'GND: hilo aislado de 20 AWG de (0,1)\ny (1,4) a C2 − (2,2). Lleva el retorno\ndel BEC', RAMA.xy(1.55, 3.0, True), (27.2, 12.0),
     ha='left')
nota(ax, '(0,0) es 12 V y (0,1) es GND, a 2,54 mm:\npoco estaño y revisa que no quede\nun puente', RAMA.xy(0, 0.5, True), (27.2, 4.4),
     ha='left', color=AVISO, color_flecha=AVISO)
nota(ax, '12 V: alambre de cobre desnudo de 22 AWG\no más, por la fila 0 y soldado en cada pad;\nsube a C2 + por (4,1) y a VLOG (9,1)',
     RAMA.xy(6, 0, True), (27.2, -4.0), ha='left', color=ROJO, color_flecha=ROJO)
ax.text(-23.5, -10.2, 'Los agujeros que eran de F3 y R1 en la v5 quedan libres.', fontsize=7.3, color='#333')
ax.set_xlim(-24, 52)
ax.set_ylim(-12, 14.6)
ax.set_title('(b) Vista inferior, lado de soldaduras · ESPEJADA: la oreja queda a la derecha', fontsize=10.5)

# ---- (c) esquema
ax = c_esq
ax.axis('off')
y12, yG = 5.2, 1.4
rect(ax, 0.9, 2.1, y12 - 0.32, y12 + 0.32, 'white', ec=ROJO)
ax.text(1.5, y12, 'F2 · 5 A', ha='center', va='center', fontsize=7.5, color=ROJO, zorder=4)
ax.plot([0.4, 0.9], [y12] * 2, color=ROJO, lw=2.4)
ax.plot([2.1, 9.6], [y12] * 2, color=ROJO, lw=2.4)
ax.plot([0.4, 7.2], [yG] * 2, color=NEGRO, lw=2.4)
ax.text(0.3, y12, 'nodo P+\nentrada 8', ha='right', va='center', fontsize=8)
ax.text(0.3, yG, 'nodo P−\nentrada 4', ha='right', va='center', fontsize=8)
esquema_cond(ax, 3.2, y12, yG, 'C2 1000 µF / 25 V\n+ (4,2) · − (2,2)')
rect(ax, 6.3, 7.7, 2.4, 4.2, BEC, ec='#173b75')
ax.text(7.0, 3.3, 'BEC\n12 → 5,2 V', ha='center', va='center', fontsize=7.5, color='white', zorder=4)
ax.plot([6.7, 6.7], [y12, 4.2], color=ROJO, lw=1.6)
ax.plot([6.7, 6.7], [2.4, yG], color=NEGRO, lw=1.6)
for yy, col in ((y12, ROJO), (yG, NEGRO)):
    ax.plot(6.7, yy, 'o', color=col, ms=4)
ax.text(6.6, 4.6, 'IN · (1,0)', ha='right', fontsize=7.2, color=ROJO)
ax.text(6.6, 1.9, 'G · (0,1)', ha='right', fontsize=7.2)
ax.plot([7.7, 9.0], [3.3, 3.3], color=VIOLETA, lw=2.4)
ax.text(9.1, 3.3, 'coleta USB-C\n→ Pi 5', va='center', fontsize=7.4, color=VIOLETA)
ax.annotate('', (9.95, y12), (9.6, y12), arrowprops=dict(arrowstyle='-|>', color=ROJO, lw=2.0, mutation_scale=12))
ax.text(10.05, y12, 'VLOG · (9,1)\n→ adaptadores\nDEL y TRAS', va='center', fontsize=7.4, color=ROJO)
ax.text(2.3, y12 + 0.3, '12 V tras F2 · entra en (0,0)', fontsize=7.2, color=ROJO, va='bottom')
ax.text(0.5, yG - 0.3, 'GND · entra en (1,4)', fontsize=7.2, va='top')
ax.text(-1.6, -0.35, 'En la placa, la fila 0 une el 12 V de F2 (0,0), IN del BEC (1,0), C2 + y VLOG (9,1).\n'
        'El hilo aislado une G del BEC (0,1), el GND del nodo (1,4) y C2 − (2,2).\n'
        'La masa de los adaptadores llega por el GND del UART: VLOG va solo, sin hilo de masa\n'
        '(un segundo hilo haría un lazo).', fontsize=7.9, va='top', linespacing=1.4)
ax.set_xlim(-1.8, 12.6)
ax.set_ylim(-2.6, 6.2)
ax.set_title('(c) Esquema de la rama lógica', fontsize=10.5)

# ---- (d) notas
notas_txt(d_not, [
    ('Medidas', True),
    ('· 10 × 5 agujeros (25,4 × 12,7 mm) más una oreja de 1 columna en las filas 3 y 4: así el tornillo', False),
    ('   de (0,3) no queda en el canto. FR-4 de doble cara con agujeros metalizados.', False),
    ('· Dos M2 × 8 autorroscantes a postes de 7 mm en (0,3) y (8,2): agujero de ⌀2,2 (⌀2,4 si es ST2,2).', False),
    ('', False),
    ('Armado', True),
    ('1. Corta la placa. Taladra ⌀2,2 los de los tornillos y ⌀1,3 las entradas de 18 AWG, (0,0) y (1,4).', False),
    ('2. C2 de pie: + en (4,2) y − en (2,2), con la franja hacia la oreja. Cordón de silicona neutra en la', False),
    ('    base; la tapa del condensador queda libre (es su válvula de alivio).', False),
    ('3. Abajo, el 12 V por la fila 0, de (0,0) a (9,0); sube a C2 + y a VLOG (9,1). Después, el GND en', False),
    ('    hilo aislado de 20 AWG de (0,1) y de (1,4) hasta C2 − (2,2).', False),
    ('4. VLOG entra por abajo en (9,1): suéldalo antes de atornillar la plaquita.', False),
    ('5. Arriba: 12 V de F2 en (0,0) e IN del BEC en (1,0); G del BEC en (0,1); GND del nodo en (1,4).', False),
    ('    Los del BEC se sueldan primero al BEC, fuera de su soporte.', False),
    ('6. Sin soldar: los 4 vecinos de cada tornillo, y (8,4) y (9,4), que quedan sobre el tronco −.', False),
    ('7. Sin brida: curva de holgura en cada cable y una gota de silicona neutra o termofusible en cada', False),
    ('    entrada.', False),
    ('', False),
    ('Antes de conectar', 'aviso'),
    ('· Sin continuidad entre 12 V y GND: con C2 la lectura sube hasta OL; si se queda baja, hay un puente.', False),
    ('· Revisa con lupa (0,0)–(0,1): son los únicos pads vecinos de 12 V y GND.', False),
], '(d) Medidas, armado y pruebas')

titulos(fig, 'Plaquita de la rama lógica (C2), en la cubierta entre F2 y el paso del tronco',
        'Reparte el 12 V tras F2 al BEC de la Pi y a VLOG de los adaptadores, con C2 a la entrada del BEC. Fuente: despiece del cuerpo v6.')
fig.savefig(os.path.join(FIG, 'plaquita_rama_logica.png'), dpi=160, bbox_inches='tight')
plt.close(fig)


# ============================================================ lámina 2: plaquita del tronco (C1 + D1)
# Agujero (0, 0) en el robot: (58,27; −38,73).
PT = Placa([(c, r) for c in range(7) for r in range(7)], [(-0.5, -0.5), (6.5, -0.5), (6.5, 6.5), (-0.5, 6.5)])
T0 = (58.27, -38.73)
tm = lambda x, y: (x - T0[0], y - T0[1])
TOR_T = [(1, 5), (5, 1)]
VEC_T = [(0, 5), (2, 5), (1, 4), (1, 6), (4, 1), (6, 1), (5, 0), (5, 2)]
MAS = [(0, 2), (1, 2), (1, 1)]
MAS_C1 = [(1, 2), (1, 3), (2, 3), (2, 4), (3, 4)]
MENOS = [(0, 0), (1, 0), (2, 0), (3, 0), (3, 1), (3, 2), (4, 2), (4, 3), (5, 3), (5, 4)]
SOLD_T = [(0, 2), (1, 2), (1, 1), (1, 3), (2, 3), (2, 4), (3, 4), (0, 0), (3, 0), (3, 1), (3, 2), (4, 2), (4, 3), (5, 3), (5, 4)]


def d1(ax, espejo=False):
    """TVS SMBJ15A (SMB) arriba, entre (1,1) cátodo y (3,1) ánodo: cuerpo 4,6 × 3,6 mm."""
    x0, y0 = tm(61.05, -37.99)
    x1, y1 = tm(65.65, -34.39)
    if espejo:
        ax.add_patch(Rectangle((6 * P - x1, y0), x1 - x0, y1 - y0, fill=False, ec='#d0d0d0', ls=':', lw=1.1, zorder=3))
        return
    for xx in (x0 - 0.75, x1 - 0.05):
        ax.add_patch(Rectangle((xx, PT.xy(1, 1)[1] - 0.75), 0.8, 1.5, fc='#bfc3c8', ec='#777', lw=0.5, zorder=6))
    ax.add_patch(Rectangle((x0, y0), x1 - x0, y1 - y0, fc='#1d1d1d', ec='k', lw=0.8, zorder=7))
    ax.add_patch(Rectangle((x0 + 0.15, y0), 0.9, y1 - y0, fc='#e4e4e4', ec='none', zorder=8))
    ax.text((x0 + x1) / 2 + 0.5, (y0 + y1) / 2, 'D1', ha='center', va='center', color='white', fontsize=6.5, weight='bold', zorder=8)


fig, (a, b, c_esq, d_not) = lamina(9.2, 3.5)

# ---- (a) vista superior
ax = a
pas = [tm(44, -46), tm(56, -34)]
rect(ax, pas[0][0], pas[1][0], pas[0][1], pas[1][1], 'none', ec='#888', ls='--', z=1)
ax.text((pas[0][0] + pas[1][0]) / 2, pas[0][1] - 1.2, 'paso del tronco', ha='center', va='center', fontsize=7, color='#666')
cable(ax, [tm(50, -37), tm(47, -33), tm(40, -30)], ROJO, 5.4, z=1.5, punta=False, alpha=0.4)
cable(ax, [tm(50, -43), tm(47, -39), tm(40, -34.5)], NEGRO, 5.4, z=1.5, punta=False, alpha=0.4)
ax.text(tm(40, 0)[0] - 0.8, tm(0, -30)[1], 'tronco +', ha='right', va='center', fontsize=7.2, color=ROJO, alpha=0.8)
ax.text(tm(40, 0)[0] - 0.8, tm(0, -34.5)[1], 'tronco −', ha='right', va='center', fontsize=7.2, color='#555')
PT.dibujar(ax)
d1(ax)
condensador(ax, PT, (4, 4), (3, 4), (5, 4), 'C1')
tornillos(ax, PT, TOR_T)
sin_soldar(ax, PT, VEC_T)
cable(ax, [tm(52.8, -35.4), tm(54.5, -34.6), tm(56.8, -33.9), tm(58.27, -33.65)], ROJO, 2.6)
cable(ax, [tm(52.9, -40.5), tm(54.6, -39.8), tm(56.8, -39), tm(58.27, -38.73)], NEGRO, 2.6)
nota(ax, 'rabo + (20 AWG, ~6 cm): empalmado al tronco +\nen la bandeja, después del fusible; sube\npor el paso y entra en (0,2)',
     tm(54.5, -34.6), (-33.5, 14.6), ha='left', color=ROJO, color_flecha=ROJO)
nota(ax, 'rabo − (20 AWG, ~5 cm): empalmado al tronco −\nen la bandeja; entra en (0,0)', tm(54.6, -39.8), (-33.5, -10.4), ha='left')
nota(ax, 'D1, SMBJ15A (SMB), arriba:\nfranja = cátodo, al + en (1,1);\nánodo al − en (3,1)', tm(63.3, -37.99), (-1.0, -8.2),
     ha='left')
nota(ax, 'C1 de pie: + en (3,4) y − en (5,4)', tm(71.6, -24.6), (20.0, 17.6), ha='left')
nota(ax, 'M2 × 8 a los postes de 7 mm', PT.xy(5, 1), (20.0, 4.6), ha='left')
ax.text(-33.5, -15.2, 'Los rabos van a 5,08 mm (filas 0 y 2): un puente de estaño entre ellos sería un corto de la batería.',
        fontsize=7.2, color=AVISO, va='center')
leyenda(ax, loc='lower left', bbox_to_anchor=(0.72, 0.06))
ax.text(-33.5, 19.2, '↑ izquierda del robot · adelante →', fontsize=7.6, color='#555', va='center')
ax.set_xlim(-34, 46)
ax.set_ylim(-16.5, 20)
ax.set_title('(a) Vista superior, lado de componentes · 7 × 7 agujeros = 17,8 × 17,8 mm', fontsize=10.5)

# ---- (b) vista inferior espejada
ax = b
PT.dibujar(ax, espejo=True)
condensador(ax, PT, (4, 4), (3, 4), (5, 4), 'C1', espejo=True, contorno=True)
d1(ax, espejo=True)
enlace(ax, PT, MAS, ROJO, 4.4)
enlace(ax, PT, MAS_C1, ROJO, 4.4)
enlace(ax, PT, MENOS, NEGRO, 4.4)
soldaduras(ax, PT, SOLD_T)
tornillos(ax, PT, TOR_T, espejo=True)
sin_soldar(ax, PT, VEC_T + [(2, 1), (1, 0), (2, 0)], espejo=True)
for (c, r), col, txt in (((0, 2), ROJO, '← rabo + (20 AWG)'), ((0, 0), NEGRO, '← rabo − (20 AWG)')):
    x, y = PT.xy(c, r, True)
    ax.text(x + 2.6, y, txt, color=col, fontsize=7.6, weight='bold', va='center')
nota(ax, '+: (0,2) → (1,2) → cátodo de D1 (1,1);\ny (1,2) → (1,3) → (2,3) → (2,4) → C1 + (3,4)', PT.xy(1.5, 3, True), (-31.5, 16.0),
     ha='left', color=ROJO, color_flecha=ROJO)
nota(ax, '−: fila 0 de (0,0) a (3,0) → ánodo de D1 (3,1)\n→ (3,2) → (4,2) → (4,3) → (5,3) → C1 − (5,4)', PT.xy(4, 2.5, True), (-31.5, 9.4),
     ha='left')
nota(ax, 'debajo de cada tornillo va el poste\n(⌀4,6): ningún hilo por ahí', PT.xy(5, 1, True), (-31.5, 2.6), ha='left')
nota(ax, '(2,1) queda bajo el cuerpo de D1:\nsin estaño', PT.xy(2, 1, True), (-31.5, -4.6), ha='left')
nota(ax, 'la fila 0 (−) pasa a 2,54 mm del cátodo (1,1),\nque es +: suéldala solo en (0,0) y (3,0),\ny revisa que no quede un puente',
     PT.xy(1, 0.45, True), (19.0, -7.6), ha='left', color=AVISO, color_flecha=AVISO)
ax.text(-31.5, -14.6, 'Puentes: alambre de cobre desnudo de 22 AWG (o patas cortadas de los componentes).', fontsize=7.3, color='#333')
ax.set_xlim(-32, 46)
ax.set_ylim(-16.5, 20)
ax.set_title('(b) Vista inferior, lado de soldaduras · ESPEJADA: la columna 0 queda a la derecha', fontsize=10.5)

# ---- (c) esquema
ax = c_esq
ax.axis('off')
yM, yG = 5.0, 1.4
ax.plot([0.4, 8.6], [yM] * 2, color=ROJO, lw=2.6)
ax.plot([0.4, 8.6], [yG] * 2, color=NEGRO, lw=2.6)
ax.text(0.3, yM, '+BATT\n(tras F1, 30 A)', ha='right', va='center', fontsize=8)
ax.text(0.3, yG, 'GND\n(tronco −)', ha='right', va='center', fontsize=8)
ax.text(0.9, yM + 0.3, 'rabo + · (0,2)', fontsize=7.4, color=ROJO, va='bottom')
ax.text(0.9, yG - 0.3, 'rabo − · (0,0)', fontsize=7.4, va='top')
xd, ym = 3.6, (yM + yG) / 2
ax.plot([xd, xd], [yM, ym + 0.42], color=ROJO, lw=1.6)
ax.plot([xd, xd], [ym - 0.42, yG], color=NEGRO, lw=1.6)
ax.add_patch(Polygon([(xd - 0.42, ym - 0.42), (xd + 0.42, ym - 0.42), (xd, ym + 0.42)], closed=True, fc='white', ec='k', lw=1.6, zorder=3))
ax.plot([xd - 0.42, xd + 0.42], [ym + 0.42] * 2, color='k', lw=1.8)
ax.plot([xd - 0.42, xd - 0.55], [ym + 0.42, ym + 0.3], color='k', lw=1.8)
ax.plot([xd + 0.42, xd + 0.55], [ym + 0.42, ym + 0.54], color='k', lw=1.8)
ax.text(xd + 0.75, ym + 0.8, 'cátodo (franja) · (1,1)', fontsize=7.2, color=ROJO, va='center')
ax.text(xd + 0.75, ym - 0.1, 'D1  SMBJ15A\n(TVS unidireccional)', fontsize=7.4, va='center')
ax.text(xd + 0.75, ym - 1.0, 'ánodo · (3,1)', fontsize=7.2, va='center')
for yy, col in ((yM, ROJO), (yG, NEGRO)):
    ax.plot(xd, yy, 'o', color=col, ms=4)
esquema_cond(ax, 7.6, yM, yG, 'C1 1000 µF / 25 V\n+ (3,4) · − (5,4)')
ax.text(-1.8, -0.35, 'C1 amortigua los picos de corriente de los servos en el tronco. D1 recorta los picos de tensión:\n'
        'empieza a conducir hacia los 16,7 V y, con la batería llena (12,6 V), no conduce.\n'
        'Si D1 queda al revés, conduce en directo a través de la batería y salta el fusible de 30 A.',
        fontsize=7.9, va='top', linespacing=1.4)
ax.set_xlim(-2.0, 12.0)
ax.set_ylim(-2.4, 6.2)
ax.set_title('(c) Esquema del tronco', fontsize=10.5)

# ---- (d) notas
notas_txt(d_not, [
    ('Medidas', True),
    ('· 7 × 7 agujeros (17,8 × 17,8 mm), FR-4 de doble cara con agujeros metalizados: D1 es de montaje', False),
    ('   superficial y va arriba. Vuela 1,3 mm sobre el canto de la cubierta, sin nada debajo.', False),
    ('· Dos M2 × 8 autorroscantes a postes de 7 mm en (1,5) y (5,1): agujero de ⌀2,2 (⌀2,4 si es ST2,2).', False),
    ('', False),
    ('Armado', True),
    ('1. Corta la placa y taladra a ⌀2,2 los dos agujeros de los tornillos.', False),
    ('2. D1 primero: franja (cátodo) en (1,1), ánodo en (3,1). El (2,1) queda bajo el cuerpo, sin estaño.', False),
    ('3. C1 de pie: + en (3,4) y − en (5,4), con la franja hacia la derecha; silicona en la base.', False),
    ('4. Abajo, los puentes del + y del − como en (b). Nada en los 4 vecinos de cada tornillo.', False),
    ('5. Con la cubierta ya puesta, los rabos suben por el paso del tronco: + en (0,2) y − en (0,0),', False),
    ('    soldados con la plaquita suelta y con holgura para levantar la cubierta. Después se atornilla.', False),
    ('', False),
    ('Antes de conectar la batería', 'aviso'),
    ('· Multímetro en modo diodo entre los rabos: punta roja en − y negra en + → ~0,6–0,7 V. Al revés,', False),
    ('   la lectura sube hasta OL (espera unos segundos: C1 se carga con la corriente del multímetro).', False),
    ('   Si sale al revés, D1 está girado.', False),
    ('· Revisa con lupa la fila 0 junto a (1,1) y que los rabos no se toquen.', False),
], '(d) Medidas, armado y pruebas')

titulos(fig, 'Plaquita del tronco (C1 + D1), en la cubierta delante del paso del tronco',
        'C1 y D1 entre el tronco + (después del fusible de 30 A) y el tronco −, con dos rabos de 20 AWG. Fuente: despiece del cuerpo v6.')
fig.savefig(os.path.join(FIG, 'plaquita_tronco.png'), dpi=160, bbox_inches='tight')
plt.close(fig)
print('listo:', os.path.join(FIG, 'plaquita_rama_logica.png'), os.path.join(FIG, 'plaquita_tronco.png'))
