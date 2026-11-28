# -*- coding: utf-8 -*-
"""Planos acotados de las piezas impresas del mecanismo D. Lee mecanismo_d.json (lo genera mecanismo_d.py).

Cada pieza se dibuja en su marco del JSON: las móviles en (s, n) de su grupo (s a lo largo del brazo o de la biela) y
las del soporte en (x_r, z_r) de la pata DI, relativas al eje de cadera. Es la vista desde el centro del robot (−y), con
x o s hacia la derecha, como fig/mecanismo_d_sagital.png; la pata derecha es su espejo. Solo se dibuja lo impreso (las
arandelas y las cabezas no); las capas más hacia fuera (y mayor) van más oscuras y encima. Cotas en mm; al pie de cada
vista, los espesores a lo largo de y. Genera fig/mecanismo_d_piezas.png.
Uso: python mecanica/mecanismo_d_piezas.py   (después de mecanismo_d.py)
"""
import json
import math
import os
import textwrap

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402
from matplotlib.patches import Arc, Circle, Polygon, Rectangle  # noqa: E402
from matplotlib.ticker import FuncFormatter  # noqa: E402
import numpy as np  # noqa: E402

AQUI = os.path.dirname(os.path.abspath(__file__))
with open(os.path.join(AQUI, 'mecanismo_d.json'), encoding='utf-8') as f:
    D = json.load(f)
PZ = {p['id']: p for p in D['piezas']}
PAR = D['parametros']
ZK = PAR['Z_K']
RC = PAR['RC']
AJ = PAR['ajuste_asiento']
plt.rcParams.update({'font.size': 8, 'font.family': 'DejaVu Sans'})
TINTA, TINTA2, GRIS = '#0b0b0b', '#52514e', '#898781'
RAMPA = ['#cde2fb', '#9ec5f4', '#6da7ec', '#3987e5', '#256abf', '#184f95', '#104281']   # una sola tinta: y hacia fuera
C_COTA = '#3a3a3a'


def fmt(x, d=1):
    return f'{x:.{d}f}'.replace('.', ',').replace('-', '−')


def fmtc(x):
    """Cota sin ceros de sobra: 18 → '18', 53.47 → '53,47', 9.05 → '9,05'."""
    s = f'{x:.2f}'.rstrip('0').rstrip('.')
    return s.replace('.', ',').replace('-', '−')


def casco(P):
    P = np.unique(np.round(np.asarray(P, float), 6), axis=0)
    P = P[np.lexsort((P[:, 1], P[:, 0]))]

    def cr(o, a, b):
        return (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0])
    lo, up = [], []
    for p in P:
        while len(lo) >= 2 and cr(lo[-2], lo[-1], p) <= 0:
            lo.pop()
        lo.append(p)
    for p in P[::-1]:
        while len(up) >= 2 and cr(up[-2], up[-1], p) <= 0:
            up.pop()
        up.append(p)
    return np.array(lo[:-1] + up[:-1])


def contorno(parte, n=144):
    pts = []
    for s, nn, r in parte.get('circulos', []):
        t = np.linspace(0, 2 * math.pi, n, endpoint=False)
        pts += list(zip(s + r * np.cos(t), nn + r * np.sin(t)))
    for s0, s1, n0, n1 in parte.get('rects', []):
        pts += [(s0, n0), (s1, n0), (s1, n1), (s0, n1)]
    if parte.get('poligono'):
        pts += [tuple(p) for p in parte['poligono']]
    return casco(np.array(pts))


def impresas(ids):
    return [i for i in ids if PZ[i]['tipo'] == 'impresa']


def tono(i, ids):
    niveles = sorted({PZ[j]['y1'] for j in ids})
    k = niveles.index(PZ[i]['y1'])
    return RAMPA[min(len(RAMPA) - 1, int(round(k * (len(RAMPA) - 1) / max(1, len(niveles) - 1))))]


def dibujar(ax, ids, contexto=()):
    """Dibuja las subpiezas impresas de una pieza, de dentro (claro) a fuera (oscuro). Devuelve la caja que ocupan."""
    for cid in contexto:
        for pa in PZ[cid]['contorno']:
            ax.add_patch(Polygon(contorno(pa), closed=True, fill=False, ec=GRIS, lw=0.8, ls='--'))
    ids = impresas(ids)
    caja = [np.inf, np.inf, -np.inf, -np.inf]
    for i in sorted(ids, key=lambda j: (PZ[j]['y0'], PZ[j]['y1'])):
        for pa in PZ[i]['contorno']:
            C = contorno(pa)
            ax.add_patch(Polygon(C, closed=True, fc=tono(i, ids), ec='#1d3557', lw=0.7, alpha=0.92))
            caja = [min(caja[0], C[:, 0].min()), min(caja[1], C[:, 1].min()), max(caja[2], C[:, 0].max()), max(caja[3], C[:, 1].max())]
    return caja


def agujero(ax, c, Dm, ls='-', lw=0.9, relleno=True, col=TINTA):
    ax.add_patch(Circle(c, Dm / 2, fc='white' if relleno else 'none', ec=col, lw=lw, ls=ls, zorder=5))


def centro(ax, c, r=3.0):
    ax.plot([c[0] - r, c[0] + r], [c[1], c[1]], color=TINTA2, lw=0.5, ls='-.', zorder=6)
    ax.plot([c[0], c[0]], [c[1] - r, c[1] + r], color=TINTA2, lw=0.5, ls='-.', zorder=6)


def cota(ax, p1, p2, d, txt, fs=7.2, col=C_COTA, ext=True):
    """Cota lineal entre p1 y p2, desplazada d (mm) a la izquierda del sentido p1 -> p2."""
    p1, p2 = np.asarray(p1, float), np.asarray(p2, float)
    t = (p2 - p1) / np.linalg.norm(p2 - p1)
    n = np.array([-t[1], t[0]])
    a, b = p1 + d * n, p2 + d * n
    if ext and abs(d) > 0.3:
        s = np.sign(d)
        for p, q in ((p1, a), (p2, b)):
            ax.plot([p[0] + 0.6 * s * n[0], q[0] + 1.0 * s * n[0]], [p[1] + 0.6 * s * n[1], q[1] + 1.0 * s * n[1]], color=col, lw=0.45, zorder=7)
    ax.annotate('', xy=b, xytext=a, arrowprops=dict(arrowstyle='<|-|>', lw=0.6, color=col, shrinkA=0, shrinkB=0, mutation_scale=6), zorder=7)
    ang = math.degrees(math.atan2(t[1], t[0]))
    if ang > 90.0001:
        ang -= 180
    if ang <= -90:
        ang += 180
    m = (a + b) / 2
    ax.text(m[0], m[1], txt, rotation=ang, ha='center', va='center', fontsize=fs, color=col, zorder=8,
            bbox=dict(fc='white', ec='none', pad=0.6, alpha=0.95), rotation_mode='anchor')


def nota(ax, p, txt, dxy, fs=6.8, col=TINTA, ha='left'):
    ax.annotate(txt, xy=p, xytext=(p[0] + dxy[0], p[1] + dxy[1]), fontsize=fs, color=col, ha=ha, va='center', zorder=9,
                arrowprops=dict(arrowstyle='-', lw=0.5, color=col, shrinkA=0, shrinkB=0),
                bbox=dict(fc='white', ec='none', pad=0.5, alpha=0.9))


def etiqueta(ax, p, txt, fs=6.4, col=TINTA):
    ax.text(p[0], p[1], txt, fontsize=fs, ha='center', va='center', color=col, zorder=9,
            bbox=dict(fc='white', ec='none', pad=0.3, alpha=0.85))


def angulo(ax, c, r, a0, a1, txt, col=C_COTA):
    """Arco de cota entre los ángulos a0 y a1 (grados, desde +s hacia +n)."""
    ax.add_patch(Arc(c, 2 * r, 2 * r, theta1=min(a0, a1), theta2=max(a0, a1), color=col, lw=0.6, zorder=7))
    am = math.radians((a0 + a1) / 2)
    ax.text(c[0] + (r + 3.0) * math.cos(am), c[1] + (r + 3.0) * math.sin(am), txt, fontsize=7.2, color=col, ha='center', va='center',
            zorder=8, bbox=dict(fc='white', ec='none', pad=0.4, alpha=0.9))


def fy(x):
    """y con un decimal, o con dos si el segundo no es cero (68,05)."""
    return fmt(x, 2) if abs(round(x, 1) - x) > 1e-6 else fmt(x, 1)


def espesores(ax, ids, extra=(), ancho=112):
    filas = sorted(((PZ[i]['y0'], PZ[i]['y1'], PZ[i]['nombre'].split('·')[-1].strip()) for i in impresas(ids)))
    txt = ' · '.join(f'{n} {fy(a)}–{fy(b)} ({fy(b - a)})' for a, b, n in filas)
    if extra:
        txt += ' · ' + ' · '.join(extra)
    ax.text(0.01, 0.012, textwrap.fill('y (mm): ' + txt, ancho), transform=ax.transAxes, fontsize=6.3, color=TINTA2, va='bottom', ha='left',
            bbox=dict(fc='#f6f6f4', ec='none', pad=1.5), zorder=10)


def marco(ax, lim, titulo, sub=''):
    ax.set_xlim(lim[0], lim[1])
    ax.set_ylim(lim[2], lim[3])
    ax.set_aspect('equal')
    ax.set_xticks([])
    ax.set_yticks([])
    for sp in ax.spines.values():
        sp.set_color('#c3c2b7')
    ax.set_title(titulo + ('\n' + textwrap.fill(sub, 92) if sub else ''), fontsize=9.5, color=TINTA, loc='left')


def ins_txt(ins, corto=False):
    prof = ins.get('profundidad', ins['largo'] + 0.5)
    t = f'⌀{fmtc(ins["agujero_D"])} × {fmtc(prof)} desde y = {fmt(ins["cara_y"])}'
    if ins.get('fondo') is not None and ins['fondo'] < 0.2:
        t += ' (sin fondo)'
    return t if corto else f'inserto {ins["rosca"]} ({fmtc(ins["largo"])} mm): ' + t


A684 = f'⌀{fmtc(9.0 + AJ)}'

# ======================================================================================== figura
fig = plt.figure(figsize=(21, 24.5))
gs = fig.add_gridspec(4, 3, height_ratios=(5.6, 4.0, 7.8, 4.6), hspace=0.16, wspace=0.05, left=0.012, right=0.988, top=0.924, bottom=0.01)
fig.suptitle('Mecanismo D · piezas impresas (PETG) de la pata DI, acotadas en mm · vista desde el centro del robot (−y), '
             'x o s hacia la derecha; la pata derecha es su espejo', fontsize=12, x=0.012, y=0.988, ha='left', color=TINTA)
fig.text(0.012, 0.970, textwrap.fill(
    f'Asientos de rodamiento 684ZZ (⌀9 × 4): ⌀ = 9 + {fmtc(AJ)} (por calibrar con impresion/prueba_rodamientos.stl). '
    'Insertos M3 × L × 4,2: agujero ⌀4,0 (⌀3,9 los cortos), 0,5 mm más hondo que el inserto (por calibrar), salvo los dos cortos (colgador '
    'y eje de la manivela), que no tienen fondo: se meten con una placa plana de apoyo detrás. Tono más oscuro = más hacia fuera (y mayor). '
    'Arandelas 4×6×0,5 de acero contra cada aro interior (no hay resaltes impresos). '
    f'Los ⌀ de los asientos y las cotas entre centros mandan; el resto se puede redondear. Z_K = {fmtc(ZK)} mm.', 230),
    fontsize=8, color=TINTA2, ha='left', va='top')

# ---------------------------------------------------------------------------------------- 1. manivela
ax = fig.add_subplot(gs[0, 0])
ids = ['manivela_realce', 'manivela']
dibujar(ax, ids)
man = PZ['manivela']
for a in man['agujeros']:
    if a['D'] < 4:
        agujero(ax, a['centro'], a['D'])
        agujero(ax, a['centro'], 6.3, ls=':', relleno=False, lw=0.6)
agujero(ax, (0, 0), 6.0, ls='--', relleno=False, lw=0.7)
for ins in man['insertos']:
    agujero(ax, ins['centro'], ins['agujero_D'])
ax.add_patch(Circle((0, 0), 7.0, fill=False, ec=TINTA2, lw=0.5, ls='-.'))
ax.add_patch(Circle((0, 0), 9.6, fill=False, ec=GRIS, lw=0.7, ls='--'))
centro(ax, (0, 0), 14)
centro(ax, (RC, 0), 7)
cota(ax, (0, 0), (RC, 0), -16, f'{fmtc(RC)} (S → M, igual que el brazo 1)')
cota(ax, (-11, 0), (11, 0), 15, '⌀22')
nota(ax, (-4.95, 4.95), '4 × ⌀3,4 avellanado 90° (⌀6,3) en ⌀14 a 45°;\nla cabeza entra por la cara exterior (121,8)', (-10, 21), ha='center')
nota(ax, (RC, 2.0), ins_txt(man['insertos'][0]), (2, 19), ha='center')
REB = PAR.get('rebaje_central_manivela', 1.0)
nota(ax, (-2.1, -2.1), f'rebaje ⌀6 × {fmtc(REB)} por la cara del disco ({fmt(man["y0"])})\npara la cabeza del tornillo central (POR VERIFICAR);\n'
     'inserto corto del apoyo exterior: ' + ins_txt(man['insertos'][1], corto=True), (-18, -24), ha='center')
nota(ax, (RC + 5.5 * math.cos(math.radians(-60)), 5.5 * math.sin(math.radians(-60))), 'R5,5', (6, -5))
r_ = PZ['manivela_realce']['contorno'][0]['circulos']
nota(ax, (14.0, -3.6), f'realce hacia el servo desde r = {fmtc(r_[0][0] - r_[0][2])}\n(disco ⌀19,2 del servo a trazos)', (10, -24), ha='center')
marco(ax, (-50, 48, -46, 34), '1 · Manivela del servo de rodilla',
      sub='1 por pata · cara exterior plana (121,8) en la cama, sin soportes: el par carga en el plano de las capas')
espesores(ax, ids, extra=['separador del apoyo: 3 arandelas 4×6×0,5 (121,8–123,3), no impreso'])

# ---------------------------------------------------------------------------------------- 2. balancín doble
ax = fig.add_subplot(gs[0, 1])
ids = ['balancin_realce2', 'balancin_buje', 'balancin_brazo2', 'balancin_brazo1']
dibujar(ax, ids)
B1 = PZ['balancin_brazo1']['insertos'][0]['centro']
beta = math.degrees(math.atan2(B1[1], B1[0]))
agujero(ax, (0, 0), 9.0 + AJ)
agujero(ax, (0, 0), 6.6, ls=':', relleno=False, lw=0.6)
for ins in PZ['balancin_brazo2']['insertos'] + PZ['balancin_brazo1']['insertos']:
    agujero(ax, ins['centro'], ins['agujero_D'])
    centro(ax, ins['centro'], 6)
centro(ax, (0, 0), 12)
cota(ax, (0, 0), (RC, 0), -13, f'{fmtc(RC)} (H → B2)')
cota(ax, (0, 0), B1, 10, f'{fmtc(RC)} (H → B1)')
angulo(ax, (0, 0), 26, 0, beta, f'β = {fmt(beta, 0)}°')
i2, i1 = PZ['balancin_brazo2']['insertos'][0], PZ['balancin_brazo1']['insertos'][0]
nota(ax, (-3.2, -3.2), f'buje ⌀14 (113,3–121,8) con 2 asientos 684 {A684}:\n113,3–117,3 y 118,3–121,8 (el n.º 2 asoma 0,5);\n'
     'labio ⌀6,6 × 1 entre ellos (117,3–118,3)', (-14, -22), ha='center')
nota(ax, (RC + 1.4, -1.4), ins_txt(i2) + '\n(brazo 2 de 7,5 mm con el realce)', (8, -16), ha='center')
nota(ax, (B1[0] + 1.4, B1[1] + 1.4), ins_txt(i1) + '\n(brazo 1 macizo de 113,3 a 121,8)', (4, 10), ha='center')
r_ = PZ['balancin_realce2']['contorno'][0]['circulos']
nota(ax, (r_[0][0] - 2, -3.0), f'realce del brazo 2 hacia dentro (109,8–113,3)\ndesde r = {fmtc(r_[0][0] - r_[0][2])}: esquiva el colgador (r 6,5)',
     (-4, -30), ha='center')
nota(ax, (10.0, 5.0), 'alma en el plano 1 (113,3–117,3):\nel par va del brazo 1 al 2\na lo largo de las capas', (22, 8))
marco(ax, (-38, 52, -42, 34), '2 · Balancín doble (gira sobre el eje de cadera)',
      sub='1 por pata · cara exterior plana (121,8) en la cama; soportes solo bajo el alma y el brazo 2 (4,5 mm de altura)')
espesores(ax, ids)

# ---------------------------------------------------------------------------------------- 3. brazo exterior de la tibia
ax = fig.add_subplot(gs[0, 2])
ids = ['tibia_brazo_ext']
dibujar(ax, ids, contexto=('tibia_union', 'tibia_tubo'))
tb = PZ['tibia_brazo_ext']
T = tb['insertos'][0]['centro']
phi = math.degrees(math.atan2(T[1], T[0]))
agujero(ax, (0, 0), 9.5, ls=':', relleno=False, lw=0.6)
agujero(ax, (0, 0), 9.0 + AJ)
agujero(ax, T, tb['insertos'][0]['agujero_D'])
centro(ax, (0, 0), 12)
centro(ax, T, 6)
ax.plot([0, 40], [0, 0], color=TINTA2, lw=0.5, ls='-.')
cota(ax, (0, 0), T, -9, f'{fmtc(RC)} (K → T)')
angulo(ax, (0, 0), 30, phi, 0, f'φ = {fmt(phi, 1)}°')
cota(ax, (0, -7), (36, -7), -10, '36 rectos hasta el puente')
cota(ax, (36, -7), (36, 7), -6, '14')
nota(ax, (-3.2, 3.2), f'asiento 684 {A684} × 4 (109,8–113,8) y rebaje ⌀9,5\nhasta 117,3: la cabeza del tornillo de rodilla queda enrasada',
     (2, 17), ha='center')
nota(ax, (T[0] + 1.0, T[1] - 1.6), ins_txt(tb['insertos'][0]) + '\n= balancín de la tibia', (4, -22), ha='center')
nota(ax, (44, 9.6), 'puente y tubo de la tibia (contexto, a trazos)', (-2, 12), ha='center')
nota(ax, (-8, 0), 'R8', (-6, -6), ha='right')
marco(ax, (-38, 62, -40, 34), '3 · Brazo exterior de la tibia con su balancín',
      sub='parte de la tibia · K en el origen, s a lo largo de la tibia · cara exterior (117,3) en la cama')
bi, tu = PZ['tibia_brazo_int'], PZ['tibia_tubo']
espesores(ax, ids, extra=[f'brazo interior {fmt(bi["y0"])}–{fmt(bi["y1"])} (684 en {fmt(bi["y0"])}–{fmt(bi["y1"])})',
                          f'tubo {fmt(tu["y0"], 0)}–{fmt(tu["y1"], 0)}'])

# ---------------------------------------------------------------------------------------- 4. biela larga
ax = fig.add_subplot(gs[1, 0:2])
ids = ['biela_larga', 'biela_larga_nervio']
dibujar(ax, ids)
L1 = PAR['L1']
for s in (0.0, L1):
    agujero(ax, (s, 0), 9.0 + AJ)
    centro(ax, (s, 0), 9)
EL, NL = PAR['ensanche_biela_larga'], PAR['nervio_biela_larga']
cota(ax, (0, 0), (L1, 0), -13, f'{fmtc(L1)} entre centros (= muslo: imprimir en la misma tanda y orientación)')
cota(ax, (EL['s0'], EL['medio_ancho']), (EL['s1'], EL['medio_ancho']), 4.5, f'{fmtc(EL["s1"] - EL["s0"])} a {fmtc(2 * EL["medio_ancho"])} de ancho')
cota(ax, (0, 0), (EL['s0'], 0), 10, fmtc(EL['s0']), ext=False)
cota(ax, (EL['s0'] - EL['rampa'], -4), (EL['s0'], -4), -3, f'rampa {fmtc(EL["rampa"])}', fs=6.3)
cota(ax, (NL['s0'], -NL['medio_ancho']), (NL['s1'], -NL['medio_ancho']), -5,
     f'nervio {fmtc(NL["s1"] - NL["s0"])} × {fmtc(2 * NL["medio_ancho"])}, {fmtc(NL["alto"])} de alto (y 121,8–127,8), desde s = {fmtc(NL["s0"])}')
cota(ax, (L1 - 2, -4), (L1 - 2, 4), -16, '8')
nota(ax, (-4.6, 4.6), f'ojos ⌀13 con asiento 684 {A684} pasante\n(el 684 llena los 4 mm)', (-4, 10), ha='center')
nota(ax, (L1 + 3.2, 3.2), f'B2 en s = 0 (balancín doble)\nT en s = {fmtc(L1)} (tibia)', (8, 9))
PB = D['comprobaciones']['cargas']['pandeo']['larga']
marco(ax, (-24, L1 + 36, -25, 21), '4 · Biela larga (sección en T)',
      sub=f'1 por pata · cara interior ({fmt(PZ["biela_larga"]["y0"])}) en la cama y nervio hacia arriba, sin soportes · '
          f'P_cr ≈ {fmt(PB["P_fuera"], 0)} N fuera del plano y ≈ {fmt(PB["P_plano"], 0)} N en el plano (autovalor exacto), frente a '
          f'{fmt(PB["P_impacto"], 0)} N de impacto: factor {fmt(PB["factor"], 1)}')
espesores(ax, ids, ancho=200)

# ---------------------------------------------------------------------------------------- 5. biela corta
ax = fig.add_subplot(gs[1, 2])
ids = ['biela_corta', 'biela_corta_nervio']
dibujar(ax, ids)
NC = PAR['nervio_biela_corta']
for s in (0.0, ZK):
    agujero(ax, (s, 0), 9.0 + AJ)
    centro(ax, (s, 0), 9)
cota(ax, (0, 0), (ZK, 0), -13, f'{fmtc(ZK)} entre centros (= Z_K del soporte)')
cota(ax, (NC['margen'], NC['medio_ancho']), (ZK - NC['margen'], NC['medio_ancho']), 5.5,
     f'nervio {fmtc(ZK - 2 * NC["margen"])} × {fmtc(2 * NC["medio_ancho"])}, {fmtc(NC["alto"])} de alto (y 126,3–129,8)')
cota(ax, (0, 0), (NC['margen'], 0), 10, fmtc(NC['margen']), ext=False)
cota(ax, (7.5, -4), (7.5, 4), 0, '8', ext=False, fs=6.5)
nota(ax, (-4.6, -4.6), f'ojos ⌀13, asientos\n684 {A684} pasantes', (-4, -10), ha='center')
nota(ax, (ZK + 3.2, 3.2), 'B1 en s = 0 (abajo)\nM en s = Z_K (manivela)', (3, 10), ha='center')
marco(ax, (-18, 72, -25, 21), '5 · Biela corta (vertical)', sub='1 por pata · plana, nervio arriba; misma tanda y orientación que la placa 5')
espesores(ax, ids, ancho=95)

# ---------------------------------------------------------------------------------------- 6. soporte, vista lateral
ax = fig.add_subplot(gs[2, 0])
ids = ['soporte_base', 'soporte_realce', 'soporte_pared', 'colgador', 'puente', 'puente_bajo']
dibujar(ax, ids, contexto=('servo_cadera', 'servo_rodilla'))
for ins in PZ['puente']['insertos'] + PZ['puente_bajo']['insertos'] + PZ['colgador']['insertos']:
    agujero(ax, ins['centro'], ins['agujero_D'])
for ins, d in zip(PZ['puente']['insertos'] + PZ['puente_bajo']['insertos'], ((0, -4.4), (0, 4.6), (0, -4.6), (0, -4.6))):
    etiqueta(ax, (ins['centro'][0] + d[0], ins['centro'][1] + d[1]), f'({fmtc(ins["centro"][0])}; {fmtc(ins["centro"][1])})', fs=5.8)
centro(ax, (0, 0), 10)
centro(ax, (0, ZK), 10)
xb0, xb1, zt, zb = PZ['soporte_base']['contorno'][0]['rects'][0]
xp0, xp1, _, zs1 = PZ['puente']['contorno'][0]['rects'][0]
zpb = PZ['puente_bajo']['contorno'][0]['rects'][0][2]
cr = PZ['colgador']['contorno'][0]['rects'][0]
cota(ax, (12.36, 0), (12.36, ZK), -27, f'{fmtc(ZK)} = Z_K (H → S)')
cota(ax, (xb1, 0), (xb1, zt), -16, f'{fmtc(zt)} (H → cara de abajo de la base)', fs=6.5)
cota(ax, (xb0, zb), (xb1, zb), 47, f'base {fmtc(xb1 - xb0)} (x_r de {fmtc(xb0)} a {fmtc(xb1)}), 3 mm')
cota(ax, (xp0, zs1), (xp1, zs1), 5, f'puente {fmtc(xp1 - xp0)}')
cota(ax, (xb0, zpb), (xb0, zs1), 7, f'puente y puente bajo: z_r de {fmtc(zpb)} a {fmtc(zs1)}', fs=6.5)
cota(ax, (cr[0], zt - 1), (cr[1], zt - 1), -6, f'raíz del colgador {fmtc(cr[1] - cr[0])}', fs=6.5)
etiqueta(ax, (-29, 51), 'puente')
etiqueta(ax, (-28, 29), 'puente\nbajo')
etiqueta(ax, (-3, 16), 'colgador\n(3 mm)')
etiqueta(ax, (-4, 36.6), 'base', fs=5.8)
etiqueta(ax, (-4, 39.6), 'realce', fs=5.8)
etiqueta(ax, (-4, 47.5), 'pared (hasta S)', fs=5.8)
ic, ip = PZ['colgador']['insertos'][0], PZ['puente']['insertos'][0]
nota(ax, (0, 0), f'H: eje de cadera = eje fijo del balancín;\ninserto M3 corto ⌀{fmtc(ic["agujero_D"])} × {fmtc(ic["profundidad"])} en el colgador, '
     f'pasante\n(desde la cara {fmt(ic["cara_y"])}; arandela 4×6×0,5 contra el 684)', (17, -11))
nota(ax, (0, ZK), 'S: eje del servo de rodilla', (16, 6))
nota(ax, (-33, 60), f'4 insertos M3 ⌀{fmtc(ip["agujero_D"])} × {fmtc(ip["profundidad"])} en la cara\ny = {fmt(ip["cara_y"])} (placa 5); '
     'posición (x_r; z_r)', (-26, 15), ha='center')
nota(ax, (8, 64), 'servo de rodilla (a trazos)', (16, 12), ha='center')
nota(ax, (-12.36, -6), 'servo de cadera\n(a trazos)', (-14, -12), ha='center')
marco(ax, (-82, 56, -32, 108), '6 · Soporte: base, realce, pared, colgador, puente y puente bajo (una pieza)',
      sub='vista lateral (x_r, z_r), origen en H · imprimir de canto: cara trasera (x_r = −35,1) en la cama')
VEN = PZ['soporte_base']['agujeros'][0]
ax.add_patch(Rectangle((VEN['x_r'][0], VEN['z_r'][0]), VEN['x_r'][1] - VEN['x_r'][0], VEN['z_r'][1] - VEN['z_r'][0], fc='white', ec=TINTA,
                       lw=0.7, ls='--', zorder=5))
nota(ax, (VEN['x_r'][0], VEN['z_r'][0]), f'ventana del conector (a trazos):\nx_r {fmtc(VEN["x_r"][0])} a {fmtc(VEN["x_r"][1])}, '
     f'y {fmtc(VEN["y"][0])} a {fmtc(VEN["y"][1])};\natraviesa base, realce y pie\nde la pared: 6 mm libres\n(POR VERIFICAR su posición)',
     (-50, -22), ha='center')
espesores(ax, ids, extra=['ventana del conector a través de la base, el realce y el pie de la pared: POR VERIFICAR su posición'], ancho=120)

# ---------------------------------------------------------------------------------------- 7. soporte, vista de frente
ax = fig.add_subplot(gs[2, 1])
cajas = {}
for i in ids + ['servo_cadera', 'servo_rodilla']:
    zz = np.vstack([contorno(pa) for pa in PZ[i]['contorno']])[:, 1]
    cajas[i] = (PZ[i]['y0'], PZ[i]['y1'], zz.min(), zz.max())
for i in ('servo_cadera', 'servo_rodilla'):
    y0, y1, z0, z1 = cajas[i]
    ax.add_patch(Rectangle((y0, z0), y1 - y0, z1 - z0, fill=False, ec=GRIS, ls='--', lw=0.8))
for i in sorted(ids, key=lambda j: PZ[j]['y0']):
    y0, y1, z0, z1 = cajas[i]
    ax.add_patch(Rectangle((y0, z0), y1 - y0, z1 - z0, fc=tono(i, ids), ec='#1d3557', lw=0.7, alpha=0.85))
ax.plot([60, 135], [0, 0], color=TINTA2, lw=0.5, ls='-.')
ax.plot([60, 135], [ZK, ZK], color=TINTA2, lw=0.5, ls='-.')
ax.text(59.5, -2.4, 'eje de cadera (H)', fontsize=6.5, color=TINTA2, ha='left')
ax.text(59.5, ZK + 1.6, 'eje del servo (S)', fontsize=6.5, color=TINTA2, ha='left')
yb, ypu, yc, ypb, ypa, yr = (cajas[k] for k in ('soporte_base', 'puente', 'colgador', 'puente_bajo', 'soporte_pared', 'soporte_realce'))
cota(ax, (yb[0], yb[2]), (yb[1], yb[2]), -4, f'base y {fmt(yb[0])}–{fmt(yb[1])}', fs=6.5)
cota(ax, (ypu[0], ypu[3]), (ypu[1], ypu[3]), 4, f'puente {fmt(ypu[0])}–{fmt(ypu[1])}', fs=6.3)
nota(ax, ((yc[0] + yc[1]) / 2, yc[2] + 3), f'colgador {fmt(yc[0])}–{fmt(yc[1])}', (-14, -4), ha='right')
nota(ax, ((ypb[0] + ypb[1]) / 2, ypb[2] + 2), f'puente bajo {fmt(ypb[0])}–{fmt(ypb[1])}', (6, -12))
nota(ax, (ypa[0] + 1.5, (ypa[2] + ypa[3]) / 2), f'pared {fmt(ypa[0])}–{fmt(ypa[1])},\nhasta la altura de S', (-6, 6), ha='right')
nota(ax, ((yr[0] + yr[1]) / 2, yr[3] - 1.5), f'realce 3 mm bajo el servo (y {fmt(yr[0])}–{fmt(yr[1])}),\ncortado por la ventana del '
     f'conector (y {fmt(VEN["y"][0])}–{fmt(VEN["y"][1])})', (-6, 22), ha='center')
nota(ax, (90, 20), 'servo de cadera (a trazos)', (-6, -34), ha='center')
ax.set_xlim(58, 136)
ax.set_ylim(-46, 74)
ax.set_aspect('equal')
ax.set_xticks([60, 70, 80, 90, 100, 110, 120, 130])
ax.tick_params(labelsize=6.5, colors=TINTA2)
ax.set_yticks([])
ax.set_xlabel('y, hacia fuera (mm)', fontsize=7.5, color=TINTA2)
for sp in ax.spines.values():
    sp.set_color('#c3c2b7')
ax.set_title('7 · Soporte, vista de frente (y, z_r)\nservos a trazos; el colgador y el puente bajo rodean el mecanismo por detrás',
             fontsize=9.5, color=TINTA, loc='left')

# ---------------------------------------------------------------------------------------- 8. placa 5
ax = fig.add_subplot(gs[2, 2])
ids = ['placa5_buje_S', 'placa5_buje_H', 'placa5']
dibujar(ax, ids)
p5 = PZ['placa5']
for a in p5['agujeros']:
    if 'M3 avellanado' in a['funcion']:
        agujero(ax, a['centro'], a['D'])
        agujero(ax, a['centro'], 6.3, ls=':', relleno=False, lw=0.6)
        etiqueta(ax, (a['centro'][0], a['centro'][1] - 5.0), f'({fmtc(a["centro"][0])}; {fmtc(a["centro"][1])})', fs=5.8)
agujero(ax, (0, 0), 9.5, ls=':', relleno=False, lw=0.6)
agujero(ax, (0, 0), 4.0)
agujero(ax, (0, ZK), 9.5, ls=':', relleno=False, lw=0.6)
agujero(ax, (0, ZK), 9.0 + AJ)
agujero(ax, (0, ZK), 6.6, ls='--', relleno=False, lw=0.6)
centro(ax, (0, 0), 10)
centro(ax, (0, ZK), 10)
cota(ax, (0, 0), (0, ZK), -14, f'{fmtc(ZK)} = Z_K (H → S)')
nota(ax, (2.0, -2.0), 'H: taladro ⌀4,0 ajustado para el hombro del eje (122,8–128,3)\ny rebaje ⌀9,5 para la cabeza, que asoma 1 mm (hombro 16);\n'
     'buje ⌀14 hacia dentro hasta 122,8', (14, -14))
nota(ax, (3.2, ZK - 3.2), f'S: asiento 684 {A684} × 4 (123,3–127,3), labio ⌀6,6\nhacia dentro (122,8–123,3) y rebaje ⌀9,5 para la\n'
     'cabeza (127,3–130,8); buje ⌀14 hacia dentro', (14, -14))
nota(ax, (-24.5, 60.47), '4 × ⌀3,4 avellanado 90° (⌀6,3) al puente\ny al puente bajo; posición (x_r; z_r)', (8, 16), ha='center')
marco(ax, (-46, 62, -24, 84), '8 · Placa exterior (placa 5)',
      sub='1 por pata · cara exterior (130,8) en la cama, bujes arriba, sin soportes; misma tanda que la biela corta')
espesores(ax, ids, extra=['2 pasadores impresos ⌀3 al puente (posición libre)'], ancho=110)

# ---------------------------------------------------------------------------------------- 9. placas del muslo
ax = fig.add_subplot(gs[3, 0:2])
ids = ['muslo_realce_int', 'muslo_saliente_int', 'muslo_placa_int']
dibujar(ax, ids)
pi_, sa_, re_, pe_ = PZ['muslo_placa_int'], PZ['muslo_saliente_int'], PZ['muslo_realce_int'], PZ['muslo_placa_ext']
L1m = pi_['contorno'][0]['circulos'][1][0]
for a in sa_['agujeros']:
    agujero(ax, a['centro'], a['D'])
    if a['D'] < 4:
        agujero(ax, a['centro'], 6.3, ls=':', relleno=False, lw=0.6)
ins_k = pi_['insertos'][0]
agujero(ax, ins_k['centro'], ins_k['agujero_D'])
centro(ax, (0, 0), 16)
centro(ax, (L1m, 0), 10)
R_sal = sa_['contorno'][0]['circulos'][0][2]
cota(ax, (0, 0), (L1m, 0), -17, f'{fmtc(L1m)} = H → K (= biela larga: imprimir en la misma tanda y orientación)')
s_re = re_['contorno'][0]['circulos'][0]
cota(ax, (s_re[0] - s_re[2], 9.5), (L1m, 9.5), 3, f'realce hacia dentro ({fmt(re_["y0"])}–{fmt(re_["y1"])}) desde s = {fmtc(s_re[0] - s_re[2])}', fs=6.5)
nota(ax, (R_sal * math.cos(math.radians(150)), R_sal * math.sin(math.radians(150))),
     f'saliente ⌀{fmtc(2 * R_sal)} × {fmtc(sa_["y1"] - sa_["y0"])} ({fmt(sa_["y0"])}–{fmt(sa_["y1"], 2)}) hacia el servo:\n'
     f'la placa queda a {fmtc(PZ["servo_cadera"]["y0"] - pi_["y1"])} de la carcasa y el saliente llega a la cara del disco\n'
     f'pasivo, que está {fmtc(sa_["y1"] - PZ["servo_cadera"]["y0"])} mm dentro de la carcasa (POR VERIFICAR en un servo real)', (-4, 22), ha='center')
nota(ax, (4.95, 4.95), '4 × ⌀3,4 avellanado 90° (⌀6,3) en ⌀14 a 45°,\n'
     f'cabeza por la cara de fuera ({fmt(pi_["y0"])});\npaso ⌀6 central para el tornillo del disco', (30, 17), ha='center')
nota(ax, (L1m, 2.0), ins_txt(ins_k) + '\n(rodilla, lado interior)', (-6, 17), ha='center')
nota(ax, (-14, 0), 'R14', (-8, -8), ha='right')
nota(ax, (L1m + 8 * math.cos(math.radians(-40)), 8 * math.sin(math.radians(-40))), 'R8', (6, -6))
marco(ax, (-50, L1m + 24, -30, 36), '9 · Placa interior del muslo, con su saliente sobre el disco pasivo',
      sub=f'cara de fuera ({fmt(pi_["y0"])}) en la cama, realce arriba · la exterior ({fmt(pe_["y0"])}–{fmt(pe_["y1"])}, realce '
          f'{fmt(PZ["muslo_realce_ext"]["y0"])}–{fmt(PZ["muslo_realce_ext"]["y1"])}) es igual sin saliente, con su cara {fmt(pe_["y1"])} en la cama')
espesores(ax, ids, extra=[f'travesaño {fmt(PZ["muslo_travesano"]["y0"])}–{fmt(PZ["muslo_travesano"]["y1"])} (unión a las placas por decidir)'],
          ancho=200)

# ---------------------------------------------------------------------------------------- 10. pila del muslo en la cadera
ax = fig.add_subplot(gs[3, 2])
sc_, dc_ = PZ['servo_cadera'], PZ['disco_cadera']
r_disco = dc_['contorno'][0]['circulos'][0][2]
ax.add_patch(Rectangle((sc_['y0'], -16), sc_['y1'] - sc_['y0'], 32, fc='#e9e8e2', ec=GRIS, lw=0.8, ls='--'))
ax.add_patch(Rectangle((dc_['y0'], -r_disco), dc_['y1'] - dc_['y0'], 2 * r_disco, fc='#d9c7a8', ec=GRIS, lw=0.7))
y_cara_pas = sa_['y1']
ax.add_patch(Rectangle((sc_['y0'], -r_disco - 0.3), y_cara_pas - sc_['y0'], 2 * r_disco + 0.6, fc='white', ec=GRIS, lw=0.6, ls=':'))
ax.add_patch(Rectangle((y_cara_pas, -r_disco), 1.6, 2 * r_disco, fc='#d9c7a8', ec=GRIS, lw=0.7))
for p_, r_ in ((pi_, 14.0), (pe_, 14.0), (sa_, R_sal)):
    ax.add_patch(Rectangle((p_['y0'], -r_), p_['y1'] - p_['y0'], 2 * r_, fc=RAMPA[3], ec='#1d3557', lw=0.7, alpha=0.92))
ax.plot([60, 112], [0, 0], color=TINTA2, lw=0.5, ls='-.')
cota(ax, (pi_['y1'], 15.5), (sc_['y0'], 15.5), 2.5, fmtc(sc_['y0'] - pi_['y1']), fs=6.5)
cota(ax, (sa_['y0'], -R_sal - 1), (sa_['y1'], -R_sal - 1), -2.5, fmtc(sa_['y1'] - sa_['y0']), fs=6.5)
cota(ax, (pi_['y0'], -15.5), (pi_['y1'], -15.5), -2.5, fmtc(pi_['y1'] - pi_['y0']), fs=6.5)
nota(ax, (sc_['y0'] + 0.3, 12), f'carcasa del servo de cadera (y {fmt(sc_["y0"])})', (10, 6))
nota(ax, (y_cara_pas + 0.4, -6), f'cara del disco pasivo (y {fmt(y_cara_pas, 2)}),\n{fmtc(y_cara_pas - sc_["y0"])} dentro de la carcasa', (14, -10))
nota(ax, ((dc_['y0'] + dc_['y1']) / 2, r_disco - 1), 'disco motriz', (-4, 8), ha='center')
nota(ax, ((pe_['y0'] + pe_['y1']) / 2, 13), 'placa exterior', (4, 6), ha='center')
nota(ax, ((pi_['y0'] + pi_['y1']) / 2, -13), 'placa interior', (-2, -6), ha='center')
ax.set_xlim(58, 113)
ax.set_ylim(-24, 24)
ax.set_aspect('equal')
ax.set_xticks([60, 65, 70, 85, 100, 105, 110])
ax.xaxis.set_major_formatter(FuncFormatter(lambda v, _: fmt(v, 0)))
ax.tick_params(labelsize=6.5, colors=TINTA2)
ax.set_yticks([])
ax.set_xlabel('y, hacia fuera (mm)', fontsize=7.5, color=TINTA2)
for sp in ax.spines.values():
    sp.set_color('#c3c2b7')
ax.set_title('10 · Muslo en la cadera, vista de frente (y, z_r)\nla placa interior ya no toca la carcasa: apoya en el disco con el saliente',
             fontsize=9.5, color=TINTA, loc='left')

ruta = os.path.join(AQUI, 'fig', 'mecanismo_d_piezas.png')
fig.savefig(ruta, dpi=110)
print(ruta)
