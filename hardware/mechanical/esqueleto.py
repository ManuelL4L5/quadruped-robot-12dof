# -*- coding: utf-8 -*-
"""Esqueleto del cuadrupedo: cotas, comprobacion de pares con el ST3215 y figuras.

Convenciones: X adelante, Y izquierda, Z arriba. La pata se analiza en el plano sagital con el
eje de cadera (pitch) en el origen; q1 se mide desde la vertical (positivo adelante) y q2 es el
angulo de la rodilla relativo al muslo. Regla de par del documento v1:
    tau = J^T F,  con F vertical:  tau_cadera = Fz * x_pie,  tau_rodilla = Fz * (x_pie - x_rodilla)
"""
import json
import math
import os

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.patches import Circle, Rectangle
import numpy as np

AQUI = os.path.dirname(os.path.abspath(__file__))
FIG = os.path.join(AQUI, 'fig')
os.makedirs(FIG, exist_ok=True)
plt.rcParams.update({'font.size': 9, 'font.family': 'DejaVu Sans'})
AZUL, NARANJA, GRIS, VERDE, ROJO = '#2f5f9e', '#d9822b', '#7a7a7a', '#3f8f4f', '#c05050'

# ------------------------------------------------------------------ parametros de diseno (mm, kg)
P = dict(
    masa=3.0,                # masa objetivo del robot (kg)
    L1=90.0,                 # muslo: eje de cadera -> eje de rodilla (80 hasta el 2026-10-09)
    L2=95.0,                 # tibia: eje de rodilla -> centro del pie (85 hasta el 2026-10-09)
    r_pie=13.0,              # radio de la cupula de TPU (diametro 26, como SmallDog)
    frac_h=0.78,             # altura de cadera de pie, como fraccion de L1 + L2
    zancada=100.0,           # recorrido del pie en apoyo (S), centrado bajo la cadera
    alza=35.0,               # elevacion del pie en el vuelo
    D_x=200.0,               # distancia entre ejes de cadera delantero y trasero
    w_r=45.0,                # medio ancho del cuerpo en los ejes de abduccion
    w_l=40.0,                # desplazamiento lateral del plano de la pata respecto al eje de abduccion
    d_z=30.0,                # eje de cadera (pitch) por debajo del eje de abduccion
    # servo ST3215 (medido por SmallDog sobre el STEP de Feetech)
    servo_L=45.22, servo_W=24.72, servo_H=35.00, servo_eje=10.11,   # eje a 10.11 del extremo de salida
    hub_D=19.2, hub_mas=20.30, hub_menos=16.95,                     # discos: caras a +20.30 / -16.95 del plano medio
    par_bloqueo=2.94,        # 30 kgf.cm a 12 V (hoja de datos)
    par_consistente=1.5,     # limite medido en banco (documento v2)
)
G = 9.81


# ------------------------------------------------------------------ cinematica y pares
def ik(x, z, L1, L2):
    """Angulos (q1, q2) para el pie en (x, z) con la rodilla hacia atras."""
    d2 = x * x + z * z
    c2 = (d2 - L1 * L1 - L2 * L2) / (2 * L1 * L2)
    q2 = math.acos(max(-1.0, min(1.0, c2)))
    q1 = math.atan2(x, -z) - math.atan2(L2 * math.sin(q2), L1 + L2 * math.cos(q2))
    return q1, q2


def fk(q1, q2, L1, L2):
    xk, zk = L1 * math.sin(q1), -L1 * math.cos(q1)
    xp, zp = xk + L2 * math.sin(q1 + q2), zk - L2 * math.cos(q1 + q2)
    return (xk, zk), (xp, zp)


def pares(x, z, L1, L2, Fz):
    """tau = J^T F con F = (0, Fz): regla de oro del documento."""
    q1, q2 = ik(x, z, L1, L2)
    (xk, _), _ = fk(q1, q2, L1, L2)
    return Fz * x / 1000.0, Fz * (x - xk) / 1000.0, q1, q2, xk


def evaluar(L1, L2, frac_h, masa, zancada, alza):
    Fz = 0.5 * masa * G
    h = frac_h * (L1 + L2)
    th, tk, q1, q2, xk = pares(0.0, -h, L1, L2, Fz)
    res = dict(h=h, x_rodilla=xk, q1_pie=math.degrees(q1), q2_pie=math.degrees(q2), tau_rodilla_pie=tk)
    # apoyo: pie de -S/2 a +S/2 a altura constante
    xs = np.linspace(-zancada / 2, zancada / 2, 101)
    apoyo = [pares(x, -h, L1, L2, Fz) for x in xs]
    res['tau_cadera_max'] = max(abs(a[0]) for a in apoyo)
    res['tau_rodilla_max'] = max(abs(a[1]) for a in apoyo)
    q2s = [math.degrees(a[3]) for a in apoyo]
    q1s = [math.degrees(a[2]) for a in apoyo]
    # vuelo: de +S/2 a -S/2 con elevacion senoidal
    ts = np.linspace(0, 1, 101)
    vuelo = [ik(zancada / 2 - zancada * t, -h + alza * math.sin(math.pi * t), L1, L2) for t in ts]
    q2s += [math.degrees(v[1]) for v in vuelo]
    q1s += [math.degrees(v[0]) for v in vuelo]
    res['q1_min'], res['q1_max'] = min(q1s), max(q1s)
    res['q2_min'], res['q2_max'] = min(q2s), max(q2s)
    res['extension_max'] = math.hypot(zancada / 2, h) / (L1 + L2)
    return res


# ------------------------------------------------------------------ barridos para elegir
print(f"Carga por pata Fz = 0.5 m g = {0.5 * P['masa'] * G:.1f} N (m = {P['masa']} kg)")
print(f"\nBarrido de longitud (L1 = L, L2 = L + 5, altura {100 * P['frac_h']:.0f} %, zancada {P['zancada']:.0f}):")
print('   L    h    x_rod  tau_rod(pie)  %bloq  tau_rod(max)  tau_cad(max)  q2 de pie  rango q2')
for L in (70, 75, 80, 85, 90, 100, 120):
    r = evaluar(L, L + 5, P['frac_h'], P['masa'], P['zancada'], P['alza'])
    print(f"  {L:3.0f}  {r['h']:5.1f}  {r['x_rodilla']:6.1f}   {r['tau_rodilla_pie']:5.2f}       "
          f"{100 * r['tau_rodilla_pie'] / P['par_bloqueo']:4.0f}    {r['tau_rodilla_max']:5.2f}         "
          f"{r['tau_cadera_max']:5.2f}        {r['q2_pie']:5.1f}    {r['q2_min']:5.1f}..{r['q2_max']:5.1f}")
print(f"\nBarrido de postura (L1 = {P['L1']}, L2 = {P['L2']}):")
print('   h/L    h    tau_rod(pie)  %bloq  tau_rod(max)  q2 de pie  extension max en apoyo')
for f in (0.65, 0.70, 0.75, 0.78, 0.82, 0.86):
    r = evaluar(P['L1'], P['L2'], f, P['masa'], P['zancada'], P['alza'])
    print(f"  {f:4.2f}  {r['h']:5.1f}    {r['tau_rodilla_pie']:5.2f}       {100 * r['tau_rodilla_pie'] / P['par_bloqueo']:4.0f}"
          f"    {r['tau_rodilla_max']:5.2f}        {r['q2_pie']:5.1f}       {100 * r['extension_max']:4.0f} %")
print(f"\nMasa (L1 = {P['L1']:.0f}, L2 = {P['L2']:.0f}, {100 * P['frac_h']:.0f} %):")
for masa in (2.0, 2.5, 3.0, 3.5):
    r = evaluar(P['L1'], P['L2'], P['frac_h'], masa, P['zancada'], P['alza'])
    print(f"  {masa:.1f} kg: rodilla de pie {r['tau_rodilla_pie']:.2f} N.m ({100 * r['tau_rodilla_pie'] / P['par_bloqueo']:.0f} % bloqueo), "
          f"maximo en apoyo {r['tau_rodilla_max']:.2f} N.m ({100 * r['tau_rodilla_max'] / P['par_consistente']:.0f} % del consistente)")

# ------------------------------------------------------------------ diseno elegido
R = evaluar(P['L1'], P['L2'], P['frac_h'], P['masa'], P['zancada'], P['alza'])
Fz = 0.5 * P['masa'] * G
h = R['h']
print('\n=== DISENO ELEGIDO ===')
print(json.dumps({k: (round(v, 2) if isinstance(v, float) else v) for k, v in {**P, **R}.items()}, indent=1, ensure_ascii=False))
with open(os.path.join(AQUI, 'esqueleto_params.json'), 'w', encoding='utf-8') as f:
    json.dump({'parametros': P, 'resultados': {k: round(v, 3) for k, v in R.items()}}, f, indent=1, ensure_ascii=False)

# ------------------------------------------------------------------ figura 1: plano sagital
def dibujar_pata(ax, x, z, estilo, color, ancho=1.6, etiqueta=None):
    q1, q2 = ik(x, z, P['L1'], P['L2'])
    (xk, zk), (xp, zp) = fk(q1, q2, P['L1'], P['L2'])
    ax.plot([0, xk, xp], [0, zk, zp], estilo, color=color, lw=ancho, label=etiqueta, solid_capstyle='round')
    ax.add_patch(Circle((xp, zp), P['r_pie'], fill=False, ec=color, lw=1, ls=estilo if estilo != '-' else '-'))
    return q1, q2, (xk, zk), (xp, zp)


def caja_servo(ax, eje_xz, direccion_deg, color, alpha=0.35):
    """Rectangulo del ST3215 visto de lado: eje en eje_xz, cuerpo (45.22) extendido en 'direccion'."""
    L, W, e = P['servo_L'], P['servo_W'], P['servo_eje']
    a = math.radians(direccion_deg)
    u = np.array([math.cos(a), math.sin(a)])       # a lo largo del cuerpo (desde el eje hacia el fondo)
    v = np.array([-u[1], u[0]])                    # a lo ancho
    o = np.array(eje_xz)
    esquinas = [o - e * u - W / 2 * v, o + (L - e) * u - W / 2 * v, o + (L - e) * u + W / 2 * v, o - e * u + W / 2 * v]
    ax.add_patch(plt.Polygon(esquinas, closed=True, fc=color, ec=color, alpha=alpha, lw=1))
    ax.add_patch(Circle(eje_xz, P['hub_D'] / 2, fill=False, ec=color, lw=1.2))


fig, ax = plt.subplots(figsize=(7.4, 7.0))
S = P['zancada']
# poses
q1s, q2s, rod_s, pie_s = dibujar_pata(ax, 0, -h, '-', AZUL, 2.6, 'de pie (pie bajo la cadera)')
dibujar_pata(ax, +S / 2, -h, '--', GRIS, 1.4, f'extremos del apoyo (±{S / 2:.0f} mm)')
dibujar_pata(ax, -S / 2, -h, '--', GRIS, 1.4)
dibujar_pata(ax, 0, -h + P['alza'], ':', VERDE, 1.6, f'vuelo, pie a {P["alza"]:.0f} mm')
# servos en la pose de pie: cadera (cuerpo hacia arriba), rodilla (cuerpo hacia la cadera, sobre el muslo)
caja_servo(ax, (0, 0), 90, NARANJA)
caja_servo(ax, rod_s, math.degrees(math.atan2(-rod_s[1], -rod_s[0])), NARANJA)   # cuerpo rodilla -> cadera
# eje de abduccion (30 mm arriba, 40 mm hacia dentro: fuera del plano)
ax.plot(0, P['d_z'], 'o', color=ROJO, ms=6)
ax.annotate(f"eje de abducción\n(+{P['d_z']:.0f} mm, {P['w_l']:.0f} mm hacia dentro)", (0, P['d_z']), (30, P['d_z'] - 2),
            fontsize=7.5, color=ROJO, va='center', arrowprops=dict(arrowstyle='->', color=ROJO, lw=0.8))
ax.plot(0, 0, 'o', color='k', ms=5)
ax.text(16, -4, 'eje de cadera (pitch)', fontsize=7.5)
ax.plot(*rod_s, 'o', color='k', ms=5)
ax.text(rod_s[0] - 46, rod_s[1] + 2, 'eje de rodilla', fontsize=7.5)
# suelo
ax.axhline(-h - P['r_pie'], color='k', lw=1)
ax.fill_between([-110, 110], -h - P['r_pie'] - 12, -h - P['r_pie'], color='#e8e8e8')
# cotas
def cota(ax, p, q, texto, desplaz=(0, 0), color='k'):
    p, q = np.array(p), np.array(q)
    ax.annotate('', xy=q, xytext=p, arrowprops=dict(arrowstyle='<->', color=color, lw=0.9, shrinkA=0, shrinkB=0))
    m_ = (p + q) / 2 + np.array(desplaz)
    ax.text(m_[0], m_[1], texto, fontsize=8, color=color, ha='center', va='center',
            bbox=dict(fc='white', ec='none', pad=1))
cota(ax, (0, 0), rod_s, f"L1 = {P['L1']:.0f}", (14, 6), AZUL)
cota(ax, rod_s, pie_s, f"L2 = {P['L2']:.0f}", (16, 0), AZUL)
cota(ax, (-108, 0), (-108, -h), f'h = {h:.0f}', (-14, 0))
cota(ax, (rod_s[0], -h - 21), (0, -h - 21), f'{-rod_s[0]:.0f}', (0, -7))
cota(ax, (-S / 2, 52), (S / 2, 52), f'zancada S = {S:.0f}', (0, 7))
ax.text(rod_s[0] + 6, rod_s[1] + 10, f"rodilla {R['q2_pie']:.0f}°", fontsize=8, color=AZUL)
ax.text(70, -h - 26, f"Fz = {Fz:.1f} N\n(0,5·m·g, m = {P['masa']:.0f} kg)", fontsize=7.5, ha='center', color=GRIS)
ax.set_xlim(-135, 115)
ax.set_ylim(-h - 34, 68)
ax.set_aspect('equal')
ax.set_xlabel('x, adelante (mm)')
ax.set_ylabel('z (mm)')
ax.set_title('Plano sagital de la pata: ejes, poses y servos ST3215 (naranja)', fontsize=10)
ax.legend(loc='upper left', fontsize=7.5)
ax.grid(alpha=0.25)
fig.tight_layout()
fig.savefig(os.path.join(FIG, 'sagital.png'), dpi=200)
plt.close(fig)

# ------------------------------------------------------------------ figura 2: frente y planta
fig, (a1, a2) = plt.subplots(1, 2, figsize=(11, 5.4), gridspec_kw=dict(width_ratios=(1, 1.35)))
wr, wl, dz = P['w_r'], P['w_l'], P['d_z']
# frente (vista desde delante: Y horizontal, Z vertical), solo el lado izquierdo + eje de simetria
a1.axvline(0, color=GRIS, lw=0.8, ls='-.')
a1.add_patch(Rectangle((-wr - 12, -12), 2 * wr + 24, 55, fc='#eef2f7', ec=GRIS, lw=1))
a1.text(0, 35, 'cuerpo (ancho orientativo)', ha='center', fontsize=7.5, color=GRIS)
for s in (+1, -1):
    y_r, y_p = s * wr, s * (wr + wl)
    # servo de abduccion: eje a lo largo de X (punto), cuerpo hacia dentro
    a1.add_patch(Rectangle((min(y_r, y_r - s * P['servo_L'] + s * P['servo_eje']), -P['servo_W'] / 2) if s > 0 else (y_r - P['servo_eje'], -P['servo_W'] / 2),
                           P['servo_L'], P['servo_W'], fc=NARANJA, alpha=0.35, ec=NARANJA))
    a1.plot(y_r, 0, 'o', color=ROJO, ms=6)
    # horquilla de cadera: del eje de abduccion al eje de cadera
    a1.plot([y_r, y_p], [0, -dz], color=GRIS, lw=6, alpha=0.5, solid_capstyle='round')
    # servo de cadera (pitch): eje a lo largo de Y, cuerpo hacia arriba
    a1.add_patch(Rectangle((y_p - P['servo_H'] / 2, -dz - P['servo_eje']), P['servo_H'], P['servo_L'], fc=NARANJA, alpha=0.35, ec=NARANJA))
    a1.plot([y_p - P['hub_menos'], y_p + P['hub_mas']] if s > 0 else [y_p - P['hub_mas'], y_p + P['hub_menos']], [-dz, -dz], color='k', lw=2)
    a1.plot(y_p, -dz, 'o', color='k', ms=5)
    # pata (de pie, proyectada): muslo y tibia en el plano y = y_p
    a1.plot([y_p, y_p], [-dz, -dz - h], color=AZUL, lw=3)
    a1.add_patch(Circle((y_p, -dz - h), P['r_pie'], fill=False, ec=AZUL))
a1.axhline(-dz - h - P['r_pie'], color='k', lw=1)
cota(a1, (0, 20), (wr, 20), f'w_r = {wr:.0f}', (0, 6))
cota(a1, (wr, -dz - 20), (wr + wl, -dz - 20), f'w_l = {wl:.0f}', (0, -7))
cota(a1, (-wr - wl - 25, 0), (-wr - wl - 25, -dz), f'd_z = {dz:.0f}', (-10, 0))
a1.text(wr + wl, -dz - h - 30, f'plano de la pata\ny = ±{wr + wl:.0f}', ha='center', fontsize=7.5, color=AZUL)
a1.set_aspect('equal')
a1.set_xlim(-wr - wl - 50, wr + wl + 50)
a1.set_ylim(-dz - h - 40, 60)
a1.set_xlabel('y (mm)')
a1.set_ylabel('z (mm)')
a1.set_title('Vista frontal: abducción, cadera y plano de la pata', fontsize=10)
a1.grid(alpha=0.25)
# planta
Dx = P['D_x']
a2.add_patch(Rectangle((-Dx / 2 - 25, -wr - 12), Dx + 50, 2 * wr + 24, fc='#eef2f7', ec=GRIS, lw=1))
for sx in (+1, -1):
    for sy in (+1, -1):
        x_h, y_r, y_p = sx * Dx / 2, sy * wr, sy * (wr + wl)
        # servo de abduccion: eje a lo largo de X en (x_h, y_r), tumbado; cuerpo hacia el centro (en Y), salida hacia fuera
        y0 = min(y_r + sy * P['servo_eje'], y_r - sy * (P['servo_L'] - P['servo_eje']))
        a2.add_patch(Rectangle((x_h - P['servo_H'] / 2, y0), P['servo_H'], P['servo_L'], fc=NARANJA, alpha=0.35, ec=NARANJA))
        a2.plot([x_h - P['hub_menos'], x_h + P['hub_mas']], [y_r, y_r], color='k', lw=2)
        a2.plot(x_h, y_r, 'o', color=ROJO, ms=5)
        a2.plot([x_h, x_h], [y_r, y_p], color=GRIS, lw=6, alpha=0.5, solid_capstyle='round')
        a2.plot(x_h, y_p, 'o', color='k', ms=5)
        # pie de pie y extremos de zancada
        a2.add_patch(Circle((x_h, y_p), P['r_pie'], fc=AZUL, alpha=0.5, ec=AZUL))
        a2.plot([x_h - S / 2, x_h + S / 2], [y_p, y_p], color=AZUL, lw=1, ls='--')
        a2.add_patch(Circle((x_h - S / 2, y_p), P['r_pie'], fill=False, ec=GRIS, ls='--'))
        a2.add_patch(Circle((x_h + S / 2, y_p), P['r_pie'], fill=False, ec=GRIS, ls='--'))
# bateria y Pi como cajas orientativas
a2.add_patch(Rectangle((-52, -17), 105, 34, fc='#dfe8d8', ec=VERDE, lw=1))
a2.text(0, 0, 'batería 3S 2200\n105 × 34', ha='center', va='center', fontsize=7, color=VERDE)
cota(a2, (-Dx / 2, wr + wl + 34), (Dx / 2, wr + wl + 34), f'D_x = {Dx:.0f}', (0, 9))
a2.text(0, -wr - wl - 42, f'huella de pie: {Dx:.0f} × {2 * (wr + wl):.0f} mm · pies vecinos a {Dx - S:.0f} mm en la zancada máxima',
        ha='center', fontsize=7.5, color=GRIS)
a2.set_aspect('equal')
a2.set_xlim(-Dx / 2 - 75, Dx / 2 + 75)
a2.set_ylim(-wr - wl - 55, wr + wl + 55)
a2.set_xlabel('x, adelante (mm)')
a2.set_ylabel('y (mm)')
a2.set_title('Planta: ejes de abducción (rojo), de cadera (negro) y pies', fontsize=10)
a2.grid(alpha=0.25)
fig.tight_layout()
fig.savefig(os.path.join(FIG, 'frente_planta.png'), dpi=200)
plt.close(fig)

# ------------------------------------------------------------------ figura 3: pares
fig, (b1, b2) = plt.subplots(1, 2, figsize=(11, 3.9))
xs = np.linspace(-S / 2, S / 2, 201)
tc = [pares(x, -h, P['L1'], P['L2'], Fz)[0] for x in xs]
tk = [pares(x, -h, P['L1'], P['L2'], Fz)[1] for x in xs]
b1.plot(xs, np.abs(tc), color=NARANJA, lw=1.8, label='cadera |τ|')
b1.plot(xs, np.abs(tk), color=AZUL, lw=1.8, label='rodilla |τ|')
for val, txt, col in ((P['par_consistente'], 'límite consistente medido 1,5 N·m', ROJO),
                      (0.3 * P['par_bloqueo'], '30 % del bloqueo (regla v2)', GRIS),
                      (0.2 * P['par_bloqueo'], '20 % del bloqueo', GRIS)):
    b1.axhline(val, color=col, lw=0.9, ls='--')
    b1.text(-S / 2 + 2, val + 0.03, txt, fontsize=7, color=col)
b1.set_xlabel('posición del pie en el apoyo, x (mm)')
b1.set_ylabel('par (N·m)')
b1.set_title(f"Pares en apoyo, m = {P['masa']:.0f} kg, L1/L2 = {P['L1']:.0f}/{P['L2']:.0f}, h = {h:.0f} mm", fontsize=9.5)
b1.set_ylim(0, 1.8)
b1.legend(fontsize=8, loc='upper right')
b1.grid(alpha=0.3)
Ls = np.arange(65, 126, 1)
for masa, col in ((2.5, VERDE), (3.0, AZUL), (3.5, ROJO)):
    b2.plot(Ls, [evaluar(L, L + 5, P['frac_h'], masa, S, P['alza'])['tau_rodilla_pie'] for L in Ls], color=col, lw=1.8, label=f'{masa} kg, de pie')
    b2.plot(Ls, [evaluar(L, L + 5, P['frac_h'], masa, S, P['alza'])['tau_rodilla_max'] for L in Ls], color=col, lw=1.2, ls='--', label=f'{masa} kg, máximo en apoyo')
b2.axhline(P['par_consistente'], color=ROJO, lw=0.9, ls='--')
b2.axhline(0.3 * P['par_bloqueo'], color=GRIS, lw=0.9, ls='--')
b2.axvline(P['L1'], color='k', lw=0.8, ls=':')
b2.text(P['L1'] + 1, 0.05, f"L1 = {P['L1']:.0f} elegido", fontsize=7.5)
b2.set_xlabel(f"longitud del muslo L1 (mm), tibia = L1 + 5, altura {100 * P['frac_h']:.0f} %")
b2.set_ylabel('par de rodilla (N·m)')
b2.set_title('Cuánto cuesta alargar la pata', fontsize=9.5)
b2.set_ylim(0, 2.2)
b2.legend(fontsize=7, ncol=2, loc='upper left')
b2.grid(alpha=0.3)
fig.tight_layout()
fig.savefig(os.path.join(FIG, 'pares.png'), dpi=200)
plt.close(fig)
print('figuras en', FIG)
