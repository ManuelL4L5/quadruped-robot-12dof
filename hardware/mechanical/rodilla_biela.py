# -*- coding: utf-8 -*-
"""Opciones de rodilla accionada desde la cadera frente al diseño actual.

Compara cuatro variantes con las marchas de marchas/ajuste_marchas.py (patas 90/95; trote y paso estático escalados
por K = (L1 + L2) / 165, como mecanica/largo_90_95.py):
  A. actual: servo de rodilla sobre el muslo, con el eje en la rodilla (como SmallDog);
  B. intermedia: el servo sigue en el muslo, junto a la cadera, y mueve la rodilla con una biela corta;
  C. la del profesor: servo de rodilla en la cadera, coaxial con el de cadera, y biela a lo largo del muslo;
  D. C con el servo echado sobre el de cadera: un primer paralelogramo (biela corta vertical) lleva su giro
     a un balancín doble en el eje de cadera, y de ahí la biela larga a la rodilla, como en C.
Calcula la inercia de la pata respecto a la cadera y a la abducción, el cabeceo que el balanceo de las
patas devuelve al cuerpo, las fuerzas en las bielas, los ángulos de transmisión, el ancho, el límite de
abducción contra la tapa y la fricción de las articulaciones nuevas.
Las masas de lo impreso, las bielas y los soportes son supuestas (no medidas); el servo pesa 55 g. Las de muslo, tibia
y biela larga se supusieron para 80/85 y se escalan por largo.
"""
import math
import os
import sys

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.patches import Circle, Polygon, Rectangle
import numpy as np

AQUI = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(os.path.dirname(AQUI), 'marchas'))
from ajuste_marchas import LEGS, Marcha, ik2, ik3, minjerk, reparto, rotz  # noqa: E402

plt.rcParams.update({'font.size': 8.5, 'font.family': 'DejaVu Sans'})
AZUL, NARANJA, GRIS, VERDE, ROJO, VIOLETA = '#2f5f9e', '#d9822b', '#7a7a7a', '#3f8f4f', '#c05050', '#6f5cc2'
G = 9.81
L1, L2, FRAC_H = 90.0, 95.0, 0.78   # pata alargada en el CAD (2026-10-09; antes 80/85)
K = (L1 + L2) / 165                  # escala de las marchas de ajuste_marchas.py, pensadas para 80/85
MASA_ROBOT = 2.5                     # kg: lo esperable construido (documento del esqueleto)

# masas (kg). Servo: hoja de datos (55 g). Lo demás: supuesto (30 g de muslo y 25 g de tibia con 80/85, escalados por largo).
M_MUSLO, M_TIBIA, M_PIE, M_SERVO = 0.030 * L1 / 80, 0.025 * L2 / 85, 0.005, 0.055
I_SERVO = M_SERVO * (0.04522 ** 2 + 0.02472 ** 2) / 12          # caja de 45,22 × 24,72 en torno a su centro
M_BIELA, M_BALANCIN, M_MANIVELA, M_EJE_RODILLA = 0.005, 0.003, 0.004, 0.004
M_BIELA_LARGA = M_BIELA * L1 / 80    # biela larga de C y D (largo L1); la de B y la corta de D se quedan en 5 g
M_BALANCIN_DOBLE, M_SOPORTE, M_HORQ_ABD = 0.006, 0.015, 0.020
RC = 18.0                            # radio de manivelas y balancines (mm)
PHI = -11.5                          # desfase del balancín respecto a la tibia (°)
S_B = 55.0                           # B: eje del servo a 55 mm de la cadera (a 50 roza el servo de cadera)
D_EJE_CENTRO = 45.22 / 2 - 10.11     # 12,5 mm del eje de salida al centro de la caja
Z_K = 20.47 + 30.0                   # D: eje del servo de rodilla 50,47 mm por encima del eje de cadera

# pila a lo largo del eje de cadera (y hacia fuera, desde el centro del robot), mm
Y_PATA, CARA_MOT, CARA_PAS, PARED = 85.0, 20.30, 16.95, 4.0
Y_HOY = Y_PATA + CARA_MOT + PARED                  # placa exterior del muslo: 109,3
Y_MED_C = Y_HOY + 1.0 + 4.0 + CARA_MOT             # C: manivela de 4 mm y servo con el disco hacia dentro
Y_C = Y_MED_C + 17.5 + 3.0                         # pared exterior del soporte de C
Y_MED_D = Y_HOY + 5.0 - CARA_MOT                   # D: disco motriz a 114,3, hacia fuera
Y_D = 122.3                                        # placa exterior que sostiene el balancín doble

VARIANTES = {'A': ('A · actual (servo en la rodilla)', ROJO),
             'B': ('B · servo en el muslo junto a la cadera', NARANJA),
             'C': ('C · servo coaxial en la cadera', VERDE),
             'D': ('D · servo echado sobre el de cadera', VIOLETA)}


def fmt(x, d=1):
    return f'{x:.{d}f}'.replace('.', ',')


def piezas(q1, q2, var, beta=0.0):
    """(masa kg, x mm, z mm, I propia kg·m², ángulo rad) de lo que gira con la pata respecto al eje de cadera."""
    t12 = q1 + q2
    kx, kz = L1 * np.sin(q1), -L1 * np.cos(q1)
    fx, fz = kx + L2 * np.sin(t12), kz - L2 * np.cos(t12)
    p = [(M_MUSLO, L1 / 2 * np.sin(q1), -L1 / 2 * np.cos(q1), M_MUSLO * (L1 / 1000) ** 2 / 12, q1),
         (M_TIBIA, kx + L2 / 2 * np.sin(t12), kz - L2 / 2 * np.cos(t12), M_TIBIA * (L2 / 1000) ** 2 / 12, t12),
         (M_PIE, fx, fz, 0.0, t12)]
    ac = t12 + math.radians(PHI)                   # manivela y balancín, paralelos
    cx, cz = RC * np.sin(ac), -RC * np.cos(ac)
    if var == 'A':
        r = L1 - D_EJE_CENTRO
        p.append((M_SERVO, r * np.sin(q1), -r * np.cos(q1), I_SERVO, q1))
    elif var == 'B':
        r = S_B - D_EJE_CENTRO
        sx, sz = S_B * np.sin(q1), -S_B * np.cos(q1)
        p += [(M_SERVO, r * np.sin(q1), -r * np.cos(q1), I_SERVO, q1),
              (M_MANIVELA, sx + cx / 2, sz + cz / 2, 0.0, ac),
              (M_BIELA, (sx + kx) / 2 + cx, (sz + kz) / 2 + cz, M_BIELA * ((L1 - S_B) / 1000) ** 2 / 12, q1),
              (M_BALANCIN, kx + cx, kz + cz, 0.0, t12),
              (M_EJE_RODILLA, kx, kz, 0.0, t12)]
    else:                                          # C y D: el servo ya no gira con la pata
        p += [(M_MANIVELA if var == 'C' else M_BALANCIN_DOBLE, cx / 2, cz / 2, 0.0, ac),
              (M_BIELA_LARGA, kx / 2 + cx, kz / 2 + cz, M_BIELA_LARGA * (L1 / 1000) ** 2 / 12, q1),
              (M_BALANCIN, kx + cx, kz + cz, 0.0, t12),
              (M_EJE_RODILLA, kx, kz, 0.0, t12)]
        if var == 'D':                             # primer paralelogramo: biela corta vertical y manivela del servo
            a1 = ac + beta
            ux, uz = RC * np.sin(a1), -RC * np.cos(a1)
            p += [(M_BIELA, ux, uz + Z_K / 2, M_BIELA * (Z_K / 1000) ** 2 / 12, 0.0 * a1),
                  (M_MANIVELA, ux / 2, Z_K + uz / 2, 0.0, a1)]
    return p


def inercia(q1, q2, var):
    """Inercia de la pata rígida respecto al eje de cadera (kg·m²)."""
    return sum(m * ((x / 1000) ** 2 + (z / 1000) ** 2) + I for m, x, z, I, _ in piezas(q1, q2, var))


def momento_angular(t, q1, q2, var, beta=0.0):
    """H de una pata respecto a su eje de cadera (kg·m²/s), positivo hacia delante."""
    H = np.zeros_like(t)
    for m, x, z, I, ang in piezas(q1, q2, var, beta):
        H += m * (x * np.gradient(z, t) - z * np.gradient(x, t)) * 1e-6 + I * np.gradient(ang, t)
    return H


def muestrear(m, T, ciclos=3, dt=1 / 1000):
    """Ángulos de las 4 patas y par estático de rodilla de cada pata apoyada."""
    ts = np.arange(0, ciclos * T, dt)
    Q = np.zeros((len(ts), 4, 2))
    tau = np.zeros((len(ts), 4))
    for j, t in enumerate(ts):
        b, yaw = m.cuerpo(t)
        R = rotz(yaw)
        apoyos = []
        for i, (sx, sy, _) in enumerate(LEGS):
            pw, c = m.pie(i, t)
            _, q1, q2, xk, xs = ik3(R.T @ (pw - b), sx, sy, L1, L2)
            Q[j, i] = (q1, q2)
            if c:
                apoyos.append((i, pw, xs - xk))
        fz = reparto(b[:2], [a[1][:2] for a in apoyos], MASA_ROBOT)
        for (i, _, brazo), f in zip(apoyos, fz):
            tau[j, i] = f * brazo / 1000
    return ts, Q, tau


def trote():
    T = 0.95
    m = Marcha(L1, L2, T, {'LF': (0, T / 2), 'RH': (0, T / 2), 'RF': (T / 2, T / 2), 'LH': (T / 2, T / 2)},
               v=(160.0 * K, 0), alza=25.0 * K)
    return (*muestrear(m, T), T)


def paso_estatico(Tsw=0.6, Tsh=0.5, A=22.0, alza=20.0 * K, S=100.0 * K):
    """El paso estático de ajuste_marchas.py: balanceo a la derecha, LH, LF, balanceo a la izquierda, RH, RF.

    Zancada y alza escaladas por K; el balanceo lateral A, no (como largo_90_95.py)."""
    T = 4 * Tsw + 2 * Tsh
    vu, t = {}, Tsh
    vu['LH'] = (t, Tsw); t += Tsw
    vu['LF'] = (t, Tsw); t += Tsw
    t += Tsh
    vu['RH'] = (t, Tsw); t += Tsw
    vu['RF'] = (t, Tsw)

    def bal(tt):
        tc = tt % T
        if tc < Tsh:
            return A - 2 * A * minjerk(tc / Tsh)
        tc -= Tsh
        if tc < 2 * Tsw:
            return -A
        tc -= 2 * Tsw
        if tc < Tsh:
            return -A + 2 * A * minjerk(tc / Tsh)
        return A
    m = Marcha(L1, L2, T, vu, v=(S / (T - Tsw), 0), alza=alza, balanceo=bal)
    ts, Q, _ = muestrear(m, T, ciclos=2, dt=1 / 200)
    return Q


# ------------------------------------------------------------------ cálculo
ts, Q, TAU, T = trote()
uno = (ts >= T) & (ts < 2 * T)                     # un ciclo, descartado el arranque
h = FRAC_H * (L1 + L2)
q1p, q2p = ik2(0.0, -h, L1, L2)
q1e, q2e = ik2(0.0, -0.30 * (L1 + L2), L1, L2)     # echado (solo C y D pueden)

# ángulo de la manivela de la rodilla (desde la vertical hacia abajo) en todo lo que hace la pata
Q_paso = paso_estatico()
theta = np.concatenate([(Q[uno][:, :, 0] + Q[uno][:, :, 1]).ravel(), (Q_paso[:, :, 0] + Q_paso[:, :, 1]).ravel(),
                        np.linspace(q1e + q2e, q1p + q2p, 50)]) + math.radians(PHI)
th_min, th_max = math.degrees(theta.min()), math.degrees(theta.max())
BETA = math.radians(round((90.0 - (th_min + th_max) / 2) / 5) * 5)   # el brazo del primer paralelogramo, a 90° de media

M, pico, dx_eq = {}, {}, {}
for v in VARIANTES:
    H = sum(momento_angular(ts, Q[:, i, 0], Q[:, i, 1], v, BETA) for i in range(4))
    M[v] = np.gradient(H, ts)
    pico[v] = np.abs(M[v][uno]).max()
    dx_eq[v] = 1000 * pico[v] / (MASA_ROBOT * G)
I_pie = {v: inercia(q1p, q2p, v) for v in VARIANTES}

# fuerzas en las bielas: segundo paralelogramo (C y D) y primero (D, biela vertical)
transm2 = np.abs(np.sin(Q[:, :, 1] + math.radians(PHI)))
F2_trote = (np.abs(TAU) / (RC / 1000 * transm2))[uno].max()
tau_e = 0.25 * MASA_ROBOT * G * abs(0.0 - L1 * math.sin(q1e)) / 1000
F2_echado = tau_e / (RC / 1000 * abs(math.sin(q2e + math.radians(PHI))))
th1 = Q[:, :, 0] + Q[:, :, 1] + math.radians(PHI) + BETA
F1_trote = (np.abs(TAU) / (RC / 1000 * np.abs(np.sin(th1))))[uno].max()
F1_echado = tau_e / (RC / 1000 * abs(math.sin(q1e + q2e + math.radians(PHI) + BETA)))
t1_min, t1_max = th_min + math.degrees(BETA), th_max + math.degrees(BETA)
sen1 = min(abs(math.sin(math.radians(a))) for a in np.linspace(t1_min, t1_max, 200))
q2_min = math.degrees(min(Q[uno][:, :, 1].min(), Q_paso[:, :, 1].min()))   # rodilla más abierta: paso estático
q2_max = math.degrees(max(Q[uno][:, :, 1].max(), Q_paso[:, :, 1].max(), q2e))  # más cerrada: echado
sen2 = min(abs(math.sin(math.radians(a + PHI))) for a in np.linspace(q2_min, q2_max, 200))


# inercia respecto al eje de abducción (balanceo lateral), de pie: (masa, y, z) desde el centro del robot y el eje
def piezas_abd(var):
    hz = -30.0
    kx, kz = L1 * math.sin(q1p), hz - L1 * math.cos(q1p)
    t12 = q1p + q2p
    comun = [(M_HORQ_ABD, 58.0, -6.0), (M_SERVO, Y_PATA, hz + D_EJE_CENTRO),
             (M_MUSLO, Y_PATA, hz - L1 / 2 * math.cos(q1p)), (M_TIBIA, Y_PATA, kz - L2 / 2 * math.cos(t12)),
             (M_PIE, Y_PATA, kz - L2 * math.cos(t12))]
    if var == 'A':
        return comun + [(M_SERVO, Y_PATA, hz - (L1 - D_EJE_CENTRO) * math.cos(q1p))]
    if var == 'B':
        return comun + [(M_SERVO, Y_PATA, hz - (S_B - D_EJE_CENTRO) * math.cos(q1p)), (M_BIELA + M_BALANCIN + M_MANIVELA, 112.3, kz + 10)]
    enlace = [(M_BIELA_LARGA, 112.3, (hz + kz) / 2), (M_BALANCIN + M_EJE_RODILLA, 100.0, kz)]
    if var == 'C':
        return comun + enlace + [(M_SERVO, Y_MED_C, hz + D_EJE_CENTRO), (M_SOPORTE, Y_MED_C, hz + 25), (M_MANIVELA, 112.3, hz)]
    return comun + enlace + [(M_SERVO, Y_MED_D, hz + Z_K), (M_SOPORTE, 105.0, hz + 30), (M_BALANCIN_DOBLE, 114.5, hz),
                             (M_BIELA, 116.8, hz + Z_K / 2), (M_MANIVELA, 116.8, hz + Z_K)]


I_abd = {v: sum(m * ((y - 45.0) ** 2 + z ** 2) * 1e-6 for m, y, z in piezas_abd(v)) for v in VARIANTES}
z_servo = {'A': -30 - (L1 - D_EJE_CENTRO) * math.cos(q1p), 'B': -30 - (S_B - D_EJE_CENTRO) * math.cos(q1p),
           'C': -30 + D_EJE_CENTRO, 'D': -30 + Z_K}
sube_cm = {v: 4 * M_SERVO * (z_servo[v] - z_servo['A']) / MASA_ROBOT for v in VARIANTES}


# abducción hacia fuera (lo de arriba gira hacia el cuerpo) hasta tocar la tapa o la cuna (vista de frente, y-z)
MOVIL = {'A': [(67.5, 102.5, -40.11, 5.11)],
         'C': [(67.5, 102.5, -40.11, 5.11), (Y_MED_C - 17.5, Y_MED_C + 17.5, -40.11, 5.11), (63.5, Y_C, 5.11, 9.11), (Y_C - 3, Y_C, -44, 5.11)],
         'D': [(67.5, 102.5, -40.11, 5.11), (Y_MED_D - 17.5, Y_MED_D + 17.5, 8.11, 32.83), (67.5, Y_D, 5.11, 8.11), (Y_D - 3, Y_D, -42, 8.11)]}


def en_cuerpo(y, z):
    falda = 57.5 <= y <= 60 and 26 <= z <= 50
    tapa = y <= 60 and 50 <= z <= 52
    cuna = y <= 58 and -18 <= z <= 26 and math.hypot(y - 45, z) > 27
    return falda or tapa or cuna


def limite_abd(var):
    pts = []
    for y0, y1, z0, z1 in MOVIL[var]:
        for s in np.linspace(0, 1, 30):
            pts += [(y0 + (y1 - y0) * s, z0), (y0 + (y1 - y0) * s, z1), (y0, z0 + (z1 - z0) * s), (y1, z0 + (z1 - z0) * s)]
    for a in np.arange(0, 80.1, 0.5):
        c, s = math.cos(math.radians(a)), math.sin(math.radians(a))
        if any(en_cuerpo(45 + (y - 45) * c - z * s, (y - 45) * s + z * c) for y, z in pts):
            return a
    return None


lim_abd = {v: limite_abd(v) for v in ('A', 'C', 'D')}

# fricción de las articulaciones que añade cada opción, como fracción del par de rodilla (1,0 N·m)
ART = {'C': [('biela, extremo de arriba', F2_trote), ('biela, extremo de abajo', F2_trote), ('eje de rodilla', F2_trote + 15)],
       'D': [('biela, extremo de arriba', F2_trote), ('biela, extremo de abajo', F2_trote), ('eje de rodilla', F2_trote + 15),
             ('balancín doble en la cadera', F1_trote + F2_trote), ('biela corta, arriba', F1_trote), ('biela corta, abajo', F1_trote)]}
TIPOS = {'rodamientos de bolas': (0.0015, 1.5), 'rótulas de plástico': (0.15, 2.4), 'tornillo en agujero impreso': (0.3, 1.5)}
friccion = {v: {k: sum(mu * F * r / 1000 for _, F in ART[v]) for k, (mu, r) in TIPOS.items()} for v in ART}

print(f'Manivela de rodilla (desde abajo): {th_min:.0f}..{th_max:.0f}° · balancín doble de D desfasado {math.degrees(BETA):.0f}°')
print('Inercia de la pata respecto a la cadera (de pie) y a la abducción; cabeceo al trotar; CM:')
for v in VARIANTES:
    print(f'  {v}: cadera {I_pie[v]:.2e} kg·m² ({100 * (I_pie[v] / I_pie["A"] - 1):+.0f} %) · '
          f'abducción {I_abd[v]:.2e} ({100 * (I_abd[v] / I_abd["A"] - 1):+.0f} %) · '
          f'cabeceo {pico[v]:.3f} N·m = {dx_eq[v]:.1f} mm de CM · el CM sube {sube_cm[v]:.1f} mm')
print(f'Biela larga (C y D): trote {F2_trote:.0f} N, echado {F2_echado:.0f} N; q2 {q2_min:.1f}..{q2_max:.1f}°, transmisión mín. sen = {sen2:.2f}')
print(f'Biela corta (D): trote {F1_trote:.0f} N, echado {F1_echado:.0f} N; brazo {t1_min:.0f}..{t1_max:.0f}°, transmisión mín. sen = {sen1:.2f}')
print(f'Ancho por lado: hoy {Y_HOY:.1f} · C {Y_C:.1f} (+{Y_C - Y_HOY:.1f}) · D {Y_D:.1f} (+{Y_D - Y_HOY:.1f}) mm')
print('Abducción hacia fuera hasta tocar la tapa o la cuna: ' + ', '.join(f'{v} {"sin límite hasta 80" if a is None else f"{a:.1f}"}°' for v, a in lim_abd.items()))
for v in ART:
    print(f'Fricción de las articulaciones nuevas de {v} ({len(ART[v])}): ' +
          ', '.join(f'{k} {1000 * f:.1f} mN·m ({100 * f:.1f} %)' for k, f in friccion[v].items()))


def holgura_b(q1):
    """Distancia mínima (mm) en el plano sagital entre la caja del servo de cadera y la del de rodilla de B."""
    def esquinas(eje, ang):
        ux, uz = math.cos(ang), math.sin(ang)
        vx, vz = -uz, ux
        return [(eje[0] + p * ux + q * vx, eje[1] + p * uz + q * vz) for p, q in ((-10.11, -12.36), (35.11, -12.36), (35.11, 12.36), (-10.11, 12.36))]

    def puntos(c, n=40):
        return [(c[k][0] + (c[(k + 1) % 4][0] - c[k][0]) * t, c[k][1] + (c[(k + 1) % 4][1] - c[k][1]) * t)
                for k in range(4) for t in np.linspace(0, 1, n)]

    def dentro(p, c):
        s = [np.sign((c[(k + 1) % 4][0] - c[k][0]) * (p[1] - c[k][1]) - (c[(k + 1) % 4][1] - c[k][1]) * (p[0] - c[k][0])) for k in range(4)]
        return all(x >= 0 for x in s) or all(x <= 0 for x in s)

    cad = esquinas((0.0, 0.0), math.pi / 2)
    eje = (S_B * math.sin(q1), -S_B * math.cos(q1))
    rod = esquinas(eje, math.atan2(-eje[1], -eje[0]))
    pa, pb = puntos(cad), puntos(rod)
    if any(dentro(p, rod) for p in pa) or any(dentro(p, cad) for p in pb):
        return -1.0
    return min(math.hypot(p[0] - q[0], p[1] - q[1]) for p in pa for q in pb)


print(f'Holgura mínima entre servos en B (cadera de -80° a 0°): '
      f'{min(holgura_b(math.radians(a)) for a in np.arange(-80, 0.5, 1)):.1f} mm (negativo = se tocan)')

# ------------------------------------------------------------------ figura
fig = plt.figure(figsize=(13.5, 10.5))
gs = fig.add_gridspec(2, 3, height_ratios=[1.15, 1])
a1, a2, a3 = fig.add_subplot(gs[0, 0]), fig.add_subplot(gs[0, 1]), fig.add_subplot(gs[0, 2])
a4 = fig.add_subplot(gs[1, :])


def caja_servo(ax, eje, ang, color, alpha=0.35):
    """ST3215 en el plano sagital: eje de salida en 'eje', cuerpo hacia el ángulo 'ang' (rad desde +x)."""
    ux, uz = math.cos(ang), math.sin(ang)
    vx, vz = -uz, ux
    esq = [(eje[0] + p * ux + q * vx, eje[1] + p * uz + q * vz) for p, q in ((-10.11, -12.36), (35.11, -12.36), (35.11, 12.36), (-10.11, 12.36))]
    ax.add_patch(Polygon(esq, closed=True, fc=color, alpha=alpha, ec=color))
    ax.add_patch(Circle(eje, 9.6, fill=False, ec='#5a3a1a', lw=0.8))


def pata(ax, var):
    rod = np.array([L1 * math.sin(q1p), -L1 * math.cos(q1p)])
    pie = rod + L2 * np.array([math.sin(q1p + q2p), -math.cos(q1p + q2p)])
    caja_servo(ax, (0, 0), math.pi / 2, NARANJA)
    ax.plot([0, rod[0]], [0, rod[1]], color=GRIS, lw=7, alpha=0.55, solid_capstyle='round')
    ax.plot([rod[0], pie[0]], [rod[1], pie[1]], color=AZUL, lw=6, alpha=0.6, solid_capstyle='round')
    ax.add_patch(Circle(pie, 13, fc='#333', ec='k'))
    ax.axhline(pie[1] - 13, color='k', lw=1)
    ax.plot(0, 0, 'k+', ms=9)
    ax.plot(*rod, 'ko', ms=4)
    ac = q1p + q2p + math.radians(PHI)
    c = RC * np.array([math.sin(ac), -math.cos(ac)])
    if var == 'A':
        caja_servo(ax, rod, math.atan2(-rod[1], -rod[0]), ROJO)
        ax.annotate(f'servo de rodilla:\n55 g a {fmt(L1 - D_EJE_CENTRO)} mm\nde la cadera', xy=rod * 0.82, xytext=(-118, -20), fontsize=8, color=ROJO,
                    arrowprops=dict(arrowstyle='->', color=ROJO, lw=0.9))
        ax.set_title('A · hoy: servo de rodilla en el muslo', fontsize=10)
    else:
        ax.plot([0, c[0]], [0, c[1]], color='k', lw=3)
        ax.plot([c[0], rod[0] + c[0]], [c[1], rod[1] + c[1]], color=ROJO, lw=2.2)
        ax.plot([rod[0], rod[0] + c[0]], [rod[1], rod[1] + c[1]], color=AZUL, lw=3)
        for p in (c, rod + c):
            ax.plot(*p, 'o', ms=4.5, mfc='white', mec='k')
        ax.annotate(f'balancín de {RC:.0f} mm\nen la tibia; rodilla =\neje pasivo con dos\nrodamientos', xy=rod + c * 0.7,
                    xytext=(-128, -138), fontsize=8, color=AZUL, arrowprops=dict(arrowstyle='->', color=AZUL, lw=0.9))
        ax.annotate(f'biela larga, paralela\nal muslo ({L1:.0f} mm)', xy=(rod + 2 * c) / 2, xytext=(-128, -15), fontsize=8,
                    color=ROJO, arrowprops=dict(arrowstyle='->', color=ROJO, lw=0.9))
        if var == 'C':
            ax.annotate('servos de cadera y de\nrodilla, coaxiales\n(uno detrás del otro)', xy=(0, 25), xytext=(28, 22),
                        fontsize=8, color='#7a4a1a', arrowprops=dict(arrowstyle='->', color='#7a4a1a', lw=0.8))
            ax.set_title('C · servo de rodilla coaxial en la cadera', fontsize=10)
        else:
            caja_servo(ax, (0, Z_K), math.pi, VIOLETA)                         # echado, el cuerpo hacia atrás
            a1_ = ac + BETA
            u = RC * np.array([math.sin(a1_), -math.cos(a1_)])
            ax.plot([0, u[0]], [0, u[1]], color='k', lw=3)
            ax.plot([0, u[0]], [Z_K, Z_K + u[1]], color='k', lw=3)
            ax.plot([u[0], u[0]], [u[1], Z_K + u[1]], color=VIOLETA, lw=2.2)
            for p in (u, (u[0], Z_K + u[1])):
                ax.plot(*p, 'o', ms=4.5, mfc='white', mec='k')
            ax.annotate('servo de rodilla echado\nsobre el de cadera', xy=(-20, Z_K + 8), xytext=(-128, 40), fontsize=8,
                        color=VIOLETA, arrowprops=dict(arrowstyle='->', color=VIOLETA, lw=0.9))
            ax.annotate(f'biela corta vertical\n({Z_K:.0f} mm) y balancín\ndoble en el eje de cadera', xy=(u[0], Z_K / 2 + u[1]),
                        xytext=(28, 2), fontsize=8, color=VIOLETA, arrowprops=dict(arrowstyle='->', color=VIOLETA, lw=0.9))
            ax.set_title('D · servo echado sobre el de cadera', fontsize=10)
    ax.set_xlim(-130, 75)
    ax.set_ylim(-h - 21, 80)                                                  # el suelo, 8 mm por encima del borde
    ax.set_aspect('equal')
    ax.set_xlabel('x, adelante (mm)')
    ax.grid(alpha=0.2)


pata(a1, 'A')
a1.set_ylabel('z (mm), desde el eje de cadera')
pata(a2, 'C')
pata(a3, 'D')

tt = ts[uno] - T
for v, (txt, col) in VARIANTES.items():
    a4.plot(tt, M[v][uno], color=col, lw=1.6, ls='--' if v == 'D' else '-',
            label=f'{txt}: pico {fmt(pico[v], 3)} N·m ≈ mover el centro de masa {fmt(dx_eq[v])} mm')
a4.axhline(0, color='k', lw=0.6)
a4.set_xlim(0, T)
a4.set_xlabel(f'tiempo en un ciclo de trote (s) · trote de lazo propio, {fmt(16 * K)} cm/s')
a4.set_ylabel('momento sobre el cuerpo (N·m)')
sec = a4.secondary_yaxis('right', functions=(lambda m_: 1000 * m_ / (MASA_ROBOT * G), lambda d: d * MASA_ROBOT * G / 1000))
sec.set_ylabel(f'equivale a mover el CM (mm), robot de {fmt(MASA_ROBOT)} kg')
a4.legend(loc='lower left', fontsize=8)
a4.set_title('Cabeceo que el balanceo de las cuatro patas devuelve al cuerpo', fontsize=10)
a4.grid(alpha=0.25)

fig.text(0.01, 0.005, f'Pata L1 = {L1:.0f}, L2 = {L2:.0f} mm. Masas supuestas: muslo {fmt(1000 * M_MUSLO, 0)} g, tibia {fmt(1000 * M_TIBIA, 0)} g '
         f'y biela larga {fmt(1000 * M_BIELA_LARGA)} g (30, 25 y 5 g con 80/85, escaladas por largo), pie 5 g, otras bielas 5 g, '
         'balancín 3 g, manivela 4 g,\neje de rodilla 4 g; servo 55 g (hoja de datos). Marchas y pares de marchas/ajuste_marchas.py, '
         f'con zancada, velocidad y alza ×{fmt(K, 3)}.', fontsize=7.5, color=GRIS)
fig.tight_layout(rect=(0, 0.025, 1, 1))
ruta = os.path.join(AQUI, 'fig', 'rodilla_biela.png')
fig.savefig(ruta, dpi=170)
print(ruta)
