# -*- coding: utf-8 -*-
"""Pata 90/95 frente a 80/85: pares, marchas, plegado de la rodilla, inercia, cabeceo y alturas.

El usuario alargó en su CAD el muslo y la tibia 10 mm cada uno (L1 = 90, L2 = 95). El resto del esqueleto no
cambia (D_x 200, w_r 45, w_l 40, d_z 30, pie r 13, altura de pie al 78 % de L1 + L2, rodilla hacia atrás).
Este script compara la pata entera con los modelos que ya hay en el repositorio, sin depender del diseño
detallado del mecanismo D:
  a) pares y ángulos como mecanica/esqueleto.py (tau = J^T F con F vertical, Fz = 0,5 m g);
  b) marchas con la clase Marcha de marchas/ajuste_marchas.py y los parámetros de su __main__ escalados por
     (L1 + L2) / 165;
  c) plegado de la rodilla de la variante A (servo sobre el muslo) como mecanica/opciones_rodilla.html, y el
     echado al 30 % de la variante D;
  d) inercia de la pata respecto a la cadera y a la abducción, cabeceo al trotar y bielas de D, como
     mecanica/rodilla_biela.py, con las masas de muslo, tibia y biela larga escaladas por su largo;
  e) altura del cuerpo, luz bajo el cuerpo, huella y ángulo de vuelco.
esqueleto.py y rodilla_biela.py calculan y guardan figuras al importarse, así que sus funciones se copian aquí
(parametrizadas con L1 y L2); ajuste_marchas.py se importa (su __main__ está protegido). No se modifica ninguno.
Las masas de las piezas impresas son las supuestas de rodilla_biela.py (no medidas).
"""
import json
import math
import os
import sys

import numpy as np

AQUI = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(os.path.dirname(AQUI), 'marchas'))
from ajuste_marchas import FW, GEO, LEGS, LP, Marcha, ik2, ik3, minjerk, reparto, rotz  # noqa: E402
from ajuste_marchas import evaluar as evaluar_marcha  # noqa: E402

G = 9.81
PATAS = ((80.0, 85.0), (90.0, 95.0))
MASAS = (2.5, 3.0)
BLOQUEO, CONSISTENTE = 2.94, 1.5          # N·m: hoja de datos (30 kgf·cm a 12 V) y límite medido en banco (v2)
FRAC_H, FRAC_ECHADO_D = 0.78, 0.30
R_PIE, ZANCADA, ALZA = 13.0, 100.0, 35.0  # esqueleto.py
Z_FONDO, Z_TAPA, Z_CM = -17.5, 52.0, 5.0  # cuerpo respecto al eje de abducción (marchas.html GEO, cuerpo_distribucion.py)
Q2_CHOQUE_D = 147.5                       # mecanismo_d.py (80/85): la tibia toca el muslo en q2 = 147,5°


def fmt(x, d=1):
    return f'{x:.{d}f}'.replace('.', ',')


# ================================================================== a) pares estilo esqueleto.py
def ik(x, z, L1, L2):
    """Ángulos (q1, q2) para el pie en (x, z) con la rodilla hacia atrás (esqueleto.py)."""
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
    q1, q2 = ik(x, z, L1, L2)
    (xk, _), _ = fk(q1, q2, L1, L2)
    return Fz * x / 1000.0, Fz * (x - xk) / 1000.0, q1, q2, xk


def evaluar_esqueleto(L1, L2, frac_h, masa, zancada, alza):
    """Copia de esqueleto.evaluar."""
    Fz = 0.5 * masa * G
    h = frac_h * (L1 + L2)
    th, tk, q1, q2, xk = pares(0.0, -h, L1, L2, Fz)
    res = dict(h=h, x_rodilla=xk, q1_pie=math.degrees(q1), q2_pie=math.degrees(q2), tau_rodilla_pie=tk)
    xs = np.linspace(-zancada / 2, zancada / 2, 101)
    apoyo = [pares(x, -h, L1, L2, Fz) for x in xs]
    res['tau_cadera_max'] = max(abs(a[0]) for a in apoyo)
    res['tau_rodilla_max'] = max(abs(a[1]) for a in apoyo)
    q2s = [math.degrees(a[3]) for a in apoyo]
    q1s = [math.degrees(a[2]) for a in apoyo]
    ts = np.linspace(0, 1, 101)
    vuelo = [ik(zancada / 2 - zancada * t, -h + alza * math.sin(math.pi * t), L1, L2) for t in ts]
    q2s += [math.degrees(v[1]) for v in vuelo]
    q1s += [math.degrees(v[0]) for v in vuelo]
    res['q1_min'], res['q1_max'] = min(q1s), max(q1s)
    res['q2_min'], res['q2_max'] = min(q2s), max(q2s)
    res['extension_max'] = math.hypot(zancada / 2, h) / (L1 + L2)
    return res


# ================================================================== b) marchas de ajuste_marchas.py
def trote_vuelos(T):
    return {'LF': (0, T / 2), 'RH': (0, T / 2), 'RF': (T / 2, T / 2), 'LH': (T / 2, T / 2)}


def paso_vuelos(Tsw, Tsh):
    """Orden de ajuste_marchas.py: balanceo a la derecha, LH, LF, balanceo a la izquierda, RH, RF."""
    vu, t = {}, Tsh
    vu['LH'] = (t, Tsw); t += Tsw
    vu['LF'] = (t, Tsw); t += Tsw
    t += Tsh
    vu['RH'] = (t, Tsw); t += Tsw
    vu['RF'] = (t, Tsw)
    return vu


def balanceo(T, Tsh, Tsw, A):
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
    return bal


def casos_marcha(L1, L2):
    """Los mismos casos que el __main__ de ajuste_marchas.py, escalados por k = (L1 + L2) / 165."""
    k = (L1 + L2) / 165
    T = 0.95
    casos = []
    for etiqueta, v, alza, lim in (('trote lazo propio', 160, 25, LP), ('trote lazo propio alza 20', 160, 20, LP),
                                   ('trote firmware', 110, 18, FW)):
        casos.append((etiqueta, Marcha(L1, L2, T, trote_vuelos(T), v=(v * k, 0), alza=alza * k), lim))
    for etiqueta, wdeg, lim in (('giro 30°/s', 30, LP), ('giro 45°/s', 45, LP), ('giro 20°/s firmware', 20, FW)):
        casos.append((etiqueta, Marcha(L1, L2, T, trote_vuelos(T), v=(0, 0), w=math.radians(wdeg), alza=20 * k), lim))
    for Tsw, Tsh, S, A, alza, lim in ((0.6, 0.5, 100, 22, 20, LP), (0.5, 0.4, 100, 22, 20, LP),
                                      (1.2, 0.9, 100, 22, 15, FW), (1.3, 1.0, 100, 22, 15, FW), (1.4, 1.0, 100, 22, 12, FW)):
        Tc = 4 * Tsw + 2 * Tsh
        v = S * k / (Tc - Tsw)
        m = Marcha(L1, L2, Tc, paso_vuelos(Tsw, Tsh), v=(v, 0), alza=alza * k, balanceo=balanceo(Tc, Tsh, Tsw, A))
        casos.append((f'paso Tsw {fmt(Tsw)} Tsh {fmt(Tsh)} alza {alza}' + (' firmware' if lim is FW else ''), m, lim))
    return casos


# ================================================================== c) plegado de la rodilla (opciones_rodilla.html)
def rect(c, u, hu, hv):
    n = math.hypot(u[0], u[1])
    a = (u[0] / n, u[1] / n)
    b = (-a[1], a[0])
    p = [(c[0] + s * hu * a[0] + t * hv * b[0], c[1] + s * hu * a[1] + t * hv * b[1]) for s, t in ((1, 1), (1, -1), (-1, -1), (-1, 1))]
    return p, (a, b)


def chocan(r1, r2, margen=0.5):
    """Ejes separadores (SAT), con 0,5 mm de margen como la página."""
    for e in (*r1[1], *r2[1]):
        pa = [q[0] * e[0] + q[1] * e[1] for q in r1[0]]
        pb = [q[0] * e[0] + q[1] * e[1] for q in r2[0]]
        if max(pa) + margen < min(pb) or max(pb) + margen < min(pa):
            return False
    return True


def limite_plegado_a(L1, L2, tubo_escalado=False):
    """q2 (°) en que el tubo de la tibia (20 mm de ancho) toca el servo de rodilla de A, en el marco del muslo.

    Servo: centro 12,5 mm por encima de la rodilla, 45,22 × 24,72. Tubo de opciones_rodilla.html: de 19 a 75 mm
    de la rodilla (L2 = 85, tras la horquilla de 22 mm). Con tubo_escalado el tubo llega hasta L2 − 10.
    """
    servo = rect((0.0, -L1 + 12.5), (0.0, 1.0), 22.61, 12.36)
    c, hl = (47.0, 28.0) if not tubo_escalado else (47.0 + (L2 - 85.0) / 2, 28.0 + (L2 - 85.0) / 2)
    for g in np.arange(60.0, 170.01, 0.5):
        q2 = math.radians(g)
        w = (math.sin(q2), -math.cos(q2))
        if chocan(rect((w[0] * c, -L1 + w[1] * c), w, hl, 10.0), servo):
            return float(g)
    return None


def distancia_pie(L1, L2, q2):
    """Distancia cadera-pie (mm) con la rodilla a q2 (rad)."""
    return math.sqrt(L1 * L1 + L2 * L2 + 2 * L1 * L2 * math.cos(q2))


# ================================================================== d) inercia y cabeceo (rodilla_biela.py)
M_MUSLO, M_TIBIA, M_PIE, M_SERVO = 0.030, 0.025, 0.005, 0.055      # para 80/85; muslo y tibia se escalan por largo
I_SERVO = M_SERVO * (0.04522 ** 2 + 0.02472 ** 2) / 12
M_BIELA, M_BALANCIN, M_MANIVELA, M_EJE_RODILLA = 0.005, 0.003, 0.004, 0.004   # la biela larga se escala con L1
M_BALANCIN_DOBLE, M_SOPORTE, M_HORQ_ABD = 0.006, 0.015, 0.020
RC, PHI = 18.0, -11.5
D_EJE_CENTRO = 45.22 / 2 - 10.11
Z_K = 20.47 + 30.0                  # como rodilla_biela.py (el diseño detallado usa 53,47; aquí da igual: no depende de L1)
Y_PATA, CARA_MOT, PARED = 85.0, 20.30, 4.0
Y_HOY = Y_PATA + CARA_MOT + PARED
Y_MED_D = Y_HOY + 5.0 - CARA_MOT


class Pata:
    def __init__(self, L1, L2):
        self.L1, self.L2 = L1, L2
        self.k = (L1 + L2) / 165
        self.m_muslo = M_MUSLO * L1 / 80.0
        self.m_tibia = M_TIBIA * L2 / 85.0
        self.m_biela_larga = M_BIELA * L1 / 80.0

    def piezas(self, q1, q2, var, beta=0.0):
        """(masa kg, x mm, z mm, I propia kg·m², ángulo rad) de lo que gira con la pata respecto al eje de cadera."""
        L1, L2 = self.L1, self.L2
        t12 = q1 + q2
        kx, kz = L1 * np.sin(q1), -L1 * np.cos(q1)
        fx, fz = kx + L2 * np.sin(t12), kz - L2 * np.cos(t12)
        p = [(self.m_muslo, L1 / 2 * np.sin(q1), -L1 / 2 * np.cos(q1), self.m_muslo * (L1 / 1000) ** 2 / 12, q1),
             (self.m_tibia, kx + L2 / 2 * np.sin(t12), kz - L2 / 2 * np.cos(t12), self.m_tibia * (L2 / 1000) ** 2 / 12, t12),
             (M_PIE, fx, fz, 0.0, t12)]
        ac = t12 + math.radians(PHI)
        cx, cz = RC * np.sin(ac), -RC * np.cos(ac)
        if var == 'A':
            r = L1 - D_EJE_CENTRO
            p.append((M_SERVO, r * np.sin(q1), -r * np.cos(q1), I_SERVO, q1))
        else:                                                   # D: el servo no gira con la pata
            p += [(M_BALANCIN_DOBLE, cx / 2, cz / 2, 0.0, ac),
                  (self.m_biela_larga, kx / 2 + cx, kz / 2 + cz, self.m_biela_larga * (L1 / 1000) ** 2 / 12, q1),
                  (M_BALANCIN, kx + cx, kz + cz, 0.0, t12),
                  (M_EJE_RODILLA, kx, kz, 0.0, t12)]
            a1 = ac + beta
            ux, uz = RC * np.sin(a1), -RC * np.cos(a1)
            p += [(M_BIELA, ux, uz + Z_K / 2, M_BIELA * (Z_K / 1000) ** 2 / 12, 0.0 * a1),
                  (M_MANIVELA, ux / 2, Z_K + uz / 2, 0.0, a1)]
        return p

    def inercia(self, q1, q2, var):
        return sum(m * ((x / 1000) ** 2 + (z / 1000) ** 2) + I for m, x, z, I, _ in self.piezas(q1, q2, var))

    def momento_angular(self, t, q1, q2, var, beta=0.0):
        H = np.zeros_like(t)
        for m, x, z, I, ang in self.piezas(q1, q2, var, beta):
            H += m * (x * np.gradient(z, t) - z * np.gradient(x, t)) * 1e-6 + I * np.gradient(ang, t)
        return H

    def muestrear(self, m, T, masa, ciclos=3, dt=1 / 1000):
        ts = np.arange(0, ciclos * T, dt)
        Q = np.zeros((len(ts), 4, 2))
        tau = np.zeros((len(ts), 4))
        for j, t in enumerate(ts):
            b, yaw = m.cuerpo(t)
            R = rotz(yaw)
            apoyos = []
            for i, (sx, sy, _) in enumerate(LEGS):
                pw, c = m.pie(i, t)
                _, q1, q2, xk, xs = ik3(R.T @ (pw - b), sx, sy, self.L1, self.L2)
                Q[j, i] = (q1, q2)
                if c:
                    apoyos.append((i, pw, xs - xk))
            fz = reparto(b[:2], [a[1][:2] for a in apoyos], masa)
            for (i, _, brazo), f in zip(apoyos, fz):
                tau[j, i] = f * brazo / 1000
        return ts, Q, tau

    def piezas_abd(self, var, q1p, q2p):
        """(masa, y, z) desde el centro del robot y el eje de abducción, de pie."""
        L1, L2 = self.L1, self.L2
        hz = -30.0
        kz = hz - L1 * math.cos(q1p)
        t12 = q1p + q2p
        comun = [(M_HORQ_ABD, 58.0, -6.0), (M_SERVO, Y_PATA, hz + D_EJE_CENTRO),
                 (self.m_muslo, Y_PATA, hz - L1 / 2 * math.cos(q1p)), (self.m_tibia, Y_PATA, kz - L2 / 2 * math.cos(t12)),
                 (M_PIE, Y_PATA, kz - L2 * math.cos(t12))]
        if var == 'A':
            return comun + [(M_SERVO, Y_PATA, hz - (L1 - D_EJE_CENTRO) * math.cos(q1p))]
        enlace = [(self.m_biela_larga, 112.3, (hz + kz) / 2), (M_BALANCIN + M_EJE_RODILLA, 100.0, kz)]
        return comun + enlace + [(M_SERVO, Y_MED_D, hz + Z_K), (M_SOPORTE, 105.0, hz + 30), (M_BALANCIN_DOBLE, 114.5, hz),
                                 (M_BIELA, 116.8, hz + Z_K / 2), (M_MANIVELA, 116.8, hz + Z_K)]


def dinamica(L1, L2, masa_ref=2.5):
    """Inercia, cabeceo al trotar (lazo propio, 16 cm/s × k) y fuerzas en las bielas de D, como rodilla_biela.py."""
    pt = Pata(L1, L2)
    k = pt.k
    T = 0.95
    m = Marcha(L1, L2, T, trote_vuelos(T), v=(160.0 * k, 0), alza=25.0 * k)
    ts, Q, TAU = pt.muestrear(m, T, masa_ref)
    uno = (ts >= T) & (ts < 2 * T)
    h = FRAC_H * (L1 + L2)
    q1p, q2p = ik2(0.0, -h, L1, L2)
    q1e, q2e = ik2(0.0, -FRAC_ECHADO_D * (L1 + L2), L1, L2)
    # paso estático (Tsw 0,6, Tsh 0,5, A 22, alza 20 × k, S 100 × k) para el recorrido de la manivela
    Tsw, Tsh, A = 0.6, 0.5, 22.0
    Tc = 4 * Tsw + 2 * Tsh
    mp = Marcha(L1, L2, Tc, paso_vuelos(Tsw, Tsh), v=(100.0 * k / (Tc - Tsw), 0), alza=20.0 * k, balanceo=balanceo(Tc, Tsh, Tsw, A))
    _, Qp, _ = pt.muestrear(mp, Tc, masa_ref, ciclos=2, dt=1 / 200)
    theta = np.concatenate([(Q[uno][:, :, 0] + Q[uno][:, :, 1]).ravel(), (Qp[:, :, 0] + Qp[:, :, 1]).ravel(),
                            np.linspace(q1e + q2e, q1p + q2p, 50)]) + math.radians(PHI)
    th_min, th_max = math.degrees(theta.min()), math.degrees(theta.max())
    beta = math.radians(round((90.0 - (th_min + th_max) / 2) / 5) * 5)
    res = dict(beta_deg=math.degrees(beta), manivela_deg=(th_min, th_max))
    for v in ('A', 'D'):
        H = sum(pt.momento_angular(ts, Q[:, i, 0], Q[:, i, 1], v, beta) for i in range(4))
        M = np.gradient(H, ts)
        pico = float(np.abs(M[uno]).max())
        res[v] = dict(I_cadera=pt.inercia(q1p, q2p, v),
                      I_abd=sum(mm * ((y - 45.0) ** 2 + z ** 2) * 1e-6 for mm, y, z in pt.piezas_abd(v, q1p, q2p)),
                      cabeceo=pico, cm_eq={ms: 1000 * pico / (ms * G) for ms in MASAS})
    z_a = -30 - (L1 - D_EJE_CENTRO) * math.cos(q1p)
    res['D']['sube_cm'] = {ms: 4 * M_SERVO * ((-30 + Z_K) - z_a) / ms for ms in MASAS}
    # bielas de D (lineales en la masa del robot)
    transm2 = np.abs(np.sin(Q[:, :, 1] + math.radians(PHI)))
    F2 = float((np.abs(TAU) / (RC / 1000 * transm2))[uno].max())
    th1 = Q[:, :, 0] + Q[:, :, 1] + math.radians(PHI) + beta
    F1 = float((np.abs(TAU) / (RC / 1000 * np.abs(np.sin(th1))))[uno].max())
    tau_e = 0.25 * masa_ref * G * abs(L1 * math.sin(q1e)) / 1000
    F2e = tau_e / (RC / 1000 * abs(math.sin(q2e + math.radians(PHI))))
    F1e = tau_e / (RC / 1000 * abs(math.sin(q1e + q2e + math.radians(PHI) + beta)))
    res['bielas'] = {ms: dict(larga_trote=F2 * ms / masa_ref, corta_trote=F1 * ms / masa_ref,
                              larga_echado=F2e * ms / masa_ref, corta_echado=F1e * ms / masa_ref) for ms in MASAS}
    res['tau_max_trote'] = float(np.abs(TAU[uno]).max())
    res['masa_pata_g'] = 1000 * (pt.m_muslo + pt.m_tibia + M_PIE)
    res['masa_biela_g'] = 1000 * pt.m_biela_larga
    return res


# ================================================================== cálculo
R = {}
for L1, L2 in PATAS:
    k = (L1 + L2) / 165
    clave = f'{L1:.0f}/{L2:.0f}'
    r = R[clave] = dict(L1=L1, L2=L2, k=k)
    # a) pares
    r['esqueleto'] = {f'{ms}': evaluar_esqueleto(L1, L2, FRAC_H, ms, ZANCADA, ALZA) for ms in MASAS}
    r['esqueleto_zancada_k'] = {f'{ms}': evaluar_esqueleto(L1, L2, FRAC_H, ms, ZANCADA * k, ALZA * k) for ms in MASAS}
    # b) marchas
    r['marchas'] = []
    for etiqueta, m, lim in casos_marcha(L1, L2):
        picos, rango, margen, tk, nap = evaluar_marcha(m, 2.5)
        r['marchas'].append(dict(caso=etiqueta, lim='lazo propio' if lim is LP else 'firmware', v=float(np.hypot(*m.v)) / 1000,
                                 w=math.degrees(m.w), T=m.T, apoyos_min=int(nap), margen=float(margen),
                                 tau_rodilla={'2.5': float(tk), '3.0': float(tk) * 3.0 / 2.5},   # el reparto es lineal en la masa
                                 picos={j: dict(qd=float(p[0]), qdd=float(p[1]), pqd=100 * p[0] / lim[0], pqdd=100 * p[1] / lim[1])
                                        for j, p in picos.items()},
                                 rango={j: (float(a), float(b)) for j, (a, b) in rango.items()}))
    # c) plegado y echado
    lim_a = limite_plegado_a(L1, L2)
    lim_a2 = limite_plegado_a(L1, L2, tubo_escalado=True)
    d_a = distancia_pie(L1, L2, math.radians(lim_a))
    d_d = FRAC_ECHADO_D * (L1 + L2)
    q1a, q2a = ik2(0.0, -d_a, L1, L2)
    q1d, q2d = ik2(0.0, -d_d, L1, L2)
    r['plegado'] = dict(
        A=dict(q2_lim=lim_a, q2_lim_tubo_largo=lim_a2, d_pie=d_a, frac=d_a / (L1 + L2), cadera_suelo=d_a + R_PIE,
               abd_suelo=d_a + R_PIE + GEO['dz'], luz=d_a + R_PIE + GEO['dz'] + Z_FONDO,
               tau_levantarse={f'{ms}': 0.25 * ms * G * abs(L1 * math.sin(q1a)) / 1000 for ms in MASAS}),
        D=dict(q2=math.degrees(q2d), d_pie=d_d, frac=FRAC_ECHADO_D, cadera_suelo=d_d + R_PIE, abd_suelo=d_d + R_PIE + GEO['dz'],
               luz=d_d + R_PIE + GEO['dz'] + Z_FONDO, margen_choque=Q2_CHOQUE_D - math.degrees(q2d),
               tau_levantarse={f'{ms}': 0.25 * ms * G * abs(L1 * math.sin(q1d)) / 1000 for ms in MASAS}))
    # d) inercia y cabeceo
    r['dinamica'] = dinamica(L1, L2)
    # e) alturas
    h = FRAC_H * (L1 + L2)
    zb = GEO['dz'] + h + R_PIE
    r['alturas'] = dict(h=h, abd_suelo=zb, luz=zb + Z_FONDO, tapa=zb + Z_TAPA, cm=zb + Z_CM,
                        vuelco_lateral=math.degrees(math.atan2(GEO['wr'] + GEO['wl'], zb + Z_CM)),
                        vuelco_longitudinal=math.degrees(math.atan2(GEO['Dx'] / 2, zb + Z_CM)),
                        huella=(GEO['Dx'], 2 * (GEO['wr'] + GEO['wl'])),
                        vecinos_zancada_100=GEO['Dx'] - ZANCADA, vecinos_zancada_k=GEO['Dx'] - ZANCADA * k,
                        t_caida_rel=math.sqrt((zb + Z_CM) / 1000 / G))

# ================================================================== informe
a, b = R['80/85'], R['90/95']


def fila(txt, va, vb, d=2, unidad='', rel=True):
    cambio = ''
    if rel and isinstance(va, (int, float)) and abs(va) > 1e-12:
        cambio = f'{100 * (vb / va - 1):+.0f} %'.replace('.', ',')
    print(f'  {txt:<58} {fmt(va, d):>9} {fmt(vb, d):>9} {unidad:<6} {cambio:>6}')


print('Pata 80/85 frente a 90/95 (columnas: 80/85, 90/95, unidad, cambio)\n')
print('a) Pares estilo esqueleto.py: Fz = 0,5 m g, de pie al 78 %, zancada 100 y alza 35 (iguales en las dos)')
for ms in ('2.5', '3.0'):
    ea, eb = a['esqueleto'][ms], b['esqueleto'][ms]
    print(f' m = {ms.replace(".", ",")} kg')
    fila('rodilla de pie (N·m)', ea['tau_rodilla_pie'], eb['tau_rodilla_pie'], 2, 'N·m')
    fila('  % del bloqueo 2,94', 100 * ea['tau_rodilla_pie'] / BLOQUEO, 100 * eb['tau_rodilla_pie'] / BLOQUEO, 0, '%', False)
    fila('  % del consistente 1,5', 100 * ea['tau_rodilla_pie'] / CONSISTENTE, 100 * eb['tau_rodilla_pie'] / CONSISTENTE, 0, '%', False)
    fila('rodilla, máximo en apoyo', ea['tau_rodilla_max'], eb['tau_rodilla_max'], 2, 'N·m')
    fila('  % del bloqueo', 100 * ea['tau_rodilla_max'] / BLOQUEO, 100 * eb['tau_rodilla_max'] / BLOQUEO, 0, '%', False)
    fila('  % del consistente', 100 * ea['tau_rodilla_max'] / CONSISTENTE, 100 * eb['tau_rodilla_max'] / CONSISTENTE, 0, '%', False)
    fila('cadera, máximo en apoyo', ea['tau_cadera_max'], eb['tau_cadera_max'], 2, 'N·m')
    fila('  % del bloqueo', 100 * ea['tau_cadera_max'] / BLOQUEO, 100 * eb['tau_cadera_max'] / BLOQUEO, 0, '%', False)
    ek = b['esqueleto_zancada_k'][ms]
    print(f'    90/95 con zancada y alza ×{fmt(b["k"], 3)} (112 y 39 mm): rodilla máx. {fmt(ek["tau_rodilla_max"])} N·m '
          f'({100 * ek["tau_rodilla_max"] / CONSISTENTE:.0f} % del consistente), cadera máx. {fmt(ek["tau_cadera_max"])} N·m, '
          f'extensión {100 * ek["extension_max"]:.0f} %')
ea, eb = a['esqueleto']['3.0'], b['esqueleto']['3.0']
fila('altura de cadera de pie h (mm)', ea['h'], eb['h'], 1, 'mm')
fila('rodilla detrás de la cadera, de pie (mm)', -ea['x_rodilla'], -eb['x_rodilla'], 1, 'mm')
fila('q1 de pie (°)', ea['q1_pie'], eb['q1_pie'], 1, '°', False)
fila('q2 de pie (°)', ea['q2_pie'], eb['q2_pie'], 1, '°', False)
print(f'  rango en la zancada: q1 {fmt(ea["q1_min"])}..{fmt(ea["q1_max"])} → {fmt(eb["q1_min"])}..{fmt(eb["q1_max"])}°; '
      f'q2 {fmt(ea["q2_min"])}..{fmt(ea["q2_max"])} → {fmt(eb["q2_min"])}..{fmt(eb["q2_max"])}°')
fila('extensión máxima en la zancada (% de L1 + L2)', 100 * ea['extension_max'], 100 * eb['extension_max'], 1, '%', False)

print('\nb) Marchas (ajuste_marchas.py, escaladas por k; % del límite del modo indicado; rodilla: par estático máx.)')
for ca, cb in zip(a['marchas'], b['marchas']):
    def pico(c):
        jq = max(c['picos'], key=lambda j: c['picos'][j]['pqd'])
        ja = max(c['picos'], key=lambda j: c['picos'][j]['pqdd'])
        return (f"{fmt(c['picos'][jq]['qd'], 2)} rad/s {jq} ({c['picos'][jq]['pqd']:.0f} %), "
                f"{fmt(c['picos'][ja]['qdd'], 1)} rad/s² {ja} ({c['picos'][ja]['pqdd']:.0f} %)")
    vel = lambda c: f"{fmt(100 * c['v'], 1)} cm/s" if c['v'] > 0 else f"{fmt(c['w'], 0)}°/s"
    print(f" {ca['caso']} [{ca['lim']}]")
    for nom, c in (('80/85', ca), ('90/95', cb)):
        print(f"   {nom}: {vel(c):>9} · {pico(c)} · margen {fmt(c['margen'])} mm · rodilla {fmt(c['tau_rodilla']['2.5'])} / "
              f"{fmt(c['tau_rodilla']['3.0'])} N·m (2,5 / 3,0 kg)")

print('\nc) Plegado de la rodilla y echado')
pa, pb = a['plegado'], b['plegado']
fila('A: rodilla dobla hasta (tubo toca el servo) (°)', pa['A']['q2_lim'], pb['A']['q2_lim'], 1, '°', False)
fila('A:   con el tubo alargado hasta L2 − 10 (°)', pa['A']['q2_lim_tubo_largo'], pb['A']['q2_lim_tubo_largo'], 1, '°', False)
fila('A: pie a lo más bajo, distancia a la cadera (mm)', pa['A']['d_pie'], pb['A']['d_pie'], 1, 'mm')
fila('A:   fracción de L1 + L2 (%)', 100 * pa['A']['frac'], 100 * pb['A']['frac'], 1, '%', False)
fila('A:   eje de abducción sobre el suelo (mm)', pa['A']['abd_suelo'], pb['A']['abd_suelo'], 1, 'mm')
fila('A:   luz bajo el cuerpo (mm)', pa['A']['luz'], pb['A']['luz'], 1, 'mm')
fila('A:   rodilla al levantarse, 4 patas, 2,5 kg (N·m)', pa['A']['tau_levantarse']['2.5'], pb['A']['tau_levantarse']['2.5'], 2, 'N·m')
fila('A:   ídem 3,0 kg (N·m)', pa['A']['tau_levantarse']['3.0'], pb['A']['tau_levantarse']['3.0'], 2, 'N·m')
fila('D: echado al 30 %, pie a (mm)', pa['D']['d_pie'], pb['D']['d_pie'], 1, 'mm')
fila('D:   q2 echado (°) [la tibia toca el muslo a 147,5 en 80/85]', pa['D']['q2'], pb['D']['q2'], 1, '°', False)
fila('D:   eje de abducción sobre el suelo (mm)', pa['D']['abd_suelo'], pb['D']['abd_suelo'], 1, 'mm')
fila('D:   luz bajo el cuerpo (mm)', pa['D']['luz'], pb['D']['luz'], 1, 'mm')
fila('D:   rodilla al levantarse, 4 patas, 2,5 kg (N·m)', pa['D']['tau_levantarse']['2.5'], pb['D']['tau_levantarse']['2.5'], 2, 'N·m')
fila('D:   ídem 3,0 kg (N·m)', pa['D']['tau_levantarse']['3.0'], pb['D']['tau_levantarse']['3.0'], 2, 'N·m')

print('\nd) Inercia y cabeceo (rodilla_biela.py; trote de lazo propio a 16 cm/s × k; masas escaladas por largo)')
da, db = a['dinamica'], b['dinamica']
print(f"  masa muslo + tibia + pie: {fmt(da['masa_pata_g'], 1)} → {fmt(db['masa_pata_g'], 1)} g por pata; biela larga "
      f"{fmt(da['masa_biela_g'], 1)} → {fmt(db['masa_biela_g'], 1)} g; balancín doble desfasado {da['beta_deg']:.0f}° → {db['beta_deg']:.0f}°")
for v in ('A', 'D'):
    fila(f'{v}: inercia respecto a la cadera, de pie (10⁻⁴ kg·m²)', 1e4 * da[v]['I_cadera'], 1e4 * db[v]['I_cadera'], 2, '')
    fila(f'{v}: inercia respecto a la abducción (10⁻³ kg·m²)', 1e3 * da[v]['I_abd'], 1e3 * db[v]['I_abd'], 2, '')
    fila(f'{v}: cabeceo al trotar, pico (N·m)', da[v]['cabeceo'], db[v]['cabeceo'], 3, 'N·m')
    fila(f'{v}:   equivale a mover el CM, 2,5 kg (mm)', da[v]['cm_eq'][2.5], db[v]['cm_eq'][2.5], 1, 'mm')
fila('D: el CM sube respecto a A, 2,5 kg (mm)', da['D']['sube_cm'][2.5], db['D']['sube_cm'][2.5], 1, 'mm')
for ms in MASAS:
    ba, bb = da['bielas'][ms], db['bielas'][ms]
    fila(f'D: biela larga trotando, {fmt(ms)} kg (N)', ba['larga_trote'], bb['larga_trote'], 0, 'N')
    fila(f'D: biela corta trotando, {fmt(ms)} kg (N)', ba['corta_trote'], bb['corta_trote'], 0, 'N')
    fila(f'D: biela larga echado, {fmt(ms)} kg (N)', ba['larga_echado'], bb['larga_echado'], 0, 'N')
    fila(f'D: biela corta echado, {fmt(ms)} kg (N)', ba['corta_echado'], bb['corta_echado'], 0, 'N')

print('\ne) Alturas y huella (de pie)')
ha, hb = a['alturas'], b['alturas']
fila('eje de cadera sobre el centro del pie h (mm)', ha['h'], hb['h'], 1, 'mm')
fila('eje de abducción sobre el suelo (mm)', ha['abd_suelo'], hb['abd_suelo'], 1, 'mm')
fila('luz bajo el cuerpo (fondo a −17,5) (mm)', ha['luz'], hb['luz'], 1, 'mm')
fila('altura de la tapa (+52) (mm)', ha['tapa'], hb['tapa'], 1, 'mm')
fila('centro de masa sobre el suelo (+5) (mm)', ha['cm'], hb['cm'], 1, 'mm')
fila('vuelco lateral estático, atan(85 / z_CM) (°)', ha['vuelco_lateral'], hb['vuelco_lateral'], 1, '°', False)
fila('vuelco longitudinal, atan(100 / z_CM) (°)', ha['vuelco_longitudinal'], hb['vuelco_longitudinal'], 1, '°', False)
fila('escala de tiempo de caída sqrt(z/g) (s)', ha['t_caida_rel'], hb['t_caida_rel'], 3, 's')
print(f"  huella de pie: {ha['huella'][0]:.0f} × {ha['huella'][1]:.0f} mm en las dos; pies vecinos en la zancada máxima: "
      f"{fmt(ha['vecinos_zancada_100'], 0)} mm (S 100) → {fmt(hb['vecinos_zancada_k'], 0)} mm (S {fmt(ZANCADA * b['k'], 0)})")

with open(os.path.join(AQUI, 'largo_90_95.json'), 'w', encoding='utf-8') as f:
    json.dump(R, f, indent=1, ensure_ascii=False, default=lambda o: float(o))
print('\nresultados en', os.path.join(AQUI, 'largo_90_95.json'))
