# -*- coding: utf-8 -*-
"""Ajuste de las marchas de marchas.html: picos de velocidad/aceleracion articular, margen estatico, pares.

Mismo modelo que la pagina: IK 3D (abduccion + plano sagital), pies en coordenadas de mundo (regla de
Raibert: apoyo centrado bajo la cadera), vuelo con cubica en XY y sen^2 en Z; cuerpo con trayectoria
conocida. Limites ST3215 (SmallDog, ideas/FAST_SERVOS.md): firmware 3.28 rad/s y 7.7 rad/s^2; lazo
propio (modo 2, PWM) ~4.7 rad/s y ~80 rad/s^2.

Patas de 90/95 (muslo/tibia, desde 2026-10-09; antes 80/85). Las marchas del __main__ se definen para 80/85, con
los trotes medidos por SmallDog: velocidad, zancada y alza se multiplican por k = (L1 + L2) / 165 (k = 1.12 con 90/95).
mecanica/mecanismo_d.py, largo_90_95.py y rodilla_biela.py importan este modulo y escalan igual: no cambiar la base.
"""
import math
import numpy as np

G = 9.81
GEO = dict(Dx=200.0, wr=45.0, wl=40.0, dz=30.0, rp=13.0)
LEGS = [(+1, +1, 'LF'), (+1, -1, 'RF'), (-1, +1, 'LH'), (-1, -1, 'RH')]
IDX = {n: i for i, (_, _, n) in enumerate(LEGS)}


def ik2(x, z, L1, L2):
    c2 = (x * x + z * z - L1 * L1 - L2 * L2) / (2 * L1 * L2)
    c2 = max(-1.0, min(1.0, c2))
    q2 = math.acos(c2)
    q1 = math.atan2(x, -z) - math.atan2(L2 * math.sin(q2), L1 + L2 * math.cos(q2))
    return q1, q2


def ik3(p, sx, sy, L1, L2):
    """p: pie en marco del cuerpo (mm). Devuelve (theta_abd, q1, q2, x_rodilla_sagital, xs)."""
    ax, ay = sx * GEO['Dx'] / 2, sy * GEO['wr']
    dx, dy, dz = p[0] - ax, sy * (p[1] - ay), p[2]          # dy hacia fuera positivo
    D = math.sqrt(max(dy * dy + dz * dz - GEO['wl'] ** 2, 1e-9))
    th = math.atan2(dz, dy) - math.atan2(-D, GEO['wl'])
    zs = -(D - GEO['dz'])                                  # pie respecto al eje de cadera, en el plano de la pata
    q1, q2 = ik2(dx, zs, L1, L2)
    xk = L1 * math.sin(q1)
    return th, q1, q2, xk, dx


def rotz(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1.0]])


def roty(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])


def rotx(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[1, 0, 0], [0, c, -s], [0, s, c]])


def minjerk(s):
    s = min(max(s, 0.0), 1.0)
    return s * s * s * (10 - 15 * s + 6 * s * s)


def joroba(s):
    s = min(max(s, 0.0), 1.0)
    return 64 * (s * (1 - s)) ** 3


def cubica(s):
    s = min(max(s, 0.0), 1.0)
    return s * s * (3 - 2 * s)


def seno2(s):
    s = min(max(s, 0.0), 1.0)
    return math.sin(math.pi * s) ** 2


PERFIL = {'xy': cubica, 'z': seno2}


# ------------------------------------------------------------------ motor de marcha generico
class Marcha:
    """Pies por horario: cada pata tiene (t_despegue, t_vuelo) dentro del ciclo T."""

    def __init__(self, L1, L2, T, vuelos, v=(0.0, 0.0), w=0.0, alza=25.0, balanceo=None, frac_h=0.78):
        self.L1, self.L2, self.T = L1, L2, T
        self.vuelos = vuelos                       # dict pata -> (t0, dur) dentro de [0, T)
        self.v, self.w, self.alza = np.array(v), w, alza
        self.balanceo = balanceo                   # funcion t -> desplazamiento lateral (cuerpo) en mm
        self.h = frac_h * (L1 + L2)
        self.zb = GEO['dz'] + self.h + GEO['rp']   # altura del eje de abduccion sobre el suelo

    def cuerpo_medio(self, t):
        """Pose media (sin balanceo): x, y, yaw."""
        if abs(self.w) < 1e-9:
            return self.v[0] * t, self.v[1] * t, 0.0
        yaw = self.w * t
        # velocidad en marco del cuerpo constante -> arco
        vx, vy = self.v
        x = (vx * math.sin(yaw) + vy * (math.cos(yaw) - 1)) / self.w
        y = (vx * (1 - math.cos(yaw)) + vy * math.sin(yaw)) / self.w
        return x, y, yaw

    def cuerpo(self, t):
        x, y, yaw = self.cuerpo_medio(t)
        if self.balanceo:
            d = self.balanceo(t)
            x += -math.sin(yaw) * d
            y += math.cos(yaw) * d
        return np.array([x, y, self.zb]), yaw

    def nominal(self, i, t):
        sx, sy, _ = LEGS[i]
        x, y, yaw = self.cuerpo_medio(t)
        n = np.array([sx * GEO['Dx'] / 2, sy * (GEO['wr'] + GEO['wl'])])
        c, s = math.cos(yaw), math.sin(yaw)
        return np.array([x + c * n[0] - s * n[1], y + s * n[0] + c * n[1]])

    def pie(self, i, t):
        """Posicion de mundo del pie i y si esta apoyado."""
        name = LEGS[i][2]
        t0, dur = self.vuelos[name]
        T = self.T
        # ciclo k: vuelo en [kT + t0, kT + t0 + dur)
        k = math.floor((t - t0) / T)
        tl = t - (k * T + t0)                     # tiempo desde el ultimo despegue, en [0, T)
        est = T - dur
        if tl < dur:                              # en vuelo del ciclo k
            td_prev = k * T + t0 - est            # inicio del apoyo anterior
            p0 = self.nominal(i, td_prev + est / 2)
            p1 = self.nominal(i, k * T + t0 + dur + est / 2)
            s = tl / dur
            xy = p0 + (p1 - p0) * PERFIL['xy'](s)
            return np.array([xy[0], xy[1], GEO['rp'] + self.alza * PERFIL['z'](s)]), False
        td = k * T + t0 + dur                     # apoyo actual empezo en td
        xy = self.nominal(i, td + est / 2)
        return np.array([xy[0], xy[1], GEO['rp']]), True


def evaluar(m, masa, n=None, dt=1 / 400):
    """Muestrea un ciclo: picos de qd/qdd por tipo de articulacion, margen estatico min, par de rodilla max."""
    T = m.T
    ts = np.arange(0, 2 * T, dt)
    Q = np.zeros((len(ts), 4, 3))
    margen, tau_k, n_apoyo = [], [], []
    for j, t in enumerate(ts):
        b, yaw = m.cuerpo(t)
        R = rotz(yaw)
        pies, contacto = [], []
        for i, (sx, sy, _) in enumerate(LEGS):
            pw, c = m.pie(i, t)
            pb = R.T @ (pw - b)
            th, q1, q2, xk, xs = ik3(pb, sx, sy, m.L1, m.L2)
            Q[j, i] = (th, q1, q2)
            pies.append((pw, c, xs - xk))
            contacto.append(c)
        # estabilidad estatica: CM (centro del cuerpo) respecto al poligono de apoyo
        pts = [p[0][:2] for p in pies if p[1]]
        n_apoyo.append(len(pts))
        cm = b[:2]
        margen.append(margen_poligono(cm, pts))
        # reparto estatico de fuerzas (min-norma) y par de rodilla
        fz = reparto(cm, pts, masa)
        kk = 0
        for (pw, c, brazo) in pies:
            if c:
                tau_k.append(abs(fz[kk] * brazo / 1000))
                kk += 1
    t_ini = int(T / dt)                               # descartar el primer ciclo por si acaso
    Qc = Q[t_ini:]
    qd = np.gradient(Qc, dt, axis=0)
    qdd = np.gradient(qd, dt, axis=0)
    picos = {nom: (np.abs(qd[:, :, k]).max(), np.abs(qdd[:, :, k]).max()) for k, nom in enumerate(('abd', 'cadera', 'rodilla'))}
    rango = {nom: (np.degrees(Qc[:, :, k].min()), np.degrees(Qc[:, :, k].max())) for k, nom in enumerate(('abd', 'cadera', 'rodilla'))}
    return picos, rango, min(margen[t_ini:]), max(tau_k), min(n_apoyo)


def cruz(a, b):
    return a[0] * b[1] - a[1] * b[0]


def margen_poligono(c, pts):
    """Distancia con signo del punto c al borde del poligono convexo (positivo dentro). 2 apoyos -> -dist a la linea."""
    if len(pts) < 3:
        if len(pts) == 2:
            a, b = pts
            d = abs(cruz(b - a, c - a)) / np.linalg.norm(b - a)
            return -d
        return -999
    # casco convexo
    P = sorted(map(tuple, pts))
    hull = convex_hull(P)
    m = 1e9
    for k in range(len(hull)):
        a, b = np.array(hull[k]), np.array(hull[(k + 1) % len(hull)])
        e = b - a
        d = cruz(e, c - a) / np.linalg.norm(e)   # CCW: dentro positivo
        m = min(m, d)
    return m


def convex_hull(P):
    def cross(o, a, b):
        return (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0])
    lower, upper = [], []
    for p in P:
        while len(lower) >= 2 and cross(lower[-2], lower[-1], p) <= 0:
            lower.pop()
        lower.append(p)
    for p in reversed(P):
        while len(upper) >= 2 and cross(upper[-2], upper[-1], p) <= 0:
            upper.pop()
        upper.append(p)
    return lower[:-1] + upper[:-1]


def reparto(cm, pts, masa):
    n = len(pts)
    W = masa * G
    if n == 2:                                   # regla de la palanca sobre la linea de apoyo (como la pagina)
        a, b = np.array(pts[0]), np.array(pts[1])
        u = float(np.clip(np.dot(cm - a, b - a) / np.dot(b - a, b - a), 0, 1))
        return np.array([W * (1 - u), W * u])
    A = np.vstack([np.ones(n), [p[0] for p in pts], [p[1] for p in pts]])
    bvec = np.array([W, W * cm[0], W * cm[1]])
    f = A.T @ np.linalg.solve(A @ A.T + 1e-6 * np.eye(3) * np.trace(A @ A.T), bvec)
    return f


def informe(nombre, m, masa=2.5, lim=(3.28, 7.7)):
    picos, rango, margen, tk, nap = evaluar(m, masa)
    v = np.hypot(*m.v) / 1000
    txt = ' | '.join(f"{k} {p[0]:.2f} rad/s ({100 * p[0] / lim[0]:.0f} %), {p[1]:.1f} rad/s2 ({100 * p[1] / lim[1]:.0f} %)" for k, p in picos.items())
    print(f"{nombre}: v = {v:.3f} m/s, T = {m.T:.2f} s, apoyos min {nap}, margen min {margen:.1f} mm, rodilla max {tk:.2f} N.m")
    print('    ' + txt)
    print('    rangos: ' + ', '.join(f"{k} {a:.0f}..{b:.0f}" for k, (a, b) in rango.items()))


FW, LP = (3.28, 7.7), (4.7, 80)

if __name__ == '__main__':
    for L1, L2, nota in ((90, 95, 'pata actual'), (80, 85, 'antes, comparacion')):
        k = (L1 + L2) / 165
        print(f'\n================ L1/L2 = {L1}/{L2}, {nota}  (factor {k:.2f})')
        # ---- trote: T 0.95, v 0.16 * k (lazo propio) y 0.11 * k (firmware, medido por SmallDog)
        for etiqueta, v, alza, lim in (('trote lazo propio', 160, 25, LP), ('trote lazo propio alza 20', 160, 20, LP),
                                       ('trote firmware', 110, 18, FW)):
            T = 0.95
            m = Marcha(L1, L2, T, {'LF': (0, T / 2), 'RH': (0, T / 2), 'RF': (T / 2, T / 2), 'LH': (T / 2, T / 2)},
                       v=(v * k, 0), alza=alza * k)
            informe(etiqueta, m, lim=lim)
        # ---- giro en el sitio con el patron de trote
        for etiqueta, wdeg, lim in (('giro 30 grados/s', 30, LP), ('giro 45 grados/s', 45, LP), ('giro 20 grados/s', 20, FW)):
            T = 0.95
            m = Marcha(L1, L2, T, {'LF': (0, T / 2), 'RH': (0, T / 2), 'RF': (T / 2, T / 2), 'LH': (T / 2, T / 2)},
                       v=(0, 0), w=math.radians(wdeg), alza=20 * k)
            informe(etiqueta, m, lim=lim)
        # ---- paso estatico con balanceo
        for Tsw, Tsh, S, A, alza, lim in ((0.6, 0.5, 100, 22, 20, LP), (0.5, 0.4, 100, 22, 20, LP),
                                          (1.2, 0.9, 100, 22, 15, FW), (1.3, 1.0, 100, 22, 15, FW), (1.4, 1.0, 100, 22, 12, FW)):
            T = 4 * Tsw + 2 * Tsh
            est = T - Tsw
            v = S * k / est
            # orden: balanceo a la derecha, LH, LF, balanceo a la izquierda, RH, RF
            t = 0.0
            vu = {}
            t += Tsh
            vu['LH'] = (t, Tsw); t += Tsw
            vu['LF'] = (t, Tsw); t += Tsw
            t += Tsh
            vu['RH'] = (t, Tsw); t += Tsw
            vu['RF'] = (t, Tsw); t += Tsw

            def bal(tt, T=T, Tsh=Tsh, Tsw=Tsw, A=A):
                tc = tt % T
                # 0..Tsh: +A -> -A (derecha); luego se mantiene -A durante LH, LF; Tsh: -A -> +A; mantiene
                if tc < Tsh:
                    return A - 2 * A * minjerk(tc / Tsh)
                tc -= Tsh
                if tc < 2 * Tsw:
                    return -A
                tc -= 2 * Tsw
                if tc < Tsh:
                    return -A + 2 * A * minjerk(tc / Tsh)
                return A
            m = Marcha(L1, L2, T, vu, v=(v, 0), alza=alza * k, balanceo=bal)
            informe(f'paso Tsw {Tsw} Tsh {Tsh} A {A} alza {alza}', m, lim=lim)
