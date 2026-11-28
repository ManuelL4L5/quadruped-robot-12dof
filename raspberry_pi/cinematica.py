#!/usr/bin/env python3
"""Cinemática de las patas y de la base del cuadrúpedo, en la convención del URDF.

- directa / inversa de una pata: copia de ra_cuadrupedo_description/scripts/cinematica_pata.py, con la
  geometría de modelo/robot.yaml. Posiciones del CENTRO DEL PIE en m respecto a base_link; ángulos en rad
  [abd, cadera, rodilla] (abd + = pie hacia afuera, q1 + = pie hacia delante, q2 relativa al muslo).
- postura_base: los 12 ángulos que llevan la BASE a una pose (x, y, z, alabeo, cabeceo, guiñada)
  con los 4 pies quietos. La pose se da respecto de la base inicial: es la cinemática inversa
  del reto (mover o inclinar la base sin mover los pies).

Ángulos de la base: R = Rz(guiñada) · Ry(cabeceo) · Rx(alabeo). Con x adelante, y a la izquierda
y z arriba: cabeceo + = nariz ABAJO; alabeo + = lado izquierdo ARRIBA; guiñada + = gira a la izquierda.

    python3 cinematica.py     # comprobación: ida y vuelta en «de pie» y una pose de la base
"""
import math
import os

PATAS = ("di", "dd", "ti", "td")
SIGNOS = {"di": (1, 1), "dd": (1, -1), "ti": (-1, 1), "td": (-1, -1)}   # (sx, sy)
DX, WR, WL, DZ, L1, L2, R_PIE = 0.100, 0.045, 0.040, 0.030, 0.090, 0.095, 0.013

_yaml = os.path.join(os.path.dirname(os.path.abspath(__file__)), "modelo", "robot.yaml")
try:
    import yaml
    with open(_yaml, encoding="utf-8") as f:
        _G = yaml.safe_load(f)["geometria"]
    DX, WR, WL, DZ, L1, L2, R_PIE = (_G[k] for k in ("dx", "wr", "wl", "dz", "L1", "L2", "r_pie"))
except Exception:
    pass


def directa(pata, q):
    """Centro del pie en base_link para q = [abd, cadera, rodilla]."""
    sx, sy = SIGNOS[pata]
    th, q1, q2 = q
    xs = L1 * math.sin(q1) + L2 * math.sin(q1 + q2)
    zs = -L1 * math.cos(q1) - L2 * math.cos(q1 + q2)
    a = sy * th
    y0, z0 = sy * WL, -DZ + zs
    return (sx * DX + xs, sy * WR + y0 * math.cos(a) - z0 * math.sin(a), y0 * math.sin(a) + z0 * math.cos(a))


def inversa(pata, p):
    """[abd, cadera, rodilla] que llevan el centro del pie a p (base_link), con la rodilla hacia atrás."""
    sx, sy = SIGNOS[pata]
    x, y, z = p[0] - sx * DX, p[1] - sy * WR, p[2]
    r2 = y * y + z * z - WL * WL
    if r2 <= 0:
        raise ValueError(f"{pata}: el pie quedaría demasiado cerca del eje de abducción")
    d = -math.sqrt(r2)
    a = math.atan2(z, y) - math.atan2(d, sy * WL)
    a = (a + math.pi) % (2 * math.pi) - math.pi
    zs = d + DZ
    c2 = (x * x + zs * zs - L1 * L1 - L2 * L2) / (2 * L1 * L2)
    if abs(c2) > 1:
        raise ValueError(f"{pata}: el pie quedaría fuera del alcance de la pata")
    q2 = math.acos(c2)
    q1 = math.atan2(x, -zs) - math.atan2(L2 * math.sin(q2), L1 + L2 * math.cos(q2))
    return [sy * a, q1, q2]


def rotacion(alabeo, cabeceo, guinada):
    """Matriz 3x3 (lista de filas) R = Rz · Ry · Rx."""
    cr, sr = math.cos(alabeo), math.sin(alabeo)
    cp, sp = math.cos(cabeceo), math.sin(cabeceo)
    cy, sy = math.cos(guinada), math.sin(guinada)
    return [[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
            [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
            [-sp, cp * sr, cp * cr]]


def pies(q12):
    """Los 4 centros de pie en base_link para los 12 ángulos (orden de los IDs)."""
    return [directa(p, q12[3 * k:3 * k + 3]) for k, p in enumerate(PATAS)]


def postura_base(pies_fijos, base):
    """12 ángulos para la pose de la base (x, y, z, alabeo, cabeceo, guiñada) con los pies quietos.

    pies_fijos: los 4 pies en el marco de la base INICIAL (lo que da pies(q_inicial)).
    Cada pie en el marco nuevo de la base es R^T · (p − t)."""
    x, y, z, ro, pi_, ya = base
    R = rotacion(ro, pi_, ya)
    q = []
    for k, p in enumerate(PATAS):
        d = (pies_fijos[k][0] - x, pies_fijos[k][1] - y, pies_fijos[k][2] - z)
        pb = [R[0][i] * d[0] + R[1][i] * d[1] + R[2][i] * d[2] for i in range(3)]   # R^T · d
        q += inversa(p, pb)
    return q


if __name__ == "__main__":
    import calibracion as cal
    q0 = cal.postura("de_pie")
    P = pies(q0)
    print("de pie, pies:", [tuple(round(v, 4) for v in p) for p in P])
    print("ida y vuelta:", max(abs(a - b) for a, b in zip(q0, postura_base(P, (0, 0, 0, 0, 0, 0)))))
    for base in ((0, 0, -0.02, 0, 0, 0), (0, 0, 0, 0, math.radians(6), 0), (0, 0, 0, math.radians(6), 0, 0)):
        q = postura_base(P, base)
        print(base, "->", [round(math.degrees(v), 1) for v in q[:3]], "(DI, grados)", cal.problemas(q) or "OK")
