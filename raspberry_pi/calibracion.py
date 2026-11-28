#!/usr/bin/env python3
"""Conversión entre los ángulos del URDF y los pasos de los 12 servos del cuadrúpedo.

Orden de las 12 articulaciones = orden de los IDs y del URDF:
    DI (1 abd, 2 cadera, 3 rodilla), DD (4, 5, 6), TI (7, 8, 9), TD (10, 11, 12)
    di_abd_joint, di_cadera_joint, di_rodilla_joint, dd_abd_joint, ...

Ángulos del URDF (rad): abd + = pie hacia afuera; q1 (cadera) + = pie hacia delante; q2 (rodilla)
relativa al muslo. Mecanismo de rodilla D: el servo de rodilla mueve la manivela
theta1 = q1 + q2 + 53,5°, y la manivela horizontal (theta1 = 90°) es el paso 2048.

    | Pata | Abducción    | Cadera      | Rodilla              |   k = 4096 / 360 pasos por grado
    | DI   | 2048 − k·abd | 2048 + k·q1 | 2048 + k·(θ1 − 90°)  |
    | DD   | 2048 + k·abd | 2048 − k·q1 | 2048 − k·(θ1 − 90°)  |
    | TI   | 2048 + k·abd | 2048 + k·q1 | 2048 + k·(θ1 − 90°)  |
    | TD   | 2048 − k·abd | 2048 − k·q1 | 2048 − k·(θ1 − 90°)  |

Fuente: RA-Proyecto-Pruebas-Banco, «Sentidos de + por pata» (13-11); la abducción DD se confirmó en la
cuna el 17-11. Las abducciones en 2048 son la pata vertical aproximada (falta afinarlas).

Límites y posturas: de modelo/robot.yaml si está (copia de ra_proyecto_ws), si no los de abajo.

    python3 calibracion.py      # comprobación: posturas en pasos e ida y vuelta
"""
import math
import os

PATAS = ("di", "dd", "ti", "td")
TIPOS = ("abd", "cadera", "rodilla")
NOMBRES = [f"{p}_{t}_joint" for p in PATAS for t in TIPOS]
K = 4096 / (2 * math.pi)          # pasos por rad
CENTRO = 2048
DESFASE = math.radians(53.5)      # phi + beta del mecanismo D
SIGNO = {                         # (abducción, cadera, rodilla)
    "di": (-1, +1, +1),
    "dd": (+1, -1, -1),
    "ti": (+1, +1, +1),
    "td": (-1, -1, -1),
}

LIMITES = {"abd": (-0.4608, 0.4608), "cadera": (-1.7453, 0.7854), "rodilla": (0.7854, 2.3038)}
LIM_TIBIA = (math.radians(-13.5), math.radians(86.5))   # q1 + q2 (mecanismo D)
POSES = {"de_pie": (0.0, -0.6981, 1.3528), "agachado": (0.0, -0.95, 1.85), "echado": (0.0, -1.2125, 2.3038)}

_yaml = os.path.join(os.path.dirname(os.path.abspath(__file__)), "modelo", "robot.yaml")
try:
    import yaml
    with open(_yaml, encoding="utf-8") as f:
        _P = yaml.safe_load(f)
    LIMITES = {k: tuple(v) for k, v in _P["limites"].items()}
    POSES = {k: tuple(v) for k, v in _P["poses"].items()}
    LIM_TIBIA = tuple(math.radians(v) for v in _P["rodilla_d"]["limite_tibia_grados"])
    DESFASE = math.radians(_P["rodilla_d"]["phi_grados"] + _P["rodilla_d"]["beta_grados"])
except Exception:  # sin PyYAML o sin la copia del modelo: valen los de arriba
    pass


def a_pasos(q):
    """12 ángulos del URDF (rad) -> 12 pasos enteros, en el orden de los IDs."""
    pasos = []
    for k, p in enumerate(PATAS):
        abd, q1, q2 = q[3 * k:3 * k + 3]
        sa, sc, sr = SIGNO[p]
        th1 = q1 + q2 + DESFASE
        pasos += [round(CENTRO + sa * K * abd), round(CENTRO + sc * K * q1),
                  round(CENTRO + sr * K * (th1 - math.pi / 2))]
    return pasos


def a_angulos(pasos):
    """12 pasos -> 12 ángulos del URDF (rad)."""
    q = []
    for k, p in enumerate(PATAS):
        pa, pc, pr = pasos[3 * k:3 * k + 3]
        sa, sc, sr = SIGNO[p]
        q1 = (pc - CENTRO) / (sc * K)
        th1 = (pr - CENTRO) / (sr * K) + math.pi / 2
        q += [(pa - CENTRO) / (sa * K), q1, th1 - DESFASE - q1]
    return q


def problemas(q):
    """Límites del URDF y del mecanismo de rodilla que no cumple q (lista vacía si está bien)."""
    malos = []
    for i, nombre in enumerate(NOMBRES):
        lo, hi = LIMITES[TIPOS[i % 3]]
        if not lo <= q[i] <= hi:
            malos.append(f"{nombre} = {math.degrees(q[i]):.1f}° fuera de [{math.degrees(lo):.1f}, {math.degrees(hi):.1f}]")
    for k, p in enumerate(PATAS):
        s = q[3 * k + 1] + q[3 * k + 2]
        if not LIM_TIBIA[0] <= s <= LIM_TIBIA[1]:
            malos.append(f"{p}: cadera + rodilla = {math.degrees(s):.1f}° fuera del límite del mecanismo D")
    return malos


def postura(nombre):
    """Postura con nombre de robot.yaml, igual en las 4 patas (12 ángulos)."""
    return list(POSES[nombre]) * 4


if __name__ == "__main__":
    print(f"robot.yaml: {'leído' if os.path.exists(_yaml) else 'no está, valen los valores por defecto'}")
    print(f"rodilla máx. {math.degrees(LIMITES['rodilla'][1]):.1f}°")
    for n in POSES:
        q = postura(n)
        p = a_pasos(q)
        vuelta = max(abs(a - b) for a, b in zip(q, a_angulos(p)))
        print(f"{n:9s} DI {p[0:3]}  DD {p[3:6]}  TI {p[6:9]}  TD {p[9:12]}  "
              f"ida y vuelta {math.degrees(vuelta):.3f}°  {'OK' if not problemas(q) else problemas(q)}")
