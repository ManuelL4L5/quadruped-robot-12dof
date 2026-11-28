"""Planificación geométrica del CoM en la marcha (sin dinámica): cuánto va el cuerpo hacia atrás por ciclo
según el orden, el margen, el largo del paso y si se prohíbe ir hacia atrás."""
import itertools
import math

import numpy as np

PIES0 = {"di": (0.1, 0.085), "dd": (0.1, -0.085), "ti": (-0.1, 0.085), "td": (-0.1, -0.085)}
ORDENES = {"diagonal": ("di", "td", "dd", "ti"), "lateral": ("ti", "di", "td", "dd")}


def semiplanos(V):
    """Normales hacia adentro y desplazamientos: n·x >= b para cada borde."""
    c = np.mean(V, axis=0)
    out = []
    for a, b in zip(V, V[1:] + V[:1]):
        t = b - a
        n = np.array([-t[1], t[0]]) / np.linalg.norm(t)
        if n @ (c - a) < 0:
            n = -n
        out.append((n, n @ a))
    return out


def objetivo(p, V, margen, solo_adelante):
    """Punto más cercano a p con margen en el triángulo V (y x >= p[0] si solo_adelante), por fuerza bruta
    sobre una grilla fina (es solo para comparar)."""
    H = semiplanos(V)
    xs = p[0] + np.linspace(-0.15, 0.15, 601)
    ys = np.linspace(-0.12, 0.12, 481)
    X, Y = np.meshgrid(xs, ys)
    ok = np.ones_like(X, bool)
    for n, b in H:
        ok &= n[0] * X + n[1] * Y - b >= margen
    if solo_adelante:
        ok &= X >= p[0] - 1e-9
    if not ok.any():
        return None
    d = (X - p[0]) ** 2 + (Y - p[1]) ** 2
    d[~ok] = np.inf
    k = np.unravel_index(np.argmin(d), d.shape)
    return np.array([X[k], Y[k]])


def simular(orden, margen, largo, solo_adelante, ciclos=4):
    pies = {k: np.array(v, float) for k, v in PIES0.items()}
    com = np.array([0.0, -0.006 * 0])
    atras = adelante = lateral = 0.0
    for ciclo in range(ciclos):
        for p in ORDENES[orden]:
            V = [pies[q] for q in ("di", "dd", "td", "ti") if q != p]
            nuevo = objetivo(com, V, margen, solo_adelante)
            if nuevo is None:
                return None
            d = nuevo - com
            if ciclo >= 1:                      # régimen
                atras += max(-d[0], 0.0)
                adelante += max(d[0], 0.0)
                lateral += abs(d[1])
            com = nuevo
            pies[p] = pies[p] + np.array([largo, 0.0])
    n = ciclos - 1
    return atras / n, adelante / n, lateral / n


for orden, margen, largo, solo in itertools.product(("diagonal", "lateral"), (0.03, 0.04), (0.03, 0.05, 0.07), (False, True)):
    r = simular(orden, margen, largo, solo)
    etiqueta = f"{orden:8s} margen {1000 * margen:.0f} mm, paso {100 * largo:.0f} cm, {'solo adelante' if solo else 'libre':13s}"
    if r is None:
        print(etiqueta, ": no hay punto con ese margen")
    else:
        print(etiqueta, f": por ciclo, atrás {1000 * r[0]:5.0f} mm, adelante {1000 * r[1]:5.0f} mm, de costado {1000 * r[2]:5.0f} mm")
