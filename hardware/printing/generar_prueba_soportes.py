# -*- coding: utf-8 -*-
"""Pieza de prueba para afinar la cara que apoya sobre soportes (Creality Print, Ender-3 V3 Plus).

Es una «L» chica: un pilar de 12 × 25 mm y, arriba, una placa de 3 mm que vuela 33 mm en el aire,
con el patrón de agujeros del horn del servo (uno central de 6,2 mm y cuatro de 2,2 mm en un
círculo de 16 mm). La cara de abajo de la placa sale sobre soportes, como la brida de la horquilla.

Genera prueba_soportes.stl en esta carpeta. Se corre con un Python que tenga numpy y scipy.
"""
import os
import struct

import numpy as np
from scipy.spatial import Delaunay

AQUI = os.path.dirname(os.path.abspath(__file__))
LARGO, ANCHO = 45.0, 25.0          # placa (mm)
Z0, Z1 = 12.0, 15.0                # placa: de 12 a 15 mm de altura
PILAR = (12.0, ANCHO, 13.0)        # pilar: 12 × 25 mm, hasta 13 mm (se solapa 1 mm con la placa)
CENTRO = (31.0, ANCHO / 2)
AGUJEROS = [(CENTRO[0], CENTRO[1], 3.1)] + [
    (CENTRO[0] + 8 * np.cos(np.radians(a)), CENTRO[1] + 8 * np.sin(np.radians(a)), 1.1) for a in (45, 135, 225, 315)]


def placa_con_agujeros():
    """Triángulos (x, y) de la cara superior: rectángulo menos los círculos, con Delaunay."""
    pts = []
    for x in np.linspace(0, LARGO, 46):
        pts += [(x, 0.0), (x, ANCHO)]
    for y in np.linspace(0, ANCHO, 26)[1:-1]:
        pts += [(0.0, y), (LARGO, y)]
    for cx, cy, r in AGUJEROS:
        n = 48 if r > 2 else 24
        pts += [(cx + r * np.cos(t), cy + r * np.sin(t)) for t in np.linspace(0, 2 * np.pi, n, endpoint=False)]
    for x in np.arange(0.75, LARGO, 1.5):
        for y in np.arange(0.75, ANCHO, 1.5):
            if all(np.hypot(x - cx, y - cy) > r + 0.6 for cx, cy, r in AGUJEROS):
                pts.append((x, y))
    pts = np.array(pts)
    tri = Delaunay(pts).simplices
    cent = pts[tri].mean(axis=1)
    fuera = np.zeros(len(tri), bool)
    for cx, cy, r in AGUJEROS:
        fuera |= np.hypot(cent[:, 0] - cx, cent[:, 1] - cy) < r
    tri = tri[~fuera]
    # sentido antihorario visto desde arriba
    a, b, c = pts[tri[:, 0]], pts[tri[:, 1]], pts[tri[:, 2]]
    area = (b[:, 0] - a[:, 0]) * (c[:, 1] - a[:, 1]) - (b[:, 1] - a[:, 1]) * (c[:, 0] - a[:, 0])
    tri[area < 0] = tri[area < 0][:, [0, 2, 1]]
    return pts, tri


def extruir(pts, tri, z0, z1):
    """Sólido cerrado: cara de arriba, cara de abajo y paredes en los bordes libres."""
    caras = []
    for i, j, k in tri:
        caras.append(((*pts[i], z1), (*pts[j], z1), (*pts[k], z1)))
        caras.append(((*pts[i], z0), (*pts[k], z0), (*pts[j], z0)))
    cuenta = {}
    for t in tri:
        for a, b in ((t[0], t[1]), (t[1], t[2]), (t[2], t[0])):
            cuenta[tuple(sorted((a, b)))] = cuenta.get(tuple(sorted((a, b))), 0) + 1
    for t in tri:
        for a, b in ((t[0], t[1]), (t[1], t[2]), (t[2], t[0])):
            if cuenta[tuple(sorted((a, b)))] == 1:      # borde libre: pared hacia afuera
                pa0, pb0, pb1, pa1 = (*pts[a], z0), (*pts[b], z0), (*pts[b], z1), (*pts[a], z1)
                caras += [(pa0, pb0, pb1), (pa0, pb1, pa1)]
    return caras


def caja(x0, y0, z0, x1, y1, z1):
    v = [(x0, y0, z0), (x1, y0, z0), (x1, y1, z0), (x0, y1, z0), (x0, y0, z1), (x1, y0, z1), (x1, y1, z1), (x0, y1, z1)]
    f = [(0, 2, 1), (0, 3, 2), (4, 5, 6), (4, 6, 7), (0, 1, 5), (0, 5, 4), (1, 2, 6), (1, 6, 5), (2, 3, 7), (2, 7, 6), (3, 0, 4), (3, 4, 7)]
    return [(v[a], v[b], v[c]) for a, b, c in f]


def guardar_stl(caras, ruta):
    with open(ruta, 'wb') as f:
        f.write(b'prueba de soportes - ra-cuadrupedo'.ljust(80, b' '))
        f.write(struct.pack('<I', len(caras)))
        for p, q, r in caras:
            p, q, r = np.array(p), np.array(q), np.array(r)
            n = np.cross(q - p, r - p)
            n = n / (np.linalg.norm(n) or 1)
            f.write(struct.pack('<12fH', *n, *p, *q, *r, 0))


pts, tri = placa_con_agujeros()
caras = extruir(pts, tri, Z0, Z1) + caja(0, 0, 0, *PILAR)
ruta = os.path.join(AQUI, 'prueba_soportes.stl')
guardar_stl(caras, ruta)
print(f'{len(caras)} triángulos → {ruta}')
