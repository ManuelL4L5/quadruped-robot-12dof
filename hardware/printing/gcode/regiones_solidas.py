# Regiones de relleno solido interno por objeto y capa. Sirve para ver si un objeto sin giroide esta al
# 100 % o si su interior es tan chico que el laminador lo pasa a solido (minimum_sparse_infill_area).
# Una region > 15 mm2 que dura mas capas que las de techo + piso (6 + 5) solo puede ser solida por densidad.
# Uso: python -I regiones_solidas.py <gcode>
import collections
import math
import sys

UMBRAL_MM2 = 15.0     # minimum_sparse_infill_area del G-code
SEP = 0.45 - 0.16 * (1 - math.pi / 4)   # separacion entre lineas solidas (ancho 0,45, capa 0,16)
JUNTAR = 0.6          # mm: lineas mas cerca que esto son de la misma region


def leer(ruta):
    obj = tipo = None
    z = 0.0
    x = y = None
    segs = collections.defaultdict(lambda: collections.defaultdict(list))   # obj -> z -> segmentos
    zs = collections.defaultdict(set)                                        # obj -> z con extrusion
    with open(ruta, encoding='utf-8', errors='replace') as f:
        for ln in f:
            if ln[0] == ';':
                if ln.startswith('; printing object '):
                    obj = ln[18:].split(' id:')[0].strip()
                elif ln.startswith('; stop printing object'):
                    obj = None
                elif ln.startswith(';TYPE:'):
                    tipo = ln[6:].strip()
                elif ln.startswith(';Z:'):
                    z = round(float(ln[3:]), 3)
                continue
            if not (ln.startswith('G1 ') or ln.startswith('G0 ') or ln.startswith('G2 ') or ln.startswith('G3 ')):
                continue
            nx, ny, e = x, y, 0.0
            for p in ln.split(';')[0].split()[1:]:
                c = p[0]
                if c == 'X':
                    nx = float(p[1:])
                elif c == 'Y':
                    ny = float(p[1:])
                elif c == 'E':
                    e = float(p[1:])
            if obj and e > 0 and x is not None and (nx != x or ny != y):
                zs[obj].add(z)
                if tipo == 'Internal solid infill':
                    segs[obj][z].append((x, y, nx, ny))
            x, y = nx, ny
    return segs, zs


def d_punto_seg(px, py, s):
    x0, y0, x1, y1 = s
    dx, dy = x1 - x0, y1 - y0
    l2 = dx * dx + dy * dy
    t = 0.0 if l2 == 0 else max(0.0, min(1.0, ((px - x0) * dx + (py - y0) * dy) / l2))
    return math.hypot(px - (x0 + t * dx), py - (y0 + t * dy))


def cerca(a, b):
    if (max(a[0], a[2]) + JUNTAR < min(b[0], b[2]) or max(b[0], b[2]) + JUNTAR < min(a[0], a[2]) or
            max(a[1], a[3]) + JUNTAR < min(b[1], b[3]) or max(b[1], b[3]) + JUNTAR < min(a[1], a[3])):
        return False
    return min(d_punto_seg(a[0], a[1], b), d_punto_seg(a[2], a[3], b),
               d_punto_seg(b[0], b[1], a), d_punto_seg(b[2], b[3], a)) < JUNTAR


def regiones(ss):
    padre = list(range(len(ss)))

    def raiz(i):
        while padre[i] != i:
            padre[i] = padre[padre[i]]
            i = padre[i]
        return i

    for i in range(len(ss)):
        for j in range(i + 1, len(ss)):
            if cerca(ss[i], ss[j]):
                padre[raiz(i)] = raiz(j)
    area = collections.Counter()
    for i, s in enumerate(ss):
        area[raiz(i)] += math.hypot(s[2] - s[0], s[3] - s[1]) * SEP
    return sorted(area.values(), reverse=True)


segs, zs = leer(sys.argv[1])
for obj in sorted(zs):
    capas = sorted(zs[obj])
    grandes = []                                   # indices de capa con una region > umbral
    amax = 0.0
    for k, z in enumerate(capas):
        a = regiones(segs[obj].get(z, []))
        if a and a[0] > UMBRAL_MM2:
            grandes.append(k)
        if a:
            amax = max(amax, a[0])
    tramo = mejor = 0
    ini = fin = None
    for i, k in enumerate(grandes):
        tramo = tramo + 1 if i and k == grandes[i - 1] + 1 else 1
        if tramo > mejor:
            mejor, fin = tramo, k
            ini = k - tramo + 1
    zona = f' (z {capas[ini]:.2f} a {capas[fin]:.2f})' if mejor else ''
    print(f'{obj}: {len(capas)} capas, z {capas[0]:.2f} a {capas[-1]:.2f} | capas con region solida > '
          f'{UMBRAL_MM2:.0f} mm2: {len(grandes)} | tramo seguido mas largo: {mejor}{zona} | '
          f'region mayor: {amax:.0f} mm2')
