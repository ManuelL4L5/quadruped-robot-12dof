# -*- coding: utf-8 -*-
"""Probeta de ajuste para el mecanismo D: asientos de rodamiento, agujeros de inserto, dos bielas de prueba y una tira de
ojos de biela.

Genera prueba_rodamientos.stl en esta carpeta (solo numpy). Cuatro cuerpos sueltos, para imprimir juntos en PETG, planos,
con el mismo perfil, material y orientación que las piezas de verdad (sin compensación XY ni de agujeros en el laminador):

1. Placa de 70 × 66 × 4 mm con tres filas de 5 agujeros pasantes:
     fila de arriba   684ZZ (⌀9), intermedios:  ⌀8,95  9,05  9,15  9,25  9,35
     fila del medio   684ZZ (⌀9):               ⌀8,9   9,0   9,1   9,2   9,3
     fila de abajo    inserto M3:               ⌀3,8   3,9   4,0   4,1   4,2
   Entre las dos filas de 684 se barre de 8,9 a 9,35 cada 0,05 mm. Debajo de cada agujero, su ⌀ en relieve (siete
   segmentos, 0,6 mm de alto), p. ej. «9.15». Un cuadrado en relieve marca la esquina de arriba a la izquierda.
   Las celdas son de 14 mm: entre asientos vecinos quedan 4,7–5,1 mm de pared y 2,35–2,55 hasta el borde de la celda,
   bastante más que los 2 mm del ojo de biela (⌀13 sobre ⌀9,05). Un asiento de la placa es más rígido que uno de biela,
   así que el ⌀ elegido en la placa hay que confirmarlo en la tira de ojos (3).
2. Dos bielas de prueba de 13 × 4 mm con dos asientos 684 (⌀ = 9 + ajuste del JSON) a Z_K y a L1 entre centros (las
   cotas que fija la impresión: biela corta y biela larga). El número en relieve es la distancia nominal.
3. Tira de ojos: tres celdas de 13 × 13 × 4 como el ojo de biela (2 mm de pared a cada lado del asiento), con asientos
   de ⌀9,0, 9,1 y 9,2, unidas por barras de 13 de ancho con el ⌀ en relieve a la izquierda de cada ojo.
L1 y Z_K se leen de mecanica/mecanismo_d.json (parametros.L1 y parametros.Z_K): hay que ejecutar antes mecanismo_d.py.
Si el JSON no está, usa Z_K = 53,47, L1 = 90 (patas de 90/95) y ajuste 0,05, y lo avisa.

Comprueba al final que cada cuerpo es cerrado: cada arista en exactamente dos caras, recorrida una vez en cada sentido.
Uso: python impresion/generar_prueba_rodamientos.py
"""
import json
import math
import os
import struct
from collections import Counter

import numpy as np

AQUI = os.path.dirname(os.path.abspath(__file__))
RUTA_JSON = os.path.join(os.path.dirname(AQUI), 'mecanica', 'mecanismo_d.json')
try:
    with open(RUTA_JSON, encoding='utf-8') as f:
        _P = json.load(f)['parametros']
    Z_K, L1, AJUSTE = float(_P['Z_K']), float(_P['L1']), float(_P['ajuste_asiento'])
    ORIGEN = RUTA_JSON
except (OSError, KeyError, ValueError):
    Z_K, L1, AJUSTE = 53.47, 90.0, 0.05
    ORIGEN = 'valores por defecto (no encontré mecanismo_d.json): ejecuta antes mecanica/mecanismo_d.py'

ESPESOR = 4.0                 # placa y bielas (como las bielas y brazos reales)
CELDA = 14.0                  # celda de cada agujero
FRANJA = 8.0                  # franja de la etiqueta bajo cada fila
K = 24                        # puntos por lado de celda (96 en cada círculo: error de cuerda < 0,005 mm)
RELIEVE = 0.6                 # alto de los números (3 capas de 0,2)
HUNDIDO = 0.2                 # los números entran 0,2 mm en la placa: el laminador los une
FILAS = [  # de abajo arriba: (nombre, diámetros). La fila de MR84ZZ ya no hace falta (todas las uniones llevan 684ZZ)
    ('inserto M3', [3.8, 3.9, 4.0, 4.1, 4.2]),
    ('684ZZ', [8.9, 9.0, 9.1, 9.2, 9.3]),
    ('684ZZ intermedios', [8.95, 9.05, 9.15, 9.25, 9.35]),
]
ANCHO_BIELA = 13.0            # ojo ⌀13 de la biela real: pared de 2 mm alrededor del asiento de ⌀9,05
OJOS = [9.0, 9.1, 9.2]        # asientos de la tira de ojos (pared de biela real)
BARRA_OJOS = 12.0             # barra entre ojos, con el ⌀ en relieve


def rotulo(D):
    """'9.15', '9.1', '8.9': dos decimales solo si hacen falta."""
    s = f'{D:.2f}'
    return s[:-1] if s.endswith('0') else s


# ------------------------------------------------------------------------------------------ malla 2D
class Malla2D:
    """Triángulos en el plano con vértices compartidos (las celdas vecinas reparten los mismos puntos de borde)."""

    def __init__(self):
        self.v, self.idx, self.t = [], {}, []

    def p(self, x, y):
        k = (round(x, 6), round(y, 6))
        if k not in self.idx:
            self.idx[k] = len(self.v)
            self.v.append(k)
        return self.idx[k]

    def tri(self, a, b, c):
        (ax, ay), (bx, by), (cx, cy) = self.v[a], self.v[b], self.v[c]
        area = (bx - ax) * (cy - ay) - (by - ay) * (cx - ax)
        if abs(area) < 1e-12:
            return
        self.t.append((a, b, c) if area > 0 else (a, c, b))


def borde_rect(x0, y0, x1, y1, nx, ny):
    """Puntos del borde en sentido antihorario desde (x0, y0): nx tramos en x y ny en y."""
    pts = [(x0 + (x1 - x0) * j / nx, y0) for j in range(nx)]
    pts += [(x1, y0 + (y1 - y0) * j / ny) for j in range(ny)]
    pts += [(x1 - (x1 - x0) * j / nx, y1) for j in range(nx)]
    pts += [(x0, y1 - (y1 - y0) * j / ny) for j in range(ny)]
    return pts


def celda_agujero(m, x0, y0, a, D):
    """Celda cuadrada de lado a con un agujero de diámetro D en el centro: anillo de cuadriláteros borde-círculo."""
    cx, cy, r = x0 + a / 2, y0 + a / 2, D / 2
    B = borde_rect(x0, y0, x0 + a, y0 + a, K, K)
    C = [(cx + r * math.cos(math.atan2(y - cy, x - cx)), cy + r * math.sin(math.atan2(y - cy, x - cx))) for x, y in B]
    n = len(B)
    for i in range(n):
        b0, b1 = m.p(*B[i]), m.p(*B[(i + 1) % n])
        c0, c1 = m.p(*C[i]), m.p(*C[(i + 1) % n])
        m.tri(b0, b1, c1)
        m.tri(b0, c1, c0)


def celda_llena(m, x0, y0, x1, y1, nx, ny):
    """Rectángulo sin agujero, en abanico desde el centro (vale porque es convexo)."""
    c = m.p((x0 + x1) / 2, (y0 + y1) / 2)
    B = borde_rect(x0, y0, x1, y1, nx, ny)
    for i in range(len(B)):
        m.tri(c, m.p(*B[i]), m.p(*B[(i + 1) % len(B)]))


def rejilla(m, x0, y0, x1, y1, nx, ny):
    """Rectángulo largo en rejilla de nx × ny tramos."""
    xs, ys = np.linspace(x0, x1, nx + 1), np.linspace(y0, y1, ny + 1)
    for i in range(nx):
        for j in range(ny):
            a, b = m.p(xs[i], ys[j]), m.p(xs[i + 1], ys[j])
            c, d = m.p(xs[i + 1], ys[j + 1]), m.p(xs[i], ys[j + 1])
            m.tri(a, b, c)
            m.tri(a, c, d)


def extruir(m, z0, z1):
    """Sólido cerrado: cara de arriba, cara de abajo y paredes en los bordes libres (contorno y agujeros)."""
    V = m.v
    caras = []
    for i, j, k in m.t:
        caras.append(((*V[i], z1), (*V[j], z1), (*V[k], z1)))
        caras.append(((*V[i], z0), (*V[k], z0), (*V[j], z0)))
    cuenta = Counter()
    for t in m.t:
        for a, b in ((t[0], t[1]), (t[1], t[2]), (t[2], t[0])):
            cuenta[tuple(sorted((a, b)))] += 1
    for t in m.t:
        for a, b in ((t[0], t[1]), (t[1], t[2]), (t[2], t[0])):
            if cuenta[tuple(sorted((a, b)))] == 1:          # borde libre: pared hacia fuera del sólido
                pa0, pb0, pb1, pa1 = (*V[a], z0), (*V[b], z0), (*V[b], z1), (*V[a], z1)
                caras += [(pa0, pb0, pb1), (pa0, pb1, pa1)]
    return caras


def caja(x0, y0, z0, x1, y1, z1):
    v = [(x0, y0, z0), (x1, y0, z0), (x1, y1, z0), (x0, y1, z0), (x0, y0, z1), (x1, y0, z1), (x1, y1, z1), (x0, y1, z1)]
    f = [(0, 2, 1), (0, 3, 2), (4, 5, 6), (4, 6, 7), (0, 1, 5), (0, 5, 4), (1, 2, 6), (1, 6, 5), (2, 3, 7), (2, 7, 6), (3, 0, 4), (3, 4, 7)]
    return [(v[a], v[b], v[c]) for a, b, c in f]


# ------------------------------------------------------------------------------------------ números en relieve
SEGMENTOS = {'0': 'abcdef', '1': 'bc', '2': 'abged', '3': 'abgcd', '4': 'fgbc', '5': 'afgcd', '6': 'afgedc', '7': 'abc',
             '8': 'abcdefg', '9': 'abcdfg'}
ALTO_D, ANCHO_D, TRAZO, EPS = 5.0, 3.0, 0.8, 0.05


def digito(x0, y0, ch, z0, z1):
    """Siete segmentos como cajas. Los verticales y el del medio se meten EPS para no compartir aristas con los otros
    (así cada caja es un cuerpo cerrado por sí mismo; el laminador une los solapes)."""
    h, w, t, e = ALTO_D, ANCHO_D, TRAZO, EPS
    seg = {'a': (0, h - t, w, h), 'd': (0, 0, w, t), 'g': (e, h / 2 - t / 2, w - e, h / 2 + t / 2),
           'b': (w - t, h / 2 + e, w - e, h - e), 'c': (w - t, e, w - e, h / 2 - e),
           'f': (e, h / 2 + e, t, h - e), 'e': (e, e, t, h / 2 - e)}
    caras = []
    for s in SEGMENTOS[ch]:
        a, b, c, d = seg[s]
        caras += caja(x0 + a, y0 + b, z0, x0 + c, y0 + d, z1)
    return caras


def texto(xc, yc, txt, z0, z1):
    """Número centrado en (xc, yc); el punto decimal es un cuadradito de TRAZO en la base."""
    paso_d, paso_p = ANCHO_D + 0.8, TRAZO + 0.8
    ancho = sum(paso_p if ch == '.' else paso_d for ch in txt) - 0.8
    x, y0 = xc - ancho / 2, yc - ALTO_D / 2
    caras = []
    for ch in txt:
        if ch == '.':
            caras += caja(x, y0, z0, x + TRAZO, y0 + TRAZO, z1)
            x += paso_p
        else:
            caras += digito(x, y0, ch, z0, z1)
            x += paso_d
    return caras


# ------------------------------------------------------------------------------------------ piezas
def placa():
    m = Malla2D()
    ncol = len(FILAS[0][1])
    alto_fila = FRANJA + CELDA
    rel = []
    for f, (_, Ds) in enumerate(FILAS):
        y_fr = f * alto_fila
        for c, Dm in enumerate(Ds):
            x0 = c * CELDA
            celda_llena(m, x0, y_fr, x0 + CELDA, y_fr + FRANJA, K, 8)
            celda_agujero(m, x0, y_fr + FRANJA, CELDA, Dm)
            rel += texto(x0 + CELDA / 2, y_fr + FRANJA / 2, rotulo(Dm), ESPESOR - HUNDIDO, ESPESOR + RELIEVE)
    ancho, alto = ncol * CELDA, len(FILAS) * alto_fila
    rel += caja(1.0, alto - 3.0, ESPESOR - HUNDIDO, 3.0, alto - 1.0, ESPESOR + RELIEVE)   # esquina de arriba a la izquierda
    return extruir(m, 0.0, ESPESOR), rel, (ancho, alto)


def biela(x0, y0, L, D):
    """Barra de ANCHO_BIELA con dos asientos de ⌀D a L entre centros: celdas cuadradas en los extremos y rejilla al medio."""
    m = Malla2D()
    a = ANCHO_BIELA
    celda_agujero(m, x0, y0, a, D)
    celda_agujero(m, x0 + L, y0, a, D)
    largo = L - a
    rejilla(m, x0 + a, y0, x0 + L, y0 + a, max(1, int(math.ceil(largo / 1.0))), K)
    rel = texto(x0 + a / 2 + L / 2, y0 + a / 2, f'{L:.2f}', ESPESOR - HUNDIDO, ESPESOR + RELIEVE)
    return extruir(m, 0.0, ESPESOR), rel


def tira_ojos(x0, y0, Ds, barra=BARRA_OJOS):
    """Barra de ANCHO_BIELA con un ojo (celda de ANCHO_BIELA, pared de 2 mm como el de la biela) por cada ⌀ de Ds; a la
    izquierda de cada ojo, un tramo de barra con su ⌀ en relieve."""
    m = Malla2D()
    a = ANCHO_BIELA
    rel = []
    x = x0
    for D in Ds:
        rejilla(m, x, y0, x + barra, y0 + a, max(1, int(math.ceil(barra / 1.0))), K)
        rel += texto(x + barra / 2, y0 + a / 2, rotulo(D), ESPESOR - HUNDIDO, ESPESOR + RELIEVE)
        celda_agujero(m, x + barra, y0, a, D)
        x += barra + a
    return extruir(m, 0.0, ESPESOR), rel


# ------------------------------------------------------------------------------------------ STL y comprobación
def guardar_stl(caras, ruta):
    with open(ruta, 'wb') as f:
        f.write(b'prueba de rodamientos e insertos - ra-cuadrupedo'.ljust(80, b' '))
        f.write(struct.pack('<I', len(caras)))
        for p, q, r in caras:
            p, q, r = np.array(p, float), np.array(q, float), np.array(r, float)
            n = np.cross(q - p, r - p)
            n = n / (np.linalg.norm(n) or 1)
            f.write(struct.pack('<12fH', *n, *p, *q, *r, 0))


def cerrado(caras):
    """(cerrado, n.º de aristas problemáticas, volumen): cada arista dirigida una vez y su opuesta una vez."""
    clave = lambda p: tuple(np.round(p, 4))  # noqa: E731
    dirigidas = Counter()
    for t in caras:
        for a, b in ((0, 1), (1, 2), (2, 0)):
            dirigidas[(clave(t[a]), clave(t[b]))] += 1
    malas = [e for e, c in dirigidas.items() if c != 1 or dirigidas.get((e[1], e[0]), 0) != 1]
    vol = sum(np.dot(np.array(t[0]), np.cross(np.array(t[1]), np.array(t[2]))) for t in caras) / 6
    return not malas, len(malas), vol


if __name__ == '__main__':
    cuerpo_placa, rel_placa, (ancho, alto) = placa()
    D684 = 9.0 + AJUSTE
    cuerpos = [('placa', cuerpo_placa)]
    y = -(ANCHO_BIELA + 6.0)
    biela_larga, rel_l = biela(0.0, y, L1, D684)
    biela_corta, rel_c = biela(0.0, y - (ANCHO_BIELA + 6.0), Z_K, D684)
    tira, rel_t = tira_ojos(0.0, y - 2 * (ANCHO_BIELA + 6.0), OJOS)
    cuerpos += [('biela de prueba L1', biela_larga), ('biela de prueba Z_K', biela_corta), ('tira de ojos', tira)]
    relieves = rel_placa + rel_l + rel_c + rel_t
    for nom, cs in cuerpos:
        ok, nmal, vol = cerrado(cs)
        print(f'{nom:22s} {len(cs):6d} triángulos · {"cerrado" if ok else "NO CERRADO"} ({nmal} aristas malas) · {vol / 1000:.2f} cm³')
    cajas = [relieves[i:i + 12] for i in range(0, len(relieves), 12)]
    malos = sum(0 if cerrado(c)[0] else 1 for c in cajas)
    print(f'relieves: {len(cajas)} cajas, {malos} no cerradas')
    todas = [t for _, cs in cuerpos for t in cs] + relieves
    P = np.array(todas).reshape(-1, 3)
    print('caja total (mm):', np.round(P.min(0), 2), np.round(P.max(0), 2))
    print(f'asientos de las bielas ⌀{D684:.2f}; entre centros L1 = {L1:.2f} y Z_K = {Z_K:.2f} mm (de {ORIGEN})')
    ruta = os.path.join(AQUI, 'prueba_rodamientos.stl')
    guardar_stl(todas, ruta)
    print(f'{len(todas)} triángulos → {ruta}')
