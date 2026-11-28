# -*- coding: utf-8 -*-
"""Segunda probeta de asientos 684ZZ: ojos de biela redondos, como los de las bielas reales.

Por qué hace falta: en la probeta del 2026-10-28 (PETG-CF, perfil calibrado) el rodamiento entró en el ⌀9,15 y en el
⌀9,2 de la placa, pero no en el ⌀9,2 de la tira de ojos. El G-code de los dos agujeros es idéntico (pared exterior de
0,42 a ⌀9,18), así que no es un parámetro: es la pared alrededor. En la placa, el laminador pone 5 líneas regulares
(0,42 + 4 × 0,45). Las celdas de la tira son cuadradas: la pared mide 1,9 mm en los lados y casi 5 mm en las esquinas.
Arachne cambia de 5 a 7 líneas alrededor del agujero, con tramos de ancho variable (0,29 a 0,6 mm; el de 0,29 es más
fino que la boquilla), y justo en los lados estrechos es donde el agujero se cierra.

Los ojos reales son redondos (⌀13, pared uniforme), así que se prueban tal cual, en PETG-CF, planos, con el perfil
«0.16mm Pata RA PETG-CF» y sin compensación XY ni de agujeros en el laminador:

1. Cinco extremos de biela sueltos: ojo ⌀13 (R_OJO) + barra de 8 mm de ancho (2 × MEDIO_ANCHO_BIELA) y 4 mm de
   espesor, con asientos de ⌀9,15, 9,2, 9,25, 9,3 y 9,35. El ⌀ va en relieve sobre la barra.
2. Un anillo suelto ⌀14 (R_BUJE) con asiento de ⌀9,15: la pared de 2,5 mm del buje del balancín doble.

Uso: python impresion/generar_prueba_ojos.py  → impresion/prueba_ojos.stl
"""
import math
import os

import numpy as np

from generar_prueba_rodamientos import (ESPESOR, HUNDIDO, RELIEVE, Malla2D, caja, cerrado, extruir, guardar_stl,
                                        rotulo, texto)

AQUI = os.path.dirname(os.path.abspath(__file__))
R_OJO = 6.5                   # mecanismo_d.py: ojo de biela (684, ⌀9, pared 2)
MEDIO_ANCHO_BIELA = 4.0       # mecanismo_d.py: biela de 8 de ancho en los extremos
R_BUJE = 7.0                  # mecanismo_d.py: buje del balancín doble (684, ⌀9, pared 2,5)
OJOS = [9.15, 9.2, 9.25, 9.3, 9.35]
D_BUJE = 9.15
N = 128                       # tramos por círculo: error de cuerda < 0,002 mm
LARGO_BARRA = 17.0            # cabe el rótulo (12,2 mm) sin pisar el ojo
PASO_Y = 19.0                 # 13 de ojo + 6 de separación


def anillo(cx, cy, R, r):
    """Corona circular cerrada de ESPESOR entre r y R."""
    m = Malla2D()
    for i in range(N):
        a0, a1 = 2 * math.pi * i / N, 2 * math.pi * (i + 1) / N
        o0, o1 = m.p(cx + R * math.cos(a0), cy + R * math.sin(a0)), m.p(cx + R * math.cos(a1), cy + R * math.sin(a1))
        i0, i1 = m.p(cx + r * math.cos(a0), cy + r * math.sin(a0)), m.p(cx + r * math.cos(a1), cy + r * math.sin(a1))
        m.tri(i0, o0, o1)
        m.tri(i0, o1, i1)
    return extruir(m, 0.0, ESPESOR)


def extremo_biela(cy, D):
    """Ojo centrado en (0, cy) y barra hacia -x. La barra entra en la pared del ojo (el laminador une el solape) y acaba
    a 4,8 mm del centro, fuera del asiento (r ≤ 4,675)."""
    fin = -4.8
    barra = caja(fin - LARGO_BARRA, cy - MEDIO_ANCHO_BIELA, 0.0, fin, cy + MEDIO_ANCHO_BIELA, ESPESOR)
    rel = texto(fin - LARGO_BARRA / 2 - 0.6, cy, rotulo(D), ESPESOR - HUNDIDO, ESPESOR + RELIEVE)
    return anillo(0.0, cy, R_OJO, D / 2), barra, rel


if __name__ == '__main__':
    cuerpos, relieves = [], []
    for k, D in enumerate(OJOS):
        ojo, barra, rel = extremo_biela(k * PASO_Y, D)
        cuerpos += [(f'ojo ⌀{rotulo(D)}', ojo), (f'barra ⌀{rotulo(D)}', barra)]
        relieves += rel
    cuerpos.append((f'buje ⌀{rotulo(D_BUJE)}', anillo(R_OJO + 6.0 + R_BUJE, 2 * PASO_Y, R_BUJE, D_BUJE / 2)))
    for nom, cs in cuerpos:
        ok, nmal, vol = cerrado(cs)
        print(f'{nom:14s} {len(cs):5d} triángulos · {"cerrado" if ok else "NO CERRADO"} ({nmal} aristas malas) · {vol / 1000:.2f} cm³')
    cajas = [relieves[i:i + 12] for i in range(0, len(relieves), 12)]
    print(f'relieves: {len(cajas)} cajas, {sum(0 if cerrado(c)[0] else 1 for c in cajas)} no cerradas')
    todas = [t for _, cs in cuerpos for t in cs] + relieves
    P = np.array(todas).reshape(-1, 3)
    print('caja total (mm):', np.round(P.min(0), 2), np.round(P.max(0), 2))
    ruta = os.path.join(AQUI, 'prueba_ojos.stl')
    guardar_stl(todas, ruta)
    print(f'{len(todas)} triángulos → {ruta}')
