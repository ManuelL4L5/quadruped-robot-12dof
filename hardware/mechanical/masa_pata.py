# -*- coding: utf-8 -*-
"""Masa de las piezas impresas de una pata (mecanismo D): sin servos, rodamientos, insertos ni tornillería.

Lee mecanismo_d.json (lo genera mecanismo_d.py) y agrupa sus sub-cuerpos en las piezas que se imprimen de una vez
(mecanismo_d.html, tabla «Piezas impresas»). Para cada pieza:
  1. Volumen macizo: unión de sus sub-cuerpos menos agujeros, asientos de rodamiento, agujeros de inserto y avellanados.
     Se integra por franjas de y (todo es extrusión a lo largo de y) con el plano rasterizado a H_PLANO.
  2. Modelo FDM: vóxeles de H_VOXEL con las capas a lo largo del eje de impresión de la pieza. Es macizo lo que queda a
     menos de la banda de perímetros del borde de su capa (contorno y cada agujero) o a menos de CAPAS_TB capas de una
     cara de arriba o de abajo; el resto lleva el relleno. factor = volumen equivalente / volumen de los vóxeles;
     masa = densidad × volumen macizo × factor. La máxima es la maciza (relleno 100 %).
Formato de mecanismo_d.json (mecanismo_d.py, parte() y Pieza): 'contorno' es una lista de partes convexas, cada una el
casco convexo de sus círculos (s, n, r), rectángulos (s0, s1, n0, n1) y polígono; la pieza es la unión de sus partes,
extruida de y0 a y1. 'agujeros': círculo (centro, D) de y0 a y1 o, si no los da, pasante en la franja del sub-cuerpo;
tipo 'ventana' es una caja (x_r, y, z_r). 'insertos': agujero ⌀agujero_D × profundidad desde cara_y hacia el material.
El pie del JSON es solo la envolvente ⌀26: aquí se usa el de mecanica/pie_contacto.py (cúpula R13 + espiga ⌀14 × 8).
Uso: python mecanica/masa_pata.py   (después de mecanismo_d.py). Escribe mecanica/masa_pata.json.
"""
import json
import math
import os

import numpy as np
from scipy import ndimage

AQUI = os.path.dirname(os.path.abspath(__file__))

# ====================================================================== 1. MATERIAL E IMPRESIÓN
# Densidad del filamento, g/cm³:
#   PETG 1,27: Prusament PETG, hoja técnica de Prusa Polymers (ISO 1183). Otras marcas, 1,23–1,29: POR VERIFICAR.
#   PLA 1,25: Creality Hyper PLA (fichas de tienda). impresion/README.md usa un perfil de Hyper PLA, pero
#             mecanismo_d.html pide PETG en todo lo que toca un servo: solo se da como comparación.
#   TPU 1,21: TPU 95A; las hojas de los fabricantes dan 1,20–1,24.
DENSIDAD = {'PETG': 1.27, 'PLA': 1.25, 'TPU': 1.21}
# mecanismo_d.html, «Ajustes comunes»: capa de 0,2 y línea de 0,45; 6 perímetros (5 como mínimo); 5 capas arriba y abajo
CAPA, LINEA, LINEA_MIN = 0.2, 0.45, 0.42
PERIMETROS, PERIMETROS_MIN = 6, 5
CAPAS_TB = 5
AVELLANADO = dict(agujero=3.4, D_cabeza=6.3)   # M3 DIN 7991, cono de 90° (mecanismo_d.py, AVELLANADO_M3)
H_PLANO = 0.02                                 # mm, rasterizado del plano para el volumen macizo
H_VOXEL = 0.1                                  # mm, vóxel del modelo FDM (el soporte, más grande, va a 0,2)
N_CIRC = 256                                   # lados del polígono de cada círculo (con su misma área)
N_CONO = 12                                    # franjas del cono de cada avellanado
DESFASE = 0.0137                               # la rejilla no cae justo sobre las caras (evita empates)


def banda_perimetros(n, w, h=CAPA):
    """Grosor de n perímetros de ancho w. Las líneas se separan w − h·(1 − π/4) (PrusaSlicer/Orca, modo clásico)."""
    return n * w - (n - 1) * h * (1 - math.pi / 4)


# ====================================================================== 2. PIEZAS QUE SE IMPRIMEN
# Agrupación: mecanismo_d.html (tabla «Piezas impresas») y FISICAS de fusion/MecanismoRodillaD, salvo el muslo, que
# se imprime en tres (dos placas y el travesaño). eje: dirección de las capas en el marco de la pieza ('u' = x_r o s,
# 'v' = z_r o n, 'y'). relleno y perimetros: (recomendado, mínimo). 'restar': sub-cuerpos de otra pieza que se quitan.
TODO_MUSLO = ['muslo_placa_int', 'muslo_saliente_int', 'muslo_realce_int', 'muslo_placa_ext', 'muslo_realce_ext']
PIEZAS = [
    dict(id='soporte', nombre='Soporte (base, realce, pared, colgador, puente y puente bajo)',
         partes=['soporte_base', 'soporte_realce', 'soporte_pared', 'colgador', 'puente', 'puente_bajo'],
         eje='u', relleno=(0.40, 0.40), h_voxel=0.2, confianza='media',
         ajustes='de canto, cara trasera (x_r = −35,11) en la cama; 6 perímetros, gyroid 40 % (html: Soporte)',
         notas='Sin la unión a la horquilla o al servo de cadera ni los agujeros del ST3215 (POR VERIFICAR en el JSON): '
               'lo que se añada para eso sube la masa.'),
    dict(id='placa5', nombre='Placa exterior (placa 5) con sus bujes', partes=['placa5', 'placa5_buje_S', 'placa5_buje_H'],
         eje='y', relleno=(0.55, 0.50), ajustes='cara exterior (130,8) en la cama; 6 perímetros, gyroid 50–60 % (html: Placa 5)'),
    dict(id='manivela', nombre='Manivela del servo de rodilla', partes=['manivela', 'manivela_realce'],
         eje='y', relleno=(1.0, 1.0), ajustes='cara exterior (121,8) en la cama; relleno 100 % (html: Manivela)'),
    dict(id='balancin', nombre='Balancín doble (buje, brazo 2 con alma, realce, brazo 1)',
         partes=['balancin_buje', 'balancin_brazo2', 'balancin_realce2', 'balancin_brazo1'],
         eje='y', relleno=(1.0, 1.0), ajustes='cara exterior (121,8) en la cama; 6 perímetros, relleno 100 % (html: Balancín doble)'),
    dict(id='biela_larga', nombre='Biela larga en T', partes=['biela_larga', 'biela_larga_nervio'],
         eje='y', relleno=(1.0, 1.0), ajustes='cara interior (117,8) en la cama, nervio arriba; relleno 100 % (html: Biela larga)'),
    dict(id='biela_corta', nombre='Biela corta en T', partes=['biela_corta', 'biela_corta_nervio'],
         eje='y', relleno=(1.0, 1.0), ajustes='plana, nervio arriba; relleno 100 % (html: Biela corta)'),
    dict(id='muslo_placa_int', nombre='Muslo · placa interior (con saliente y realce)',
         partes=['muslo_placa_int', 'muslo_saliente_int', 'muslo_realce_int'],
         eje='y', relleno=(0.60, 0.60), ajustes='cara de fuera (63,0) en la cama; 6 perímetros, relleno 60 % (html: Placas del muslo)'),
    dict(id='muslo_placa_ext', nombre='Muslo · placa exterior (con realce)', partes=['muslo_placa_ext', 'muslo_realce_ext'],
         eje='y', relleno=(0.60, 0.60), ajustes='cara de fuera (109,3) en la cama; 6 perímetros, relleno 60 % (html: Placas del muslo)'),
    dict(id='muslo_travesano', nombre='Muslo · travesaño trasero (sin lo que ocupan los realces)', partes=['muslo_travesano'],
         restar=TODO_MUSLO, eje='v', relleno=(0.40, 0.25), confianza='media',
         ajustes='SUPUESTO (html: unión a las placas por decidir): tumbado sobre su cara de 42 × 38,3, 6 perímetros, relleno 25–40 %',
         notas='Bloque de 42 × 6 × 38,3 menos lo que ocupan los realces de las placas; sin pestañas ni tornillos de unión.'),
    dict(id='tibia', nombre='Tibia (brazos con su balancín, puente y tubo)',
         partes=['tibia_brazo_ext', 'tibia_brazo_int', 'tibia_union', 'tibia_tubo'], eje='y', relleno=(0.40, 0.25),
         confianza='media',
         ajustes='cara exterior del brazo exterior (117,3) en la cama, 6 perímetros (html: Tibia); relleno SUPUESTO 25–40 %',
         notas='Puente (6 × 20 × 58,8) y tubo (trapecio 20 → 13 × 50, 20 de grueso) son bloques macizos y esquemáticos en el '
               'JSON; pie_contacto.py dibuja la tibia hueca con paredes de 3 mm. El tubo es cerca de la mitad del volumen de la tibia.'),
]
# Avellanados (cono hasta ⌀6,3): cara de la cabeza de cada sub-cuerpo. Los del saliente siguen de la placa: sin cono.
#   placa interior del muslo: tornillos desde 63,0 hacia el disco pasivo (68,05); placa exterior: desde 109,3 hacia el
#   disco motriz (105,3); manivela: desde 121,8 hacia el disco (117,8); placa 5: desde 130,8 hacia el puente (126,8).
CARA_AVELLANADO = {'muslo_placa_int': 'y0', 'muslo_placa_ext': 'y1', 'manivela': 'y1', 'placa5': 'y1'}

# Pie de TPU (mecanica/pie_contacto.py): cúpula de R = 13 con centro en el del pie, espiga ⌀14 × 8 hacia la tibia y ojal
# de 2,2 × 2,45 para el pasador M2 transversal (de z = 4 − 1 − 0,25 − 0,2 = 2,55 a z = 5).
PIE = dict(R=13.0, D_esp=14.0, H_esp=8.0, ojal_ancho=2.2, ojal_z=(2.55, 5.0))
PIE_AJUSTES = dict(eje='c', relleno=(0.30, 0.25), perimetros=(4, 3),
                   texto='SUPUESTO (el html no da ajustes del pie): 4 perímetros, 5 capas, relleno 25–30 %')
# Extremo de la tibia con el alojamiento de la espiga (pie_contacto.py: la tibia llega a LUZ = 1 mm del centro del pie,
# paredes de 3 mm, alojamiento ⌀14,3 hasta z = 8,25). En el JSON el tubo acaba en s = L2 − 9 = 86. SUPUESTO: bloque de
# s = 86 a 94, 20 × 20 (el tubo mide 13 en el plano sagital y un alojamiento de ⌀14,3 no cabe), menos el alojamiento.
EXTREMO = dict(s=(86.0, 94.0), ancho_n=20.0, ancho_y=20.0, D_aloj=14.3, s_aloj=(86.75, 94.0))

# Masas supuestas hasta ahora en las cuentas de inercia (largo_90_95.py, M_MUSLO... escaladas a 90/95), en g
SUPUESTAS = dict(muslo=30.0 * 90 / 80, tibia=25.0 * 95 / 85, pie=5.0, biela_larga=5.0 * 90 / 80, biela_corta=5.0,
                 balancin_doble=6.0, manivela=4.0, soporte=15.0)


# ====================================================================== 3. GEOMETRÍA PLANA
def fmt(x, d=1):
    return f'{x:.{d}f}'.replace('.', ',').replace('-', '−')


def casco(P):
    """Casco convexo (cadena monótona), en sentido antihorario."""
    P = np.unique(np.round(np.asarray(P, float), 9), axis=0)
    P = P[np.lexsort((P[:, 1], P[:, 0]))]

    def cr(o, a, b):
        return (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0])
    lo, up = [], []
    for p in P:
        while len(lo) >= 2 and cr(lo[-2], lo[-1], p) <= 0:
            lo.pop()
        lo.append(p)
    for p in P[::-1]:
        while len(up) >= 2 and cr(up[-2], up[-1], p) <= 0:
            up.pop()
        up.append(p)
    return np.array(lo[:-1] + up[:-1])


def poligono_parte(parte):
    """Parte convexa del JSON -> polígono. Cada círculo es un polígono de N_CIRC lados con su misma área."""
    k = math.sqrt(2 * math.pi / (N_CIRC * math.sin(2 * math.pi / N_CIRC)))
    t = np.linspace(0, 2 * math.pi, N_CIRC, endpoint=False) + 0.01
    pts = [np.c_[s + k * r * np.cos(t), n + k * r * np.sin(t)] for s, n, r in parte.get('circulos') or []]
    pts += [np.array([[s0, n0], [s1, n0], [s1, n1], [s0, n1]], float) for s0, s1, n0, n1 in parte.get('rects') or []]
    if parte.get('poligono'):
        pts.append(np.asarray(parte['poligono'], float))
    return casco(np.vstack(pts))


def mascara_convexa(P, U, V):
    """Puntos (U[i], V[j]) dentro del polígono convexo P: intervalo en u de cada fila v."""
    A, B = P, np.roll(P, -1, axis=0)
    dv = B[:, 1] - A[:, 1]
    hor = np.abs(dv) < 1e-12
    t = (V[:, None] - A[None, :, 1]) / np.where(hor, 1.0, dv)[None, :]
    ok = (t >= 0) & (t <= 1) & ~hor[None, :]
    uu = A[None, :, 0] + t * (B[None, :, 0] - A[None, :, 0])
    lo, hi = np.where(ok, uu, np.inf).min(1), np.where(ok, uu, -np.inf).max(1)
    return (U[:, None] >= lo[None, :]) & (U[:, None] <= hi[None, :])


def mascara(d, U, V):
    """Máscara en el plano de un cuerpo o hueco: 'disco' (c, r), 'caja' (u, v) o 'cuerpo' (polígonos convexos)."""
    m = np.zeros((len(U), len(V)), bool)
    if d['tipo'] == 'disco':
        (cu, cv), r = d['c'], d['r']
        i0, i1 = np.searchsorted(U, [cu - r, cu + r])
        j0, j1 = np.searchsorted(V, [cv - r, cv + r])
        m[i0:i1, j0:j1] = (U[i0:i1, None] - cu) ** 2 + (V[None, j0:j1] - cv) ** 2 <= r * r
    elif d['tipo'] == 'caja':
        m = ((U >= d['u'][0]) & (U <= d['u'][1]))[:, None] & ((V >= d['v'][0]) & (V <= d['v'][1]))[None, :]
    else:
        for P in d['polys']:
            m |= mascara_convexa(P, U, V)
    return m


def dentro(cuerpos, u, v, y):
    """¿El punto (u, v, y) está dentro de alguno de los cuerpos?"""
    for c in cuerpos:
        if c['y0'] < y < c['y1'] and mascara(c, np.array([u]), np.array([v]))[0, 0]:
            return True
    return False


# ====================================================================== 4. CUERPOS Y HUECOS DE UNA PIEZA
def cuerpo(pj):
    return dict(tipo='cuerpo', id=pj['id'], polys=[poligono_parte(p) for p in pj['contorno']], y0=pj['y0'], y1=pj['y1'])


def huecos_de(pj, cuerpos):
    """Agujeros, asientos, insertos y avellanados de un sub-cuerpo, en el formato de mascara()."""
    H = []
    for a in pj['agujeros']:
        if a.get('tipo') == 'ventana':
            H.append(dict(tipo='caja', u=a['x_r'], v=a['z_r'], y0=a['y'][0], y1=a['y'][1], que='ventana'))
            continue
        y0, y1 = a.get('y0', pj['y0']), a.get('y1', pj['y1'])
        H.append(dict(tipo='disco', c=a['centro'], r=a['D'] / 2, y0=y0, y1=y1, que='agujero'))
        cara = CARA_AVELLANADO.get(pj['id'])
        if cara and 'avellanado' in a['funcion'] and 'y0' not in a:
            r0, r1, prof = AVELLANADO['agujero'] / 2, AVELLANADO['D_cabeza'] / 2, (AVELLANADO['D_cabeza'] - AVELLANADO['agujero']) / 2
            for k in range(N_CONO):            # franjas desde la cara hacia dentro; radio con el área media de la franja
                ra = r1 - (r1 - r0) * k / N_CONO
                rb = r1 - (r1 - r0) * (k + 1) / N_CONO
                re = math.sqrt((ra * ra + ra * rb + rb * rb) / 3)
                d0, d1 = prof * k / N_CONO, prof * (k + 1) / N_CONO
                ya, yb = (pj['y1'] - d1, pj['y1'] - d0) if cara == 'y1' else (pj['y0'] + d0, pj['y0'] + d1)
                H.append(dict(tipo='disco', c=a['centro'], r=re, y0=ya, y1=yb, que='avellanado'))
    for i in pj['insertos']:
        (u, v), cara = i['centro'], i['cara_y']
        haciadentro = -1 if dentro(cuerpos, u, v, cara - 0.01) else 1
        y0, y1 = sorted((cara, cara + haciadentro * i['profundidad']))
        H.append(dict(tipo='disco', c=i['centro'], r=i['agujero_D'] / 2, y0=y0, y1=y1, que='inserto'))
    return H


def montar(pieza, PZ):
    """(cuerpos, huecos) de una pieza impresa; 'restar' entra como hueco con la forma del otro sub-cuerpo."""
    cuerpos = [cuerpo(PZ[i]) for i in pieza['partes']]
    huecos = []
    for i in pieza['partes']:
        huecos += huecos_de(PZ[i], cuerpos)
    for i in pieza.get('restar', []):
        c = cuerpo(PZ[i])
        c['que'] = 'restar'
        huecos.append(c)
    return cuerpos, huecos


def caja_cuerpos(cuerpos):
    P = np.vstack([P for c in cuerpos for P in c['polys']])
    return P[:, 0].min(), P[:, 0].max(), P[:, 1].min(), P[:, 1].max(), min(c['y0'] for c in cuerpos), max(c['y1'] for c in cuerpos)


def ejes(a, b, h, margen=0):
    n = int(math.ceil((b - a) / h)) + 2 * margen + 1
    return a - margen * h + (np.arange(n) + DESFASE) * h


# ====================================================================== 5. VOLUMEN MACIZO (franjas de y)
def volumen(cuerpos, huecos, h=H_PLANO):
    """Volumen (mm³) de la unión de los cuerpos menos los huecos y área de la planta (mm², sin huecos)."""
    u0, u1, v0, v1, _, _ = caja_cuerpos(cuerpos)
    U, V = ejes(u0, u1, h, 2), ejes(v0, v1, h, 2)
    mc = [mascara(c, U, V) for c in cuerpos]
    planta = np.zeros_like(mc[0])
    for m in mc:
        planta |= m
    ys = sorted({c['y0'] for c in cuerpos} | {c['y1'] for c in cuerpos} | {x['y0'] for x in huecos} | {x['y1'] for x in huecos})
    ymin, ymax = min(c['y0'] for c in cuerpos), max(c['y1'] for c in cuerpos)
    ys = [y for y in ys if ymin - 1e-9 <= y <= ymax + 1e-9]
    vol = 0.0
    for ya, yb in zip(ys[:-1], ys[1:]):
        if yb - ya < 1e-9:
            continue
        ym = 0.5 * (ya + yb)
        act = [m for m, c in zip(mc, cuerpos) if c['y0'] < ym < c['y1']]
        if not act:
            continue
        m = np.logical_or.reduce(act)
        for x in huecos:
            if x['y0'] < ym < x['y1']:
                m &= ~mascara(x, U, V)
        vol += m.sum() * h * h * (yb - ya)
    return vol, planta.sum() * h * h


# ====================================================================== 6. MODELO FDM (vóxeles)
def ocupacion(cuerpos, huecos, h):
    """Vóxeles (u, v, y) ocupados: primero la unión de los cuerpos y después los huecos."""
    u0, u1, v0, v1, y0, y1 = caja_cuerpos(cuerpos)
    U, V, Y = ejes(u0, u1, h, 1), ejes(v0, v1, h, 1), ejes(y0, y1, h, 1)
    occ = np.zeros((len(U), len(V), len(Y)), bool)
    for c in cuerpos:
        k0, k1 = np.searchsorted(Y, [c['y0'], c['y1']])
        occ[:, :, k0:k1] |= mascara(c, U, V)[:, :, None]
    for x in huecos:
        k0, k1 = np.searchsorted(Y, [x['y0'], x['y1']])
        if k1 > k0:
            occ[:, :, k0:k1] &= ~mascara(x, U, V)[:, :, None]
    return occ


def factores_fdm(occ, h, eje, casos):
    """Para cada caso (banda de perímetros, grosor arriba/abajo, relleno): fracción de volumen equivalente.
    Un vóxel es núcleo (lleva relleno) si su centro está a más de la banda de perímetros del borde de su capa (distancia
    euclídea en la capa − h/2) y no hay hueco en las K capas de encima ni de debajo, K = grosor / h redondeado."""
    o = np.ascontiguousarray(np.moveaxis(occ, {'u': 0, 'v': 1, 'y': 2, 'c': 2}[eje], 0))
    n = o.shape[0]
    Ks = sorted({int(math.floor(c[1] / h + 0.5 - 1e-9)) for c in casos})
    n_occ, n_nuc = 0, [0] * len(casos)
    for k in range(n):
        capa = o[k]
        c = int(capa.sum())
        if c == 0:
            continue
        n_occ += c
        d = ndimage.distance_transform_edt(np.pad(capa, 1))[1:-1, 1:-1] * h - h / 2
        lejos = {K: (o[k - K:k + K + 1].all(axis=0) if k - K >= 0 and k + K < n else np.zeros_like(capa)) for K in Ks}
        for i, (t_per, t_tb, _) in enumerate(casos):
            n_nuc[i] += int((capa & lejos[int(math.floor(t_tb / h + 0.5 - 1e-9))] & (d >= t_per)).sum())
    return [dict(factor=1 - (1 - f) * nn / n_occ, nucleo=nn / n_occ) for (_, _, f), nn in zip(casos, n_nuc)]


def casos_de(relleno, perimetros=(PERIMETROS, PERIMETROS_MIN)):
    """(recomendado, mínimo): el mínimo con menos perímetros, línea de 0,42 y el relleno más bajo."""
    t_tb = CAPAS_TB * CAPA
    return [(banda_perimetros(perimetros[0], LINEA), t_tb, relleno[0]), (banda_perimetros(perimetros[1], LINEA_MIN), t_tb, relleno[1])]


# ====================================================================== 7. PIEZAS QUE NO ESTÁN (BIEN) EN EL JSON
def pie_tpu(h=H_VOXEL):
    """Pie de pie_contacto.py: volumen exacto y vóxeles (a, b en el plano, c a lo largo del eje del pie hacia la tibia)."""
    R, re, H = PIE['R'], PIE['D_esp'] / 2, PIE['H_esp']
    w, (z0, z1) = PIE['ojal_ancho'] / 2, PIE['ojal_z']
    cuerda = 2 * (w * math.sqrt(re * re - w * w) + re * re * math.asin(w / re))   # ∫ 2·√(re² − a²) da, |a| ≤ w
    vol = 2 / 3 * math.pi * R ** 3 + math.pi * re * re * H - cuerda * (z1 - z0)
    A = ejes(-R, R, h, 1)
    C = ejes(-R, H, h, 1)
    a, b, c = A[:, None, None], A[None, :, None], C[None, None, :]
    r2 = a * a + b * b
    occ = ((r2 + c * c <= R * R) & (c <= 0)) | ((r2 <= re * re) & (c >= 0) & (c <= H))
    occ &= ~((np.abs(a) <= w) & (c >= z0) & (c <= z1) & (r2 <= re * re))
    return vol, occ


def extremo_tibia(h=H_VOXEL):
    """Bloque supuesto del extremo de la tibia (s, n, y) menos el alojamiento de la espiga (eje a lo largo de s)."""
    (s0, s1), an, ay, ra, (sa0, sa1) = EXTREMO['s'], EXTREMO['ancho_n'], EXTREMO['ancho_y'], EXTREMO['D_aloj'] / 2, EXTREMO['s_aloj']
    vol = (s1 - s0) * an * ay - math.pi * ra * ra * (sa1 - sa0)
    S, N, Y = ejes(s0, s1, h, 1), ejes(-an / 2, an / 2, h, 1), ejes(-ay / 2, ay / 2, h, 1)
    s, n, y = S[:, None, None], N[None, :, None], Y[None, None, :]
    occ = (s >= s0) & (s <= s1) & (np.abs(n) <= an / 2) & (np.abs(y) <= ay / 2)
    occ &= ~((s >= sa0) & (n * n + y * y <= ra * ra))
    return vol, occ


# ====================================================================== 8. CÁLCULO
def resultado(pid, nombre, material, partes, vol_env, vol, planta, fs, ajustes, fuente, confianza, notas=''):
    rho = DENSIDAD[material] / 1000.0                     # g/mm³
    return dict(id=pid, nombre=nombre, material=material, partes=partes, area_planta_mm2=round(planta, 1),
                volumen_envolvente_cm3=round(vol_env / 1000, 3), volumen_macizo_cm3=round(vol / 1000, 3),
                huecos_cm3=round((vol_env - vol) / 1000, 3), factor_fdm=round(fs[0]['factor'], 3),
                factor_fdm_min=round(fs[1]['factor'], 3), fraccion_nucleo=round(fs[0]['nucleo'], 3),
                masa_g=round(rho * vol * fs[0]['factor'], 2), masa_min_g=round(rho * vol * fs[1]['factor'], 2),
                masa_max_g=round(rho * vol, 2), ajustes=ajustes, fuente=fuente, confianza=confianza, notas=notas)


def pieza_json(pieza, PZ, nombre_extra=''):
    cuerpos, huecos = montar(pieza, PZ)
    restas = [x for x in huecos if x.get('que') == 'restar']
    vol_env, planta = volumen(cuerpos, restas)
    vol, _ = volumen(cuerpos, huecos)
    h = pieza.get('h_voxel', H_VOXEL)
    fs = factores_fdm(ocupacion(cuerpos, huecos, h), h, pieza['eje'], casos_de(pieza['relleno']))
    materiales = {PZ[i]['material'] for i in pieza['partes']}
    assert len(materiales) == 1, materiales
    return resultado(pieza['id'] + nombre_extra, pieza['nombre'], materiales.pop(), pieza['partes'], vol_env, vol, planta, fs,
                     pieza['ajustes'], 'mecanismo_d.json (sub-cuerpos ' + ', '.join(pieza['partes']) + '); ajustes: mecanismo_d.html, tabla «Piezas impresas»',
                     pieza.get('confianza', 'alta'), pieza.get('notas', ''))


def main():
    with open(os.path.join(AQUI, 'mecanismo_d.json'), encoding='utf-8') as f:
        J = json.load(f)
    PZ = {p['id']: p for p in J['piezas']}
    PZ_T = dict(PZ)
    PZ_T.update({p['id']: p for p in J['piezas_traseras_distintas']})
    usadas = {i for p in PIEZAS for i in p['partes']} | {'pie'}
    sin_usar = [p['id'] for p in J['piezas'] if p['tipo'] == 'impresa' and p['id'] not in usadas]
    assert not sin_usar, f'piezas impresas del JSON sin agrupar: {sin_usar}'

    R = [pieza_json(p, PZ) for p in PIEZAS]
    sop_t = pieza_json(PIEZAS[0], PZ_T, '_trasera')
    sop_t['nombre'] += ', pata trasera (base hasta x_r = +35,11)'
    # pie de TPU y extremo de la tibia (no están bien en el JSON)
    vol, occ = pie_tpu()
    fs = factores_fdm(occ, H_VOXEL, 'c', casos_de(PIE_AJUSTES['relleno'], PIE_AJUSTES['perimetros']))
    env = PZ['pie']
    vol_json = math.pi * (env['contorno'][0]['circulos'][0][2]) ** 2 * (env['y1'] - env['y0'])
    vol_env = 2 / 3 * math.pi * PIE['R'] ** 3 + math.pi * (PIE['D_esp'] / 2) ** 2 * PIE['H_esp']
    pie = resultado('pie', 'Pie de TPU (cúpula R13 + espiga ⌀14 × 8)', 'TPU', ['pie (solo envolvente en el JSON)'],
                    vol_env, vol, math.pi * PIE['R'] ** 2, fs, PIE_AJUSTES['texto'],
                    'mecanica/pie_contacto.py (R, D_ESP, H_ESP, ojal); el JSON solo da la envolvente ⌀26', 'media',
                    f'El JSON lo da como cilindro envolvente ⌀26 × 26 ({fmt(vol_json / 1000, 2)} cm³) y Fusion como esfera ⌀26 '
                    f'({fmt(4 / 3 * math.pi * 13 ** 3 / 1000, 2)} cm³): ninguno es la pieza real.')
    vol, occ = extremo_tibia()
    fs = factores_fdm(occ, H_VOXEL, 'y', casos_de((0.40, 0.25)))
    ext = resultado('tibia_extremo', 'Tibia · extremo con el alojamiento del pie (SUPUESTO)', 'PETG', ['(no está en el JSON)'],
                    (EXTREMO['s'][1] - EXTREMO['s'][0]) * EXTREMO['ancho_n'] * EXTREMO['ancho_y'], vol,
                    (EXTREMO['s'][1] - EXTREMO['s'][0]) * EXTREMO['ancho_n'], fs,
                    'como la tibia; bloque de s = 86 a 94, 20 × 20, menos el alojamiento ⌀14,3 × 7,25',
                    'SUPUESTO a partir de mecanica/pie_contacto.py (LUZ, ANCHO_TIBIA, PARED, D_ESP + 0,3, Z_TECHO)', 'baja',
                    'El tubo del JSON acaba en s = 86 con 13 de ancho; la tibia real llega a s = 94 y el alojamiento de ⌀14,3 '
                    'pide ensancharla. Forma sin decidir.')
    R += [pie, ext]

    def total(lista):
        return {k: round(sum(r[k] for r in lista), 1) for k in ('masa_g', 'masa_min_g', 'masa_max_g')} | \
               dict(volumen_macizo_cm3=round(sum(r['volumen_macizo_cm3'] for r in lista), 2))
    delantera = R
    trasera = [sop_t] + R[1:]
    solo_json = [r for r in R if r['id'] not in ('pie', 'tibia_extremo')]
    mecanismo = [r for r in R if r['id'] in ('soporte', 'placa5', 'manivela', 'balancin', 'biela_larga', 'biela_corta')]
    out = dict(
        meta=dict(titulo='Masa de las piezas impresas de una pata (mecanismo D)', generado_por='mecanica/masa_pata.py',
                  lee='mecanica/mecanismo_d.json', unidades='g, cm³, mm²',
                  alcance='Desde el disco del servo de abducción hacia fuera, solo lo impreso que tiene geometría en el JSON, '
                          'más el pie y el extremo de la tibia. NO incluye la horquilla de abducción (no está en el JSON), '
                          'servos, rodamientos, insertos, tornillería ni los 2 pasadores de posición ⌀3.'),
        modelo_fdm=dict(densidad_g_cm3=DENSIDAD, capa_mm=CAPA, linea_mm=[LINEA_MIN, LINEA], perimetros=[PERIMETROS_MIN, PERIMETROS],
                        banda_perimetros_mm=dict(recomendada=round(banda_perimetros(PERIMETROS, LINEA), 3),
                                                 minima=round(banda_perimetros(PERIMETROS_MIN, LINEA_MIN), 3),
                                                 pie=round(banda_perimetros(4, LINEA), 3)),
                        capas_arriba_abajo=CAPAS_TB, grosor_arriba_abajo_mm=CAPAS_TB * CAPA, voxel_mm=H_VOXEL, voxel_soporte_mm=0.2,
                        plano_mm=H_PLANO,
                        nota='masa = densidad × volumen macizo × factor; masa_min con 5 perímetros de 0,42 y el relleno más bajo; '
                             'masa_max = maciza. Con PLA (1,25) todo baja un 1,6 %.'),
        piezas=R, piezas_traseras_distintas=[sop_t],
        totales=dict(pata_delantera=total(delantera), pata_trasera=total(trasera), solo_json_delantera=total(solo_json),
                     mecanismo_delantera=total(mecanismo),
                     cuatro_patas=dict(masa_g=round(2 * total(delantera)['masa_g'] + 2 * total(trasera)['masa_g'], 1),
                                       masa_min_g=round(2 * total(delantera)['masa_min_g'] + 2 * total(trasera)['masa_min_g'], 1),
                                       masa_max_g=round(2 * total(delantera)['masa_max_g'] + 2 * total(trasera)['masa_max_g'], 1))),
        supuestas_hasta_ahora_g=dict(SUPUESTAS, fuente='mecanica/largo_90_95.py (M_MUSLO, M_TIBIA, M_PIE, M_BIELA, M_BALANCIN_DOBLE, '
                                                         'M_MANIVELA, M_SOPORTE), muslo, tibia y biela larga escalados a 90/95'))
    with open(os.path.join(AQUI, 'masa_pata.json'), 'w', encoding='utf-8') as f:
        json.dump(out, f, ensure_ascii=False, indent=1)

    # ---------------------------------------------------------------- tabla
    print(f'Modelo FDM: PETG {fmt(DENSIDAD["PETG"], 2)} g/cm³, TPU {fmt(DENSIDAD["TPU"], 2)}; capa {fmt(CAPA)}; '
          f'{PERIMETROS} perímetros de {fmt(LINEA, 2)} = {fmt(banda_perimetros(PERIMETROS, LINEA), 2)} mm '
          f'(mín. {PERIMETROS_MIN} de {fmt(LINEA_MIN, 2)} = {fmt(banda_perimetros(PERIMETROS_MIN, LINEA_MIN), 2)}); '
          f'{CAPAS_TB} capas arriba/abajo = {fmt(CAPAS_TB * CAPA)} mm\n')
    cab = f'{"pieza":<34}{"V env":>8}{"V maciz":>9}{"núcleo":>8}{"factor":>8}{"masa":>8}{"mín":>7}{"máx":>7}  ajustes'
    print(cab + '\n' + '-' * len(cab))
    for r in R + [sop_t]:
        print(f'{r["id"]:<34}{fmt(r["volumen_envolvente_cm3"], 2):>8}{fmt(r["volumen_macizo_cm3"], 2):>9}'
              f'{fmt(100 * r["fraccion_nucleo"], 0) + " %":>8}{fmt(r["factor_fdm"], 2):>8}{fmt(r["masa_g"]):>8}'
              f'{fmt(r["masa_min_g"]):>7}{fmt(r["masa_max_g"]):>7}  {r["ajustes"][:70]}')
    print('-' * len(cab) + '\n(volúmenes en cm³, masas en g; núcleo = fracción que lleva relleno; máx = maciza)\n')
    T = out['totales']
    for k, txt in (('mecanismo_delantera', 'mecanismo (soporte, placa 5, manivela, balancín, bielas)'),
                   ('solo_json_delantera', 'todo lo del JSON (sin pie ni extremo)'),
                   ('pata_delantera', 'PATA DELANTERA (con pie y extremo)'), ('pata_trasera', 'PATA TRASERA (con pie y extremo)'),
                   ('cuatro_patas', 'cuatro patas (2 + 2)')):
        t = T[k]
        print(f'{txt:<58} {fmt(t["masa_g"]):>7} g   ({fmt(t["masa_min_g"])} – {fmt(t["masa_max_g"])})')
    print(f'\nSupuesto hasta ahora (largo_90_95.py): muslo {fmt(SUPUESTAS["muslo"])} g, tibia {fmt(SUPUESTAS["tibia"])}, '
          f'pie {fmt(SUPUESTAS["pie"])}, soporte {fmt(SUPUESTAS["soporte"])}, balancín doble {fmt(SUPUESTAS["balancin_doble"])}, '
          f'manivela {fmt(SUPUESTAS["manivela"])}, bielas {fmt(SUPUESTAS["biela_larga"])} + {fmt(SUPUESTAS["biela_corta"])}')
    print(os.path.join(AQUI, 'masa_pata.json'))
    return out


if __name__ == '__main__':
    main()
