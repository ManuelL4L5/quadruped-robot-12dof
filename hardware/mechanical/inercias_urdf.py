# -*- coding: utf-8 -*-
"""Masa, centro de masas e inercia por eslabón del URDF del cuadrúpedo (solo lectura del repo).

Genera mecanica/inercias.json, de donde salen las masas e inercias de config/robot.yaml del paquete ROS 2
ra_cuadrupedo_description (2026-10-17). La tibia va SIN la cúpula del pie, que es un eslabón aparte.
Al pesar las piezas reales, ajustar las masas aquí o en masa_pata.json, correr de nuevo y copiar a robot.yaml.
    python inercias_urdf.py

Marco de base_link: origen en el centro del cuerpo a la altura de los ejes de abducción; x adelante, y izquierda, z arriba.
Pata DI (delantera izquierda). Marcos de eslabón en la pose cero del URDF (pata recta hacia abajo), paralelos a base_link:
  abd   : origen en el eje de abducción (100, 45, 0) mm
  muslo : origen en el eje de cadera, en el plano de la pata (100, 85, -30) mm
  tibia : origen en el eje de rodilla (100, 85, -120) mm (muslo recto hacia abajo)
Las piezas del mecanismo que se agrupan en un eslabón se colocan donde están en la pose DE PIE (q1 = -40°, q2 = 77,5°),
expresadas en el marco de su eslabón, porque la pose recta (q2 = 0) queda fuera del rango de uso (q2 de 59 a 145°).
"""
import json
import math
import os
import sys
import types

import numpy as np

sys.dont_write_bytecode = True
REPO = r'D:\Repos\ra-cuadrupedo\mecanica'
sys.modules.setdefault('scipy', types.ModuleType('scipy'))
sys.modules['scipy'].ndimage = types.SimpleNamespace()
sys.path.insert(0, REPO)
import masa_pata as mp  # noqa: E402  (solo se usan montar(), caja_cuerpos(), ejes(), mascara())

J = json.load(open(os.path.join(REPO, 'mecanismo_d.json'), encoding='utf-8'))
M = json.load(open(os.path.join(REPO, 'masa_pata.json'), encoding='utf-8'))
PZ = {p['id']: p for p in J['piezas']}
PZ_T = dict(PZ)
PZ_T.update({p['id']: p for p in J['piezas_traseras_distintas']})
MASA = {p['id']: p['masa_g'] for p in M['piezas']}
MASA_T = {p['id']: p['masa_g'] for p in M['piezas_traseras_distintas']}
POSE = J['cinematica']['poses']['de_pie']
Q1, Q12, TH, TH1 = POSE['q1'], POSE['q1'] + POSE['q2'], POSE['theta'], POSE['theta1']
H = np.array(POSE['H']); S = np.array(POSE['S']); B1 = np.array(POSE['B1'])
R = J['parametros']['RC']
ABD_Y, PATA_Y, HZ = 45.0, 85.0, -30.0           # mecanismo_d.json ejes; plano de la pata y = 85 (largo_90_95.py Y_PATA)
H_VOX = 0.25


def e(a):
    a = math.radians(a); return np.array([math.sin(a), -math.cos(a)])


def p(a):
    a = math.radians(a); return np.array([math.cos(a), math.sin(a)])


# ------------------------------------------------------------------ componentes: (nombre, masa_g, centro_mm(3), I_propia_g·mm² (3x3))
def caja(nombre, m, c, d):
    a, b, h = d
    return (nombre, m, np.array(c, float), np.diag([m * (b * b + h * h), m * (a * a + h * h), m * (a * a + b * b)]) / 12.0)


def punto(nombre, m, c):
    return (nombre, m, np.array(c, float), np.zeros((3, 3)))


def cil(nombre, m, c, r, l, eje):
    i_ax, i_tr = m * r * r / 2, m * (3 * r * r + l * l) / 12
    I = np.diag([i_tr] * 3); k = 'xyz'.index(eje); I[k, k] = i_ax
    return (nombre, m, np.array(c, float), I)


def nube(nombre, m, P):
    """Pieza impresa como nube de vóxeles (N x 3, mm) con densidad uniforme escalada a su masa FDM."""
    c = P.mean(0); d = P - c
    I = m / len(P) * (np.eye(3) * (d * d).sum() - d.T @ d) + np.eye(3) * m * H_VOX ** 2 / 6
    return (nombre, m, c, I)


def voxeles(pieza_id, partes, tabla, restar=()):
    pieza = dict(id=pieza_id, partes=partes, restar=list(restar))
    cuerpos, huecos = mp.montar(pieza, tabla)
    u0, u1, v0, v1, y0, y1 = mp.caja_cuerpos(cuerpos)
    U, V, Y = mp.ejes(u0, u1, H_VOX, 1), mp.ejes(v0, v1, H_VOX, 1), mp.ejes(y0, y1, H_VOX, 1)
    occ = np.zeros((len(U), len(V), len(Y)), bool)
    for c in cuerpos:
        k0, k1 = np.searchsorted(Y, [c['y0'], c['y1']]); occ[:, :, k0:k1] |= mp.mascara(c, U, V)[:, :, None]
    for x in huecos:
        k0, k1 = np.searchsorted(Y, [x['y0'], x['y1']])
        if k1 > k0:
            occ[:, :, k0:k1] &= ~mp.mascara(x, U, V)[:, :, None]
    i, j, k = np.nonzero(occ)
    return U[i], V[j], Y[k]


def a_sagital(u, v, origen, ang):
    """(s, n) locales de un grupo -> (x, z) absolutos."""
    E, Pp = e(ang), p(ang)
    return origen[0] + u * E[0] + v * Pp[0], origen[1] + u * E[1] + v * Pp[1]


def en_abd(x, y, z):          # absoluto (DI) -> marco abd (H está en x = 100, z = -30)
    return np.c_[x - H[0], y - ABD_Y, z - 0.0]


def en_local_rot(u, v, y, off_s=0.0, off_n=0.0, z0=0.0):
    """Grupo que gira con el eslabón: (s, n) -> marco del eslabón en pose cero (x = n, z = -s)."""
    return np.c_[v + off_n, y - PATA_Y, -(u + off_s) + z0]


def pata(trasera=False):
    tab = PZ_T if trasera else PZ
    m = MASA_T if trasera else MASA
    abd, muslo, tibia = [], [], []
    # ---------------- impresas del grupo fijo (soporte y placa 5): (x_r, z_r) relativos a H
    for pid, partes in (('soporte', ['soporte_base', 'soporte_realce', 'soporte_pared', 'colgador', 'puente', 'puente_bajo']),
                        ('placa5', ['placa5', 'placa5_buje_S', 'placa5_buje_H'])):
        u, v, y = voxeles(pid, partes, tab)
        mm = m.get(pid + '_trasera', MASA[pid]) if trasera else MASA[pid]
        abd.append(nube(pid, mm, en_abd(H[0] + u, y, H[1] + v)))
    # ---------------- mecanismo agrupado en abd (pose de pie)
    u, v, y = voxeles('balancin', ['balancin_buje', 'balancin_brazo2', 'balancin_realce2', 'balancin_brazo1'], tab)
    x, z = a_sagital(u, v, H, TH); abd.append(nube('balancin_doble', MASA['balancin'], en_abd(x, y, z)))
    u, v, y = voxeles('manivela', ['manivela', 'manivela_realce'], tab)
    x, z = a_sagital(u, v, S, TH1); abd.append(nube('manivela', MASA['manivela'], en_abd(x, y, z)))
    u, v, y = voxeles('biela_corta', ['biela_corta', 'biela_corta_nervio'], tab)
    x, z = a_sagital(u, v, B1, 180.0); abd.append(nube('biela_corta', MASA['biela_corta'], en_abd(x, y, z)))
    # ---------------- compradas del eslabón abd
    sx = -1 if trasera else 1
    abd.append(caja('servo_cadera ST3215', 55.0, (0, 85 - ABD_Y, HZ + 12.5), (24.72, 35.0, 45.22)))
    xr = 12.5 if trasera else -12.5
    abd.append(caja('servo_rodilla ST3215 (echado)', 55.0, (xr, 97.5 - ABD_Y, HZ + 53.47), (45.22, 35.0, 24.72)))
    abd.append(cil('disco+buje servo rodilla', 3.5, (0, 116.4 - ABD_Y, HZ + 53.47), 9.6, 2.8, 'y'))
    abd.append(cil('disco+buje servo abduccion', 3.5, (sx * 18.9, 0, 0), 9.6, 2.8, 'x'))
    # horquilla: geometría simplificada de despiece_cuerpo.html l.404-408 (DI, marco del cuerpo), 30 g
    hb = []
    for xa in ((79.05, 83.05), (120.3, 124.3)):
        hb += [(xa, (33, 68), (-12, 12)), (xa, (60, 72), (-44, -12))]
    hb += [((79.05, 124.3), (64, 104), (-44, -40.1))]
    vol = [(a[1] - a[0]) * (b[1] - b[0]) * (c[1] - c[0]) for a, b, c in hb]
    for (a, b, c), vv in zip(hb, vol):
        cx = (a[0] + a[1]) / 2 - 100.0
        abd.append(caja('horquilla (SUPUESTO, geometría del despiece)', 30.0 * vv / sum(vol),
                        (sx * cx, (b[0] + b[1]) / 2 - ABD_Y, (c[0] + c[1]) / 2), (a[1] - a[0], b[1] - b[0], c[1] - c[0])))
    hq = sum(c[1] * c[2] for c in abd if c[0].startswith('horquilla')) / 30.0
    abd.append(punto('tornilleria de montaje horquilla y servos (SUPUESTO)', 6.0, hq))
    # ferretería D del eslabón abd (19,77 g): ver reparto en el informe
    Bc = B1 - H; Mc = np.array(POSE['M']) - H
    abd += [punto('eje del balancin: hombro 16 + 2x684 + 5 arandelas + 2 insertos', 5.02 + 0.64, (0, 120 - ABD_Y, HZ)),
            punto('684 apoyo manivela (placa 5)', 1.0, (0, 125.3 - ABD_Y, HZ + 53.47)),
            punto('4 avellanados M3x10 + insertos del puente', 3.42, (-24.5, 125 - ABD_Y, HZ + 39)),
            punto('2 pasadores impresos placa 5 (B: 0,2 g)', 0.2, (-24.5, 125 - ABD_Y, HZ + 39)),
            punto('manivela: 4 avellanados + hombro 6 + arandelas + inserto', 3.96, (0, 120 - ABD_Y, HZ + 53.47)),
            punto('biela corta: 2x684 + 2 hombros + arandelas (B1)', 2.865, (Bc[0], 124.3 - ABD_Y, HZ + Bc[1])),
            punto('biela corta: 2x684 + 2 hombros + arandelas (M)', 2.865, (Mc[0], 124.3 - ABD_Y, HZ + Mc[1]))]
    # ---------------- muslo
    for pid, partes, restar in (('muslo_placa_int', ['muslo_placa_int', 'muslo_saliente_int', 'muslo_realce_int'], ()),
                                ('muslo_placa_ext', ['muslo_placa_ext', 'muslo_realce_ext'], ()),
                                ('muslo_travesano', ['muslo_travesano'], mp.TODO_MUSLO)):
        u, v, y = voxeles(pid, partes, tab, restar)
        muslo.append(nube(pid, MASA[pid], en_local_rot(u, v, y)))
    d = TH - Q1                                     # biela larga: origen B2 = H + r·e(θ), ángulo q1
    off_s, off_n = R * math.cos(math.radians(d)), R * math.sin(math.radians(d))
    u, v, y = voxeles('biela_larga', ['biela_larga', 'biela_larga_nervio'], tab)
    muslo.append(nube('biela_larga', MASA['biela_larga'], en_local_rot(u, v, y, off_s, off_n)))
    muslo += [cil('disco+buje servo cadera', 3.5, (0, 103.9 - PATA_Y, 0), 9.6, 2.8, 'y'),
              punto('4 avellanados placa int', 1.72, (0, 65 - PATA_Y, 0)),
              punto('4 avellanados placa ext', 1.72, (0, 107.3 - PATA_Y, 0)),
              punto('2 insertos M3x6 rodilla', 0.65, (0, 86 - PATA_Y, -90)),
              punto('biela larga: 684 + hombro + arandelas (B2)', 2.865, (off_n, 121 - PATA_Y, -off_s)),
              punto('biela larga: 684 + hombro + arandelas (T)', 2.865, (off_n, 121 - PATA_Y, -off_s - 90))]
    # ---------------- tibia (origen K)
    u, v, y = voxeles('tibia', ['tibia_brazo_ext', 'tibia_brazo_int', 'tibia_union', 'tibia_tubo'], tab)
    tibia.append(nube('tibia (JSON)', MASA['tibia'], en_local_rot(u, v, y)))
    tibia.append(caja('tibia extremo (SUPUESTO, masa_pata.py EXTREMO)', 2.5, (0, 0, -90), (20, 20, 8)))
    # pie TPU: cúpula R13 (centro en s = 95) + espiga ⌀14 x 8 hacia la rodilla; centroide de pie_tpu()
    R13, re_, He = 13.0, 7.0, 8.0
    v_cup, v_esp = 2 / 3 * math.pi * R13 ** 3, math.pi * re_ ** 2 * He
    c_cup, c_esp = -3 * R13 / 8, He / 2           # hacia la rodilla positivo
    cpie = (v_cup * c_cup + v_esp * c_esp) / (v_cup + v_esp)
    # REVISOR: sin el pie TPU (el URDF lo pone como eslabon aparte)
    tibia += [punto('rodilla: 2x684 + 2 hombros + arandelas (ext)', 2.865, (0, 113 - PATA_Y, 0)),
              punto('rodilla: 2x684 + 2 hombros + arandelas (int)', 2.865, (0, 59 - PATA_Y, 0)),
              punto('inserto T', 0.32, (-3.99, 115 - PATA_Y, -19.6)),
              punto('FSR 400 + pasador M2 (SUPUESTO)', 0.75, (0, 0, -89))]
    return abd, muslo, tibia


def cuerpo():
    B = []
    for sx in (1, -1):
        for sy in (1, -1):
            B.append(caja('servo abduccion ST3215', 55.0, (sx * 100, sy * 32.5, 0), (35.0, 45.22, 24.72)))
    # bandeja 78,7 g (despiece l.302-318), repartida por volumen
    piezas = [((-76, 76), (-60, 60), (-17.5, -15), 1), ((-57, 57), (-21, 21), (-17.5, -15), -1),
              ((-76, 76), (57.5, 60), (-15, 13), 1), ((-76, 76), (-60, -57.5), (-15, 13), 1),
              ((73.5, 76), (-60, 60), (-15, 13), 1), ((-76, -73.5), (-60, 60), (-15, 13), 1),
              ((73.5, 76), (-16, 16), (-6, 10), -1), ((-76, -73.5), (-16, 16), (-6, 10), -1),
              ((-73.5, 73.5), (54.5, 57.5), (10, 13), 1), ((-73.5, 73.5), (-57.5, -54.5), (10, 13), 1)]
    B += reparte('bandeja', 78.7, piezas)
    for sx in (1, -1):
        mx = (lambda a, b: (a, b)) if sx > 0 else (lambda a, b: (-b, -a))
        cu = [(mx(76, 79), (-60, 60), (-15, 13), 1), (mx(76, 79), (-16, 16), (-6, 10), -1),
              (mx(79, 84), (8, 18), (9.4, 15.4), 1), (mx(79, 84), (-18, -8), (9.4, 15.4), 1), (mx(79, 84), (-18, 18), (-16, -10), 1),
              (mx(84, 117.5), (-26, 26), (12.4, 15.4), 1), (mx(84, 117.5), (-26, 26), (-16, -12.4), 1),
              (mx(117.5, 120), (-20, 20), (-16, 15.4), 1), (mx(120, 121), (-20, 20), (12.4, 15.4), 1)]
        B += reparte('cuna', 27.1, cu)
        B.append(caja('detalles del cuerpo no dibujados (SUPUESTO)', 15.0, (sx * 100, 0, 0), (45, 52, 31)))
    B += reparte('trampilla', 17.5, [((-63, 64), (-24, 24), (-20.5, -17.5), 1), ((-54, 54), (18.5, 20.5), (-17.5, -12), 1),
                                     ((-54, 54), (-20.5, -18.5), (-17.5, -12), 1)])
    B += reparte('cubierta', 36.8, [((-73.5, 73.5), (-57.5, 57.5), (13, 15.5), 1)])
    B += reparte('tapa', 122.4, [((-124.3, 124.3), (-60, 60), (50, 52), 1),
                                 ((-74, 74), (57.5, 60), (13, 50), 1), ((-74, 74), (-60, -57.5), (13, 50), 1),
                                 ((74, 124.3), (57.5, 60), (26, 50), 1), ((74, 124.3), (-60, -57.5), (26, 50), 1),
                                 ((-124.3, -74), (57.5, 60), (26, 50), 1), ((-124.3, -74), (-60, -57.5), (26, 50), 1),
                                 ((121.8, 124.3), (-60, 60), (28, 50), 1), ((-124.3, -121.8), (-60, 60), (28, 50), 1)])
    B += [caja('Raspberry Pi 5 + microSD', 47.0, (1.5, 0, 29.0), (88, 56, 7)),
          caja('Active Cooler', 29.0, (-4, 0, 31.85), (40, 40, 9.5)),
          caja('ESP32-S3 + zocalo', 14.0, (11.35, 42.7, 21.15), (62.7, 25.4, 11.3)),
          caja('IMU ICM-20948', 3.0, (0, 0, 16.6), (26, 15, 2.7)),
          caja('Bus Servo Adapter IZQ', 16.0, (0, 37.5, -10), (42, 33, 5)),
          caja('Bus Servo Adapter DER', 16.0, (0, -37.5, -10), (42, 33, 5)),
          caja('Matek BEC12S-PRO', 5.0, (43.5, -42, -12.25), (35, 24, 5.5)),
          caja('nodo WAGO', 16.0, (-67, 0, -10), (12, 28, 10.4)),
          caja('alarma BX100', 10.0, (-40, -51.5, -1.5), (36, 11, 25)),
          caja('XT60', 3.5, (-54, 27, -10), (16, 8, 8)),
          caja('portafusible 30 A', 8.0, (-70, 23, -10), (8, 14, 7)),
          caja('portafusible F2', 4.0, (42, 48, -8), (16, 8, 7))]
    for c in ((-43, 55, 7), (7, -55, 7), (-63, 13, 1), (-63, -13, 1)):
        B.append(caja('fusible de pata', 4.0, c, (14, 4, 6)))
    for c in ((-48, -30, -6), (56, 38, -6), (99.16, 2.54, 30), (111.86, -2.54, 30), (-99.16, -2.54, 30), (-111.86, 2.54, 30), (-31, -31, 20)):
        B.append(cil('condensador 1000 uF', 16.0 / 7, c, 5, 20, 'z'))
    B += [caja('hub delantero', 8.5, (101.7, 0, 22), (38.1, 43.2, 8)), caja('hub trasero', 8.5, (-101.7, 0, 22), (38.1, 43.2, 8)),
          caja('cableado (SUPUESTO repartido)', 54.5, (0, 0, 5), (220, 110, 40)),
          caja('cables USB (SUPUESTO)', 27.0, (10, -5, 12), (60, 60, 30)),
          caja('espuma + velcro', 5.0, (0, 0, -12), (108, 36, 30)),
          caja('consumibles', 6.0, (0, 0, 5), (200, 110, 40))]
    for x in (-64, 64):
        for y in (-46, 46):
            B.append(cil('separador M3x35 laton', 4.98, (x, y, 32.75), 2.75, 35, 'z'))
    for x in (-39, 19):
        for y in (-24.5, 24.5):
            B.append(punto('separador Pi M2,5x10', 7.76 / 4, (x, y, 20.5)))
    B += [punto('separadores adaptadores', 1.75, (0, 37.5, -13.5)), punto('separadores adaptadores', 1.75, (0, -37.5, -13.5)),
          punto('tornillo de mano', 2.0, (61, 12, -16)), punto('tornillo de mano', 2.0, (61, -12, -16)),
          punto('insertos del cuerpo', 4.86, (0, 0, 0))]
    for sx in (1, -1):
        for y in (-28, 28):
            for z in (-9, 7):
                B.append(punto('M3x10 cuna', 0.927, (sx * 71.75, y, z)))
    for x in (-66, 66):
        for y in (-53, 53):
            B.append(punto('M3x8 cubierta', 0.843, (x, y, 16.4)))
    for x in (-64, 64):
        for y in (-46, 46):
            B.append(punto('M3x6 tapa', 0.759, (x, y, 52.8)))
    bat = [caja('bateria CNHL 3S 2200', 183.0, (0, 0, -3.0), (108, 34.5, 25))]
    return B, bat


def reparte(nombre, m, piezas):
    vols = [(a[1] - a[0]) * (b[1] - b[0]) * (c[1] - c[0]) * s for a, b, c, s in piezas]
    tot = sum(vols)
    return [caja(nombre, m * v / tot, ((a[0] + a[1]) / 2, (b[0] + b[1]) / 2, (c[0] + c[1]) / 2), (a[1] - a[0], b[1] - b[0], c[1] - c[0]))
            for (a, b, c, s), v in zip(piezas, vols)]


def combinar(comps):
    m = sum(c[1] for c in comps)
    cm = sum(c[1] * c[2] for c in comps) / m
    I = np.zeros((3, 3))
    for _, mi, ci, Ii in comps:
        d = ci - cm
        I += Ii + mi * (np.dot(d, d) * np.eye(3) - np.outer(d, d))
    return m, cm, I


def caja_equivalente(m, I):
    w, Vv = np.linalg.eigh(I)
    a2 = [6 * (w[1] + w[2] - w[0]) / m, 6 * (w[0] + w[2] - w[1]) / m, 6 * (w[0] + w[1] - w[2]) / m]
    dims = [math.sqrt(max(x, 0)) for x in a2]
    # ordenar por eje dominante de cada vector propio
    out = {}
    for k in range(3):
        ax = 'xyz'[int(np.argmax(np.abs(Vv[:, k])))]
        out[ax] = dims[k]
    return out, w, Vv


def informe(nombre, comps):
    m, cm, I = combinar(comps)
    mk, cmm, Ik = m / 1000, cm / 1000, I * 1e-9          # g·mm² -> kg·m²
    box, w, Vv = caja_equivalente(m, I)
    print(f'\n=== {nombre}: m = {m:.1f} g = {mk:.4f} kg; CM = ({cm[0]:.1f}, {cm[1]:.1f}, {cm[2]:.1f}) mm')
    print(f'    ixx={Ik[0,0]:.3e} iyy={Ik[1,1]:.3e} izz={Ik[2,2]:.3e} ixy={Ik[0,1]:.3e} ixz={Ik[0,2]:.3e} iyz={Ik[1,2]:.3e} kg·m²')
    print('    caja equivalente (mm): ' + ', '.join(f'{k} {v:.1f}' for k, v in sorted(box.items())))
    ang = math.degrees(math.acos(min(1, max(abs(Vv[:, k]).max() for k in range(3)))))
    print(f'    ejes principales desalineados hasta {max(math.degrees(math.acos(min(1, abs(Vv[:, k]).max()))) for k in range(3)):.1f}°')
    return dict(m_kg=round(mk, 5), cm_m=[round(x, 5) for x in cmm],
                I=dict(ixx=Ik[0, 0], iyy=Ik[1, 1], izz=Ik[2, 2], ixy=Ik[0, 1], ixz=Ik[0, 2], iyz=Ik[1, 2]),
                caja_mm={k: round(v, 1) for k, v in box.items()},
                componentes=[(c[0], round(c[1], 2), [round(x, 1) for x in c[2]]) for c in comps])


if __name__ == '__main__':
    out = {}
    for tras in (False, True):
        abd, mu, ti = pata(tras)
        t = 'T' if tras else 'D'
        out[f'abd_{t}I'] = informe(f'eslabon abd (horquilla) {t}I', abd)
        out[f'muslo_{t}I'] = informe(f'muslo {t}I', mu)
        out[f'tibia_{t}I'] = informe(f'tibia {t}I', ti)
    B, bat = cuerpo()
    out['base_link_sin_bateria'] = informe('base_link sin batería', B)
    out['bateria'] = informe('batería', bat)
    out['cuerpo_con_bateria'] = informe('base_link + batería', B + bat)
    tot = out['base_link_sin_bateria']['m_kg'] + out['bateria']['m_kg'] + 2 * sum(out[f'{k}_DI']['m_kg'] for k in ('abd', 'muslo', 'tibia')) \
        + 2 * sum(out[f'{k}_TI']['m_kg'] for k in ('abd', 'muslo', 'tibia'))
    print(f'\nTOTAL robot: {tot:.4f} kg')
    # CM del robot de pie (q1 = -40°, q2 = 77,5°, convención del repo: ángulo positivo hacia delante)
    def de_pie(c, link, sx, sy):
        X, Y, Z = c
        if link == 'abd':
            return np.array([sx * 100 + X, sy * (45 + Y), Z])
        s_, n_ = -Z, X
        ang = Q1 if link == 'muslo' else Q12
        o = np.array([0.0, HZ]) if link == 'muslo' else np.array([0.0, HZ]) + 90 * e(Q1)
        xz = o + s_ * e(ang) + n_ * p(ang)
        return np.array([sx * 100 + xz[0], sy * (85 + Y), xz[1]])
    mt, mom = 0.0, np.zeros(3)
    for k in ('base_link_sin_bateria', 'bateria'):
        mt += out[k]['m_kg']; mom += out[k]['m_kg'] * np.array(out[k]['cm_m']) * 1000
    for sx, t in ((1, 'D'), (-1, 'T')):
        for sy in (1, -1):
            for link in ('abd', 'muslo', 'tibia'):
                d = out[f'{link}_{t}I']; c = np.array(d['cm_m']) * 1000
                mt += d['m_kg']; mom += d['m_kg'] * de_pie(c, link, sx, sy)
    print('CM del robot de pie (mm, marco base_link):', np.round(mom / mt, 1), ' suelo en z = -187,3; pie (centro) en z =',
          round(HZ + 90 * e(Q1)[1] + 95 * e(Q12)[1], 1), 'x_pie rel. cadera =', round(90 * e(Q1)[0] + 95 * e(Q12)[0], 1))
    json.dump(out, open(os.path.join(os.path.dirname(os.path.abspath(__file__)), 'inercias.json'), 'w', encoding='utf-8'),
              ensure_ascii=False, indent=1, default=float)
