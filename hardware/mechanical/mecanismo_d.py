# -*- coding: utf-8 -*-
"""Mecanismo D de la rodilla: geometría detallada, comprobaciones y datos para Fusion 360 y three.js.

FUENTE ÚNICA del mecanismo D (servo de rodilla echado sobre el de cadera, dos paralelogramos en serie, 1:1):
  etapa 1: manivela del servo (radio RC, ángulo θ1) -> biela corta (vertical, Z_K) -> brazo 1 del balancín doble;
  etapa 2: brazo 2 del balancín doble (θ = q1 + q2 + φ) -> biela larga (L1, paralela al muslo) -> balancín de la tibia.
El balancín doble gira sobre un eje fijo coaxial con el de cadera, apoyado POR LOS DOS LADOS: en el colgador (placa
interior del soporte, entre el muslo y el plano 1) y en la placa exterior (placa 5).

Hace: parámetros de cada pieza; poses (trote de lazo propio, paso estático, echado <-> de pie, de pie, recta); choques
pieza a pieza en el plano sagital (polígonos convexos, SAT, 0,5 mm de margen) entre piezas cuyas franjas en y se
solapan, y barrido de q1 + q2 para los límites en software; pila en y y ancho por lado; límite de abducción contra la tapa y la cuna (tapa actual y recortada);
sensibilidad a tolerancias (cuatro barras exacto); cargas por unión en todas las poses (estáticas y de impacto, con el
reparto de pesos de ajuste_marchas.py), rodamientos frente a su C0, pandeo de las bielas en T, brazos, colgador, buje,
eje y tornillos de la manivela; mecanismo_d.json para Fusion/three.js; figuras fig/mecanismo_d_planos.png,
fig/mecanismo_d_sagital.png y fig/mecanismo_d_cargas.png. Los planos acotados salen de mecanica/mecanismo_d_piezas.py.

Marco del robot: x adelante, y izquierda (hacia fuera en la pata DI), z arriba; origen en el centro del robot a la altura
del eje de abducción. En el plano sagital se trabaja relativo al eje de cadera: x_r = x - 100, z_r = z + 30.
Ángulos (convención de esqueleto.py): desde la vertical hacia abajo, positivos hacia delante: e(a) = (sen a, -cos a).
Lo que no está en el repositorio ni se pudo verificar va marcado 'POR VERIFICAR'.
Uso: python mecanica/mecanismo_d.py   (importable: los cálculos van en main()).
"""
import itertools
import json
import math
import os
import sys

import numpy as np

AQUI = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(os.path.dirname(AQUI), 'marchas'))
from ajuste_marchas import LEGS, Marcha, ik2, ik3, minjerk, reparto, rotz  # noqa: E402

G = 9.81
MASA_ROBOT = 2.5                       # kg, lo esperable construido (como rodilla_biela.py). esqueleto.py apunta a 3,0 y la
                                       # masa real no está medida. Todas las cargas son proporcionales a esta masa: la salida
                                       # da la masa con la que cada criterio llega a su límite (comprobaciones.cargas.masa_limite)

# ====================================================================== 1. PARÁMETROS (mm, grados)
# --- esqueleto (mecanica/esqueleto.py)
# ÚNICO sitio de L1 (cadera -> rodilla = entre centros de la biela larga) y L2 (rodilla -> centro del pie). Todo lo que
# depende de ellos (biela larga, su ensanche y su nervio, travesaño del muslo, tubo de la tibia, poses de pie y echado,
# marchas, textos y figuras) se calcula a partir de aquí. Antes 80/85; el usuario alargó muslo y tibia 10 mm cada uno.
L1, L2, R_PIE = 90.0, 95.0, 13.0
FRAC_PIE, FRAC_ECHADO = 0.78, 0.30
# Marchas a escala de la pata, como en marchas/ajuste_marchas.py: velocidad, paso y alza × (L1 + L2) / 165 (k = 1 con 80/85)
K_MARCHA = (L1 + L2) / 165.0
X_CAD, Z_CAD = 100.0, -30.0            # eje de cadera de la pata DI (a lo largo de y)
Y_ABD, Z_ABD = 45.0, 0.0               # eje de abducción (a lo largo de x)
Y_PATA = 85.0                          # plano medio de la pata (y del plano medio del servo de cadera)
# --- servo ST3215 (cotas de SmallDog sobre el STEP de Feetech)
SV_L, SV_W, SV_H, SV_EJE = 45.22, 24.72, 35.00, 10.11
DISCO_D, CARA_MOT, CARA_PAS = 19.2, 20.30, 16.95
DISCO_AGUJEROS = dict(n=4, rosca='M3', circulo_D=14.0, nota='POR VERIFICAR (dato de SmallDog): 4 agujeros M3 en ⌀14 y tornillo central en el eje')
HUECO_CONECTOR = 6.0                   # espacio libre que pide el conector (repo); su posición en el servo: POR VERIFICAR
# --- mecanismo (decisiones de rodilla_biela.py)
RC = 20.0                              # radio de manivela, brazos y balancín. Era 18 con patas de 80/85; con 90/95 (y la
                                       # marcha a escala) el rodamiento exterior de la rodilla quedaba en s0 = 0,98 con el
                                       # impacto. Con 20 las bielas llevan un 10 % menos de fuerza (f = par / (r·sen μ)):
                                       # s0 ≥ 1,10 en todos los 684, el pandeo de la biela larga pasa de 3,3 a 3,6 y la
                                       # manivela de 20,0 a 18,0 MPa. Los paralelogramos siguen 1:1 (no cambia la cinemática
                                       # ni los senos de transmisión), la pila en y y el ancho tampoco.
PHI = -11.5                            # balancín de la tibia respecto a la tibia
BETA_D = 65.0                          # brazo 1 = brazo 2 + 65° (manivela hacia delante, de 61° a 121°)
BETA_T = BETA_D                        # traseras: igual. Con -115° (espejo) el brazo 1 cruza la biela larga al echarse;
                                       # en su lugar el puente de la trasera va detrás del extremo de salida del servo
# --- elevación del servo de rodilla sobre la base (cambio respecto al brief: deja 6 mm sobre el conector del de cadera)
ELEVACION = 3.0
E_BASE = 3.0
# --- espesores y holguras
E = 4.0                                # espesor de placas, brazos y bielas
HOLG = 0.5                             # holgura entre planos y margen de choque
E_COLG = 3.0                           # colgador (placa interior del soporte en el eje de cadera)
# --- rodamientos y tornillería
MR84 = dict(nombre='MR84ZZ', d=4.0, D=8.0, B=3.0)
R684 = dict(nombre='684ZZ', d=4.0, D=9.0, B=4.0)
# Extremos de biela: 684ZZ (cambio de la etapa de cargas). Con MR84ZZ la capacidad estática C0 = 139 N (NSK) queda por
# debajo del impacto de la biela larga (3 × 65 = 195 N con 90/95 y r = 20): s0 = 0,71. Con 684ZZ, C0 = 225 N y s0 = 1,15;
# además llena los 4 mm de la biela, la carga pasa por su plano medio y toda la pata usa un solo rodamiento (9 por pata).
# Con 2,5 kg, B2, T y la rodilla exterior (4 rodamientos por pata) piden C0 ≥ 206 N: un 684ZZ genérico de 181 N no cumple.
ROD_BIELA = R684
C0_NSK = {'MR84ZZ': 139.0, '684ZZ': 225.0}   # N, capacidad estática básica C0r de NSK (MR84ZZ y 684A ZZ1, catálogo en
CR_NSK = {'MR84ZZ': 435.0, '684ZZ': 705.0}   # línea de nsk.com). Los genéricos de AliExpress pueden tener menos: POR VERIFICAR
C0_GENERICO_684 = 181.0                # N, C0 del 684ZZ que dan otros catálogos (no NSK); se usa como caso pesimista del genérico
AJUSTE_ASIENTO = 0.05                  # ⌀ impreso del asiento = D + ajuste. POR CALIBRAR con la probeta (de -0,05 a +0,15)
ARANDELA = dict(d=4.0, D=6.0, t=0.5)   # 4×6×0,5: toca solo el aro interior. POR VERIFICAR contra el aro interior real
# Apoyo del aro interior del lado de la pieza: antes un resalte impreso de ⌀5,6 × 0,5; desde la etapa de cargas, otra
# arandela 4×6×0,5 de acero. Así todas las caras quedan planas (se imprimen apoyadas en la cama, sin soportes) y la pila
# del pasador es toda de metal (no depende de cómo salga un resalte de 2 capas). Mismo espesor: la pila no cambia.
RESALTE = dict(D=6.0, t=0.5)
CABEZA = dict(D=8.0, k=3.0)            # cabeza del tornillo de hombro ⌀4 (ISO 7379, rosca M3). POR VERIFICAR con el vendedor
HOMBROS_ESTANDAR = (4, 5, 6, 8, 10, 12, 16, 20, 25)   # largos de hombro habituales: POR VERIFICAR con el vendedor
# Insertos térmicos M3 × L × ⌀4,2 (los de la lista de compra). Agujero: largo + 0,5 de hondo salvo que no quepa.
# Todo POR VERIFICAR con el vendedor y con la probeta.
INSERTO_M3 = dict(largo=4.0, D_ext=4.2, agujero=4.0)        # puente y puente bajo (placa 5)
INSERTO_M3_CORTO = dict(largo=3.0, D_ext=4.2, agujero=3.9)  # colgador y eje de la manivela (sin fondo: ver la nota de la pieza)
INSERTO_M3_MEDIO = dict(largo=5.0, D_ext=4.2, agujero=4.0)  # M de la manivela (6,3 mm de grueso): con 4 mm pasaba de 40 MPa
INSERTO_M3_LARGO = dict(largo=6.0, D_ext=4.2, agujero=4.0)  # en B2, T, B1 y la rodilla (piezas de 7,5–8,5 mm)
EXTRA_INSERTO = 0.5                    # el agujero es 0,5 mm más hondo que el inserto (si cabe)
REBAJE_CENTRAL = 1.0                   # rebaje de la manivela para la cabeza del tornillo central del disco: POR VERIFICAR
AVELLANADO_M3 = dict(agujero=3.4, D_cabeza=6.3)        # DIN 7991 / ISO 10642
CONTRALOJA_CABEZA = 9.5                # ⌀ del rebaje donde se mete una cabeza de ⌀8 (y el aro exterior queda libre)
# Placa interior del muslo: la cara del disco pasivo queda 0,55 mm DENTRO de la carcasa (y = 85 − 16,95 = 68,05 frente a
# 67,5). La placa va a HOLG de la carcasa y un saliente de ⌀18 llega hasta el disco (sin él, al apretar los 4 M3 la placa
# se tira contra la carcasa y roza). POR VERIFICAR con un ST3215 real: simetría de los 35 mm (SV_H), CARA_PAS y el ⌀ del
# hueco de la carcasa alrededor del disco pasivo (tiene que ser > 18).
SALIENTE_DISCO_PAS_D = 18.0
# --- formas de las piezas (radios en el plano sagital)
R_BUJE = 7.0                           # buje del balancín doble (684, ⌀9, pared 2,5)
R_EXTREMO = 5.5                        # extremo de brazo con inserto
R_OJO = 6.5                            # ojo de biela (684, ⌀9, pared 2)
MEDIO_ANCHO_BIELA = 4.0                # biela de 8 de ancho en los extremos
# Biela larga en T (etapa de cargas): ensanche en el plano a 10 mm y nervio de 3 × 6 por fuera (y de 121,8 a 127,8).
# Pandeo con E = 2 GPa, carga crítica exacta (autovalor de la barra de sección variable, pandeo_biela): con el nervio de
# s = 22 a 62 daba solo 445 N fuera del plano (los extremos sin nervio, placa de 8 × 4 con I = 43 mm⁴, mandan; el cociente
# de Rayleigh con sen(πs/L) decía 1078 N), factor 2,35 sobre 190 N de impacto. Con el nervio de s = 14 a 70: unos 800 N
# fuera del plano y 970 en el plano, factor 4,2 sobre el impacto y 3,5 con el servo bloqueado (226 N). Hacia B2 el nervio
# queda a 4 mm de la placa 5 al echarse; hacia T, a 6 mm de la cabeza del pasador T (con 74 quedaba a 2).
# Los extremos se miden desde B2 (s0, lo limita la placa 5) y desde T (L1 − s1, lo limita la cabeza del pasador T): con 80
# eran s1 = 64 y 70, es decir 16 y 10 mm antes de T; al alargar L1 se mantienen esas distancias a T. Con L1 = 90 (nervio
# de s = 14 a 80): 713 N fuera del plano y 789 en el plano, factor 3,6 sobre 195 N de impacto con r = 20. Si el nervio se
# hubiera quedado en 14..70 con L1 = 90, P_cr fuera del plano bajaría a 472 N (factor 2,2 con r = 18): no cumpliría.
ENSANCHE_LARGA = dict(s0=20.0, s1=L1 - 16.0, rampa=4.0, medio_ancho=5.0)
NERVIO_LARGA = dict(s0=14.0, s1=L1 - 10.0, medio_ancho=1.5, alto=6.0)
# Biela corta: nervio de 3 × 3,5 por fuera (y de 126,3 a 129,8), entre 10 mm de cada ojo (las cabezas son de ⌀8).
NERVIO_CORTA = dict(margen=10.0, medio_ancho=1.5, alto=3.5)
# Brazos más gruesos (etapa de cargas): el pasador de cada biela queda a 4,5 mm del plano medio de un brazo de 4 mm y lo
# dobla fuera del plano (unos 28 MPa con el impacto). Se engruesan solo donde la franja está libre:
REALCE_BRAZO2 = dict(s0=13.0, r0=5.0)        # brazo 2: hacia dentro, en la franja del colgador (109,8–113,3), desde r = 8
REALCE_MANIVELA = dict(s0=15.0, r0=4.5)      # manivela: hacia dentro hasta 0,5 de la cara del servo, fuera del disco
REALCE_MUSLO = dict(s0=48.0, alto=4.0)       # placas del muslo: 4 mm más hacia dentro cerca de la rodilla (s ≥ 40)
COLGADOR_RAIZ = (-30.0, 10.0)                # colgador en trapecio: raíz de 40 mm bajo la base (antes 14) por la flexión
PUENTE_BAJO_Z0 = 12.0                        # z_r del borde de abajo del puente bajo (bloque que une puente, colgador y base)
R_MANIVELA = 11.0                      # cubo de la manivela sobre el disco (cubre los 4 avellanados de ⌀6,3 en ⌀14)
R_CUBO_MANIVELA = 4.0                  # cubo exterior de la manivela (lleva el inserto del apoyo exterior)
R_CABEZA_MUSLO, R_RODILLA_MUSLO = 14.0, 8.0
R_RODILLA_TIBIA, MEDIO_ANCHO_BRAZO_TIBIA = 8.0, 7.0
TIBIA_RECTO = 36.0                     # brazos de la tibia rectos hasta aquí (con 22 el puente de la tibia toca el muslo al plegar)
TIBIA_UNION = 6.0                      # largo del puente que une los brazos con el tubo
TUBO = dict(y0=75.0, y1=95.0, ancho_arriba=20.0, ancho_abajo=13.0)
TRAVESANO = dict(s0=24.0, s1=L1 - 24.0, n0=-9.0, n1=-3.0)   # travesaño del muslo, por detrás (lejos de la tibia plegada);
                                                            # a 24 mm de cada eje (con L1 = 80 era de 24 a 56)
R_COLGADOR, MEDIO_ANCHO_COLGADOR = 6.5, 7.0
R_BUJE_PLACA5 = 7.0
X_PUENTE = (-(SV_L - SV_EJE), -14.0)   # puente del soporte (x_r): detrás de la manivela (cubo r 11) y del conector
E_PETG = 2000.0                        # MPa, módulo de PETG impreso: POR VERIFICAR (2,0-2,1 GPa de hoja de datos)
# --- criterios de la etapa de cargas
FACTOR_IMPACTO = 3.0                   # aterrizajes: 2–3 veces lo estático (no medido); se usa 3
PAR_BLOQUEO = 2.94                     # N·m, ST3215-C018 a 12 V (hoja de datos; esqueleto.py)
FS_PANDEO = 3.0                        # carga crítica ≥ 3 × carga de impacto
S0_MIN = 1.0                           # rodamientos: C0 ≥ carga de impacto
SIGMA_CAPA = 40.0                      # MPa, PETG impreso a tracción a lo largo de las capas: POR VERIFICAR (40–50 típico)
SIGMA_ENTRE_CAPAS = 20.0               # MPa, PETG impreso a tracción entre capas: POR VERIFICAR (20–35 típico)
FS_PLASTICO = 2.0                      # tensión de impacto ≤ resistencia / 2 en lo impreso
FLUENCIA_TORNILLO = {'12.9': 1080.0, 'A2-70': 450.0, 'A2-50': 210.0}   # MPa, límite elástico mínimo (ISO 898-1 / ISO 3506-1).
                                       # Un «inox 304» sin clase puede ser A2-50 (o recocido): pedir la clase al vendedor
PRESION_INSERTO_MAX = 40.0             # MPa, presión admisible del inserto en lo impreso con el impacto (criterio propio, POR VERIFICAR)
R_TORNILLOS_DISCO = 7.0                # radio del círculo de los 4 M3 de la manivela (⌀14, POR VERIFICAR)
MARGEN_LIMITES = 2.5                   # grados entre los límites en software de q1 + q2 y el primer choque
# fricción por unión (de rodilla_biela.py, TIPOS): coeficiente y radio de fricción (mm). Estimación de orden de magnitud.
TIPOS_FRICCION = {'rodamientos de bolas': (0.0015, 1.5), 'rótulas de plástico': (0.15, 2.4), 'tornillo en agujero impreso': (0.3, 1.5)}

AZUL, NARANJA, GRIS, VERDE, ROJO, VIOLETA = '#2f5f9e', '#d9822b', '#7a7a7a', '#3f8f4f', '#c05050', '#6f5cc2'
COLORES = {'servo': '#3a3f47', 'soporte': '#3f9e8a', 'muslo': '#8a97a8', 'tibia': '#3d6fb3', 'balancin': VIOLETA,
           'manivela': '#2b2b2b', 'biela': '#d79a2b', 'cabeza': '#9aa3ad', 'pie': '#333333', 'disco': '#b08a5a'}


def fmt(x, d=1):
    return f'{x:.{d}f}'.replace('.', ',').replace('-', '−')


def rad(g):
    return math.radians(g)


def deg(r):
    return np.degrees(r)


def e(a):
    """Dirección a un ángulo 'a' (rad) medido desde la vertical hacia abajo, positivo hacia delante."""
    return np.array([math.sin(a), -math.cos(a)])


# ====================================================================== 2. GEOMETRÍA DERIVADA
def geometria(elev=ELEVACION):
    """Cotas derivadas: alturas, pila en y y pilas de cada pasador. Todas las y en mm (hacia fuera)."""
    g = {}
    g['elev'] = elev
    g['Z_TOPE_CADERA'] = Z_CAD + SV_L - SV_EJE                       # 5,11
    g['Z_BASE'] = (g['Z_TOPE_CADERA'], g['Z_TOPE_CADERA'] + E_BASE)  # 5,11 .. 8,11
    g['Z_SERVO_ROD'] = (g['Z_BASE'][1] + elev, g['Z_BASE'][1] + elev + SV_W)
    g['Z_S'] = (g['Z_SERVO_ROD'][0] + g['Z_SERVO_ROD'][1]) / 2      # eje del servo de rodilla (z absoluta)
    g['Z_K'] = g['Z_S'] - Z_CAD                                      # largo de la biela corta
    zr = lambda z: z - Z_CAD                                         # noqa: E731
    g['zr_tope'], g['zr_base1'] = zr(g['Z_BASE'][0]), zr(g['Z_BASE'][1])
    # --- pila en y
    g['Y_SC'] = (Y_PATA - SV_H / 2, Y_PATA + SV_H / 2)
    g['Y_DISCO_C'] = (g['Y_SC'][1], Y_PATA + CARA_MOT)
    g['Y_MUSLO_I'] = (g['Y_SC'][0] - HOLG - E, g['Y_SC'][0] - HOLG)          # a 0,5 de la carcasa (antes la tocaba)
    g['Y_DISCO_PAS'] = Y_PATA - CARA_PAS                                     # cara del disco pasivo: 68,05 (dentro de la carcasa)
    g['Y_SALIENTE_I'] = (g['Y_MUSLO_I'][1], g['Y_DISCO_PAS'])                # saliente de la placa interior hasta el disco
    g['Y_MUSLO_E'] = (g['Y_DISCO_C'][1], g['Y_DISCO_C'][1] + E)
    g['Y_COLG'] = (g['Y_MUSLO_E'][1] + HOLG, g['Y_MUSLO_E'][1] + HOLG + E_COLG)
    g['Y_P1'] = (g['Y_COLG'][1] + HOLG, g['Y_COLG'][1] + HOLG + E)
    g['Y_P2'] = (g['Y_P1'][1] + HOLG, g['Y_P1'][1] + HOLG + E)
    g['Y_P3'] = (g['Y_P2'][1] + HOLG, g['Y_P2'][1] + HOLG + E)
    g['Y_PLACA5'] = (g['Y_P3'][1] + HOLG, g['Y_P3'][1] + HOLG + E)
    g['Y_SR_MED'] = g['Y_P2'][0] - CARA_MOT                         # el disco motriz del servo de rodilla toca el plano 2
    g['Y_SR'] = (g['Y_SR_MED'] - SV_H / 2, g['Y_SR_MED'] + SV_H / 2)
    g['Y_DISCO_R'] = (g['Y_SR'][1], g['Y_P2'][0])
    g['Y_TIBIA_E'] = (g['Y_MUSLO_E'][1] + HOLG, g['Y_P1'][1])
    g['Y_TIBIA_I'] = (g['Y_MUSLO_I'][0] - HOLG - R684['B'], g['Y_MUSLO_I'][0] - HOLG)
    g['Y_PARED'] = (g['Y_SR'][0] - 3.0, g['Y_SR'][0])
    # --- pilas de pasador: cara del brazo -> resalte -> rodamiento -> arandela -> cabeza
    def pila(y_cara, rod, sentido=+1):
        s = sentido
        r0 = y_cara
        r1 = r0 + s * RESALTE['t']
        b1 = r1 + s * rod['B']
        a1 = b1 + s * ARANDELA['t']
        c1 = a1 + s * CABEZA['k']
        o = lambda a, b: (min(a, b), max(a, b))                    # noqa: E731
        return dict(resalte=o(r0, r1), rodamiento=o(r1, b1), arandela=o(b1, a1), cabeza=o(a1, c1),
                    hombro=RESALTE['t'] + rod['B'] + ARANDELA['t'])
    g['PILA_LARGA'] = pila(g['Y_P1'][1], ROD_BIELA)     # biela larga: brazo 2 / balancín de la tibia en el plano 1
    g['PILA_CORTA'] = pila(g['Y_P2'][1], ROD_BIELA)     # biela corta: brazo 1 / manivela en el plano 2
    # realces de la etapa de cargas (franjas en y)
    g['Y_REALCE_B2'] = (g['Y_COLG'][0], g['Y_P1'][0])                       # brazo 2, en la franja del colgador
    g['Y_REALCE_MANIVELA'] = (g['Y_SR'][1] + HOLG, g['Y_P2'][0])             # manivela, hasta 0,5 de la cara del servo
    g['Y_REALCE_MUSLO_E'] = (g['Y_MUSLO_E'][0] - REALCE_MUSLO['alto'], g['Y_MUSLO_E'][0])
    g['Y_REALCE_MUSLO_I'] = (g['Y_MUSLO_I'][1], g['Y_MUSLO_I'][1] + REALCE_MUSLO['alto'])
    g['PILA_RODILLA_E'] = pila(g['Y_MUSLO_E'][1], R684)
    g['PILA_RODILLA_I'] = pila(g['Y_MUSLO_I'][0], R684, -1)
    # apoyo exterior de la manivela: 684 en la placa 5, cabeza enrasada con su cara exterior
    # 'cubo' + 'resalte': separador de 3 arandelas 4×6×0,5 entre la cara exterior plana de la manivela y el aro interior
    # (antes un cubo impreso de 1 mm y un resalte); el hombro va desde la cara de la manivela y hace tope en su inserto.
    y684 = g['Y_PLACA5'][1] - CABEZA['k'] - ARANDELA['t'] - R684['B']
    g['PILA_MANIVELA'] = dict(cubo=(g['Y_P2'][1], y684 - RESALTE['t']), resalte=(y684 - RESALTE['t'], y684),
                              rodamiento=(y684, y684 + R684['B']), arandela=(y684 + R684['B'], y684 + R684['B'] + ARANDELA['t']),
                              cabeza=(g['Y_PLACA5'][1] - CABEZA['k'], g['Y_PLACA5'][1]),
                              hombro=round(y684 + R684['B'] + ARANDELA['t'] - g['Y_P2'][1], 3),
                              labio=(y684 - RESALTE['t'], y684))
    # eje fijo del balancín doble: colgador (inserto corto) -> resalte -> 684 -> 2 arandelas -> 684 -> resalte de la
    # placa 5 -> taladro ⌀4 de la placa 5 -> arandela -> cabeza (por fuera). El hombro hace tope en el inserto del colgador.
    y = g['Y_COLG'][1]
    b1 = (y + RESALTE['t'], y + RESALTE['t'] + R684['B'])
    sep = (b1[1], b1[1] + 2 * ARANDELA['t'])
    b2 = (sep[1], sep[1] + R684['B'])
    res5 = (b2[1], b2[1] + RESALTE['t'])
    necesario = (g['Y_PLACA5'][1] - CABEZA['k']) - y                  # hombro para que la cabeza quede enrasada
    hombro = min([h for h in HOMBROS_ESTANDAR if h >= necesario] or [max(HOMBROS_ESTANDAR)])
    cab0 = y + hombro
    g['PILA_EJE_H'] = dict(resalte_colgador=(y, b1[0]), rodamiento_1=b1, separador=sep, rodamiento_2=b2,
                           resalte_placa5=res5, taladro_placa5=(res5[1], cab0 - ARANDELA['t']),
                           arandela=(cab0 - ARANDELA['t'], cab0), cabeza=(cab0, cab0 + CABEZA['k']),
                           hombro=hombro, hombro_enrasado=necesario)
    g['Y_BUJE'] = (b1[0], min(b2[1], g['Y_P2'][1]))     # enrasado con el brazo 1: cara exterior plana (el 684 n.º 2 asoma 0,5)
    g['Y_BUJE_H5'] = (res5[1], g['Y_PLACA5'][0])
    g['Y_BUJE_H5_EXT'] = (g['Y_PLACA5'][1], max(g['Y_PLACA5'][1], cab0 + CABEZA['k']))
    g['Y_BUJE_S5'] = (g['PILA_MANIVELA']['labio'][0], g['Y_PLACA5'][0])
    g['ANCHO'] = max(g['Y_PLACA5'][1], g['Y_BUJE_H5_EXT'][1])
    return g


# ====================================================================== 3. POLÍGONOS Y DISTANCIAS
def circ(c, r, n=36):
    """Polígono circunscrito a un círculo (un poco más grande: el choque queda del lado seguro)."""
    R = r / math.cos(math.pi / n)
    t = np.linspace(0, 2 * math.pi, n, endpoint=False)
    return np.c_[c[0] + R * np.cos(t), c[1] + R * np.sin(t)]


def rect(s0, s1, n0, n1):
    return np.array([[s0, n0], [s1, n0], [s1, n1], [s0, n1]], float)


def casco(P):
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


def _normales(P):
    Ed = np.roll(P, -1, axis=0) - P
    N = np.c_[-Ed[:, 1], Ed[:, 0]]
    n = np.linalg.norm(N, axis=1)
    return N[n > 1e-12] / n[n > 1e-12, None]


def _punto_segmentos(X, Q):
    A, B = Q, np.roll(Q, -1, axis=0)
    D = B - A
    LL = np.maximum((D ** 2).sum(1), 1e-12)
    t = np.clip(((X[:, None, :] - A[None]) * D[None]).sum(2) / LL[None], 0, 1)
    C = A[None] + t[..., None] * D[None]
    return np.sqrt(((X[:, None, :] - C) ** 2).sum(2)).min()


def distancia(A, B):
    """Distancia mínima entre dos polígonos convexos; negativa = se solapan (profundidad por SAT)."""
    sep = -np.inf
    for P in (A, B):
        N = _normales(P)
        pa, pb = A @ N.T, B @ N.T
        gap = np.maximum(pb.min(0) - pa.max(0), pa.min(0) - pb.max(0)).max()
        sep = max(sep, gap)
    if sep <= 0:
        return sep
    return min(_punto_segmentos(A, B), _punto_segmentos(B, A))


# ====================================================================== 4. PIEZAS
def parte(circulos=(), rects=(), poligono=None):
    """Una parte convexa: casco de círculos (s, n, r), rectángulos (s0, s1, n0, n1) y puntos."""
    pts = [circ((c[0], c[1]), c[2]) for c in circulos] + [rect(*r) for r in rects]
    if poligono is not None:
        pts.append(np.asarray(poligono, float))
    return dict(circulos=[[round(v, 3) for v in c] for c in circulos], rects=[[round(v, 3) for v in r] for r in rects],
                poligono=None if poligono is None else [[round(v, 3) for v in p] for p in poligono], poly=casco(np.vstack(pts)))


class Pieza:
    def __init__(self, id_, nombre, grupo, y, partes, tipo='impresa', material='PETG', clase=None, agujeros=(),
                 insertos=(), nota=''):
        self.id, self.nombre, self.grupo, self.y = id_, nombre, grupo, (round(y[0], 3), round(y[1], 3))
        self.partes, self.tipo, self.material = partes, tipo, material
        self.clase = clase or grupo
        self.agujeros, self.insertos, self.nota = list(agujeros), list(insertos), nota
        self.polys = [p['poly'] for p in partes]
        self.cen = [P.mean(0) for P in self.polys]
        self.rad = [np.linalg.norm(P - c, axis=1).max() for P, c in zip(self.polys, self.cen)]


def construir_piezas(g, beta_g, trasera=False):
    """Piezas de una pata. Coordenadas locales: 'fijo' en (x_r, z_r) relativas a su eje de cadera (x_r hacia delante);
    las móviles en (s, n) de su marco. Trasera: el servo de rodilla apunta hacia +x (centro del robot) y la base se
    alarga hasta el puente, que queda detrás del extremo de salida; todo lo demás es igual que en la delantera."""
    ZK = g['Z_K']
    sr = -1.0 if trasera else 1.0                                   # sentido del cuerpo del servo de rodilla
    xs_sr = sorted((-sr * (SV_L - SV_EJE), sr * SV_EJE))
    xs_base = (-(SV_L - SV_EJE), SV_L - SV_EJE) if trasera else (-(SV_L - SV_EJE), SV_W / 2)
    zt, zb = g['zr_tope'], g['zr_base1']
    zs0, zs1 = g['Z_SERVO_ROD'][0] - Z_CAD, g['Z_SERVO_ROD'][1] - Z_CAD
    b = rad(beta_g)
    B1L = (RC * math.cos(b), RC * math.sin(b))
    TL = (RC * math.cos(rad(PHI)), RC * math.sin(rad(PHI)))
    PL, PC = g['PILA_LARGA'], g['PILA_CORTA']
    PM, PH = g['PILA_MANIVELA'], g['PILA_EJE_H']
    def ins(c, cara, rosca='M3', d=INSERTO_M3, disponible=None, nota=None):
        """Inserto: agujero de largo + EXTRA_INSERTO de hondo. Si la pieza solo tiene 'disponible' mm detrás de la cara, el
        agujero se acorta para dejar 0,5 mm de fondo, pero nunca por debajo del largo del inserto (entonces queda sin fondo:
        'nota' lo explica)."""
        prof = d['largo'] + EXTRA_INSERTO
        if disponible is not None:
            prof = min(disponible, max(d['largo'], min(prof, disponible - 0.5)))
        out = dict(centro=[round(float(v), 3) for v in c], rosca=rosca, agujero_D=d['agujero'], largo=d['largo'], cara_y=cara,
                   D_ext=d['D_ext'], profundidad=round(prof, 3))
        if disponible is not None:
            out['fondo'] = round(disponible - prof, 3)
        if nota:
            out['nota'] = nota
        return out
    asiento = lambda c, rod, y0, y1, f: dict(centro=list(c), D=rod['D'] + AJUSTE_ASIENTO, y0=y0, y1=y1,  # noqa: E731
                                              funcion=f + f' ({rod["nombre"]} a presión, ⌀ = {rod["D"]} + ajuste)')
    P = []
    # ---------------------------------------------------------------- fijas (giran con la abducción)
    P.append(Pieza('servo_cadera', 'Servo de cadera ST3215', 'fijo', g['Y_SC'], [parte(rects=[(-SV_W / 2, SV_W / 2, -SV_EJE, SV_L - SV_EJE)])],
                   'comprada', 'servo', 'servo', nota='Cuerpo hacia arriba; disco motriz hacia fuera.'))
    P.append(Pieza('disco_cadera', 'Disco motriz del servo de cadera', 'fijo', g['Y_DISCO_C'], [parte(circulos=[(0, 0, DISCO_D / 2)])],
                   'comprada', 'aluminio', 'disco'))
    P.append(Pieza('servo_rodilla', 'Servo de rodilla ST3215 (echado)', 'fijo', g['Y_SR'],
                   [parte(rects=[(xs_sr[0], xs_sr[1], zs0, zs1)])], 'comprada', 'servo', 'servo',
                   nota='Echado sobre el de cadera, cuerpo hacia el centro del robot, disco motriz hacia fuera.'))
    P.append(Pieza('disco_rodilla', 'Disco motriz del servo de rodilla', 'fijo', g['Y_DISCO_R'], [parte(circulos=[(0, ZK, DISCO_D / 2)])],
                   'comprada', 'aluminio', 'disco'))
    P.append(Pieza('soporte_base', 'Soporte · base sobre el servo de cadera', 'fijo', (g['Y_SC'][0], g['Y_SR'][1]),
                   [parte(rects=[(xs_base[0], xs_base[1], zt, zb)])], clase='soporte',
                   agujeros=[dict(tipo='ventana', funcion='paso del conector del servo de cadera (POR VERIFICAR su posición): atraviesa la base, '
                                                          'el realce y el pie de la pared hasta el servo de rodilla',
                                  x_r=(-SV_W / 2 + 2, SV_W / 2 - 2), y=(g['Y_SC'][0] + 4, g['Y_SC'][1] - 4), z_r=(zt - HOLG, zs0))],
                   nota='Se atornilla a la horquilla de abducción o a la carcasa del servo de cadera: POR VERIFICAR los agujeros del ST3215. 5-6 perímetros.'))
    if g['elev'] > 0:
        P.append(Pieza('soporte_realce', 'Soporte · realce bajo el servo de rodilla', 'fijo', g['Y_SR'],
                       [parte(rects=[(xs_sr[0], xs_sr[1], zb, zb + g['elev'])])], clase='soporte',
                       nota=f'Realce de {fmt(g["elev"])} mm bajo el servo de rodilla. La ventana del conector de la base lo atraviesa (x_r de '
                            f'{fmt(-SV_W / 2 + 2, 2)} a {fmt(SV_W / 2 - 2, 2)}, y de {fmt(g["Y_SC"][0] + 4)} a {fmt(g["Y_SC"][1] - 4)}), así que sobre el '
                            f'conector quedan {fmt(E_BASE + g["elev"])} mm libres; el servo apoya en lo que queda del realce: un bloque del lado de '
                            f'su cuerpo y una franja por fuera de la ventana (y ≥ {fmt(g["Y_SC"][1] - 4)}).'))
    P.append(Pieza('soporte_pared', 'Soporte · pared interior del servo de rodilla', 'fijo', g['Y_PARED'],
                   [parte(rects=[(xs_sr[0], xs_sr[1], zb, ZK)])], clase='soporte',
                   nota='Llega solo hasta la altura del eje para no recortar el límite de abducción.'))
    P.append(Pieza('colgador', 'Soporte · colgador (apoyo interior del eje del balancín)', 'fijo', g['Y_COLG'],
                   [parte(circulos=[(0, 0, R_COLGADOR)], rects=[(COLGADOR_RAIZ[0], COLGADOR_RAIZ[1], zt - 1.0, zb)])], clase='soporte',
                   insertos=[ins((0, 0), g['Y_COLG'][1], d=INSERTO_M3_CORTO, disponible=E_COLG,
                                 nota=f'pasante: el colgador mide {fmt(E_COLG)} mm. Meterlo con una placa plana de apoyo por detrás y dejarlo enrasado.')],
                   nota='Baja desde la base hasta el eje de cadera entre la placa exterior del muslo y el balancín doble. Va en la misma pieza '
                        f'que la base. Trapecio: raíz de {fmt(COLGADOR_RAIZ[1] - COLGADOR_RAIZ[0], 0)} mm bajo la base (x_r de {fmt(COLGADOR_RAIZ[0], 0)} '
                        f'a {fmt(COLGADOR_RAIZ[1], 0)}) para que la flexión en su plano no pase de unos 3 MPa con el impacto.'))
    ARAND = 'arandela 4×6×0,5 (apoya el aro interior; antes resalte impreso)'
    P.append(Pieza('colgador_resalte', f'Colgador · {ARAND}', 'fijo', PH['resalte_colgador'], [parte(circulos=[(0, 0, RESALTE['D'] / 2)])],
                   'comprada', 'acero', 'cabeza'))
    tornillos_placa = [(-30.0, zb + 4.0), (-19.0, zb + 4.0), (-24.5, ZK + 7.0)]
    tornillo_bajo = (-19.0, PUENTE_BAJO_Z0 + 12.0)                     # 4.º tornillo de la placa 5, en el puente bajo (cerca del eje H)
    P.append(Pieza('puente', 'Soporte · puente hasta la placa exterior', 'fijo', (g['Y_SR'][1], g['Y_PLACA5'][0]),
                   [parte(rects=[(X_PUENTE[0], X_PUENTE[1], zt, zs1)])], clase='soporte',
                   insertos=[ins(c, g['Y_PLACA5'][0]) for c in tornillos_placa],
                   nota='Por detrás del eje del servo (x_r ≤ −14): la manivela y la biela corta barren por delante. Hace de pared exterior del servo de rodilla.'))
    P.append(Pieza('puente_bajo', 'Soporte · puente bajo (une puente, colgador y base por detrás)', 'fijo', (g['Y_COLG'][0], g['Y_PLACA5'][0]),
                   [parte(rects=[(X_PUENTE[0], X_PUENTE[1], PUENTE_BAJO_Z0, zb)])], clase='soporte',
                   insertos=[ins(tornillo_bajo, g['Y_PLACA5'][0])],
                   nota=f'Bloque detrás del mecanismo (x_r ≤ {fmt(X_PUENTE[1], 0)}, z_r ≥ {fmt(PUENTE_BAJO_Z0, 0)}; se puede imprimir con relleno): sin él el '
                        'puente cuelga de la base por una unión de 6 mm de alto (unos 10 MPa con el impacto) y cede; con él, colgador, base, puente y '
                        'placa 5 forman un marco cerrado y la placa 5 lleva un 4.º tornillo junto al eje del balancín.'))
    P.append(Pieza('placa5', 'Placa exterior (placa 5)', 'fijo', g['Y_PLACA5'],
                   [parte(circulos=[(0, ZK, R_BUJE_PLACA5 + 0.5), (0, 0, R_BUJE_PLACA5 + 0.5)], rects=[(X_PUENTE[0], X_PUENTE[1], zt, zs1)])],
                   clase='soporte',
                   agujeros=[dict(centro=[0, 0], D=4.0, y0=PH['taladro_placa5'][0], y1=PH['taladro_placa5'][1], funcion='hombro del eje fijo del balancín doble (ajustado)'),
                             dict(centro=[0, 0], D=CONTRALOJA_CABEZA, y0=PH['arandela'][0], y1=g['ANCHO'], funcion='rebaje de la cabeza del eje'),
                             asiento((0, ZK), R684, PM['rodamiento'][0], PM['rodamiento'][1], 'apoyo exterior de la manivela'),
                             dict(centro=[0, ZK], D=6.6, y0=PM['labio'][0], y1=PM['labio'][1], funcion='labio interior que retiene el 684'),
                             dict(centro=[0, ZK], D=CONTRALOJA_CABEZA, y0=PM['arandela'][0], y1=PM['cabeza'][1], funcion='rebaje de la cabeza del tornillo del apoyo')]
                   + [dict(centro=list(c), D=AVELLANADO_M3['agujero'], funcion='M3 avellanado al puente') for c in tornillos_placa + [tornillo_bajo]],
                   nota='Pieza aparte: se atornilla al puente con 4 M3 avellanados (uno en el puente bajo, cerca del eje H) y 2 pasadores impresos. '
                        'Lleva el 684 del apoyo de la manivela y el extremo exterior del eje del balancín doble.'))
    P.append(Pieza('placa5_buje_S', 'Placa 5 · buje del apoyo de la manivela', 'fijo', g['Y_BUJE_S5'], [parte(circulos=[(0, ZK, R_BUJE_PLACA5)])], clase='soporte'))
    P.append(Pieza('placa5_buje_H', 'Placa 5 · buje del eje del balancín doble', 'fijo', g['Y_BUJE_H5'], [parte(circulos=[(0, 0, R_BUJE_PLACA5)])], clase='soporte'))
    P.append(Pieza('placa5_resalte_H', f'Placa 5 · {ARAND}', 'fijo', PH['resalte_placa5'], [parte(circulos=[(0, 0, RESALTE['D'] / 2)])],
                   'comprada', 'acero', 'cabeza'))
    if g['Y_BUJE_H5_EXT'][1] > g['Y_BUJE_H5_EXT'][0]:
        P.append(Pieza('placa5_buje_H_ext', 'Placa 5 · cabeza del eje que asoma (sin realce impreso)', 'fijo', g['Y_BUJE_H5_EXT'],
                       [parte(circulos=[(0, 0, R_BUJE_PLACA5)])], 'comprada', 'acero', 'cabeza',
                       nota='Con hombro de 16 la cabeza asoma 1 mm de la cara exterior dentro de su rebaje. No se imprime realce: así la placa 5 '
                            'apoya su cara exterior plana en la cama. Se deja la envolvente ⌀14 para las comprobaciones.'))
    # ---------------------------------------------------------------- muslo (origen cadera, ángulo q1)
    for lado, y, cara in (('int', g['Y_MUSLO_I'], g['Y_MUSLO_I'][0]), ('ext', g['Y_MUSLO_E'], g['Y_MUSLO_E'][1])):
        P.append(Pieza(f'muslo_placa_{lado}', f'Muslo · placa {"interior" if lado == "int" else "exterior"}', 'muslo', y,
                       [parte(circulos=[(0, 0, R_CABEZA_MUSLO), (L1, 0, R_RODILLA_MUSLO)])],
                       agujeros=[dict(centro=[0, 0], D=6.0, funcion='paso del tornillo central del disco (POR VERIFICAR su cabeza)')]
                       + [dict(centro=[round(7 * math.cos(rad(45 + 90 * k)), 3), round(7 * math.sin(rad(45 + 90 * k)), 3)],
                               D=AVELLANADO_M3['agujero'], funcion=f'M3 avellanado al disco {"pasivo" if lado == "int" else "motriz"} (cabeza enrasada)')
                          for k in range(4)],
                       insertos=[ins((L1, 0), cara, d=INSERTO_M3_LARGO)],
                       nota='Los avellanados quedan enrasados: con cabeza saliente chocarían con el colgador.' if lado == 'ext' else
                       f'A {fmt(HOLG)} mm de la carcasa del servo de cadera; apoya en el disco pasivo con el saliente de ⌀{fmt(SALIENTE_DISCO_PAS_D, 0)} '
                       '(los avellanados y el paso central lo atraviesan).'))
    agujeros_saliente = [dict(centro=[0, 0], D=6.0, funcion='paso del tornillo central del disco pasivo (POR VERIFICAR su cabeza)')] + [
        dict(centro=[round(7 * math.cos(rad(45 + 90 * k)), 3), round(7 * math.sin(rad(45 + 90 * k)), 3)], D=AVELLANADO_M3['agujero'],
             funcion='M3 avellanado al disco pasivo (sigue de la placa)') for k in range(4)]
    P.append(Pieza('muslo_saliente_int', f'Muslo · saliente ⌀{fmt(SALIENTE_DISCO_PAS_D, 0)} de la placa interior sobre el disco pasivo', 'muslo',
                   g['Y_SALIENTE_I'], [parte(circulos=[(0, 0, SALIENTE_DISCO_PAS_D / 2)])], agujeros=agujeros_saliente,
                   nota=f'De {fmt(g["Y_SALIENTE_I"][0], 2)} a {fmt(g["Y_SALIENTE_I"][1], 2)} ({fmt(g["Y_SALIENTE_I"][1] - g["Y_SALIENTE_I"][0], 2)} mm): '
                        'la cara del disco pasivo queda 0,55 mm dentro de la carcasa. Entra en el hueco de la carcasa alrededor del disco '
                        '(POR VERIFICAR que mida más de ⌀18 y la cota de la cara del disco en un servo real).'))
    for lado, y in (('ext', g['Y_REALCE_MUSLO_E']), ('int', g['Y_REALCE_MUSLO_I'])):
        P.append(Pieza(f'muslo_realce_{lado}', f'Muslo · realce {"exterior" if lado == "ext" else "interior"} junto a la rodilla', 'muslo', y,
                       [parte(circulos=[(REALCE_MUSLO['s0'], 0, R_RODILLA_MUSLO), (L1, 0, R_RODILLA_MUSLO)])],
                       nota=f'La placa pasa de 4 a {fmt(E + REALCE_MUSLO["alto"], 0)} mm hacia dentro desde s = {fmt(REALCE_MUSLO["s0"] - R_RODILLA_MUSLO, 0)}: '
                            'el rodamiento de rodilla tira de la placa fuera de su plano. Permite un inserto más largo.'))
    P.append(Pieza('muslo_travesano', 'Muslo · travesaño trasero', 'muslo', (g['Y_MUSLO_I'][1], g['Y_MUSLO_E'][0]),
                   [parte(rects=[(TRAVESANO['s0'], TRAVESANO['s1'], TRAVESANO['n0'], TRAVESANO['n1'])])],
                   nota='Une las dos placas por detrás: la tibia se pliega por delante.'))
    # ---------------------------------------------------------------- tibia (origen rodilla, ángulo q1 + q2)
    PRE, PRI = g['PILA_RODILLA_E'], g['PILA_RODILLA_I']
    P.append(Pieza('tibia_brazo_ext', 'Tibia · brazo exterior con su balancín', 'tibia', g['Y_TIBIA_E'],
                   [parte(circulos=[(0, 0, R_RODILLA_TIBIA), (TL[0], TL[1], R_EXTREMO)], rects=[(0, TIBIA_RECTO, -MEDIO_ANCHO_BRAZO_TIBIA, MEDIO_ANCHO_BRAZO_TIBIA)])],
                   agujeros=[asiento((0, 0), R684, PRE['rodamiento'][0], PRE['rodamiento'][1], 'rodilla'),
                             dict(centro=[0, 0], D=CONTRALOJA_CABEZA, y0=PRE['arandela'][0], y1=PRE['cabeza'][1], funcion='rebaje de la cabeza (enrasada)')],
                   insertos=[ins(TL, g['Y_TIBIA_E'][1], d=INSERTO_M3_LARGO)],
                   nota=f'Balancín de la tibia integrado: pasador a {fmt(RC)} mm y φ = {fmt(PHI)}° de la tibia.'))
    P.append(Pieza('tibia_brazo_int', 'Tibia · brazo interior', 'tibia', g['Y_TIBIA_I'],
                   [parte(circulos=[(0, 0, R_RODILLA_TIBIA)], rects=[(0, TIBIA_RECTO, -MEDIO_ANCHO_BRAZO_TIBIA, MEDIO_ANCHO_BRAZO_TIBIA)])],
                   agujeros=[asiento((0, 0), R684, PRI['rodamiento'][0], PRI['rodamiento'][1], 'rodilla')]))
    P.append(Pieza('tibia_union', 'Tibia · puente entre brazos y tubo', 'tibia', (g['Y_TIBIA_I'][0], g['Y_TIBIA_E'][1]),
                   [parte(rects=[(TIBIA_RECTO, TIBIA_RECTO + TIBIA_UNION, -TUBO['ancho_arriba'] / 2, TUBO['ancho_arriba'] / 2)])]))
    P.append(Pieza('tibia_tubo', 'Tibia · tubo', 'tibia', (TUBO['y0'], TUBO['y1']),
                   [parte(poligono=[(TIBIA_RECTO, -TUBO['ancho_arriba'] / 2), (L2 - 9, -TUBO['ancho_abajo'] / 2),
                                    (L2 - 9, TUBO['ancho_abajo'] / 2), (TIBIA_RECTO, TUBO['ancho_arriba'] / 2)])]))
    P.append(Pieza('pie', 'Pie de TPU ⌀26', 'tibia', (Y_PATA - R_PIE, Y_PATA + R_PIE), [parte(circulos=[(L2, 0, R_PIE)])], material='TPU', clase='pie'))
    P.append(Pieza('tibia_resalte_T', f'Tibia · {ARAND}', 'tibia', PL['resalte'], [parte(circulos=[(TL[0], TL[1], RESALTE['D'] / 2)])],
                   'comprada', 'acero', 'cabeza'))
    P.append(Pieza('cabeza_T', 'Cabeza del pasador T', 'tibia', PL['cabeza'], [parte(circulos=[(TL[0], TL[1], CABEZA['D'] / 2)])], 'comprada', 'acero', 'cabeza'))
    # ---------------------------------------------------------------- balancín doble (origen cadera, ángulo θ del brazo 2)
    PB = g['PILA_EJE_H']
    P.append(Pieza('balancin_buje', 'Balancín doble · buje', 'balancin', g['Y_BUJE'], [parte(circulos=[(0, 0, R_BUJE)])],
                   agujeros=[asiento((0, 0), R684, PB['rodamiento_1'][0], PB['rodamiento_1'][1], 'eje del balancín doble'),
                             dict(centro=[0, 0], D=6.6, y0=PB['separador'][0], y1=PB['separador'][1], funcion='labio entre rodamientos'),
                             asiento((0, 0), R684, PB['rodamiento_2'][0], g['Y_BUJE'][1], 'eje del balancín doble; el 684 asoma '
                                     f'{fmt(PB["rodamiento_2"][1] - g["Y_BUJE"][1])} mm')],
                   nota='Cara exterior enrasada con el brazo 1 (121,8): la pieza apoya plana en la cama.'))
    P.append(Pieza('balancin_brazo2', 'Balancín doble · plano 1: brazo 2 (a la biela larga) y alma hasta el brazo 1', 'balancin', g['Y_P1'],
                   [parte(circulos=[(0, 0, R_BUJE), (RC, 0, R_EXTREMO), (B1L[0], B1L[1], R_EXTREMO)])], insertos=[ins((RC, 0), g['Y_P1'][1], d=INSERTO_M3_LARGO)],
                   nota='El alma une los dos brazos en el plano 1: el par pasa del brazo 1 al 2 a lo largo de las capas, no torciendo el buje entre capas.'))
    P.append(Pieza('balancin_realce2', 'Balancín doble · realce del brazo 2 (hacia dentro)', 'balancin', g['Y_REALCE_B2'],
                   [parte(circulos=[(REALCE_BRAZO2['s0'], 0, REALCE_BRAZO2['r0']), (RC, 0, R_EXTREMO)])],
                   nota=f'Brazo 2 de {fmt(g["Y_P1"][1] - g["Y_REALCE_B2"][0])} mm desde r = {fmt(REALCE_BRAZO2["s0"] - REALCE_BRAZO2["r0"], 0)}: '
                        'esquiva el círculo del colgador (r 6,5).'))
    P.append(Pieza('balancin_brazo1', f'Balancín doble · brazo 1 (a la biela corta, β = {fmt(beta_g, 0)}°)', 'balancin', (g['Y_P1'][1], g['Y_P2'][1]),
                   [parte(circulos=[(0, 0, R_BUJE), (B1L[0], B1L[1], R_EXTREMO)])], insertos=[ins(B1L, g['Y_P2'][1], d=INSERTO_M3_LARGO)]))
    P.append(Pieza('balancin_resalte_B2', f'Balancín · B2 · {ARAND}', 'balancin', PL['resalte'], [parte(circulos=[(RC, 0, RESALTE['D'] / 2)])],
                   'comprada', 'acero', 'cabeza'))
    P.append(Pieza('balancin_resalte_B1', f'Balancín · B1 · {ARAND}', 'balancin', PC['resalte'], [parte(circulos=[(B1L[0], B1L[1], RESALTE['D'] / 2)])],
                   'comprada', 'acero', 'cabeza'))
    P.append(Pieza('cabeza_B2', 'Cabeza del pasador B2', 'balancin', PL['cabeza'], [parte(circulos=[(RC, 0, CABEZA['D'] / 2)])], 'comprada', 'acero', 'cabeza'))
    P.append(Pieza('cabeza_B1', 'Cabeza del pasador B1', 'balancin', PC['cabeza'], [parte(circulos=[(B1L[0], B1L[1], CABEZA['D'] / 2)])], 'comprada', 'acero', 'cabeza'))
    # ---------------------------------------------------------------- manivela (origen eje del servo, ángulo θ1)
    P.append(Pieza('manivela', 'Manivela del servo de rodilla', 'manivela', g['Y_P2'],
                   [parte(circulos=[(0, 0, R_MANIVELA), (RC, 0, R_EXTREMO)])],
                   agujeros=[dict(centro=[round(7 * math.cos(rad(45 + 90 * k)), 3), round(7 * math.sin(rad(45 + 90 * k)), 3)],
                                  D=AVELLANADO_M3['agujero'], funcion='M3 avellanado al disco motriz') for k in range(4)]
                   + [dict(centro=[0, 0], D=6.0, y0=g['Y_P2'][0], y1=g['Y_P2'][0] + REBAJE_CENTRAL,
                           funcion='rebaje para la cabeza del tornillo central del disco (POR VERIFICAR)')],
                   insertos=[ins((RC, 0), g['Y_P2'][1], d=INSERTO_M3_MEDIO),
                             ins((0, 0), g['Y_P2'][1], d=INSERTO_M3_CORTO, disponible=E - REBAJE_CENTRAL,
                                 nota=('sin fondo: el agujero desemboca en el rebaje del tornillo central. Meterlo con una placa plana de '
                                       'apoyo por la cara del disco y dejarlo enrasado.') if E - REBAJE_CENTRAL - INSERTO_M3_CORTO['largo'] < 0.2 else None)],
                   nota=f'Cara exterior plana ({fmt(g["Y_P2"][1])}). El inserto corto del eje recibe el tornillo del apoyo exterior (hombro '
                        f'{fmt(PM["hombro"], 0)}): su rosca debe medir ≤ {fmt(E - REBAJE_CENTRAL)} mm para no tocar la cabeza del tornillo central '
                        f'del disco, que tiene que caber en el rebaje de {fmt(REBAJE_CENTRAL)} mm (POR VERIFICAR). Si la cabeza mide 0,5 mm o '
                        'menos, REBAJE_CENTRAL = 0,5 deja 0,5 mm de fondo al inserto.'))
    P.append(Pieza('manivela_realce', 'Manivela · realce del brazo (hacia el servo)', 'manivela', g['Y_REALCE_MANIVELA'],
                   [parte(circulos=[(REALCE_MANIVELA['s0'], 0, REALCE_MANIVELA['r0']), (RC, 0, R_EXTREMO)])],
                   nota=f'Brazo de {fmt(g["Y_P2"][1] - g["Y_REALCE_MANIVELA"][0])} mm desde r = {fmt(REALCE_MANIVELA["s0"] - REALCE_MANIVELA["r0"])}, '
                        f'fuera del disco (r {fmt(DISCO_D / 2)}); queda a 0,5 mm de la cara de salida del servo (POR VERIFICAR que sea plana fuera del disco).'))
    P.append(Pieza('manivela_cubo', 'Manivela · separador del apoyo: 2 arandelas 4×6×0,5 (antes cubo impreso)', 'manivela', PM['cubo'],
                   [parte(circulos=[(0, 0, R_CUBO_MANIVELA)])], 'comprada', 'acero', 'cabeza',
                   nota='Con la arandela de «manivela_resalte» son 3 arandelas entre la cara de la manivela y el aro interior del 684 de la placa 5.'))
    P.append(Pieza('manivela_resalte', f'Manivela · apoyo · {ARAND}', 'manivela', PM['resalte'], [parte(circulos=[(0, 0, RESALTE['D'] / 2)])],
                   'comprada', 'acero', 'cabeza'))
    P.append(Pieza('manivela_resalte_M', f'Manivela · M · {ARAND}', 'manivela', PC['resalte'], [parte(circulos=[(RC, 0, RESALTE['D'] / 2)])],
                   'comprada', 'acero', 'cabeza'))
    P.append(Pieza('cabeza_M', 'Cabeza del pasador M', 'manivela', PC['cabeza'], [parte(circulos=[(RC, 0, CABEZA['D'] / 2)])], 'comprada', 'acero', 'cabeza'))
    # ---------------------------------------------------------------- bielas
    ojo = lambda s, rod, y: asiento((s, 0), rod, y, y + rod['B'], 'ojo de biela')  # noqa: E731
    RB = ROD_BIELA

    def rebajes(L, y):
        if RB['B'] >= E - 1e-9:
            return []                                          # el rodamiento llena la biela: sin rebaje
        return [dict(centro=[s, 0], D=CONTRALOJA_CABEZA, y0=y[0] + RB['B'], y1=y[1], funcion='rebaje cara exterior') for s in (0.0, L)]
    EL, ma0 = ENSANCHE_LARGA, MEDIO_ANCHO_BIELA
    ensanche = [(EL['s0'] - EL['rampa'], -ma0), (EL['s0'], -EL['medio_ancho']), (EL['s1'], -EL['medio_ancho']), (EL['s1'] + EL['rampa'], -ma0),
                (EL['s1'] + EL['rampa'], ma0), (EL['s1'], EL['medio_ancho']), (EL['s0'], EL['medio_ancho']), (EL['s0'] - EL['rampa'], ma0)]
    P.append(Pieza('biela_larga', f'Biela larga ({fmt(L1, 2).rstrip("0").rstrip(",")})', 'biela_larga', g['Y_P2'],
                   [parte(circulos=[(0, 0, R_OJO)]), parte(circulos=[(L1, 0, R_OJO)]), parte(rects=[(0, L1, -ma0, ma0)]), parte(poligono=ensanche)],
                   clase='biela', agujeros=[ojo(0, RB, g['Y_P2'][0]), ojo(L1, RB, g['Y_P2'][0])] + rebajes(L1, g['Y_P2']),
                   nota=f'Sección en T: placa de 4 mm (ancho {fmt(2 * ma0, 0)}, {fmt(2 * EL["medio_ancho"], 0)} entre s = {fmt(EL["s0"], 0)} y {fmt(EL["s1"], 0)}) '
                        f'y nervio de {fmt(2 * NERVIO_LARGA["medio_ancho"], 0)} × {fmt(NERVIO_LARGA["alto"], 0)} por fuera. Imprimir plana con la cara '
                        'interior en la cama (nervio hacia arriba), con el mismo material y orientación que el muslo.'))
    P.append(Pieza('biela_larga_nervio', 'Biela larga · nervio contra el pandeo', 'biela_larga',
                   (g['Y_P2'][1], g['Y_P2'][1] + NERVIO_LARGA['alto']),
                   [parte(rects=[(NERVIO_LARGA['s0'], NERVIO_LARGA['s1'], -NERVIO_LARGA['medio_ancho'], NERVIO_LARGA['medio_ancho'])])], clase='biela'))
    NC = NERVIO_CORTA
    P.append(Pieza('biela_corta', f'Biela corta ({fmt(ZK, 2)})', 'biela_corta', g['Y_P3'],
                   [parte(circulos=[(0, 0, R_OJO)]), parte(circulos=[(ZK, 0, R_OJO)]), parte(rects=[(0, ZK, -ma0, ma0)])],
                   clase='biela', agujeros=[ojo(0, RB, g['Y_P3'][0]), ojo(ZK, RB, g['Y_P3'][0])] + rebajes(ZK, g['Y_P3']),
                   nota=f'Sección en T con nervio de {fmt(2 * NC["medio_ancho"], 0)} × {fmt(NC["alto"])} por fuera. Imprimir plana (nervio hacia arriba), '
                        'en la misma tanda que la placa 5 (fija la distancia entre ejes de la etapa 1).'))
    P.append(Pieza('biela_corta_nervio', 'Biela corta · nervio contra el pandeo', 'biela_corta', (g['Y_P3'][1], g['Y_P3'][1] + NC['alto']),
                   [parte(rects=[(NC['margen'], ZK - NC['margen'], -NC['medio_ancho'], NC['medio_ancho'])])], clase='biela'))
    return P


# parejas coaxiales por diseño (la cabeza va dentro del rebaje del ojo; el resalte pasa por el labio ⌀6,6 del buje; el
# saliente de la placa interior del muslo entra en el hueco de la carcasa alrededor del disco pasivo, POR VERIFICAR su ⌀)
EXCLUIR = {frozenset(p) for p in [('biela_larga', 'cabeza_B2'), ('biela_larga', 'cabeza_T'), ('biela_corta', 'cabeza_B1'),
                                  ('biela_corta', 'cabeza_M'), ('placa5_buje_S', 'manivela_resalte'),
                                  ('servo_cadera', 'muslo_saliente_int')]}


# ====================================================================== 5. CINEMÁTICA
def marcos(q1, q2, g, beta_g, sx=1):
    """Marco (origen, ángulo) de cada grupo para la pose (q1, q2) en rad. sx = -1 refleja en x lo fijo (pata trasera)."""
    th = q1 + q2 + rad(PHI)
    th1 = th + rad(beta_g)
    H, S = np.zeros(2), np.array([0.0, g['Z_K']])
    K, B2, B1 = L1 * e(q1), RC * e(th), RC * e(th1)
    return {'fijo': (None, None, sx), 'muslo': (H, q1), 'tibia': (K, q1 + q2), 'balancin': (H, th), 'manivela': (S, th1),
            'biela_larga': (B2, q1), 'biela_corta': (B1, math.pi)}


def a_mundo(P, marco):
    if marco[1] is None:
        return P * np.array([marco[2], 1.0])
    o, a = marco
    c, s = math.cos(a), math.sin(a)
    return np.c_[o[0] + P[:, 0] * s + P[:, 1] * c, o[1] - P[:, 0] * c + P[:, 1] * s]


def puntos(q1, q2, g, beta_g):
    th = q1 + q2 + rad(PHI)
    th1 = th + rad(beta_g)
    K = L1 * e(q1)
    S = np.array([0.0, g['Z_K']])
    return dict(H=np.zeros(2), S=S, K=K, B2=RC * e(th), T=K + RC * e(th), B1=RC * e(th1), M=S + RC * e(th1),
                pie=K + L2 * e(q1 + q2), theta=th, theta1=th1)


# ====================================================================== 6. MARCHAS Y POSES
def muestrear(m, T, ciclos, dt):
    ts = np.arange(0, ciclos * T, dt)
    Q, tau, fz = np.zeros((len(ts), 4, 2)), np.zeros((len(ts), 4)), np.zeros((len(ts), 4))
    for j, t in enumerate(ts):
        b, yaw = m.cuerpo(t)
        R = rotz(yaw)
        apoyos = []
        for i, (sx, sy, _) in enumerate(LEGS):
            pw, c = m.pie(i, t)
            _, q1, q2, xk, xs = ik3(R.T @ (pw - b), sx, sy, L1, L2)
            Q[j, i] = (q1, q2)
            if c:
                apoyos.append((i, pw, xs - xk))
        f = reparto(b[:2], [a[1][:2] for a in apoyos], MASA_ROBOT)
        for (i, _, brazo), fi in zip(apoyos, f):
            tau[j, i], fz[j, i] = fi * brazo / 1000, fi
    return ts, Q, tau, fz


def trote(k=None):
    """Trote de lazo propio de ajuste_marchas.py: 160 mm/s y alza 25 con 80/85, a escala k = (L1 + L2) / 165."""
    k = K_MARCHA if k is None else k
    T = 0.95
    m = Marcha(L1, L2, T, {'LF': (0, T / 2), 'RH': (0, T / 2), 'RF': (T / 2, T / 2), 'LH': (T / 2, T / 2)}, v=(160.0 * k, 0), alza=25.0 * k)
    ts, Q, tau, fz = muestrear(m, T, 2, 1 / 250)
    k = ts >= T
    return ts[k] - T, Q[k], tau[k], fz[k], T


def paso_estatico(Tsw=0.6, Tsh=0.5, A=22.0, alza=20.0, S=100.0, k=None):
    """Paso estático con balanceo de ajuste_marchas.py; paso S y alza a escala k (el balanceo A es lateral: no cambia)."""
    k = K_MARCHA if k is None else k
    S, alza = S * k, alza * k
    T = 4 * Tsw + 2 * Tsh
    vu, t = {}, Tsh
    vu['LH'] = (t, Tsw); t += Tsw
    vu['LF'] = (t, Tsw); t += Tsw
    t += Tsh
    vu['RH'] = (t, Tsw); t += Tsw
    vu['RF'] = (t, Tsw)

    def bal(tt):
        tc = tt % T
        if tc < Tsh:
            return A - 2 * A * minjerk(tc / Tsh)
        tc -= Tsh
        if tc < 2 * Tsw:
            return -A
        tc -= 2 * Tsw
        if tc < Tsh:
            return -A + 2 * A * minjerk(tc / Tsh)
        return A
    m = Marcha(L1, L2, T, vu, v=(S / (T - Tsw), 0), alza=alza, balanceo=bal)
    ts, Q, tau, fz = muestrear(m, T, 2, 1 / 100)
    k = ts >= T
    return ts[k] - T, Q[k], tau[k], fz[k], T


def poses_tipo(Qtr, Qpa, patas, echado):
    """Lista (q1, q2, etiqueta) de una pata tipo (delantera o trasera)."""
    out = []
    for i in patas:
        n = LEGS[i][2]
        out += [(q[0], q[1], f'trote {n} t={j}') for j, q in enumerate(Qtr[::2, i])]
        out += [(q[0], q[1], f'paso {n} t={j}') for j, q in enumerate(Qpa[::2, i])]
    out += [(q1, q2, f'echado-de pie {k}') for k, (q1, q2) in enumerate(echado)]
    return out


# ====================================================================== 7. CHOQUES
def pares_a_comprobar(piezas, grupos=None):
    out = []
    for a, b in itertools.combinations(range(len(piezas)), 2):
        A, B = piezas[a], piezas[b]
        if A.grupo == B.grupo or frozenset((A.id, B.id)) in EXCLUIR:
            continue
        if grupos is not None and (A.grupo not in grupos or B.grupo not in grupos):
            continue
        if A.y[0] < B.y[1] - 1e-9 and B.y[0] < A.y[1] - 1e-9:
            out.append((a, b))
    return out


def comprobar(piezas, pares, poses, g, beta_g, sx, umbral=12.0):
    """Holgura mínima de cada pareja en todas las poses. Devuelve {(a, b): (holgura, etiqueta)} y la envolvente en z."""
    res = {p: (np.inf, '') for p in pares}
    env = {i: [np.inf, -np.inf] for i in range(len(piezas))}
    fijos = {}
    for q1, q2, et in poses:
        mc = marcos(q1, q2, g, beta_g, sx)
        W = {}
        for i, P in enumerate(piezas):
            if P.grupo == 'fijo' and i in fijos:
                W[i] = fijos[i]
                continue
            polys = [a_mundo(poly, mc[P.grupo]) for poly in P.polys]
            cens = [a_mundo(c[None], mc[P.grupo])[0] for c in P.cen]
            W[i] = (polys, cens)
            if P.grupo == 'fijo':
                fijos[i] = W[i]
            zz = np.vstack(polys)[:, 1]
            env[i][0], env[i][1] = min(env[i][0], zz.min()), max(env[i][1], zz.max())
        for a, b in pares:
            (pa, ca), (pb, cb) = W[a], W[b]
            best = np.inf
            for A, cA, rA in zip(pa, ca, piezas[a].rad):
                for B, cB, rB in zip(pb, cb, piezas[b].rad):
                    cota = np.linalg.norm(cA - cB) - rA - rB
                    d = cota if cota > umbral else distancia(A, B)
                    best = min(best, d)
            if best < res[(a, b)][0]:
                res[(a, b)] = (best, et)
    return res, env


# ====================================================================== 8. ABDUCCIÓN (vista de frente, y-z)
def _recortar_caja(P, y0, y1, z0, z1):
    """Sutherland-Hodgman del polígono P contra la caja [y0,y1]×[z0,z1]."""
    def clip(P, k, lim, mayor):
        out = []
        n = len(P)
        for i in range(n):
            a, b = P[i], P[(i + 1) % n]
            ina = a[k] >= lim if mayor else a[k] <= lim
            inb = b[k] >= lim if mayor else b[k] <= lim
            if ina:
                out.append(a)
            if ina != inb:
                t = (lim - a[k]) / (b[k] - a[k])
                out.append(a + t * (b - a))
        return out
    Q = list(P)
    for k, lim, mayor in ((0, y0, True), (0, y1, False), (1, z0, True), (1, z1, False)):
        Q = clip(Q, k, lim, mayor)
        if not Q:
            return []
    return Q


def regiones_cuerpo(recortada=False):
    """Cuerpo en la vista de frente (como rodilla_biela.py): falda, tapa y cuna (fuera del radio 27 del eje)."""
    if recortada:
        return [('tapa', (-200.0, 50.0, 50.0, 52.0)), ('cuna', (-200.0, 58.0, -18.0, 26.0))]
    return [('falda', (57.5, 60.0, 26.0, 50.0)), ('tapa', (-200.0, 60.0, 50.0, 52.0)), ('cuna', (-200.0, 58.0, -18.0, 26.0))]


def choca_region(Pr, nombre, caja, margen):
    y0, y1, z0, z1 = caja
    if nombre == 'cuna':
        Q = _recortar_caja(Pr, y0 - margen, y1 + margen, z0 - margen, z1 + margen)
        return bool(Q) and any(math.hypot(q[0] - Y_ABD, q[1] - Z_ABD) > 27.0 - margen for q in Q)
    B = np.array([[y0, z0], [y1, z0], [y1, z1], [y0, z1]])
    return distancia(Pr, B) < margen


def limite_abduccion(rects, recortada=False, margen=HOLG, paso=0.1, amax=80.0):
    """Primer ángulo de abducción hacia fuera (lo de arriba gira hacia el cuerpo) con contacto. rects: (nombre, y0, y1, z0, z1)."""
    regiones = regiones_cuerpo(recortada)
    base = [(n, np.array([[y0, z0], [y1, z0], [y1, z1], [y0, z1]], float)) for n, y0, y1, z0, z1 in rects]
    for a in np.arange(0.0, amax + 1e-9, paso):
        c, s = math.cos(rad(a)), math.sin(rad(a))
        for n, P in base:
            Pr = np.c_[Y_ABD + (P[:, 0] - Y_ABD) * c - (P[:, 1] - Z_ABD) * s, Z_ABD + (P[:, 0] - Y_ABD) * s + (P[:, 1] - Z_ABD) * c]
            for rn, caja in regiones:
                if choca_region(Pr, rn, caja, margen):
                    return a, n, rn
    return None, None, None


# ====================================================================== 9. SENSIBILIDAD (cuatro barras exacto)
def balancin_salida(O, r, P, l, a_ideal):
    """Ángulo (convención e) del balancín de centro O y radio r cuyo pasador está a l de P; rama más cercana a a_ideal."""
    d = P - O
    D = np.linalg.norm(d, axis=-1)
    k = (r ** 2 + D ** 2 - l ** 2) / (2 * r * D)
    valido = np.abs(k) <= 1.0
    w = np.arccos(np.clip(k, -1, 1))
    base = np.arctan2(d[..., 1], d[..., 0]) + math.pi / 2
    cand = np.stack([base + w, base - w])
    err = np.abs((cand - a_ideal + math.pi) % (2 * math.pi) - math.pi)
    a = np.where(err[0] <= err[1], cand[0], cand[1])
    Bp = O + r * np.stack([np.sin(a), -np.cos(a)], -1)
    u, v = Bp - P, Bp - O
    sen_mu = np.abs(u[..., 0] * v[..., 1] - u[..., 1] * v[..., 0]) / (np.linalg.norm(u, axis=-1) * np.linalg.norm(v, axis=-1))
    return a, sen_mu, valido


def rodilla_real(q1, q2, g, beta_g, err):
    """q2 real con errores err = dict(l_c, l_l, r_m, r_b1, r_b2, r_t, ex, ez, dZK, dL1) (mm), mandando el servo a lo ideal."""
    b = rad(beta_g)
    th = q1 + q2 + rad(PHI)
    th1 = th + b                                                   # orden ideal al servo
    Hp = np.stack([np.zeros_like(q1) + err.get('ex', 0.0), np.zeros_like(q1) + err.get('ez', 0.0)], -1)
    S = np.stack([np.zeros_like(q1), np.zeros_like(q1) + g['Z_K'] + err.get('dZK', 0.0)], -1)
    ev = lambda a: np.stack([np.sin(a), -np.cos(a)], -1)          # noqa: E731
    M = S + (RC + err.get('r_m', 0.0)) * ev(th1)
    psi, s1, v1 = balancin_salida(Hp, RC + err.get('r_b1', 0.0), M, g['Z_K'] + err.get('l_c', 0.0), th1)
    th_r = psi - b
    B2 = Hp + (RC + err.get('r_b2', 0.0)) * ev(th_r)
    K = (L1 + err.get('dL1', 0.0)) * ev(q1)
    tau, s2, v2 = balancin_salida(K, RC + err.get('r_t', 0.0), B2, L1 + err.get('l_l', 0.0), th_r)
    q2r = tau - rad(PHI) - q1
    return q2r, s1, s2, v1 & v2


# ====================================================================== 10. CARGAS Y ESTRUCTURA
def ymed(r):
    return 0.5 * (r[0] + r[1])


def estados_carga(Qtr, FZtr, Qpa, FZpa, patas):
    """(etiqueta, q1, q2, fz) de cada instante con el pie apoyado: trote, paso estático y echado <-> de pie (1/4 del peso)."""
    out = []
    for nom, Q, FZ in (('trote', Qtr, FZtr), ('paso', Qpa, FZpa)):
        for j in range(len(Q)):
            for i in patas:
                if FZ[j, i] > 0:
                    out.append((f'{nom} {LEGS[i][2]} t={j}', Q[j, i, 0], Q[j, i, 1], FZ[j, i]))
    for k, z in enumerate(np.linspace(-FRAC_ECHADO * (L1 + L2), -FRAC_PIE * (L1 + L2), 61)):
        a, b = ik2(0.0, z, L1, L2)
        out.append((f'echado-de pie {k}', a, b, 0.25 * MASA_ROBOT * G))
    return out


def geometria_cargas(g):
    """Posiciones en y (mm) de las cargas y de los apoyos, y repartos entre apoyos (vigas apoyadas en dos puntos)."""
    PH, PM = g['PILA_EJE_H'], g['PILA_MANIVELA']
    c = dict(y_L=ymed(g['PILA_LARGA']['rodamiento']), y_C=ymed(g['PILA_CORTA']['rodamiento']),
             y_Ke=ymed(g['PILA_RODILLA_E']['rodamiento']), y_Ki=ymed(g['PILA_RODILLA_I']['rodamiento']), y_pie=Y_PATA,
             c1=ymed(PH['rodamiento_1']), c2=ymed(PH['rodamiento_2']), yc=ymed(g['Y_COLG']), yp=ymed(PH['taladro_placa5']),
             yd=ymed(g['Y_DISCO_R']), ya=ymed(PM['rodamiento']))
    c['aT'] = (c['y_L'] - c['y_Ki']) / (c['y_Ke'] - c['y_Ki'])          # parte de la fuerza de la biela larga en la rodilla exterior
    c['aP'] = (c['y_pie'] - c['y_Ki']) / (c['y_Ke'] - c['y_Ki'])        # parte de la fuerza del pie en la rodilla exterior
    c['sL'] = (c['y_L'] - c['c1']) / (c['c2'] - c['c1'])                # parte de la biela larga en el rodamiento n.º 2 del buje
    c['sC'] = (c['y_C'] - c['c1']) / (c['c2'] - c['c1'])                # parte de la biela corta en el rodamiento n.º 2 del buje
    c['p1'] = (c['c1'] - c['yc']) / (c['yp'] - c['yc'])                 # parte del rodamiento n.º 1 que va a la placa 5
    c['p2'] = (c['c2'] - c['yc']) / (c['yp'] - c['yc'])
    c['rep5'] = (c['y_C'] - c['yd']) / (c['ya'] - c['yd'])              # parte de la biela corta que lleva el 684 de la placa 5
    return c


def cargas_uniones(g, estados, beta_g, par=None):
    """Fuerzas (N) en cada unión para cada estado (en el plano sagital). f2, f1 > 0 = compresión.
    par: si se da (N·m), la rodilla lleva ese par (caso del servo a par de bloqueo) y no hay fuerza en el pie."""
    c = geometria_cargas(g)
    filas = []
    for et, q1, q2, fz in estados:
        K = L1 * e(q1)
        pie = K + L2 * e(q1 + q2)
        if par is None:
            tau = fz * (pie[0] - K[0]) / 1000
        else:
            tau, fz = par, 0.0
        th = q1 + q2 + rad(PHI)
        th1 = th + rad(beta_g)
        f2 = tau / (RC / 1000 * math.sin(q2 + rad(PHI)))
        f1 = tau / (RC / 1000 * math.sin(th1))
        u = e(q1)
        FT, Fp = f2 * u, np.array([0.0, fz])                            # sobre la tibia: biela larga en T y suelo en el pie
        FB2, FB1, FM = -f2 * u, np.array([0.0, -f1]), np.array([0.0, f1])
        Rke, Rki = c['aT'] * FT + c['aP'] * Fp, (1 - c['aT']) * FT + (1 - c['aP']) * Fp
        R1 = (1 - c['sL']) * FB2 + (1 - c['sC']) * FB1
        R2 = c['sL'] * FB2 + c['sC'] * FB1
        Rp = c['p1'] * R1 + c['p2'] * R2
        Rc = R1 + R2 - Rp
        P5 = Rp + np.array([0.0, c['rep5'] * f1])                      # sobre la placa 5: eje del balancín + apoyo de la manivela
        filas.append(dict(
            et=et, q1=q1, q2=q2, fz=fz, tau=tau, f2=f2, f1=f1, th=th, th1=th1,
            v=dict(B2=FB2, T=FT, B1=FB1, M=FM, rodilla_ext=Rke, rodilla_int=Rki, colgador=Rc, placa5=P5),
            biela_larga=abs(f2), biela_corta=abs(f1), rodilla_ext=float(np.linalg.norm(Rke)), rodilla_int=float(np.linalg.norm(Rki)),
            rodilla=float(np.linalg.norm(FT + Fp)), buje_1=float(np.linalg.norm(R1)), buje_2=float(np.linalg.norm(R2)),
            eje_H=float(np.linalg.norm(R1 + R2)), colgador=float(np.linalg.norm(Rc)), placa5_H=float(np.linalg.norm(Rp)),
            M_eje=max(float(np.linalg.norm(Rc)) * (c['c1'] - c['yc']), float(np.linalg.norm(Rp)) * (c['yp'] - c['c2'])),
            placa5_S=c['rep5'] * abs(f1), disco_S=(1 - c['rep5']) * abs(f1),
            tornillo_disco=abs(tau) * 1000 / (4 * R_TORNILLOS_DISCO) + (1 - c['rep5']) * abs(f1) / 4))
    return filas, c


UNIONES_CARGA = [   # (clave, nombre para personas, rodamiento que la lleva o None)
    ('biela_larga', 'Pasadores B2 y T (biela larga)', 'ROD_BIELA'),
    ('biela_corta', 'Pasadores B1 y M (biela corta)', 'ROD_BIELA'),
    ('rodilla_ext', 'Rodilla, rodamiento exterior', '684ZZ'),
    ('rodilla_int', 'Rodilla, rodamiento interior', '684ZZ'),
    ('buje_1', 'Balancín doble, rodamiento n.º 1', '684ZZ'),
    ('buje_2', 'Balancín doble, rodamiento n.º 2', '684ZZ'),
    ('placa5_S', 'Apoyo de la manivela (684 en la placa 5)', '684ZZ'),
    ('disco_S', 'Disco del servo de rodilla (radial)', None),
    ('eje_H', 'Eje del balancín doble (total)', None),
    ('colgador', 'Colgador (inserto del eje)', None),
    ('placa5_H', 'Placa 5 (taladro del eje)', None),
    ('tornillo_disco', 'Cada M3 de la manivela al disco (cortante)', None),
]


def seccion_T(w, t, bn, hn):
    """Placa w × t (t a lo largo de y) con nervio bn × hn por fuera. Devuelve área, y del centroide desde la cara interior,
    inercia para flexión fuera del plano (en y) y en el plano sagital."""
    a1, a2 = w * t, bn * hn
    yc = (a1 * t / 2 + a2 * (t + hn / 2)) / (a1 + a2)
    I_f = w * t ** 3 / 12 + a1 * (t / 2 - yc) ** 2 + bn * hn ** 3 / 12 + a2 * (t + hn / 2 - yc) ** 2
    I_p = t * w ** 3 / 12 + hn * bn ** 3 / 12
    return a1 + a2, yc, I_f, I_p


def perfil_biela(L, larga):
    """Ancho en el plano w(s) y nervio (ancho, alto)(s) de la biela larga o la corta."""
    EL, ma0 = ENSANCHE_LARGA, MEDIO_ANCHO_BIELA

    def w(s):
        if larga:
            if EL['s0'] <= s <= EL['s1']:
                return 2 * EL['medio_ancho']
            if EL['s0'] - EL['rampa'] <= s < EL['s0']:
                return 2 * (ma0 + (EL['medio_ancho'] - ma0) * (s - EL['s0'] + EL['rampa']) / EL['rampa'])
            if EL['s1'] < s <= EL['s1'] + EL['rampa']:
                return 2 * (ma0 + (EL['medio_ancho'] - ma0) * (EL['s1'] + EL['rampa'] - s) / EL['rampa'])
        return 2 * ma0

    def nervio(s):
        N = NERVIO_LARGA if larga else NERVIO_CORTA
        s0, s1 = (N['s0'], N['s1']) if larga else (N['margen'], L - N['margen'])
        return (2 * N['medio_ancho'], N['alto']) if s0 <= s <= s1 else (0.0, 0.0)
    return w, nervio


def carga_critica(EI, L):
    """Carga de Euler (N) de una barra articulada en los dos extremos con rigidez EI(s) (N·mm²) dada en n puntos interiores
    equiespaciados (s = k·L/(n + 1)). De EI·w'' + P·w = 0 con w(0) = w(L) = 0: P es el menor autovalor de S·A·S, con
    A = −d²/ds² en diferencias finitas centradas y S = diag(√EI). Exacta para sección variable (el cociente de Rayleigh
    con el modo sen(πs/L) la sobrestima cuando los extremos son más flexibles que el centro). Converge con n ≈ 800."""
    EI = np.asarray(EI, float)
    n = len(EI)
    h = L / (n + 1)
    S = np.sqrt(EI)
    diag = 2.0 * EI / h ** 2
    fuera = -S[:-1] * S[1:] / h ** 2
    M = np.diag(diag) + np.diag(fuera, 1) + np.diag(fuera, -1)
    return float(np.linalg.eigvalsh(M)[0])


def pandeo_biela(L, larga, P_imp, n=800):
    """Euler con extremos articulados y sección variable (autovalor exacto, carga_critica), en los dos planos.
    Con la carga de impacto: tensión en el centro con la excentricidad entre el rodamiento y el centroide, amplificada."""
    w, nerv = perfil_biela(L, larga)
    s = np.linspace(0, L, n + 2)[1:-1]
    secs = [seccion_T(w(x), E, *nerv(x)) for x in s]
    Pf = carga_critica(E_PETG * np.array([c_[2] for c_ in secs]), L)
    Pp = carga_critica(E_PETG * np.array([c_[3] for c_ in secs]), L)
    _, _, I0f, I0p = seccion_T(2 * MEDIO_ANCHO_BIELA, E, 0.0, 0.0)
    A, yc, If, Ip = seccion_T(w(L / 2), E, *nerv(L / 2))
    exc = yc - ROD_BIELA['B'] / 2                                    # la carga pasa por el centro del rodamiento
    cfib = max(yc, E + nerv(L / 2)[1] - yc)
    amp = 1 / (1 - P_imp / Pf) if P_imp < Pf else math.inf
    sig = P_imp / A + P_imp * exc * cfib / If * amp
    N = NERVIO_LARGA if larga else dict(s0=NERVIO_CORTA['margen'], s1=L - NERVIO_CORTA['margen'])
    return dict(L=L, P_fuera=Pf, P_plano=Pp, P_fuera_placa=math.pi ** 2 * E_PETG * I0f / L ** 2,
                P_plano_placa=math.pi ** 2 * E_PETG * I0p / L ** 2, P_impacto=P_imp, factor=min(Pf, Pp) / P_imp,
                area_centro=A, excentricidad=exc, sigma_impacto=sig, ancho_centro=w(L / 2), nervio_centro=nerv(L / 2),
                nervio_s=(N['s0'], N['s1']), metodo='autovalor de la barra articulada de sección variable (diferencias finitas, n = 800)')


def W_torsion(b, t):
    """Módulo de torsión α·b·t² de un rectángulo (Roark, aproximado), b ≥ t."""
    b, t = max(b, t), min(b, t)
    return b * t ** 2 / 3 * (1 - 0.63 * t / b + 0.052 * (t / b) ** 5)


def cuerda(P, u, c):
    """Ancho del polígono convexo P (puntos (s, n)) cortado por la recta perpendicular a u a la distancia c del origen."""
    u = np.asarray(u, float) / np.linalg.norm(u)
    v = np.array([-u[1], u[0]])
    s, n = P @ u, P @ v
    cortes = []
    for i in range(len(P)):
        j = (i + 1) % len(P)
        if (s[i] - c) * (s[j] - c) <= 0 and abs(s[j] - s[i]) > 1e-12:
            cortes.append(n[i] + (c - s[i]) / (s[j] - s[i]) * (n[j] - n[i]))
    return max(cortes) - min(cortes) if len(cortes) >= 2 else 0.0


def raiz_con_alma(Fi, beta_g, brazo):
    """Flexión en el plano de un brazo del balancín doble contando el alma: en el plano 1 los dos brazos forman una placa
    (casco del buje y de los dos extremos), y el par va de un pasador al otro a través de ella, no por la raíz de cada
    brazo. Se corta la placa perpendicular al brazo a una distancia c ≥ (proyección del otro extremo + su radio), para que
    del lado del pasador no quede el otro, con el momento Fi·(RC − c) (toda la fuerza como si fuera perpendicular) y el
    espesor del plano 1 solo (E; el brazo 1 tiene además 4,5 mm del plano 2, que no se cuentan). Devuelve (σ máx, c, b).
    Es una estimación optimista: solo cortes perpendiculares al brazo, momento respecto al eje del brazo (el centro de la
    cuerda queda desplazado) y sin la axial. Con cortes rectos de cualquier ángulo, la fuerza en la peor dirección y la
    axial, dos comprobaciones aparte dieron 5,9 y 6,9 MPa en el brazo 2 de la trasera (según qué cortes se admiten), frente
    a los 2,7 de aquí: sigue muy por debajo de 20 MPa."""
    b = rad(beta_g)
    placa = casco(np.vstack([circ((0, 0), R_BUJE), circ((RC, 0), R_EXTREMO), circ((RC * math.cos(b), RC * math.sin(b)), R_EXTREMO)]))
    u = np.array([1.0, 0.0]) if brazo == 'brazo2' else np.array([math.cos(b), math.sin(b)])
    c0 = max(R_BUJE, RC * math.cos(b) + R_EXTREMO)
    peor = (0.0, c0, cuerda(placa, u, c0))
    for cc in np.linspace(c0, RC, 41)[:-1]:
        bb = cuerda(placa, u, cc)
        sig = 6 * Fi * (RC - cc) / (E * bb ** 2) if bb > 0 else math.inf
        if sig > peor[0]:
            peor = (sig, cc, bb)
    return peor


def comprobar_brazos(g, filas, c, beta_g=None):
    """Brazos con un pasador en voladizo: el rodamiento queda a e_y del plano medio del brazo y lo dobla o lo tuerce fuera
    de su plano. Con el impacto (× FACTOR_IMPACTO). Devuelve una fila por brazo, con y sin el realce."""
    beta_g = BETA_D if beta_g is None else beta_g
    yP1, yP2, yM_e, yM_i = g['Y_P1'], g['Y_P2'], g['Y_MUSLO_E'], g['Y_MUSLO_I']
    INS = {'brazo2': INSERTO_M3_LARGO, 'balancin_tibia': INSERTO_M3_LARGO, 'brazo1': INSERTO_M3_LARGO, 'manivela': INSERTO_M3_MEDIO,
           'muslo_ext': INSERTO_M3_LARGO, 'muslo_int': INSERTO_M3_LARGO}   # el inserto que lleva cada brazo en su pasador
    e_cara = RESALTE['t'] + ROD_BIELA['B'] / 2                       # del centro del rodamiento a la cara del brazo
    d3 = 2.387                                                       # ⌀ de núcleo de M3 (ISO 724)
    brazos = [  # (id, nombre, vector, dirección del brazo, (y0, y1) con realce, (y0, y1) sin realce, y de la carga, b, raíz (r, b, t) o None)
        ('brazo2', 'Brazo 2 del balancín doble (B2)', 'B2', 'th', (g['Y_REALCE_B2'][0], yP1[1]), yP1, c['y_L'], 2 * R_EXTREMO,
         (R_BUJE, 2 * (R_BUJE + (R_EXTREMO - R_BUJE) * R_BUJE / RC), E)),
        ('balancin_tibia', 'Balancín de la tibia (T)', 'T', 'th', g['Y_TIBIA_E'], g['Y_TIBIA_E'], c['y_L'], 2 * R_EXTREMO, None),
        ('brazo1', 'Brazo 1 del balancín doble (B1)', 'B1', 'th1', (yP1[0], yP2[1]), yP2, c['y_C'], 2 * R_EXTREMO,
         (R_BUJE, 2 * (R_BUJE + (R_EXTREMO - R_BUJE) * R_BUJE / RC), E)),
        ('manivela', 'Manivela del servo (M)', 'M', 'th1', (g['Y_REALCE_MANIVELA'][0], yP2[1]), yP2, c['y_C'], 2 * R_EXTREMO,
         (R_MANIVELA, 2 * (R_MANIVELA + (R_EXTREMO - R_MANIVELA) * R_MANIVELA / RC), E)),
        ('muslo_ext', 'Placa exterior del muslo en la rodilla', 'rodilla_ext', 'q1', (g['Y_REALCE_MUSLO_E'][0], yM_e[1]), yM_e, c['y_Ke'],
         2 * R_RODILLA_MUSLO, None),
        ('muslo_int', 'Placa interior del muslo en la rodilla', 'rodilla_int', 'q1', (yM_i[0], g['Y_REALCE_MUSLO_I'][1]), yM_i, c['y_Ki'],
         2 * R_RODILLA_MUSLO, None),
    ]
    out = []
    for id_, nom, clave, ang, yr, y0, ycarga, b, raiz in brazos:
        res = {}
        for etiqueta, (ya, yb) in (('con_realce', yr), ('sin_realce', y0)):
            t = yb - ya
            ey = abs(ycarga - ymed((ya, yb)))
            Wb, Wt = b * t ** 2 / 6, W_torsion(b, t)
            peor, et_p, Fmax = 0.0, '', 0.0
            for f in filas:
                F = f['v'][clave]
                d = e(f[ang])
                Fr, Ft = abs(F @ d), abs(F[0] * d[1] - F[1] * d[0])
                svm = math.hypot(ey * Fr / Wb, math.sqrt(3) * ey * Ft / Wt)
                if svm > peor:
                    peor, et_p = svm, f['et']
                Fmax = max(Fmax, float(np.linalg.norm(F)))
            res[etiqueta] = dict(espesor=t, e_y=ey, sigma_estatica=peor, sigma_impacto=FACTOR_IMPACTO * peor, pose=et_p)
        Fi = FACTOR_IMPACTO * Fmax
        fila = dict(id=id_, nombre=nom, F_estatica=Fmax, F_impacto=Fi, **res)
        if raiz is not None:
            r0, b0, t0 = raiz
            fila['sigma_raiz_impacto'] = Fi * (RC - r0) / (t0 * b0 ** 2 / 6)   # brazo suelto (sin el alma): cota superior
            if id_ in ('brazo2', 'brazo1'):
                s_, c_, b_ = raiz_con_alma(Fi, beta_g, id_)
                fila['sigma_raiz_alma_impacto'], fila['raiz_alma_corte'], fila['raiz_alma_cuerda'] = s_, c_, b_
            fila['sigma_raiz_criterio'] = fila.get('sigma_raiz_alma_impacto', fila['sigma_raiz_impacto'])
            fila['raiz_cumple'] = fila['sigma_raiz_criterio'] <= SIGMA_CAPA / FS_PLASTICO
        Mi = Fi * e_cara                                            # momento en la cara del brazo (rosca e inserto)
        pres = lambda D_, L_: Fi / (D_ * L_) + 6 * Mi / (D_ * L_ ** 2)   # noqa: E731
        d_ins = INS[id_]
        fila['inserto_largo'] = d_ins['largo']
        fila['presion_inserto_impacto'] = pres(d_ins['D_ext'], d_ins['largo'])
        fila['presion_inserto_impacto_4mm'] = pres(INSERTO_M3['D_ext'], INSERTO_M3['largo'])
        fila['sigma_rosca_impacto'] = 32 * Mi / (math.pi * d3 ** 3)
        out.append(fila)
    return out


def comprobar_colgador(g, filas, zt):
    """Colgador: voladizo en su plano desde la base hasta el eje (z_r = 0). Trapecio de ancho lineal entre el círculo
    del eje (2 · R_COLGADOR) y la raíz (COLGADOR_RAIZ, en z_r = zt − 1). Tensión máxima en la sección peor."""
    Fx = max(abs(f['v']['colgador'][0]) for f in filas)
    Fz = max(abs(f['v']['colgador'][1]) for f in filas)
    zz = np.linspace(0.5, zt, 200)
    w_tr = 2 * R_COLGADOR + (COLGADOR_RAIZ[1] - COLGADOR_RAIZ[0] - 2 * R_COLGADOR) * np.clip(zz / (zt - 1.0), 0, 1)
    w_rec = np.full_like(zz, 2 * MEDIO_ANCHO_COLGADOR)
    s = lambda w: (6 * FACTOR_IMPACTO * Fx * zz / (E_COLG * w ** 2) + FACTOR_IMPACTO * Fz / (E_COLG * w)).max()  # noqa: E731
    return dict(Fx_estatica=Fx, Fz_estatica=Fz, sigma_impacto_trapecio=float(s(w_tr)), sigma_impacto_recto_14=float(s(w_rec)))


def comprobar_puente(g, filas, c):
    """Unión del puente (y ≥ Y_SR[1]) con el resto del soporte: la placa 5 le carga en su plano a ~10 mm de la raíz.
    Sin el puente bajo, la raíz es base + realce (6 mm de alto); con él, todo el alto del puente bajo y el puente."""
    y_raiz = g['Y_SR'][1]
    brazo = ymed((c['ya'], c['yp'])) - y_raiz
    bx = X_PUENTE[1] - X_PUENTE[0]
    Fz = max(abs(f['v']['placa5'][1]) for f in filas)
    Fx = max(abs(f['v']['placa5'][0]) for f in filas)
    h_sin = E_BASE + g['elev']
    h_con = (g['Z_SERVO_ROD'][1] - Z_CAD) - PUENTE_BAJO_Z0
    sig = lambda h: FACTOR_IMPACTO * brazo * (6 * Fz / (bx * h ** 2) + 6 * Fx / (h * bx ** 2))  # noqa: E731
    return dict(Fz_estatica=Fz, Fx_estatica=Fx, brazo=brazo, alto_sin=h_sin, alto_con=h_con,
                sigma_impacto_sin=sig(h_sin), sigma_impacto_con=sig(h_con))


def comprobar_estructura(g, est_tipo, beta):
    """Todo lo de la etapa de cargas para las patas delantera ('D') y trasera ('T')."""
    zt = g['zr_tope']
    R = {'tipos': {}}
    for t_, estados in est_tipo.items():
        filas, c = cargas_uniones(g, estados, beta[t_])
        bloq, _ = cargas_uniones(g, estados, beta[t_], par=PAR_BLOQUEO)
        tabla = {}
        for clave, nom, rod in UNIONES_CARGA:
            i = int(np.argmax([f[clave] for f in filas]))
            tabla[clave] = dict(nombre=nom, estatica=filas[i][clave], impacto=FACTOR_IMPACTO * filas[i][clave], pose=filas[i]['et'],
                                bloqueo=max(f[clave] for f in bloq) if clave not in ('rodilla_int', 'disco_S', 'tornillo_disco') else None)
        R['tipos'][t_] = dict(filas=filas, tabla=tabla, geo=c, tau_max=max(abs(f['tau']) for f in filas),
                              brazos=comprobar_brazos(g, filas, c, beta[t_]), colgador=comprobar_colgador(g, filas, zt),
                              puente=comprobar_puente(g, filas, c),
                              M_eje=max(f['M_eje'] for f in filas))
    # envolvente de las dos patas
    T = {k: max((R['tipos'][t_]['tabla'][k] for t_ in R['tipos']), key=lambda d: d['estatica']) for k, _, _ in UNIONES_CARGA}
    R['envolvente'] = T
    # rodamientos
    rods = []
    for clave, nom, rod in UNIONES_CARGA:
        if rod is None:
            continue
        nr = ROD_BIELA['nombre'] if rod == 'ROD_BIELA' else rod
        Pi = T[clave]['impacto']
        Pb = T[clave]['bloqueo']
        fila = dict(clave=clave, union=nom, rodamiento=nr, C0=C0_NSK[nr], Cr=CR_NSK[nr], P_estatica=T[clave]['estatica'], P_impacto=Pi,
                    s0=C0_NSK[nr] / Pi, cumple=C0_NSK[nr] / Pi >= S0_MIN, P_bloqueo=Pb,
                    C0_requerido=S0_MIN * Pi,                                   # C0 que pide el impacto con MASA_ROBOT
                    s0_bloqueo=C0_NSK[nr] / Pb if Pb else None,                 # servo de rodilla atascado a PAR_BLOQUEO
                    masa_limite=MASA_ROBOT * C0_NSK[nr] / (S0_MIN * Pi))        # kg con los que s0 llega a S0_MIN
        if rod == 'ROD_BIELA':
            fila['s0_con_MR84ZZ'] = C0_NSK['MR84ZZ'] / Pi
        if nr == '684ZZ':
            fila['C0_generico'] = C0_GENERICO_684
            fila['s0_C0_generico'] = C0_GENERICO_684 / Pi
            fila['cumple_C0_generico'] = C0_GENERICO_684 / Pi >= S0_MIN
            fila['masa_limite_C0_generico'] = MASA_ROBOT * C0_GENERICO_684 / (S0_MIN * Pi)
        rods.append(fila)
    R['rodamientos'] = rods
    # pandeo
    PL_imp = FACTOR_IMPACTO * T['biela_larga']['estatica']
    PC_imp = FACTOR_IMPACTO * T['biela_corta']['estatica']
    R['pandeo'] = dict(larga=pandeo_biela(L1, True, PL_imp), corta=pandeo_biela(g['Z_K'], False, PC_imp),
                       bloqueo_larga=T['biela_larga']['bloqueo'], bloqueo_corta=T['biela_corta']['bloqueo'])
    # P_cr es proporcional a E: módulo mínimo del PETG impreso con el que cada biela cumple P_cr ≥ FS_PANDEO × carga
    for k_, kb in (('larga', 'bloqueo_larga'), ('corta', 'bloqueo_corta')):
        pb_ = R['pandeo'][k_]
        Pcr = min(pb_['P_fuera'], pb_['P_plano'])
        R['pandeo'][f'E_min_{k_}'] = dict(impacto=E_PETG * FS_PANDEO * pb_['P_impacto'] / Pcr,
                                          bloqueo=E_PETG * FS_PANDEO * R['pandeo'][kb] / Pcr)
    # buje del balancín doble: torsión entre capas si no hubiera alma (el par del brazo 1 al 2 pasa por el tubo)
    tau_imp = FACTOR_IMPACTO * max(R['tipos'][t_]['tau_max'] for t_ in R['tipos']) * 1000
    Do, Di = 2 * R_BUJE, R684['D'] + AJUSTE_ASIENTO
    R['buje'] = dict(par_impacto=tau_imp / 1000, tau_tubo=16 * tau_imp * Do / (math.pi * (Do ** 4 - Di ** 4)),
                     presion_asiento=max(T['buje_1']['impacto'], T['buje_2']['impacto']) / (R684['D'] * R684['B']))
    # eje del balancín doble (tornillo de hombro ⌀4)
    Meje = FACTOR_IMPACTO * max(R['tipos'][t_]['M_eje'] for t_ in R['tipos'])
    R['eje_H'] = dict(M_impacto=Meje, sigma_impacto=32 * Meje / (math.pi * 4.0 ** 3))
    # tornillos M3 de la manivela al disco
    Ft = T['tornillo_disco']['impacto']
    R['tornillos_manivela'] = dict(cortante_estatica=T['tornillo_disco']['estatica'], cortante_impacto=Ft,
                                   tension_cortante_impacto=Ft / 5.03, aplastamiento_impreso_impacto=Ft / (3.0 * E),
                                   par_impacto=tau_imp / 1000)
    # fricción de las 8 uniones (9 rodamientos), con la carga estática máxima de cada una a la vez (conservador), como fracción
    # del par de rodilla máximo. Mismo método y coeficientes que rodilla_biela.py (TIPOS); allí se hizo para la D anterior.
    tau_max = max(R['tipos'][t_]['tau_max'] for t_ in R['tipos'])
    UF = [('B2', 'biela_larga'), ('T', 'biela_larga'), ('B1', 'biela_corta'), ('M', 'biela_corta'), ('rodilla, exterior', 'rodilla_ext'),
          ('rodilla, interior', 'rodilla_int'), ('eje del balancín, 684 n.º 1', 'buje_1'), ('eje del balancín, 684 n.º 2', 'buje_2'),
          ('apoyo de la manivela', 'placa5_S')]
    sumaF = sum(T[k]['estatica'] for _, k in UF)
    R['friccion'] = dict(
        rodamientos=[dict(union=n, carga_estatica=T[k]['estatica']) for n, k in UF], suma_cargas=sumaF, par_rodilla_max=tau_max,
        por_tipo={tipo: dict(mu=mu, radio_mm=r, par_Nm=mu * sumaF * r / 1000, fraccion=mu * sumaF * r / 1000 / tau_max)
                  for tipo, (mu, r) in TIPOS_FRICCION.items()},
        nota='Par de fricción = Σ μ·F·r con las cargas estáticas máximas de los 9 rodamientos a la vez (cota superior), dividido por el par de '
             'rodilla máximo. Coeficientes de rodilla_biela.py (TIPOS): orden de magnitud, no medidos.')
    R['masa_limite'] = masas_limite(R)
    return R


def masas_limite(R):
    """Masa del robot con la que cada criterio llega justo a su límite. Todas las cargas salen del reparto del peso entre los
    pies (y de 1/4 del peso al echarse), así que son proporcionales a MASA_ROBOT: m = MASA_ROBOT × límite / valor. El caso de
    servo bloqueado no depende de la masa y no entra."""
    filas = []

    def add(criterio, valor, limite, unidad):
        filas.append(dict(criterio=criterio, valor=valor, limite=limite, unidad=unidad, masa_kg=MASA_ROBOT * limite / valor))

    for r_ in R['rodamientos']:
        add(f'{r_["union"]}: impacto frente a C0 = {fmt(r_["C0"], 0)} N (NSK)', r_['P_impacto'], r_['C0'] / S0_MIN, 'N')
    for k_, nom in (('larga', 'biela larga'), ('corta', 'biela corta')):
        pb_ = R['pandeo'][k_]
        add(f'Pandeo de la {nom}: {fmt(FS_PANDEO, 0)} × impacto frente a P_cr (E = {fmt(E_PETG / 1000)} GPa)', FS_PANDEO * pb_['P_impacto'],
            min(pb_['P_fuera'], pb_['P_plano']), 'N')
    peor = {}
    for t_ in R['tipos']:
        for b_ in R['tipos'][t_]['brazos']:
            if b_['id'] not in peor or b_['F_impacto'] > peor[b_['id']]['F_impacto']:
                peor[b_['id']] = b_
    s_adm = SIGMA_CAPA / FS_PLASTICO
    for b_ in peor.values():
        add(f'{b_["nombre"]}: flexión fuera del plano', b_['con_realce']['sigma_impacto'], s_adm, 'MPa')
        if 'sigma_raiz_criterio' in b_:
            add(f'{b_["nombre"]}: raíz en el plano', b_['sigma_raiz_criterio'], s_adm, 'MPa')
        add(f'{b_["nombre"]}: presión del inserto', b_['presion_inserto_impacto'], PRESION_INSERTO_MAX, 'MPa')
    rosca = max(peor.values(), key=lambda b_: b_['sigma_rosca_impacto'])
    for clase in ('12.9', 'A2-70', 'A2-50'):
        add(f'Rosca M3 del tornillo de hombro ({rosca["nombre"]}), {clase}', rosca['sigma_rosca_impacto'], FLUENCIA_TORNILLO[clase], 'MPa')
    filas.sort(key=lambda f: f['masa_kg'])
    # lo que manda con lo que pide la lista de compra (684 de C0 225 N y tornillos de acero 12.9)
    validas = [f for f in filas if 'A2-' not in f['criterio']]
    return dict(criterios=filas, masa_max_kg=validas[0]['masa_kg'], manda=validas[0]['criterio'],
                masa_max_A2_70_kg=min(f['masa_kg'] for f in filas if 'A2-50' not in f['criterio']),
                masa_max_C0_generico_kg=min(r_['masa_limite_C0_generico'] for r_ in R['rodamientos'] if 'masa_limite_C0_generico' in r_),
                nota=f'Calculado con {fmt(MASA_ROBOT)} kg y escalado: las cargas son proporcionales a la masa. masa_max_kg vale con 684 de '
                     f'C0 = {fmt(C0_NSK["684ZZ"], 0)} N y tornillos de hombro de acero 12.9; masa_max_A2_70_kg, con hombros de inox A2-70; '
                     f'masa_max_C0_generico_kg, con 684 de C0 = {fmt(C0_GENERICO_684, 0)} N. Criterios: s0 ≥ {fmt(S0_MIN)}, P_cr ≥ '
                     f'{fmt(FS_PANDEO, 0)} × impacto, {fmt(s_adm, 0)} MPa en lo impreso, {fmt(PRESION_INSERTO_MAX, 0)} MPa en los insertos, '
                     'límite elástico en la rosca. Por encima de masa_max_kg hay que subir el C0 de los rodamientos o el radio r y '
                     'volver a calcular con la masa nueva.')


def _red(o, d=2):
    """Redondea para el JSON (floats, numpy, tuplas) de forma recursiva."""
    if isinstance(o, dict):
        return {k: _red(v, d) for k, v in o.items()}
    if isinstance(o, (list, tuple)):
        return [_red(v, d) for v in o]
    if isinstance(o, (bool, np.bool_)):
        return bool(o)
    if isinstance(o, (float, np.floating)):
        return None if not math.isfinite(float(o)) else round(float(o), d)
    if isinstance(o, np.ndarray):
        return _red(o.tolist(), d)
    return o


def cargas_json(ES):
    tipos = {}
    for t_, v in ES['tipos'].items():
        tipos['delantera' if t_ == 'D' else 'trasera'] = dict(
            par_rodilla_max_Nm=_red(v['tau_max'], 3), uniones=_red(v['tabla'], 1), brazos=_red(v['brazos'], 2),
            colgador=_red(v['colgador'], 2), puente=_red(v['puente'], 2), momento_eje_H_estatico_Nmm=_red(v['M_eje'], 1))
    geo = ES['tipos']['T']['geo']
    return dict(
        nota=f'Fuerzas en N en el plano sagital, máximas en todas las poses con el pie apoyado (trote de lazo propio, paso estático, '
             f'echado ↔ de pie con 1/4 del peso). Robot de {fmt(MASA_ROBOT)} kg, reparto de pesos de marchas/ajuste_marchas.py. '
             f'impacto = {FACTOR_IMPACTO:g} × estática (no medido); bloqueo = servo de rodilla a {PAR_BLOQUEO:g} N·m en la peor pose. '
             'Tensiones en MPa. Resistencias del PETG impreso y C0 de los rodamientos genéricos: POR VERIFICAR.',
        repartos=_red({k: geo[k] for k in ('aT', 'aP', 'sL', 'sC', 'p1', 'p2', 'rep5')}, 3),
        posiciones_y=_red({k: geo[k] for k in ('y_L', 'y_C', 'y_Ke', 'y_Ki', 'y_pie', 'c1', 'c2', 'yc', 'yp', 'yd', 'ya')}, 2),
        por_tipo=tipos, envolvente=_red(ES['envolvente'], 1), rodamientos=_red(ES['rodamientos'], 2), pandeo=_red(ES['pandeo'], 1),
        buje=_red(ES['buje'], 2), eje_H=_red(ES['eje_H'], 1), tornillos_manivela=_red(ES['tornillos_manivela'], 1),
        friccion=_red(ES['friccion'], 4), masa_limite=_red(ES['masa_limite'], 2))


def figura_cargas(plt, ES, ruta):
    """Cargas por unión (estática e impacto, con la C0 de cada rodamiento) y fuerzas a lo largo de un ciclo de trote."""
    S1, S2, S3 = '#2a78d6', '#eb6834', '#1baf7a'          # serie 1, 2 y 3 (paleta categórica validada)
    TINTA, TINTA2, REJILLA = '#0b0b0b', '#52514e', '#e1e0d9'
    fig, (a1, a2) = plt.subplots(1, 2, figsize=(15, 6.4), gridspec_kw=dict(width_ratios=(1.25, 1.0)))
    claves = [k for k, _, _ in UNIONES_CARGA]
    nombres = [n for _, n, _ in UNIONES_CARGA]
    T = ES['envolvente']
    yy = np.arange(len(claves))[::-1]
    est = np.array([T[k]['estatica'] for k in claves])
    imp = np.array([T[k]['impacto'] for k in claves])
    a1.barh(yy + 0.19, est, height=0.36, color=S1, label='estática máxima (todas las poses)')
    a1.barh(yy - 0.19, imp, height=0.36, color=S2, label=f'impacto ({FACTOR_IMPACTO:g} × estática)')
    c0 = {r_['clave']: r_['C0'] for r_ in ES['rodamientos']}
    primero = True
    for y_, k in zip(yy, claves):
        a1.text(imp[claves.index(k)] + 3, y_ - 0.19, fmt(imp[claves.index(k)], 0), va='center', fontsize=7.5, color=TINTA2, zorder=5,
                bbox=dict(fc='white', ec='none', pad=0.4, alpha=0.9))
        if k in c0:
            a1.plot([c0[k], c0[k]], [y_ - 0.42, y_ + 0.42], color=TINTA, lw=2.0, label='C0 del rodamiento (NSK)' if primero else None)
            a1.plot([C0_GENERICO_684] * 2, [y_ - 0.42, y_ + 0.42], color=TINTA2, lw=1.2, ls=(0, (2, 1.5)),
                    label=f'C0 = {fmt(C0_GENERICO_684, 0)} N (684ZZ de otros catálogos)' if primero else None)
            primero = False
    a1.set_yticks(yy)
    a1.set_yticklabels(nombres, fontsize=8)
    a1.set_xlabel('fuerza (N)')
    a1.grid(axis='x', color=REJILLA, lw=0.8)
    a1.set_axisbelow(True)
    for sp in ('top', 'right'):
        a1.spines[sp].set_visible(False)
    a1.legend(loc='lower right', fontsize=8, frameon=False)
    a1.set_title('Carga en cada unión: envolvente de las patas delantera y trasera', fontsize=10, color=TINTA)
    # ciclo de trote de la pata trasera izquierda
    fil = [f for f in ES['tipos']['T']['filas'] if f['et'].startswith('trote LH')]
    t = np.array([int(f['et'].split('t=')[1]) for f in fil]) / 250.0
    orden = np.argsort(t)
    for clave, nom, col in (('f2', 'biela larga (compresión)', S1), ('f1', 'biela corta (compresión)', S2),
                            ('rodilla_ext', 'rodamiento exterior de la rodilla', S3)):
        v = np.array([f[clave] for f in fil])[orden]
        a2.plot(t[orden], v, color=col, lw=2.0, label=nom)
    a2.set_xlabel(f'tiempo en el apoyo (s), trote de lazo propio a {fmt(16.0 * K_MARCHA, 1)} cm/s, pata trasera izquierda')
    a2.set_ylabel('fuerza estática (N)')
    a2.grid(color=REJILLA, lw=0.8)
    a2.set_axisbelow(True)
    for sp in ('top', 'right'):
        a2.spines[sp].set_visible(False)
    a2.legend(loc='upper right', fontsize=8, frameon=False)
    a2.set_title('Fuerzas a lo largo del apoyo (sin el factor de impacto)', fontsize=10, color=TINTA)
    from matplotlib.ticker import FuncFormatter
    a1.xaxis.set_major_formatter(FuncFormatter(lambda v, _: fmt(v, 0)))
    a2.xaxis.set_major_formatter(FuncFormatter(lambda v, _: fmt(v, 2 if abs(v) > 1e-9 and abs(v * 10 - round(v * 10)) > 1e-6 else 1)))
    a2.yaxis.set_major_formatter(FuncFormatter(lambda v, _: fmt(v, 0)))
    fig.text(0.01, 0.01, f'Robot de {fmt(MASA_ROBOT)} kg; reparto de pesos de ajuste_marchas.py; patas de {fmt(L1, 0)}/{fmt(L2, 0)} mm, r = {fmt(RC, 0)} mm, '
             f'marchas a escala × {fmt(K_MARCHA, 3)}. Rodamientos 684ZZ (C0 = 225 N, NSK; {fmt(C0_GENERICO_684, 0)} N en otros catálogos). '
             'Impacto supuesto, no medido.', fontsize=7.5, color=TINTA2)
    fig.tight_layout(rect=(0, 0.03, 1, 1))
    fig.savefig(ruta, dpi=150)
    plt.close(fig)


# ====================================================================== 11. PROGRAMA
def main():
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from matplotlib.patches import Arc, Circle, Polygon as MPoly, Rectangle
    plt.rcParams.update({'font.size': 8.5, 'font.family': 'DejaVu Sans'})

    g = geometria()
    ZK = g['Z_K']
    lineas = []

    def out(s=''):
        print(s)
        lineas.append(s)

    out('=' * 100)
    out('MECANISMO D · servo de rodilla echado sobre el de cadera · dos paralelogramos en serie (1:1)')
    out('=' * 100)
    out(f'Eje de cadera (x={fmt(X_CAD)}, z={fmt(Z_CAD)}) · eje del servo de rodilla (x={fmt(X_CAD)}, z={fmt(g["Z_S"], 2)}) · '
        f'Z_K = biela corta = {fmt(ZK, 2)} mm (brief: 50,47; +{fmt(g["elev"])} por el conector)')
    out(f'r = {fmt(RC)} en manivela, brazos y balancín · φ = {fmt(PHI)}° · β delantera = {fmt(BETA_D, 0)}°, trasera = {fmt(BETA_T, 0)}°')

    # ---------------------------------------------------------------- poses
    _, Qtr, TAUtr, FZtr, Ttr = trote()
    _, Qpa, TAUpa, FZpa, Tpa = paso_estatico()
    h = FRAC_PIE * (L1 + L2)
    q1p, q2p = ik2(0.0, -h, L1, L2)
    q1e, q2e = ik2(0.0, -FRAC_ECHADO * (L1 + L2), L1, L2)
    echado = [ik2(0.0, z, L1, L2) for z in np.linspace(-FRAC_ECHADO * (L1 + L2), -h, 61)]
    poses = {'D': poses_tipo(Qtr, Qpa, (0, 1), echado) + [(q1p, q2p, 'de pie')],
             'T': poses_tipo(Qtr, Qpa, (2, 3), echado) + [(q1p, q2p, 'de pie')]}
    BETA = {'D': BETA_D, 'T': BETA_T}
    SX = {'D': 1, 'T': 1}                     # la trasera no se refleja: su servo y su base se construyen aparte
    out('\nPOSES (q1, q2 en grados; θ = q1 + q2 + φ; θ1 = θ + β)')
    for nom, (a, b_) in (('de pie', (q1p, q2p)), ('recta (modelado)', (0.0, 0.0)), (f'echado (pie a {fmt(FRAC_ECHADO * (L1 + L2))})', (q1e, q2e))):
        th = deg(a + b_) + PHI
        out(f'  {nom:22s} q1 {fmt(deg(a), 2):>7s}  q2 {fmt(deg(b_), 2):>7s}  θ {fmt(th, 2):>7s}  '
            f'θ1 delantera {fmt(th + BETA_D, 2):>7s}  trasera {fmt(th + BETA_T, 2):>8s}')
    rangos = {}
    for t_, pp in poses.items():
        q2s = np.array([p[1] for p in pp])
        ths = np.array([p[0] + p[1] for p in pp]) + rad(PHI)
        rangos[t_] = dict(q2=(deg(q2s.min()), deg(q2s.max())), th=(deg(ths.min()), deg(ths.max())),
                          th1=(deg(ths.min()) + BETA[t_], deg(ths.max()) + BETA[t_]), n=len(pp))
        r = rangos[t_]
        out(f'  pata {"delantera" if t_ == "D" else "trasera  "} ({r["n"]} poses): q2 {fmt(r["q2"][0])}..{fmt(r["q2"][1])}° · '
            f'θ {fmt(r["th"][0])}..{fmt(r["th"][1])}° · θ1 {fmt(r["th1"][0])}..{fmt(r["th1"][1])}° · '
            f'sen transmisión mín: etapa 1 {fmt(min(abs(math.sin(rad(x))) for x in np.linspace(*r["th1"], 200)), 2)}, '
            f'etapa 2 {fmt(min(abs(math.sin(rad(x) + rad(PHI))) for x in np.linspace(*r["q2"], 200)), 2)}')

    # ---------------------------------------------------------------- pila en y
    out('\nPILA A LO LARGO DE y (hacia fuera), en el eje de cadera y en el del servo de rodilla')
    PH, PM, PL, PC = g['PILA_EJE_H'], g['PILA_MANIVELA'], g['PILA_LARGA'], g['PILA_CORTA']
    fy = lambda v: fmt(v, 2 if abs(round(v, 1) - v) > 1e-6 else 1)  # noqa: E731
    pila = [('muslo · placa interior (a 0,5 de la carcasa)', g['Y_MUSLO_I']), ('  muslo · saliente ⌀18 hasta el disco pasivo', g['Y_SALIENTE_I']),
            ('servo de cadera (carcasa)', g['Y_SC']), ('disco motriz del servo de cadera', g['Y_DISCO_C']),
            ('muslo · placa exterior', g['Y_MUSLO_E']), ('colgador del soporte (eje del balancín doble)', g['Y_COLG']),
            ('  arandela contra el colgador', PH['resalte_colgador']), ('plano 1: brazo 2 del balancín doble · brazo exterior de la tibia*', g['Y_P1']),
            ('  balancín doble · rodamiento 684 n.º 1', PH['rodamiento_1']), ('  balancín doble · 2 arandelas (labio)', PH['separador']),
            ('  balancín doble · rodamiento 684 n.º 2', PH['rodamiento_2']),
            (f'  balancín doble · realce del brazo 2 (franja del colgador, r ≥ {fmt(REALCE_BRAZO2["s0"] - REALCE_BRAZO2["r0"]).rstrip("0").rstrip(",")})',
             g['Y_REALCE_B2']),
            (f'  manivela · realce del brazo (fuera del disco, r ≥ {fmt(REALCE_MANIVELA["s0"] - REALCE_MANIVELA["r0"]).rstrip("0").rstrip(",")})',
             g['Y_REALCE_MANIVELA']),
            ('plano 2: biela larga · brazo 1 · manivela (sobre el disco)', g['Y_P2']),
            (f'  pasadores de la biela larga: {ROD_BIELA["nombre"]}', PL['rodamiento']), ('  pasadores de la biela larga: cabeza', PL['cabeza']),
            ('plano 3: biela corta', g['Y_P3']), ('  nervio de la biela larga', (g['Y_P2'][1], g['Y_P2'][1] + NERVIO_LARGA['alto'])),
            (f'  pasadores de la biela corta: {ROD_BIELA["nombre"]}', PC['rodamiento']), ('  pasadores de la biela corta: cabeza', PC['cabeza']),
            ('  nervio de la biela corta', (g['Y_P3'][1], g['Y_P3'][1] + NERVIO_CORTA['alto'])),
            ('  manivela · separador de 3 arandelas', (PM['cubo'][0], PM['resalte'][1])), ('  placa 5 · 684 del apoyo de la manivela', PM['rodamiento']),
            ('  placa 5 · buje del eje del balancín doble (hacia dentro)', g['Y_BUJE_H5']),
            ('placa exterior (placa 5)', g['Y_PLACA5']), ('  cabeza del eje del balancín doble', PH['cabeza']),
            ('servo de rodilla (carcasa) · su disco motriz', (g['Y_SR'][0], g['Y_DISCO_R'][1]))]
    for n, (a, b_) in pila:
        out(f'  {n:62s} y {fy(a):>6s} .. {fy(b_):>6s}   ({fy(b_ - a)})')
    out(f'  * en la rodilla el brazo exterior de la tibia va de {fmt(g["Y_TIBIA_E"][0])} a {fmt(g["Y_TIBIA_E"][1])} (7,5 mm: 684 + rebaje de la cabeza).')
    out(f'  ANCHO POR LADO: {fmt(g["ANCHO"])} mm (cabeza del eje del balancín doble); placa 5: {fmt(g["Y_PLACA5"][1])}; '
        f'hoy {fmt(g["Y_MUSLO_E"][1])} (+{fmt(g["ANCHO"] - g["Y_MUSLO_E"][1])}); C era 155,1; brief ~130.')
    out(f'  Eje del balancín doble: hombro necesario para enrasar la cabeza {fmt(PH["hombro_enrasado"])} mm; se usa {PH["hombro"]} mm '
        f'(estándar) y la cabeza sobresale {fmt(max(0.0, PH["cabeza"][1] - g["Y_PLACA5"][1]))} mm de la cara exterior de la placa 5, dentro de su rebaje '
        '(sin realce impreso, para que la placa apoye plana en la cama).')
    out('  Hombros: pasadores de biela ' + fmt(PL['hombro']) + ' mm · rodilla ' + fmt(g['PILA_RODILLA_E']['hombro']) +
        ' · apoyo de la manivela ' + fmt(PM['hombro']) + f' · eje del balancín doble {PH["hombro"]}')

    # ---------------------------------------------------------------- choques
    out('\nCHOQUES EN EL PLANO SAGITAL (piezas que comparten franja en y; margen 0,5 mm)')
    resumen_choques, envolventes, piezas_tipo = {}, {}, {}
    for t_ in ('D', 'T'):
        P = construir_piezas(g, BETA[t_], trasera=(t_ == 'T'))
        piezas_tipo[t_] = P
        pares = pares_a_comprobar(P)
        res, env = comprobar(P, pares, poses[t_], g, BETA[t_], SX[t_])
        envolventes[t_] = env
        malos = sorted([(v[0], P[a].id, P[b].id, v[1]) for (a, b), v in res.items() if v[0] < HOLG])
        cerca = sorted([(v[0], P[a].id, P[b].id, v[1]) for (a, b), v in res.items()])[:14]
        resumen_choques[t_] = dict(pares=len(pares), choques=malos, mas_justas=cerca)
        out(f'  pata {"delantera" if t_ == "D" else "trasera (servo hacia +x, puente detrás de su salida)"}: {len(pares)} parejas · '
            f'{len(poses[t_])} poses · choques: {len(malos)}')
        for d, a, b_, et in cerca:
            out(f'     {"CHOQUE " if d < HOLG else "       "}{a:22s} – {b_:22s} holgura mín {fmt(d, 2):>7s} mm  ({et})')
    # pose recta (referencia de modelado)
    out('  Pose recta (q1 = q2 = 0, referencia de modelado):')
    P = piezas_tipo['D']
    res_r, _ = comprobar(P, pares_a_comprobar(P), [(0.0, 0.0, 'recta')], g, BETA_D, 1)
    malos_r = sorted([(v[0], P[a].id, P[b].id) for (a, b), v in res_r.items() if v[0] < HOLG])
    for d, a, b_ in malos_r:
        out(f'     se cruzan {a} – {b_}: {fmt(d, 2)} mm')
    if not malos_r:
        out('     sin choques de piezas; pero la etapa 2 pasa por su punto de cambio en q2 = −φ = 11,5° (brazo 2 alineado con el muslo):')
        out('     la pose recta sirve de referencia en el CAD, el robot no debe llevar la rodilla por debajo de ~40°.')
    # rango mecánico de q2 (lo que depende solo de q2: muslo, tibia, balancín doble y biela larga)
    sub = ('muslo', 'tibia', 'balancin', 'biela_larga')
    pares_q2 = pares_a_comprobar(P, sub)
    libre = []
    for q2g in np.arange(-20.0, 180.01, 0.5):
        r_, _ = comprobar(P, pares_q2, [(rad(-40.0), rad(q2g), '')], g, BETA_D, 1)
        peor = min(r_.items(), key=lambda kv: kv[1][0])
        libre.append((q2g, peor[1][0], P[peor[0][0]].id, P[peor[0][1]].id))
    i0 = int(np.argmin([abs(x[0] - 100.0) for x in libre]))
    lo = hi = i0
    while lo > 0 and libre[lo - 1][1] >= HOLG:
        lo -= 1
    while hi < len(libre) - 1 and libre[hi + 1][1] >= HOLG:
        hi += 1
    q2_lo, q2_hi = libre[lo][0], libre[hi][0]
    tope_lo = libre[lo - 1] if lo > 0 else None
    tope_hi = libre[hi + 1] if hi < len(libre) - 1 else None
    out(f'  Rango sin choques de la rodilla: q2 de {fmt(q2_lo)}° a {fmt(q2_hi)}°'
        + (f' (abajo: {tope_lo[2]} – {tope_lo[3]})' if tope_lo else ' (abajo no hay choque hasta −20°)')
        + (f' (arriba: {tope_hi[2]} – {tope_hi[3]})' if tope_hi else '')
        + f' · marchas y echado usan {fmt(min(rangos["D"]["q2"][0], rangos["T"]["q2"][0]))}..{fmt(max(rangos["D"]["q2"][1], rangos["T"]["q2"][1]))}°')
    out(f'  Rango útil por transmisión (sen ≥ 0,5 en las dos etapas): q2 de {fmt(30 - PHI)}° a {fmt(150 - PHI)}° y '
        f'q1 + q2 de {fmt(30 - BETA_D - PHI)}° a {fmt(150 - BETA_D - PHI)}°; puntos de cambio en q2 = {fmt(-PHI)}° y q1 + q2 = {fmt(-BETA_D - PHI)}° / {fmt(180 - BETA_D - PHI)}°.')
    r_, _ = comprobar(P, pares_q2, [(q1e, q2e, '')], g, BETA_D, 1)
    pk, pv = min(r_.items(), key=lambda kv: kv[1][0])
    out(f'  Plegado del echado (q2 = {fmt(deg(q2e))}°): holgura mínima {fmt(pv[0], 2)} mm ({P[pk[0]].id} – {P[pk[1]].id}); '
        f'el choque llega en q2 = {fmt(q2_hi + 0.5)}°.')
    # límites de q1 + q2 (= θ1 − 53,5°): barrido con todo lo que se mueve con θ (balancín doble, manivela, biela corta y biela
    # larga, que además depende de q1) contra lo fijo, con q2 = 60° y 100°. El muslo y la tibia dependen de q1 y q2 por
    # separado: los cubren el rango de q2 y las poses de marcha.
    grupos_l = ('fijo', 'balancin', 'manivela', 'biela_corta', 'biela_larga')
    q2_barrido = (60.0, 100.0)
    lim_tipo = {}
    for t_ in ('D', 'T'):
        Pt = piezas_tipo[t_]
        pares_l = pares_a_comprobar(Pt, grupos_l)
        filas_l = []
        for q12 in np.arange(-30.0, 110.01, 0.5):
            r_, _ = comprobar(Pt, pares_l, [(rad(q12 - q2g), rad(q2g), '') for q2g in q2_barrido], g, BETA[t_], SX[t_])
            (a, b_), v = min(r_.items(), key=lambda kv: kv[1][0])
            filas_l.append((float(q12), float(v[0]), Pt[a].id, Pt[b_].id))
        i0 = int(np.argmin([abs(f[0] - deg(q1p + q2p)) for f in filas_l]))
        lo = hi = i0
        while lo > 0 and filas_l[lo - 1][1] >= HOLG:
            lo -= 1
        while hi < len(filas_l) - 1 and filas_l[hi + 1][1] >= HOLG:
            hi += 1
        viejo = {q: next(f for f in filas_l if abs(f[0] - q) < 1e-9) for q in (-20.0, 95.0)}
        lim_tipo[t_] = dict(libre=(filas_l[lo][0], filas_l[hi][0]), abajo=filas_l[lo - 1] if lo > 0 else None,
                            arriba=filas_l[hi + 1] if hi < len(filas_l) - 1 else None, viejo=viejo)
    lim_lo = max(v['libre'][0] for v in lim_tipo.values())
    lim_hi = min(v['libre'][1] for v in lim_tipo.values())
    t12 = (30 - BETA_D - PHI, 150 - BETA_D - PHI)
    soft12 = (max(lim_lo + MARGEN_LIMITES, t12[0]), min(lim_hi - MARGEN_LIMITES, t12[1]))
    for t_, v in lim_tipo.items():
        out(f'  q1 + q2 sin choques, pata {"delantera" if t_ == "D" else "trasera"} (margen 0,5 mm; q2 = 60° y 100°): de {fmt(v["libre"][0])}° '
            f'a {fmt(v["libre"][1])}°' + (f' (abajo: {v["abajo"][2]} – {v["abajo"][3]})' if v['abajo'] else '')
            + (f' (arriba: {v["arriba"][2]} – {v["arriba"][3]})' if v['arriba'] else '')
            + f' · con los límites anteriores (−20° / 95°) la holgura sería {fmt(v["viejo"][-20.0][1], 1)} / {fmt(v["viejo"][95.0][1], 1)} mm')
    out(f'  Límites en software de q1 + q2: de {fmt(soft12[0])}° a {fmt(soft12[1])}° ({fmt(MARGEN_LIMITES)}° antes del choque; la transmisión '
        f'aguanta de {fmt(t12[0])}° a {fmt(t12[1])}°); las marchas usan de {fmt(min(rangos["D"]["th"][0], rangos["T"]["th"][0]) - PHI)}° a '
        f'{fmt(max(rangos["D"]["th"][1], rangos["T"]["th"][1]) - PHI)}°.')

    # ---------------------------------------------------------------- abducción
    out('\nLÍMITE DE ABDUCCIÓN HACIA FUERA (vista de frente; margen 0,5 mm; regiones de rodilla_biela.py)')

    def rects_frente(Ps, env, gg):
        R_ = []
        for i, Pz in enumerate(Ps):
            z0, z1 = env[i]
            R_.append((Pz.id, Pz.y[0], Pz.y[1], z0 + Z_CAD, z1 + Z_CAD))
        return R_
    MOV_RB = [('servo cadera', 67.5, 102.5, -40.11, 5.11), ('servo rodilla', 76.5, 111.5, 8.11, 32.83),
              ('base', 67.5, 122.3, 5.11, 8.11), ('placa', 119.3, 122.3, -42, 8.11)]
    v1 = limite_abduccion(MOV_RB, False, margen=0.0, paso=0.5)
    v2 = limite_abduccion(MOV_RB, True, margen=0.0, paso=0.5)
    out(f'  Validación con las cajas de rodilla_biela.py (sin margen, paso 0,5°): tapa actual {fmt(v1[0])}° ({v1[1]} – {v1[2]}), '
        f'recortada {fmt(v2[0])}° ({v2[1]} – {v2[2]})   [conversación anterior: 25° y 44,5°; aquí se usa el polígono exacto, '
        f'no puntos sueltos en los bordes]')
    abd = {}
    for t_ in ('D', 'T'):
        R_ = rects_frente(piezas_tipo[t_], envolventes[t_], g)
        for rec in (False, True):
            abd[(t_, rec)] = limite_abduccion(R_, rec)
    # alternativa sin elevar el servo (geometría del brief en z)
    g0 = geometria(0.0)
    P0 = construir_piezas(g0, BETA_D)
    _, env0 = comprobar(P0, [], poses['D'][::5] + [(q1p, q2p, 'de pie')], g0, BETA_D, 1)
    R0 = rects_frente(P0, env0, g0)
    abd0 = {rec: limite_abduccion(R0, rec) for rec in (False, True)}
    for t_ in ('D', 'T'):
        for rec in (False, True):
            a, n, rn = abd[(t_, rec)]
            out(f'  pata {"delantera" if t_ == "D" else "trasera  "} · tapa {"recortada (sin falda, borde en y = 50)" if rec else "actual                              "}: '
                f'{fmt(a)}°  (toca {n} con la {rn})')
    for rec in (False, True):
        a, n, rn = abd0[rec]
        out(f'  sin elevar el servo (Z_K = 50,47, como el brief) · tapa {"recortada" if rec else "actual   "}: {fmt(a)}° (toca {n} con la {rn})')
    out('  La marcha usa unos ±8° de abducción.')   # paso estático de ajuste_marchas.py: 8,1° con 90/95 (8,8° con 80/85)

    # ---------------------------------------------------------------- sensibilidad
    out('\nSENSIBILIDAD A TOLERANCIAS (cuatro barras exacto; el servo manda el ángulo ideal; error = q2 real − q2 pedido)')
    sens = {}
    for t_ in ('D', 'T'):
        q = np.array([[p[0], p[1]] for p in poses[t_]])
        q1a, q2a = q[:, 0], q[:, 1]
        i_pie = len(q) - 1
        filas = []
        # corrección suave de calibración: Δq2 ≈ c0 + c1·θ + c2·θ² + c3·q2 + c4·q2² (5 coeficientes medidos en unas poses)
        thv = q1a + q2a + rad(PHI)
        Aj = np.c_[np.ones_like(thv), thv, thv ** 2, q2a, q2a ** 2]
        Apinv = np.linalg.pinv(Aj)
        for ee in (0.1, 0.2, 0.3):
            nombres = ('l_c', 'l_l', 'r_m', 'r_b1', 'r_b2', 'r_t')
            peor, peor_nc, comb_peor, smin1, smin2, invalid, resid = 0.0, 0.0, None, 1.0, 1.0, 0, 0.0
            for comb in itertools.product((-ee, 0.0, ee), repeat=6):
                err = dict(zip(nombres, comb))
                q2r, s1, s2, v = rodilla_real(q1a, q2a, g, BETA[t_], err)
                d = deg(q2r - q2a)
                invalid += int((~v).sum())
                m_ = np.abs(d).max()
                nc = np.abs(d - d[i_pie]).max()
                if m_ > peor:
                    peor, comb_peor = m_, comb
                peor_nc = max(peor_nc, nc)
                resid = max(resid, np.abs(d - Aj @ (Apinv @ d)).max())
                smin1, smin2 = min(smin1, s1.min()), min(smin2, s2.min())
            filas.append(dict(e=ee, max=peor, no_calibrable=peor_nc, residuo_correccion=resid, sen1=smin1, sen2=smin2,
                              invalidas=invalid, peor=dict(zip(nombres, comb_peor))))
        extra = {}
        for ee in (0.1, 0.2, 0.3):
            ex_m = 0.0
            for ang in np.linspace(0, 2 * math.pi, 16, endpoint=False):
                q2r, _, _, _ = rodilla_real(q1a, q2a, g, BETA[t_], dict(ex=ee * math.cos(ang), ez=ee * math.sin(ang)))
                ex_m = max(ex_m, np.abs(deg(q2r - q2a)).max())
            zk = max(np.abs(deg(rodilla_real(q1a, q2a, g, BETA[t_], dict(dZK=s * ee))[0] - q2a)).max() for s in (-1, 1))
            l1 = max(np.abs(deg(rodilla_real(q1a, q2a, g, BETA[t_], dict(dL1=s * ee))[0] - q2a)).max() for s in (-1, 1))
            extra[ee] = dict(excentricidad=ex_m, eje_servo=zk, muslo=l1)
        # una sola cota con +0,1 mm: error máximo y su parte no calibrable
        una = {}
        for nom in ('l_c', 'l_l', 'r_m', 'r_b1', 'r_b2', 'r_t', 'dZK', 'dL1'):
            d = deg(rodilla_real(q1a, q2a, g, BETA[t_], {nom: 0.1})[0] - q2a)
            una[nom] = (float(np.abs(d).max()), float(np.abs(d - d[i_pie]).max()))
        sens[t_] = dict(filas=filas, extra=extra, una_cota=una)
        out(f'  pata {"delantera" if t_ == "D" else "trasera"} (todas las combinaciones de ±e y 0 en las 2 bielas y los 4 radios: 729):')
        for f in filas:
            out(f'    ±{fmt(f["e"])} mm: error máx {fmt(f["max"], 2)}° · tras calibrar el cero de pie {fmt(f["no_calibrable"], 2)}° · '
                f'tras una corrección de 5 coeficientes (en el modelo, sin error de medida) {fmt(f["residuo_correccion"], 2)}° · '
                f'sen transmisión mín {fmt(f["sen1"], 2)} (etapa 1) / {fmt(f["sen2"], 2)} (etapa 2) · poses sin cierre {f["invalidas"]}')
        for ee, x in extra.items():
            out(f'    ±{fmt(ee)} mm en: eje del balancín doble descentrado {fmt(x["excentricidad"], 2)}° · eje del servo (Z_K del soporte) '
                f'{fmt(x["eje_servo"], 2)}° · distancia cadera-rodilla del muslo {fmt(x["muslo"], 2)}°')
    nombres_c = dict(l_c='biela corta', l_l='biela larga', r_m='manivela', r_b1='brazo 1', r_b2='brazo 2', r_t='balancín tibia',
                     dZK='Z_K del soporte', dL1='muslo')
    una = sens['D']['una_cota']
    out('  Una sola cota +0,1 mm (delantera): ' + ' · '.join(f'{nombres_c[k]} {fmt(v[0], 2)}° ({fmt(v[1], 2)}° no calibrable)' for k, v in una.items()))
    f1_, f2 = sens['D']['filas'][0], sens['D']['filas'][1]
    sin_cierre = sum(f['invalidas'] for v in sens.values() for f in v['filas'])
    sen_min = min(min(f['sen1'], f['sen2']) for v in sens.values() for f in v['filas'])
    out(f'  Lectura: con ±0,1 mm en todo, error máx {fmt(f1_["max"], 2)}° ({fmt(f1_["no_calibrable"], 2)}° tras calibrar el cero); con ±0,2 mm, '
        f'{fmt(f2["max"], 2)}° ({fmt(f2["no_calibrable"], 2)}°). Resolución del ST3215: 0,088°. '
        + ('Ninguna combinación pierde el cierre ni baja de sen ' + f'{fmt(sen_min, 2)}: lejos de los puntos muertos.' if sin_cierre == 0
           else f'{sin_cierre} poses sin cierre: revisar.'))
    out('  Lo que más pesa en lo no calibrable es la DIFERENCIA de radio entre brazos emparejados (brazo 2 / balancín de la tibia, '
        'manivela / brazo 1): rompe el 1:1. La diferencia biela − bancada (biela larga / muslo, biela corta / Z_K) sale casi toda como desfase.')

    # ---------------------------------------------------------------- cargas
    out(f'\nCARGAS POR UNIÓN (robot de {fmt(MASA_ROBOT)} kg; reparto de pesos de ajuste_marchas.py; trote, paso estático y echado ↔ de pie; '
        f'impacto = {fmt(FACTOR_IMPACTO, 0)} × estática)')
    est_tipo = {'D': estados_carga(Qtr, FZtr, Qpa, FZpa, (0, 1)), 'T': estados_carga(Qtr, FZtr, Qpa, FZpa, (2, 3))}
    ES = comprobar_estructura(g, est_tipo, BETA)
    cg = ES['tipos']['T']['geo']
    out(f'  Repartos (por la posición en y de cada carga): rodilla exterior {fmt(100 * cg["aT"], 0)} % de la biela larga y '
        f'{fmt(100 * cg["aP"], 0)} % del pie · rodamiento n.º 2 del balancín {fmt(100 * cg["sL"], 0)} % de la biela larga y '
        f'{fmt(100 * cg["sC"], 0)} % de la corta (la corta tira por fuera del buje) · manivela: placa 5 {fmt(100 * cg["rep5"], 0)} %, '
        f'disco {fmt(100 * (1 - cg["rep5"]), 0)} %.')
    for t_ in ('D', 'T'):
        tb = ES['tipos'][t_]['tabla']
        out(f'  pata {"delantera" if t_ == "D" else "trasera"} (estática máx → impacto, N; pose):')
        for clave, nom, _ in UNIONES_CARGA:
            r_ = tb[clave]
            out(f'     {nom:46s} {fmt(r_["estatica"], 1):>6s} → {fmt(r_["impacto"], 0):>4s}   ({r_["pose"]})')
    out(f'  Par de rodilla estático máximo: {fmt(max(ES["tipos"][t]["tau_max"] for t in ES["tipos"]), 2)} N·m (× 3 = '
        f'{fmt(ES["buje"]["par_impacto"], 2)} N·m; el ST3215 da {fmt(PAR_BLOQUEO, 2)} N·m a bloqueo). Las bielas no trabajan a tracción en apoyo.')
    out(f'  Servo de rodilla a par de bloqueo ({fmt(PAR_BLOQUEO, 2)} N·m) en la peor pose de marcha: biela larga '
        f'{fmt(ES["pandeo"]["bloqueo_larga"], 0)} N, biela corta {fmt(ES["pandeo"]["bloqueo_corta"], 0)} N. Conviene limitar el par del servo de rodilla '
        f'(registro de límite de par del ST3215, POR VERIFICAR su dirección) a lo que pida la marcha.')
    out(f'\nRODAMIENTOS (capacidad estática C0 de NSK; s0 = C0 / carga de impacto, se pide ≥ {fmt(S0_MIN)})')
    for r_ in ES['rodamientos']:
        extra = f' · con MR84ZZ (C0 139 N) sería s0 = {fmt(r_["s0_con_MR84ZZ"], 2)}' if 's0_con_MR84ZZ' in r_ else ''
        if 's0_C0_generico' in r_:
            extra = (f' · con C0 {fmt(r_["C0_generico"], 0)} N: s0 {fmt(r_["s0_C0_generico"], 2)} '
                     f'{"✓" if r_["cumple_C0_generico"] else "✗"}') + extra
        out(f'  {r_["union"]:44s} {r_["rodamiento"]:7s} estática {fmt(r_["P_estatica"], 0):>3s} N · impacto {fmt(r_["P_impacto"], 0):>3s} N · '
            f'C0 {fmt(r_["C0"], 0)} N · s0 {fmt(r_["s0"], 2)} {"✓" if r_["cumple"] else "✗"}{extra}')
    out(f'  C0 de NSK (nsk.com): MR84ZZ 139 N, 684A ZZ1 225 N. Otros catálogos dan {fmt(C0_GENERICO_684, 0)} N para el 684ZZ; los genéricos: POR VERIFICAR.')
    malos_nsk = [r_['union'] for r_ in ES['rodamientos'] if not r_['cumple']]
    malos_gen = [r_ for r_ in ES['rodamientos'] if not r_.get('cumple_C0_generico', True)]
    out('  AVISO: s0 < 1 con el C0 de NSK en: ' + ', '.join(malos_nsk) if malos_nsk else '  Con el C0 de NSK todos cumplen s0 ≥ 1.')
    out(f'  AVISO: con C0 = {fmt(C0_GENERICO_684, 0)} N (684ZZ de otros catálogos) quedarían con s0 < 1: '
        + ', '.join(f'{r_["union"]} (pide C0 ≥ {math.ceil(r_["C0_requerido"]):d} N)' for r_ in malos_gen)
        + f'. Comprar 684ZZ con C0 publicado ≥ {math.ceil(max(r_["C0_requerido"] for r_ in malos_gen)):d} N (NSK 684A ZZ1: 225 N) al menos '
          'para esas uniones, o conseguir el C0 del vendedor por escrito.' if malos_gen else
        f'  Con C0 = {fmt(C0_GENERICO_684, 0)} N (684ZZ de otros catálogos) también cumplen todos.')
    malos_bloq = [r_ for r_ in ES['rodamientos'] if r_['s0_bloqueo'] is not None and r_['s0_bloqueo'] < S0_MIN]
    if malos_bloq:
        out(f'  AVISO: con el servo de rodilla atascado a {fmt(PAR_BLOQUEO, 2)} N·m pasan de C0 (NSK): '
            + ', '.join(f'{r_["union"]} {fmt(r_["P_bloqueo"], 0)} N, s0 {fmt(r_["s0_bloqueo"], 2)}' for r_ in malos_bloq)
            + '. Limitar el par del servo de rodilla con su registro de límite de par (dirección POR VERIFICAR) a lo que pida la marcha.')
    out(f'\nPANDEO DE LAS BIELAS (Euler articulada, sección variable, autovalor exacto; E = {fmt(E_PETG / 1000)} GPa POR VERIFICAR; '
        f'se pide P_cr ≥ {fmt(FS_PANDEO, 0)} × impacto)')
    for nom, pb in (('biela larga', ES['pandeo']['larga']), ('biela corta', ES['pandeo']['corta'])):
        out(f'  {nom} ({fmt(pb["L"], 2)} mm, nervio de s = {fmt(pb["nervio_s"][0], 1)} a {fmt(pb["nervio_s"][1], 1)}): impacto '
            f'{fmt(pb["P_impacto"], 0)} N · P_cr fuera del plano {fmt(pb["P_fuera"], 0)} N '
            f'(placa de 8 × 4 sola: {fmt(pb["P_fuera_placa"], 0)}) · en el plano {fmt(pb["P_plano"], 0)} N (placa sola: {fmt(pb["P_plano_placa"], 0)}) · '
            f'factor {fmt(pb["factor"], 1)} {"✓" if pb["factor"] >= FS_PANDEO else "✗"} · excentricidad del nervio {fmt(pb["excentricidad"], 2)} mm → '
            f'σ en el centro con el impacto {fmt(pb["sigma_impacto"], 1)} MPa')
    out(f'  Caso de bloqueo del servo: biela larga {fmt(ES["pandeo"]["bloqueo_larga"], 0)} N (factor {fmt(min(ES["pandeo"]["larga"]["P_fuera"], ES["pandeo"]["larga"]["P_plano"]) / ES["pandeo"]["bloqueo_larga"], 1)}), '
        f'biela corta {fmt(ES["pandeo"]["bloqueo_corta"], 0)} N (factor {fmt(min(ES["pandeo"]["corta"]["P_fuera"], ES["pandeo"]["corta"]["P_plano"]) / ES["pandeo"]["bloqueo_corta"], 1)}).')
    em_ = ES['pandeo']['E_min_larga']
    out(f'  P_cr es proporcional a E: la biela larga cumple el factor {fmt(FS_PANDEO, 0)} si el PETG impreso tiene E ≥ {fmt(em_["impacto"] / 1000, 2)} GPa '
        f'({fmt(em_["bloqueo"] / 1000, 2)} con el servo bloqueado). E POR VERIFICAR; más caliente (cerca del servo) baja. Si se mide menos, '
        'nervio más alto o más ancho.')
    out(f'\nBRAZOS (pasador en voladizo: el rodamiento queda a e_y del plano medio del brazo; σ de von Mises fuera del plano con el impacto; '
        f'se pide ≤ {fmt(SIGMA_CAPA / FS_PLASTICO, 0)} MPa a lo largo de las capas)')
    brazos_peor = {}
    for t_ in ('D', 'T'):
        for b_ in ES['tipos'][t_]['brazos']:
            if b_['id'] not in brazos_peor or b_['F_impacto'] > brazos_peor[b_['id']]['F_impacto']:
                brazos_peor[b_['id']] = b_
    for b_ in brazos_peor.values():
        cr_, sr_ = b_['con_realce'], b_['sin_realce']
        txt = (f'  {b_["nombre"]:40s} F {fmt(b_["F_impacto"], 0):>3s} N · {fmt(cr_["espesor"])} mm, e_y {fmt(cr_["e_y"], 2)}: σ {fmt(cr_["sigma_impacto"], 1)} MPa '
               f'{"✓" if cr_["sigma_impacto"] <= SIGMA_CAPA / FS_PLASTICO else "✗"}')
        if abs(cr_['espesor'] - sr_['espesor']) > 1e-6:
            txt += f' (con {fmt(sr_["espesor"])} mm: {fmt(sr_["sigma_impacto"], 1)})'
        if 'sigma_raiz_alma_impacto' in b_:
            txt += (f' · raíz en el plano con el alma {fmt(b_["sigma_raiz_alma_impacto"], 1)} {"✓" if b_["raiz_cumple"] else "✗"} '
                    f'(brazo suelto: {fmt(b_["sigma_raiz_impacto"], 1)})')
        elif 'sigma_raiz_impacto' in b_:
            txt += f' · raíz en el plano {fmt(b_["sigma_raiz_impacto"], 1)} {"✓" if b_["raiz_cumple"] else "✗"}'
        if 'presion_inserto_impacto' in b_:
            txt += (f' · presión del inserto de {fmt(b_["inserto_largo"], 0)} mm {fmt(b_["presion_inserto_impacto"], 0)} MPa '
                    f'(con uno de 4 mm: {fmt(b_["presion_inserto_impacto_4mm"], 0)})')
        txt += f' · rosca M3 {fmt(b_["sigma_rosca_impacto"], 0)} MPa'
        out(txt)
    b2_ = brazos_peor.get('brazo2', {})
    if 'sigma_raiz_alma_impacto' in b2_:
        out(f'  Raíz en el plano de los brazos del balancín doble: en el plano 1 el alma une los dos brazos (placa triangular) y el par pasa de '
            f'un pasador al otro por ella; se corta la placa a c ≥ {fmt(b2_["raiz_alma_corte"], 1)} mm del eje (fuera del otro extremo; cuerda '
            f'{fmt(b2_["raiz_alma_cuerda"], 1)} mm, solo los {fmt(E, 0)} mm del plano 1, toda la fuerza como perpendicular). El valor de «brazo '
            'suelto» (sección de la raíz junto al buje sin el alma) es una cota superior que no corresponde a la pieza. El del alma es '
            'optimista (solo cortes perpendiculares, sin la axial): con cortes de cualquier ángulo y la axial salen unos 6–7 MPa, '
            'también por debajo del límite.')
    rosca_max = max(b_['sigma_rosca_impacto'] for b_ in brazos_peor.values())
    out(f'  Rosca M3 del tornillo de hombro (núcleo ⌀2,39, flexión a {fmt(RESALTE["t"] + ROD_BIELA["B"] / 2)} mm de la cara; máx. {fmt(rosca_max, 0)} MPa '
        f'con el impacto): acero 12.9 ({fmt(FLUENCIA_TORNILLO["12.9"], 0)} MPa) sí; inoxidable A2-70 ({fmt(FLUENCIA_TORNILLO["A2-70"], 0)} MPa) '
        + (f'queda justo con el impacto (margen {fmt(FLUENCIA_TORNILLO["A2-70"] / rosca_max, 2)}).' if rosca_max <= FLUENCIA_TORNILLO['A2-70']
           else 'NO aguanta el impacto.')
        + f' Un «inox 304» sin clase puede ser A2-50 ({fmt(FLUENCIA_TORNILLO["A2-50"], 0)} MPa): '
        + ('aguanta.' if rosca_max <= FLUENCIA_TORNILLO['A2-50'] else 'la rosca fluiría con el impacto; pedir la clase (A2-70 como mínimo).'))
    out(f'  Presión del inserto: F/(D·L) + 6·M/(D·L²) (cuña lineal de presiones, estimación), con D = {fmt(INSERTO_M3_LARGO["D_ext"])} mm. '
        'Con 4 mm pasa de 40 MPa con el impacto: por eso B2, T, B1 y la rodilla llevan insertos de 6 mm y la M (manivela de 6,3 mm) '
        f'uno de {fmt(INSERTO_M3_MEDIO["largo"], 0)} mm.')
    col = ES['tipos']['T']['colgador']
    out(f'\nCOLGADOR (voladizo en su plano, {fmt(E_COLG)} mm): con el impacto σ {fmt(col["sigma_impacto_recto_14"], 1)} MPa si es recto de 14 mm; '
        f'{fmt(col["sigma_impacto_trapecio"], 1)} MPa en trapecio con raíz de {fmt(COLGADOR_RAIZ[1] - COLGADOR_RAIZ[0], 0)} mm.')
    pu = ES['tipos']['T']['puente']
    out(f'PUENTE (la placa 5 le carga {fmt(pu["Fz_estatica"], 0)} N vertical y {fmt(pu["Fx_estatica"], 0)} N horizontal estáticos a '
        f'{fmt(pu["brazo"])} mm de su raíz): con el impacto σ {fmt(pu["sigma_impacto_sin"], 1)} MPa si cuelga de la base '
        f'({fmt(pu["alto_sin"])} mm de alto); {fmt(pu["sigma_impacto_con"], 1)} MPa con el puente bajo ({fmt(pu["alto_con"], 1)} mm).')
    bj = ES['buje']
    out(f'BUJE DEL BALANCÍN DOBLE: con el par de impacto ({fmt(bj["par_impacto"], 2)} N·m) el tubo ⌀{fmt(2 * R_BUJE, 0)}/⌀{fmt(R684["D"] + AJUSTE_ASIENTO, 2)} '
        f'trabajaría a {fmt(bj["tau_tubo"], 1)} MPa de cortante ENTRE capas; con el alma en el plano 1 el par pasa a lo largo de las capas. '
        f'Presión en el asiento del 684: {fmt(bj["presion_asiento"], 1)} MPa.')
    out(f'EJE DEL BALANCÍN (tornillo de hombro ⌀4 entre colgador y placa 5): momento {fmt(ES["eje_H"]["M_impacto"], 0)} N·mm → '
        f'σ {fmt(ES["eje_H"]["sigma_impacto"], 0)} MPa con el impacto (acero).')
    tm = ES['tornillos_manivela']
    out(f'TORNILLOS DE LA MANIVELA (4 × M3 en ⌀{fmt(2 * R_TORNILLOS_DISCO, 0)}): cortante por tornillo {fmt(tm["cortante_estatica"], 0)} N estático, '
        f'{fmt(tm["cortante_impacto"], 0)} N con el impacto ({fmt(tm["tension_cortante_impacto"], 0)} MPa en el acero; aplastamiento en la manivela '
        f'impresa {fmt(tm["aplastamiento_impreso_impacto"], 1)} MPa). Con la precarga, el rozamiento entre manivela y disco lleva casi todo.')
    fr = ES['friccion']
    out(f'FRICCIÓN de las 8 uniones (9 rodamientos; Σ de cargas estáticas máximas {fmt(fr["suma_cargas"], 0)} N, par de rodilla máx. '
        f'{fmt(fr["par_rodilla_max"], 2)} N·m): ' + ', '.join(f'{k} {fmt(1000 * v["par_Nm"], 1)} mN·m ({fmt(100 * v["fraccion"], 1)} %)'
                                                          for k, v in fr['por_tipo'].items()))
    ml = ES['masa_limite']
    out(f'\nMASA LÍMITE (las cargas son proporcionales a la masa; calculado con {fmt(MASA_ROBOT)} kg). Cumple todo hasta '
        f'{fmt(ml["masa_max_kg"], 2)} kg con 684 de C0 = {fmt(C0_NSK["684ZZ"], 0)} N y hombros de acero 12.9; manda: {ml["manda"]}. '
        f'Con hombros A2-70: {fmt(ml["masa_max_A2_70_kg"], 2)} kg. Con 684 de C0 = {fmt(C0_GENERICO_684, 0)} N: '
        f'{fmt(ml["masa_max_C0_generico_kg"], 2)} kg.')
    for f_ in ml['criterios'][:8]:
        out(f'  {fmt(f_["masa_kg"], 2)} kg  {f_["criterio"]} ({fmt(f_["valor"], 1)} de {fmt(f_["limite"], 0)} {f_["unidad"]})')
    if ml['masa_max_kg'] < 3.0:
        out(f'  AVISO: esqueleto.py apunta a 3,0 kg. Con más de {fmt(ml["masa_max_kg"], 2)} kg hacen falta rodamientos de más C0 o un r '
            'mayor; volver a calcular con MASA_ROBOT = la masa medida.')

    # ---------------------------------------------------------------- JSON
    pts_pie = puntos(q1p, q2p, g, BETA_D)
    pts_rec = puntos(0.0, 0.0, g, BETA_D)
    pts_ech = puntos(q1e, q2e, g, BETA_D)
    abs_ = lambda v, sx=1: [round(sx * float(v[0]) + (X_CAD if sx > 0 else -X_CAD), 3), round(float(v[1]) + Z_CAD, 3)]  # noqa: E731

    def puntos_json(pp, sx=1):
        return {k: abs_(v, 1) if k not in ('theta', 'theta1') else round(deg(v), 3) for k, v in pp.items()}

    def pieza_json(Pz):
        return dict(id=Pz.id, nombre=Pz.nombre, grupo=Pz.grupo, clase=Pz.clase, tipo=Pz.tipo, material=Pz.material,
                    y0=Pz.y[0], y1=Pz.y[1], espesor=round(Pz.y[1] - Pz.y[0], 3),
                    contorno=[{k: v for k, v in p.items() if k != 'poly' and v} for p in Pz.partes],
                    agujeros=Pz.agujeros, insertos=Pz.insertos, nota=Pz.nota)
    tr_q = [[round(j * (Ttr / 40), 4), round(deg(Qtr[int(j * len(Qtr) / 40), 0, 0]), 3), round(deg(Qtr[int(j * len(Qtr) / 40), 0, 1]), 3)]
            for j in range(40)]
    ech_q = [[round(f, 3), round(deg(a), 3), round(deg(b_), 3)] for f, (a, b_) in
             zip(np.linspace(FRAC_ECHADO, FRAC_PIE, 21), [ik2(0.0, -fr * (L1 + L2), L1, L2) for fr in np.linspace(FRAC_ECHADO, FRAC_PIE, 21)])]
    hp = lambda s: f'ISO 7379 ⌀4 × {s:g} (rosca M3)'  # noqa: E731
    A2 = '2 × 4×6×0,5: una bajo la cabeza y otra entre el aro interior y la pieza (en lugar del resalte impreso)'
    PZD = {Pz.id: Pz for Pz in piezas_tipo['D']}
    # rosca máxima de cada tornillo de hombro = hondo del agujero de su inserto (más larga, toca el fondo o lo que hay detrás)
    rmax = lambda pid, k=0: PZD[pid].insertos[k]['profundidad']  # noqa: E731
    # Nada de retenedor anaeróbico (641/603): cura con metal y sin aire, sobre PETG no cura bien y puede agrietarlo.
    RET = (' El rodamiento va a presión en PETG, sin labio, con el ajuste elegido en la probeta. Si queda flojo, una gota de '
           'cianoacrilato o de epoxi en el asiento, sin tocar los blindajes.')
    uniones = [
        dict(id='U_rodilla_ext', nombre='Rodilla, lado exterior', piezas=['muslo_placa_ext', 'tibia_brazo_ext'], eje='K',
             rodamiento='684ZZ en el brazo exterior de la tibia', tornillo=hp(g['PILA_RODILLA_E']['hombro']), hombro=g['PILA_RODILLA_E']['hombro'],
             rosca_max_mm=rmax('muslo_placa_ext'),
             arandelas=A2, inserto='M3 largo (6 mm) en la placa exterior del muslo (8 mm con el realce)',
             pila={k: v for k, v in g['PILA_RODILLA_E'].items() if k != 'hombro'}, nota=RET.strip()),
        dict(id='U_rodilla_int', nombre='Rodilla, lado interior', piezas=['muslo_placa_int', 'tibia_brazo_int'], eje='K',
             rodamiento='684ZZ en el brazo interior de la tibia', tornillo=hp(g['PILA_RODILLA_I']['hombro']), hombro=g['PILA_RODILLA_I']['hombro'],
             rosca_max_mm=rmax('muslo_placa_int'),
             arandelas=A2, inserto='M3 largo (6 mm) en la placa interior del muslo (8 mm con el realce)',
             pila={k: v for k, v in g['PILA_RODILLA_I'].items() if k != 'hombro'}, nota=RET.strip()),
        dict(id='U_eje_balancin', nombre='Eje fijo del balancín doble (coaxial con la cadera)', piezas=['colgador', 'balancin_buje', 'placa5'], eje='H',
             rodamiento='2 × 684ZZ en el buje del balancín doble', tornillo=hp(PH['hombro']), hombro=PH['hombro'], rosca_max_mm=rmax('colgador'),
             arandelas='5 × 4×6×0,5: contra el colgador, 2 de separador entre rodamientos, contra la placa 5 y bajo la cabeza',
             inserto='M3 corto (3 mm) en el colgador, pasante',
             pila={k: v for k, v in PH.items() if k not in ('hombro', 'hombro_enrasado')},
             nota='Se mete desde fuera por la placa 5 y rosca en el colgador: el eje queda apoyado en los dos lados. Fijador de roscas medio. '
                  f'Rosca ≤ {fmt(rmax("colgador"))} mm: más larga sale del colgador hacia la placa exterior del muslo (que gira a 0,5 mm), justo '
                  'frente a su paso ⌀6, donde está la cabeza del tornillo central del disco de cadera. El eje está sobredeterminado (el hombro '
                  f'aprieta {fmt(PH["hombro"], 0)} mm de pila en serie: 10 de metal y {fmt(PH["taladro_placa5"][1] - PH["taladro_placa5"][0])} de la '
                  'placa 5, que además va atornillada al puente): apretar primero este tornillo con la placa 5 suelta y después sus 4 M3; '
                  'si queda juego axial, suplementar con arandelas de 0,1–0,2.'),
        dict(id='U_apoyo_manivela', nombre='Apoyo exterior de la manivela (segundo apoyo)', piezas=['manivela', 'placa5'], eje='S',
             rodamiento='684ZZ en la placa 5', tornillo=hp(PM['hombro']), hombro=PM['hombro'], rosca_max_mm=rmax('manivela', 1),
             arandelas='4 × 4×6×0,5: 3 de separador entre la manivela y el aro interior, 1 bajo la cabeza',
             inserto='M3 corto (3 mm) en el eje de la manivela, desde su cara exterior', pila={k: v for k, v in PM.items() if k != 'hombro'},
             nota='El tornillo gira con la manivela; el aro exterior queda fijo en la placa 5. '
                  f'Rosca ≤ {fmt(rmax("manivela", 1))} mm: no debe tocar la cabeza del tornillo central del disco (POR VERIFICAR su alto).'),
        dict(id='U_manivela_disco', nombre='Manivela al disco motriz del servo de rodilla', piezas=['manivela', 'disco_rodilla'], eje='S',
             tornillo='4 × M3 avellanado DIN 7991 (largo POR VERIFICAR según la rosca del disco)', nota='Deja libre el tornillo central del disco.'),
        dict(id='U_muslo_discos', nombre='Placas del muslo a los discos del servo de cadera', piezas=['muslo_placa_ext', 'muslo_placa_int', 'disco_cadera'], eje='H',
             tornillo='4 + 4 × M3 avellanado DIN 7991 (POR VERIFICAR rosca y agujeros del disco pasivo)',
             nota='Cabezas enrasadas: el colgador pasa a 0,5 mm. La placa interior queda a 0,5 mm de la carcasa y apoya en el disco pasivo con '
                  f'su saliente de ⌀{fmt(SALIENTE_DISCO_PAS_D, 0)} × {fmt(g["Y_SALIENTE_I"][1] - g["Y_SALIENTE_I"][0], 2)}: sus avellanados '
                  'pasan 1 mm más de plástico que los de la placa exterior.'),
        dict(id='U_B2', nombre='Biela larga – brazo 2 del balancín doble', piezas=['biela_larga', 'balancin_brazo2'], eje='B2',
             rodamiento=f'{ROD_BIELA["nombre"]} en la biela', tornillo=hp(PL['hombro']), hombro=PL['hombro'], rosca_max_mm=rmax('balancin_brazo2'),
             arandelas=A2, inserto='M3 largo (6 mm) en el brazo 2 (7,5 mm de grueso con el realce)', pila={k: v for k, v in PL.items() if k != 'hombro'},
             nota=RET.strip()),
        dict(id='U_T', nombre='Biela larga – balancín de la tibia', piezas=['biela_larga', 'tibia_brazo_ext'], eje='T',
             rodamiento=f'{ROD_BIELA["nombre"]} en la biela', tornillo=hp(PL['hombro']), hombro=PL['hombro'], rosca_max_mm=rmax('tibia_brazo_ext'),
             arandelas=A2, inserto='M3 largo (6 mm) en el brazo exterior de la tibia', pila={k: v for k, v in PL.items() if k != 'hombro'},
             nota=RET.strip()),
        dict(id='U_B1', nombre='Biela corta – brazo 1 del balancín doble', piezas=['biela_corta', 'balancin_brazo1'], eje='B1',
             rodamiento=f'{ROD_BIELA["nombre"]} en la biela', tornillo=hp(PC['hombro']), hombro=PC['hombro'], rosca_max_mm=rmax('balancin_brazo1'),
             arandelas=A2, inserto='M3 largo (6 mm) en el brazo 1 (8,5 mm con el alma)', pila={k: v for k, v in PC.items() if k != 'hombro'},
             nota=RET.strip()),
        dict(id='U_M', nombre='Biela corta – manivela', piezas=['biela_corta', 'manivela'], eje='M',
             rodamiento=f'{ROD_BIELA["nombre"]} en la biela', tornillo=hp(PC['hombro']), hombro=PC['hombro'], rosca_max_mm=rmax('manivela'),
             arandelas=A2, inserto=f'M3 de {fmt(INSERTO_M3_MEDIO["largo"], 0)} mm en la manivela (6,3 mm de grueso con el realce)',
             pila={k: v for k, v in PC.items() if k != 'hombro'},
             nota=RET.strip() + f' Rosca ≤ {fmt(rmax("manivela"))} mm: detrás está la carcasa del servo de rodilla.'),
        dict(id='U_placa5_puente', nombre='Placa 5 al puente del soporte', piezas=['placa5', 'puente', 'puente_bajo'], tornillo='4 × M3×10 avellanado DIN 7991',
             inserto='4 × M3 (4 mm): 3 en el puente y 1 en el puente bajo', nota='Más 2 pasadores impresos de ⌀3 para repetir la posición al desmontar.'),
        dict(id='U_soporte', nombre='Soporte a la horquilla de abducción / servo de cadera, y servo de rodilla al soporte', piezas=['soporte_base', 'servo_cadera', 'servo_rodilla'],
             tornillo='POR VERIFICAR: agujeros de montaje del ST3215 (M2 o M3) y forma de la horquilla de abducción'),
    ]
    # tornillos de hombro agrupados por largo, con la rosca más corta que pide alguna de sus uniones
    hombros, roscas = {}, {}
    UN = {u['id']: u for u in uniones}
    for nom_, uid in (('B2', 'U_B2'), ('T', 'U_T'), ('B1', 'U_B1'), ('M', 'U_M'), ('rodilla ext', 'U_rodilla_ext'),
                      ('rodilla int', 'U_rodilla_int'), ('apoyo de la manivela', 'U_apoyo_manivela'), ('eje del balancín doble', 'U_eje_balancin')):
        h_ = round(UN[uid]['hombro'], 2)
        hombros.setdefault(h_, []).append(nom_)
        roscas[h_] = min(roscas.get(h_, 99.0), UN[uid]['rosca_max_mm'])
    # rodamientos que un 684 genérico (C0_GENERICO_684) no cubre: cuántos por pata y qué C0 piden
    N_ROD = {'biela_larga': 2, 'biela_corta': 2, 'rodilla_ext': 1, 'rodilla_int': 1, 'buje_1': 1, 'buje_2': 1, 'placa5_S': 1}
    NOM_ROD = {'biela_larga': 'los dos de la biela larga (B2 y T)', 'biela_corta': 'los dos de la biela corta (B1 y M)',
               'rodilla_ext': 'el exterior de la rodilla', 'rodilla_int': 'el interior de la rodilla',
               'buje_1': 'el n.º 1 del balancín', 'buje_2': 'el n.º 2 del balancín', 'placa5_S': 'el apoyo de la manivela'}
    altos = [r_ for r_ in ES['rodamientos'] if not r_.get('cumple_C0_generico', True)]
    noms_ = [NOM_ROD[r_['clave']] for r_ in altos]
    sujeto_ = (', '.join(noms_[:-1]) + ' y ' + noms_[-1] if len(noms_) > 1 else noms_[0]) if altos else ''
    txt_altos = ('' if not altos else
                 f'. {sujeto_[:1].upper() + sujeto_[1:]} ({sum(N_ROD[r_["clave"]] for r_ in altos)} por pata) piden '
                 f'C0 ≥ {max(math.ceil(r_["C0_requerido"]) for r_ in altos):d} N con {fmt(MASA_ROBOT)} kg: con un genérico de '
                 f'{fmt(C0_GENERICO_684, 0)} N no cumplen; para esos, 684 de marca con C0 publicado (NSK 684A ZZ1) o el C0 del vendedor por escrito')
    compra = [
        ('684ZZ (4×9×4)', 9, 'extremos de biela 4, rodilla 2, eje del balancín doble 2, apoyo de la manivela 1 (C0 NSK 225 N)' + txt_altos,
         '684ZZ bearing 4x9x4 (lote de 10)', 4),
    ] + [(f'Tornillo de hombro ISO 7379 ⌀4 × {h_:g}, M3, acero 12.9 (rosca ≤ {fmt(roscas[h_])} mm: cortarla si es más larga)', len(us),
          ', '.join(us), f'ISO7379 shoulder screw 12.9 M3 4mm length {h_:g}', 2 if len(us) > 1 else 1) for h_, us in sorted(hombros.items())] + [
        ('Arandela 4×6×0,5 acero (shim)', 21, 'bajo cada cabeza de hombro (8), contra el aro interior en vez de resalte impreso (8), '
         'separador del balancín doble (2) y separador de la manivela (3)', 'shim washer 4x6x0.5 stainless (DIN 988)', 16),
        ('Inserto térmico M3 × 6 × 4,2', 5, 'B2, T, B1 y rodilla 2: brazos y placas de 7,5–8,5 mm', 'M3 heat set insert brass M3x6x4.2', 6),
        ('Inserto térmico M3 × 5 × 4,2', 1, 'M (manivela de 6,3 mm)', 'M3 heat set insert brass M3x5x4.2', 2),
        ('Inserto térmico M3 × 4 × 4,2', 4, 'puente 3, puente bajo 1', 'M3 heat set insert brass M3x4x4.2', 8),
        ('Inserto térmico M3 × 3 × 4,2', 2, 'colgador y eje de la manivela (los dos sin fondo)', 'M3 heat set insert brass M3x3x4.2', 4),
        ('Tornillo M3 avellanado DIN 7991 (largo POR VERIFICAR, 6-8)', 12, 'muslo a los dos discos (8), manivela al disco (4)', 'DIN7991 M3 countersunk hex socket 12.9', 8),
        ('Tornillo M3×10 avellanado DIN 7991', 4, 'placa 5 al puente (3) y al puente bajo (1)', 'DIN7991 M3x10 countersunk', 2),
    ]
    compras = dict(por_pata=[dict(articulo=a, cantidad=n, uso=u, busqueda_aliexpress=b_) for a, n, u, b_, _ in compra],
                   cuatro_patas=[dict(articulo=a, cantidad=4 * n, repuestos=r_, total=4 * n + r_, busqueda_aliexpress=b_) for a, n, u, b_, r_ in compra],
                   rosca_max_mm={u['id']: u['rosca_max_mm'] for u in uniones if 'rosca_max_mm' in u},
                   nota='Precios y medidas del vendedor POR VERIFICAR (cabeza de los ISO 7379 de ⌀4: se supone ⌀8 × 3; se busca acero 12.9, no '
                        'inoxidable A2: con inox hace falta A2-70 como mínimo, y un «304» sin clase puede ser A2-50, que no aguanta el impacto en '
                        'la rosca; largo de rosca: la ficha de Elesa da 7 mm, más de lo que cabe en todas las uniones, así que hay que medirla '
                        'y cortarla a rosca_max_mm). Para todo el robot: 1 frasco de fijador de roscas medio, azul (tipo 243), solo en roscas '
                        'metal con metal (tornillos en insertos de latón y en el disco del servo), poca cantidad y sin que toque el plástico. '
                        'Sin retenedor de rodamientos: es anaeróbico, sobre PETG no cura bien y puede agrietarlo; si un 684 queda flojo en su '
                        'asiento, cianoacrilato o epoxi. Además, unas '
                        'arandelas 4×6 de 0,1 y 0,2 para suplementar el eje del balancín si queda juego. Además, por pata: soporte y horquilla con su '
                        'tornillería de montaje (POR VERIFICAR los agujeros del ST3215).')
    datos = dict(
        meta=dict(titulo='Mecanismo D de la rodilla (pata delantera izquierda, DI)', generado_por='mecanica/mecanismo_d.py',
                  unidades='mm y grados', nota='Fuente única: cambiar aquí y volver a generar. Lo marcado POR VERIFICAR no está comprobado.'),
        marco=dict(ejes='x adelante, y izquierda (hacia fuera en DI), z arriba; origen en el centro del robot a la altura del eje de abducción',
                   sagital_relativo='x_r = x − 100, z_r = z + 30 (relativo al eje de cadera de DI)',
                   angulos='desde la vertical hacia abajo, positivos hacia delante: dirección e(a) = (sen a, −cos a); perpendicular p(a) = (cos a, sen a)',
                   local='cada pieza se da en (s, n) de su grupo: punto = origen + s·e(a) + n·p(a). Las del grupo «fijo» se dan en (x_r, z_r) de DI.',
                   otras_patas='DD = espejo en y de DI (mismos ángulos sagitales; piezas impresas en espejo). Traseras: la rodilla sigue hacia atrás, así que '
                               'NO son el espejo en x de las delanteras. Todo el mecanismo (muslo, tibia, balancín doble con β = 65°, manivela, bielas, colgador, '
                               'puente y placa 5) es IGUAL que en la delantera, en coordenadas relativas a su eje de cadera (x = −100 + x_r). Solo cambian el servo '
                               'de rodilla, que apunta hacia +x (centro del robot), su realce y su pared, y la base, que se alarga hasta x_r = +35,11 '
                               '(ver piezas_traseras_distintas). El puente queda detrás del extremo de salida del servo. Con β = −115° (espejo de la etapa 1) '
                               'el brazo 1 cruza la biela larga al echarse.'),
        parametros=dict(L1=L1, L2=L2, r_pie=R_PIE, escala_marchas=round(K_MARCHA, 4), C0_generico_684=C0_GENERICO_684, RC=RC, phi=PHI, beta_delantera=BETA_D, beta_trasera=BETA_T, Z_K=round(ZK, 3),
                        elevacion_servo_rodilla=g['elev'], espesor=E, holgura=HOLG, espesor_colgador=E_COLG, ajuste_asiento=AJUSTE_ASIENTO,
                        rodamientos=dict(MR84ZZ=MR84, R684ZZ=R684), rodamiento_biela=ROD_BIELA['nombre'], C0_NSK=C0_NSK, Cr_NSK=CR_NSK,
                        arandela=ARANDELA, resalte=RESALTE, cabeza_hombro=CABEZA,
                        inserto_M3=INSERTO_M3, inserto_M3_corto=INSERTO_M3_CORTO, inserto_M3_medio=INSERTO_M3_MEDIO, inserto_M3_largo=INSERTO_M3_LARGO,
                        extra_inserto=EXTRA_INSERTO, rebaje_central_manivela=REBAJE_CENTRAL, saliente_disco_pasivo_D=SALIENTE_DISCO_PAS_D,
                        servo=dict(L=SV_L, W=SV_W, H=SV_H, eje=SV_EJE, disco_D=DISCO_D,
                        cara_motriz=CARA_MOT, cara_pasiva=CARA_PAS, agujeros_disco=DISCO_AGUJEROS, hueco_conector=HUECO_CONECTOR),
                        tibia_recto=TIBIA_RECTO, r_ojo=R_OJO, ensanche_biela_larga=ENSANCHE_LARGA, nervio_biela_larga=NERVIO_LARGA,
                        nervio_biela_corta=NERVIO_CORTA, realce_brazo2=REALCE_BRAZO2, realce_manivela=REALCE_MANIVELA, realce_muslo=REALCE_MUSLO,
                        colgador_raiz_x=COLGADOR_RAIZ,
                        criterios=dict(factor_impacto=FACTOR_IMPACTO, pandeo=FS_PANDEO, s0_min=S0_MIN, sigma_capa=SIGMA_CAPA,
                                       sigma_entre_capas=SIGMA_ENTRE_CAPAS, factor_plastico=FS_PLASTICO, E_PETG=E_PETG, par_bloqueo=PAR_BLOQUEO,
                                       nota='Resistencias del PETG impreso y E: POR VERIFICAR. Impacto = 3 × estática (no medido).')),
        ejes=dict(abduccion=dict(dir='x', y=Y_ABD, z=Z_ABD), cadera=dict(dir='y', x=X_CAD, z=Z_CAD),
                  servo_rodilla=dict(dir='y', x=X_CAD, z=round(g['Z_S'], 3)),
                  rodilla_recta=abs_(pts_rec['K']), rodilla_de_pie=abs_(pts_pie['K']), rodilla_echado=abs_(pts_ech['K'])),
        pila_y=[dict(elemento=n, y0=round(a, 3), y1=round(b_, 3)) for n, (a, b_) in pila],
        ancho_por_lado=round(g['ANCHO'], 3),
        cinematica=dict(
            formulas=['θ = q1 + q2 + φ (ángulo del brazo 2 y del balancín de la tibia, φ = −11,5°)',
                      f'θ1 = θ + β (ángulo de la manivela del servo y del brazo 1; β = {fmt(BETA_D, 0)}° delanteras y {fmt(BETA_T, 0)}° traseras)',
                      'H = eje de cadera = (100, −30); S = eje del servo = (100, −30 + Z_K)',
                      f'K = H + L1·e(q1);  B2 = H + r·e(θ);  T = K + r·e(θ);  B1 = H + r·e(θ1);  M = S + r·e(θ1);  pie = K + L2·e(q1 + q2) '
                      f'(L1 = {fmt(L1)}, L2 = {fmt(L2)}, r = {fmt(RC)})',
                      'muslo: origen H, ángulo q1 · tibia: origen K, ángulo q1 + q2 · balancín doble: origen H, ángulo θ · manivela: origen S, ángulo θ1',
                      'biela larga: origen B2, ángulo q1 (traslación del muslo) · biela corta: origen B1, ángulo 180° (vertical hacia arriba, de B1 a M)',
                      'ángulo del servo de rodilla = θ1 + constante de calibración (1:1 con q1 + q2)'],
            poses=dict(de_pie=dict(q1=round(deg(q1p), 3), q2=round(deg(q2p), 3), **puntos_json(pts_pie)),
                       recta=dict(q1=0.0, q2=0.0, **puntos_json(pts_rec),
                                  nota='referencia del CAD (sin choques), pero al otro lado del punto de cambio de la etapa 2 (q2 = 11,5°): '
                                       'el robot no la usa. Para montar en Fusion conviene la pose de pie o juntas con límites.'),
                       echado=dict(q1=round(deg(q1e), 3), q2=round(deg(q2e), 3), **puntos_json(pts_ech))),
            trasera='mismas fórmulas y mismos ángulos que la delantera, con H = (−100, −30) y S = (−100, −30 + Z_K)',
            limites=dict(sin_choques_q2=[q2_lo, q2_hi], transmision_q2=[round(30 - PHI, 2), round(150 - PHI, 2)],
                         transmision_q1_mas_q2=[round(30 - BETA_D - PHI, 2), round(150 - BETA_D - PHI, 2)],
                         sin_choques_q1_mas_q2=[lim_lo, lim_hi],
                         sin_choques_q1_mas_q2_contacto={
                             ('delantera' if t_ == 'D' else 'trasera'): dict(
                                 libre=list(v['libre']), abajo=None if v['abajo'] is None else [v['abajo'][2], v['abajo'][3]],
                                 arriba=None if v['arriba'] is None else [v['arriba'][2], v['arriba'][3]],
                                 holgura_en_menos_20=round(v['viejo'][-20.0][1], 2), holgura_en_95=round(v['viejo'][95.0][1], 2))
                             for t_, v in lim_tipo.items()},
                         software_q1_mas_q2=[round(soft12[0], 2), round(soft12[1], 2)],
                         punto_de_cambio_q2=round(-PHI, 2),
                         nota=f'sin_choques_q1_mas_q2: barrido de q1 + q2 cada 0,5° con q2 = 60° y 100°, piezas de los grupos {", ".join(grupos_l)} '
                              f'(margen 0,5 mm). software_q1_mas_q2: {fmt(MARGEN_LIMITES)}° dentro de ese intervalo y del de transmisión. '
                              'La pose recta (q2 = 0) está al otro lado del punto de cambio de la etapa 2.'),
            rangos={k: {kk: [round(x, 2) for x in vv] if isinstance(vv, tuple) else vv for kk, vv in v.items()} for k, v in rangos.items()}),
        trayectorias=dict(trote_DI=dict(columnas=['t (s)', 'q1 (°)', 'q2 (°)'], periodo=Ttr, datos=tr_q),
                          echado_de_pie=dict(columnas=['altura/(L1+L2)', 'q1 (°)', 'q2 (°)'], datos=ech_q)),
        piezas=[pieza_json(Pz) for Pz in piezas_tipo['D']],
        piezas_traseras_distintas=[pieza_json(Pz) for Pz in piezas_tipo['T'] if Pz.id in ('servo_rodilla', 'soporte_base', 'soporte_realce', 'soporte_pared')],
        uniones=uniones,
        compras=compras,
        comprobaciones=dict(
            choques={k: dict(pares=v['pares'], choques=len(v['choques']),
                             mas_justas=[dict(a=a, b=b_, holgura=round(float(d), 2), pose=et) for d, a, b_, et in v['mas_justas']])
                     for k, v in resumen_choques.items()},
            recta=[dict(a=a, b=b_, holgura=round(float(d), 2)) for d, a, b_ in malos_r],
            abduccion={f'{"delantera" if t_ == "D" else "trasera"}_{"recortada" if rec else "actual"}': dict(grados=round(float(v[0]), 1), pieza=v[1], region=v[2])
                       for (t_, rec), v in abd.items()},
            abduccion_sin_elevar={('recortada' if rec else 'actual'): dict(grados=round(float(v[0]), 1), pieza=v[1], region=v[2]) for rec, v in abd0.items()},
            sensibilidad=dict(
                **{k: dict(filas=[{kk: (round(vv, 4) if isinstance(vv, float) else vv) for kk, vv in f.items()} for f in v['filas']],
                           extra={str(ee): {kk: round(vv, 4) for kk, vv in x.items()} for ee, x in v['extra'].items()},
                           una_cota_0_1mm={nombres_c[kk]: dict(max=round(a, 4), no_calibrable=round(b, 4)) for kk, (a, b) in v['una_cota'].items()})
                   for k, v in sens.items()},
                nota_correccion='residuo_correccion: ajuste por mínimos cuadrados de Δq2 = c0 + c1·θ + c2·θ² + c3·q2 + c4·q2² sobre las 640 poses, '
                                'con el error del modelo conocido exactamente (sin error de medida ni holguras). En la práctica lo limitan la '
                                'precisión con que se mida q2 (0,1–0,3° con galgas o inclinómetro) y la holgura de las uniones; con 5 coeficientes '
                                'conviene medir 8–10 poses repartidas en θ y en q2.'),
            cargas=cargas_json(ES)),
    )
    ruta_json = os.path.join(AQUI, 'mecanismo_d.json')
    with open(ruta_json, 'w', encoding='utf-8') as f:
        json.dump(datos, f, indent=1, ensure_ascii=False, default=lambda o: o.tolist() if hasattr(o, 'tolist') else str(o))
    out(f'\nJSON: {ruta_json}')

    # ---------------------------------------------------------------- figuras
    os.makedirs(os.path.join(AQUI, 'fig'), exist_ok=True)

    def color(Pz):
        return COLORES.get(Pz.clase, COLORES.get(Pz.grupo, GRIS))

    # (a) sagital
    fig, axs = plt.subplots(1, 3, figsize=(17, 8.2), gridspec_kw=dict(width_ratios=(1.12, 1.12, 1.0)))
    casos = [('D', q1p, q2p, 'Delantera, de pie'), ('D', q1e, q2e, f'Delantera, echada (pie a {fmt(FRAC_ECHADO * (L1 + L2))} mm)'),
             ('T', q1p, q2p, 'Trasera, de pie (servo hacia el centro, +x)')]
    for ax, (t_, q1_, q2_, tit) in zip(axs, casos):
        Ps = piezas_tipo[t_]
        sx = 1
        xc = X_CAD if t_ == 'D' else -X_CAD
        sr = 1 if t_ == 'D' else -1
        mc = marcos(q1_, q2_, g, BETA[t_], sx)
        orden = sorted(range(len(Ps)), key=lambda i: (Ps[i].grupo != 'fijo', Ps[i].y[1]))
        for i in orden:
            Pz = Ps[i]
            if 'resalte' in Pz.id:
                continue
            for poly in Pz.polys:
                W = a_mundo(poly, mc[Pz.grupo]) + np.array([xc, Z_CAD])
                al = 0.22 if Pz.grupo == 'fijo' else (0.85 if Pz.clase in ('cabeza',) else 0.55)
                ax.add_patch(MPoly(W, closed=True, fc=color(Pz), ec=color(Pz), alpha=al, lw=0.8))
        pp = puntos(q1_, q2_, g, BETA[t_])
        for k, v in pp.items():
            if k in ('theta', 'theta1'):
                continue
            pa = v + np.array([xc, Z_CAD])
            if k in ('H', 'S', 'K'):
                ax.plot(*pa, 'k+', ms=10, mew=1.4)
            elif k != 'pie':
                ax.plot(*pa, 'o', ms=3.5, mfc='white', mec='k', mew=0.8)
            if k in ('H', 'S'):            # a la izquierda: a la derecha están M y B1 (manivela y brazo 1 hacia delante)
                ax.text(pa[0] - 3.0, pa[1] + 3.0, {'H': 'H cadera', 'S': 'S servo'}[k], fontsize=7.5, weight='bold', ha='right',
                        bbox=dict(fc='white', ec='none', alpha=0.7, pad=0.3))
            else:
                ax.text(pa[0] + 2.5, pa[1] + 2.5, {'K': 'K rodilla'}.get(k, k if k != 'pie' else ''),
                        fontsize=7.5, weight='bold' if k == 'K' else 'normal')
        # ángulos θ (en H) y θ1 (en S), desde la vertical hacia abajo
        Hc = np.array([xc, Z_CAD])
        Sc = np.array([xc, Z_CAD + ZK])
        for c0, ang, r_, nom, col in ((Hc, pp['theta'], 30, 'θ', VIOLETA), (Sc, pp['theta1'], 26, 'θ1', '#222')):
            a0, a1 = -90.0, -90.0 + deg(ang)
            ax.plot([c0[0], c0[0]], [c0[1], c0[1] - r_ - 4], ls=':', color=col, lw=0.9)
            ax.add_patch(Arc(c0, 2 * r_, 2 * r_, theta1=min(a0, a1), theta2=max(a0, a1), color=col, lw=1.2))
            am = rad((a0 + a1) / 2)
            ax.text(c0[0] + (r_ + 6) * math.cos(am), c0[1] + (r_ + 6) * math.sin(am), f'{nom} = {fmt(deg(ang))}°', color=col,
                    fontsize=8.5, ha='center', va='center', weight='bold', bbox=dict(fc='white', ec='none', alpha=0.8, pad=0.5))
        # suelo
        zs = (pp['pie'][1] + Z_CAD) - R_PIE
        ax.axhline(zs, color='k', lw=1)
        ax.fill_between([xc - 150, xc + 150], zs - 8, zs, color='#e6e6e6')
        # etiquetas
        def et(txt, p, dxy, col):
            ax.annotate(txt, xy=p, xytext=(p[0] + dxy[0], p[1] + dxy[1]), fontsize=7.5, color=col,
                        arrowprops=dict(arrowstyle='->', color=col, lw=0.8), ha='center', bbox=dict(fc='white', ec='none', alpha=0.75, pad=0.6))
        sgn = sx
        Mw, B1w, B2w, Tw = (pp[k] + np.array([xc, Z_CAD]) for k in ('M', 'B1', 'B2', 'T'))
        et('servo de rodilla\n(echado)', np.array([xc - sr * 22, Z_CAD + ZK + 8]), (-sr * (48 if sr > 0 else 38), 22), '#333')
        et('servo de cadera', np.array([xc - 8, Z_CAD + 22]), (-48, 12), '#333')
        et('puente y placa 5\n(soporte)', np.array([xc - 25, Z_CAD + ZK - 14]), (-40, -18), COLORES['soporte'])
        et('biela corta', (Mw + B1w) / 2, (sgn * 36, 16), '#a06a10')
        et('manivela', (Mw + Sc) / 2, (sgn * 30, 26), '#222')
        et('balancín doble', (B1w + Hc) / 2, (sgn * 36, -14), VIOLETA)
        et('biela larga', (B2w + Tw) / 2, (sgn * 44 if q1_ > -1.2 else 30, -6), '#a06a10')
        et('balancín de\nla tibia', Tw, (sgn * 26 if q1_ > -1.2 else 18, -28), COLORES['tibia'])
        ax.set_aspect('equal')
        ax.set_xlim(xc - 135, xc + (70 if sr > 0 else 90))
        ax.set_ylim(min(zs - 10, -175), 72)
        ax.set_xlabel('x, adelante (mm)')
        ax.grid(alpha=0.2)
        ax.set_title(f'{tit}\nq1 = {fmt(deg(q1_))}°, q2 = {fmt(deg(q2_))}°', fontsize=10)
    axs[0].set_ylabel('z (mm)')
    fig.text(0.01, 0.01, f'Vista lateral (x hacia la derecha); todas las piezas superpuestas, las de fuera encima. Servos y soporte translúcidos. '
             f'r = {fmt(RC)} mm, φ = {fmt(PHI)}°, Z_K = {fmt(ZK, 2)} mm. θ: brazo 2 del balancín doble (= balancín de la tibia); θ1: manivela del servo (= brazo 1).',
             fontsize=7.5, color=GRIS)
    fig.tight_layout(rect=(0, 0.02, 1, 1))
    ruta_s = os.path.join(AQUI, 'fig', 'mecanismo_d_sagital.png')
    fig.savefig(ruta_s, dpi=150)
    plt.close(fig)

    # (b) planos (vista de frente, y-z), pose de pie, pata DI
    fig = plt.figure(figsize=(17, 9.2))
    ax = fig.add_axes((0.045, 0.07, 0.6, 0.86))
    axt = fig.add_axes((0.665, 0.03, 0.33, 0.94))
    axt.axis('off')
    Ps = piezas_tipo['D']
    mc = marcos(q1p, q2p, g, BETA_D, 1)
    filas = []
    ZW = (-64.0, 58.0)
    # cuerpo (regiones de la tapa y la cuna, como en rodilla_biela.py)
    ax.add_patch(Rectangle((40, 50), 20, 2, fc='#d0d4da', ec='#9aa3ad'))
    ax.add_patch(Rectangle((57.5, 26), 2.5, 24, fc='#d0d4da', ec='#9aa3ad'))
    ax.add_patch(Rectangle((40, -18), 18, 44, fc='#eceef1', ec='#c5cad1', ls='--'))
    ax.text(48, 53, 'tapa', fontsize=7, ha='center', va='bottom', color=GRIS)
    ax.text(56.5, 38, 'falda', fontsize=7, ha='right', va='center', color=GRIS)
    ax.text(49, -15, 'cuna', fontsize=7, ha='center', color=GRIS)
    visibles = []
    for i, Pz in enumerate(Ps):
        W = np.vstack([a_mundo(poly, mc[Pz.grupo]) for poly in Pz.polys]) + np.array([X_CAD, Z_CAD])
        z0, z1 = W[:, 1].min(), W[:, 1].max()
        if z1 < ZW[0] or z0 > ZW[1]:
            continue
        visibles.append((Pz, z0, z1))
    visibles.sort(key=lambda t: (t[0].y[0], t[0].y[1]))
    for n_, (Pz, z0, z1) in enumerate(visibles, 1):
        col = color(Pz)
        fijo = Pz.grupo == 'fijo'
        ax.add_patch(Rectangle((Pz.y[0], z0), Pz.y[1] - Pz.y[0], z1 - z0, fc=col, ec=col, alpha=0.18 if fijo else 0.45,
                               lw=0.9, hatch='//' if Pz.clase == 'soporte' else None))
        zc = min(max((max(z0, ZW[0]) + min(z1, ZW[1])) / 2, ZW[0] + 12), ZW[1] - 3)   # por encima de las cotas de ancho (z −58 y −63)
        filas.append((n_, Pz, z0, z1))
        if Pz.y[1] - Pz.y[0] >= 0.9:
            off = {'cabeza_B2': 6, 'cabeza_B1': 6, 'cabeza_M': -6, 'cabeza_T': -6, 'manivela': 8, 'manivela_cubo': 12,
                   'placa5_buje_S': -10, 'disco_rodilla': 4, 'balancin_buje': 6}.get(Pz.id, 0)
            ax.text((Pz.y[0] + Pz.y[1]) / 2, zc + off, str(n_), fontsize=6.5, ha='center', va='center',
                    bbox=dict(boxstyle='circle,pad=0.15', fc='white', ec=col, lw=0.7))
    ax.axhline(Z_CAD, color='k', lw=0.8, ls='-.')
    ax.text(56, Z_CAD + 1, 'eje de cadera', fontsize=7.5)
    ax.axhline(g['Z_S'], color='k', lw=0.8, ls='-.')
    ax.text(56, g['Z_S'] + 1, 'eje del servo de rodilla', fontsize=7.5)
    for yv in (g['Y_MUSLO_E'][1], g['ANCHO']):
        ax.axvline(yv, color=ROJO if yv == g['ANCHO'] else GRIS, lw=1, ls='--')
    # cotas de los planos (arriba)
    zc_ = 38.5
    for k, (nom, (a, b_), col) in enumerate((('colgador', g['Y_COLG'], COLORES['soporte']), ('plano 1', g['Y_P1'], VIOLETA),
                                             ('plano 2', g['Y_P2'], '#a06a10'), ('plano 3', g['Y_P3'], '#a06a10'),
                                             ('placa 5', g['Y_PLACA5'], COLORES['soporte']))):
        ax.annotate('', xy=(a, zc_), xytext=(b_, zc_), arrowprops=dict(arrowstyle='<->', color=col, lw=0.9, shrinkA=0, shrinkB=0))
        zt_ = zc_ + 1.0 + 7.5 * (k % 2)
        ax.plot([(a + b_) / 2] * 2, [zc_, zt_], color=col, lw=0.5)
        ax.text((a + b_) / 2, zt_, f'{nom}\n{fmt(a)}–{fmt(b_)}', fontsize=6.3, ha='center', va='bottom', color=col,
                bbox=dict(fc='white', ec='none', alpha=0.85, pad=0.3))
    ax.annotate('', xy=(Y_ABD, -58), xytext=(g['Y_MUSLO_E'][1], -58), arrowprops=dict(arrowstyle='<->', color=GRIS, lw=0.9))
    ax.text((Y_ABD + g['Y_MUSLO_E'][1]) / 2, -57, f'hoy: hasta y = {fmt(g["Y_MUSLO_E"][1])}', fontsize=7.5, ha='center', va='bottom', color=GRIS)
    ax.annotate('', xy=(Y_ABD, -63), xytext=(g['ANCHO'], -63), arrowprops=dict(arrowstyle='<->', color=ROJO, lw=1.1))
    ax.text((Y_ABD + g['ANCHO']) / 2, -62, f'D: ancho por lado y = {fmt(g["ANCHO"])} mm (+{fmt(g["ANCHO"] - g["Y_MUSLO_E"][1])})', fontsize=8,
            ha='center', va='bottom', color=ROJO, weight='bold')
    ax.plot(Y_ABD, Z_ABD, 'o', color=ROJO, ms=5)
    ax.text(Y_ABD + 1.5, Z_ABD + 1.5, 'eje de\nabducción', fontsize=7, color=ROJO)
    a_act, a_rec = abd[('D', False)], abd[('D', True)]
    axt.text(0, 0.075, f'Abducción hacia fuera hasta tocar el cuerpo (margen 0,5 mm): {fmt(a_act[0])}° con la tapa actual\n'
                       f'(el servo de rodilla toca la falda), {fmt(a_rec[0])}° con la tapa recortada junto a las patas\n'
                       f'(sin falda, borde en y = 50). La marcha usa unos ±8°.',
             fontsize=7.4, color='#333', va='top', bbox=dict(fc='#f6f7f9', ec='#ccc', pad=3))
    ax.set_xlim(40, 135)
    ax.set_ylim(*ZW)
    ax.set_aspect('equal')
    ax.set_xlabel('y, hacia fuera (mm)')
    ax.set_ylabel('z (mm)')
    ax.grid(alpha=0.18)
    ax.set_title(f'Pila a lo largo del eje de cadera, pata DI de pie, vista de frente (proyección de todas las x). Z_K = {fmt(ZK, 2)} mm, holgura 0,5 entre planos',
                 fontsize=9.5)
    # tabla
    axt.text(0, 1.0, 'Piezas de la pila (y0–y1, espesor)', fontsize=9.5, weight='bold', va='top')
    paso_t = 0.84 / max(len(filas), 1)
    for k, (n_, Pz, z0, z1) in enumerate(filas):
        yy = 0.975 - (k + 1) * paso_t
        axt.text(0.0, yy, f'{n_:2d}', fontsize=6.9, color=color(Pz), weight='bold', va='center')
        axt.text(0.06, yy, Pz.nombre[:58], fontsize=6.9, va='center')
        axt.text(1.0, yy, f'{fy(Pz.y[0])}–{fy(Pz.y[1])} ({fy(Pz.y[1] - Pz.y[0])})', fontsize=6.9, va='center', ha='right')
    ruta_p = os.path.join(AQUI, 'fig', 'mecanismo_d_planos.png')
    fig.savefig(ruta_p, dpi=150)
    plt.close(fig)
    ruta_c = os.path.join(AQUI, 'fig', 'mecanismo_d_cargas.png')
    figura_cargas(plt, ES, ruta_c)
    out(f'Figuras: {ruta_s}\n         {ruta_p}\n         {ruta_c}')
    return lineas


if __name__ == '__main__':
    main()
