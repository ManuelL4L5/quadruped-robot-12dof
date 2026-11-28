# -*- coding: utf-8 -*-
"""Mecanismo D de la rodilla (pata delantera izquierda, DI) para Fusion 360.

Crea el componente "Mecanismo D" con un subcomponente por pieza (un cuerpo en cada uno):
  - piezas impresas como sólidos reales: soporte, placa 5, muslo, tibia, balancín doble, manivela, biela larga y
    biela corta, con sus asientos de rodamiento (684ZZ), agujeros de inserto térmico, los 4 M3 de la manivela y el
    paso del tornillo central del disco;
  - referencias sencillas de lo comprado: servos ST3215 (caja) y sus discos motrices, pie de TPU (envolvente ⌀26),
    9 rodamientos 684ZZ (anillos), 8 tornillos de hombro ⌀4 (cabeza, hombro y rosca) y 21 arandelas 4×6×0,5;
  - ejes de construcción de la cadera (H), del servo de rodilla (S), de la rodilla (K) y de los pasadores B2, T, B1, M;
  - un boceto con las barras del mecanismo en la pose elegida (por fuera de la pata).

Fuente de la geometría: mecanica/mecanismo_d.py -> mecanica/mecanismo_d.json. Este script NO lee las piezas del JSON:
las vuelve a calcular a partir de los parámetros de usuario D_* (Modificar > Cambiar parámetros) y de las constantes
copiadas de mecanismo_d.py que hay más abajo. Para que no diverjan sin aviso, al ejecutarlo busca mecanismo_d.json
(RUTA_JSON, dos carpetas más arriba como en el repositorio, o RUTAS_JSON_CONOCIDAS) y compara sus piezas y sus
parámetros con los que calcula con los valores por defecto: si difieren, lo dice en el resumen. Si cambias un D_*,
vuelve a ejecutar: borra el componente anterior y lo rehace. Los D_* que ya existen no se tocan (para volver a los
valores del JSON, bórralos y ejecuta otra vez), salvo D_L1 y D_L2:
  - muslo y tibia (D_L1, D_L2) siguen SIEMPRE a L1_muslo y L2_tibia si el diseño los tiene (los crea el script
    EsqueletoCuadrupedo): D_L1 y D_L2 quedan enlazados a ellos aunque ya existieran con otro valor. Si no coinciden con
    el L1, L2 de mecanismo_d.json, el resumen avisa (las comprobaciones de choques y cargas son para los del JSON);
  - si el diseño no tiene L1_muslo / L2_tibia, D_L1 y D_L2 toman los de mecanismo_d.json (o los de este script si no
    encuentra el JSON). Para probar otro largo sin tocar el JSON, crea L1_muslo / L2_tibia.
Además, un D_RC = 18 mm suelto que dejó la versión anterior (patas 80/85) pasa a 20 mm una sola vez (ver
DEFECTOS_ANTERIORES); el resumen lo dice. El resto de los D_* principales se crean enlazados a los parámetros del
esqueleto si ya existen (D_x_cadera = D_x / 2, ...).

No hay uniones (joints): las piezas se dibujan ya colocadas en la pose. Para otra pose, vuelve a ejecutar.
Convenciones del robot: X adelante, Y izquierda (hacia fuera en DI), Z arriba, en mm; origen en el centro del robot a
la altura de los ejes de abducción (el mismo que el esqueleto). El script detecta si tu Fusion trabaja con Y arriba o
Z arriba (o fuerza Z_ARRIBA = True/False).
Lo que no está verificado (agujeros de montaje del ST3215, tornillería del vendedor, etc.) va marcado POR VERIFICAR.
"""
import json
import math
import os
import re
import traceback

try:
    import adsk.core
    import adsk.fusion
except ImportError:          # fuera de Fusion: permite probar la geometría con el Python del sistema
    adsk = None

Z_ARRIBA = None              # None: automático según las preferencias de Fusion; True/False para forzar
POSE_MODELADO = 'de_pie'     # 'de_pie': pie bajo la cadera a 0,78 (L1 + L2), la que recomienda mecanismo_d.json para montar
                             # 'echado': pie a 0,30 (L1 + L2)
                             # 'recta': q1 = q2 = 0, como el esqueleto (referencia de CAD; el robot no la usa: la etapa 2
                             #          queda al otro lado de su punto de cambio, q2 = 11,5°)
                             # (q1, q2) en grados, p. ej. (-40.0, 77.51) (de pie con patas de 90/95)
PREGUNTAR_POSE = True        # pide la pose al ejecutar (con POSE_MODELADO por defecto)
INCLUIR_TORNILLERIA = True   # tornillos de hombro y arandelas (servos, pie y rodamientos van siempre)
NOMBRE = 'Mecanismo D'
RUTA_JSON = ''               # ruta de mecanismo_d.json si el script no está en mecanica/fusion/MecanismoRodillaD del repo
RUTAS_JSON_CONOCIDAS = (r'D:\Repos\ra-cuadrupedo\mecanica\mecanismo_d.json',)
                             # si no está en RUTA_JSON ni dos carpetas más arriba (la copia instalada en la carpeta de
                             # scripts de Fusion), se busca aquí; las que no existan en este equipo se ignoran
MAESTROS_L = (('L1', 'L1_muslo'), ('L2', 'L2_tibia'))   # D_L1 y D_L2 siguen a estos parámetros del esqueleto si existen
H_CADERA = 'h_cadera'        # parámetro del esqueleto con la altura de pie (se avisa si no es FRAC_PIE·(L1 + L2))
DEFECTOS_ANTERIORES = {'RC': 18.0}   # D_* que la versión anterior (patas 80/85) creó con otro valor por defecto: si un
                                     # diseño lo tiene justo así (número suelto), se pasa al valor nuevo una sola vez
MARCA_REVISADO = '[revisado 90/95]'  # se añade al comentario del D_* al pasarlo; con la marca ya no se vuelve a tocar

# ---------------------------------------------------------------- constantes de mecanismo_d.py (mm), no son parámetros
# Si cambian en mecanismo_d.py hay que copiarlas aquí: la comparación con el JSON avisa si no coinciden.
FRAC_PIE, FRAC_ECHADO = 0.78, 0.30
Q2_MAX_SIN_CHOQUE = 147.0            # mecanismo_d.py: la tibia toca el muslo en q2 = 147,5°
LIM_Q12 = (-13.5, 86.5)              # límites en software de q1 + q2 (mecanismo_d.json -> cinematica.limites.software_q1_mas_q2);
                                     # se leen del JSON si está
E_PARED = 3.0                        # pared interior del servo de rodilla
LABIO_D = 6.6                        # labio que retiene un 684 (buje del balancín y placa 5)
CONTRALOJA_CABEZA = 9.5              # rebaje para una cabeza de ⌀8
PASO_CENTRAL_D = 6.0                 # paso del tornillo central del disco (POR VERIFICAR su cabeza)
REBAJE_CENTRAL = 1.0                 # rebaje de la manivela para la cabeza del tornillo central del disco (POR VERIFICAR)
AVELLANADO_AGUJERO = 3.4             # M3 avellanado DIN 7991 (cabeza ⌀6,3 a 90°): solo se modela el agujero
R_TORNILLOS_DISCO = 7.0              # 4 M3 en ⌀14 a 45° (dato de SmallDog: POR VERIFICAR)
SALIENTE_DISCO_PAS_D = 18.0          # saliente de la placa interior del muslo hasta la cara del disco pasivo
INSERTO = {'normal': (4.0, 'D_inserto_agujero'), 'corto': (3.0, 'D_inserto_corto_agujero'),
           'medio': (5.0, 'D_inserto_agujero'), 'largo': (6.0, 'D_inserto_agujero')}
                                     # largo del inserto M3 × L × 4,2 y su agujero (POR VERIFICAR con el vendedor)
EXTRA_INSERTO = 0.5                  # el agujero del inserto es 0,5 mm más hondo que el inserto (si cabe)
HOMBROS_ESTANDAR = (4, 5, 6, 8, 10, 12, 16, 20, 25)   # largos de hombro habituales (POR VERIFICAR con el vendedor)
REALCE_BRAZO2 = (13.0, 5.0)          # s0, r0: brazo 2 engrosado hacia dentro, en la franja del colgador
REALCE_MANIVELA = (15.0, 4.5)        # s0, r0: manivela engrosada hacia el servo, fuera del disco
REALCE_MUSLO = (48.0, 4.0)           # s0, alto: placas del muslo 4 mm más gruesas hacia dentro junto a la rodilla
COLGADOR_RAIZ = (-30.0, 10.0)        # x_r de la raíz del colgador en trapecio
PUENTE_BAJO_Z0 = 12.0                # z_r del borde de abajo del puente bajo
X_PUENTE_FIN = -14.0                 # el puente del soporte va de x_r = -(L - eje) a -14
MEDIO_ANCHO_BRAZO_TIBIA = 7.0
TIBIA_UNION = 6.0                    # largo del puente que une los brazos de la tibia con el tubo
TUBO = (10.0, 20.0, 13.0, 9.0)       # medio ancho en y, ancho arriba, ancho abajo, el tubo acaba a L2 - 9
TRAVESANO = (24.0, 24.0, -9.0, -3.0) # travesaño del muslo, por detrás: s0, distancia de s1 a la rodilla (s1 = L1 − 24), n0, n1
ENSANCHE_LARGA = (20.0, 16.0, 4.0, 5.0)   # biela larga: s0 desde B2, distancia de s1 a T (s1 = L1 − 16), rampa, medio ancho
NERVIO_LARGA = (14.0, 10.0, 1.5, 6.0)     # biela larga: s0 desde B2, distancia de s1 a T (s1 = L1 − 10), medio ancho, alto
NERVIO_CORTA = (10.0, 1.5, 3.5)           # biela corta: margen a cada ojo, medio ancho, alto
VENTANA = (2.0, 4.0)                 # ventana del conector del servo de cadera en la base: margen en x y en y

# ---------------------------------------------------------------- parámetros de usuario
# nombre (sin el prefijo D_), valor, unidades, comentario, expresión con la que se crea si existen sus referencias
PARAMETROS = [
    ('L1', 90.0, 'mm', 'muslo: eje de cadera a eje de rodilla = entre centros de la biela larga', 'L1_muslo'),
    ('L2', 95.0, 'mm', 'tibia: eje de rodilla a centro del pie', 'L2_tibia'),
    ('r_pie', 13.0, 'mm', 'radio del pie de TPU', 'r_pie'),
    ('x_cadera', 100.0, 'mm', 'eje de cadera de la pata DI: x', 'D_x / 2'),
    ('y_pata', 85.0, 'mm', 'plano medio de la pata y del servo de cadera: y', 'w_r + w_l'),
    ('z_cadera', -30.0, 'mm', 'eje de cadera: z (debajo del eje de abducción)', '-d_z'),
    ('servo_L', 45.22, 'mm', 'ST3215: largo de la carcasa', 'servo_L'),
    ('servo_W', 24.72, 'mm', 'ST3215: ancho de la carcasa', 'servo_W'),
    ('servo_H', 35.0, 'mm', 'ST3215: alto de la carcasa (a lo largo del eje)', 'servo_H'),
    ('servo_eje', 10.11, 'mm', 'ST3215: eje de salida desde el extremo de salida', 'servo_eje'),
    ('disco_D', 19.2, 'mm', 'ST3215: diámetro de los discos', 'hub_D'),
    ('cara_motriz', 20.3, 'mm', 'ST3215: cara del disco motriz desde el plano medio', 'hub_mas'),
    ('cara_pasiva', 16.95, 'mm', 'ST3215: cara del disco pasivo desde el plano medio (queda dentro de la carcasa; POR VERIFICAR)', 'hub_menos'),
    ('RC', 20.0, 'mm','radio de la manivela, de los brazos 1 y 2 del balancín doble y del balancín de la tibia (1:1)', None),
    ('phi', -11.5, 'deg', 'balancín de la tibia respecto a la tibia (brazo 2 a q1 + q2 + phi)', None),
    ('beta', 65.0, 'deg', 'brazo 1 = brazo 2 + beta (manivela del servo a q1 + q2 + phi + beta)', None),
    ('Z_K', 53.47, 'mm', 'eje del servo de rodilla sobre el de cadera = entre centros de la biela corta', None),
    ('E', 4.0, 'mm', 'espesor de placas, brazos y bielas', None),
    ('holgura', 0.5, 'mm', 'holgura entre planos', None),
    ('E_colgador', 3.0, 'mm', 'espesor del colgador (apoyo interior del eje del balancín doble)', None),
    ('E_base', 3.0, 'mm', 'espesor de la base del soporte sobre el servo de cadera', None),
    ('y_muslo_ext', 105.3, 'mm', 'plano: cara interior de la placa exterior del muslo (= cara del disco motriz de cadera)',
     'D_y_pata + D_cara_motriz'),
    ('y_colgador', 109.8, 'mm', 'plano: cara interior del colgador', 'D_y_muslo_ext + D_E + D_holgura'),
    ('y_plano1', 113.3, 'mm', 'plano 1: brazo 2 del balancín doble y brazo exterior de la tibia', 'D_y_colgador + D_E_colgador + D_holgura'),
    ('y_plano2', 117.8, 'mm', 'plano 2: biela larga, brazo 1 y manivela (cara del disco del servo de rodilla)', 'D_y_plano1 + D_E + D_holgura'),
    ('y_plano3', 122.3, 'mm', 'plano 3: biela corta', 'D_y_plano2 + D_E + D_holgura'),
    ('y_placa5', 126.8, 'mm', 'plano: cara interior de la placa exterior (placa 5)', 'D_y_plano3 + D_E + D_holgura'),
    ('rod_ext', 9.0, 'mm', 'rodamiento 684ZZ: diámetro exterior', None),
    ('rod_int', 4.0, 'mm', 'rodamiento 684ZZ: diámetro interior', None),
    ('rod_ancho', 4.0, 'mm', 'rodamiento 684ZZ: ancho', None),
    ('ajuste_asiento', 0.05, 'mm', 'asiento impreso = rod_ext + ajuste (calibrar con impresion/prueba_rodamientos.stl)', None),
    ('arandela_ext', 6.0, 'mm', 'arandela 4×6×0,5: diámetro exterior (toca solo el aro interior)', None),
    ('arandela_t', 0.5, 'mm', 'arandela 4×6×0,5: espesor', None),
    ('cabeza_D', 8.0, 'mm', 'tornillo de hombro ⌀4 (ISO 7379, rosca M3): diámetro de la cabeza (POR VERIFICAR)', None),
    ('cabeza_k', 3.0, 'mm', 'tornillo de hombro: alto de la cabeza (POR VERIFICAR)', None),
    ('rosca_hombro', 3.0, 'mm', 'tornillo de hombro: largo de la rosca M3 después de cortarla (≤ 3,0 en el colgador y en el apoyo de la '
     'manivela; POR VERIFICAR con la ficha del vendedor: Elesa da 7)', None),
    ('inserto_agujero', 4.0, 'mm', 'agujero del inserto térmico M3 (calibrar con la probeta)', None),
    ('inserto_corto_agujero', 3.9, 'mm', 'agujero del inserto térmico M3 corto (3 mm)', None),
    ('r_ojo', 6.5, 'mm', 'radio del ojo de biela', None),
    ('r_extremo', 5.5, 'mm', 'radio del extremo de brazo con inserto', None),
    ('r_buje', 7.0, 'mm', 'radio del buje del balancín doble', None),
    ('r_manivela', 11.0, 'mm', 'radio del cubo de la manivela sobre el disco', None),
    ('medio_ancho_biela', 4.0, 'mm', 'medio ancho de las bielas en los extremos', None),
    ('r_cabeza_muslo', 14.0, 'mm', 'radio de las placas del muslo en la cadera', None),
    ('r_rodilla_muslo', 8.0, 'mm', 'radio de las placas del muslo en la rodilla', None),
    ('r_rodilla_tibia', 8.0, 'mm', 'radio de los brazos de la tibia en la rodilla', None),
    ('tibia_recto', 36.0, 'mm', 'brazos de la tibia rectos hasta aquí (desde la rodilla)', None),
    ('r_colgador', 6.5, 'mm', 'radio del colgador en el eje de cadera', None),
    ('r_buje_placa5', 7.0, 'mm', 'radio de los bujes de la placa 5', None),
]
UNIDADES_NOMBRES = {'mm', 'cm', 'm', 'in', 'deg', 'rad'}

COLORES = {'soporte': '#3f9e8a', 'muslo': '#8a97a8', 'tibia': '#3d6fb3', 'balancin': '#6f5cc2', 'manivela': '#4a4a4a',
           'biela': '#d79a2b', 'pie': '#333333', 'servo': '#3a3f47', 'disco': '#b08a5a', 'acero': '#9aa3ad',
           'rodamiento': '#c8ccd0'}

# piezas físicas = piezas de mecanismo_d.json que forman un solo cuerpo
FISICAS = [
    ('soporte', 'Soporte (base, realce, pared, colgador, puente y puente bajo)', 'soporte',
     ['soporte_base', 'soporte_realce', 'soporte_pared', 'colgador', 'puente', 'puente_bajo']),
    ('placa5', 'Placa exterior (placa 5)', 'soporte', ['placa5', 'placa5_buje_S', 'placa5_buje_H']),
    ('muslo', 'Muslo (placas, realces, saliente y travesaño)', 'muslo',
     ['muslo_placa_int', 'muslo_saliente_int', 'muslo_placa_ext', 'muslo_realce_ext', 'muslo_realce_int', 'muslo_travesano']),
    ('tibia', 'Tibia (brazos con su balancín, puente y tubo)', 'tibia', ['tibia_brazo_ext', 'tibia_brazo_int', 'tibia_union', 'tibia_tubo']),
    ('balancin', 'Balancín doble', 'balancin', ['balancin_buje', 'balancin_brazo2', 'balancin_realce2', 'balancin_brazo1']),
    ('manivela', 'Manivela del servo de rodilla', 'manivela', ['manivela', 'manivela_realce']),
    ('biela_larga', 'Biela larga', 'biela', ['biela_larga', 'biela_larga_nervio']),
    ('biela_corta', 'Biela corta', 'biela', ['biela_corta', 'biela_corta_nervio']),
]
COMPRADAS = [('servo_cadera', 'Servo de cadera ST3215 (caja)', 'servo'), ('disco_cadera', 'Disco motriz del servo de cadera', 'disco'),
             ('servo_rodilla', 'Servo de rodilla ST3215 (caja, echado)', 'servo'), ('disco_rodilla', 'Disco motriz del servo de rodilla', 'disco')]


def fmt(x, d=1):
    """Número para personas: coma decimal y signo menos tipográfico."""
    return ('%.*f' % (d, x)).replace('.', ',').replace('-', '−')


def fmt_corto(x, d=2):
    """Como fmt, sin ceros de sobra: 90 -> '90', 53,47 -> '53,47', 90,5 -> '90,5'."""
    t = fmt(x, d)
    return t.rstrip('0').rstrip(',') if ',' in t else t


def e(a):
    """Dirección a un ángulo a (grados) desde la vertical hacia abajo, positivo hacia delante: (sen a, -cos a)."""
    r = math.radians(a)
    return (math.sin(r), -math.cos(r))


def suma(*ps):
    return (sum(p[0] for p in ps), sum(p[1] for p in ps))


def esc(k, p):
    return (k * p[0], k * p[1])


# ====================================================================== GEOMETRÍA (Python puro, igual que mecanismo_d.py)
def geometria(V):
    """Cotas derivadas (mm): alturas relativas al eje de cadera y pila en y, como geometria() de mecanismo_d.py."""
    g = {}
    L, W, H, EJE = V['servo_L'], V['servo_W'], V['servo_H'], V['servo_eje']
    E, HOLG, t, B, k = V['E'], V['holgura'], V['arandela_t'], V['rod_ancho'], V['cabeza_k']
    g['zr_tope'] = L - EJE                                   # cara de arriba del servo de cadera (z_r)
    g['zr_base1'] = g['zr_tope'] + V['E_base']               # cara de arriba de la base del soporte
    g['Z_K'] = V['Z_K']
    g['zs'] = (V['Z_K'] - W / 2, V['Z_K'] + W / 2)           # servo de rodilla (z_r)
    g['elev'] = g['zs'][0] - g['zr_base1']                   # realce bajo el servo de rodilla
    yp = V['y_pata']
    g['Y_SC'] = (yp - H / 2, yp + H / 2)
    g['Y_DISCO_C'] = (g['Y_SC'][1], yp + V['cara_motriz'])
    g['Y_MUSLO_I'] = (g['Y_SC'][0] - HOLG - E, g['Y_SC'][0] - HOLG)          # a una holgura de la carcasa
    g['Y_SALIENTE_I'] = (g['Y_MUSLO_I'][1], yp - V['cara_pasiva'])          # saliente hasta la cara del disco pasivo
    g['Y_MUSLO_E'] = (V['y_muslo_ext'], V['y_muslo_ext'] + E)
    g['Y_COLG'] = (V['y_colgador'], V['y_colgador'] + V['E_colgador'])
    g['Y_P1'] = (V['y_plano1'], V['y_plano1'] + E)
    g['Y_P2'] = (V['y_plano2'], V['y_plano2'] + E)
    g['Y_P3'] = (V['y_plano3'], V['y_plano3'] + E)
    g['Y_PLACA5'] = (V['y_placa5'], V['y_placa5'] + E)
    y_med = g['Y_P2'][0] - V['cara_motriz']                  # el disco motriz del servo de rodilla toca el plano 2
    g['Y_SR'] = (y_med - H / 2, y_med + H / 2)
    g['Y_DISCO_R'] = (g['Y_SR'][1], g['Y_P2'][0])
    g['Y_TIBIA_E'] = (g['Y_MUSLO_E'][1] + HOLG, g['Y_P1'][1])
    g['Y_TIBIA_I'] = (g['Y_MUSLO_I'][0] - HOLG - B, g['Y_MUSLO_I'][0] - HOLG)
    g['Y_PARED'] = (g['Y_SR'][0] - E_PARED, g['Y_SR'][0])

    def pila(y_cara, s=1):
        o = lambda a, b: (min(a, b), max(a, b))             # noqa: E731
        r1 = y_cara + s * t
        b1 = r1 + s * B
        a1 = b1 + s * t
        c1 = a1 + s * k
        return dict(resalte=o(y_cara, r1), rodamiento=o(r1, b1), arandela=o(b1, a1), cabeza=o(a1, c1), hombro=2 * t + B,
                    cara=y_cara, sentido=s)
    g['PILA_LARGA'] = pila(g['Y_P1'][1])
    g['PILA_CORTA'] = pila(g['Y_P2'][1])
    g['PILA_RODILLA_E'] = pila(g['Y_MUSLO_E'][1])
    g['PILA_RODILLA_I'] = pila(g['Y_MUSLO_I'][0], -1)
    g['Y_REALCE_B2'] = (g['Y_COLG'][0], g['Y_P1'][0])
    g['Y_REALCE_MANIVELA'] = (g['Y_SR'][1] + HOLG, g['Y_P2'][0])
    g['Y_REALCE_MUSLO_E'] = (g['Y_MUSLO_E'][0] - REALCE_MUSLO[1], g['Y_MUSLO_E'][0])
    g['Y_REALCE_MUSLO_I'] = (g['Y_MUSLO_I'][1], g['Y_MUSLO_I'][1] + REALCE_MUSLO[1])
    # apoyo exterior de la manivela: 684 en la placa 5 con la cabeza enrasada; 3 arandelas de separador
    y684 = g['Y_PLACA5'][1] - k - t - B
    g['PILA_MANIVELA'] = dict(cubo=(g['Y_P2'][1], y684 - t), resalte=(y684 - t, y684), rodamiento=(y684, y684 + B),
                              arandela=(y684 + B, y684 + B + t), cabeza=(g['Y_PLACA5'][1] - k, g['Y_PLACA5'][1]),
                              hombro=y684 + B + t - g['Y_P2'][1], labio=(y684 - t, y684), cara=g['Y_P2'][1], sentido=1)
    # eje fijo del balancín doble: colgador -> arandela -> 684 -> 2 arandelas -> 684 -> arandela -> placa 5 -> cabeza
    y = g['Y_COLG'][1]
    b1 = (y + t, y + t + B)
    sep = (b1[1], b1[1] + 2 * t)
    b2 = (sep[1], sep[1] + B)
    res5 = (b2[1], b2[1] + t)
    necesario = (g['Y_PLACA5'][1] - k) - y
    hombro = min([h for h in HOMBROS_ESTANDAR if h >= necesario] or [max(HOMBROS_ESTANDAR)])
    cab0 = y + hombro
    g['PILA_EJE_H'] = dict(resalte_colgador=(y, b1[0]), rodamiento_1=b1, separador=sep, rodamiento_2=b2, resalte_placa5=res5,
                           taladro_placa5=(res5[1], cab0 - t), arandela=(cab0 - t, cab0), cabeza=(cab0, cab0 + k),
                           hombro=hombro, hombro_enrasado=necesario, cara=y, sentido=1)
    g['Y_BUJE'] = (b1[0], min(b2[1], g['Y_P2'][1]))
    g['Y_BUJE_H5'] = (res5[1], g['Y_PLACA5'][0])
    g['Y_BUJE_S5'] = (g['PILA_MANIVELA']['labio'][0], g['Y_PLACA5'][0])
    g['ANCHO'] = max(g['Y_PLACA5'][1], cab0 + k)
    return g


def validar(V, g):
    """Mensaje de error si los parámetros no dejan construir el mecanismo (o None)."""
    if g['elev'] < -1e-6:
        return ('D_Z_K = %s mm es demasiado chico: el servo de rodilla se mete en la base del soporte (mínimo %s mm).'
                % (fmt(V['Z_K'], 2), fmt(g['zr_base1'] + V['servo_W'] / 2, 2)))
    for a, b, txt in ((g['Y_MUSLO_E'][1], g['Y_COLG'][0], 'placa exterior del muslo y colgador'),
                      (g['Y_COLG'][1], g['Y_P1'][0], 'colgador y plano 1'), (g['Y_P1'][1], g['Y_P2'][0], 'plano 1 y plano 2'),
                      (g['Y_P2'][1], g['Y_P3'][0], 'plano 2 y plano 3'), (g['Y_P3'][1], g['Y_PLACA5'][0], 'plano 3 y placa 5')):
        if b < a - 1e-6:
            return 'Los planos se solapan (%s): revisa D_y_* y D_E.' % txt
    for n in ('L1', 'L2', 'RC', 'E', 'rod_ext', 'rod_int', 'rod_ancho', 'r_ojo', 'Z_K'):
        if V[n] <= 0:
            return 'D_%s debe ser positivo.' % n
    if V['rod_ext'] + V['ajuste_asiento'] >= 2 * V['r_ojo']:
        return 'El asiento del rodamiento no cabe en el ojo de biela (D_r_ojo).'
    return None


def piezas_locales(V, g):
    """Piezas de la pata DI con el mismo formato que mecanismo_d.json -> piezas (las impresas, los servos, sus discos y
    el pie). Coordenadas: las del grupo 'fijo' en (x_r, z_r) relativas al eje de cadera; las móviles en (s, n) de su marco."""
    E, RC, L1, L2 = V['E'], V['RC'], V['L1'], V['L2']
    L, W, EJE = V['servo_L'], V['servo_W'], V['servo_eje']
    ZK = V['Z_K']
    zt, zb = g['zr_tope'], g['zr_base1']
    zs0, zs1 = g['zs']
    xs_sr = (-(L - EJE), EJE)
    xs_base = (-(L - EJE), W / 2)
    x_puente = (-(L - EJE), X_PUENTE_FIN)
    b, f = math.radians(V['beta']), math.radians(V['phi'])
    B1L = (RC * math.cos(b), RC * math.sin(b))
    TL = (RC * math.cos(f), RC * math.sin(f))
    PL, PC, PM, PH = g['PILA_LARGA'], g['PILA_CORTA'], g['PILA_MANIVELA'], g['PILA_EJE_H']
    PRE, PRI = g['PILA_RODILLA_E'], g['PILA_RODILLA_I']
    D_asiento = V['rod_ext'] + V['ajuste_asiento']
    ma = V['medio_ancho_biela']
    yp = V['y_pata']

    def ins(c, cara, tipo='largo', disponible=None):
        """Como ins() de mecanismo_d.py: agujero de largo + EXTRA_INSERTO, acortado si la pieza solo tiene 'disponible' mm
        (deja 0,5 de fondo si cabe, nunca menos que el inserto)."""
        largo, par = INSERTO[tipo]
        prof = largo + EXTRA_INSERTO
        if disponible is not None:
            prof = min(disponible, max(largo, min(prof, disponible - 0.5)))
        return dict(centro=[c[0], c[1]], rosca='M3', agujero_D=V[par[2:]], largo=largo, cara_y=cara, profundidad=prof)

    def asiento(c, y0, y1, fn):
        return dict(centro=[c[0], c[1]], D=D_asiento, y0=y0, y1=y1, funcion=fn + ' (684ZZ a presión)')

    def m3(k):
        a = math.radians(45 + 90 * k)
        return [R_TORNILLOS_DISCO * math.cos(a), R_TORNILLOS_DISCO * math.sin(a)]

    def pz(id_, nombre, grupo, y, partes, tipo='impresa', material='PETG', clase=None, agujeros=(), insertos=()):
        return dict(id=id_, nombre=nombre, grupo=grupo, clase=clase or grupo, tipo=tipo, material=material, y=(y[0], y[1]),
                    partes=partes, agujeros=list(agujeros), insertos=list(insertos))
    C = lambda *cs: dict(circulos=[list(c) for c in cs])        # noqa: E731
    P = []
    # ---------------------------------------------------------------- fijas (giran con la abducción)
    P.append(pz('servo_cadera', 'Servo de cadera ST3215', 'fijo', g['Y_SC'], [dict(rects=[[-W / 2, W / 2, -EJE, L - EJE]])],
                'comprada', 'servo', 'servo'))
    P.append(pz('disco_cadera', 'Disco motriz del servo de cadera', 'fijo', g['Y_DISCO_C'], [C((0, 0, V['disco_D'] / 2))],
                'comprada', 'aluminio', 'disco'))
    P.append(pz('servo_rodilla', 'Servo de rodilla ST3215 (echado)', 'fijo', g['Y_SR'], [dict(rects=[[xs_sr[0], xs_sr[1], zs0, zs1]])],
                'comprada', 'servo', 'servo'))
    P.append(pz('disco_rodilla', 'Disco motriz del servo de rodilla', 'fijo', g['Y_DISCO_R'], [C((0, ZK, V['disco_D'] / 2))],
                'comprada', 'aluminio', 'disco'))
    P.append(pz('soporte_base', 'Soporte · base sobre el servo de cadera', 'fijo', (g['Y_SC'][0], g['Y_SR'][1]),
                [dict(rects=[[xs_base[0], xs_base[1], zt, zb]])], clase='soporte',
                agujeros=[dict(tipo='ventana', funcion='paso del conector del servo de cadera (POR VERIFICAR su posición): atraviesa la base, '
                                                       'el realce y el pie de la pared hasta el servo de rodilla',
                               x_r=[-W / 2 + VENTANA[0], W / 2 - VENTANA[0]], y=[g['Y_SC'][0] + VENTANA[1], g['Y_SC'][1] - VENTANA[1]],
                               z_r=[zt - V['holgura'], zs0])]))
    if g['elev'] > 1e-6:
        P.append(pz('soporte_realce', 'Soporte · realce bajo el servo de rodilla', 'fijo', g['Y_SR'],
                    [dict(rects=[[xs_sr[0], xs_sr[1], zb, zb + g['elev']]])], clase='soporte'))
    P.append(pz('soporte_pared', 'Soporte · pared interior del servo de rodilla', 'fijo', g['Y_PARED'],
                [dict(rects=[[xs_sr[0], xs_sr[1], zb, ZK]])], clase='soporte'))
    P.append(pz('colgador', 'Soporte · colgador', 'fijo', g['Y_COLG'],
                [dict(circulos=[[0, 0, V['r_colgador']]], rects=[[COLGADOR_RAIZ[0], COLGADOR_RAIZ[1], zt - 1.0, zb]])], clase='soporte',
                insertos=[ins((0, 0), g['Y_COLG'][1], 'corto', disponible=V['E_colgador'])]))
    tornillos_placa = [(-30.0, zb + 4.0), (-19.0, zb + 4.0), (-24.5, ZK + 7.0)]
    tornillo_bajo = (-19.0, PUENTE_BAJO_Z0 + 12.0)
    P.append(pz('puente', 'Soporte · puente hasta la placa exterior', 'fijo', (g['Y_SR'][1], g['Y_PLACA5'][0]),
                [dict(rects=[[x_puente[0], x_puente[1], zt, zs1]])], clase='soporte',
                insertos=[ins(c, g['Y_PLACA5'][0], 'normal') for c in tornillos_placa]))
    P.append(pz('puente_bajo', 'Soporte · puente bajo', 'fijo', (g['Y_COLG'][0], g['Y_PLACA5'][0]),
                [dict(rects=[[x_puente[0], x_puente[1], PUENTE_BAJO_Z0, zb]])], clase='soporte',
                insertos=[ins(tornillo_bajo, g['Y_PLACA5'][0], 'normal')]))
    rb5 = V['r_buje_placa5']
    P.append(pz('placa5', 'Placa exterior (placa 5)', 'fijo', g['Y_PLACA5'],
                [dict(circulos=[[0, ZK, rb5 + 0.5], [0, 0, rb5 + 0.5]], rects=[[x_puente[0], x_puente[1], zt, zs1]])], clase='soporte',
                agujeros=[dict(centro=[0, 0], D=V['rod_int'], y0=PH['taladro_placa5'][0], y1=PH['taladro_placa5'][1],
                               funcion='hombro del eje fijo del balancín doble (ajustado)'),
                          dict(centro=[0, 0], D=CONTRALOJA_CABEZA, y0=PH['arandela'][0], y1=g['ANCHO'], funcion='rebaje de la cabeza del eje'),
                          asiento((0, ZK), PM['rodamiento'][0], PM['rodamiento'][1], 'apoyo exterior de la manivela'),
                          dict(centro=[0, ZK], D=LABIO_D, y0=PM['labio'][0], y1=PM['labio'][1], funcion='labio interior que retiene el 684'),
                          dict(centro=[0, ZK], D=CONTRALOJA_CABEZA, y0=PM['arandela'][0], y1=PM['cabeza'][1],
                               funcion='rebaje de la cabeza del tornillo del apoyo')]
                + [dict(centro=list(c), D=AVELLANADO_AGUJERO, funcion='M3 avellanado al puente') for c in tornillos_placa + [tornillo_bajo]]))
    P.append(pz('placa5_buje_S', 'Placa 5 · buje del apoyo de la manivela', 'fijo', g['Y_BUJE_S5'], [C((0, ZK, rb5))], clase='soporte'))
    P.append(pz('placa5_buje_H', 'Placa 5 · buje del eje del balancín doble', 'fijo', g['Y_BUJE_H5'], [C((0, 0, rb5))], clase='soporte'))
    # ---------------------------------------------------------------- muslo (origen cadera, ángulo q1)
    for lado, y, cara in (('int', g['Y_MUSLO_I'], g['Y_MUSLO_I'][0]), ('ext', g['Y_MUSLO_E'], g['Y_MUSLO_E'][1])):
        P.append(pz('muslo_placa_' + lado, 'Muslo · placa ' + ('interior' if lado == 'int' else 'exterior'), 'muslo', y,
                    [C((0, 0, V['r_cabeza_muslo']), (L1, 0, V['r_rodilla_muslo']))],
                    agujeros=[dict(centro=[0, 0], D=PASO_CENTRAL_D, funcion='paso del tornillo central del disco (POR VERIFICAR su cabeza)')]
                    + [dict(centro=m3(k), D=AVELLANADO_AGUJERO, funcion='M3 avellanado al disco ' + ('pasivo' if lado == 'int' else 'motriz'))
                       for k in range(4)],
                    insertos=[ins((L1, 0), cara, 'largo')]))
    P.append(pz('muslo_saliente_int', 'Muslo · saliente de la placa interior sobre el disco pasivo', 'muslo', g['Y_SALIENTE_I'],
                [C((0, 0, SALIENTE_DISCO_PAS_D / 2))],
                agujeros=[dict(centro=[0, 0], D=PASO_CENTRAL_D, funcion='paso del tornillo central del disco pasivo (POR VERIFICAR su cabeza)')]
                + [dict(centro=m3(k), D=AVELLANADO_AGUJERO, funcion='M3 avellanado al disco pasivo (sigue de la placa)') for k in range(4)]))
    for lado, y in (('ext', g['Y_REALCE_MUSLO_E']), ('int', g['Y_REALCE_MUSLO_I'])):
        P.append(pz('muslo_realce_' + lado, 'Muslo · realce junto a la rodilla', 'muslo', y,
                    [C((REALCE_MUSLO[0], 0, V['r_rodilla_muslo']), (L1, 0, V['r_rodilla_muslo']))]))
    P.append(pz('muslo_travesano', 'Muslo · travesaño trasero', 'muslo', (g['Y_MUSLO_I'][1], g['Y_MUSLO_E'][0]),
                [dict(rects=[[TRAVESANO[0], L1 - TRAVESANO[1], TRAVESANO[2], TRAVESANO[3]]])]))
    # ---------------------------------------------------------------- tibia (origen rodilla, ángulo q1 + q2)
    tr, mt = V['tibia_recto'], MEDIO_ANCHO_BRAZO_TIBIA
    P.append(pz('tibia_brazo_ext', 'Tibia · brazo exterior con su balancín', 'tibia', g['Y_TIBIA_E'],
                [dict(circulos=[[0, 0, V['r_rodilla_tibia']], [TL[0], TL[1], V['r_extremo']]], rects=[[0, tr, -mt, mt]])],
                agujeros=[asiento((0, 0), PRE['rodamiento'][0], PRE['rodamiento'][1], 'rodilla'),
                          dict(centro=[0, 0], D=CONTRALOJA_CABEZA, y0=PRE['arandela'][0], y1=PRE['cabeza'][1], funcion='rebaje de la cabeza (enrasada)')],
                insertos=[ins(TL, g['Y_TIBIA_E'][1], 'largo')]))
    P.append(pz('tibia_brazo_int', 'Tibia · brazo interior', 'tibia', g['Y_TIBIA_I'],
                [dict(circulos=[[0, 0, V['r_rodilla_tibia']]], rects=[[0, tr, -mt, mt]])],
                agujeros=[asiento((0, 0), PRI['rodamiento'][0], PRI['rodamiento'][1], 'rodilla')]))
    P.append(pz('tibia_union', 'Tibia · puente entre brazos y tubo', 'tibia', (g['Y_TIBIA_I'][0], g['Y_TIBIA_E'][1]),
                [dict(rects=[[tr, tr + TIBIA_UNION, -TUBO[1] / 2, TUBO[1] / 2]])]))
    P.append(pz('tibia_tubo', 'Tibia · tubo', 'tibia', (yp - TUBO[0], yp + TUBO[0]),
                [dict(poligono=[[tr, -TUBO[1] / 2], [L2 - TUBO[3], -TUBO[2] / 2], [L2 - TUBO[3], TUBO[2] / 2], [tr, TUBO[1] / 2]])]))
    P.append(pz('pie', 'Pie de TPU ⌀26', 'tibia', (yp - V['r_pie'], yp + V['r_pie']), [C((L2, 0, V['r_pie']))], material='TPU', clase='pie'))
    # ---------------------------------------------------------------- balancín doble (origen cadera, ángulo θ del brazo 2)
    rbj, rex = V['r_buje'], V['r_extremo']
    P.append(pz('balancin_buje', 'Balancín doble · buje', 'balancin', g['Y_BUJE'], [C((0, 0, rbj))],
                agujeros=[asiento((0, 0), PH['rodamiento_1'][0], PH['rodamiento_1'][1], 'eje del balancín doble'),
                          dict(centro=[0, 0], D=LABIO_D, y0=PH['separador'][0], y1=PH['separador'][1], funcion='labio entre rodamientos'),
                          asiento((0, 0), PH['rodamiento_2'][0], g['Y_BUJE'][1], 'eje del balancín doble')]))
    P.append(pz('balancin_brazo2', 'Balancín doble · plano 1: brazo 2 y alma', 'balancin', g['Y_P1'],
                [C((0, 0, rbj), (RC, 0, rex), (B1L[0], B1L[1], rex))], insertos=[ins((RC, 0), g['Y_P1'][1], 'largo')]))
    P.append(pz('balancin_realce2', 'Balancín doble · realce del brazo 2', 'balancin', g['Y_REALCE_B2'],
                [C((REALCE_BRAZO2[0], 0, REALCE_BRAZO2[1]), (RC, 0, rex))]))
    P.append(pz('balancin_brazo1', 'Balancín doble · brazo 1', 'balancin', (g['Y_P1'][1], g['Y_P2'][1]),
                [C((0, 0, rbj), (B1L[0], B1L[1], rex))], insertos=[ins(B1L, g['Y_P2'][1], 'largo')]))
    # ---------------------------------------------------------------- manivela (origen eje del servo, ángulo θ1)
    P.append(pz('manivela', 'Manivela del servo de rodilla', 'manivela', g['Y_P2'], [C((0, 0, V['r_manivela']), (RC, 0, rex))],
                agujeros=[dict(centro=m3(k), D=AVELLANADO_AGUJERO, funcion='M3 avellanado al disco motriz') for k in range(4)]
                + [dict(centro=[0, 0], D=PASO_CENTRAL_D, y0=g['Y_P2'][0], y1=g['Y_P2'][0] + REBAJE_CENTRAL,
                        funcion='rebaje para la cabeza del tornillo central del disco (POR VERIFICAR)')],
                insertos=[ins((RC, 0), g['Y_P2'][1], 'medio'), ins((0, 0), g['Y_P2'][1], 'corto', disponible=E - REBAJE_CENTRAL)]))
    P.append(pz('manivela_realce', 'Manivela · realce del brazo', 'manivela', g['Y_REALCE_MANIVELA'],
                [C((REALCE_MANIVELA[0], 0, REALCE_MANIVELA[1]), (RC, 0, rex))]))
    # ---------------------------------------------------------------- bielas
    B = V['rod_ancho']

    def ojo(s, y):
        return asiento((s, 0), y, y + B, 'ojo de biela')

    def rebajes(Lb, y):
        if B >= E - 1e-9:
            return []                                  # el rodamiento llena la biela: sin rebaje
        return [dict(centro=[s, 0], D=CONTRALOJA_CABEZA, y0=y[0] + B, y1=y[1], funcion='rebaje cara exterior') for s in (0.0, Lb)]
    s0, d1, rampa, mae = ENSANCHE_LARGA
    s1 = L1 - d1
    ensanche = [[s0 - rampa, -ma], [s0, -mae], [s1, -mae], [s1 + rampa, -ma], [s1 + rampa, ma], [s1, mae], [s0, mae], [s0 - rampa, ma]]
    P.append(pz('biela_larga', 'Biela larga', 'biela_larga', g['Y_P2'],
                [C((0, 0, V['r_ojo'])), C((L1, 0, V['r_ojo'])), dict(rects=[[0, L1, -ma, ma]]), dict(poligono=ensanche)], clase='biela',
                agujeros=[ojo(0, g['Y_P2'][0]), ojo(L1, g['Y_P2'][0])] + rebajes(L1, g['Y_P2'])))
    n0, dn1, nma, nalto = NERVIO_LARGA
    n1 = L1 - dn1
    P.append(pz('biela_larga_nervio', 'Biela larga · nervio', 'biela_larga', (g['Y_P2'][1], g['Y_P2'][1] + nalto),
                [dict(rects=[[n0, n1, -nma, nma]])], clase='biela'))
    P.append(pz('biela_corta', 'Biela corta', 'biela_corta', g['Y_P3'],
                [C((0, 0, V['r_ojo'])), C((ZK, 0, V['r_ojo'])), dict(rects=[[0, ZK, -ma, ma]])], clase='biela',
                agujeros=[ojo(0, g['Y_P3'][0]), ojo(ZK, g['Y_P3'][0])] + rebajes(ZK, g['Y_P3'])))
    mg, cma, calto = NERVIO_CORTA
    P.append(pz('biela_corta_nervio', 'Biela corta · nervio', 'biela_corta', (g['Y_P3'][1], g['Y_P3'][1] + calto),
                [dict(rects=[[mg, ZK - mg, -cma, cma]])], clase='biela'))
    return P


# ====================================================================== POSE Y CINEMÁTICA
def interpretar_pose(texto):
    """'recta', 'de_pie', 'echado' o 'q1; q2' en grados (también 'q1, q2' con punto decimal)."""
    if isinstance(texto, (tuple, list)):
        return (float(texto[0]), float(texto[1]))
    t = str(texto or '').strip().lower().replace('−', '-').replace(' ', '').replace('(', '').replace(')', '')
    if t in ('', 'recta', 'cero'):
        return 'recta'
    if t in ('de_pie', 'depie', 'de-pie', 'pie', 'parado'):
        return 'de_pie'
    if t in ('echado', 'echada', 'sentado'):
        return 'echado'
    if ';' in t:
        partes = [p.replace(',', '.') for p in t.split(';')]
    else:
        partes = t.split(',')
    if len(partes) == 2:
        return (float(partes[0]), float(partes[1]))
    raise ValueError('Pose no reconocida: «%s». Escribe recta, de_pie, echado o «q1; q2» en grados.' % texto)


def angulos_pose(V, pose):
    """(q1, q2, descripción) en grados. q1: muslo desde la vertical hacia abajo, positivo hacia delante; q2: rodilla."""
    pose = interpretar_pose(pose)
    if pose == 'recta':
        return 0.0, 0.0, 'recta (q1 = q2 = 0, referencia de CAD)'
    if isinstance(pose, tuple):
        return pose[0], pose[1], 'manual'
    L1, L2 = V['L1'], V['L2']
    frac = FRAC_PIE if pose == 'de_pie' else FRAC_ECHADO
    h = frac * (L1 + L2)
    c2 = (h * h - L1 * L1 - L2 * L2) / (2 * L1 * L2)
    q2 = math.acos(max(-1.0, min(1.0, c2)))
    q1 = -math.atan2(L2 * math.sin(q2), L1 + L2 * math.cos(q2))       # pie bajo la cadera, rodilla hacia atrás
    texto = 'de pie (pie a %s mm bajo la cadera)' if pose == 'de_pie' else 'echado (pie a %s mm bajo la cadera)'
    return math.degrees(q1), math.degrees(q2), texto % fmt(h)


def puntos_pose(V, q1, q2):
    """Puntos del mecanismo en (x, z) del robot, mm. Ángulos en grados."""
    H = (V['x_cadera'], V['z_cadera'])
    S = (H[0], H[1] + V['Z_K'])
    th = q1 + q2 + V['phi']
    th1 = th + V['beta']
    RC = V['RC']
    K = suma(H, esc(V['L1'], e(q1)))
    return dict(H=H, S=S, K=K, B2=suma(H, esc(RC, e(th))), T=suma(K, esc(RC, e(th))), B1=suma(H, esc(RC, e(th1))),
                M=suma(S, esc(RC, e(th1))), pie=suma(K, esc(V['L2'], e(q1 + q2))), theta=th, theta1=th1)


def marcos_pose(pts, q1, q2):
    """Marco (origen, ángulo en grados) de cada grupo; 'fijo' = (eje de cadera, None)."""
    return {'fijo': (pts['H'], None), 'muslo': (pts['H'], q1), 'tibia': (pts['K'], q1 + q2), 'balancin': (pts['H'], pts['theta']),
            'manivela': (pts['S'], pts['theta1']), 'biela_larga': (pts['B2'], q1), 'biela_corta': (pts['B1'], 180.0)}


def a_mundo(p, marco):
    """Punto local -> (x, z) del robot. Fijo: (x_r, z_r) + cadera. Móvil: origen + s·e(a) + n·p(a), p(a) = (cos a, sen a)."""
    o, a = marco
    if a is None:
        return (o[0] + p[0], o[1] + p[1])
    r = math.radians(a)
    c, s = math.cos(r), math.sin(r)
    return (o[0] + p[0] * s + p[1] * c, o[1] - p[0] * c + p[1] * s)


def losa_mundo(pz, marco):
    """Losa (y0, y1) con sus lazos: cada parte convexa es una lista de círculos (x, z, r) del robot (r = 0: punto)."""
    lazos = []
    for parte in pz['partes']:
        el = []
        for c in parte.get('circulos') or []:
            x, z = a_mundo(c, marco)
            el.append((x, z, float(c[2])))
        for s0, s1, n0, n1 in parte.get('rects') or []:
            for p in ((s0, n0), (s1, n0), (s1, n1), (s0, n1)):
                x, z = a_mundo(p, marco)
                el.append((x, z, 0.0))
        for p in parte.get('poligono') or []:
            x, z = a_mundo(p, marco)
            el.append((x, z, 0.0))
        lazos.append(el)
    return dict(id=pz['id'], y0=pz['y'][0], y1=pz['y'][1], lazos=lazos)


def agujeros_mundo(pz, marco):
    """Agujeros e insertos de una pieza como herramientas de corte: círculo o rectángulo (x, z) con su franja y0..y1."""
    out = []
    for a in pz['agujeros']:
        if a.get('tipo') == 'ventana':
            (x0, x1), (z0, z1) = a['x_r'], a['z_r']
            esq = [a_mundo(p, marco) for p in ((x0, z0), (x1, z0), (x1, z1), (x0, z1))]
            out.append(dict(tipo='rect', puntos=esq, y0=a['y'][0], y1=a['y'][1], funcion=a['funcion']))
        else:
            out.append(dict(tipo='circulo', centro=a_mundo(a['centro'], marco), r=a['D'] / 2.0,
                            y0=a.get('y0', pz['y'][0]), y1=a.get('y1', pz['y'][1]), funcion=a['funcion']))
    for i in pz['insertos']:
        prof = i.get('profundidad', i['largo'] + EXTRA_INSERTO)
        cara = i['cara_y']
        if abs(cara - pz['y'][1]) <= abs(cara - pz['y'][0]):
            y0, y1 = cara - prof, cara                     # la pieza queda hacia -y de la cara
        else:
            y0, y1 = cara, cara + prof
        out.append(dict(tipo='circulo', centro=a_mundo(i['centro'], marco), r=i['agujero_D'] / 2.0, y0=y0, y1=y1,
                        funcion='inserto M3 de %s mm' % fmt(i['largo'], 0)))
    return out


def tornilleria(V, g, pts):
    """Rodamientos, arandelas y tornillos de hombro: (tipo, nombre, punto (x, z), capas [(r_ext, r_int, y0, y1)])."""
    t, k = V['arandela_t'], V['cabeza_k']
    rr, ri, ra, rc = V['rod_ext'] / 2, V['rod_int'] / 2, V['arandela_ext'] / 2, V['cabeza_D'] / 2
    PL, PC, PM, PH = g['PILA_LARGA'], g['PILA_CORTA'], g['PILA_MANIVELA'], g['PILA_EJE_H']
    PRE, PRI = g['PILA_RODILLA_E'], g['PILA_RODILLA_I']
    out = []
    for nom, p, y in (('rodilla, lado exterior', 'K', PRE['rodamiento']), ('rodilla, lado interior', 'K', PRI['rodamiento']),
                      ('eje del balancín n.º 1', 'H', PH['rodamiento_1']), ('eje del balancín n.º 2', 'H', PH['rodamiento_2']),
                      ('apoyo de la manivela', 'S', PM['rodamiento']), ('B2', 'B2', PL['rodamiento']), ('T', 'T', PL['rodamiento']),
                      ('B1', 'B1', PC['rodamiento']), ('M', 'M', PC['rodamiento'])):
        out.append(('rodamiento', 'Rodamiento 684ZZ · ' + nom, pts[p], [(rr, ri, y[0], y[1])]))
    arandelas = []
    for p, pila in (('B2', PL), ('T', PL), ('B1', PC), ('M', PC), ('K', PRE), ('K', PRI)):
        nom = 'rodilla ' + ('exterior' if pila is PRE else 'interior') if p == 'K' else p
        arandelas += [(nom, p, pila['resalte']), (nom, p, pila['arandela'])]
    arandelas += [('eje del balancín', 'H', PH[c]) for c in ('resalte_colgador', 'separador', 'resalte_placa5', 'arandela')]
    arandelas += [('apoyo de la manivela', 'S', PM[c]) for c in ('cubo', 'resalte', 'arandela')]
    n = 0
    for nom, p, (y0, y1) in arandelas:
        cuantas = max(1, int(round((y1 - y0) / t)))
        for j in range(cuantas):
            n += 1
            out.append(('arandela', 'Arandela 4×6×0,5 n.º %d · %s' % (n, nom), pts[p], [(ra, ri, y0 + j * t, y0 + (j + 1) * t)]))
    rosca = V['rosca_hombro']
    for nom, p, pila in (('B2', 'B2', PL), ('T', 'T', PL), ('B1', 'B1', PC), ('M', 'M', PC), ('rodilla exterior', 'K', PRE),
                         ('rodilla interior', 'K', PRI), ('apoyo de la manivela', 'S', PM), ('eje del balancín', 'H', PH)):
        cara, s, cab = pila['cara'], pila['sentido'], pila['cabeza']
        if s > 0:
            hombro, rosc = (cara, cab[0]), (cara - rosca, cara)
        else:
            hombro, rosc = (cab[1], cara), (cara, cara + rosca)
        largo = hombro[1] - hombro[0]
        out.append(('tornillo', 'Tornillo de hombro ⌀4×%s · %s' % (('%.1f' % largo).rstrip('0').rstrip('.').replace('.', ','), nom), pts[p],
                    [(rc, 0.0, cab[0], cab[1]), (ri, 0.0, hombro[0], hombro[1]), (1.5, 0.0, rosc[0], rosc[1])]))
    return out


def casco(elems, n=2880):
    """Contorno convexo de círculos (x, z, r) (r = 0: punto) en el plano (x, z). Devuelve [('circulo', centro, r)] o una
    lista de tramos ('arco', p0, pm, p1) y ('linea', p0, p1) en sentido antihorario, cada uno empezando donde acaba el
    anterior. El orden de los elementos sale de muestrear la función soporte; los puntos de tangencia son exactos."""
    E = []
    for x, z, r in elems:
        for k, (x2, z2, r2) in enumerate(E):
            if abs(x - x2) < 1e-9 and abs(z - z2) < 1e-9:
                E[k] = (x2, z2, max(r, r2))
                break
        else:
            E.append((float(x), float(z), float(r)))
    if len(E) == 1:
        return [('circulo', (E[0][0], E[0][1]), E[0][2])]
    paso = 2 * math.pi / n
    sec = []
    for k in range(n):
        a = 0.0123 + k * paso
        c, s = math.cos(a), math.sin(a)
        mejor, im = None, -1
        for i, (x, z, r) in enumerate(E):
            h = x * c + z * s + r
            if mejor is None or h > mejor + 1e-12:
                mejor, im = h, i
        if not sec or sec[-1][0] != im:
            sec.append((im, a))
    if len(sec) > 1 and sec[0][0] == sec[-1][0]:
        sec.pop(0)
    if len(sec) == 1:
        x, z, r = E[sec[0][0]]
        return [('circulo', (x, z), r)]
    m = len(sec)
    alfa = []
    for k in range(m):
        i, j = sec[k][0], sec[(k + 1) % m][0]
        a_aprox = sec[(k + 1) % m][1] - paso / 2
        (xi, zi, ri), (xj, zj, rj) = E[i], E[j]
        dx, dz = xi - xj, zi - zj
        D = math.hypot(dx, dz)
        d = math.atan2(dz, dx)
        w = math.acos(max(-1.0, min(1.0, (rj - ri) / D)))
        alfa.append(min((d + w, d - w), key=lambda c: abs((c - a_aprox + math.pi) % (2 * math.pi) - math.pi)))
    tramos = []
    for k in range(m):
        x, z, r = E[sec[k][0]]
        a0, a1 = alfa[k - 1], alfa[k]
        if r > 0:
            barrido = (a1 - a0) % (2 * math.pi)
            if barrido > 2e-3:
                am = a0 + barrido / 2
                tramos.append(('arco', (x + r * math.cos(a0), z + r * math.sin(a0)), (x + r * math.cos(am), z + r * math.sin(am)),
                               (x + r * math.cos(a1), z + r * math.sin(a1))))
        xj, zj, rj = E[sec[(k + 1) % m][0]]
        tramos.append(('linea', (x + r * math.cos(a1), z + r * math.sin(a1)), (xj + rj * math.cos(a1), zj + rj * math.sin(a1))))
    # quita líneas degeneradas (puntos de tangencia que coinciden)
    return [t for t in tramos if t[0] != 'linea' or math.hypot(t[2][0] - t[1][0], t[2][1] - t[1][1]) > 1e-3]


def modelo(V, pose):
    """Todo lo que se dibuja, en coordenadas del robot: piezas físicas (losas y agujeros), compradas y tornillería."""
    g = geometria(V)
    q1, q2, desc = angulos_pose(V, pose)
    pts = puntos_pose(V, q1, q2)
    mc = marcos_pose(pts, q1, q2)
    loc = {p['id']: p for p in piezas_locales(V, g)}
    fisicas = []
    for id_, nombre, clase, ids in FISICAS:
        ids = [i for i in ids if i in loc]
        if id_ == 'biela_larga':
            nombre = 'Biela larga (%s)' % fmt(V['L1'], 2).rstrip('0').rstrip(',')
        elif id_ == 'biela_corta':
            nombre = 'Biela corta (%s)' % fmt(V['Z_K'], 2).rstrip('0').rstrip(',')
        losas, aguj = [], []
        for i in ids:
            m = mc[loc[i]['grupo']]
            losas.append(losa_mundo(loc[i], m))
            aguj += agujeros_mundo(loc[i], m)
        fisicas.append(dict(id=id_, nombre=nombre, clase=clase, losas=losas, agujeros=aguj))
    compradas = [dict(id=i, nombre=n, clase=c, losas=[losa_mundo(loc[i], mc[loc[i]['grupo']])], agujeros=[]) for i, n, c in COMPRADAS]
    pie = loc['pie']
    return dict(g=g, q1=q1, q2=q2, desc=desc, pts=pts, fisicas=fisicas, compradas=compradas,
                pie=dict(centro=pts['pie'], r=pie['partes'][0]['circulos'][0][2], y=0.5 * (pie['y'][0] + pie['y'][1])),
                tornilleria=tornilleria(V, g, pts), roscas_max=roscas_max(loc))


def roscas_max(loc):
    """Rosca máxima de cada tornillo de hombro = hondo del agujero del inserto donde rosca (como mecanismo_d.py)."""
    donde = (('B2', 'balancin_brazo2', 0), ('T', 'tibia_brazo_ext', 0), ('B1', 'balancin_brazo1', 0), ('M', 'manivela', 0),
             ('rodilla exterior', 'muslo_placa_ext', 0), ('rodilla interior', 'muslo_placa_int', 0),
             ('apoyo de la manivela', 'manivela', 1), ('eje del balancín', 'colgador', 0))
    return [(nom, loc[pid]['insertos'][k]['profundidad']) for nom, pid, k in donde]


# ====================================================================== COMPARACIÓN CON mecanismo_d.json
def buscar_json():
    """Ruta de mecanismo_d.json: RUTA_JSON, ../../mecanismo_d.json (el script dentro del repositorio) o la primera de
    RUTAS_JSON_CONOCIDAS que exista. None si no está."""
    cand = [RUTA_JSON] if RUTA_JSON else []
    try:
        aqui = os.path.dirname(os.path.abspath(__file__))
        cand.append(os.path.normpath(os.path.join(aqui, '..', '..', 'mecanismo_d.json')))
    except NameError:
        pass
    cand += list(RUTAS_JSON_CONOCIDAS)
    for r in cand:
        if r and os.path.isfile(r):
            return r
    return None


def leer_json():
    """(ruta, J, error): J es el contenido de mecanismo_d.json o None (sin JSON o ilegible; error dice por qué)."""
    ruta = buscar_json()
    if not ruta:
        return None, None, None
    try:
        with open(ruta, encoding='utf-8') as fj:
            return ruta, json.load(fj), None
    except Exception as ex:
        return ruta, None, str(ex)


def valores_defecto():
    return {nombre: valor for nombre, valor, _, _, _ in PARAMETROS}


# parámetro de este script -> dónde está en mecanismo_d.json (los y_* de la pila se comprueban con las franjas de las piezas)
EN_JSON = {'L1': ('parametros', 'L1'), 'L2': ('parametros', 'L2'), 'r_pie': ('parametros', 'r_pie'),
           'x_cadera': ('ejes', 'cadera', 'x'), 'z_cadera': ('ejes', 'cadera', 'z'),
           'servo_L': ('parametros', 'servo', 'L'), 'servo_W': ('parametros', 'servo', 'W'), 'servo_H': ('parametros', 'servo', 'H'),
           'servo_eje': ('parametros', 'servo', 'eje'), 'disco_D': ('parametros', 'servo', 'disco_D'),
           'cara_motriz': ('parametros', 'servo', 'cara_motriz'), 'cara_pasiva': ('parametros', 'servo', 'cara_pasiva'),
           'RC': ('parametros', 'RC'), 'phi': ('parametros', 'phi'), 'beta': ('parametros', 'beta_delantera'),
           'Z_K': ('parametros', 'Z_K'), 'E': ('parametros', 'espesor'), 'holgura': ('parametros', 'holgura'),
           'E_colgador': ('parametros', 'espesor_colgador'), 'ajuste_asiento': ('parametros', 'ajuste_asiento'),
           'rod_ext': ('parametros', 'rodamientos', 'R684ZZ', 'D'), 'rod_int': ('parametros', 'rodamientos', 'R684ZZ', 'd'),
           'rod_ancho': ('parametros', 'rodamientos', 'R684ZZ', 'B'), 'arandela_ext': ('parametros', 'arandela', 'D'),
           'arandela_t': ('parametros', 'arandela', 't'), 'cabeza_D': ('parametros', 'cabeza_hombro', 'D'),
           'cabeza_k': ('parametros', 'cabeza_hombro', 'k'), 'inserto_agujero': ('parametros', 'inserto_M3', 'agujero'),
           'inserto_corto_agujero': ('parametros', 'inserto_M3_corto', 'agujero'), 'tibia_recto': ('parametros', 'tibia_recto'),
           'r_ojo': ('parametros', 'r_ojo')}


def valores_json(J):
    """Los parámetros de este script que están en mecanismo_d.json (mm y grados). Los que falten no salen."""
    out = {}
    for nombre, camino in EN_JSON.items():
        v = J
        try:
            for c in camino:
                v = v[c]
            out[nombre] = float(v)
        except (KeyError, IndexError, TypeError, ValueError):
            pass
    return out


def comparar_con_json(J, tol=1e-3):
    """Compara este script con mecanismo_d.json: los valores por defecto de PARAMETROS con los del JSON y las piezas que
    calcula con esos valores contra J['piezas'] (las de mecanismo_d.py): franjas en y, contornos, agujeros (centro, ⌀,
    franja, ventana) e insertos (centro, agujero, largo, cara, hondo). Devuelve una lista de diferencias legibles (vacía
    si coinciden)."""
    V0 = valores_defecto()
    P0 = {p['id']: p for p in piezas_locales(V0, geometria(V0))}
    dif = []
    for nombre, v in sorted(valores_json(J).items()):
        if abs(V0[nombre] - v) > tol:
            dif.append('D_%s por defecto %s (JSON %s)' % (nombre, fmt_corto(V0[nombre]), fmt_corto(v)))

    def num(a, b):
        if a is None or b is None:
            return a is None and b is None
        if isinstance(a, (list, tuple)) or isinstance(b, (list, tuple)):
            return isinstance(a, (list, tuple)) and isinstance(b, (list, tuple)) and len(a) == len(b) and all(num(x, y) for x, y in zip(a, b))
        return abs(float(a) - float(b)) <= tol

    for pj in J.get('piezas', []):
        p = P0.get(pj['id'])
        if p is None:
            continue                                         # arandelas, cabezas y resaltes: no se modelan como piezas
        if not num((p['y'][0], p['y'][1]), (pj['y0'], pj['y1'])):
            dif.append('%s: franja y %s–%s (JSON %s–%s)' % (pj['id'], fmt(p['y'][0], 2), fmt(p['y'][1], 2), fmt(pj['y0'], 2), fmt(pj['y1'], 2)))
        cj = pj.get('contorno', [])
        if len(cj) != len(p['partes']):
            dif.append('%s: %d partes (JSON %d)' % (pj['id'], len(p['partes']), len(cj)))
        else:
            for k, (a, b) in enumerate(zip(p['partes'], cj)):
                for clave in ('circulos', 'rects', 'poligono'):
                    if not num(a.get(clave) or [], b.get(clave) or []):
                        dif.append('%s: parte %d, %s distintos' % (pj['id'], k + 1, clave))
        aj = pj.get('agujeros', [])
        if len(aj) != len(p['agujeros']):
            dif.append('%s: %d agujeros (JSON %d)' % (pj['id'], len(p['agujeros']), len(aj)))
        else:
            for k, (a, b) in enumerate(zip(p['agujeros'], aj)):
                for clave in ('centro', 'D', 'y0', 'y1', 'x_r', 'y', 'z_r'):
                    if not num(a.get(clave), b.get(clave)):
                        dif.append('%s: agujero %d, %s distinto' % (pj['id'], k + 1, clave))
        ij = pj.get('insertos', [])
        if len(ij) != len(p['insertos']):
            dif.append('%s: %d insertos (JSON %d)' % (pj['id'], len(p['insertos']), len(ij)))
        else:
            for k, (a, b) in enumerate(zip(p['insertos'], ij)):
                for clave in ('centro', 'agujero_D', 'largo', 'cara_y', 'profundidad'):
                    if not num(a.get(clave), b.get(clave)):
                        dif.append('%s: inserto %d, %s distinto' % (pj['id'], k + 1, clave))
    faltan = [i for i in P0 if i not in {p['id'] for p in J.get('piezas', [])}]
    if faltan:
        dif.append('piezas que el JSON no tiene: ' + ', '.join(faltan))
    return dif


# ====================================================================== FUSION
class Constructor:
    """Dibuja el modelo en Fusion: bocetos en planos y = cte, extrusiones, uniones y cortes."""

    def __init__(self, app, design, z_arriba):
        self.app, self.design, self.z_arriba = app, design, z_arriba
        self.corr = 1.0              # corrección global del sentido de extrusión (por si la normal del boceto engaña)
        self.signo_plano = {}        # signo del desplazamiento de los planos que funcionó, por dirección
        self.errores = []
        self.apariencias = {}
        self.base_apariencia = False  # False: sin buscar todavía; None: no hay

    # ---------------------------------------------------------------- coordenadas y planos
    def P3(self, x, y, z):
        """Punto del robot en mm -> Point3D de Fusion (cm)."""
        if self.z_arriba:
            return adsk.core.Point3D.create(x / 10.0, y / 10.0, z / 10.0)
        return adsk.core.Point3D.create(x / 10.0, z / 10.0, -y / 10.0)

    def sub(self, padre, nombre):
        """Subcomponente nuevo de 'padre' (dict de sub() o Component) con su caché de planos."""
        comp_padre = padre['comp'] if isinstance(padre, dict) else padre
        occ = comp_padre.occurrences.addNewComponent(adsk.core.Matrix3D.create())
        comp = occ.component
        poner_nombre(comp, nombre)
        return dict(comp=comp, occ=occ, planos={}, nombre=nombre)

    def plano_offset(self, s, base, indice, coord_mm, nombre):
        """Plano paralelo a 'base' cuya coordenada normal (Fusion, cm) es coord_mm/10; se prueba el signo del desplazamiento."""
        objetivo = coord_mm / 10.0
        if abs(objetivo) < 1e-9:
            return base
        comp = s['comp']
        primero = self.signo_plano.get(indice, 1.0)          # el signo que funcionó la vez anterior va primero
        for signo in (primero, -primero):
            inp = comp.constructionPlanes.createInput()
            inp.setByOffset(base, adsk.core.ValueInput.createByReal(signo * objetivo))
            pl = comp.constructionPlanes.add(inp)
            o = pl.geometry.origin
            if abs((o.x, o.y, o.z)[indice] - objetivo) < 1e-6:
                self.signo_plano[indice] = signo
                poner_nombre(pl, nombre)
                try:
                    pl.isLightBulbOn = False
                except Exception:
                    pass
                return pl
            pl.deleteMe()
        raise RuntimeError('No pude crear el plano ' + nombre)

    def plano_y(self, s, y):
        clave = ('y', round(y, 4))
        if clave not in s['planos']:
            comp = s['comp']
            if self.z_arriba:
                s['planos'][clave] = self.plano_offset(s, comp.xZConstructionPlane, 1, y, 'y = %s' % fmt(y, 2))
            else:
                s['planos'][clave] = self.plano_offset(s, comp.xYConstructionPlane, 2, -y, 'y = %s' % fmt(y, 2))
        return s['planos'][clave]

    def plano_x(self, s, x):
        clave = ('x', round(x, 4))
        if clave not in s['planos']:
            s['planos'][clave] = self.plano_offset(s, s['comp'].yZConstructionPlane, 0, x, 'x = %s' % fmt(x, 2))
        return s['planos'][clave]

    def boceto(self, s, plano, nombre):
        sk = s['comp'].sketches.add(plano)
        poner_nombre(sk, nombre)
        return sk

    def pt(self, sk, x, y, z):
        return sk.modelToSketchSpace(self.P3(x, y, z))

    def signo(self, sk, y):
        """+1 si la normal del boceto apunta hacia +y del robot (hacia fuera de la pata)."""
        a = self.pt(sk, 0.0, y, 0.0)
        b = self.pt(sk, 0.0, y + 10.0, 0.0)
        return 1.0 if b.z > a.z else -1.0

    def rango_y(self, cuerpos):
        lo, hi = float('inf'), float('-inf')
        for b in cuerpos:
            bb = b.boundingBox
            mn, mx = bb.minPoint, bb.maxPoint
            if self.z_arriba:
                a, c = mn.y * 10.0, mx.y * 10.0
            else:
                a, c = -mx.z * 10.0, -mn.z * 10.0
            lo, hi = min(lo, a), max(hi, c)
        return lo, hi

    # ---------------------------------------------------------------- dibujo
    def trazar(self, sk, tramos, y):
        """Dibuja un lazo cerrado (salida de casco) en el boceto 'sk' situado en y. Los tramos comparten sus SketchPoint."""
        if tramos[0][0] == 'circulo':
            (x, z), r = tramos[0][1], tramos[0][2]
            sk.sketchCurves.sketchCircles.addByCenterRadius(self.pt(sk, x, y, z), r / 10.0)
            return
        lineas, arcos = sk.sketchCurves.sketchLines, sk.sketchCurves.sketchArcs
        primero = previo = None
        n = len(tramos)
        for k, t in enumerate(tramos):
            p_ini = self.pt(sk, t[1][0], y, t[1][1])
            p_fin = self.pt(sk, t[-1][0], y, t[-1][1])
            ini = previo if previo is not None else p_ini
            fin = primero if (k == n - 1 and primero is not None) else p_fin
            if t[0] == 'arco':
                cur = arcos.addByThreePoints(ini, self.pt(sk, t[2][0], y, t[2][1]), fin)
            else:
                cur = lineas.addByTwoPoints(ini, fin)
            a, b = cur.startSketchPoint, cur.endSketchPoint
            # los arcos de Fusion van siempre en sentido antihorario: el extremo final puede ser el de inicio
            if b.geometry.distanceTo(p_fin) <= a.geometry.distanceTo(p_fin):
                sp_ini, sp_fin = a, b
            else:
                sp_ini, sp_fin = b, a
            if primero is None:
                primero = sp_ini
            previo = sp_fin

    def perfiles(self, sk, modo='todos'):
        """Perfiles del boceto: 'todos' (unión de lazos) o 'anillo' (el que tiene lazos interiores; si no, el de más área)."""
        prs = [sk.profiles.item(i) for i in range(sk.profiles.count)]
        if not prs:
            raise RuntimeError('el boceto «%s» no tiene perfiles cerrados' % sk.name)
        col = adsk.core.ObjectCollection.create()
        if modo == 'anillo':
            con = [p for p in prs if p.profileLoops.count > 1]
            elegido = con[0] if con else max(prs, key=lambda p: p.areaProperties().area)
            col.add(elegido)
        else:
            for p in prs:
                col.add(p)
        return col

    def extruir(self, s, sk, y0, y1, modo='todos'):
        """Cuerpo nuevo entre y0 e y1 desde el boceto 'sk' (en y0). Comprueba el sentido con la caja del cuerpo."""
        ext = s['comp'].features.extrudeFeatures
        nuevo = adsk.fusion.FeatureOperations.NewBodyFeatureOperation
        d = (y1 - y0) / 10.0
        sg = self.signo(sk, y0) * self.corr
        for intento in range(2):
            f = ext.addSimple(self.perfiles(sk, modo), adsk.core.ValueInput.createByReal(sg * d), nuevo)
            cuerpos = [f.bodies.item(i) for i in range(f.bodies.count)]
            lo, hi = self.rango_y(cuerpos)
            if abs(0.5 * (lo + hi) - 0.5 * (y0 + y1)) < 0.25 * (y1 - y0) + 0.01:
                return cuerpos
            f.deleteMe()                     # salió hacia el otro lado: se borra y se repite con el signo contrario
            self.corr, sg = -self.corr, -sg
        raise RuntimeError('la extrusión de y %s a %s no quedó en su sitio' % (fmt(y0, 2), fmt(y1, 2)))

    def cuerpos(self, s):
        c = s['comp'].bRepBodies
        return [c.item(i) for i in range(c.count)]

    def unir(self, s):
        cs = self.cuerpos(s)
        if len(cs) < 2:
            return cs
        herramientas = adsk.core.ObjectCollection.create()
        for b in cs[1:]:
            herramientas.add(b)
        cf = s['comp'].features.combineFeatures
        inp = cf.createInput(cs[0], herramientas)
        inp.operation = adsk.fusion.FeatureOperations.JoinFeatureOperation
        inp.isKeepToolBodies = False
        cf.add(inp)
        return self.cuerpos(s)

    def volumen(self, s):
        return sum(b.volume for b in self.cuerpos(s))

    def dentro(self, s, p3):
        """True si el punto (Point3D de Fusion) está dentro de algún cuerpo del subcomponente."""
        dentro_ = adsk.fusion.PointContainment.PointInsidePointContainment
        return any(b.pointContainment(p3) == dentro_ for b in self.cuerpos(s))

    def cortar(self, s, sk, y0, y1, prueba=None):
        """Corta desde el boceto 'sk' (en y0) hasta y1, SOLO en los cuerpos de este subcomponente (participantBodies).
        Comprueba el resultado: el volumen tiene que bajar y, si se da 'prueba' = (x, z) del robot dentro de un agujero
        que antes estaba en el material, ese punto (a media franja) tiene que quedar fuera. Si no, borra el corte y prueba
        el sentido contrario. Si tampoco sirve, lanza el error (pieza() lo anota): nunca corta las piezas vecinas."""
        ext = s['comp'].features.extrudeFeatures
        corte = adsk.fusion.FeatureOperations.CutFeatureOperation
        sg = self.signo(sk, y0) * self.corr
        largo = adsk.core.ValueInput.createByReal(abs(y1 - y0) / 10.0)
        p3 = self.P3(prueba[0], 0.5 * (y0 + y1), prueba[1]) if prueba is not None else None
        con_punto = p3 is not None and self.dentro(s, p3)
        vol0 = self.volumen(s)
        motivo = None
        for sentido in (sg, -sg):
            try:
                inp = ext.createInput(self.perfiles(sk), corte)
                inp.setOneSideExtent(adsk.fusion.DistanceExtentDefinition.create(largo),
                                     adsk.fusion.ExtentDirections.PositiveExtentDirection if sentido > 0 else
                                     adsk.fusion.ExtentDirections.NegativeExtentDirection)
                inp.participantBodies = self.cuerpos(s)
                f = ext.add(inp)
            except Exception as ex:
                motivo = str(ex).strip().splitlines()[-1] if str(ex).strip() else repr(ex)
                continue
            if self.volumen(s) < vol0 - 1e-9 and not (con_punto and self.dentro(s, p3)):
                if sentido != sg:
                    self.corr = -self.corr           # la normal del boceto engañaba: se recuerda para los siguientes
                return f
            motivo = 'el corte no quitó material donde tocaba'
            try:
                f.deleteMe()
            except Exception:
                pass
        raise RuntimeError('corte de y %s a %s: %s' % (fmt(y0, 2), fmt(y1, 2), motivo))

    def ocultar(self, sk):
        try:
            sk.isLightBulbOn = False
        except Exception:
            pass

    # ---------------------------------------------------------------- piezas
    def pieza(self, padre, p):
        """Pieza física: una losa por pieza de mecanismo_d.json, todas unidas en un cuerpo, y luego sus agujeros."""
        s = self.sub(padre, p['nombre'])
        for losa in p['losas']:
            sk = self.boceto(s, self.plano_y(s, losa['y0']), '%s · y %s–%s' % (losa['id'], fmt(losa['y0'], 2), fmt(losa['y1'], 2)))
            for lazo in losa['lazos']:
                self.trazar(sk, casco(lazo), losa['y0'])
            self.extruir(s, sk, losa['y0'], losa['y1'])
            self.ocultar(sk)
        self.unir(s)
        grupos = {}
        for a in p['agujeros']:
            grupos.setdefault((round(a['y0'], 4), round(a['y1'], 4)), []).append(a)
        for (y0, y1) in sorted(grupos):
            try:
                sk = self.boceto(s, self.plano_y(s, y0), 'agujeros · y %s–%s' % (fmt(y0, 2), fmt(y1, 2)))
                for a in grupos[(y0, y1)]:
                    if a['tipo'] == 'circulo':
                        sk.sketchCurves.sketchCircles.addByCenterRadius(self.pt(sk, a['centro'][0], y0, a['centro'][1]), a['r'] / 10.0)
                    else:
                        self.trazar(sk, casco([(x, z, 0.0) for x, z in a['puntos']]), y0)
                a0 = grupos[(y0, y1)][0]
                prueba = a0['centro'] if a0['tipo'] == 'circulo' else (sum(p[0] for p in a0['puntos']) / len(a0['puntos']),
                                                                       sum(p[1] for p in a0['puntos']) / len(a0['puntos']))
                self.cortar(s, sk, y0, y1, prueba)
                self.ocultar(sk)
            except Exception as ex:
                self.errores.append('%s: agujeros de y %s a %s (%s)' % (p['nombre'], fmt(y0, 2), fmt(y1, 2), ex))
        self.terminar(s, p['nombre'], p['clase'])
        return s

    def cilindros(self, padre, nombre, clase, punto, capas):
        """Referencia comprada: capas coaxiales (r_ext, r_int, y0, y1) a lo largo de y, unidas en un cuerpo."""
        s = self.sub(padre, nombre)
        for r_ext, r_int, y0, y1 in capas:
            sk = self.boceto(s, self.plano_y(s, y0), 'y %s–%s' % (fmt(y0, 2), fmt(y1, 2)))
            circ = sk.sketchCurves.sketchCircles
            circ.addByCenterRadius(self.pt(sk, punto[0], y0, punto[1]), r_ext / 10.0)
            if r_int > 0:
                circ.addByCenterRadius(self.pt(sk, punto[0], y0, punto[1]), r_int / 10.0)
            self.extruir(s, sk, y0, y1, 'anillo' if r_int > 0 else 'todos')
            self.ocultar(sk)
        self.unir(s)
        self.terminar(s, nombre, clase)
        return s

    def esfera(self, padre, nombre, clase, centro, r, y):
        """Pie: esfera de radio r (revolución de medio disco); si falla, un cilindro de la misma envolvente."""
        s = self.sub(padre, nombre)
        x, z = centro
        try:
            sk = self.boceto(s, self.plano_y(s, y), 'pie · media sección')
            arco = sk.sketchCurves.sketchArcs.addByThreePoints(self.pt(sk, x, y, z - r), self.pt(sk, x + r, y, z), self.pt(sk, x, y, z + r))
            eje = sk.sketchCurves.sketchLines.addByTwoPoints(arco.startSketchPoint, arco.endSketchPoint)
            prs = [sk.profiles.item(i) for i in range(sk.profiles.count)]
            prof = max(prs, key=lambda p: p.areaProperties().area)
            rf = s['comp'].features.revolveFeatures
            inp = rf.createInput(prof, eje, adsk.fusion.FeatureOperations.NewBodyFeatureOperation)
            inp.setAngleExtent(False, adsk.core.ValueInput.createByString('360 deg'))
            rf.add(inp)
            self.ocultar(sk)
        except Exception:
            for b in self.cuerpos(s):
                b.deleteMe()
            sk = self.boceto(s, self.plano_y(s, y - r), 'pie · cilindro envolvente')
            sk.sketchCurves.sketchCircles.addByCenterRadius(self.pt(sk, x, y - r, z), r / 10.0)
            self.extruir(s, sk, y - r, y + r)
            self.ocultar(sk)
            self.errores.append('%s: la esfera falló; queda un cilindro ⌀%s' % (nombre, fmt(2 * r, 0)))
        self.terminar(s, nombre, clase)
        return s

    def terminar(self, s, nombre, clase):
        cs = self.cuerpos(s)
        for i, b in enumerate(cs):
            poner_nombre(b, nombre if len(cs) == 1 else '%s (%d)' % (nombre, i + 1))
            ap = self.apariencia(clase)
            if ap is not None:
                try:
                    b.appearance = ap
                except Exception:
                    pass
        if len(cs) != 1:
            self.errores.append('%s: quedó con %d cuerpos' % (nombre, len(cs)))

    # ---------------------------------------------------------------- apariencias (opcional: si algo falla, sin color)
    def apariencia(self, clase):
        if clase in self.apariencias:
            return self.apariencias[clase]
        ap = None
        try:
            if self.base_apariencia is False:
                self.base_apariencia = buscar_apariencia_base(self.app, self.design)
            base = self.base_apariencia
            if base is not None and clase in COLORES:
                nombre = 'Mecanismo D · ' + clase
                ap = self.design.appearances.itemByName(nombre)
                if ap is None:
                    ap = self.design.appearances.addByCopy(base, nombre)
                    h = COLORES[clase].lstrip('#')
                    color = adsk.core.Color.create(int(h[0:2], 16), int(h[2:4], 16), int(h[4:6], 16), 255)
                    props = ap.appearanceProperties
                    cp = None
                    for i in range(props.count):
                        c = adsk.core.ColorProperty.cast(props.item(i))
                        if c is not None and (cp is None or c.id in ('opaque_albedo', 'generic_diffuse') or c.name == 'Color'):
                            cp = c
                            if c.id in ('opaque_albedo', 'generic_diffuse'):
                                break
                    if cp is not None:
                        cp.value = color
        except Exception:
            ap = None
        self.apariencias[clase] = ap
        return ap

    # ---------------------------------------------------------------- ejes y boceto de la pose
    def eje_y(self, s, nombre, x, z, y0, y1):
        sk = self.boceto(s, self.plano_x(s, x), 'eje ' + nombre)
        p1 = sk.sketchPoints.add(self.pt(sk, x, y0, z))
        p2 = sk.sketchPoints.add(self.pt(sk, x, y1, z))
        inp = s['comp'].constructionAxes.createInput()
        inp.setByTwoPoints(p1, p2)
        ax = s['comp'].constructionAxes.add(inp)
        poner_nombre(ax, nombre)
        self.ocultar(sk)
        return ax

    def boceto_pose(self, s, pts, y, titulo):
        sk = self.boceto(s, self.plano_y(s, y), titulo)
        lin = sk.sketchCurves.sketchLines
        for a, b in (('H', 'K'), ('K', 'pie'), ('H', 'B2'), ('B2', 'T'), ('K', 'T'), ('H', 'B1'), ('B1', 'M'), ('S', 'M'), ('H', 'S')):
            lin.addByTwoPoints(self.pt(sk, pts[a][0], y, pts[a][1]), self.pt(sk, pts[b][0], y, pts[b][1]))
        for c in ('H', 'S', 'K', 'B2', 'T', 'B1', 'M', 'pie'):
            sk.sketchPoints.add(self.pt(sk, pts[c][0], y, pts[c][1]))
        return sk


def poner_nombre(obj, nombre):
    """Pone el nombre; si Fusion rechaza algún carácter, lo intenta con una versión ASCII."""
    try:
        obj.name = nombre
        return
    except Exception:
        pass
    try:
        simple = re.sub(r'[^A-Za-z0-9 ._()+=,-]', '-', nombre.replace('⌀', 'D').replace('×', 'x').replace('·', '-'))
        obj.name = simple
    except Exception:
        pass


def buscar_apariencia_base(app, design):
    """Una apariencia de plástico de la biblioteca para copiarla y cambiarle el color (None si no la encuentra)."""
    candidatos = ('Plastic - Matte (Yellow)', 'Plastic - Matte (White)', 'Plastic - Glossy (Blue)', 'Powder Coat (Blue)')
    libs = app.materialLibraries
    for i in range(libs.count):
        lib = libs.item(i)
        try:
            aps = lib.appearances
        except Exception:
            continue
        if aps is None or aps.count == 0:
            continue
        for n in candidatos:
            a = aps.itemByName(n)
            if a is not None:
                return a
        for j in range(min(aps.count, 800)):
            a = aps.item(j)
            nom = a.name.lower()
            if 'plastic' in nom or 'plástico' in nom or 'plastico' in nom:
                return a
    return None


def pedir_pose(ui, defecto):
    """Pide la pose con un cuadro de texto. Devuelve (pose, cancelado). Si el cuadro falla, usa la pose por defecto."""
    if isinstance(defecto, (tuple, list)):
        texto_def = '%s; %s' % (fmt(defecto[0], 2), fmt(defecto[1], 2))
    else:
        texto_def = str(defecto)
    try:
        r = ui.inputBox('Pose del mecanismo:\n  de_pie   (pie bajo la cadera a 0,78·(L1 + L2); la recomendada para montar)\n'
                        '  echado   (pie a 0,30·(L1 + L2))\n'
                        '  recta   (q1 = q2 = 0, como el esqueleto: solo referencia de CAD, el robot no la usa)\n'
                        '  o «q1; q2» en grados, p. ej. −40,00; 77,51', NOMBRE, texto_def)
    except Exception:
        return defecto, False
    if isinstance(r, (list, tuple)):
        texto, cancelado = (r[0] if len(r) > 0 else ''), (bool(r[1]) if len(r) > 1 else False)
    else:
        texto, cancelado = r, False
    if cancelado:
        return None, True
    return (texto if str(texto).strip() else defecto), False


def mismo_texto(a, b):
    return (a or '').replace(' ', '') == (b or '').replace(' ', '')


def solo_numero(expresion):
    """True si la expresión de un parámetro es un número (con o sin unidades), sin referencias a otros parámetros."""
    return not [r for r in re.findall(r'[A-Za-z_][A-Za-z0-9_]*', expresion or '') if r not in UNIDADES_NOMBRES]


def crear_parametros(design, J=None):
    """Parámetros D_*: se crean solo si no existen (enlazados al esqueleto o entre sí si se puede), salvo:
      - D_L1 y D_L2, que siguen a L1_muslo / L2_tibia si existen y, si no, al L1, L2 de J (mecanismo_d.json) o a los
        valores por defecto;
      - un D_* que vale exactamente el valor por defecto de la versión anterior (DEFECTOS_ANTERIORES) y no lleva
        MARCA_REVISADO en el comentario: pasa al valor nuevo una sola vez (queda marcado).
    Devuelve (V en mm/grados, nuevos, enlazados, largos, cambios): largos[nombre] = (valor, fuente) de L1 y L2; cambios =
    textos de los D_* existentes que se cambiaron."""
    up = design.userParameters
    VJ = valores_json(J) if J else {}
    maestros = dict(MAESTROS_L)
    V, nuevos, enlazados, largos, cambios = {}, [], [], {}, []
    for nombre, valor, unidades, comentario, expr in PARAMETROS:
        n = 'D_' + nombre
        p = up.itemByName(n)
        if nombre in maestros:
            # ----- D_L1, D_L2: L1_muslo / L2_tibia si están; si no, el JSON; si no, el valor por defecto
            m = up.itemByName(maestros[nombre])
            if m is not None:
                objetivo, fuente, v = maestros[nombre], maestros[nombre], m.value * 10.0
            else:
                v = VJ.get(nombre, valor)
                objetivo, fuente = '%.10g %s' % (v, unidades), ('mecanismo_d.json' if nombre in VJ else 'valor por defecto del script')
            cambio = None
            if p is None:
                p = up.add(n, adsk.core.ValueInput.createByString(objetivo), unidades, comentario)
                nuevos.append(n)
                if m is not None:
                    enlazados.append('%s = %s' % (n, objetivo))
            elif not (mismo_texto(p.expression, objetivo) or (m is None and abs(p.value * 10.0 - v) <= 1e-6)):
                antes, expr_antes = p.value * 10.0, p.expression
                try:
                    p.expression = objetivo
                    if m is not None:
                        enlazados.append('%s = %s' % (n, objetivo))
                        if abs(antes - v) <= 1e-6:
                            cambio = '%s (%s mm, «%s») quedó enlazado a %s' % (n, fmt_corto(v), expr_antes, objetivo)
                        else:
                            cambio = '%s pasó de %s a %s mm: quedó enlazado a %s' % (n, fmt_corto(antes), fmt_corto(v), objetivo)
                    else:
                        cambio = '%s pasó de %s a %s mm (%s)' % (n, fmt_corto(antes), fmt_corto(v), fuente)
                except Exception as ex:
                    cambio = ('no pude cambiar %s (%s mm) a «%s» (%s): las piezas usan %s mm igualmente'
                              % (n, fmt_corto(antes), objetivo, ex, fmt_corto(v)))
            if cambio:
                cambios.append(cambio)
            V[nombre] = v
            largos[nombre] = (v, fuente)
            continue
        if p is None:
            if expr:
                refs = [r for r in re.findall(r'[A-Za-z_][A-Za-z0-9_]*', expr) if r not in UNIDADES_NOMBRES]
                if all(up.itemByName(r) is not None for r in refs):
                    try:
                        p = up.add(n, adsk.core.ValueInput.createByString(expr), unidades, comentario)
                        enlazados.append('%s = %s' % (n, expr))
                    except Exception:
                        p = None
            if p is None:
                p = up.add(n, adsk.core.ValueInput.createByString('%.10g %s' % (valor, unidades)), unidades, comentario)
            nuevos.append(n)
        elif nombre in DEFECTOS_ANTERIORES:
            # ----- valor por defecto que dejó la versión anterior del script: se pasa al nuevo una vez
            viejo, nuevo = DEFECTOS_ANTERIORES[nombre], VJ.get(nombre, valor)
            actual = math.degrees(p.value) if unidades == 'deg' else p.value * 10.0
            try:
                marcado = MARCA_REVISADO in (p.comment or '')
            except Exception:
                marcado = False
            if solo_numero(p.expression) and abs(actual - viejo) <= 1e-6 and abs(nuevo - viejo) > 1e-6 and not marcado:
                try:
                    p.expression = '%.10g %s' % (nuevo, unidades)
                    try:
                        p.comment = '%s %s' % (comentario, MARCA_REVISADO)
                    except Exception:
                        pass
                    cambios.append('%s pasó de %s a %s mm (%s): %s era el valor por defecto de la versión anterior del script '
                                   '(patas 80/85). Si lo quieres en %s, vuelve a ponerlo: ya no se cambiará (su comentario lleva '
                                   '«%s»)' % (n, fmt_corto(viejo), fmt_corto(nuevo), 'mecanismo_d.json' if nombre in VJ else
                                             'valor por defecto del script', fmt_corto(viejo), fmt_corto(viejo), MARCA_REVISADO))
                except Exception as ex:
                    cambios.append('no pude pasar %s de %s a %s mm (%s)' % (n, fmt_corto(viejo), fmt_corto(nuevo), ex))
        V[nombre] = math.degrees(p.value) if unidades == 'deg' else p.value * 10.0   # Fusion: cm y radianes
    return V, nuevos, enlazados, largos, cambios


def origen_largo(fuente):
    """Texto de dónde salió L1 o L2 para el resumen."""
    if fuente in dict(MAESTROS_L).values():
        return 'de %s, esqueleto' % fuente
    return 'de mecanismo_d.json' if fuente == 'mecanismo_d.json' else fuente


def avisos_largos(V, largos, VJ, up):
    """Avisos sobre L1/L2: si los del esqueleto no coinciden con mecanismo_d.json (VJ = valores_json; si está vacío, con los
    valores por defecto) y si h_cadera del esqueleto no es FRAC_PIE·(L1 + L2). (Los cambios hechos en D_L1/D_L2 los da
    crear_parametros.)"""
    out = []
    V0 = valores_defecto()
    ref, nom_ref = (VJ, 'mecanismo_d.json') if all(n in VJ for n, _ in MAESTROS_L) else (V0, 'los valores por defecto del script')
    distintos = [n for n, _ in MAESTROS_L if abs(V[n] - ref[n]) > 1e-3]
    if distintos:
        txt = ' y '.join('%s = %s mm' % (largos[n][1] if largos[n][1] in dict(MAESTROS_L).values() else 'D_' + n, fmt_corto(V[n]))
                         for n in distintos)
        out.append('%s no coincide%s con %s (L1 = %s, L2 = %s mm). Las piezas se dibujan con L1 = %s, L2 = %s mm (la biela larga '
                   'mide L1 entre centros), pero las comprobaciones de choques, cargas y límites de mecanismo_d.py son para '
                   'L1 = %s, L2 = %s mm: cambia L1, L2 en mecanismo_d.py y vuelve a generar el JSON, o pon L1_muslo = %s y '
                   'L2_tibia = %s mm.'
                   % (txt, 'n' if len(distintos) > 1 else '', nom_ref, fmt_corto(ref['L1']), fmt_corto(ref['L2']),
                      fmt_corto(V['L1']), fmt_corto(V['L2']), fmt_corto(ref['L1']), fmt_corto(ref['L2']),
                      fmt_corto(ref['L1']), fmt_corto(ref['L2'])))
    h = up.itemByName(H_CADERA)
    if h is not None:
        h_mm, h_mec = h.value * 10.0, FRAC_PIE * (V['L1'] + V['L2'])
        if abs(h_mm - h_mec) > 0.5:
            out.append('%s = %s mm (esqueleto) no es %s·(L1 + L2) = %s mm: la pose de pie del esqueleto no es la de este mecanismo '
                       '(de_pie); para que coincidan, pon %s = %s mm.' % (H_CADERA, fmt(h_mm), fmt(FRAC_PIE, 2), fmt(h_mec),
                                                                          H_CADERA, fmt(h_mec)))
    return out


def run(context):
    ui = None
    try:
        app = adsk.core.Application.get()
        ui = app.userInterface
        design = adsk.fusion.Design.cast(app.activeProduct)
        if design is None:
            ui.messageBox('Abre un diseño de Fusion (espacio de trabajo Design) y vuelve a ejecutar.')
            return

        # ----- orientación: robot (X adelante, Y izquierda, Z arriba) -> Fusion
        z_arriba = Z_ARRIBA
        if z_arriba is None:
            pref = app.preferences.generalPreferences.defaultModelingOrientation
            z_arriba = (pref == adsk.core.DefaultModelingOrientations.ZUpModelingOrientation)

        # ----- pose y parámetros
        pose = POSE_MODELADO
        if PREGUNTAR_POSE:
            pose, cancelado = pedir_pose(ui, pose)
            if cancelado:
                return
        try:
            interpretar_pose(pose)
        except ValueError as ex:
            ui.messageBox(str(ex))
            return
        ruta_j, J, error_j = leer_json()          # antes de los parámetros: D_L1/D_L2 lo usan si no hay L1_muslo/L2_tibia
        V, nuevos, enlazados, largos, cambios = crear_parametros(design, J)
        g = geometria(V)
        error = validar(V, g)
        if error:
            ui.messageBox(error)
            return
        M = modelo(V, pose)
        pts = M['pts']

        # ----- componente nuevo (borra el anterior)
        root = design.rootComponent
        for occ in list(root.occurrences):
            if occ.component.name == NOMBRE:
                occ.deleteMe()
        occ = root.occurrences.addNewComponent(adsk.core.Matrix3D.create())
        comp = occ.component
        comp.name = NOMBRE
        C = Constructor(app, design, z_arriba)
        top = dict(comp=comp, occ=occ, planos={}, nombre=NOMBRE)

        # ----- ejes de construcción y boceto de la pose
        ya, yb = g['Y_TIBIA_I'][0] - 5.0, g['ANCHO'] + 5.0
        for nom, p in (('H · eje de cadera (y eje fijo del balancín doble)', 'H'), ('S · eje del servo de rodilla', 'S'),
                       ('K · eje de rodilla', 'K'), ('B2 · biela larga - brazo 2', 'B2'), ('T · biela larga - tibia', 'T'),
                       ('B1 · biela corta - brazo 1', 'B1'), ('M · biela corta - manivela', 'M')):
            try:
                C.eje_y(top, nom, pts[p][0], pts[p][1], ya, yb)
            except Exception as ex:
                C.errores.append('eje %s (%s)' % (p, ex))
        try:
            C.boceto_pose(top, pts, g['ANCHO'] + 1.0, 'Barras del mecanismo (pose %s)' % M['desc'])
        except Exception as ex:
            C.errores.append('boceto de la pose (%s)' % ex)

        # ----- piezas
        hechas = {'impresas': 0, 'compradas': 0, 'rodamientos': 0, 'tornillos': 0, 'arandelas': 0}
        for p in M['fisicas']:
            try:
                C.pieza(top, p)
                hechas['impresas'] += 1
            except Exception as ex:
                C.errores.append('%s (%s)' % (p['nombre'], ex))
        try:
            C.esfera(top, 'Pie de TPU (envolvente ⌀%s)' % fmt(2 * M['pie']['r'], 0), 'pie', M['pie']['centro'], M['pie']['r'], M['pie']['y'])
            hechas['impresas'] += 1
        except Exception as ex:
            C.errores.append('pie (%s)' % ex)
        for p in M['compradas']:
            try:
                C.pieza(top, p)
                hechas['compradas'] += 1
            except Exception as ex:
                C.errores.append('%s (%s)' % (p['nombre'], ex))
        clases = {'rodamiento': ('rodamiento', 'rodamientos'), 'arandela': ('acero', 'arandelas'), 'tornillo': ('acero', 'tornillos')}
        for tipo, nombre, punto, capas in M['tornilleria']:
            if tipo != 'rodamiento' and not INCLUIR_TORNILLERIA:
                continue
            try:
                C.cilindros(top, nombre, clases[tipo][0], punto, capas)
                hechas[clases[tipo][1]] += 1
            except Exception as ex:
                C.errores.append('%s (%s)' % (nombre, ex))

        # ----- resumen
        q1, q2 = M['q1'], M['q2']
        avisos = []
        # comparación con mecanismo_d.json (si está): parámetros y piezas con los valores por defecto, y límites
        dif = None
        lim12 = LIM_Q12
        if J is not None:
            try:
                dif = comparar_con_json(J)
                lim12 = tuple(J['cinematica']['limites'].get('software_q1_mas_q2', LIM_Q12))
            except Exception as ex:
                avisos.append('No pude comparar con %s (%s).' % (ruta_j, ex))
        elif ruta_j:
            avisos.append('No pude leer %s (%s).' % (ruta_j, error_j))
        else:
            avisos.append('No encontré mecanismo_d.json (pon su ruta en RUTA_JSON): no se comprobó que estas piezas sean las de mecanismo_d.py.')
        if dif:
            avisos.append('Con los valores por defecto, %d diferencias con mecanismo_d.json (copia aquí las constantes nuevas de '
                          'mecanismo_d.py): %s%s' % (len(dif), '; '.join(dif[:6]), ' …' if len(dif) > 6 else ''))
        avisos += [c[0].upper() + c[1:] + '.' for c in cambios]
        avisos += avisos_largos(V, largos, valores_json(J) if J is not None else {}, design.userParameters)
        V0 = valores_defecto()
        cambiados = [n for n in V0 if n not in dict(MAESTROS_L) and n != 'rosca_hombro' and abs(V[n] - V0[n]) > 1e-6]
        if cambiados:
            avisos.append('D_* distintos de los de mecanismo_d.json (%s): las comprobaciones de choques y cargas de mecanismo_d.py no '
                          'valen para estos valores; para volver a los del JSON, bórralos en Modificar > Cambiar parámetros y '
                          'vuelve a ejecutar.' % ', '.join('D_%s = %s' % (n, fmt_corto(V[n])) for n in cambiados[:8]))
        t_q2 = (30.0 - V['phi'], 150.0 - V['phi'])
        if not (t_q2[0] <= q2 <= min(t_q2[1], Q2_MAX_SIN_CHOQUE)) or not (lim12[0] <= q1 + q2 <= lim12[1]):
            avisos.append('Esta pose queda fuera del rango útil del mecanismo (q2 de %s a %s°; q1 + q2 de %s a %s°, los límites en '
                          'software sin choques): sirve como referencia de CAD, el robot no la usa.'
                          % (fmt(t_q2[0]), fmt(min(t_q2[1], Q2_MAX_SIN_CHOQUE)), fmt(lim12[0]), fmt(lim12[1])))
        largas = [n for n, rmax in M['roscas_max'] if V['rosca_hombro'] > rmax + 1e-6]
        if largas:
            avisos.append('Rosca de los tornillos de hombro de %s mm: más larga que el agujero de su inserto en %s (ver '
                          'compras.rosca_max_mm del JSON); hay que cortarla.' % (fmt(V['rosca_hombro']), ', '.join(largas)))
        txt = ['Mecanismo D creado (pata DI, %s).' % ('Z arriba' if z_arriba else 'Y arriba'),
               'Muslo L1 = %s mm (%s) · tibia L2 = %s mm (%s).' % (
                   fmt_corto(V['L1']), origen_largo(largos['L1'][1]), fmt_corto(V['L2']), origen_largo(largos['L2'][1])),
               'Pose: %s · q1 = %s°, q2 = %s° · θ = %s° (brazo 2), θ1 = %s° (manivela).' % (
                   M['desc'], fmt(q1, 2), fmt(q2, 2), fmt(pts['theta'], 2), fmt(pts['theta1'], 2)),
               'Z_K = %s mm · ancho por lado = %s mm · eje del balancín de hombro %s mm.' % (
                   fmt(V['Z_K'], 2), fmt(g['ANCHO'], 1), fmt(g['PILA_EJE_H']['hombro'], 0)),
               '',
               'Subcomponentes: %d piezas impresas (con el pie), %d de servos y discos, %d rodamientos 684ZZ, %d tornillos de hombro, '
               '%d arandelas.' % (hechas['impresas'], hechas['compradas'], hechas['rodamientos'], hechas['tornillos'], hechas['arandelas']),
               'Ejes de construcción: H (cadera), S (servo de rodilla), K (rodilla), B2, T, B1, M. Boceto «Barras del mecanismo» por fuera.',
               'Parámetros D_*: %d nuevos%s.' % (len(nuevos), ('; enlazados: ' + ', '.join(e_.split(' =')[0] for e_ in enlazados)) if enlazados else ''),
               ('Comparado con %s: %s.' % (ruta_j, 'sin diferencias' if not dif else '%d diferencias (ver avisos)' % len(dif))) if ruta_j and dif is not None
               else 'Sin comparar con mecanismo_d.json.',
               '',
               'Otra pose: vuelve a ejecutar el script y escribe recta, de_pie, echado o «q1; q2» en grados '
               '(o cambia POSE_MODELADO al principio del script).',
               'Otras cotas: Modificar > Cambiar parámetros (D_*; muslo y tibia con L1_muslo y L2_tibia) y vuelve a ejecutar. '
               'Las piezas no llevan uniones: se dibujan ya en la pose.']
        if avisos:
            txt += [''] + ['Aviso: ' + a for a in avisos]
        if C.errores:
            txt += ['', 'Problemas (%d):' % len(C.errores)] + ['  - ' + x for x in C.errores[:12]]
            if len(C.errores) > 12:
                txt.append('  ... y %d más' % (len(C.errores) - 12))
        ui.messageBox('\n'.join(txt))
    except Exception:
        if ui:
            ui.messageBox('Error:\n' + traceback.format_exc())
