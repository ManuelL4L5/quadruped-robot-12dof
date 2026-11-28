#!/usr/bin/env python3
"""Conversion entre los angulos del URDF y los servos del robot real (mecanismo de rodilla D).

En el URDF la rodilla es una articulacion directa (q2, relativa al muslo). En el robot real el servo
de rodilla esta en la cadera y mueve la tibia con dos paralelogramos 1:1, asi que el angulo del
servo depende de q1 + q2 (el angulo ABSOLUTO de la tibia), no solo de q2:

    theta1 = q1 + q2 + PHI + BETA = q1 + q2 + 53,5 grados        (exacto, mecanismo_d.json)

    abduccion  servo = +-abd      (directo; el signo depende del lado y de hacia donde mira el servo)
    cadera     servo = +-q1       (directo, las placas del muslo van al disco del servo)
    rodilla    servo = +-theta1   (cada vez que se mueve la cadera hay que volver a mandar la rodilla)

Pasos del ST3215: 4096 por vuelta, centro 2048. Montaje nominal: manivela horizontal hacia
delante (theta1 = 90 grados) con el servo en 2048. SIGNO y CERO de cada servo son POR CALIBRAR
en el robot montado (registro 0x1F); los valores de abajo son los nominales del diseno. En las patas
traseras el servo de rodilla esta girado 180 grados sobre su eje respecto al delantero: para que el
centro nominal siga siendo theta1 = 90 grados, la manivela se monta girada media vuelta en el disco
(deducido de la geometria, POR VERIFICAR).

Limite acoplado que el URDF no puede expresar: -13,5 <= q1 + q2 <= 86,5 grados.

    ros2 run ra_cuadrupedo_description rodilla_d.py -0.6981 1.3528      # q1 q2 en rad
"""
import math
import sys

PHI_G, BETA_G, LIMITE_G = -11.5, 65.0, (-13.5, 86.5)     # por defecto; se leen de config/robot.yaml
try:
    from parametros import cargar
    _P = cargar()
    if _P and 'rodilla_d' in _P:
        PHI_G = _P['rodilla_d']['phi_grados']
        BETA_G = _P['rodilla_d']['beta_grados']
        LIMITE_G = tuple(_P['rodilla_d']['limite_tibia_grados'])
except Exception:
    pass

DESFASE = math.radians(PHI_G + BETA_G)                    # 53,5 grados
LIMITE_TIBIA = (math.radians(LIMITE_G[0]), math.radians(LIMITE_G[1]))   # q1 + q2
PASOS_POR_RAD = 4096 / (2 * math.pi)
SIGNO = {'izquierda': 1, 'derecha': -1}    # POR VERIFICAR en el banco


def theta1(q1, q2):
    """Angulo de la manivela (servo de rodilla) para q1, q2 del URDF (rad)."""
    return q1 + q2 + DESFASE


def q2_desde_servo(q1, th1):
    """q2 del URDF a partir del angulo de la manivela y de q1 (rad)."""
    return th1 - q1 - DESFASE


def dentro_de_limites(q1, q2):
    return LIMITE_TIBIA[0] <= q1 + q2 <= LIMITE_TIBIA[1]


def pasos_rodilla(q1, q2, lado='izquierda', centro=2048):
    """Pasos nominales del servo de rodilla (montaje con theta1 = 90 grados en el centro)."""
    return round(centro + SIGNO[lado] * (theta1(q1, q2) - math.pi / 2) * PASOS_POR_RAD)


if __name__ == '__main__':
    args = [a for a in sys.argv[1:] if not a.startswith('--ros-args')]
    if len(args) != 2:
        print(__doc__)
        sys.exit(1)
    q1, q2 = float(args[0]), float(args[1])
    t = theta1(q1, q2)
    print(f'q1 = {math.degrees(q1):.2f} grados, q2 = {math.degrees(q2):.2f} grados')
    print(f'theta1 (servo de rodilla) = {math.degrees(t):.2f} grados = {t:.4f} rad')
    print(f'q1 + q2 = {math.degrees(q1 + q2):.2f} grados -> '
          f'{"dentro" if dentro_de_limites(q1, q2) else "FUERA"} del limite del mecanismo '
          f'({LIMITE_G[0]} .. {LIMITE_G[1]})')
    print(f'pasos nominales: izquierda {pasos_rodilla(q1, q2, "izquierda")}, derecha {pasos_rodilla(q1, q2, "derecha")}')
