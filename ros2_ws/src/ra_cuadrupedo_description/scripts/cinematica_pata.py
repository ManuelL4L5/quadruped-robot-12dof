#!/usr/bin/env python3
"""Cinematica directa e inversa de una pata, en la MISMA convencion que el URDF.

Posiciones en metros respecto a base_link; angulos en radianes [abd, cadera, rodilla]:
    abd      positivo = pie hacia fuera
    cadera   q1, desde la vertical, positivo = pie hacia adelante
    rodilla  q2, relativo al muslo, positivo = rodilla hacia atras (la configuracion del robot)
Patas: di (delantera izquierda), dd (delantera derecha), ti (trasera izquierda), td (trasera derecha).

Uso como modulo (se puede copiar este archivo solo, junto a tu codigo):
    from cinematica_pata import directa, inversa
    p = directa('di', [0.0, -0.6981, 1.3528])     # de pie: centro del pie en (0.100, 0.085, -0.1743)
    q = inversa('di', p)

Uso desde la terminal:
    ros2 run ra_cuadrupedo_description cinematica_pata.py di 0 -0.6981 1.3528              # directa
    ros2 run ra_cuadrupedo_description cinematica_pata.py di --inversa 0.1 0.085 -0.1743   # inversa

Las medidas se leen de config/robot.yaml si el paquete esta instalado; si no, se usan las de abajo.
"""
import math
import sys

# Valores por defecto (los de config/robot.yaml del 2026-10-17)
DX, WR, WL, DZ = 0.100, 0.045, 0.040, 0.030
L1, L2 = 0.090, 0.095
try:
    from parametros import cargar
    _P = cargar()
    if _P:
        _G = _P['geometria']
        DX, WR, WL, DZ, L1, L2 = _G['dx'], _G['wr'], _G['wl'], _G['dz'], _G['L1'], _G['L2']
except Exception:
    pass

SIGNOS = {'di': (1, 1), 'dd': (1, -1), 'ti': (-1, 1), 'td': (-1, -1)}   # (sx, sy)


def directa(pata, q):
    """Centro del pie en base_link para q = [abd, cadera, rodilla]."""
    sx, sy = SIGNOS[pata]
    th, q1, q2 = q
    # pie en el plano sagital de la pata, respecto al eje de cadera
    xs = L1 * math.sin(q1) + L2 * math.sin(q1 + q2)
    zs = -L1 * math.cos(q1) - L2 * math.cos(q1 + q2)
    # respecto al eje de abduccion, antes de girar = (xs, sy*WL, -DZ + zs); giro sy*th alrededor de x
    a = sy * th
    y0, z0 = sy * WL, -DZ + zs
    y = y0 * math.cos(a) - z0 * math.sin(a)
    z = y0 * math.sin(a) + z0 * math.cos(a)
    return (sx * DX + xs, sy * WR + y, z)


def inversa(pata, p):
    """[abd, cadera, rodilla] para llevar el centro del pie a p (base_link), rodilla hacia atras."""
    sx, sy = SIGNOS[pata]
    x, y, z = p[0] - sx * DX, p[1] - sy * WR, p[2]
    r2 = y * y + z * z - WL * WL
    if r2 <= 0:
        raise ValueError('el pie esta demasiado cerca del eje de abduccion')
    d = -math.sqrt(r2)                     # distancia vertical (negativa) en el plano de la pata
    a = math.atan2(z, y) - math.atan2(d, sy * WL)
    a = (a + math.pi) % (2 * math.pi) - math.pi
    th = sy * a
    zs = d + DZ
    c2 = (x * x + zs * zs - L1 * L1 - L2 * L2) / (2 * L1 * L2)
    if abs(c2) > 1:
        raise ValueError('el pie esta fuera del alcance de la pata')
    q2 = math.acos(c2)
    q1 = math.atan2(x, -zs) - math.atan2(L2 * math.sin(q2), L1 + L2 * math.cos(q2))
    return [th, q1, q2]


def _uso():
    print(__doc__)
    sys.exit(1)


if __name__ == '__main__':
    args = [a for a in sys.argv[1:] if not a.startswith('--ros-args')]
    if len(args) < 4 or args[0] not in SIGNOS:
        _uso()
    pata = args[0]
    try:
        if args[1] == '--inversa' and len(args) == 5:
            p = [float(v) for v in args[2:5]]
            q = inversa(pata, p)
            print(f'pie de {pata} en ({p[0]:.4f}, {p[1]:.4f}, {p[2]:.4f}) m -> '
                  f'q = [{q[0]:.4f}, {q[1]:.4f}, {q[2]:.4f}] rad '
                  f'([{math.degrees(q[0]):.2f}, {math.degrees(q[1]):.2f}, {math.degrees(q[2]):.2f}] grados)')
        elif len(args) == 4:
            q = [float(v) for v in args[1:4]]
            p = directa(pata, q)
            print(f'pie de {pata} con q = {q} rad: ({p[0]:.4f}, {p[1]:.4f}, {p[2]:.4f}) m en base_link')
            print('inversa de vuelta:', [round(v, 4) for v in inversa(pata, p)])
        else:
            _uso()
    except ValueError as e:
        print(f'Error: {e}')
        sys.exit(1)
