#!/usr/bin/env python3
"""Manda una postura a las 12 articulaciones (ejemplo minimo de control cinematico).

    ros2 run ra_cuadrupedo_description pose.py de_pie
    ros2 run ra_cuadrupedo_description pose.py echado --tiempo 3
    ros2 run ra_cuadrupedo_description pose.py 0 -0.70 1.35        # [abd cadera rodilla] en rad, las 4 patas igual
    ros2 run ra_cuadrupedo_description pose.py <12 valores>        # en el orden de los IDs: di, dd, ti, td

Las posturas con nombre estan en config/robot.yaml (poses). Antes de mandar, comprueba los limites
del URDF y el limite acoplado del mecanismo de rodilla (cadera + rodilla); si alguno no se cumple,
no manda nada (salvo con --forzar).

Trayectoria: los PIES van en linea recta desde donde estan hasta donde quedan en la postura pedida,
con un perfil de minimo tiron (arranca y frena suave), y cada punto se pasa a angulos con la
cinematica inversa. Asi los pies apoyados no se arrastran ni el cuerpo se balancea. Si esa recta
saliera de los limites, se interpola directamente en angulos (--articular lo fuerza).

Usa la ACCION /joint_trajectory_controller/follow_joint_trajectory: el controlador confirma que
recibio la meta y avisa si se llego (tolerancia de 0,05 rad) o no. Para mandar muchas consignas
seguidas (por ejemplo a 50 Hz) conviene el topico /joint_trajectory_controller/joint_trajectory.
"""
import argparse
import math
import sys
import time

import rclpy
from builtin_interfaces.msg import Duration
from control_msgs.action import FollowJointTrajectory
from rclpy.action import ActionClient
from rclpy.node import Node
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectoryPoint

from cinematica_pata import directa, inversa
from parametros import cargar

PATAS = ('di', 'dd', 'ti', 'td')
TIPOS = ('abd', 'cadera', 'rodilla')
ARTICULACIONES = [f'{p}_{a}_joint' for p in PATAS for a in TIPOS]

P = cargar() or {}
POSES = P.get('poses', {'de_pie': [0.0, -0.6981, 1.3528], 'agachado': [0.0, -0.95, 1.85],
                        'echado': [0.0, -1.2125, 2.3038]})
LIMITES = P.get('limites', {'abd': [-0.4608, 0.4608], 'cadera': [-1.7453, 0.7854], 'rodilla': [0.7854, 2.3038]})
LIM_TIBIA = [math.radians(v) for v in P.get('rodilla_d', {}).get('limite_tibia_grados', [-13.5, 86.5])]


def problemas(q):
    """Lista de limites que no se cumplen para q (12 valores en el orden de ARTICULACIONES)."""
    malos = []
    for i, nombre in enumerate(ARTICULACIONES):
        lo, hi = LIMITES[TIPOS[i % 3]]
        if not lo <= q[i] <= hi:
            malos.append(f'{nombre} = {q[i]:.4f} fuera de [{lo}, {hi}]')
    for k, p in enumerate(PATAS):
        s = q[3 * k + 1] + q[3 * k + 2]
        if not LIM_TIBIA[0] <= s <= LIM_TIBIA[1]:
            malos.append(f'{p}: cadera + rodilla = {s:.4f} fuera de [{LIM_TIBIA[0]:.4f}, {LIM_TIBIA[1]:.4f}] '
                         '(limite del mecanismo de rodilla)')
    return malos


def esperar(nodo, futuro, segundos):
    rclpy.spin_until_future_complete(nodo, futuro, timeout_sec=segundos)
    return futuro.result() if futuro.done() else None


def minimo_tiron(tau):
    """Perfil de minimo tiron: 0 -> 1 con velocidad y aceleracion nulas en los extremos."""
    return 10 * tau ** 3 - 15 * tau ** 4 + 6 * tau ** 5


def postura_actual(nodo, segundos=3.0):
    """Lee /joint_states una vez y devuelve los 12 angulos en el orden de ARTICULACIONES (o None)."""
    leido = {}
    sub = nodo.create_subscription(JointState, '/joint_states', lambda m: leido.update(zip(m.name, m.position)), 10)
    t0 = time.time()
    while not all(a in leido for a in ARTICULACIONES) and time.time() - t0 < segundos:
        rclpy.spin_once(nodo, timeout_sec=0.05)
    nodo.destroy_subscription(sub)
    return [leido[a] for a in ARTICULACIONES] if all(a in leido for a in ARTICULACIONES) else None


def trayectoria(q0, q1, duracion, articular=False):
    """Lista de (t, posiciones) de q0 a q1. Pies en linea recta (por defecto) o interpolacion articular."""
    n = max(20, int(duracion * 50))
    taus = [k / n for k in range(1, n + 1)]          # sin el punto t = 0 (es la postura actual)
    puntos = []
    cartesiana = not articular
    if cartesiana:
        try:
            p0 = [directa(p, q0[3 * k:3 * k + 3]) for k, p in enumerate(PATAS)]
            p1 = [directa(p, q1[3 * k:3 * k + 3]) for k, p in enumerate(PATAS)]
            for tau in taus:
                s = minimo_tiron(tau)
                q = []
                for k, p in enumerate(PATAS):
                    q += inversa(p, [a + s * (b - a) for a, b in zip(p0[k], p1[k])])
                if problemas(q):
                    raise ValueError('la recta de los pies sale de los limites')
                puntos.append((tau * duracion, q))
            puntos[-1] = (duracion, list(q1))            # terminar exactamente en lo pedido
        except ValueError:
            cartesiana, puntos = False, []
    if not cartesiana:
        for tau in taus:
            s = minimo_tiron(tau)
            puntos.append((tau * duracion, [a + s * (b - a) for a, b in zip(q0, q1)]))
    return puntos, cartesiana


def a_mensaje(puntos):
    """Puntos de trayectoria con velocidades por diferencias centradas (nula al final)."""
    salida = []
    for i, (t, q) in enumerate(puntos):
        if i < len(puntos) - 1:
            (ta, qa) = puntos[i - 1] if i > 0 else (0.0, q)
            (tb, qb) = puntos[i + 1]
            v = [(b - a) / (tb - ta) for a, b in zip(qa, qb)]
        else:
            v = [0.0] * len(q)
        pt = JointTrajectoryPoint()
        pt.positions, pt.velocities = list(q), v
        s = int(t)
        pt.time_from_start = Duration(sec=s, nanosec=int((t - s) * 1e9))
        salida.append(pt)
    return salida


def main():
    ap = argparse.ArgumentParser(description='Manda una postura a las 12 articulaciones')
    ap.add_argument('pose', nargs='+', help=f'{" | ".join(POSES)} | 3 angulos (rad) | 12 angulos (rad)')
    ap.add_argument('--tiempo', type=float, default=2.0, help='segundos para llegar')
    ap.add_argument('--forzar', action='store_true', help='mandar aunque no se cumplan los limites')
    ap.add_argument('--articular', action='store_true',
                    help='interpolar en angulos en vez de llevar los pies en linea recta')
    args, ros_args = ap.parse_known_args()

    if len(args.pose) == 1:
        if args.pose[0] not in POSES:
            print(f'Postura desconocida "{args.pose[0]}". Opciones: {", ".join(POSES)}, o 3 o 12 angulos en rad.')
            return 1
        q = list(POSES[args.pose[0]]) * 4
    elif len(args.pose) in (3, 12):
        try:
            v = [float(x) for x in args.pose]
        except ValueError:
            print('Los angulos tienen que ser numeros (en rad).')
            return 1
        q = v * 4 if len(v) == 3 else v
    else:
        print(f'Hacen falta 3 angulos (iguales en las 4 patas) o 12 (uno por articulacion); diste {len(args.pose)}.')
        return 1
    malos = problemas(q)
    if malos:
        print('La postura no cumple los limites:\n  ' + '\n  '.join(malos))
        if not args.forzar:
            print('No se manda nada (usa --forzar para mandarla igual).')
            return 1

    rclpy.init(args=ros_args)
    nodo = Node('pose')
    log = nodo.get_logger()
    cliente = ActionClient(nodo, FollowJointTrajectory, '/joint_trajectory_controller/follow_joint_trajectory')
    codigo = 1
    try:
        if not cliente.wait_for_server(timeout_sec=10.0):
            log.error('No responde el controlador: ¿esta corriendo la simulacion?')
            return 1
        meta = FollowJointTrajectory.Goal()
        meta.trajectory.joint_names = ARTICULACIONES
        q0 = postura_actual(nodo)
        if q0 is None:
            log.warn('No llega /joint_states: se manda solo el punto final')
            punto = JointTrajectoryPoint()
            punto.positions = q
            s = int(args.tiempo)
            punto.time_from_start = Duration(sec=s, nanosec=int((args.tiempo - s) * 1e9))
            meta.trajectory.points, modo = [punto], 'un solo punto'
        else:
            puntos, cartesiana = trayectoria(q0, q, args.tiempo, args.articular)
            meta.trajectory.points = a_mensaje(puntos)
            modo = 'pies en linea recta' if cartesiana else 'interpolacion articular'
        respuesta = esperar(nodo, cliente.send_goal_async(meta), 10.0)
        if respuesta is None or not respuesta.accepted:
            log.error('El controlador rechazo la meta (mira el log de la simulacion)')
            return 1
        log.info(f'Postura {args.pose} en {args.tiempo} s ({modo}): {[round(x, 4) for x in q[:3]]} (rad) '
                 f'{"en las 4 patas" if q == q[:3] * 4 else "(12 valores)"}')
        resultado = esperar(nodo, respuesta.get_result_async(), args.tiempo + 10.0)
        if resultado is None:
            log.error('No llego el resultado a tiempo')
        elif resultado.result.error_code == FollowJointTrajectory.Result.SUCCESSFUL:
            log.info('Postura alcanzada')
            codigo = 0
        else:
            log.error(f'No se alcanzo la postura: {resultado.result.error_string}')
    finally:
        nodo.destroy_node()
        rclpy.shutdown()
    return codigo


if __name__ == '__main__':
    sys.exit(main())
