#!/usr/bin/env python3
"""Revision del modelo sin abrir Gazebo: masas, centro de masas de pie y cinematica.

    ros2 run ra_cuadrupedo_description revisar_modelo.py

1. Genera el URDF con xacro y lo recorre (sin dependencias raras: solo xml y numpy).
2. Masa de cada eslabon y total; centro de masas del robot de pie y su altura sobre el suelo.
3. Compara la posicion del pie que da el URDF con cinematica_pata.directa en 2000 posturas al
   azar, y comprueba que inversa(directa(q)) = q.
"""
import math
import os
import random
import subprocess
import sys
import xml.etree.ElementTree as ET

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from cinematica_pata import directa, inversa  # noqa: E402
from parametros import cargar  # noqa: E402

PATAS = ('di', 'dd', 'ti', 'td')
_P = cargar() or {}
DE_PIE = _P.get('poses', {}).get('de_pie', [0.0, -0.6981, 1.3528])
R_PIE = _P.get('geometria', {}).get('r_pie', 0.013)


def urdf_texto():
    from ament_index_python.packages import get_package_share_directory
    xacro = os.path.join(get_package_share_directory('ra_cuadrupedo_description'), 'urdf',
                         'ra_cuadrupedo.urdf.xacro')
    return subprocess.run(['xacro', xacro, 'gazebo:=false'], check=True, capture_output=True,
                          text=True).stdout


def rot(rpy):
    r, p, y = rpy
    rx = np.array([[1, 0, 0], [0, math.cos(r), -math.sin(r)], [0, math.sin(r), math.cos(r)]])
    ry = np.array([[math.cos(p), 0, math.sin(p)], [0, 1, 0], [-math.sin(p), 0, math.cos(p)]])
    rz = np.array([[math.cos(y), -math.sin(y), 0], [math.sin(y), math.cos(y), 0], [0, 0, 1]])
    return rz @ ry @ rx


def eje_angulo(eje, a):
    k = np.asarray(eje, float) / np.linalg.norm(eje)
    K = np.array([[0, -k[2], k[1]], [k[2], 0, -k[0]], [-k[1], k[0], 0]])
    return np.eye(3) + math.sin(a) * K + (1 - math.cos(a)) * K @ K


def vec(e, attr, defecto='0 0 0'):
    return np.array([float(v) for v in (e.get(attr) if e is not None and e.get(attr) else defecto).split()])


class Modelo:
    def __init__(self, texto):
        raiz = ET.fromstring(texto)
        self.links = {l.get('name'): l for l in raiz.findall('link')}
        self.joints = {}
        self.padre = {}
        for j in raiz.findall('joint'):
            hijo = j.find('child').get('link')
            o = j.find('origin')
            self.joints[hijo] = dict(nombre=j.get('name'), tipo=j.get('type'), padre=j.find('parent').get('link'),
                                     xyz=vec(o, 'xyz'), rpy=vec(o, 'rpy'),
                                     eje=vec(j.find('axis'), 'xyz', '1 0 0'))

    def pose(self, link, q):
        """(R, p) del eslabon en base_link; q = dict nombre_articulacion -> angulo."""
        if link == 'base_link':
            return np.eye(3), np.zeros(3)
        j = self.joints[link]
        R0, p0 = self.pose(j['padre'], q)
        R = R0 @ rot(j['rpy'])
        p = p0 + R0 @ j['xyz']
        if j['tipo'] == 'revolute':
            R = R @ eje_angulo(j['eje'], q.get(j['nombre'], 0.0))
        return R, p

    def masas(self):
        out = {}
        for nombre, l in self.links.items():
            i = l.find('inertial')
            if i is None:
                continue
            out[nombre] = (float(i.find('mass').get('value')), vec(i.find('origin'), 'xyz'))
        return out


def main():
    m = Modelo(urdf_texto())
    q_pie = {f'{p}_{a}_joint': v for p in PATAS for a, v in zip(('abd', 'cadera', 'rodilla'), DE_PIE)}

    print('Masas por eslabon (kg):')
    total, momento = 0.0, np.zeros(3)
    for nombre, (masa, cm) in sorted(m.masas().items()):
        R, p = m.pose(nombre, q_pie)
        total += masa
        momento += masa * (p + R @ cm)
        print(f'  {nombre:16s} {masa:.4f}')
    cm = momento / total
    _, pie = m.pose('di_pie', q_pie)
    suelo = pie[2] - R_PIE
    print(f'Masa total: {total:.4f} kg')
    print(f'Centro de masas de pie: ({cm[0]*1000:.1f}, {cm[1]*1000:.1f}, {cm[2]*1000:.1f}) mm en base_link; '
          f'{(cm[2] - suelo)*1000:.1f} mm sobre el suelo. base_link a {-suelo*1000:.1f} mm del suelo.')

    random.seed(1)
    err_d = err_i = 0.0
    for _ in range(2000):
        pata = random.choice(PATAS)
        q = [random.uniform(-0.45, 0.45), random.uniform(-1.6, 0.7), random.uniform(0.8, 2.5)]
        qd = {f'{pata}_abd_joint': q[0], f'{pata}_cadera_joint': q[1], f'{pata}_rodilla_joint': q[2]}
        _, p_urdf = m.pose(f'{pata}_pie', qd)
        p_cin = np.array(directa(pata, q))
        err_d = max(err_d, float(np.linalg.norm(p_urdf - p_cin)))
        err_i = max(err_i, float(np.max(np.abs(np.array(inversa(pata, p_cin)) - q))))
    print(f'Cinematica: URDF frente a cinematica_pata.directa, error maximo {err_d*1000:.2e} mm (2000 posturas)')
    print(f'            inversa(directa(q)) - q, error maximo {err_i:.2e} rad')


if __name__ == '__main__':
    main()
