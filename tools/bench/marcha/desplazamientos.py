"""Cuánto y hacia dónde se mueve el CoM (respecto de los pies, ángulos medidos) en cada fase de la marcha,
y la posición de cada pie respecto del CoM al final de cada fase."""
import csv
import math
import sys

import numpy as np

sys.path.insert(0, "/mnt/d/Repos/ra-cuadrupedo/pi")
import pinocchio as pin  # noqa: E402
from control_marcha import ControladorMarcha  # noqa: E402

c = ControladorMarcha()
m, d = c.modelo, c.datos
r = list(csv.DictReader(open(sys.argv[1], encoding="utf-8")))


def geo(f):
    q = pin.neutral(m)
    al, ca = math.radians(float(f["imu_alabeo"])), math.radians(float(f["imu_cabeceo"]))
    q[3:7] = pin.Quaternion(pin.rpy.rpyToMatrix(al, ca, 0.0)).coeffs()
    q[c.iq] = [float(f[f"qm{k}"]) for k in range(1, 13)]
    pin.forwardKinematics(m, d, q)
    pin.updateFramePlacements(m, d)
    P = np.array([d.oMf[fr].translation for fr in c.f_pies])
    return P, pin.centerOfMass(m, d, q)


bloques = []
for f in r:
    k = (f["fase"], f["pata"])
    if not bloques or bloques[-1][0] != k:
        bloques.append([k, []])
    bloques[-1][1].append(f)
print("fase           ΔCoM resp. de los pies (mm)   pies resp. del CoM al final (mm): DI DD TI TD")
for (fase, pata), filas in bloques:
    P0, c0 = geo(filas[0])
    P1, c1 = geo(filas[-1])
    # desplazamiento del CoM respecto de los pies que apoyan todo el bloque
    ap = [ch == "1" for ch in filas[0]["apoyos"]]
    d0 = c0[:2] - P0[ap, :2].mean(axis=0)
    d1 = c1[:2] - P1[ap, :2].mean(axis=0)
    dd = 1000 * (d1 - d0)
    rel = " ".join(f"({1000 * (P1[i, 0] - c1[0]):+5.0f},{1000 * (P1[i, 1] - c1[1]):+5.0f})" for i in range(4))
    print(f"{fase:9s} {pata:2s}  x {dd[0]:+5.1f} y {dd[1]:+5.1f}  t={float(filas[0]['t']):5.1f}  {rel}")
