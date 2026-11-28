"""Cuánto avanza cada pie en su paso (respecto de los otros tres, ángulos mandados y medidos), y la distancia
entre pies delanteros y traseros a lo largo de la marcha."""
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
NOM = ("DI", "DD", "TI", "TD")


def pies(f, clave):
    q = pin.neutral(m)
    al, ca = math.radians(float(f["imu_alabeo"])), math.radians(float(f["imu_cabeceo"]))
    q[3:7] = pin.Quaternion(pin.rpy.rpyToMatrix(al, ca, 0.0)).coeffs()
    q[c.iq] = [float(f[f"{clave}{k}"]) for k in range(1, 13)]
    pin.forwardKinematics(m, d, q)
    pin.updateFramePlacements(m, d)
    return np.array([d.oMf[fr].translation for fr in c.f_pies])


bloques = []
for f in r:
    k = (f["fase"], f["pata"])
    if not bloques or bloques[-1][0] != k:
        bloques.append([k, []])
    bloques[-1][1].append(f)
avances = {p: [] for p in NOM}
for i, ((fase, pata), filas) in enumerate(bloques):
    if fase != "paso":
        continue
    # del final del «esperar»/«desplazar» anterior al final del «asentar» siguiente
    f0 = bloques[i - 1][1][-1]
    f1 = bloques[i + 1][1][-1] if i + 1 < len(bloques) else filas[-1]
    k = ("di", "dd", "ti", "td").index(pata)
    otros = [j for j in range(4) if j != k]
    linea = []
    for clave in ("q", "qm"):
        P0, P1 = pies(f0, clave), pies(f1, clave)
        a = 1000 * ((P1[k, :2] - P1[otros, :2].mean(axis=0)) - (P0[k, :2] - P0[otros, :2].mean(axis=0)))
        linea.append(a)
    avances[NOM[k]].append(linea[1][0])
    P1 = pies(f1, "qm")
    largo_izq = 1000 * (P1[0, 0] - P1[2, 0])
    largo_der = 1000 * (P1[1, 0] - P1[3, 0])
    print(f"t {float(filas[0]['t']):5.1f}  paso {NOM[k]}: avance mandado x {linea[0][0]:+5.1f} y {linea[0][1]:+5.1f} | "
          f"medido x {linea[1][0]:+5.1f} y {linea[1][1]:+5.1f} mm   distancia delante–detrás (medida): "
          f"izq {largo_izq:.0f} der {largo_der:.0f} mm")
print("promedio medido por pata (mm):", {p: round(float(np.mean(v)), 1) for p, v in avances.items() if v})
