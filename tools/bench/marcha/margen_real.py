"""Margen del CoM en el triángulo de apoyo con los ángulos MEDIDOS (qm) frente a los mandados (q),
con la inclinación filtrada de la IMU. También la altura de cada pie respecto del plano de los apoyos."""
import csv
import math
import sys

import numpy as np

sys.path.insert(0, "/mnt/d/Repos/ra-cuadrupedo/pi" if sys.platform != "win32" else r"D:\Repos\ra-cuadrupedo\pi")
import pinocchio as pin  # noqa: E402
from control_marcha import ControladorMarcha, margen_poligono  # noqa: E402

c = ControladorMarcha()
m, d = c.modelo, c.datos
r = list(csv.DictReader(open(sys.argv[1], encoding="utf-8")))
desde = float(sys.argv[2]) if len(sys.argv) > 2 else 0.0
cada = int(sys.argv[3]) if len(sys.argv) > 3 else 5


def geo(qa, al, ca):
    q = pin.neutral(m)
    q[3:7] = pin.Quaternion(pin.rpy.rpyToMatrix(al, ca, 0.0)).coeffs()
    q[c.iq] = qa
    pin.forwardKinematics(m, d, q)
    pin.updateFramePlacements(m, d)
    P = np.array([d.oMf[f].translation for f in c.f_pies])
    return P, pin.centerOfMass(m, d, q)


for i, f in enumerate(r):
    t = float(f["t"])
    if t < desde or (i % cada and i != len(r) - 1) or f["qm1"] == "":
        continue
    al, ca = math.radians(float(f["imu_alabeo"])), math.radians(float(f["imu_cabeceo"]))
    apoyos = [ch == "1" for ch in f["apoyos"]]
    out = []
    for clave in ("q", "qm"):
        qa = np.array([float(f[f"{clave}{k}"]) for k in range(1, 13)])
        P, com = geo(qa, al, ca)
        sop = [P[j, :2] for j in range(4) if apoyos[j]]
        mg = margen_poligono(com[:2], sop) if len(sop) >= 3 else float("nan")
        out.append((mg, P, com))
    # altura del pie libre (medido) sobre el plano de los 3 apoyos (medido)
    alt = ""
    if not all(apoyos):
        P = out[1][1]
        A = np.array([[P[j, 0], P[j, 1], 1.0] for j in range(4) if apoyos[j]])
        a_, b_, d_ = np.linalg.solve(A, np.array([P[j, 2] for j in range(4) if apoyos[j]]))
        k = apoyos.index(False)
        alt = f" pie libre {1000 * (P[k, 2] - (a_ * P[k, 0] + b_ * P[k, 1] + d_)):+5.1f} mm"
    dcom = 1000 * (out[1][2][:2] - out[0][2][:2])
    print(f"{t:5.2f} {f['fase']:9s} {f['pata']:2s} {f['apoyos']} margen mandado {1000 * out[0][0]:6.1f} medido {1000 * out[1][0]:6.1f} mm"
          f"  CoM med−mand ({dcom[0]:+5.1f},{dcom[1]:+5.1f}) mm{alt}  imu {float(f['imu_alabeo']):+5.1f} {float(f['imu_cabeceo']):+5.1f}")
