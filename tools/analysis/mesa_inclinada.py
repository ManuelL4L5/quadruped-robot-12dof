#!/usr/bin/env python3
"""Mesa inclinada: inclinación de la MESA (estimada) frente a la del CUERPO (IMU), a partir de un registro.

La mesa no tiene sensor: su inclinación se estima con la cinemática. Los 4 pies están sobre la mesa, así
que el plano de los pies (en el marco del cuerpo, con los ángulos mandados) da la mesa vista desde el
cuerpo; sumándole la inclinación del cuerpo que mide la IMU, queda la de la mesa respecto de la gravedad.

    python informe/mesa_inclinada.py registros/nivel_robot_nivelar_2026-11-18_230836.csv
"""
import csv
import math
import os
import sys

import numpy as np

RAIZ = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(RAIZ, "pi"))
import cinematica as cin  # noqa: E402


def rot(alabeo, cabeceo):
    ca, sa, cc, sc = math.cos(alabeo), math.sin(alabeo), math.cos(cabeceo), math.sin(cabeceo)
    return np.array([[cc, sc * sa, sc * ca], [0, ca, -sa], [-sc, cc * sa, cc * ca]])   # Ry(cabeceo)·Rx(alabeo)


def mesa(fila):
    """(alabeo, cabeceo) de la mesa respecto de la gravedad, en grados."""
    # los ángulos medidos si el registro los tiene (desde el 18-11 a la noche); si no, los mandados
    clave = "qm" if fila.get("qm1") not in (None, "") else "q"
    q = [float(fila[f"{clave}{i}"]) for i in range(1, 13)]
    P = np.array(cin.pies(q))
    n = np.cross(P[1] - P[2], P[0] - P[3])     # normal del plano de los pies (marco del cuerpo)
    n = n / np.linalg.norm(n) * (1 if np.cross(P[1] - P[2], P[0] - P[3])[2] > 0 else -1)
    R = rot(math.radians(float(fila["imu_alabeo"])), math.radians(float(fila["imu_cabeceo"])))
    nw = R @ n                                  # normal de la mesa en el mundo
    return math.degrees(math.atan2(nw[1], nw[2])) * -1, math.degrees(math.atan2(-nw[0], math.hypot(nw[1], nw[2]))) * -1


def leer(ruta):
    with open(ruta, newline="") as f:
        filas = [r for r in csv.DictReader(f) if r["control"] == "1"]
    t = np.array([float(r["t"]) for r in filas])
    cuerpo = np.array([[float(r["imu_alabeo"]), float(r["imu_cabeceo"])] for r in filas])
    m = np.array([mesa(r) for r in filas])
    return t, cuerpo, m


def suave(x, n=10):
    return np.convolve(x, np.ones(n) / n, mode="same")


if __name__ == "__main__":
    t, cuerpo, m = leer(sys.argv[1])
    for k, nombre in ((0, "alabeo"), (1, "cabeceo")):
        cs, ms = suave(cuerpo[:, k]), suave(m[:, k])
        print(f"{nombre}: mesa de {ms.min():+.1f}° a {ms.max():+.1f}°; cuerpo de {cs.min():+.1f}° a {cs.max():+.1f}° "
              f"(|error| medio {np.mean(np.abs(cs)):.2f}°)")
    print("\n   t    mesa (alabeo, cabeceo)   cuerpo (alabeo, cabeceo)")
    for i in range(0, len(t), 100):
        print(f"{t[i]:5.1f}   {suave(m[:, 0])[i]:+6.1f} {suave(m[:, 1])[i]:+6.1f}            "
              f"{suave(cuerpo[:, 0])[i]:+6.2f} {suave(cuerpo[:, 1])[i]:+6.2f}")
