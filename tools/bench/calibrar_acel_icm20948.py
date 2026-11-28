# Calibración del acelerómetro del ICM-20948 con las 6 tomas de promedio_icm20948.py.
#
# Uso:  python calibrar_acel_icm20948.py salida/icm20948_t1_*.csv ... salida/icm20948_t6_*.csv
#
# Modelo por eje:  a_corregida = (a_leida - sesgo) / escala
# Ajusta los 6 parámetros para que |a_corregida| = 1 g en todas las tomas
# (Gauss-Newton). No supone que el cuerpo estuviera perfectamente plano en
# cada cara: solo que estaba quieto.

import csv
import sys

import numpy as np

medias = []
for ruta in sys.argv[1:]:
    with open(ruta, encoding="utf-8") as f:
        filas = [[float(x) for x in r[:3]] for r in list(csv.reader(f, delimiter=";"))[1:]]
    medias.append(np.mean(filas, axis=0))
m = np.array(medias)

# Arranque: sesgo y escala de los extremos de cada eje
sesgo = (m.max(axis=0) + m.min(axis=0)) / 2
escala = (m.max(axis=0) - m.min(axis=0)) / 2
p = np.concatenate([sesgo, escala])

for _ in range(50):
    b, s = p[:3], p[3:]
    u = (m - b) / s
    r = np.linalg.norm(u, axis=1) - 1
    n = np.linalg.norm(u, axis=1, keepdims=True)
    J = np.hstack([-(u / n) / s, -(u / n) * u / s])
    paso = np.linalg.lstsq(J, -r, rcond=None)[0]
    p = p + paso
    if np.max(np.abs(paso)) < 1e-9:
        break

b, s = p[:3], p[3:]
print("Sesgo [g]:   X {:+.4f}  Y {:+.4f}  Z {:+.4f}".format(*b))
print("Escala:      X {:.4f}  Y {:.4f}  Z {:.4f}".format(*s))
print()
print("Toma                         |a| leída   |a| corregida")
for ruta, fila in zip(sys.argv[1:], m):
    nombre = ruta.replace("\\", "/").split("/")[-1]
    print(f"{nombre:<44} {np.linalg.norm(fila):.4f}      {np.linalg.norm((fila - b) / s):.4f}")
