"""Altura real de cada pie en Gazebo (pose verdadera de la base + ángulos medidos) frente a lo que cree el modelo
(ángulos mandados, base a nivel)."""
import csv
import math
import sys

sys.path.insert(0, r"D:\Repos\ra-cuadrupedo\pi")
import cinematica as cin  # noqa: E402

r = list(csv.DictReader(open(sys.argv[1], encoding="utf-8")))
cada = int(sys.argv[2]) if len(sys.argv) > 2 else 10
prev = None
for i, f in enumerate(r):
    if f["qm1"] == "" or f["gt_alabeo"] == "":
        continue
    clave = (f["fase"], f["pata"])
    if not (clave != prev or i % cada == 0 or i == len(r) - 1):
        prev = clave
        continue
    prev = clave
    qm = [float(f[f"qm{k}"]) for k in range(1, 13)]
    qc = [float(f[f"q{k}"]) for k in range(1, 13)]
    R = cin.rotacion(float(f["gt_alabeo"]), float(f["gt_cabeceo"]), float(f["gt_guinada"]))
    base = [float(f["gt_x"]), float(f["gt_y"]), float(f["gt_z"])]
    z_real = []
    for p in cin.pies(qm):
        w = [base[j] + sum(R[j][k] * p[k] for k in range(3)) for j in range(3)]
        z_real.append(1000 * (w[2] - cin.R_PIE))
    z_mod = [1000 * (p[2] - min(q[2] for q in cin.pies(qc))) for p in cin.pies(qc)]
    dif = [max(abs(a - b) for a, b in zip(qm[3 * k:3 * k + 3], qc[3 * k:3 * k + 3])) for k in range(4)]
    print(f"{float(f['t']):6.2f} {f['fase']:9s} {f['pata']:3s} {f['apoyos']}  z real (mm) "
          + " ".join(f"{p.upper()}{z:+5.1f}" for p, z in zip(cin.PATAS, z_real))
          + "  | z modelo " + " ".join(f"{z:+5.1f}" for z in z_mod)
          + "  | mand−med (°) " + " ".join(f"{math.degrees(d):4.1f}" for d in dif)
          + f"  toca {f['fsr_DI']}{f['fsr_DD']}{f['fsr_TI']}{f['fsr_TD']}  incl {float(f['gt_alabeo']) * 57.3:+.1f} {float(f['gt_cabeceo']) * 57.3:+.1f}")
