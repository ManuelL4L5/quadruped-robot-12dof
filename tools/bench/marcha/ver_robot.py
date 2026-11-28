"""Marcha en el robot: FSR por pie, carga, error mandado−medido por pata (°) e IMU filtrada."""
import csv
import math
import sys

r = list(csv.DictReader(open(sys.argv[1], encoding="utf-8")))
desde = float(sys.argv[2]) if len(sys.argv) > 2 else 0.0
cada = int(sys.argv[3]) if len(sys.argv) > 3 else 5
PATAS = ("di", "dd", "ti", "td")
for i, f in enumerate(r):
    t = float(f["t"])
    if t < desde or (i % cada and i != len(r) - 1):
        continue
    q = [float(f[f"q{k}"]) for k in range(1, 13)]
    qm = [float(f[f"qm{k}"]) if f[f"qm{k}"] != "" else float("nan") for k in range(1, 13)]
    err = []
    for k in range(4):
        e = [math.degrees(qm[3 * k + j] - q[3 * k + j]) for j in range(3)]
        err.append("/".join(f"{v:+4.1f}" for v in e))
    print(f"{t:5.2f} {f['fase']:9s} {f['pata']:2s} {f['apoyos']} fsr " + " ".join(f"{p.upper()}{int(float(f['fsr_' + p.upper()])):5d}" for p in PATAS)
          + f" carga {f['carga_max']:>5s} imu {float(f['imu_alabeo']):+5.1f} {float(f['imu_cabeceo']):+5.1f} margen {float(f['margen_com_mm']):6.1f}"
          + "  med−mand " + "  ".join(f"{p.upper()} {e}" for p, e in zip(PATAS, err)))
