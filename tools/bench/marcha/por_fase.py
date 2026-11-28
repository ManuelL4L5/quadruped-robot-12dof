"""Peor inclinación filtrada y carga por tipo de fase (robot real), y altura mandada del pie libre al final del paso."""
import csv
import sys
from collections import defaultdict

r = list(csv.DictReader(open(sys.argv[1], encoding="utf-8")))
peor = defaultdict(float)
carga = defaultdict(float)
for f in r:
    k = f["fase"]
    peor[k] = max(peor[k], abs(float(f["imu_alabeo"])), abs(float(f["imu_cabeceo"])))
    if f["carga_max"]:
        carga[k] = max(carga[k], float(f["carga_max"]))
print("peor inclinación (°):", {k: round(v, 1) for k, v in peor.items()})
print("carga máx. (%):", {k: round(v, 1) for k, v in carga.items()})
# inclinación al empezar y al terminar cada asentar
prev = None
for i, f in enumerate(r):
    if f["fase"] == "asentar" and (prev is None or prev["fase"] != "asentar"):
        j = i
        while j + 1 < len(r) and r[j + 1]["fase"] == "asentar":
            j += 1
        a0 = (float(prev["imu_alabeo"]), float(prev["imu_cabeceo"]))
        mx = max(max(abs(float(r[k]["imu_alabeo"])), abs(float(r[k]["imu_cabeceo"]))) for k in range(i, j + 1))
        print(f"  t {float(f['t']):5.1f} asentar {f['pata']}: antes {a0[0]:+.1f}/{a0[1]:+.1f}°, peor {mx:.1f}°, "
              f"carga {max(float(r[k]['carga_max'] or 0) for k in range(i, j + 1)):.1f} %")
    prev = f
