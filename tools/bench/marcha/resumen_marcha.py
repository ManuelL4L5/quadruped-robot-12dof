import csv
import math
import sys

r = list(csv.DictReader(open(sys.argv[1], encoding="utf-8")))
g = lambda f, k: float(f[k]) if f[k] != "" else float("nan")  # noqa: E731
ga = [math.degrees(g(f, "gt_alabeo")) for f in r if f["gt_alabeo"] != ""]
gc = [math.degrees(g(f, "gt_cabeceo")) for f in r if f["gt_cabeceo"] != ""]
ia = [g(f, "imu_alabeo") for f in r]
ic = [g(f, "imu_cabeceo") for f in r]
print(f"inclinación REAL (Gazebo): alabeo {min(ga):+.1f}..{max(ga):+.1f}°, cabeceo {min(gc):+.1f}..{max(gc):+.1f}°")
print(f"IMU sin filtrar:           alabeo {min(ia):+.1f}..{max(ia):+.1f}°, cabeceo {min(ic):+.1f}..{max(ic):+.1f}°")
# por fase: peor inclinación real
fases = {}
for f in r:
    k = (f["fase"], f["pata"])
    a = max(abs(math.degrees(g(f, "gt_alabeo"))), abs(math.degrees(g(f, "gt_cabeceo"))))
    fases.setdefault(k, []).append(a)
print("peor inclinación real por tipo de fase:", {f"{k[0]} {k[1]}": round(max(v), 1) for k, v in fases.items()})
x0, x1 = g(r[0], "gt_x"), g(r[-1], "gt_x")
y0, y1 = g(r[0], "gt_y"), g(r[-1], "gt_y")
yaw = [math.degrees(g(f, "gt_guinada")) for f in r]
print(f"avance {100 * (x1 - x0):.1f} cm en x, {100 * (y1 - y0):+.1f} cm en y; guiñada {min(yaw):+.1f}..{max(yaw):+.1f}° (final {yaw[-1]:+.1f}°)")
