import csv
import sys

r = list(csv.DictReader(open(sys.argv[1], encoding="utf-8")))
cada = int(sys.argv[2]) if len(sys.argv) > 2 else 25
prev = None
for i, f in enumerate(r):
    clave = (f["fase"], f["pata"])
    if clave != prev or i == len(r) - 1 or i % cada == 0:
        g = lambda k: float(f[k]) if f[k] not in ("", None) else float("nan")  # noqa: E731
        print(f"{g('t'):6.2f} {f['fase']:9s} {f['pata']:3s} {f['apoyos']} margen {g('margen_com_mm'):6.1f} "
              f"errpie {g('err_pie_mm'):5.1f} imu {g('imu_alabeo'):+6.1f} {g('imu_cabeceo'):+6.1f} "
              f"gt x {g('gt_x'):+.3f} y {g('gt_y'):+.3f} z {g('gt_z'):.3f} yaw {g('gt_guinada') * 57.3:+.1f} "
              f"toca {f['fsr_DI']}{f['fsr_DD']}{f['fsr_TI']}{f['fsr_TD']}")
    prev = clave
