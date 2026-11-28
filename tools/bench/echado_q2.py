"""Pose de echado con el pie bajo la cadera para varios q2 maximos (pata 90/95, mecanismo D)."""
import math

L1, L2, PHI = 90.0, 95.0, 53.5          # mm, mm, grados (theta1 = q1 + q2 + 53,5)
BASE = 187.3 - 144.3                     # base_link sobre el eje de cadera (de pie: 0,1873 m y 0,1443 m)
K = 4096 / 360

for q2d in (145.2, 140.0, 138.0, 136.0):
    q2 = math.radians(q2d)
    q1 = math.atan2(-L2 * math.sin(q2), L1 + L2 * math.cos(q2))   # pie justo bajo la cadera
    q1d = math.degrees(q1)
    th = q1d + q2d + PHI
    h = L1 * math.cos(q1) + L2 * math.cos(q1 + q2)
    x = L1 * math.sin(q1) + L2 * math.sin(q1 + q2)
    cad, rod = round(2048 + K * q1d), round(2048 + K * (th - 90))
    print(f"q2 {q2d:5.1f} | q1 {q1d:7.2f} = {q1:.4f} rad, q2 = {q2:.4f} rad | th1 {th:6.2f} | "
          f"q1+q2 {q1d + q2d:5.1f} | cadera-pie {h:5.1f} mm (x {x:+.2f}) | base {h + BASE:5.1f} mm | "
          f"DI {cad}/{rod}  DD {4096 - cad}/{4096 - rod}")
