"""Al final de una marcha (ángulos medidos) frente a «de pie»: cuánto se movería cada pie respecto de la base
en la transición del arranque siguiente. Si los 4 se mueven igual, es el cuerpo que se traslada; la diferencia
entre ellos es lo que tienen que arrastrar."""
import csv
import math
import sys

sys.path.insert(0, r"D:\Repos\ra-cuadrupedo\pi")
import calibracion as cal  # noqa: E402
import cinematica as cin  # noqa: E402

q0 = cal.postura("de_pie")
P0 = cin.pies(q0)
for ruta in sys.argv[1:]:
    r = list(csv.DictReader(open(ruta, encoding="utf-8")))
    for nombre, f in (("inicio", r[0]), ("final", r[-1])):
        qm = [float(f[f"qm{k}"]) for k in range(1, 13)]
        P = cin.pies(qm)
        d = [[1000 * (a - b) for a, b in zip(p, p0)] for p, p0 in zip(P, P0)]
        media = [sum(v[j] for v in d) / 4 for j in range(3)]
        resto = [[v[j] - media[j] for j in range(3)] for v in d]
        desv = max(abs(a - b) for a, b in zip(qm, q0))
        print(f"{ruta[-14:-4]} {nombre}: desvío {math.degrees(desv):.1f}°; pies − de pie (mm) "
              + " ".join(f"{p.upper()}({v[0]:+.0f},{v[1]:+.0f},{v[2]:+.0f})" for p, v in zip(cin.PATAS, d))
              + f" | común ({media[0]:+.0f},{media[1]:+.0f},{media[2]:+.0f}) | resto máx. "
              + f"{max(math.hypot(v[0], v[1]) for v in resto):.0f} mm")
