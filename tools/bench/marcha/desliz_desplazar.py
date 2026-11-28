"""En cada desplazar+esperar: cuánto se mueve (ángulos medidos) cada pie respecto de los otros tres.
Con los pies apoyados, eso solo puede ser resbalar (o la cinemática con error). En particular el pie que se
va a levantar, que al final queda casi sin carga."""
import csv
import sys

sys.path.insert(0, r"D:\Repos\ra-cuadrupedo\pi")
import cinematica as cin  # noqa: E402

PATAS = cin.PATAS                    # di dd ti td
for ruta in sys.argv[1:]:
    r = list(csv.DictReader(open(ruta, encoding="utf-8")))
    bloques = []
    for f in r:
        k = (f["fase"], f["pata"])
        if not bloques or bloques[-1][0] != k:
            bloques.append([k, []])
        bloques[-1][1].append(f)
    print("==", ruta[-22:])
    suma = {p: [0.0, 0.0] for p in PATAS}
    for i, ((fase, pata), filas) in enumerate(bloques):
        if fase != "desplazar":
            continue
        fin = bloques[i + 1][1][-1] if bloques[i + 1][0][0] == "esperar" else filas[-1]
        pies = []
        for f in (filas[0], fin):
            qm = [float(f[f"qm{k}"]) for k in range(1, 13)]
            pies.append(cin.pies(qm))
        lin = []
        for k, p in enumerate(PATAS):
            otros = [j for j in range(4) if j != k]
            rel = [[pies[t][k][e] - sum(pies[t][j][e] for j in otros) / 3 for e in range(2)] for t in (0, 1)]
            d = [1000 * (rel[1][e] - rel[0][e]) for e in range(2)]
            suma[p][0] += d[0]
            suma[p][1] += d[1]
            lin.append(f"{p.upper()}{'*' if p == pata else ' '}({d[0]:+4.1f},{d[1]:+4.1f})")
        print(f"  t {float(filas[0]['t']):5.1f} desplazar {pata}: " + " ".join(lin))
    print("  suma por pie (mm):", {p.upper(): (round(v[0], 1), round(v[1], 1)) for p, v in suma.items()})
