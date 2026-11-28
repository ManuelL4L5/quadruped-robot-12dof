"""Compara las grabaciones de poses del panel (CSV de ~/ra_cuadrupedo/registros, firmware cuadrupedo v0.3).

Uso:  python analizar_poses.py <carpeta con los CSV>

Para cada grabación y articulación:
  - vibración = RMS de (posición - su promedio móvil de 7 muestras, 140 ms) durante el movimiento, en pasos;
  - lo mismo con la carga (en % del par máximo) y con el alabeo y el cabeceo de la IMU (en grados);
  - carga máxima y error final (posición final - objetivo de la pose).
El movimiento va desde que alguna articulación se aparta 3 pasos de su posición inicial hasta que
todas quedan a 3 pasos de su posición final. Guarda una figura comparativa en la misma carpeta.
"""
import csv
import glob
import os
import sys

import numpy as np

POSES_DI = {"de_pie": (2048, 1593, 2059), "agachado": (2048, 1429, 2219), "echado": (2048, 1258, 2344),
            "referencia": (2048, 2048, 2048)}
NOMBRES = ["DI abd", "DI cad", "DI rod", "DD abd", "DD cad", "DD rod",
           "TI abd", "TI cad", "TI rod", "TD abd", "TD cad", "TD rod"]


def objetivos(pose):
    a, c, r = POSES_DI[pose]
    p = []
    for pata in ("DI", "DD", "TI", "TD"):
        e = pata in ("DD", "TD")
        p += [a, 4096 - c if e else c, 4096 - r if e else r]
    return np.array(p)


def suavizar(x, n=7):
    k = np.ones(n) / n
    return np.convolve(np.pad(x, (n // 2, n // 2), mode="edge"), k, mode="valid")


def leer(ruta):
    with open(ruta, encoding="utf-8") as f:
        filas = list(csv.DictReader(f))
    t = np.array([float(r["t_ms"]) for r in filas])
    pos = np.array([[float(r[f"pos{i}"]) for i in range(1, 13)] for r in filas])
    carga = np.array([[float(r[f"carga{i}"]) / 10 for i in range(1, 13)] for r in filas])
    al = np.array([float(r["alabeo_grados"] or "nan") for r in filas])
    ca = np.array([float(r["cabeceo_grados"] or "nan") for r in filas])
    fsr = np.array([[float(r[f"fsr_{p}"]) for p in ("DI", "DD", "TI", "TD")] for r in filas])
    eventos = [r["evento"] for r in filas if r["evento"]]
    return t, pos, carga, al, ca, fsr, eventos


def analizar(ruta):
    nombre = os.path.basename(ruta)
    partes = nombre[:-4].split("_")
    ms = int(partes[-1][:-2])
    pose = "_".join(partes[2:-1])
    t, pos, carga, al, ca, fsr, eventos = leer(ruta)
    ok = np.all(pos > -9000, axis=1)
    t, pos, carga, al, ca, fsr = t[ok], pos[ok], carga[ok], al[ok], ca[ok], fsr[ok]
    ini, fin = pos[0], pos[-10:].mean(axis=0)
    mov = np.where(np.any(np.abs(pos - ini) > 3, axis=1))[0]
    quieto = np.where(np.all(np.abs(pos - fin) <= 3, axis=1))[0]
    i0 = mov[0] if len(mov) else 0
    i1 = quieto[quieto > i0][0] if len(quieto[quieto > i0]) else len(t) - 1
    sl = slice(i0, i1 + 1)
    vib_pos = np.array([np.sqrt(np.mean((pos[sl, j] - suavizar(pos[:, j])[sl]) ** 2)) for j in range(12)])
    vib_carga = np.array([np.sqrt(np.mean((carga[sl, j] - suavizar(carga[:, j])[sl]) ** 2)) for j in range(12)])
    vib_al = np.sqrt(np.nanmean((al[sl] - suavizar(np.nan_to_num(al))[sl]) ** 2))
    vib_ca = np.sqrt(np.nanmean((ca[sl] - suavizar(np.nan_to_num(ca))[sl]) ** 2))
    err = fin - objetivos(pose) if pose in POSES_DI else np.full(12, np.nan)
    return dict(nombre=nombre, pose=pose, ms=ms, dur_real=(t[i1] - t[i0]) / 1000, dt=np.median(np.diff(t)),
                recorrido=np.abs(fin - ini), vib_pos=vib_pos, vib_carga=vib_carga, vib_al=vib_al, vib_ca=vib_ca,
                carga_max=np.abs(carga).max(axis=0), err=err, eventos=eventos, t=t, pos=pos, carga=carga,
                i0=i0, i1=i1, fsr_fin=fsr[-10:].mean(axis=0), al_fin=np.nanmean(al[-10:]), ca_fin=np.nanmean(ca[-10:]))


def main():
    carpeta = sys.argv[1]
    res = [analizar(r) for r in sorted(glob.glob(os.path.join(carpeta, "*.csv")))]
    caderas_rodillas = [j for j in range(12) if j % 3 != 0]
    print(f"{'grabación':44} {'dur':>5} {'real':>5} {'dt':>4} | {'vib pos':>7} {'peor':>7} | {'vib carga':>9} | "
          f"{'carga máx':>9} | {'vib IMU al/ca':>13} | {'err fin máx':>11}")
    for r in res:
        vp = r["vib_pos"][caderas_rodillas]
        peor = caderas_rodillas[int(np.argmax(vp))]
        print(f"{r['nombre']:44} {r['ms'] / 1000:5.1f} {r['dur_real']:5.2f} {r['dt']:4.0f} | {vp.mean():7.2f} "
              f"{NOMBRES[peor]:>7} | {r['vib_carga'][caderas_rodillas].mean():9.2f} | {r['carga_max'].max():8.1f}% | "
              f"{r['vib_al']:5.2f}/{r['vib_ca']:5.2f}° | {np.nanmax(np.abs(r['err'])):11.0f}")
    print("\nVibración de posición por articulación [pasos RMS] (caderas y rodillas):")
    print(f"{'':44} " + " ".join(f"{NOMBRES[j]:>7}" for j in caderas_rodillas))
    for r in res:
        print(f"{r['nombre']:44} " + " ".join(f"{r['vib_pos'][j]:7.2f}" for j in caderas_rodillas))
    print("\nCarga máxima por articulación [%]:")
    print(f"{'':44} " + " ".join(f"{NOMBRES[j]:>7}" for j in range(12)))
    for r in res:
        print(f"{r['nombre']:44} " + " ".join(f"{r['carga_max'][j]:7.1f}" for j in range(12)))
    print("\nAl terminar: FSR [mV] DI/DD/TI/TD y alabeo/cabeceo [°]:")
    for r in res:
        f = r["fsr_fin"]
        print(f"{r['nombre']:44} {f[0]:5.0f} {f[1]:5.0f} {f[2]:5.0f} {f[3]:5.0f} | {r['al_fin']:+5.1f} {r['ca_fin']:+5.1f}")
    for r in res:
        if any("PARADA" in e or "rechaz" in e for e in r["eventos"]):
            print("Eventos en", r["nombre"], r["eventos"])

    # Figura: de pie a 5 s y a 2 s, rodillas y caderas de la DI y la TD
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    pares = [r for r in res if r["pose"] == "de_pie"]
    if pares:
        fig, ejes = plt.subplots(2, len(pares), figsize=(5.2 * len(pares), 6.4), squeeze=False)
        for k, r in enumerate(pares):
            tt = (r["t"] - r["t"][r["i0"]]) / 1000
            for j, c in ((1, "#2563eb"), (2, "#1e3a8a"), (10, "#c026d3"), (11, "#701a75")):
                ejes[0][k].plot(tt, r["pos"][:, j] - r["pos"][0, j], color=c, label=NOMBRES[j], lw=1.2)
                ejes[1][k].plot(tt, r["carga"][:, j], color=c, label=NOMBRES[j], lw=1.2)
            ejes[0][k].set_title(f"{r['pose'].replace('_', ' ')} en {r['ms'] / 1000:.0f} s ({r['nombre'][11:17]})")
            ejes[0][k].set_ylabel("posición desde el inicio [pasos]")
            ejes[1][k].set_ylabel("carga [%]")
            ejes[1][k].set_xlabel("tiempo desde que empieza a moverse [s]")
            for e in ejes[:, k]:
                e.grid(alpha=0.3)
                e.legend(fontsize=8)
        fig.tight_layout()
        salida = os.path.join(carpeta, "comparacion_de_pie.png")
        fig.savefig(salida, dpi=130)
        print("\nFigura:", salida)


if __name__ == "__main__":
    main()
