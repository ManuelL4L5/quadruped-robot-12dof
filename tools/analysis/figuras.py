#!/usr/bin/env python3
"""Figuras del informe y de la presentación del cuadrúpedo, a partir de los registros CSV.

    python informe/figuras.py            # todas, en informe/figuras/*.png
    python informe/figuras.py rampa      # solo las que contienen «rampa» en el nombre

Registros: registros/*.csv (robot real, copiados de ~/ra_cuadrupedo/registros de la Pi) y
registros/gazebo/*.csv (simulación). Cada figura dice de qué registro sale; si se graba una corrida
nueva para el video, se cambia aquí el nombre del archivo y se vuelve a generar.
"""
import csv
import math
import os
import sys

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
from matplotlib.ticker import FuncFormatter  # noqa: E402

RAIZ = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
REG = os.path.join(RAIZ, "registros")
SAL = os.path.join(RAIZ, "informe", "figuras")
os.makedirs(SAL, exist_ok=True)

# ---------------------------------------------------------------- estilo
AZUL, NARANJA, GRIS, VERDE, ROJO, MORADO = "#1f5fa8", "#e07b1a", "#7a7a7a", "#2e8b57", "#c0392b", "#7d3c98"
PIE_COLOR = {"DI": AZUL, "DD": ROJO, "TI": VERDE, "TD": NARANJA}
plt.rcParams.update({"font.size": 9.5, "axes.grid": True, "grid.alpha": 0.3, "axes.spines.top": False,
                     "axes.spines.right": False, "figure.dpi": 100, "savefig.dpi": 200, "legend.fontsize": 8.5,
                     "legend.framealpha": 0.9, "font.family": "DejaVu Sans"})
coma = FuncFormatter(lambda v, _: f"{v:g}".replace(".", ","))


def ejes_coma(ax):
    ax.xaxis.set_major_formatter(coma)
    ax.yaxis.set_major_formatter(coma)


def leer(nombre, carpeta=REG):
    # los CSV salen de la Pi y del WSL en UTF-8 (en Windows, sin esto «°» se leía como «Â°»)
    with open(os.path.join(carpeta, nombre), newline="", encoding="utf-8") as f:
        return list(csv.DictReader(f))


def num(v):
    try:
        return float(v)
    except (TypeError, ValueError):
        return math.nan


def col(filas, k):
    return [num(f.get(k)) for f in filas]


def media_movil(x, n=10):
    sal, acc = [], []
    for v in x:
        acc.append(v)
        if len(acc) > n:
            acc.pop(0)
        sal.append(sum(acc) / len(acc))
    return sal


def inclinacion(ax_, ay_, az_):
    return math.degrees(math.atan2(ay_, az_)), math.degrees(math.atan2(-ax_, math.hypot(ay_, az_)))


def guardar(fig, nombre, fuente):
    fig.text(0.995, 0.005, f"Registro: {fuente}", ha="right", va="bottom", fontsize=6.5, color=GRIS)
    fig.tight_layout(rect=(0, 0.02, 1, 1))
    ruta = os.path.join(SAL, nombre)
    fig.savefig(ruta)
    plt.close(fig)
    print("  ", os.path.relpath(ruta, RAIZ))


def tramos_sombreados(ax, filas, clave="tramo", colores=("#f2f2f2", "#ffffff")):
    """Sombrea los tramos de una prueba (columna «tramo») y pone su nombre arriba."""
    t = col(filas, "t")
    nombres = [f[clave] for f in filas]
    ini = 0
    k = 0
    for i in range(1, len(filas) + 1):
        if i == len(filas) or nombres[i] != nombres[ini]:
            ax.axvspan(t[ini], t[i - 1], color=colores[k % 2], zorder=0)
            ax.text((t[ini] + t[i - 1]) / 2, 1.0, nombres[ini].strip(), transform=ax.get_xaxis_transform(),
                    ha="center", va="bottom", fontsize=7, color="#444")
            ini, k = i, k + 1


# ---------------------------------------------------------------- figuras
def f01_objetivos_continuos():
    """Firmware v0.4: objetivo mandado a 50 Hz frente a la posición leída (cadera y rodilla DI)."""
    fuente = "continuo_2026-11-18_174101.csv"
    fs = leer(fuente)
    fs = [f for f in fs if num(f["t"]) <= 12.6]
    t = col(fs, "t")
    g = 360 / 4096
    o2, p2 = col(fs, "obj2"), col(fs, "pos2")
    o3, p3 = col(fs, "obj3"), col(fs, "pos3")
    fig, ax = plt.subplots(figsize=(7.2, 3.0))
    ax.plot(t, [(v - o2[0]) * g for v in o2], color=GRIS, ls="--", lw=1.2, label="cadera DI: objetivo (orden T)")
    ax.plot(t, [(v - o2[0]) * g for v in p2], color=AZUL, lw=1.4, label="cadera DI: medida")
    ax.plot(t, [(v - o3[0]) * g for v in o3], color=GRIS, ls=":", lw=1.2, label="rodilla DI: objetivo")
    ax.plot(t, [(v - o3[0]) * g for v in p3], color=NARANJA, lw=1.4, label="rodilla DI: medida")
    ax.set_xlabel("tiempo (s)")
    ax.set_ylabel("ángulo del servo respecto del inicio (°)")
    ax.set_title("Objetivos continuos a 50 Hz: las 4 caderas ±5° (la rodilla acompaña por el mecanismo D)")
    ax.legend(loc="lower left", ncol=2)
    ejes_coma(ax)
    guardar(fig, "f01_objetivos_continuos.png", fuente)


def _tramos_base(fuente):
    fs = leer(fuente)
    a0 = [f for f in fs[:25]]
    ref = inclinacion(*[sum(num(f[k]) for f in a0) / len(a0) for k in ("ax", "ay", "az")])
    return fs, ref


def f02_lazo_abierto():
    """Fase 2: inclinación pedida a la cinemática frente a la medida por la IMU (sin realimentación)."""
    fuente = "base_robot_2026-11-18_182515.csv"
    fs, ref = _tramos_base(fuente)
    fig, axs = plt.subplots(1, 2, figsize=(7.4, 2.9), sharey=True)
    for ax, gdl, j, nombre in ((axs[0], "alabeo", 0, "Alabeo"), (axs[1], "cabeceo", 1, "Cabeceo")):
        seg = [f for f in fs if f["gdl"] == gdl]
        t0 = num(seg[0]["t"])
        t = [num(f["t"]) - t0 for f in seg]
        pedido = [math.degrees(num(f[f"base_{gdl}"])) for f in seg]
        imu = [inclinacion(num(f["ax"]), num(f["ay"]), num(f["az"]))[j] - ref[j] for f in seg]
        ax.plot(t, pedido, color=GRIS, ls="--", lw=1.3, label="pedido")
        ax.plot(t, imu, color=AZUL, lw=0.6, alpha=0.35)
        ax.plot(t, media_movil(imu), color=AZUL, lw=1.4, label="IMU (media de 0,2 s)")
        ax.set_title(f"{nombre}: ±6° en lazo abierto")
        ax.set_xlabel("tiempo (s)")
        ejes_coma(ax)
    axs[0].set_ylabel("inclinación del cuerpo (°)")
    axs[0].legend(loc="lower left")
    guardar(fig, "f02_lazo_abierto.png", fuente)


def f03_lazo_cerrado():
    """Fase 3: inclinación pedida respecto del mundo frente a la IMU, con el HQP y la IMU en el lazo."""
    fuente = "nivel_robot_inclinar_2026-11-18_190457.csv"
    fs = leer(fuente)
    t = col(fs, "t")
    fig, axs = plt.subplots(2, 1, figsize=(7.4, 4.4), sharex=True)
    for ax, k, nombre in ((axs[0], "cabeceo", "Cabeceo"), (axs[1], "alabeo", "Alabeo")):
        tramos_sombreados(ax, fs) if ax is axs[0] else None
        ax.plot(t, col(fs, f"obj_{k}"), color=GRIS, ls="--", lw=1.3, label="objetivo")
        imu = col(fs, f"imu_{k}")
        ax.plot(t, imu, color=AZUL, lw=0.6, alpha=0.3)
        ax.plot(t, media_movil(imu), color=AZUL, lw=1.4, label="IMU (media de 0,2 s)")
        ax.set_ylabel(f"{nombre} (°)")
        ejes_coma(ax)
    axs[0].legend(loc="upper right")
    axs[1].set_xlabel("tiempo (s)")
    fig.suptitle("Lazo cerrado con la IMU: inclinaciones de ±5° respecto del suelo", fontsize=10)
    guardar(fig, "f03_lazo_cerrado.png", fuente)


def _mesetas_abierto(fuente):
    fs, ref = _tramos_base(fuente)
    res = {}
    for gdl, j in (("alabeo", 0), ("cabeceo", 1)):
        seg = [f for f in fs if f["gdl"] == gdl]
        a = max(abs(num(f[f"base_{gdl}"])) for f in seg)
        for s in (1, -1):
            m = [f for f in seg if abs(num(f[f"base_{gdl}"]) - s * a) < 1e-9]
            m = m[len(m) // 2:]
            med = sum(inclinacion(num(f["ax"]), num(f["ay"]), num(f["az"]))[j] - ref[j] for f in m) / len(m)
            res[(gdl, s)] = (math.degrees(s * a), med)
    return res


def _mesetas_cerrado(fuente):
    fs = leer(fuente)
    res = {}
    for gdl in ("alabeo", "cabeceo"):
        for s in (1, -1):
            nombre = f"{gdl} {'+' if s > 0 else '−'}5°"
            m = [f for f in fs if f["tramo"].strip() == nombre][-50:]
            res[(gdl, s)] = (5.0 * s, sum(num(f[f"imu_{gdl}"]) for f in m) / len(m))
    return res


def f04_comparacion():
    """Error relativo en las mesetas: lazo abierto (fase 2) frente a lazo cerrado (fase 3)."""
    ab = _mesetas_abierto("base_robot_2026-11-18_182515.csv")
    ce = _mesetas_cerrado("nivel_robot_inclinar_2026-11-18_190457.csv")
    claves = [("alabeo", 1), ("alabeo", -1), ("cabeceo", 1), ("cabeceo", -1)]
    etiquetas = ["alabeo +", "alabeo −", "cabeceo +", "cabeceo −"]
    e_ab = [100 * abs(ab[k][1] - ab[k][0]) / abs(ab[k][0]) for k in claves]
    e_ce = [100 * abs(ce[k][1] - ce[k][0]) / abs(ce[k][0]) for k in claves]
    fig, ax = plt.subplots(figsize=(6.4, 2.9))
    x = range(len(claves))
    b1 = ax.bar([i - 0.19 for i in x], e_ab, 0.36, color=GRIS, label="lazo abierto (±6°, fase 2)")
    b2 = ax.bar([i + 0.19 for i in x], e_ce, 0.36, color=AZUL, label="lazo cerrado con la IMU (±5°, fase 3)")
    for barras in (b1, b2):
        for b in barras:
            ax.text(b.get_x() + b.get_width() / 2, b.get_height() + 0.2, f"{b.get_height():.1f}".replace(".", ","),
                    ha="center", va="bottom", fontsize=7.5)
    ax.set_xticks(list(x), etiquetas)
    ax.set_ylabel("error en la meseta (% de lo pedido)")
    ax.set_title("Error de inclinación del cuerpo, medido con la IMU")
    ax.set_ylim(0, max(e_ab + e_ce) * 1.45)   # espacio para la leyenda sobre las barras
    ax.legend(loc="upper center", ncol=2)
    ax.yaxis.set_major_formatter(coma)
    guardar(fig, "f04_comparacion_abierto_cerrado.png",
            "base_robot_2026-11-18_182515.csv y nivel_robot_inclinar_2026-11-18_190457.csv")
    return ab, ce


def f05_perturbacion():
    """Robot real: inclinación en lazo abierto y recuperación al encender el control."""
    fuente = "nivel_robot_perturbacion_2026-11-18_190316.csv"
    fs = leer(fuente)
    t = col(fs, "t")
    fig, ax = plt.subplots(figsize=(7.2, 3.0))
    tramos_sombreados(ax, fs)
    for k, c, nombre in (("alabeo", AZUL, "alabeo"), ("cabeceo", NARANJA, "cabeceo")):
        v = col(fs, f"imu_{k}")
        ax.plot(t, v, color=c, lw=0.6, alpha=0.3)
        ax.plot(t, media_movil(v), color=c, lw=1.5, label=f"{nombre} (IMU)")
    ax.axhline(0, color=GRIS, lw=0.8, ls="--")
    ax.set_xlabel("tiempo (s)")
    ax.set_ylabel("inclinación (°)")
    ax.set_title("Perturbación de 4° y 5° en lazo abierto y recuperación con el HQP (robot real)")
    ax.legend(loc="upper right")
    ejes_coma(ax)
    guardar(fig, "f05_perturbacion_robot.png", fuente)


def f06_rampa_gazebo():
    """Gazebo: nivelación sobre una rampa de 10° de frente y de costado (IMU y pose real)."""
    casos = (("nivel_gazebo_nivelar_2026-11-18_184845.csv", "cabeceo", "De frente a la rampa (cabeceo)"),
             ("nivel_gazebo_nivelar_2026-11-18_185402.csv", "alabeo", "De costado (alabeo)"))
    fig, axs = plt.subplots(1, 2, figsize=(7.4, 2.9), sharey=True)
    for ax, (fuente, k, titulo) in zip(axs, casos):
        fs = leer(fuente, os.path.join(REG, "gazebo"))
        t = col(fs, "t")
        ax.plot(t, col(fs, f"real_{k}"), color=NARANJA, lw=1.6, label="pose real (Gazebo)")
        ax.plot(t, col(fs, f"imu_{k}"), color=AZUL, lw=1.0, ls="--", label="IMU")
        ax.axhline(0, color=GRIS, lw=0.8, ls=":")
        ax.set_title(titulo)
        ax.set_xlabel("tiempo (s)")
        ejes_coma(ax)
    axs[0].set_ylabel("inclinación (°)")
    axs[0].legend(loc="upper right")
    fig.suptitle("Gazebo: el robot apoyado sobre una rampa de 10° se nivela con la IMU", fontsize=10)
    guardar(fig, "f06_rampa_gazebo.png", "registros/gazebo/nivel_gazebo_nivelar_2026-11-18_184845.csv y _185402.csv")


def f07_tope_giro():
    """Gazebo: efecto del tope de giro (8°/s) en la rampa de 10°: sobrepaso de 2,5° frente a 0,25°."""
    fig, ax = plt.subplots(figsize=(6.4, 2.8))
    for fuente, c, nombre in (("nivel_gazebo_nivelar_2026-11-18_184655.csv", GRIS, "sin tope de giro"),
                              ("nivel_gazebo_nivelar_2026-11-18_184845.csv", AZUL, "con tope de 8°/s")):
        fs = leer(fuente, os.path.join(REG, "gazebo"))
        ax.plot(col(fs, "t"), col(fs, "real_cabeceo"), color=c, lw=1.5, label=nombre)
    ax.axhline(0, color=GRIS, lw=0.8, ls=":")
    ax.set_xlim(0, 5)
    ax.set_xlabel("tiempo (s)")
    ax.set_ylabel("cabeceo real (°)")
    ax.set_title("Rampa de 10° en Gazebo: el tope de giro evita el sobrepaso")
    ax.legend(loc="upper right")
    ejes_coma(ax)
    guardar(fig, "f07_tope_de_giro_gazebo.png", "registros/gazebo/nivel_gazebo_nivelar_2026-11-18_184655.csv y _184845.csv")


def f08_margen_com():
    """Margen del centro de masa al borde del polígono de apoyo durante las inclinaciones (robot)."""
    fuente = "nivel_robot_inclinar_2026-11-18_190457.csv"
    fs = leer(fuente)
    fig, ax = plt.subplots(figsize=(7.2, 2.6))
    tramos_sombreados(ax, fs)
    ax.plot(col(fs, "t"), col(fs, "margen_com_mm"), color=VERDE, lw=1.5, label="margen del CoM")
    ax.axhline(15, color=ROJO, lw=1.0, ls="--", label="margen mínimo impuesto (15 mm)")
    ax.set_ylim(0, 100)
    ax.set_xlabel("tiempo (s)")
    ax.set_ylabel("distancia al borde (mm)")
    ax.set_title("El centro de masa se mantiene dentro del polígono de apoyo", pad=16)
    ax.legend(loc="lower right")
    ejes_coma(ax)
    guardar(fig, "f08_margen_com.png", fuente)


def f09_fsr_inclinaciones():
    """FSR de los 4 pies durante las inclinaciones: DD se descarga sin despegarse (criterio de 3 apoyos)."""
    fuente = "nivel_robot_inclinar_2026-11-18_192114.csv"
    fs = leer(fuente)
    t = col(fs, "t")
    fig, ax = plt.subplots(figsize=(7.2, 3.0))
    tramos_sombreados(ax, fs)
    for p in ("DI", "DD", "TI", "TD"):
        ax.plot(t, col(fs, f"fsr_{p}"), color=PIE_COLOR[p], lw=1.3, label=p)
    ax.axhline(150, color=GRIS, lw=1.0, ls="--", label="umbral «bajada» (150 mV)")
    ax.set_xlabel("tiempo (s)")
    ax.set_ylabel("FSR (mV)")
    ax.set_title("Carga en los pies durante las inclinaciones de ±5° (robot real)")
    ax.legend(loc="lower left", ncol=5)
    ejes_coma(ax)
    guardar(fig, "f09_fsr_inclinaciones.png", fuente)


def f10_parada_contacto():
    """Parada por pérdida de contacto al levantar el robot."""
    fuente = "nivel_robot_contacto_2026-11-18_193119.csv"
    fs = [f for f in leer(fuente) if num(f["t"]) >= 7.0]
    t = col(fs, "t")
    fig, axs = plt.subplots(2, 1, figsize=(7.2, 3.6), sharex=True, gridspec_kw={"height_ratios": [3, 1.2]})
    for p in ("DI", "DD", "TI", "TD"):
        axs[0].plot(t, col(fs, f"fsr_{p}"), color=PIE_COLOR[p], lw=1.4, label=p)
    axs[0].axhline(150, color=GRIS, lw=1.0, ls="--", label="umbral «bajada»")
    apoyos = [sum(int(num(f[f"apoyo_{p}"])) for p in ("DI", "DD", "TI", "TD")) for f in fs]
    axs[1].step(t, apoyos, where="post", color=MORADO, lw=1.6)
    axs[1].axhline(3, color=ROJO, lw=1.0, ls="--")
    axs[1].set_ylim(1.5, 4.5)
    axs[1].set_ylabel("pies con carga")
    t_par = [num(f["t"]) for f in fs if f["tramo"].startswith("PARADA")]
    for ax in axs:
        if t_par:
            ax.axvline(t_par[0], color=ROJO, lw=1.2)
        ejes_coma(ax)
    if t_par:
        axs[0].text(t_par[0], 0.95, " parada", color=ROJO, transform=axs[0].get_xaxis_transform(), va="top", fontsize=8)
    axs[0].set_ylabel("FSR (mV)")
    axs[0].legend(loc="lower left", ncol=5)
    axs[1].set_xlabel("tiempo (s)")
    axs[0].set_title("Parada al levantar el robot: se detiene con menos de 3 pies con carga")
    guardar(fig, "f10_parada_por_contacto.png", fuente)


def f11_cargas():
    """Carga máxima de los 12 servos en las corridas (el firmware para todo al 45 %)."""
    corridas = (("base_robot_2026-11-18_182515.csv", "fase 2: base en lazo abierto"),
                ("nivel_robot_perturbacion_2026-11-18_190316.csv", "fase 3: perturbación"),
                ("nivel_robot_inclinar_2026-11-18_190457.csv", "fase 3: inclinaciones"))
    fig, ax = plt.subplots(figsize=(6.4, 2.6))
    nombres, maximos = [], []
    for fuente, nombre in corridas:
        c = [v for v in col(leer(fuente), "carga_max") if not math.isnan(v)]
        nombres.append(nombre)
        maximos.append(max(c))
    b = ax.barh(nombres, maximos, color=AZUL)
    for r, v in zip(b, maximos):
        ax.text(v + 0.5, r.get_y() + r.get_height() / 2, f"{v:.1f} %".replace(".", ","), va="center", fontsize=8)
    ax.axvline(45, color=ROJO, lw=1.0, ls="--")
    ax.text(44.5, 1.02, "parada del firmware (45 %)", color=ROJO, transform=ax.get_xaxis_transform(), fontsize=7.5,
            ha="right")
    ax.set_xlim(0, 50)
    ax.set_xlabel("carga máxima de los servos (% del par máximo)")
    ax.invert_yaxis()
    ax.xaxis.set_major_formatter(coma)
    guardar(fig, "f11_cargas_servos.png", "base_robot_2026-11-18_182515.csv, nivel_robot_*_190316.csv y _190457.csv")


def f12_mesa_inclinada():
    """Robot real sobre una mesa que se inclina a mano (toma 4b del video): mesa estimada frente a cuerpo."""
    sys.path.insert(0, os.path.join(RAIZ, "informe"))
    import mesa_inclinada as mi
    fuente = "nivel_robot_nivelar_2026-11-18_232201.csv"
    t, cuerpo, m = mi.leer(os.path.join(REG, fuente))
    fig, axs = plt.subplots(2, 1, figsize=(7.2, 4.0), sharex=True, gridspec_kw={"height_ratios": [2.2, 1]})
    for ax, k, nombre in ((axs[0], 1, "cabeceo"), (axs[1], 0, "alabeo")):
        ms, cs = mi.suave(m[:, k]), mi.suave(cuerpo[:, k], 5)
        if k == 1:
            inc = abs(ms) > 2
            bordes = [i for i in range(1, len(t)) if inc[i] != inc[i - 1]]
            ini = 0 if inc[0] else None
            for b in bordes:
                if ini is None:
                    ini = b
                else:
                    if t[b] - t[ini] > 0.5:
                        ax.axvspan(t[ini], t[b], color=MORADO, alpha=0.07, lw=0)
                    ini = None
        ax.plot(t, ms, color=MORADO, lw=1.5, label="mesa (estimada con la cinemática y la IMU)")
        ax.plot(t, cs, color=AZUL, lw=1.3, label="cuerpo (IMU)")
        ax.axhline(0, color=GRIS, lw=0.8, ls="--")
        ax.set_ylabel(f"{nombre} (°)")
        ejes_coma(ax)
    axs[0].set_ylim(-7, 7)
    axs[1].set_ylim(-3, 3)
    axs[0].legend(loc="lower left", ncol=2)
    axs[1].set_xlabel("tiempo (s)")
    axs[0].set_title("Mesa inclinada a mano: el cuerpo se queda cerca de 0° (robot real, toma del video)")
    guardar(fig, "f12_mesa_inclinada.png", fuente)


def f13_inclinaciones_10():
    """Inclinaciones de ±10° (toma del video): objetivo, robot real y Gazebo, cada uno con su IMU."""
    rob = leer("nivel_robot_inclinar_2026-11-18_230037.csv")
    gz = leer("nivel_gazebo_inclinar_2026-11-18_230230.csv", os.path.join(REG, "gazebo"))
    fig, axs = plt.subplots(2, 1, figsize=(7.2, 4.2), sharex=True)
    for ax, k in zip(axs, ("cabeceo", "alabeo")):
        tramos_sombreados(ax, rob) if k == "cabeceo" else None
        ax.plot(col(rob, "t"), col(rob, f"obj_{k}"), color=GRIS, lw=1.3, ls="--", label="objetivo")
        ax.plot(col(gz, "t"), media_movil(col(gz, f"imu_{k}"), 5), color=NARANJA, lw=1.4, label="Gazebo (IMU)")
        ax.plot(col(rob, "t"), media_movil(col(rob, f"imu_{k}"), 5), color=AZUL, lw=1.4, label="robot real (IMU)")
        ax.set_ylabel(f"{k} (°)")
        ax.set_ylim(-12.5, 12.5)
        ejes_coma(ax)
    axs[1].legend(loc="lower left", ncol=3)
    axs[1].set_xlabel("tiempo (s)")
    guardar(fig, "f13_inclinaciones_10_robot_gazebo.png",
            "nivel_robot_inclinar_2026-11-18_230037.csv y gazebo/nivel_gazebo_inclinar_2026-11-18_230230.csv")


FIGURAS = [f01_objetivos_continuos, f02_lazo_abierto, f03_lazo_cerrado, f04_comparacion, f05_perturbacion,
           f06_rampa_gazebo, f07_tope_giro, f08_margen_com, f09_fsr_inclinaciones, f10_parada_contacto, f11_cargas,
           f12_mesa_inclinada, f13_inclinaciones_10]

if __name__ == "__main__":
    filtro = sys.argv[1] if len(sys.argv) > 1 else ""
    print(f"Figuras en {os.path.relpath(SAL, RAIZ)}:")
    for f in FIGURAS:
        if filtro in f.__name__:
            try:
                r = f()
                if f is f04_comparacion:
                    ab, ce = r
                    print("     mesetas lazo abierto:", {k: tuple(round(v, 2) for v in x) for k, x in ab.items()})
                    print("     mesetas lazo cerrado:", {k: tuple(round(v, 2) for v in x) for k, x in ce.items()})
            except FileNotFoundError as ex:
                print(f"   FALTA el registro de {f.__name__}: {ex.filename}")
