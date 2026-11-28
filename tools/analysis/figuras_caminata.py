#!/usr/bin/env python3
"""Figuras de la marcha y el trote (24-11), con el mismo estilo que informe/figuras.py.

    python informe/figuras_caminata.py      → informe/figuras/f14_*.png … f17_*.png

Registros: registros/24-11_todas/*.csv (las 51 corridas del robot del 24-11, copiadas de la Pi con SHA-256) y
registros/gazebo/*.csv. Fotos de las medidas: videos/tomas_24-11/*.jpeg.
"""
import os
import sys

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
from PIL import Image  # noqa: E402

AQUI = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, AQUI)
from figuras import AZUL, NARANJA, GRIS, VERDE, ROJO, SAL, REG, leer, col, ejes_coma, coma  # noqa: E402

DIA = os.path.join(REG, "24-11_todas")
RAIZ = os.path.dirname(AQUI)

# Corridas de 16 medios ciclos con la configuración final (0,6 s, apoyo doble 25 %, pasos de 4 cm, giro y giro-b
# de 1 mm), según la bitácora 2026-11-24-03:
SIN_LAZO = [("175925", ""), ("180105", ""), ("180445", "sin volver"), ("181052", "giro-fin*"),
            ("181359", "giro-fin*")]   # *giro-fin solo cambia el último medio paso
CON_LAZO = [("182215", "kp 1,2"), ("182447", "kp 1,2"), ("182604", "kp 0,8"), ("190302", "kp 1"), ("190801", "kp 1"),
            ("192734", "kp 1, otro suelo"), ("192909", "kp 1, otro suelo"), ("193743", "kp 1, toma 1")]


def registro(sello):
    return leer(f"trote_robot_2026-11-24_{sello}.csv", DIA)


def giro_final(sello):
    return col(registro(sello), "guinada_imu")[-1]


def f14_rumbo():
    """Rumbo final sin lazo y con lazo, y dos trazas de guiñada (una de cada)."""
    fig, (a, b) = plt.subplots(1, 2, figsize=(9.2, 3.4), gridspec_kw={"width_ratios": [1, 1.5]})
    sin = [giro_final(s) for s, _ in SIN_LAZO]
    con = [giro_final(s) for s, _ in CON_LAZO]
    a.axhspan(-3, 3, color=VERDE, alpha=0.08, lw=0)
    a.scatter([0] * len(sin), sin, s=42, color=GRIS, zorder=3, label="sin lazo")
    a.scatter([1] * len(con), con, s=42, color=AZUL, zorder=3, label="con lazo (giroscopio)")
    a.set_xticks([0, 1], [f"sin lazo\n({len(sin)} corridas)", f"con lazo\n({len(con)} corridas)"])
    a.set_xlim(-0.6, 1.6)
    a.axhline(0, color="black", lw=0.8)
    a.set_ylabel("giro al terminar (°, + = izquierda)")
    a.set_title("Rumbo al final de 16 medios ciclos", fontsize=10)
    a.yaxis.set_major_formatter(coma)   # en x van los nombres
    for s, (et, c) in (("181359", ("sin lazo (+14,1°)", GRIS)), ("190801", ("con lazo (−0,3°)", AZUL))):
        f = registro(s)
        b.plot(col(f, "t"), col(f, "guinada_imu"), color=c, lw=1.4, label=et)
    f = registro("190801")
    b2 = b.twinx()
    b2.step(col(f, "t"), col(f, "giro_lazo_mm"), color=NARANJA, lw=1.0, alpha=0.8, where="post")
    b2.set_ylabel("corrección del lazo (mm)", color=NARANJA)
    b2.tick_params(axis="y", colors=NARANJA)
    b2.set_ylim(-8, 8)
    b2.grid(False)
    b.axhline(0, color="black", lw=0.8)
    b.set_xlabel("tiempo (s)")
    b.set_ylabel("giro (°), giroscopio integrado")
    b.set_title("Guiñada durante el trote", fontsize=10)
    b.legend(loc="upper left")
    ejes_coma(b)
    fig.tight_layout()
    fig.savefig(os.path.join(SAL, "f14_rumbo_lazo_cerrado.png"))
    plt.close(fig)
    print("f14:", ", ".join(f"{v:+.1f}" for v in sin), "|", ", ".join(f"{v:+.1f}" for v in con))


def f15_avance():
    """Distancia medida en el robot (cinta) frente a Gazebo y a lo nominal de la trayectoria."""
    tomas = [("Trote\n16 medios", 38, 36.2, 60), ("Trote\n32 medios", 84, 73.0, 124),
             ("Hacia atrás\n16 medios", 64, 28.9, 60), ("Marcha estática\n3 ciclos", 12, 14.3, 15)]
    fig, ax = plt.subplots(figsize=(7.6, 3.2))
    x = range(len(tomas))
    w = 0.26
    ax.bar([i - w for i in x], [t[3] for t in tomas], w, color="#d9d4ca", label="nominal (trayectoria)")
    ax.bar(list(x), [t[2] for t in tomas], w, color=NARANJA, label="Gazebo")
    ax.bar([i + w for i in x], [t[1] for t in tomas], w, color=AZUL, label="robot real (cinta)")
    for i, t in enumerate(tomas):
        for dx, v in ((-w, t[3]), (0, t[2]), (w, t[1])):
            ax.text(i + dx, v + 1.5, f"{v:g}".replace(".", ","), ha="center", fontsize=8)
    ax.set_xticks(list(x), [t[0] for t in tomas])
    ax.set_ylabel("distancia (cm)")
    ax.set_title("Distancia recorrida en las tomas filmadas del 24-11", fontsize=10)
    ax.legend(loc="upper right")
    ax.set_ylim(0, 140)
    ax.yaxis.set_major_formatter(coma)   # en x van los nombres
    fig.tight_layout()
    fig.savefig(os.path.join(SAL, "f15_distancias_robot_gazebo.png"))
    plt.close(fig)


def f16_medidas():
    """Las cinco fotos de la cinta al terminar cada toma (recortadas al centro)."""
    nombres = [("toma1_trote16_193743", "Trote 16: 38 cm"), ("toma2_trote32_194110", "Trote 32: 84 cm"),
               ("toma3_trote32_angulo2_195011", "Trote 32 (otro ángulo): 84 cm"),
               ("toma4_marcha_194545", "Marcha estática: 12 cm"), ("toma5_atras_203519", "Hacia atrás: 64 cm")]
    fig, axs = plt.subplots(1, 5, figsize=(10, 2.5))
    for ax, (n, et) in zip(axs, nombres):
        im = Image.open(os.path.join(RAIZ, "videos", "tomas_24-11", n + ".jpeg"))
        im.thumbnail((900, 900))
        ax.imshow(im)
        ax.set_title(et, fontsize=8.5)
        ax.axis("off")
    fig.tight_layout()
    fig.savefig(os.path.join(SAL, "f16_fotos_medidas.png"))
    plt.close(fig)


def f17_inclinacion_trote():
    """Alabeo y cabeceo del robot y de Gazebo en el trote filmado (toma 1)."""
    r = leer("tomas_24-11/trote_robot_2026-11-24_193743_BUENA.csv")
    g = leer("gazebo/trote_gazebo_2026-11-24_210239.csv")
    fig, axs = plt.subplots(1, 2, figsize=(9.2, 2.9), sharex=True)
    for ax, c, et in ((axs[0], "imu_alabeo", "alabeo (°)"), (axs[1], "imu_cabeceo", "cabeceo (°)")):
        ax.plot(col(g, "t"), col(g, c), color=NARANJA, lw=1.1, label="Gazebo")
        ax.plot(col(r, "t"), col(r, c), color=AZUL, lw=1.3, label="robot real")
        ax.set_ylabel(et + ", IMU filtrada")
        ax.set_xlabel("tiempo (s)")
        ax.set_ylim(-14, 14)
        ejes_coma(ax)
    axs[0].legend(loc="lower left", ncol=2)
    fig.suptitle("Trote de 16 medios ciclos (toma 1): inclinación del cuerpo", fontsize=10)
    fig.tight_layout()
    fig.savefig(os.path.join(SAL, "f17_inclinacion_trote.png"))
    plt.close(fig)


if __name__ == "__main__":
    f14_rumbo()
    f15_avance()
    f16_medidas()
    f17_inclinacion_trote()
    print("listo:", SAL)
