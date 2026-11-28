#!/usr/bin/env python3
"""Videos combinados para la presentación: celular | Gazebo | gráficas, alineados con la marca.

    python informe/video_combinado.py inclinaciones   # o: perturbacion, mesa, de_pie, todos

Salida: videos/combinado_<toma>.mp4 (1920×1080, 30 cuadros por segundo, H.264, sin audio) y
videos/combinado_<toma>_portada.png (un cuadro representativo, para la portada del video en el PPT).

Tiempos: todo se dibuja en el tiempo del registro del robot (t = 0 al empezar la marca).
  - celular: t_video = t + DESFASE (de informe/marca.py: la bajada de 1 cm medida en el video);
  - Gazebo: cada cuadro de la cámara trae su tiempo simulado; t = t_sim − t_abs(0) del registro de Gazebo
    (las dos corridas siguen la misma secuencia por tiempo, cada una con su reloj).
"""
import csv
import os
import subprocess
import sys

import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
from matplotlib.patches import Rectangle  # noqa: E402
from matplotlib.transforms import Affine2D  # noqa: E402
from PIL import Image, ImageDraw, ImageFont  # noqa: E402

RAIZ = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(RAIZ, "informe"))
import mesa_inclinada as mi  # noqa: E402

FPS = 30
W, H = 1920, 1080
AZUL, NARANJA, GRIS, MORADO = "#1f5fa8", "#e07b1a", "#666666", "#7d3c98"
FUENTE = r"C:\Windows\Fonts\arial.ttf"
FUENTE_N = r"C:\Windows\Fonts\arialbd.ttf"

V, REG = os.path.join(RAIZ, "videos"), os.path.join(RAIZ, "registros")
TOMAS = {
    "inclinaciones": dict(
        celular="celular_2_inclinaciones.MOV", desfase=22.433,
        robot="nivel_robot_inclinar_2026-11-18_230037.csv",
        gazebo="gazebo/nivel_gazebo_inclinar_2026-11-18_230230.csv",
        gz_video="2026-11-18_225954_inclinar_gazebo",
        titulo="Inclinaciones de ±10° con la IMU en el lazo (HQP)", lim=13.5, portada=7.0),
    "perturbacion": dict(
        celular="celular_3_perturbacion.MOV", desfase=20.313,
        robot="nivel_robot_perturbacion_2026-11-18_230412.csv",
        gazebo="gazebo/nivel_gazebo_perturbacion_2026-11-18_230456.csv",
        gz_video="2026-11-18_230353_perturbacion_gazebo",
        titulo="Perturbación en lazo abierto y recuperación con la IMU", lim=8.0, portada=4.3),
    "mesa": dict(
        celular="celular_4b_mesa.MOV", desfase=18.000,
        robot="nivel_robot_nivelar_2026-11-18_232201.csv",
        titulo="Mesa inclinada a mano: el cuerpo se mantiene nivelado", lim=7.5, portada=30.5),
    "de_pie": dict(celular="celular_1_de_pie.MOV", desde=8.0, hasta=20.0,
                   titulo="De echado a de pie (transición de 3 s)"),
    # 24-11: marcha y trote. Desfases de informe/sincronia_tomas_24_11.py; Gazebo con su t_abs (tiempo simulado).
    "marcha": dict(tipo="caminata", graficas="marcha",
                   celular="tomas_24-11/toma4_marcha_194545.mp4", desfase=2.750,
                   robot="tomas_24-11/marcha_robot_2026-11-24_194545_BUENA.csv",
                   gazebo="gazebo/marcha_gazebo_2026-11-24_185704.csv", gz_video="185457_marcha_gazebo",
                   titulo="Marcha estática con el HQP: 3 ciclos de 5 cm", medida="avance medido: robot 12 cm · Gazebo 14,3 cm",
                   portada=20.0),
    "trote": dict(tipo="caminata", graficas="trote",
                  celular="tomas_24-11/toma1_trote16_193743.mp4", desfase=8.700,
                  robot="tomas_24-11/trote_robot_2026-11-24_193743_BUENA.csv",
                  gazebo="gazebo/trote_gazebo_2026-11-24_210239.csv", gz_video="210209_trote_gazebo",
                  titulo="Trote con apoyo doble y rumbo en lazo cerrado (16 medios ciclos)",
                  medida="avance medido: robot 38 cm · Gazebo 36,2 cm", portada=6.0),
    "trote32": dict(tipo="caminata", graficas="trote",
                    celular="tomas_24-11/toma2_trote32_194110.mp4", desfase=8.050,
                    robot="tomas_24-11/trote_robot_2026-11-24_194110_BUENA_32medios.csv",
                    gazebo="gazebo/trote_gazebo_2026-11-24_210402.csv", gz_video="210309_trote32_gazebo",
                    titulo="Trote largo: 32 medios ciclos en 21 s",
                    medida="avance medido: robot 84 cm · Gazebo 73,0 cm", portada=12.0),
    # toma 3: la misma corrida larga filmada desde adelante (el robot viene hacia la cámara); es la de la PPT
    "trote32_frente": dict(tipo="caminata", graficas="trote",
                           celular="tomas_24-11/toma3_trote32_angulo2_195011.mp4", desfase=5.717,
                           robot="tomas_24-11/trote_robot_2026-11-24_195011_BUENA_32medios_otro_angulo.csv",
                           gazebo="gazebo/trote_gazebo_2026-11-24_210402.csv", gz_video="210309_trote32_gazebo",
                           titulo="Trote largo: 32 medios ciclos en 21 s",
                           medida="avance medido: robot 84 cm · Gazebo 73,0 cm", portada=16.0),
    "atras": dict(tipo="caminata", graficas="trote",
                  celular="tomas_24-11/toma5_atras_203519.mp4", desfase=8.867,
                  robot="tomas_24-11/trote_robot_2026-11-24_203519_BUENA_atras.csv",
                  gazebo="gazebo/trote_gazebo_2026-11-24_210506.csv", gz_video="210432_atras_gazebo",
                  titulo="Trote hacia atrás (16 medios ciclos)",
                  medida="retroceso medido: robot 64 cm · Gazebo 28,9 cm", portada=6.0),
}
TRAMOS = {"marca": "marca de sincronía: la base baja 1 cm y vuelve", "nivel": "nivel (objetivo 0°)",
          "inclinar en lazo abierto": "perturbación: se inclina en lazo abierto (sin IMU)",
          "control encendido": "control encendido: la IMU cierra el lazo"}


def fuente(n, negrita=False):
    return ImageFont.truetype(FUENTE_N if negrita else FUENTE, n)


def etiqueta(img, texto, x, y, n=30):
    """Texto blanco sobre una caja oscura semitransparente (en un arreglo RGB)."""
    im = Image.fromarray(img)
    capa = Image.new("RGBA", im.size, (0, 0, 0, 0))
    d = ImageDraw.Draw(capa)
    f = fuente(n, True)
    x0, y0, x1, y1 = d.textbbox((x, y), texto, font=f)
    d.rounded_rectangle((x0 - 12, y0 - 8, x1 + 12, y1 + 10), radius=10, fill=(0, 0, 0, 150))
    d.text((x, y), texto, font=f, fill=(255, 255, 255, 255))
    return np.asarray(Image.alpha_composite(im.convert("RGBA"), capa).convert("RGB"))


def leer(ruta):
    with open(ruta, newline="", encoding="utf-8") as f:
        return list(csv.DictReader(f))


def num(v):
    return float(v) if v not in ("", None) else np.nan


def suave(x, n=5):
    """Media móvil centrada (sin retraso; es una reproducción, no el control)."""
    x = np.asarray(x, float)
    ok = ~np.isnan(x)
    k = np.ones(n)
    s = np.convolve(np.where(ok, x, 0), k, "same") / np.maximum(np.convolve(ok.astype(float), k, "same"), 1e-9)
    return np.where(ok, s, np.nan)


class Celular:
    def __init__(self, archivo, desde, dur, ancho, alto):
        self.w, self.h = ancho, alto
        cmd = ["ffmpeg", "-v", "error", "-ss", f"{desde:.3f}", "-t", f"{dur:.3f}", "-i", os.path.join(V, archivo),
               "-vf", f"fps={FPS},scale={ancho}:{alto}", "-pix_fmt", "rgb24", "-f", "rawvideo", "-"]
        self.p = subprocess.Popen(cmd, stdout=subprocess.PIPE)
        self.ultimo = np.zeros((alto, ancho, 3), np.uint8)

    def cuadro(self):
        b = self.p.stdout.read(self.w * self.h * 3)
        if len(b) == self.w * self.h * 3:
            self.ultimo = np.frombuffer(b, np.uint8).reshape(self.h, self.w, 3)
        return self.ultimo


class CamaraGazebo:
    """Lee la cámara de Gazebo cuadro a cuadro y entrega el último cuadro con tiempo ≤ t."""

    def __init__(self, base, t0, ancho, alto):
        self.w, self.h = ancho, alto
        self.t = np.array([float(r["t_sim"]) for r in leer(os.path.join(V, base + ".csv"))]) - t0
        cmd = ["ffmpeg", "-v", "error", "-i", os.path.join(V, base + ".mp4"), "-fps_mode", "passthrough",
               "-vf", f"scale={ancho}:{alto}", "-pix_fmt", "rgb24", "-f", "rawvideo", "-"]
        self.p = subprocess.Popen(cmd, stdout=subprocess.PIPE)
        self.i = -1
        self.actual = self._leer()
        self.i = 0

    def _leer(self):
        b = self.p.stdout.read(self.w * self.h * 3)
        return np.frombuffer(b, np.uint8).reshape(self.h, self.w, 3) if len(b) == self.w * self.h * 3 else None

    def cuadro(self, t):
        while self.i + 1 < len(self.t) and self.t[self.i + 1] <= t:
            nuevo = self._leer()
            if nuevo is None:
                break
            self.actual, self.i = nuevo, self.i + 1
        return self.actual


def figura(ancho, alto):
    fig = plt.figure(figsize=(ancho / 100, alto / 100), dpi=100)
    return fig


def a_rgb(fig):
    fig.canvas.draw()
    return np.asarray(fig.canvas.buffer_rgba())[:, :, :3].copy()


def tramo_en(t_reg, tramos, t):
    i = max(0, np.searchsorted(t_reg, t, side="right") - 1)
    return tramos[i] if t >= 0 else "antes de empezar"


def nombre_tramo(n):
    n = n.strip()
    return TRAMOS.get(n, n)


# ----------------------------------------------------------------------------------------------- tomas con Gazebo
def toma_con_gazebo(cfg, salida):
    rob = leer(os.path.join(REG, cfg["robot"]))
    gz = leer(os.path.join(REG, cfg["gazebo"]))
    tr = np.array([float(r["t"]) for r in rob])
    tramos = [r["tramo"] for r in rob]
    obj = np.array([[num(r["obj_cabeceo"]), num(r["obj_alabeo"])] for r in rob])
    imu = np.column_stack([suave([num(r["imu_cabeceo"]) for r in rob]), suave([num(r["imu_alabeo"]) for r in rob])])
    tg = np.array([float(r["t"]) for r in gz])
    t0g = float(gz[0]["t_abs"]) - tg[0]
    img = np.column_stack([suave([num(r["imu_cabeceo"]) for r in gz]), suave([num(r["imu_alabeo"]) for r in gz])])
    t_ini, t_fin = -1.5, tr[-1] + 1.5
    n = int((t_fin - t_ini) * FPS)
    cuadros = rango(n)

    cel = Celular(cfg["celular"], cfg["desfase"] + t_ini + cuadros.start / FPS, t_fin - t_ini + 1, 960, 540)
    cam = CamaraGazebo(cfg["gz_video"], t0g, 960, 540)

    fig = figura(1920, 540)
    gs = fig.add_gridspec(1, 2, left=0.045, right=0.99, top=0.83, bottom=0.12, wspace=0.12)
    axs = [fig.add_subplot(gs[0, 0]), fig.add_subplot(gs[0, 1])]
    lin = {}
    for k, (ax, eje) in enumerate(zip(axs, ("cabeceo", "alabeo"))):
        if "perturb" in cfg["robot"]:
            ax.axvspan(1.5, 4.5, color="#c0392b", alpha=0.08, lw=0)
            ax.text(3.0, -cfg["lim"] * 0.9, "lazo abierto", ha="center", fontsize=13, color="#c0392b")
        lin[("obj", k)], = ax.plot([], [], color=GRIS, ls="--", lw=2.0, label="objetivo")
        lin[("gz", k)], = ax.plot([], [], color=NARANJA, lw=2.2, label="Gazebo (IMU simulada)")
        lin[("rob", k)], = ax.plot([], [], color=AZUL, lw=2.4, label="robot real (IMU)")
        lin[("cur", k)] = ax.axvline(t_ini, color="black", lw=1.0, alpha=0.6)
        ax.set_xlim(t_ini, t_fin)
        ax.set_ylim(-cfg["lim"], cfg["lim"])
        ax.set_ylabel(f"{eje} (°)", fontsize=16)
        ax.set_xlabel("tiempo (s)", fontsize=14)
        ax.tick_params(labelsize=13)
        ax.grid(alpha=0.3)
    axs[1].legend(loc="upper right", fontsize=13, ncol=3, framealpha=0.9)
    titulo = fig.text(0.045, 0.92, "", fontsize=20, weight="bold", va="center")
    sub = fig.text(0.99, 0.92, "", fontsize=17, va="center", ha="right", color="#333333")
    titulo.set_text(cfg["titulo"])

    enc = codificador(salida)
    portada = None
    for i in cuadros:
        t = t_ini + i / FPS
        ir = np.searchsorted(tr, t, side="right")
        ig = np.searchsorted(tg, t, side="right")
        for k in (0, 1):
            lin[("obj", k)].set_data(tr[:ir], obj[:ir, k])
            lin[("rob", k)].set_data(tr[:ir], imu[:ir, k])
            lin[("gz", k)].set_data(tg[:ig], img[:ig, k])
            lin[("cur", k)].set_xdata([t, t])
        sub.set_text(f"t = {t:5.1f} s   ·   {nombre_tramo(tramo_en(tr, tramos, t))}".replace(".", ","))
        abajo = a_rgb(fig)
        arriba_i = etiqueta(cel.cuadro().copy(), "Robot real", 22, 18)
        arriba_d = etiqueta(cam.cuadro(t).copy(), "Gazebo (simulación)", 22, 18)
        cuadro = np.vstack([np.hstack([arriba_i, arriba_d]), abajo])
        enc.stdin.write(cuadro.tobytes())
        if portada is None and t >= cfg["portada"]:
            portada = cuadro
    cerrar(enc, salida, portada, cel, cam)


# ------------------------------------------------------------------------------------------------------ mesa
def toma_mesa(cfg, salida):
    rob = leer(os.path.join(REG, cfg["robot"]))
    tr = np.array([float(r["t"]) for r in rob])
    tramos = [r["tramo"] for r in rob]
    cuerpo = np.column_stack([suave([num(r["imu_cabeceo"]) for r in rob]), suave([num(r["imu_alabeo"]) for r in rob])])
    m = np.array([mi.mesa(r) for r in rob])     # (alabeo, cabeceo)
    mesa = np.column_stack([suave(m[:, 1], 10), suave(m[:, 0], 10)])
    # el indicador va más suave (0,4 s): con la vibración de ±1–2°, los números cambiaban en cada cuadro
    ind_mesa, ind_cuerpo = suave(m[:, 1], 20), suave([num(r["imu_cabeceo"]) for r in rob], 20)
    t_ini, t_fin = -1.5, tr[-1] + 1.0
    n = int((t_fin - t_ini) * FPS)
    cuadros = rango(n)
    cel = Celular(cfg["celular"], cfg["desfase"] + t_ini + cuadros.start / FPS, t_fin - t_ini + 1, 1280, 720)

    fig = figura(1920, 360)
    gs = fig.add_gridspec(1, 2, left=0.045, right=0.99, top=0.84, bottom=0.17, wspace=0.10, width_ratios=[2.2, 1])
    axs = [fig.add_subplot(gs[0, 0]), fig.add_subplot(gs[0, 1])]
    lin = {}
    for k, (ax, eje) in enumerate(zip(axs, ("cabeceo", "alabeo"))):
        lin[("mesa", k)], = ax.plot([], [], color=MORADO, lw=2.2, label="mesa (estimada: cinemática + IMU)")
        lin[("cue", k)], = ax.plot([], [], color=AZUL, lw=2.4, label="cuerpo del robot (IMU)")
        lin[("cur", k)] = ax.axvline(t_ini, color="black", lw=1.0, alpha=0.6)
        ax.axhline(0, color=GRIS, ls="--", lw=1.2)
        ax.set_xlim(t_ini, t_fin)
        ax.set_ylim(-cfg["lim"], cfg["lim"])
        ax.set_ylabel(f"{eje} (°)", fontsize=15)
        ax.set_xlabel("tiempo (s)", fontsize=13)
        ax.tick_params(labelsize=12)
        ax.grid(alpha=0.3)
    axs[0].legend(loc="lower left", fontsize=12, ncol=2, framealpha=0.9)
    fig.text(0.045, 0.93, cfg["titulo"], fontsize=19, weight="bold", va="center")
    sub = fig.text(0.99, 0.93, "", fontsize=16, va="center", ha="right", color="#333333")

    # indicador: la mesa y el cuerpo vistos de costado (como en el video: positivo = el lado derecho sube)
    fg = figura(640, 720)
    ax = fg.add_axes([0, 0, 1, 1])
    ax.set_xlim(-1, 1)
    ax.set_ylim(-1.05, 1.2)
    ax.set_aspect("equal")
    ax.axis("off")
    fg.text(0.5, 0.95, "Vista de costado (ángulos reales)", ha="center", fontsize=19, weight="bold")
    ax.plot([-0.95, 0.95], [-0.15, -0.15], color=GRIS, ls=":", lw=1.2)
    ax.plot([-0.75, 0.75], [0.25, 0.25], color=GRIS, ls=":", lw=1.2)
    linea_mesa, = ax.plot([], [], color=MORADO, lw=9, solid_capstyle="round")
    caja = Rectangle((-0.5, 0.17), 1.0, 0.16, color=AZUL)
    ax.add_patch(caja)
    txt_m = fg.text(0.08, 0.17, "", fontsize=30, color=MORADO, weight="bold")
    txt_c = fg.text(0.08, 0.08, "", fontsize=30, color=AZUL, weight="bold")
    fg.text(0.5, 0.72, "cuerpo", ha="center", fontsize=16, color=AZUL)
    fg.text(0.5, 0.36, "mesa", ha="center", fontsize=16, color=MORADO)

    enc = codificador(salida)
    portada = None
    for i in cuadros:
        t = t_ini + i / FPS
        ir = np.searchsorted(tr, t, side="right")
        for k in (0, 1):
            lin[("mesa", k)].set_data(tr[:ir], mesa[:ir, k])
            lin[("cue", k)].set_data(tr[:ir], cuerpo[:ir, k])
            lin[("cur", k)].set_xdata([t, t])
        sub.set_text(f"t = {t:5.1f} s".replace(".", ","))
        j = min(max(ir - 1, 0), len(tr) - 1)
        am, ac = (ind_mesa[j], ind_cuerpo[j]) if t >= 0 else (ind_mesa[0], ind_cuerpo[0])
        r = np.radians(am)
        linea_mesa.set_data([-0.95 * np.cos(r), 0.95 * np.cos(r)], [-0.15 - 0.95 * np.sin(r), -0.15 + 0.95 * np.sin(r)])
        caja.set_transform(Affine2D().rotate_deg_around(0, 0.25, ac) + ax.transData)
        def grados(v):   # sin «−0,0°»
            return "0,0°" if abs(v) < 0.05 else f"{v:+.1f}°".replace(".", ",")
        txt_m.set_text(f"mesa     {grados(am)}")
        txt_c.set_text(f"cuerpo  {grados(ac)}")
        abajo = a_rgb(fig)
        indic = a_rgb(fg)
        izq = etiqueta(cel.cuadro().copy(), "Robot real: la mesa se inclina a mano", 26, 22, 32)
        cuadro = np.vstack([np.hstack([izq, indic]), abajo])
        enc.stdin.write(cuadro.tobytes())
        if portada is None and t >= cfg["portada"]:
            portada = cuadro
    cerrar(enc, salida, portada, cel)


# ------------------------------------------------------------------------------------------------ marcha y trote
def toma_caminata(cfg, salida):
    """24-11: celular | Gazebo arriba; abajo, dos gráficas que se van dibujando (robot azul, Gazebo naranja).
    Trote: giro (giroscopio integrado) y alabeo (IMU). Marcha estática: margen del CoM (modelo) y alabeo."""
    rob = leer(os.path.join(REG, cfg["robot"]))
    gz = leer(os.path.join(REG, cfg["gazebo"]))
    tr = np.array([float(r["t"]) for r in rob])
    tg = np.array([float(r["t"]) for r in gz])
    t0g = float(gz[0]["t_abs"]) - tg[0]
    if cfg["graficas"] == "trote":
        series = [("giro (°) · giroscopio integrado", "guinada_imu", 1, (-12, 12)),
                  ("alabeo (°) · IMU filtrada", "imu_alabeo", 3, (-14, 14))]
        fases = {"adelantar": "el cuerpo se acomoda", "trote": "trote", "fin": "termina el paso", "volver": "vuelve"}
    else:
        series = [("margen del CoM en el triángulo (mm)", "margen_com_mm", 1, (0, 80)),
                  ("alabeo (°) · IMU filtrada", "imu_alabeo", 3, (-10, 10))]
        fases = {"desplazar": "mueve el CoM al triángulo", "esperar": "espera", "paso": "paso", "asentar": "asienta",
                 "centrar": "centra el cuerpo"}
    datos_r = [suave([num(r[c]) for r in rob], n) for _, c, n, _ in series]
    datos_g = [suave([num(r[c]) for r in gz], n) for _, c, n, _ in series]
    t_ini, t_fin = -2.0, max(tr[-1], tg[-1]) + 1.0
    n = int((t_fin - t_ini) * FPS)
    cuadros = rango(n)
    cel = Celular(cfg["celular"], cfg["desfase"] + t_ini + cuadros.start / FPS, t_fin - t_ini + 1, 960, 540)
    cam = CamaraGazebo(cfg["gz_video"], t0g, 960, 540)

    fig = figura(1920, 540)
    gs = fig.add_gridspec(1, 2, left=0.045, right=0.99, top=0.83, bottom=0.12, wspace=0.14)
    axs = [fig.add_subplot(gs[0, 0]), fig.add_subplot(gs[0, 1])]
    lin = {}
    for k, (ax, (nombre, _, _, lim)) in enumerate(zip(axs, series)):
        lin[("gz", k)], = ax.plot([], [], color=NARANJA, lw=2.2, label="Gazebo")
        lin[("rob", k)], = ax.plot([], [], color=AZUL, lw=2.4, label="robot real")
        lin[("cur", k)] = ax.axvline(t_ini, color="black", lw=1.0, alpha=0.6)
        ax.axhline(0, color=GRIS, ls="--", lw=1.0)
        ax.set_xlim(t_ini, t_fin)
        ax.set_ylim(*lim)
        ax.set_ylabel(nombre, fontsize=15)
        ax.set_xlabel("tiempo (s)", fontsize=14)
        ax.tick_params(labelsize=13)
        ax.grid(alpha=0.3)
    axs[1].legend(loc="upper right", fontsize=13, ncol=2, framealpha=0.9)
    fig.text(0.045, 0.92, cfg["titulo"], fontsize=20, weight="bold", va="center")
    sub = fig.text(0.99, 0.92, "", fontsize=17, va="center", ha="right", color="#333333")
    fase_r = [r["fase"] for r in rob]

    enc = codificador(salida)
    portada = None
    for i in cuadros:
        t = t_ini + i / FPS
        ir = np.searchsorted(tr, t, side="right")
        ig = np.searchsorted(tg, t, side="right")
        for k in (0, 1):
            lin[("rob", k)].set_data(tr[:ir], datos_r[k][:ir])
            lin[("gz", k)].set_data(tg[:ig], datos_g[k][:ig])
            lin[("cur", k)].set_xdata([t, t])
        if t < 0:
            estado = "marca de sincronía y postura inicial"
        elif t > tr[-1]:
            estado = cfg["medida"]
        else:
            estado = fases.get(fase_r[min(ir, len(fase_r)) - 1], fase_r[min(ir, len(fase_r)) - 1])
        sub.set_text(f"t = {t:5.1f} s   ·   {estado}".replace(".", ",") if t <= tr[-1] else estado)
        abajo = a_rgb(fig)
        arriba_i = etiqueta(cel.cuadro().copy(), "Robot real", 22, 18)
        arriba_d = etiqueta(cam.cuadro(t).copy(), "Gazebo (simulación)", 22, 18)
        cuadro = np.vstack([np.hstack([arriba_i, arriba_d]), abajo])
        enc.stdin.write(cuadro.tobytes())
        if portada is None and t >= cfg["portada"]:
            portada = cuadro
    cerrar(enc, salida, portada, cel, cam)


# ------------------------------------------------------------------------------------------------------ de pie
def toma_de_pie(cfg, salida):
    dur = cfg["hasta"] - cfg["desde"]
    cuadros = rango(int(dur * FPS))
    cel = Celular(cfg["celular"], cfg["desde"] + cuadros.start / FPS, dur + 1, W, H)
    enc = codificador(salida)
    portada = None
    for i in cuadros:
        cuadro = etiqueta(cel.cuadro().copy(), cfg["titulo"], 36, 30, 40)
        enc.stdin.write(cuadro.tobytes())
        portada = cuadro
    cerrar(enc, salida, portada, cel)


LIMITE = None   # --cuadros N: solo los primeros N cuadros (para revisar la composición)
DESDE = 0       # --desde S: empezar S segundos después (con --cuadros, para revisar un momento dado)


def rango(n):
    i0 = int(DESDE * FPS)
    return range(i0, min(n, i0 + LIMITE) if LIMITE else n)


def codificador(salida):
    cmd = ["ffmpeg", "-v", "error", "-y", "-f", "rawvideo", "-pix_fmt", "rgb24", "-s", f"{W}x{H}", "-r", str(FPS),
           "-i", "-", "-c:v", "libx264", "-preset", "medium", "-crf", "20", "-pix_fmt", "yuv420p",
           "-movflags", "+faststart", salida]
    return subprocess.Popen(cmd, stdin=subprocess.PIPE)


def cerrar(enc, salida, portada, *lectores):
    enc.stdin.close()
    enc.wait()
    for lec in lectores:          # los decodificadores que quedaron a medio leer
        lec.p.kill()
        lec.p.wait()
    if portada is not None:
        Image.fromarray(portada).save(salida.replace(".mp4", "_portada.png"))
    print("listo:", os.path.relpath(salida, RAIZ))


def main():
    global LIMITE, DESDE
    args = sys.argv[1:]
    if "--cuadros" in args:
        i = args.index("--cuadros")
        LIMITE = int(args[i + 1])
        del args[i:i + 2]
    if "--desde" in args:
        i = args.index("--desde")
        DESDE = float(args[i + 1])
        del args[i:i + 2]
    nombres = list(TOMAS) if args[0] == "todos" else args
    for nombre in nombres:
        cfg = TOMAS[nombre]
        salida = os.path.join(V, f"combinado_{nombre}.mp4")
        if cfg.get("tipo") == "caminata":
            toma_caminata(cfg, salida)
        elif "gazebo" in cfg:
            toma_con_gazebo(cfg, salida)
        elif "robot" in cfg:
            toma_mesa(cfg, salida)
        else:
            toma_de_pie(cfg, salida)


if __name__ == "__main__":
    main()
