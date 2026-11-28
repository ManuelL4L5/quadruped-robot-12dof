#!/usr/bin/env python3
"""Corrida «demo» para los videos: robot real y Gazebo a la vez, con gráficas en vivo.

    python informe/demo_en_vivo.py inclinar             # robot + Gazebo + gráficas
    python informe/demo_en_vivo.py inclinar --sin-robot # solo Gazebo (para ensayar)

Antes: Gazebo abierto con la cámara de video:
    wsl -d Ubuntu-22.04 -- bash /mnt/d/Repos/ra-cuadrupedo/wsl/gazebo_ventana.sh mundo:=/mnt/d/Repos/ra-cuadrupedo/wsl/plano_camara.world

Lanza, al mismo tiempo:
  - en la Pi, por SSH:  nivelacion.py --destino robot  --prueba P --marca --difundir
  - en el WSL:          nivelacion.py --destino gazebo --prueba P --marca --difundir
  - en el WSL:          grabar_camara.py → videos/<sello>_<P>_gazebo.mp4 (+ .csv con el tiempo simulado de cada cuadro)
Las dos corridas siguen la misma secuencia por tiempo y cada una cierra su propio lazo con su IMU. Al
empezar, la base baja 1 cm y vuelve: es la marca para alinear el video del celular.

Esta ventana dibuja en vivo el objetivo, la inclinación del robot real (IMU), la de Gazebo y los FSR; al
final guarda la imagen en videos/<sello>_<P>_graficas.png. NO graba la pantalla (18-11: grabar la
pantalla capturó otras ventanas; Gazebo se graba con su propia cámara y las gráficas se rehacen como video
desde los CSV con informe/video_graficas.py).
"""
import argparse
import collections
import json
import os
import subprocess
import sys
import threading
import time

import matplotlib
matplotlib.use("TkAgg")
import matplotlib.pyplot as plt  # noqa: E402
from matplotlib.animation import FuncAnimation  # noqa: E402

RAIZ = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
SSH = ["ssh", "-o", "BatchMode=yes", "-o", "ConnectTimeout=8", "cuadrupedo"]   # alias de ~/.ssh/config (cuadrupedo.local)
TITULO = "Cuadrupedo en vivo"
AZUL, NARANJA, GRIS = "#1f5fa8", "#e07b1a", "#555555"
PIE_COLOR = {"DI": "#1f5fa8", "DD": "#c0392b", "TI": "#2e8b57", "TD": "#e07b1a"}


class Corrida:
    """Un proceso que imprime líneas «D {json}»; guarda los datos y muestra el resto con un prefijo."""

    def __init__(self, nombre, cmd):
        self.nombre, self.datos, self.fin = nombre, collections.deque(maxlen=6000), None
        self.p = subprocess.Popen(cmd, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, bufsize=1,
                                  encoding="utf-8", errors="replace")
        threading.Thread(target=self._leer, daemon=True).start()

    def _leer(self):
        for linea in self.p.stdout:
            linea = linea.rstrip()
            if linea.startswith("D "):
                try:
                    self.datos.append(json.loads(linea[2:]))
                except ValueError:
                    pass
            elif linea:
                print(f"[{self.nombre}] {linea}", flush=True)
        self.fin = self.p.wait()
        print(f"[{self.nombre}] terminó (código {self.fin})", flush=True)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("prueba", choices=("perturbacion", "nivelar", "inclinar", "contacto"))
    ap.add_argument("--duracion", type=float, default=None)
    ap.add_argument("--sin-robot", action="store_true")
    ap.add_argument("--sin-gazebo", action="store_true")
    ap.add_argument("--sin-camara", action="store_true", help="no grabar la cámara de Gazebo")
    ap.add_argument("--amplitud", type=float, default=5.0, help="grados de «inclinar» (hasta 12)")
    ap.add_argument("--fsr", choices=("parar", "registrar", "no"), default="parar",
                    help="en el robot: «registrar» no detiene por los pies (para inclinaciones grandes)")
    ap.add_argument("--giro-max", type=float, default=8.0, help="tope de corrección de la inclinación (°/s)")
    ap.add_argument("--escala", type=float, default=None, help="± grados del eje de las gráficas")
    args = ap.parse_args()
    extra = ["--prueba", args.prueba, "--marca", "--difundir", "--amplitud", str(args.amplitud), "--fsr", args.fsr,
             "--giro-max", str(args.giro_max)] + (["--duracion", str(args.duracion)] if args.duracion else [])
    escala = args.escala or (args.amplitud + 3 if args.prueba == "inclinar" else 15)
    os.makedirs(os.path.join(RAIZ, "videos"), exist_ok=True)
    sello = time.strftime("%Y-%m-%d_%H%M%S")
    base = os.path.join(RAIZ, "videos", f"{sello}_{args.prueba}")

    camara = None
    if not args.sin_gazebo and not args.sin_camara:
        video_wsl = "/mnt/d/Repos/ra-cuadrupedo/videos/" + os.path.basename(base) + "_gazebo.mp4"
        camara = (subprocess.Popen(["wsl", "-d", "Ubuntu-22.04", "--", "bash", "-c",
                                    "source /opt/ros/humble/setup.bash && exec /usr/bin/python3 -u "
                                    "/mnt/d/Repos/ra-cuadrupedo/wsl/grabar_camara.py " + video_wsl],
                                   stdout=subprocess.PIPE, stderr=subprocess.STDOUT, encoding="utf-8", errors="replace"),
                  base + "_gazebo.mp4")
        time.sleep(2.0)   # que empiece a recibir cuadros antes de la marca
    corridas = []
    if not args.sin_gazebo:
        corridas.append(Corrida("gazebo", ["wsl", "-d", "Ubuntu-22.04", "--", "bash",
                                           "/mnt/d/Repos/ra-cuadrupedo/wsl/correr_en_gazebo.sh", "nivelacion.py",
                                           "--destino", "gazebo"] + extra))
    if not args.sin_robot:
        # 18-11: el Wi-Fi de la Pi transmite lento (−68 dBm): en vivo, una línea cada 3 ciclos (el CSV va completo)
        corridas.append(Corrida("robot", SSH + ["source /opt/ros/jazzy/setup.bash && python3 -u "
                                                "~/ra_cuadrupedo/pi/nivelacion.py --destino robot --difundir-cada 3 "
                                                + " ".join(extra)]))
    por_nombre = {c.nombre: c for c in corridas}

    fig, axs = plt.subplots(3, 1, figsize=(7.5, 7.2), sharex=True, gridspec_kw={"height_ratios": [1, 1, 0.9]})
    fig.canvas.manager.set_window_title(TITULO)
    lineas = {}
    for ax, k, nombre in ((axs[0], 1, "cabeceo"), (axs[1], 0, "alabeo")):
        lineas[("obj", k)], = ax.plot([], [], color=GRIS, ls="--", lw=1.3, label="objetivo")
        lineas[("robot", k)], = ax.plot([], [], color=AZUL, lw=1.6, label="robot real (IMU)")
        lineas[("gazebo", k)], = ax.plot([], [], color=NARANJA, lw=1.4, label="Gazebo (IMU)")
        lineas[("mesa", k)], = ax.plot([], [], color="#7d3c98", lw=1.2, ls=":", label="suelo bajo el robot (estimado)")
        ax.set_ylabel(f"{nombre} (°)")
        ax.set_ylim(-escala, escala)
        ax.grid(alpha=0.3)
    axs[0].legend(loc="upper right", fontsize=8)
    for i, p in enumerate(("DI", "DD", "TI", "TD")):
        lineas[("fsr", i)], = axs[2].plot([], [], color=PIE_COLOR[p], lw=1.3, label=p)
    axs[2].axhline(150, color=GRIS, lw=0.8, ls=":")
    axs[2].set_ylabel("FSR robot (mV)")
    axs[2].set_ylim(-100, 3300)
    axs[2].set_xlabel("tiempo de la prueba (s)")
    axs[2].legend(loc="lower left", ncol=4, fontsize=8)
    axs[2].grid(alpha=0.3)
    texto = axs[0].text(0.01, 0.97, "", transform=axs[0].transAxes, va="top", fontsize=9,
                        bbox=dict(boxstyle="round", fc="white", ec="#ccc"))
    fig.tight_layout()
    estado = {"fin": None, "cerrando": False}

    def suave(v, n=8):
        acc, sal = 0.0, []
        for i, x in enumerate(v):
            acc += x
            if i >= n:
                acc -= v[i - n]
            sal.append(acc / min(i + 1, n))
        return sal

    def actualizar(_):
        t_max = 0.0
        for nombre, c in por_nombre.items():
            d = list(c.datos)
            if not d:
                continue
            t = [x["t"] for x in d]
            t_max = max(t_max, t[-1])
            for k in (0, 1):
                lineas[(nombre, k)].set_data(t, suave([x["imu"][k] for x in d]))
            obj = [(x["t"], x["obj"]) for x in d if x["obj"]]
            if obj and (nombre == "robot" or "robot" not in por_nombre):
                for k in (0, 1):
                    lineas[("obj", k)].set_data([o[0] for o in obj], [o[1][k] for o in obj])
            if nombre == "robot" and d[-1].get("mesa") and args.prueba in ("nivelar", "contacto"):
                for k in (0, 1):
                    lineas[("mesa", k)].set_data(t, suave([x["mesa"][k] if x.get("mesa") else 0 for x in d]))
            if nombre == "robot" and d[-1].get("fsr"):
                for i in range(4):
                    lineas[("fsr", i)].set_data(t, [x["fsr"][i] if x.get("fsr") else None for x in d])
        ultimo = {n: (list(c.datos)[-1] if c.datos else None) for n, c in por_nombre.items()}
        tramo = next((u["tramo"] for u in ultimo.values() if u), "esperando…")
        partes = [f"tramo: {tramo}"]
        for n, u in ultimo.items():
            if u:
                partes.append(f"{n}: alabeo {u['imu'][0]:+.1f}°  cabeceo {u['imu'][1]:+.1f}°"
                              + (f"  apoyos {u['apoyos']}" if u.get("apoyos") is not None else ""))
        texto.set_text("\n".join(partes))
        axs[2].set_xlim(max(0.0, t_max - 30), max(30.0, t_max + 0.5))
        if all(c.fin is not None for c in corridas) and not estado["cerrando"]:   # 2 s más y se cierra
            estado["fin"] = estado["fin"] or time.monotonic()
            if time.monotonic() - estado["fin"] > 2.0:
                estado["cerrando"] = True
                axs[2].set_xlim(0, max(30.0, t_max + 0.5))
                fig.savefig(base + "_graficas.png", dpi=130)
                plt.close(fig)
        return []

    anim = FuncAnimation(fig, actualizar, interval=100, cache_frame_data=False)  # noqa: F841
    plt.show()
    for c in corridas:   # si se cerró la ventana antes de tiempo, esperar a que terminen
        if c.fin is None:
            c.p.wait()
    if camara:
        p, ruta = camara
        with open(ruta + ".parar", "w"):
            pass
        try:
            salida, _ = p.communicate(timeout=20)
            print("[cámara]", salida.strip())
        except subprocess.TimeoutExpired:
            p.kill()
    print("listo:", os.path.relpath(base, RAIZ) + "_*")


if __name__ == "__main__":
    sys.exit(main())
