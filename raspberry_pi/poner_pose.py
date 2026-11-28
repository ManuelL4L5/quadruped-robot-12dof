#!/usr/bin/env python3
"""Sostiene los 12 servos y lleva el robot a una postura con nombre (como los botones del panel).

    python3 poner_pose.py de_pie            # en 3 s
    python3 poner_pose.py echado --ms 3000
    python3 poner_pose.py --solo-leer        # postura actual, sin mover nada

Antes de mover, comprueba que la postura actual está cerca de una conocida (echado, agachado o de pie):
si no, no mueve nada. Cierra el panel (tiene el puerto) y lo vuelve a abrir al final.
"""
import argparse
import math
import os
import subprocess
import sys
import time

AQUI = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, AQUI)
import calibracion as cal  # noqa: E402
from enlace_esp32 import Enlace  # noqa: E402


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("pose", nargs="?", choices=tuple(cal.POSES))
    ap.add_argument("--ms", type=int, default=3000)
    ap.add_argument("--solo-leer", action="store_true")
    args = ap.parse_args()
    subprocess.run(["pkill", "-f", "python3 .*panel_esp32[.]py"])
    time.sleep(1.0)
    e = Enlace()
    try:
        t = time.monotonic()
        e.orden("?")
        r = e.esperar_mensajes(r"^A \? ", 1, 3.0, t)
        print(r[0] if r else "el ESP32 no responde a «?»")
        if not r:
            return 1
        q = e.esperar_q(3.0)
        if q is None or -9999 in q[1]:
            print("No responden los servos:", [i + 1 for i, p in enumerate(q[1]) if p == -9999] if q else "sin línea Q",
                  "— ¿está encendida la fuente?")
            return 1
        ang = cal.a_angulos(q[1])
        dist = {n: max(abs(a - b) for a, b in zip(ang, cal.postura(n))) for n in cal.POSES}
        cerca = min(dist, key=dist.get)
        print("Pasos:", q[1])
        print("Postura actual: " + ", ".join(f"{n} a {math.degrees(d):.1f}°" for n, d in dist.items()))
        if args.solo_leer or not args.pose:
            return 0
        if dist[cerca] > math.radians(15):
            print(f"La postura actual no se parece a ninguna conocida (la más cercana, {cerca}, a "
                  f"{math.degrees(dist[cerca]):.0f}°): no muevo nada. Acomódalo con el panel.")
            return 1
        t = time.monotonic()
        e.orden("H 0")
        r = e.esperar_mensajes(r"^A H \d+ ", 12, 5.0, t)
        malos = [m for m in r if " ok" not in m]
        if len(r) < 12 or malos:
            print("No se sostuvieron los 12:", malos or f"solo {len(r)} respuestas")
            return 1
        print("Los 12 sostenidos.")
        destino = cal.a_pasos(cal.postura(args.pose))
        t = time.monotonic()
        e.orden(f"P {args.ms} " + " ".join(str(p) for p in destino))
        r = e.esperar_mensajes(r"^A P ", 1, 3.0, t)
        print(r[0] if r else "sin respuesta a la pose")
        if not r or "ok" not in r[0]:
            return 1
        time.sleep(args.ms / 1000 + 0.8)
        q = e.esperar_q(2.0)
        err = max(abs(a - b) for a, b in zip(q[1], destino))
        print(f"Llegó a «{args.pose}»: error máximo {err} pasos ({err * 360 / 4096:.1f}°), "
              f"carga máx. {max(abs(c) for c in q[2]) / 10:.1f} %")
        return 0
    finally:
        e.cerrar()
        subprocess.run([os.path.join(AQUI, "iniciar_panel.sh")])


if __name__ == "__main__":
    sys.exit(main())
