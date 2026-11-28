#!/usr/bin/env python3
"""Revisión rápida del robot, SOLO LECTURA: ESP32, 12 servos (par, tensión, temperatura), IMU, FSR y Wi-Fi.

    python3 ~/ra_cuadrupedo/pi/verificar_robot.py

Cierra el panel para leer el puerto y lo vuelve a abrir al final. No escribe nada en los servos.
"""
import math
import os
import subprocess
import sys
import time

AQUI = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, AQUI)
import calibracion as cal  # noqa: E402
from contacto import PIES, leer_umbrales  # noqa: E402
from enlace_esp32 import Enlace  # noqa: E402


def main():
    subprocess.run(["pkill", "-f", "python3 .*panel_esp32[.]py"])
    time.sleep(1.0)
    malos = []
    try:
        with open("/proc/net/wireless") as f:
            campos = f.read().split("\n")[2].split()
        print(f"Wi-Fi: calidad {campos[2].rstrip('.')}/70, señal {campos[3].rstrip('.')} dBm")
    except Exception:
        print("Wi-Fi: sin datos")
    try:
        e = Enlace()
    except Exception as ex:
        print(f"No se puede abrir el puerto del ESP32: {ex}")
        return 1
    try:
        t = time.monotonic()
        e.orden("?")
        r = e.esperar_mensajes(r"^A \? ", 1, 3.0, t)
        if not r:
            print("El ESP32 no responde. Si acaba de encenderse, puede haber arrancado en modo de descarga: aprieta RST.")
            return 1
        print(r[0])
        time.sleep(0.6)   # 12 líneas S (una por ciclo de 20 ms) + Q, I y F
        q = e.esperar_q(2.0)
        print("\nServo  pos   par     V     °C   carga")
        for i in range(1, 13):
            s = e.servos.get(i)
            if s is None or s["pos"] == -9999:
                print(f"  {i:2d}   NO RESPONDE")
                malos.append(f"servo {i} no responde")
                continue
            par = {1: "ACTIVO", 0: "suelto"}.get(s["par"], "?")
            print(f"  {i:2d}  {s['pos']:5d}  {par:7s} {s['volt']:5.1f}  {s['temp']:3d}  {s['carga'] / 10:+5.1f} %")
            if s["volt"] < 11.0:
                malos.append(f"servo {i} a {s['volt']:.1f} V")
            if s["temp"] > 55:
                malos.append(f"servo {i} a {s['temp']} °C")
        activos = [i for i in range(1, 13) if e.servos.get(i, {}).get("par") == 1]
        print(f"Con par activo: {activos if activos else 'ninguno (todos sueltos)'}")
        if q:
            ang = cal.a_angulos(q[1])
            dist = {n: max(abs(a - b) for a, b in zip(ang, cal.postura(n))) for n in cal.POSES}
            cerca = min(dist, key=dist.get)
            print(f"Postura: la más cercana es {cerca} (a {math.degrees(dist[cerca]):.1f}°)")
        if e.imu:
            ax, ay, az = e.imu[1:4]
            g = math.sqrt(ax * ax + ay * ay + az * az)
            print(f"IMU: |a| = {g:.3f} g, alabeo {math.degrees(math.atan2(ay, az)):+.1f}°, "
                  f"cabeceo {math.degrees(math.atan2(-ax, math.hypot(ay, az))):+.1f}°, {e.imu[7]:.0f} °C")
            if abs(g - 1) > 0.05:
                malos.append(f"IMU |a| = {g:.2f} g")
        else:
            malos.append("no llega la IMU")
        if e.fsr:
            u, _ = leer_umbrales()
            print("FSR: " + ", ".join(f"{p} {v} mV ({'carga' if v > u[p]['subida'] else 'sin carga' if v < u[p]['bajada'] else 'entre umbrales'})"
                                      for p, v in zip(PIES, e.fsr[1])))
        else:
            malos.append("no llegan los FSR")
        print("\nRESULTADO:", "todo bien" if not malos else "REVISAR: " + "; ".join(malos))
        return 0 if not malos else 2
    finally:
        e.cerrar()
        subprocess.run([os.path.join(AQUI, "iniciar_panel.sh")])


if __name__ == "__main__":
    sys.exit(main())
