#!/usr/bin/env python3
"""Relé del gemelo digital (3-12): saca por stdout, en vivo, las líneas Q e I del ESP32 para la laptop.

Lo lanza la laptop (wsl/gemelo/gemelo.py --fuente ssh), no hace falta dejarlo corriendo:
    ssh cuadrupedo python3 -u ~/ra_cuadrupedo/pi/gemelo_relay.py

- Mientras corre existe la bandera ~/ra_cuadrupedo/config/gemelo_activo. Con ella, enlace_esp32.py y
  panel_esp32.py (con el parche del gemelo) copian cada línea Q e I a 127.0.0.1:47474 por UDP, sin
  bloquear. Al terminar (o al cortarse el ssh) la borra, y el control vuelve a no abrir ni el socket.
- Si en 1 s no llega nada por UDP (por ejemplo, un panel sin el parche), lee /eventos del panel y arma
  líneas Q e I con lo que trae (posiciones de las líneas S: cada servo ~4 veces por segundo).
- Cada segundo escribe «H» (latido): así nota enseguida que el ssh se cortó, aunque no haya datos.
- Si al arrancar otro gemelo_relay.py tiene el puerto (una conexión anterior que quedó colgada, p. ej. porque
  se cayó la red del celular), lo cierra: gana el último. Por eso, una sola laptop con el gemelo a la vez.

No abre el puerto serie ni le manda nada al ESP32.
"""
import argparse
import json
import os
import signal
import socket
import sys
import threading
import time
import urllib.request

salida = threading.Lock()
ultimo_udp = [0.0]
vivo = threading.Event()
vivo.set()


def escribir(linea):
    with salida:
        sys.stdout.write(linea + "\n")
        sys.stdout.flush()


def hilo_panel(url):
    """Respaldo: el flujo /eventos del panel, solo mientras no llegue nada por UDP."""
    pos, carga = [None] * 12, [0] * 12
    t_imu = None
    while vivo.is_set():
        try:
            with urllib.request.urlopen(url, timeout=3) as r:
                for crudo in r:
                    if not vivo.is_set():
                        return
                    if time.monotonic() - ultimo_udp[0] < 1.0:
                        continue
                    texto = crudo.decode("utf-8", "replace").strip()
                    if not texto.startswith("data: "):
                        continue
                    d = json.loads(texto[6:])
                    for k, s in (d.get("servos") or {}).items():
                        i = int(k) - 1
                        if 0 <= i < 12 and "pos" in s:
                            pos[i], carga[i] = int(s["pos"]), int(s.get("carga", 0))
                    if None not in pos:
                        escribir("Q %d %s %s" % (int(time.monotonic() * 1000), " ".join(map(str, pos)),
                                                  " ".join(map(str, carga))))
                    imu = d.get("imu")
                    if imu and imu.get("t") != t_imu:
                        t_imu = imu.get("t")
                        a, g = imu["a"], imu["g"]
                        escribir("I %d %.4f %.4f %.4f %.2f %.2f %.2f %.2f" % (t_imu, *a[:3], *g[:3], imu.get("temp", 0.0)))
        except (BrokenPipeError, OSError):
            if not vivo.is_set():
                return
        except Exception:  # noqa: BLE001 — panel cerrado, JSON raro: reintentar
            pass
        time.sleep(2.0)


def otros_reles():
    """PIDs de los otros gemelo_relay.py que corren en la Pi."""
    propios = {os.getpid(), os.getppid()}
    pids = []
    for d in os.listdir("/proc"):
        if not d.isdigit() or int(d) in propios:
            continue
        try:
            with open("/proc/%s/cmdline" % d, "rb") as f:
                arg = f.read().split(b"\0")
        except OSError:
            continue
        if os.path.basename(arg[0]).startswith(b"python") and any(x.endswith(b"gemelo_relay.py") for x in arg[1:]):
            pids.append(int(d))
    return pids


def tomar_puerto(s, puerto):
    """Abre el puerto UDP; si lo tiene otro relé, lo cierra (primero SIGTERM y, si no suelta, SIGKILL)."""
    for sig in (None, signal.SIGTERM, signal.SIGKILL):
        if sig is not None:
            viejos = otros_reles()
            if not viejos:
                return False
            escribir("M gemelo_relay: cierro el relé anterior (pid %s, %s)" % (",".join(map(str, viejos)), sig.name))
            for pid in viejos:
                try:
                    os.kill(pid, sig)
                except OSError:
                    pass
        limite = time.monotonic() + (0.0 if sig is None else 2.0)
        while True:
            try:
                s.bind(("127.0.0.1", puerto))
                return True
            except OSError:
                if time.monotonic() >= limite:
                    break
                time.sleep(0.1)
    return False


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--udp", type=int, default=47474)
    ap.add_argument("--panel", default="http://127.0.0.1:8080/eventos")
    ap.add_argument("--bandera", default=os.path.expanduser("~/ra_cuadrupedo/config/gemelo_activo"))
    a = ap.parse_args()
    def salir(*_):                                     # que el finally borre la bandera también así
        for sig in (signal.SIGTERM, signal.SIGHUP):
            signal.signal(sig, signal.SIG_IGN)         # una segunda señal no interrumpe el cierre
        sys.exit(0)

    for sig in (signal.SIGTERM, signal.SIGHUP):
        signal.signal(sig, salir)
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    if not tomar_puerto(s, a.udp):
        escribir(f"M gemelo_relay: el puerto UDP {a.udp} está ocupado y no es de otro relé")
        return 1
    s.settimeout(0.2)
    t_latido = 0.0
    try:
        os.makedirs(os.path.dirname(a.bandera), exist_ok=True)
        with open(a.bandera, "w") as f:
            f.write("gemelo_relay.py, pid %d\n" % os.getpid())
        escribir("M gemelo_relay: listo (UDP %d, respaldo %s)" % (a.udp, a.panel))
        threading.Thread(target=hilo_panel, args=(a.panel,), daemon=True).start()
        while True:
            try:
                datos, _ = s.recvfrom(4096)
                ultimo_udp[0] = time.monotonic()
                escribir(datos.decode("utf-8", "replace").strip())
            except socket.timeout:
                pass
            if time.monotonic() - t_latido > 1.0:
                t_latido = time.monotonic()
                escribir("H")
    except (BrokenPipeError, KeyboardInterrupt, SystemExit):
        pass
    except Exception as ex:  # noqa: BLE001 — que se vea en la laptop antes de salir
        escribir("M gemelo_relay: error inesperado: %r" % (ex,))
    finally:
        vivo.clear()
        try:
            os.remove(a.bandera)
        except OSError:
            pass
        # sin vaciar stdout: con el ssh colgado, vaciarlo bloquearía la salida (y el puerto seguiría tomado)
        os._exit(0)


if __name__ == "__main__":
    sys.exit(main())
