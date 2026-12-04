#!/usr/bin/env python3
"""Enlace serie con el ESP32 del cuadrúpedo (firmware esp32/cuadrupedo v0.4).

Abre el puerto sin reiniciar el ESP32 (DTR y RTS en alto, como los deja el kernel) y lee en un hilo
las líneas de telemetría. Guarda lo último de cada tipo y las respuestas («A ...» y «M ...»).

    from enlace_esp32 import Enlace
    with Enlace() as e:
        q = e.esperar_q()                       # (t_esp, pos[12], carga[12], t_local)
        e.orden("H 0")                          # sostener los 12
        e.esperar_mensajes(r"^A H \\d+ ", 12)
        e.objetivos(pasos)                      # orden T con los 12 objetivos (mandar a 50 Hz)

Solo un programa puede tener el puerto abierto: antes hay que cerrar el panel (panel_esp32.py).
"""
import collections
import glob
import os
import re
import socket
import threading
import time

import serial


# 3-12, gemelo digital: con la bandera ~/ra_cuadrupedo/config/gemelo_activo (la crea gemelo_relay.py mientras
# corre), cada línea Q e I se copia por UDP a 127.0.0.1:47474 para la laptop. No bloquea ni lanza excepciones;
# sin la bandera no hace nada (ni abre el socket). La bandera se mira como mucho una vez por segundo.
GEMELO_BANDERA = os.path.expanduser("~/ra_cuadrupedo/config/gemelo_activo")
GEMELO_DESTINO = ("127.0.0.1", 47474)
_gemelo = {"sock": None, "activo": False, "revisado": -10.0}


def gemelo_copiar(linea):
    try:
        ahora = time.monotonic()
        if ahora - _gemelo["revisado"] > 1.0:
            _gemelo["revisado"] = ahora
            _gemelo["activo"] = os.path.exists(GEMELO_BANDERA)
            if _gemelo["activo"] and _gemelo["sock"] is None:
                s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
                s.setblocking(False)
                _gemelo["sock"] = s
        if _gemelo["activo"]:
            _gemelo["sock"].sendto(linea.encode(), GEMELO_DESTINO)
    except Exception:  # noqa: BLE001 — el gemelo nunca debe molestar al control
        pass


def resolver_puerto(puerto="auto"):
    """'auto': el ESP32 por su identificador fijo (tras un RST puede volver como ttyACM1)."""
    if puerto != "auto":
        return puerto
    candidatos = sorted(glob.glob("/dev/serial/by-id/*Espressif*")) or sorted(glob.glob("/dev/ttyACM*"))
    return candidatos[0] if candidatos else "/dev/ttyACM0"


class Enlace:
    def __init__(self, puerto="auto"):
        self.puerto = resolver_puerto(puerto)
        self.s = serial.Serial()
        self.s.port = self.puerto
        self.s.baudrate = 115200
        self.s.timeout = 0.05
        self.s.dtr = True   # así no se reinicia el ESP32 al abrir
        self.s.rts = True
        self.s.open()
        self.q = None        # (t_esp ms, pos[12], carga[12], t_local)
        self.imu = None      # (t_esp, ax, ay, az, gx, gy, gz, temp)
        self.fsr = None      # (t_esp, [DI, DD, TI, TD] en mV)
        self.mag = None      # v0.7: (t_esp, mx, my, mz en µT con los ejes del AK09916, desborde)
        self.limites = {}    # id -> (min, max) de la EEPROM
        self.servos = {}     # id -> último estado de su línea S (par activo o no, tensión, temperatura)
        self.mensajes = collections.deque(maxlen=2000)   # (t_local, texto) de las líneas A y M
        self.n_q = 0
        self._cond = threading.Condition()
        self._vivo = True
        self._hilo = threading.Thread(target=self._leer, daemon=True)
        self._hilo.start()

    # ---------- lectura ----------
    def _leer(self):
        resto = b""
        while self._vivo:
            try:
                # 18-11: read(4096) esperaba hasta el timeout (50 ms) juntando datos, y el control veía la
                # IMU y los FSR a 20 Hz en vez de 50. Así devuelve en cuanto llega algo.
                datos = self.s.read(self.s.in_waiting or 1)
            except (serial.SerialException, OSError, TypeError):
                break
            if not datos:
                continue
            resto += datos
            *lineas, resto = resto.split(b"\n")
            for l in lineas:
                self._procesar(l.decode("utf-8", "replace").strip())

    def _procesar(self, linea):
        p = linea.split()
        if not p:
            return
        if p[0] in ("Q", "I"):
            gemelo_copiar(linea)
        ahora = time.monotonic()
        try:
            with self._cond:
                if p[0] == "Q" and len(p) == 26:
                    v = [int(x) for x in p[1:]]
                    self.q = (v[0], v[1:13], v[13:25], ahora)
                    self.n_q += 1
                elif p[0] == "I" and len(p) == 9:
                    self.imu = (int(p[1]), *[float(x) for x in p[2:9]])
                elif p[0] == "N" and len(p) == 6:    # v0.7: magnetómetro (µT, ejes del AK09916, desborde)
                    self.mag = (int(p[1]), float(p[2]), float(p[3]), float(p[4]), int(p[5]))
                elif p[0] == "F" and len(p) == 6:
                    self.fsr = (int(p[1]), [int(x) for x in p[2:6]])
                elif p[0] == "L" and len(p) == 4:
                    self.limites[int(p[1])] = (int(p[2]), int(p[3]))
                elif p[0] == "S" and len(p) == 10:   # un servo por ciclo: par = registro 0x28 leído del servo
                    self.servos[int(p[2])] = {"pos": int(p[3]), "volt": float(p[4]), "temp": int(p[5]),
                                              "par": int(p[6]), "carga": int(p[7]), "t": ahora}
                elif p[0] in ("A", "M"):
                    self.mensajes.append((ahora, linea))
                else:
                    return
                self._cond.notify_all()
        except ValueError:
            pass

    # ---------- escritura ----------
    def orden(self, texto):
        """Una orden de texto (H 0, R 0, X, ?, E...)."""
        self.s.write(("\n" + texto + "\n").encode())

    def objetivos(self, pasos):
        """Orden T con los 12 objetivos en pasos (orden de los IDs)."""
        if len(pasos) != 12:
            raise ValueError("hacen falta 12 objetivos")
        self.s.write(("T " + " ".join(str(int(round(x))) for x in pasos) + "\n").encode())

    # ---------- esperas ----------
    def esperar_q(self, timeout=2.0):
        """Espera una línea Q nueva y la devuelve (o None)."""
        with self._cond:
            n0 = self.n_q
            self._cond.wait_for(lambda: self.n_q > n0, timeout)
            return self.q if self.n_q > n0 else None

    def mensajes_desde(self, t, patron=None):
        r = re.compile(patron) if patron else None
        with self._cond:
            return [m for (tm, m) in self.mensajes if tm >= t and (r is None or r.search(m))]

    def esperar_mensajes(self, patron, n=1, timeout=3.0, desde=None):
        """Espera n mensajes A/M que cumplan el patrón, recibidos después de 'desde'."""
        desde = time.monotonic() if desde is None else desde
        r = re.compile(patron)
        fin = time.monotonic() + timeout
        with self._cond:
            while True:
                hallados = [m for (tm, m) in self.mensajes if tm >= desde and r.search(m)]
                if len(hallados) >= n or time.monotonic() >= fin:
                    return hallados
                self._cond.wait(max(0.0, fin - time.monotonic()))

    # ---------- cierre ----------
    def cerrar(self):
        self._vivo = False
        self._hilo.join(timeout=1.0)
        self.s.close()

    def __enter__(self):
        return self

    def __exit__(self, *a):
        self.cerrar()
