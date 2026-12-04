#!/usr/bin/env python3
"""Panel web en vivo del ESP32 del cuadrúpedo (firmware esp32/cuadrupedo, o esp32/telemetria).

En la Pi:
    ~/ra_cuadrupedo/pi/iniciar_panel.sh
y en el navegador de la laptop o del celular: http://<ip de la Pi>:8080

Muestra los 4 FSR a 50 Hz con su historia, los umbrales de contacto con
histéresis (ajustables, se guardan en ~/ra_cuadrupedo/config/fsr_umbrales.json),
la IMU y los 12 servos. Con el firmware cuadrupedo, además, permite sostener,
soltar y mover cada articulación en pasos de 10 o 50 (el firmware valida cada
orden contra los límites de la EEPROM y una ventana de ±300 pasos). Solo deja
pasar al ESP32 órdenes con el formato esperado (H, R, D, G, V, E).

Abre el puerto sin tocar DTR ni RTS, así que no reinicia el ESP32. Para grabar
un sketch nuevo hay que cerrar el panel (grabar_esp32.sh lo cierra solo).

Solo biblioteca estándar + pyserial (python3-serial). Para probarlo sin el
robot: --simular.
"""
import argparse
import json
import math
import os
import random
import re
import socket
import threading
import time
from collections import deque
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

PIES = ["DI", "DD", "TI", "TD"]
RUTA_UMBRALES = os.path.expanduser("~/ra_cuadrupedo/config/fsr_umbrales.json")
UMBRALES_INICIALES = {p: {"subida": 800, "bajada": 400} for p in PIES}

cerrojo = threading.Lock()
fsr = deque(maxlen=3000)          # (seq, t_ms, [4 mV]); 60 s a 50 Hz
seq = 0
imu = None                        # dict
servos = {}                       # id -> dict
escaneo = {}                      # bus -> [ids]
limites = {}                      # id -> [min, max] de la EEPROM
mensajes = deque(maxlen=20)
respuestas = deque(maxlen=12)     # líneas «A» del firmware, con la hora
estado_puerto = {"conectado": False, "error": "", "lineas": 0}
cola_comandos = deque()

# Grabación de las poses (17-11): cada pose se graba a un CSV desde la orden hasta 2,5 s después
# de su duración, con las 12 posiciones y cargas a 50 Hz (líneas Q del firmware v0.3), los FSR y la IMU.
RUTA_REGISTROS = os.path.expanduser("~/ra_cuadrupedo/registros")
NOMBRE_REGISTRO = re.compile(r"^[0-9]{4}-[0-9]{2}-[0-9]{2}_[0-9]{6}_[a-z_]+_[0-9]+ms\.csv$")
grabacion = {"archivo": None, "nombre": "", "fin": 0.0, "filas": []}
ultima_grabacion = {"nombre": "", "filas": []}
ultimo_fsr = [0, 0, 0, 0]
evento_pendiente = []


def empezar_grabacion(pose, ms):
    terminar_grabacion()
    os.makedirs(RUTA_REGISTROS, exist_ok=True)
    nombre = time.strftime("%Y-%m-%d_%H%M%S_") + pose.replace(" ", "_") + "_%dms.csv" % ms
    f = open(os.path.join(RUTA_REGISTROS, nombre), "w", encoding="utf-8")
    f.write("t_ms," + ",".join("pos%d" % i for i in range(1, 13)) + "," + ",".join("carga%d" % i for i in range(1, 13))
            + ",fsr_DI,fsr_DD,fsr_TI,fsr_TD,alabeo_grados,cabeceo_grados,evento\n")
    grabacion.update(archivo=f, nombre=nombre, fin=time.time() + ms / 1000 + 2.5, filas=[])


def terminar_grabacion():
    f = grabacion["archivo"]
    if f is not None:
        f.close()
        ultima_grabacion.update(nombre=grabacion["nombre"], filas=grabacion["filas"])
        grabacion.update(archivo=None, nombre="", filas=[])


def grabar_fila(t, pos, carga):
    if grabacion["archivo"] is None:
        return
    alabeo = cabeceo = ""
    if imu:
        a = imu["a"]
        alabeo = "%.2f" % math.degrees(math.atan2(a[1], a[2]))
        cabeceo = "%.2f" % math.degrees(math.atan2(-a[0], math.hypot(a[1], a[2])))
    evento = " | ".join(evento_pendiente).replace(",", ";")
    evento_pendiente.clear()
    grabacion["archivo"].write("%d,%s,%s,%s,%s,%s,%s\n" % (t, ",".join(map(str, pos)), ",".join(map(str, carga)),
                                                          ",".join(map(str, ultimo_fsr)), alabeo, cabeceo, evento))
    grabacion["filas"].append([t, pos, carga])
    if time.time() > grabacion["fin"]:
        terminar_grabacion()


# Órdenes que se dejan pasar al ESP32 (el firmware vuelve a validarlas).
ORDEN_VALIDA = re.compile(r"^(?:[HR] (?:[0-9]|1[0-2])|D (?:[1-9]|1[0-2]) -?\d{1,4}|G (?:[1-9]|1[0-2]) \d{1,4}"
                          r"|V \d{2,3}|E|X|\?|P \d{3,5}(?: \d{1,4}){12})$")   # X y ?: firmware v0.4

# Poses en lecturas de la DI (abducción, cadera, rodilla), como en banco/poses_hub.ps1 (12/13-11).
# La TI va igual que la DI; la DD y la TD giran al revés en cadera y rodilla: 4096 - x.
# Las abducciones van en 2048 (pata vertical). Mecanismo D: theta1 = q1 + q2 + 53,5°, 4096 pasos = 360°.
POSES_DI = {
    "referencia": (2048, 2048, 2048),   # muslo recto, manivela horizontal
    "de pie": (2048, 1593, 2059),       # q1 -40,0  q2  77,5  theta1  91,0
    "agachado": (2048, 1429, 2219),     # q1 -54,4  q2 106,0  theta1 105,1
    "echado": (2048, 1258, 2344),       # q1 -69,5  q2 132,0  theta1 116,0 (17-11: límite de rodilla 132°)
}
DURACIONES = (2000, 3000, 5000)


def objetivos_pose(nombre):
    a, c, r = POSES_DI[nombre]
    p = []
    for pata in ("DI", "DD", "TI", "TD"):
        espejo = pata in ("DD", "TD")
        p += [a, 4096 - c if espejo else c, 4096 - r if espejo else r]
    return p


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


def procesar(linea):
    global seq, imu
    p = linea.split()
    if not p:
        return
    if p[0] in ("Q", "I"):
        gemelo_copiar(linea)
    try:
        if p[0] == "F" and len(p) == 6:
            with cerrojo:
                seq += 1
                fsr.append((seq, int(p[1]), [int(x) for x in p[2:6]]))
                ultimo_fsr[:] = [int(x) for x in p[2:6]]
        elif p[0] == "Q" and len(p) == 26:
            v = [int(x) for x in p[1:]]
            with cerrojo:
                grabar_fila(v[0], v[1:13], v[13:25])
        elif p[0] == "I" and len(p) == 9:
            v = [float(x) for x in p[2:9]]
            with cerrojo:
                imu = {"t": int(p[1]), "a": v[0:3], "g": v[3:6], "temp": v[6]}
        elif p[0] == "S" and len(p) in (7, 10):
            d = {"t": int(p[1]), "pos": int(p[3]), "volt": float(p[4]), "temp": int(p[5]), "par": int(p[6])}
            if len(p) == 10:  # firmware cuadrupedo: carga, objetivo y ancla
                d.update(carga=int(p[7]), obj=int(p[8]), ancla=int(p[9]))
            with cerrojo:
                servos[int(p[2])] = d
        elif p[0] == "L" and len(p) == 4:
            with cerrojo:
                limites[int(p[1])] = [int(p[2]), int(p[3])]
        elif p[0] == "B" and len(p) >= 3:
            with cerrojo:
                escaneo[p[2]] = [int(x) for x in p[3:]]
        elif p[0] == "A":
            with cerrojo:
                respuestas.append(time.strftime("%H:%M:%S ") + linea[2:])
                if grabacion["archivo"] is not None:
                    evento_pendiente.append(linea[2:])
        elif p[0] == "M":
            with cerrojo:
                mensajes.append(linea[2:])
        else:
            return
        estado_puerto["lineas"] += 1
    except ValueError:
        pass


def resolver_puerto(puerto):
    """'auto': el ESP32 por su identificador fijo (17-11: tras un RST con el puerto abierto,
    volvió como /dev/ttyACM1 en vez de ttyACM0)."""
    if puerto != "auto":
        return puerto
    import glob
    candidatos = sorted(glob.glob("/dev/serial/by-id/*Espressif*")) or sorted(glob.glob("/dev/ttyACM*"))
    return candidatos[0] if candidatos else "/dev/ttyACM0"


def hilo_serie(puerto):
    import serial
    while True:
        s = None
        try:
            s = serial.Serial()
            s.port = resolver_puerto(puerto)
            s.baudrate = 115200
            s.timeout = 0.2
            s.dtr = True   # como las deja el kernel al abrir: así no se reinicia el ESP32
            s.rts = True
            s.open()
            estado_puerto.update(conectado=True, error="")
            s.write(b"\nE\n")  # pedir el escaneo de los buses (y los límites) al conectar
            resto = b""
            while True:
                while cola_comandos:
                    s.write(cola_comandos.popleft())
                datos = s.read(4096)
                if not datos:
                    continue
                resto += datos
                *lineas, resto = resto.split(b"\n")
                for l in lineas:
                    procesar(l.decode("utf-8", "replace").strip())
        except Exception as e:  # el puerto se cae al reiniciar o desconectar el ESP32
            estado_puerto.update(conectado=False, error=str(e))
            try:
                if s is not None:
                    s.close()  # soltarlo, para que el ESP32 vuelva con el mismo nombre
            except Exception:
                pass
            time.sleep(1)


def hilo_simulado():
    """Robot inventado que obedece las órdenes como el firmware cuadrupedo (para probar el panel)."""
    t0 = time.time()
    escaneo.update({"DEL": [1, 2, 3, 4, 5, 6], "TRAS": [7, 8, 9, 10, 11, 12]})
    sim = {i: {"pos": 2048.0 + random.randint(-200, 200), "par": 0, "obj": -1, "ancla": -1} for i in range(1, 13)}
    lim = {i: ([1748, 2348] if i in (1, 4, 7, 10) else [910, 2560] if i in (2, 8) else
               [1536, 3186] if i in (5, 11) else [1479, 2617]) for i in range(1, 13)}
    for i in range(1, 13):
        procesar("L %d %d %d" % (i, *lim[i]))
    estado_puerto.update(conectado=True, error="(simulado)")
    vel, k = 300, 0
    while True:
        t = time.time() - t0
        while cola_comandos:
            orden = cola_comandos.popleft().decode().strip().split()
            c, n = orden[0], [int(x) for x in orden[1:]]
            ids = range(1, 13) if c in "HR" and n[0] == 0 else n[:1]
            for i in ids if c in ("H", "R", "D", "G") else ():
                s = sim[i]
                s.pop("vel", None)  # la velocidad de la última pose ya no vale
                if c == "H":
                    s.update(par=1, obj=int(s["pos"]), ancla=int(s["pos"]))
                    procesar(f"A H {i} ok: sostenido en {int(s['pos'])}")
                elif c == "R":
                    s.update(par=0, obj=-1, ancla=-1)
                    procesar(f"A R {i} ok: suelto")
                elif c in ("D", "G"):
                    if not s["par"]:
                        procesar(f"A G {i} rechazado: primero sostenerlo (H {i})")
                        continue
                    destino = s["obj"] + n[1] if c == "D" else n[1]
                    lo, hi = max(lim[i][0], s["ancla"] - 300), min(lim[i][1], s["ancla"] + 300)
                    if lo <= destino <= hi:
                        s["obj"] = destino
                        procesar(f"A G {i} ok: objetivo {destino}")
                    else:
                        procesar(f"A G {i} rechazado: {destino} fuera del rango permitido {lo}-{hi}")
            if c == "V":
                vel = n[0]
                procesar(f"A V ok: {vel} pasos/s")
            if c == "P":
                ms, dest = n[0], n[1:]
                suelto = [i for i in range(1, 13) if not sim[i]["par"]]
                if suelto:
                    procesar(f"A P rechazado: el servo {suelto[0]} no está sostenido (Sostener todos primero)")
                else:
                    for i in range(1, 13):
                        sim[i].update(obj=dest[i - 1], ancla=dest[i - 1],
                                      vel=max(10, abs(dest[i - 1] - sim[i]["pos"]) * 1000 / ms))
                    procesar(f"A P ok: pose en {ms} ms")
        for s in sim.values():
            if s["par"] and s["obj"] >= 0:
                paso = s.get("vel", vel) * 0.02
                s["pos"] += max(-paso, min(paso, s["obj"] - s["pos"]))
        mv = []
        for i in range(4):
            fase = (t / 4 + i * 0.25) % 1.0
            carga = max(0.0, math.sin(fase * 2 * math.pi))
            mv.append(int(2800 * carga ** 1.5 + random.uniform(0, 15)))
        procesar("F %d %d %d %d %d" % (int(t * 1000), *mv))
        procesar("I %d %.4f %.4f %.4f %.2f %.2f %.2f 34.8" % (
            int(t * 1000), 0.05 * math.sin(t), -0.03, 0.998, 1.8, -1.3, -0.5))
        k = k % 12 + 1
        s = sim[k]
        procesar("S %d %d %d 11.9 37 %d %d %d %d" % (int(t * 1000), k, int(s["pos"]), s["par"],
                                                    random.randint(-40, 40) if s["par"] else 0, s["obj"], s["ancla"]))
        posq = [int(sim[i]["pos"]) for i in range(1, 13)]
        cargaq = [(250 if i % 3 == 0 else 120) + random.randint(-30, 30) if sim[i]["par"] else 0 for i in range(1, 13)]
        procesar("Q %d %s %s" % (int(t * 1000), " ".join(map(str, posq)), " ".join(map(str, cargaq))))
        time.sleep(0.02)


def leer_umbrales():
    try:
        with open(RUTA_UMBRALES, encoding="utf-8") as f:
            u = json.load(f)
        return {p: {"subida": int(u[p]["subida"]), "bajada": int(u[p]["bajada"])} for p in PIES}
    except (OSError, ValueError, KeyError, TypeError):
        return json.loads(json.dumps(UMBRALES_INICIALES))


def guardar_umbrales(u):
    limpio = {}
    for p in PIES:
        sub, baj = int(u[p]["subida"]), int(u[p]["bajada"])
        if not (0 <= baj < sub <= 3300):
            raise ValueError(f"{p}: hace falta 0 <= bajada < subida <= 3300")
        limpio[p] = {"subida": sub, "bajada": baj}
    limpio["_nota"] = "mV en la entrada del ADC; contacto = 1 al pasar 'subida' y vuelve a 0 bajo 'bajada'"
    limpio["_guardado"] = time.strftime("%Y-%m-%d %H:%M:%S")
    os.makedirs(os.path.dirname(RUTA_UMBRALES), exist_ok=True)
    with open(RUTA_UMBRALES, "w", encoding="utf-8") as f:
        json.dump(limpio, f, indent=2, ensure_ascii=False)
    return limpio


class Manejador(BaseHTTPRequestHandler):
    def log_message(self, *a):
        pass

    def responder(self, codigo, tipo, cuerpo):
        datos = cuerpo.encode("utf-8") if isinstance(cuerpo, str) else cuerpo
        self.send_response(codigo)
        self.send_header("Content-Type", tipo)
        self.send_header("Content-Length", str(len(datos)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.write(datos)

    def do_GET(self):
        if self.path == "/":
            self.responder(200, "text/html; charset=utf-8", PAGINA)
        elif self.path == "/umbrales":
            self.responder(200, "application/json", json.dumps(leer_umbrales()))
        elif self.path == "/poses":
            self.responder(200, "application/json", json.dumps(
                {"poses": {n: objetivos_pose(n) for n in POSES_DI}, "duraciones": DURACIONES}))
        elif self.path == "/registros":
            try:
                nombres = sorted((n for n in os.listdir(RUTA_REGISTROS) if NOMBRE_REGISTRO.match(n)), reverse=True)
            except OSError:
                nombres = []
            self.responder(200, "application/json", json.dumps(nombres[:40]))
        elif self.path.startswith("/registros/"):
            nombre = self.path.split("/")[-1]
            if not NOMBRE_REGISTRO.match(nombre):  # nada de rutas raras
                self.responder(404, "text/plain", "no existe")
                return
            try:
                with open(os.path.join(RUTA_REGISTROS, nombre), "rb") as f:
                    datos = f.read()
            except OSError:
                self.responder(404, "text/plain", "no existe")
                return
            self.send_response(200)
            self.send_header("Content-Type", "text/csv; charset=utf-8")
            self.send_header("Content-Disposition", 'attachment; filename="%s"' % nombre)
            self.send_header("Content-Length", str(len(datos)))
            self.end_headers()
            self.wfile.write(datos)
        elif self.path == "/ultima":
            with cerrojo:
                u = {"nombre": ultima_grabacion["nombre"], "filas": ultima_grabacion["filas"],
                     "grabando": grabacion["nombre"]}
            self.responder(200, "application/json", json.dumps(u))
        elif self.path.startswith("/eventos"):
            self.eventos()
        else:
            self.responder(404, "text/plain", "no existe")

    def do_POST(self):
        largo = int(self.headers.get("Content-Length", 0))
        cuerpo = self.rfile.read(largo) if largo else b""
        if self.path == "/umbrales":
            try:
                u = guardar_umbrales(json.loads(cuerpo))
                self.responder(200, "application/json", json.dumps(u))
            except (ValueError, KeyError, TypeError) as e:
                self.responder(400, "text/plain; charset=utf-8", str(e))
        elif self.path == "/reescanear":
            cola_comandos.append(b"\nE\n")
            self.responder(200, "text/plain", "ok")
        elif self.path == "/pose":
            try:
                pedido = json.loads(cuerpo)
                nombre, ms = pedido["pose"], int(pedido["ms"])
                if nombre not in POSES_DI or ms not in DURACIONES:
                    raise ValueError
            except (ValueError, KeyError, TypeError):
                self.responder(400, "text/plain; charset=utf-8", "pose o duración no válida")
                return
            if not estado_puerto["conectado"]:
                self.responder(503, "text/plain; charset=utf-8", "el ESP32 no está conectado")
                return
            orden = "P %d %s" % (ms, " ".join(str(x) for x in objetivos_pose(nombre)))
            with cerrojo:
                empezar_grabacion(nombre, ms)
            cola_comandos.append(("\n" + orden + "\n").encode())
            self.responder(200, "text/plain", "ok")
        elif self.path == "/comando":
            orden = cuerpo.decode("utf-8", "replace").strip()
            if not ORDEN_VALIDA.match(orden):
                self.responder(400, "text/plain; charset=utf-8", "orden no permitida: " + orden)
                return
            if not estado_puerto["conectado"]:
                self.responder(503, "text/plain; charset=utf-8", "el ESP32 no está conectado")
                return
            # El "\n" de adelante cierra cualquier resto que haya en la línea del firmware
            # (17-11: al abrir el puerto, el eco del tty le devolvió parte de su saludo).
            cola_comandos.append(("\n" + orden + "\n").encode())
            self.responder(200, "text/plain", "ok")
        else:
            self.responder(404, "text/plain", "no existe")

    def eventos(self):
        self.send_response(200)
        self.send_header("Content-Type", "text/event-stream")
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        ultimo = 0
        with cerrojo:
            if fsr:
                ultimo = max(0, fsr[-1][0] - 500)  # al conectar, los últimos 10 s
        try:
            while True:
                with cerrojo:
                    nuevos = [(t, v) for s, t, v in fsr if s > ultimo]
                    if fsr:
                        ultimo = fsr[-1][0]
                    paquete = {
                        "fsr": nuevos,
                        "imu": imu,
                        "servos": servos,
                        "escaneo": escaneo,
                        "limites": limites,
                        "respuestas": list(respuestas),
                        "mensajes": list(mensajes)[-3:],
                        "puerto": estado_puerto,
                    }
                self.wfile.write(b"data: " + json.dumps(paquete).encode() + b"\n\n")
                self.wfile.flush()
                time.sleep(0.05)
        except (BrokenPipeError, ConnectionResetError):
            pass


PAGINA = r"""<!doctype html>
<html lang="es"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>Panel del cuadrúpedo</title>
<style>
:root { --fondo:#f6f7f9; --tarjeta:#fff; --texto:#1c2430; --suave:#667085; --borde:#e2e6ec;
        --DI:#2563eb; --DD:#d97706; --TI:#059669; --TD:#c026d3; --on:#16a34a; --off:#98a2b3; }
@media (prefers-color-scheme: dark) {
  :root { --fondo:#11151b; --tarjeta:#1a2029; --texto:#e6e9ee; --suave:#98a2b3; --borde:#2b3340;
          --DI:#60a5fa; --DD:#fbbf24; --TI:#34d399; --TD:#e879f9; --on:#22c55e; --off:#475467; } }
* { box-sizing:border-box; }
body { margin:0; font:15px/1.4 system-ui, sans-serif; background:var(--fondo); color:var(--texto); }
header { display:flex; flex-wrap:wrap; gap:12px; align-items:center; padding:12px 16px; border-bottom:1px solid var(--borde); }
header h1 { font-size:18px; margin:0; margin-right:auto; }
.pildora { font-size:13px; padding:3px 10px; border-radius:99px; background:var(--tarjeta); border:1px solid var(--borde); }
main { padding:16px; display:grid; gap:16px; max-width:1200px; margin:0 auto; }
main > * { min-width:0; }   /* que la tabla de servos se desplace dentro de su tarjeta, no la página */
.tarjeta { background:var(--tarjeta); border:1px solid var(--borde); border-radius:10px; padding:14px; }
.tarjeta h2 { font-size:14px; margin:0 0 10px; color:var(--suave); font-weight:600; letter-spacing:.02em; }
canvas { width:100%; height:260px; display:block; }
.pies { display:grid; grid-template-columns:repeat(auto-fit, minmax(240px, 1fr)); gap:12px; }
.pie { border:1px solid var(--borde); border-radius:10px; padding:12px; border-top:4px solid var(--c); }
.pie .fila { display:flex; align-items:baseline; justify-content:space-between; }
.pie .nombre { font-weight:700; color:var(--c); font-size:16px; }
.pie .mv { font-size:28px; font-variant-numeric:tabular-nums; font-weight:650; }
.estado { font-size:13px; font-weight:700; padding:2px 10px; border-radius:99px; color:#fff; background:var(--off); }
.estado.on { background:var(--on); }
.pie label { display:flex; align-items:center; gap:8px; font-size:13px; color:var(--suave); margin-top:6px; }
.pie input[type=range] { flex:1; accent-color:var(--c); }
.pie .num { width:58px; text-align:right; font-variant-numeric:tabular-nums; color:var(--texto); }
.pie .datos { font-size:12px; color:var(--suave); margin-top:6px; font-variant-numeric:tabular-nums; }
.botones { display:flex; flex-wrap:wrap; gap:8px; margin-top:12px; }
button { font:inherit; font-size:14px; padding:7px 14px; border-radius:8px; border:1px solid var(--borde);
         background:var(--tarjeta); color:var(--texto); cursor:pointer; }
button.principal { background:var(--DI); border-color:var(--DI); color:#fff; }
.dos { display:grid; grid-template-columns:repeat(auto-fit, minmax(320px, 1fr)); gap:16px; }
table { width:100%; border-collapse:collapse; font-size:13px; font-variant-numeric:tabular-nums; }
th, td { text-align:right; padding:4px 6px; border-bottom:1px solid var(--borde); }
th:first-child, td:first-child { text-align:left; }
.aviso { color:#dc2626; font-weight:600; }
.imu { display:grid; grid-template-columns:repeat(3, 1fr); gap:8px; font-variant-numeric:tabular-nums; }
.imu div b { display:block; font-size:22px; }
.imu div span { font-size:12px; color:var(--suave); }
#nota { font-size:13px; color:var(--suave); min-height:1.4em; }
.mando { display:flex; flex-wrap:wrap; gap:10px; align-items:center; }
.mando label { font-size:13px; color:var(--suave); }
button.peligro { background:#dc2626; border-color:#dc2626; color:#fff; font-weight:700; padding:10px 22px; }
table.servos td { white-space:nowrap; }
table.servos td.mas { text-align:left; font-size:12px; color:var(--suave); }
table.servos tr.pata td { background:var(--fondo); font-weight:700; text-align:left; }
table.servos button { font-size:12px; padding:3px 8px; margin:1px; }
table.servos button:disabled { opacity:.35; cursor:default; }
.sost { color:var(--on); font-weight:700; }
#respuestas { font:12px/1.5 ui-monospace, monospace; color:var(--suave); margin-top:10px; white-space:pre-wrap; }
#respuestas .rech { color:#dc2626; }
.ayuda { font-size:12px; color:var(--suave); margin:8px 0 0; }
</style></head><body>
<header><h1>Panel del cuadrúpedo</h1>
<span class="pildora" id="puerto">conectando…</span>
<span class="pildora" id="tasa">— Hz</span>
<a class="pildora" href="javascript:location.href='http://'+location.hostname+':8081'">Mando del trote ↗</a></header>
<main>
<section class="tarjeta">
  <h2>FSR: últimos <select id="ventana"><option>5</option><option selected>10</option><option>30</option><option>60</option></select> s (mV)</h2>
  <canvas id="grafica"></canvas>
</section>
<section class="tarjeta">
  <h2>Contacto por pie (histéresis: se activa al pasar la subida y se suelta bajo la bajada)</h2>
  <div class="pies" id="pies"></div>
  <div class="botones">
    <button class="principal" id="guardar">Guardar umbrales en la Pi</button>
    <button id="reiniciarMM">Reiniciar mín./máx.</button>
    <button id="reposo">Bajada = reposo + 150 mV</button>
  </div>
  <div id="nota"></div>
</section>
<section class="tarjeta"><h2>IMU (marco del cuerpo)</h2><div class="imu" id="imu"></div></section>
<section class="tarjeta"><h2>Poses (los 12 a la vez, llegan juntos)</h2>
  <div class="mando" id="botonesPose"></div>
  <div class="mando" style="margin-top:8px"><label>Duración <select id="durPose"></select></label>
    <span class="ayuda" style="margin:0">Primero «Sostener todos» (abajo). Con el robot en la cuna o sostenido.</span></div>
  <div style="overflow-x:auto;margin-top:8px"><table id="tablaPoses"></table></div>
</section>
<section class="tarjeta"><h2>Última pose grabada <span id="grabNombre" style="font-weight:400"></span></h2>
  <div class="ayuda" style="margin:0 0 6px">Color = pata (DI azul, DD ámbar, TI verde, TD fucsia) · línea: continua = cadera,
    rayada = rodilla, punteada = abducción. 50 Hz.</div>
  <div style="font-size:13px;color:var(--suave)">Carga [%]</div><canvas id="grafCarga" style="height:200px"></canvas>
  <div style="font-size:13px;color:var(--suave);margin-top:8px">Posición respecto del inicio [pasos] (10 pasos = 0,9°)</div>
  <canvas id="grafPos" style="height:200px"></canvas>
  <details style="margin-top:8px"><summary style="cursor:pointer;font-size:13px">Grabaciones guardadas en la Pi (CSV)</summary>
    <div id="listaReg" style="font-size:13px;line-height:1.7;margin-top:6px"></div></details>
</section>
<section class="tarjeta"><h2>Servos <button id="reescanear" style="float:right;font-size:12px;padding:3px 10px">Reescanear</button></h2>
  <div class="mando">
    <button class="peligro" id="soltarTodos">SOLTAR TODOS</button>
    <button id="sostenerTodos">Sostener todos</button>
    <label>Velocidad <select id="vel"><option value="100">100 pasos/s</option><option value="200">200 pasos/s</option>
      <option value="300" selected>300 pasos/s</option><option value="450">450 pasos/s</option></select></label>
  </div>
  <div id="escaneo" style="font-size:13px;margin:8px 0 6px"></div>
  <div style="overflow-x:auto"><table class="servos"><thead><tr><th>Servo</th><th>«+» =</th><th>Pos.</th><th>° desde 2048</th>
    <th>Objetivo</th><th>Carga</th><th>V</th><th>°C</th><th>Par</th><th>Permitido</th><th>Mover</th></tr></thead>
    <tbody id="servos"></tbody></table></div>
  <div id="respuestas"></div>
  <p class="ayuda">10 pasos = 0,9° · 50 pasos = 4,4°. Para mover, primero «Sostener»: activa el par donde está, sin saltos.
    El ESP32 rechaza destinos fuera de los límites del servo o a más de 300 pasos (26°) de donde se lo sostuvo.</p>
</section>
</main>
<script>
const PIES = ["DI","DD","TI","TD"];
const NOMBRES = {DI:"Delantera izq.", DD:"Delantera der.", TI:"Trasera izq.", TD:"Trasera der."};
const SERVO = ["", "DI abd.","DI cadera","DI rodilla","DD abd.","DD cadera","DD rodilla","TI abd.","TI cadera","TI rodilla","TD abd.","TD cadera","TD rodilla"];
// Sentido de «+» de cada servo, según la calibración (memoria del 8-11 al 13-11).
const MAS = ["", "pie adentro","pie adelante","sube manivela","pie afuera (por confirmar)","pie atrás","baja manivela",
             "pie afuera","pie adelante","sube manivela","pie adentro","pie atrás","baja manivela"];
async function orden(texto){
  const r = await fetch("/comando", {method:"POST", body: texto});
  if (!r.ok) document.getElementById("respuestas").textContent = "No se envió «" + texto + "»: " + await r.text();
}
const css = getComputedStyle(document.documentElement);
const color = p => css.getPropertyValue("--"+p).trim();
const coma = (x, d) => x.toFixed(d).replace(".", ",");
let umbrales = {}, contacto = {DI:false,DD:false,TI:false,TD:false}, cambios = {DI:0,DD:0,TI:0,TD:0};
let mm = {}, hist = [], ultimoT = 0, muestras = 0, tasaT0 = performance.now();
function reiniciarMM(){ PIES.forEach(p => mm[p] = {min: Infinity, max: -Infinity}); }
reiniciarMM();

function construirPies(){
  const cont = document.getElementById("pies"); cont.innerHTML = "";
  PIES.forEach(p => {
    const d = document.createElement("div"); d.className = "pie"; d.style.setProperty("--c", color(p));
    d.innerHTML = `<div class="fila"><span class="nombre">${p} <small style="font-weight:400;color:var(--suave)">${NOMBRES[p]}</small></span>
      <span class="estado" id="e${p}">SIN CONTACTO</span></div>
      <div class="fila"><span class="mv" id="mv${p}">—</span><span style="color:var(--suave)">mV</span></div>
      <label>Subida <input type="range" min="0" max="3300" step="10" id="s${p}"><span class="num" id="sn${p}"></span></label>
      <label>Bajada <input type="range" min="0" max="3300" step="10" id="b${p}"><span class="num" id="bn${p}"></span></label>
      <div class="datos" id="d${p}"></div>`;
    cont.appendChild(d);
    for (const k of ["s","b"]) {
      const r = document.getElementById(k+p);
      r.value = umbrales[p][k==="s" ? "subida" : "bajada"];
      r.oninput = () => {
        let s = +document.getElementById("s"+p).value, b = +document.getElementById("b"+p).value;
        if (b >= s) { if (k==="s") b = Math.max(0, s-10); else s = Math.min(3300, b+10); }
        umbrales[p] = {subida:s, bajada:b}; pintarUmbrales(p);
      };
    }
    pintarUmbrales(p);
  });
}
function pintarUmbrales(p){
  document.getElementById("s"+p).value = umbrales[p].subida;
  document.getElementById("b"+p).value = umbrales[p].bajada;
  document.getElementById("sn"+p).textContent = umbrales[p].subida;
  document.getElementById("bn"+p).textContent = umbrales[p].bajada;
}

function actualizarContacto(p, mv){
  const u = umbrales[p]; const antes = contacto[p];
  if (!contacto[p] && mv >= u.subida) contacto[p] = true;
  else if (contacto[p] && mv <= u.bajada) contacto[p] = false;
  if (contacto[p] !== antes) cambios[p]++;
}

const cv = document.getElementById("grafica"), cx = cv.getContext("2d");
function dibujar(){
  const dpr = window.devicePixelRatio || 1, W = cv.clientWidth, H = cv.clientHeight;
  if (cv.width !== W*dpr || cv.height !== H*dpr) { cv.width = W*dpr; cv.height = H*dpr; }
  cx.setTransform(dpr,0,0,dpr,0,0); cx.clearRect(0,0,W,H);
  const izq = 44, abajo = 18, ancho = W-izq-8, alto = H-abajo-6;
  const ventana = +document.getElementById("ventana").value * 1000;
  const y = mv => 6 + alto * (1 - Math.min(3300, Math.max(0, mv)) / 3300);
  cx.font = "11px system-ui"; cx.fillStyle = css.getPropertyValue("--suave"); cx.strokeStyle = css.getPropertyValue("--borde");
  cx.lineWidth = 1;
  for (let mv = 0; mv <= 3300; mv += 500) {
    cx.beginPath(); cx.moveTo(izq, y(mv)); cx.lineTo(izq+ancho, y(mv)); cx.stroke();
    cx.fillText(mv, 4, y(mv)+4);
  }
  cx.fillText("−" + (ventana/1000) + " s", izq, H-4); cx.fillText("ahora", izq+ancho-30, H-4);
  if (!hist.length) return;
  const tFin = hist[hist.length-1][0], tIni = tFin - ventana;
  const x = t => izq + ancho * (t - tIni) / ventana;
  PIES.forEach((p, i) => {
    cx.strokeStyle = color(p); cx.setLineDash([4,4]); cx.globalAlpha = 0.55;
    for (const k of ["subida","bajada"]) { cx.beginPath(); cx.moveTo(izq, y(umbrales[p][k])); cx.lineTo(izq+ancho, y(umbrales[p][k])); cx.stroke(); }
    cx.setLineDash([]); cx.globalAlpha = 1; cx.lineWidth = 2; cx.beginPath();
    let empezo = false;
    for (const [t, v] of hist) { if (t < tIni) continue; const X = x(t), Y = y(v[i]); if (!empezo) { cx.moveTo(X,Y); empezo = true; } else cx.lineTo(X,Y); }
    cx.stroke(); cx.lineWidth = 1;
  });
}

function recibir(d){
  for (const [t, v] of d.fsr) {
    if (t < ultimoT - 1000) hist = [];   // el ESP32 se reinició
    ultimoT = t; hist.push([t, v]); muestras++;
    PIES.forEach((p, i) => { actualizarContacto(p, v[i]); mm[p].min = Math.min(mm[p].min, v[i]); mm[p].max = Math.max(mm[p].max, v[i]); });
  }
  if (hist.length && hist[0][0] < ultimoT - 61000) hist = hist.filter(h => h[0] >= ultimoT - 61000);
  if (hist.length) {
    const v = hist[hist.length-1][1];
    PIES.forEach((p, i) => {
      document.getElementById("mv"+p).textContent = v[i];
      const e = document.getElementById("e"+p); e.textContent = contacto[p] ? "CONTACTO" : "SIN CONTACTO"; e.classList.toggle("on", contacto[p]);
      document.getElementById("d"+p).textContent = `mín. ${isFinite(mm[p].min)?mm[p].min:"—"} · máx. ${isFinite(mm[p].max)?mm[p].max:"—"} mV · cambios ${cambios[p]}`;
    });
  }
  const pu = d.puerto; document.getElementById("puerto").textContent = pu.conectado ? "ESP32 conectado " + (pu.error||"") : "ESP32 desconectado: " + pu.error;
  if (d.imu) {
    const a = d.imu.a, g = d.imu.g, m = Math.hypot(...a);
    const alabeo = Math.atan2(a[1], a[2]) * 57.2958, cabeceo = Math.atan2(-a[0], Math.hypot(a[1], a[2])) * 57.2958;
    document.getElementById("imu").innerHTML =
      `<div><b>${coma(alabeo,1)}°</b><span>alabeo (+ = lado derecho abajo)</span></div>
       <div><b>${coma(cabeceo,1)}°</b><span>cabeceo (+ = nariz abajo)</span></div>
       <div><b>${coma(m,3)} g</b><span>|a|</span></div>
       <div><b>${a.map(x=>coma(x,2)).join(" ")}</b><span>a [g] x y z</span></div>
       <div><b>${g.map(x=>coma(x,1)).join(" ")}</b><span>giro [°/s]</span></div>
       <div><b>${coma(d.imu.temp,1)} °C</b><span>temperatura</span></div>`;
  }
  const esc = d.escaneo, okDel = JSON.stringify(esc.DEL)==="[1,2,3,4,5,6]", okTras = JSON.stringify(esc.TRAS)==="[7,8,9,10,11,12]";
  document.getElementById("escaneo").innerHTML = `DEL: ${(esc.DEL||[]).join(" ")||"—"} · TRAS: ${(esc.TRAS||[]).join(" ")||"—"}` +
    ((esc.DEL && !(okDel && okTras)) ? ' <span class="aviso">(esperado DEL 1–6 y TRAS 7–12)</span>' : "");
  pintarServos(d);
  const resp = d.respuestas || [];
  document.getElementById("respuestas").innerHTML = resp.slice(-6).reverse()
    .map(t => `<div class="${/rechaz|error|no reconocida/.test(t) ? "rech" : ""}">${t.replace(/</g,"&lt;")}</div>`).join("");
}

// La tabla se arma una vez y después solo se actualizan las celdas: así los botones no se
// recrean a 20 Hz y los clics no se pierden.
function armarServos(){
  let filas = "";
  for (let id = 1; id <= 12; id++) {
    if (id % 3 === 1) filas += `<tr class="pata"><td colspan="11">${["DI","DD","TI","TD"][(id-1)/3]} · ${NOMBRES[["DI","DD","TI","TD"][(id-1)/3]]}</td></tr>`;
    filas += `<tr id="fila${id}"><td>${id} ${SERVO[id]}</td><td class="mas">${MAS[id]}</td>
      <td id="pos${id}">—</td><td id="gr${id}">—</td><td id="obj${id}">—</td><td id="car${id}">—</td>
      <td id="v${id}">—</td><td id="t${id}">—</td><td id="par${id}">—</td><td id="ran${id}">—</td>
      <td><button data-o="H ${id}">Sostener</button><button data-o="R ${id}">Soltar</button>
        <button class="mov" data-o="D ${id} -50">−50</button><button class="mov" data-o="D ${id} -10">−10</button>
        <button class="mov" data-o="D ${id} 10">+10</button><button class="mov" data-o="D ${id} 50">+50</button></td></tr>`;
  }
  const tb = document.getElementById("servos"); tb.innerHTML = filas;
  tb.onclick = ev => { const b = ev.target.closest("button"); if (b && !b.disabled) orden(b.dataset.o); };
}
armarServos();

function pintarServos(d){
  for (let id = 1; id <= 12; id++) {
    const s = d.servos[id], L = (d.limites || {})[id];
    const fijar = (k, v) => { const e = document.getElementById(k+id); if (e.innerHTML !== String(v)) e.innerHTML = v; };
    const sost = s && s.par === 1 && s.obj !== undefined && s.obj >= 0;
    if (!s) { fijar("pos", "—"); }
    else if (s.pos === -9999) { fijar("pos", '<span class="aviso">sin respuesta</span>'); }
    else {
      fijar("pos", s.pos); fijar("gr", coma((s.pos - 2048) / 11.378, 1) + "°");
      fijar("obj", sost ? s.obj : "—");
      fijar("car", s.carga === undefined ? "—" : coma(s.carga / 10, 1) + " %");
      fijar("v", coma(s.volt, 1)); fijar("t", s.temp);
      fijar("par", s.par === 1 ? '<span class="sost">activo</span>' : (s.par === 0 ? "libre" : "?"));
    }
    if (L) {
      if (sost) fijar("ran", Math.max(L[0], s.ancla - 300) + "–" + Math.min(L[1], s.ancla + 300));
      else fijar("ran", L[0] < 0 ? "?" : L[0] + "–" + L[1] + " (EEPROM)");
    }
    document.querySelectorAll(`#fila${id} button.mov`).forEach(b => b.disabled = !sost);
  }
}

setInterval(() => {
  const ahora = performance.now();
  document.getElementById("tasa").textContent = Math.round(muestras * 1000 / (ahora - tasaT0)) + " Hz";
  muestras = 0; tasaT0 = ahora;
}, 2000);
(function bucle(){ dibujar(); requestAnimationFrame(bucle); })();

document.getElementById("guardar").onclick = async () => {
  const r = await fetch("/umbrales", {method:"POST", body: JSON.stringify(umbrales)});
  document.getElementById("nota").textContent = r.ok ? "Umbrales guardados en la Pi (" + new Date().toLocaleTimeString("es-PE") + ")." : "No se guardó: " + await r.text();
};
document.getElementById("reiniciarMM").onclick = () => { reiniciarMM(); PIES.forEach(p => cambios[p] = 0); };
document.getElementById("reposo").onclick = () => {
  PIES.forEach(p => { if (isFinite(mm[p].min)) { const b = Math.min(3200, mm[p].min + 150); umbrales[p] = {bajada:b, subida:Math.max(umbrales[p].subida, b+100)}; pintarUmbrales(p); } });
  document.getElementById("nota").textContent = "Bajada puesta en el mínimo registrado + 150 mV (con los pies en el aire). Falta guardar.";
};
document.getElementById("reescanear").onclick = () => fetch("/reescanear", {method:"POST"});
document.getElementById("soltarTodos").onclick = () => orden("R 0");
// Confirmación en la página, no con confirm(): el navegador integrado de la app no muestra esos diálogos.
let armadoSostener = null;
document.getElementById("sostenerTodos").onclick = ev => {
  const b = ev.target;
  if (armadoSostener) {
    clearTimeout(armadoSostener); armadoSostener = null;
    b.textContent = "Sostener todos"; orden("H 0");
    return;
  }
  b.textContent = "¿Seguro? Toca otra vez para sostener los 12";
  armadoSostener = setTimeout(() => { armadoSostener = null; b.textContent = "Sostener todos"; }, 3000);
};
document.getElementById("vel").onchange = ev => orden("V " + ev.target.value);

// --- Gráficas de la última pose grabada ---
let ultimaNombre = null;
function graficar(id, filas, valor, unidad){
  const cv = document.getElementById(id), cx = cv.getContext("2d");
  const dpr = window.devicePixelRatio || 1, W = cv.clientWidth, H = cv.clientHeight;
  cv.width = W * dpr; cv.height = H * dpr; cx.setTransform(dpr,0,0,dpr,0,0); cx.clearRect(0,0,W,H);
  if (!filas.length) return;
  const t0 = filas[0][0], t1 = filas[filas.length-1][0] || t0 + 1;
  let lo = Infinity, hi = -Infinity;
  filas.forEach(f => { for (let i = 0; i < 12; i++) { const v = valor(f, i); if (v !== null) { lo = Math.min(lo, v); hi = Math.max(hi, v); } } });
  if (!isFinite(lo)) return;
  if (hi - lo < 1) { hi += 1; lo -= 1; }
  const izq = 44, ancho = W - izq - 8, alto = H - 22;
  const X = t => izq + ancho * (t - t0) / Math.max(1, t1 - t0), Y = v => 4 + alto * (1 - (v - lo) / (hi - lo));
  cx.font = "11px system-ui"; cx.fillStyle = css.getPropertyValue("--suave"); cx.strokeStyle = css.getPropertyValue("--borde");
  for (let k = 0; k <= 4; k++) { const v = lo + (hi - lo) * k / 4; cx.beginPath(); cx.moveTo(izq, Y(v)); cx.lineTo(izq+ancho, Y(v)); cx.stroke(); cx.fillText(coma(v, Math.abs(hi-lo) < 20 ? 1 : 0), 2, Y(v)+4); }
  cx.fillText("0 s", izq, H - 4); cx.fillText(coma((t1 - t0) / 1000, 1) + " s", izq + ancho - 30, H - 4);
  const PATA = ["DI","DD","TI","TD"], RAYA = [[2,3],[],[7,4]];  // abducción, cadera, rodilla
  for (let i = 0; i < 12; i++) {
    cx.strokeStyle = color(PATA[Math.floor(i/3)]); cx.setLineDash(RAYA[i % 3]); cx.lineWidth = 1.6; cx.beginPath();
    let empezo = false;
    filas.forEach(f => { const v = valor(f, i); if (v === null) return; if (!empezo) { cx.moveTo(X(f[0]), Y(v)); empezo = true; } else cx.lineTo(X(f[0]), Y(v)); });
    cx.stroke();
  }
  cx.setLineDash([]);
}
async function revisarGrabacion(){
  try {
    const r = await (await fetch("/ultima")).json();
    document.getElementById("grabNombre").textContent = r.grabando ? "· grabando " + r.grabando + "…" : (r.nombre ? "· " + r.nombre : "· (todavía ninguna)");
    if (r.nombre && r.nombre !== ultimaNombre) {
      ultimaNombre = r.nombre;
      const f = r.filas, ini = f.length ? f[0][1] : [];
      graficar("grafCarga", f, (x, i) => x[1][i] === -9999 ? null : x[2][i] / 10);
      graficar("grafPos", f, (x, i) => (x[1][i] === -9999 || ini[i] === -9999) ? null : x[1][i] - ini[i]);
      const lista = await (await fetch("/registros")).json();
      document.getElementById("listaReg").innerHTML = lista.map(n => `<a href="/registros/${n}" download>${n}</a>`).join("<br>") || "—";
    }
  } catch (e) {}
}
setInterval(revisarGrabacion, 2000); revisarGrabacion();

fetch("/poses").then(r => r.json()).then(d => {
  const sel = document.getElementById("durPose");
  sel.innerHTML = d.duraciones.map(ms => `<option value="${ms}" ${ms===3000?"selected":""}>${coma(ms/1000,0)} s</option>`).join("");
  const bot = document.getElementById("botonesPose");
  Object.keys(d.poses).forEach(nombre => {
    const b = document.createElement("button"); b.textContent = nombre[0].toUpperCase() + nombre.slice(1);
    b.onclick = async () => {
      const r = await fetch("/pose", {method:"POST", body: JSON.stringify({pose: nombre, ms: +sel.value})});
      if (!r.ok) document.getElementById("respuestas").textContent = "No se envió la pose: " + await r.text();
    };
    bot.appendChild(b);
  });
  let t = "<thead><tr><th>Pose</th>" + ["DI","DD","TI","TD"].map(p => `<th>${p} abd/cad/rod</th>`).join("") + "</tr></thead><tbody>";
  for (const [nombre, p] of Object.entries(d.poses))
    t += `<tr><td>${nombre}</td>` + [0,3,6,9].map(k => `<td>${p[k]} / ${p[k+1]} / ${p[k+2]}</td>`).join("") + "</tr>";
  document.getElementById("tablaPoses").innerHTML = t + "</tbody>";
});

fetch("/umbrales").then(r => r.json()).then(u => {
  umbrales = u; construirPies();
  const es = new EventSource("/eventos");
  es.onmessage = ev => recibir(JSON.parse(ev.data));
  es.onerror = () => { document.getElementById("puerto").textContent = "sin conexión con la Pi"; };
});
</script></body></html>
"""


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--puerto", default="auto", help="'auto' busca el ESP32 en /dev/serial/by-id")
    ap.add_argument("--http", type=int, default=8080)
    ap.add_argument("--simular", action="store_true", help="datos inventados, para probar el panel sin el robot")
    a = ap.parse_args()
    if a.simular:
        threading.Thread(target=hilo_simulado, daemon=True).start()
    else:
        threading.Thread(target=hilo_serie, args=(a.puerto,), daemon=True).start()
    srv = ThreadingHTTPServer(("0.0.0.0", a.http), Manejador)
    srv.daemon_threads = True
    print(f"Panel en http://0.0.0.0:{a.http}  (Ctrl+C para cerrar)", flush=True)
    try:
        srv.serve_forever()
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()
