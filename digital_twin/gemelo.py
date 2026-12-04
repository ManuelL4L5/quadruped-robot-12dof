#!/usr/bin/env python3
"""Gemelo digital del cuadrúpedo: el robot REAL (o un registro) en RViz o en Gazebo, en tiempo real.

Lee las líneas del firmware del ESP32 (Q: 12 posiciones en pasos y 12 cargas; I: acelerómetro en g y
giroscopio en °/s, en el marco del cuerpo) y publica:

  --salida rviz    /joint_states con los 12 ángulos del URDF (pasos → ángulos con raspberry_pi/calibracion.py) y la
                   TF odom→base_link: alabeo y cabeceo de la IMU (acelerómetro con filtro de 0,2 s, como el
                   HQP), guiñada 0, x = y = 0 y la altura que deja el pie más bajo en z = 0. Además:
                   /gemelo/suelo, un plano por los 4 pies (así se ve la mesa inclinada), y /gemelo/texto.
  --salida gazebo  los mismos ángulos al JTC de Gazebo (/joint_trajectory_controller/joint_trajectory, como
                   base_lazo_abierto.py --destino gazebo): el robot simulado los sigue con su propia física.

Fuentes (--fuente):
  csv:<ruta>     repite un registro CSV de los programas del robot a velocidad real, en bucle. Ángulos: qm1..qm12 (medidos),
                 pos1..pos12 (pasos, grabaciones del panel) o q1..q12 (pedidos). Inclinación: imu_alabeo e
                 imu_cabeceo (°), alabeo_grados y cabeceo_grados (°) o ax, ay, az (g).
  stdin          líneas Q/I del firmware por la entrada estándar.
  panel[:host]   el panel de la Pi tal como está, SIN cambios: ssh.exe cuadrupedo curl -sN .../eventos.
                 Posiciones de las líneas S (cada servo ~4 veces por segundo). Solo mientras el panel corre:
                 las rutinas lo cierran.
  ssh[:host]     ssh.exe cuadrupedo python3 -u ~/ra_cuadrupedo/pi/gemelo_relay.py: líneas Q/I a 50 Hz, también
                 durante las rutinas. Necesita raspberry_pi/gemelo_relay.py en la Pi (enlace_esp32.py y panel_esp32.py ya copian las líneas).
  cmd:<comando>  cualquier comando que escriba líneas Q/I o el flujo del panel (pruebas).
  udp[:puerto]   lo que reenvía otro gemelo con --reenviar (47475 por defecto). Así RViz y Gazebo siguen al
                 robot a la vez con UNA sola conexión ssh: el relé de la Pi atiende a un solo gemelo (el último
                 que se conecta cierra al anterior).
  host: IP para HostName (p. ej. ssh:192.168.1.50). Sin él, el alias «cuadrupedo» del ssh de Windows.

--reenviar PUERTO: copia cada línea recibida a 127.0.0.1:PUERTO por UDP (gemelo.sh lo hace al 47475).

Solo lee: no abre el puerto serie ni manda nada al robot.
"""
import argparse
import csv
import json
import math
import os
import re
import socket
import subprocess
import sys
import threading
import time
import xml.etree.ElementTree as ET

import numpy as np

AQUI = os.path.dirname(os.path.abspath(__file__))
sys.dont_write_bytecode = True                       # que no deje __pycache__ en raspberry_pi/
sys.path.insert(0, os.path.normpath(os.path.join(AQUI, "..", "raspberry_pi")))
import calibracion as cal  # noqa: E402

SSH = "/mnt/c/Windows/System32/OpenSSH/ssh.exe"   # el ssh de Windows: tiene la llave y el alias «cuadrupedo»
PUERTO_REENVIO = 47475                 # gemelo.sh reenvía aquí; gemelo_gazebo.sh udp lo toma
URDF_DEFECTO = os.path.join(AQUI, "urdf", "ra_cuadrupedo_gemelo_barras.urdf")
G = math.degrees


# ---------------------------------------------------------------- cinemática directa con el URDF
def rot_rpy(r, p, y):
    """R = Rz(y)·Ry(p)·Rx(r), la convención del URDF y de las TF."""
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                     [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                     [-sp, cp * sr, cp * cr]])


def rot_eje(eje, q):
    """Rotación de q rad alrededor de un eje unitario (Rodrigues)."""
    x, y, z = eje
    c, s = math.cos(q), math.sin(q)
    v = 1 - c
    return np.array([[c + x * x * v, x * y * v - z * s, x * z * v + y * s],
                     [y * x * v + z * s, c + y * y * v, y * z * v - x * s],
                     [z * x * v - y * s, z * y * v + x * s, c + z * z * v]])


def cuaternion(r, p, y):
    """(x, y, z, w) de los ángulos de Euler r, p, y (misma convención que rot_rpy)."""
    cr, sr = math.cos(r / 2), math.sin(r / 2)
    cp, sp = math.cos(p / 2), math.sin(p / 2)
    cy, sy = math.cos(y / 2), math.sin(y / 2)
    return (sr * cp * cy - cr * sp * sy, cr * sp * cy + sr * cp * sy, cr * cp * sy - sr * sp * cy,
            cr * cp * cy + sr * sp * sy)


def _numeros(texto, n):
    return [float(x) for x in texto.split()] if texto else [0.0] * n


class Modelo:
    """Lo justo del URDF para ubicar los pies respecto de base_link (y los límites, para Gazebo)."""

    def __init__(self, ruta):
        raiz = ET.parse(ruta).getroot()
        self.juntas = {}            # eslabón hijo -> (padre, nombre, tipo, T del origen, eje)
        self.limites = {}           # nombre -> (inferior, superior)
        for j in raiz.findall("joint"):
            o = j.find("origin")
            T = np.eye(4)
            T[:3, :3] = rot_rpy(*_numeros(o.get("rpy") if o is not None else None, 3))
            T[:3, 3] = _numeros(o.get("xyz") if o is not None else None, 3)
            e = j.find("axis")
            eje = np.array(_numeros(e.get("xyz") if e is not None else "1 0 0", 3))
            eje = eje / np.linalg.norm(eje)
            self.juntas[j.find("child").get("link")] = (j.find("parent").get("link"), j.get("name"),
                                                         j.get("type"), T, eje)
            lim = j.find("limit")
            if j.get("type") == "revolute" and lim is not None:
                self.limites[j.get("name")] = (float(lim.get("lower")), float(lim.get("upper")))
        self.moviles = [j.get("name") for j in raiz.findall("joint") if j.get("type") in ("revolute", "continuous")]
        self.pies, self.radio = [], {}
        for eslabon in raiz.findall("link"):
            nombre = eslabon.get("name", "")
            if not nombre.endswith("_pie"):
                continue
            esfera = None
            for camino in ("collision/geometry/sphere", "visual/geometry/sphere"):
                esfera = eslabon.find(camino)
                if esfera is not None:
                    break
            self.pies.append(nombre)
            self.radio[nombre] = float(esfera.get("radius")) if esfera is not None else 0.0

    def en_base(self, eslabon, q):
        """Matriz 4x4 del eslabón en base_link, con q = {nombre de la junta: ángulo}."""
        T = np.eye(4)
        while eslabon in self.juntas:
            padre, nombre, tipo, T0, eje = self.juntas[eslabon]
            if tipo in ("revolute", "continuous"):
                R = np.eye(4)
                R[:3, :3] = rot_eje(eje, q.get(nombre, 0.0))
                T = T0 @ R @ T
            else:
                T = T0 @ T
            eslabon = padre
        return T


# ---------------------------------------------------------------- estado compartido
class Estado:
    def __init__(self, tau):
        self.cerrojo = threading.Lock()
        self.tau = tau
        self.q = None               # 12 ángulos del URDF (rad), en el orden de cal.NOMBRES
        self.t_q = 0.0              # time.monotonic() de los últimos ángulos
        self.n_q = 0
        self.incl = (0.0, 0.0)      # alabeo, cabeceo (rad)
        self._f = None              # acelerómetro filtrado (g)
        self._t_imu = None
        self.pasos_panel = [None] * 12
        self.vivo = 0.0             # último dato o latido
        self.etiqueta = "sin fuente"
        self.proc = None

    def poner_q(self, q):
        with self.cerrojo:
            self.q = [float(v) for v in q]
            self.t_q = self.vivo = time.monotonic()
            self.n_q += 1

    def poner_pasos(self, pasos):
        if all(p is not None and p != -9999 for p in pasos):
            self.poner_q(cal.a_angulos(pasos))

    def poner_acel(self, ax, ay, az, t_s):
        """Acelerómetro (g, marco del cuerpo) con su hora (s). Filtro de primer orden de constante tau."""
        with self.cerrojo:
            dt = None if self._t_imu is None else t_s - self._t_imu
            if dt == 0:
                return                                  # muestra repetida (el panel reenvía la última)
            if dt is None or dt < 0 or dt > 2.0 or self._f is None:
                self._f = [ax, ay, az]                  # primera muestra, o el ESP32 se reinició
            else:
                a = 1 - math.exp(-dt / self.tau)
                self._f = [f + a * (n - f) for f, n in zip(self._f, (ax, ay, az))]
            self._t_imu = t_s
            fx, fy, fz = self._f
            self.incl = (math.atan2(fy, fz), math.atan2(-fx, math.hypot(fy, fz)))

    def poner_incl(self, alabeo, cabeceo):
        with self.cerrojo:
            self.incl = (alabeo, cabeceo)

    def leer(self):
        with self.cerrojo:
            return (list(self.q) if self.q else None), self.incl, self.t_q, self.n_q


REENVIO = {"sock": None, "destino": None}       # --reenviar: copia de cada línea para otro gemelo


def procesar_linea(estado, linea):
    """Una línea del firmware (Q, I), del relé (H, M) o del flujo del panel («data: {json}»)."""
    linea = linea.strip()
    if not linea:
        return
    if REENVIO["destino"]:
        try:
            REENVIO["sock"].sendto(linea.encode(), REENVIO["destino"])
        except OSError:
            pass
    if linea.startswith("data: "):
        try:
            d = json.loads(linea[6:])
        except ValueError:
            return
        for k, s in (d.get("servos") or {}).items():
            try:
                i = int(k) - 1
                if 0 <= i < 12 and "pos" in s:
                    estado.pasos_panel[i] = int(s["pos"])
            except (TypeError, ValueError):
                pass
        estado.poner_pasos(estado.pasos_panel)
        imu = d.get("imu")
        if imu and imu.get("a"):
            estado.poner_acel(*imu["a"][:3], t_s=imu.get("t", 0) / 1000.0)
        estado.vivo = time.monotonic()
        return
    p = linea.split()
    try:
        if p[0] == "Q" and len(p) == 26:
            estado.poner_pasos([int(x) for x in p[2:14]])
        elif p[0] == "I" and len(p) == 9:
            estado.poner_acel(float(p[2]), float(p[3]), float(p[4]), t_s=int(p[1]) / 1000.0)
        elif p[0] == "H":
            estado.vivo = time.monotonic()
        elif p[0] == "M":
            print("[Pi] " + linea[2:], flush=True)
    except (ValueError, IndexError):
        pass


# ---------------------------------------------------------------- fuentes
def ruta_wsl(ruta):
    """D:\\x o D:/x → /mnt/d/x (por comodidad)."""
    m = re.match(r"^([A-Za-z]):[\\/](.*)$", ruta)
    return f"/mnt/{m.group(1).lower()}/{m.group(2).replace(chr(92), '/')}" if m else ruta


def fuente_csv(ruta, estado, parar, velocidad):
    with open(ruta, newline="", encoding="utf-8") as f:
        filas = list(csv.reader(f))
    cab, filas = filas[0], filas[1:]
    c = {n: i for i, n in enumerate(cab)}

    def columnas(prefijo):
        nombres = [f"{prefijo}{i}" for i in range(1, 13)]
        return [c[n] for n in nombres] if all(n in c for n in nombres) else None

    for prefijo, modo in (("qm", "ángulos medidos"), ("pos", "pasos del panel"), ("q", "ángulos pedidos")):
        idx = columnas(prefijo)
        if idx:
            break
    else:
        print(f"El registro no tiene qm1..12, pos1..12 ni q1..12: {cab[:8]}…", flush=True)
        return
    tcol, escala = ("t", 1.0) if "t" in c else (("t_ms", 0.001) if "t_ms" in c else (None, 0.0))
    if "imu_alabeo" in c and "imu_cabeceo" in c:
        incl = ("grados", c["imu_alabeo"], c["imu_cabeceo"])
    elif "alabeo_grados" in c and "cabeceo_grados" in c:
        incl = ("grados", c["alabeo_grados"], c["cabeceo_grados"])
    elif all(k in c for k in ("ax", "ay", "az")):
        incl = ("acel", c["ax"], c["ay"], c["az"])
    else:
        incl = None
    datos = []
    for r in filas:
        try:
            v = [float(r[i]) for i in idx]
            if any(math.isnan(x) for x in v):
                continue
            q = cal.a_angulos([int(round(x)) for x in v]) if prefijo == "pos" else v
            t = float(r[c[tcol]]) * escala if tcol else len(datos) * 0.02
        except (ValueError, IndexError):
            continue
        inc = None
        try:
            if incl and incl[0] == "grados":
                inc = ("rad", math.radians(float(r[incl[1]])), math.radians(float(r[incl[2]])))
            elif incl:
                inc = ("acel", float(r[incl[1]]), float(r[incl[2]]), float(r[incl[3]]))
        except (ValueError, IndexError):
            inc = None
        datos.append((t, q, inc))
    if not datos:
        print("El registro no tiene filas con ángulos.", flush=True)
        return
    nombre = os.path.basename(ruta)
    duracion = datos[-1][0] - datos[0][0]
    estado.etiqueta = f"REGISTRO {nombre}"
    print(f"Registro {nombre}: {len(datos)} filas, {duracion:.1f} s, {modo}; inclinación: "
          f"{'IMU' if incl else 'no tiene (0°)'}. Se repite en bucle.", flush=True)
    while not parar.is_set():
        t0, tc0 = time.monotonic(), datos[0][0]
        for t, q, inc in datos:
            espera = t0 + (t - tc0) / velocidad - time.monotonic()
            if espera > 0 and parar.wait(espera):
                return
            estado.poner_q(q)
            if inc and inc[0] == "rad":
                estado.poner_incl(inc[1], inc[2])
            elif inc:
                estado.poner_acel(inc[1], inc[2], inc[3], t_s=t)
        if parar.wait(2.0):                               # 2 s quieto al final, y otra vez
            return


def fuente_texto(flujo, estado, parar):
    estado.etiqueta = "EN VIVO (stdin)"
    for linea in flujo:
        if parar.is_set():
            return
        procesar_linea(estado, linea)


def fuente_udp(puerto, estado, parar):
    """Las líneas que reenvía otro gemelo (--reenviar), p. ej. el de RViz conectado por ssh."""
    estado.etiqueta = "EN VIVO (udp)"
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
        s.bind(("127.0.0.1", puerto))
    except OSError as ex:
        print(f"[udp] no se pudo abrir 127.0.0.1:{puerto} (¿otro gemelo con fuente udp?): {ex}", flush=True)
        return
    s.settimeout(0.5)
    print(f"[udp] esperando lo que reenvía el otro gemelo (127.0.0.1:{puerto})…", flush=True)
    primera = True
    while not parar.is_set():
        try:
            datos, _ = s.recvfrom(65535)
        except socket.timeout:
            continue
        if primera:
            print("[udp] llegan datos.", flush=True)
            primera = False
        procesar_linea(estado, datos.decode("utf-8", "replace"))


def _volcar_errores(proc, nombre):
    for crudo in iter(proc.stderr.readline, b""):
        texto = crudo.decode("utf-8", "replace").strip()
        if texto:
            print(f"[{nombre}] {texto}", flush=True)


def fuente_proceso(cmd, estado, parar, nombre):
    """Lanza cmd y procesa su salida; si se corta, reintenta cada 2 s."""
    estado.etiqueta = f"EN VIVO ({nombre})"
    while not parar.is_set():
        print(f"[{nombre}] conectando…", flush=True)
        try:
            proc = subprocess.Popen(cmd, stdin=subprocess.DEVNULL, stdout=subprocess.PIPE, stderr=subprocess.PIPE)
        except OSError as ex:
            print(f"[{nombre}] no se pudo lanzar {cmd[0]}: {ex}", flush=True)
            parar.wait(3.0)
            continue
        estado.proc = proc
        threading.Thread(target=_volcar_errores, args=(proc, nombre), daemon=True).start()
        primera = True
        for crudo in iter(proc.stdout.readline, b""):
            if primera:
                print(f"[{nombre}] llegan datos.", flush=True)
                primera = False
            procesar_linea(estado, crudo.decode("utf-8", "replace"))
            if parar.is_set():
                break
        if parar.is_set():
            break
        codigo = proc.wait()
        if parar.is_set():
            break
        print(f"[{nombre}] se cortó (código {codigo}); reintento en 2 s.", flush=True)
        parar.wait(2.0)
    if estado.proc and estado.proc.poll() is None:
        estado.proc.terminate()


def preparar_fuente(texto, estado, parar, velocidad):
    tipo, _, resto = texto.partition(":")
    if tipo == "csv":
        ruta = ruta_wsl(resto)
        return lambda: fuente_csv(ruta, estado, parar, velocidad)
    if tipo == "stdin":
        return lambda: fuente_texto(sys.stdin, estado, parar)
    if tipo in ("ssh", "panel"):
        cmd = [SSH, "-o", "BatchMode=yes", "-o", "ConnectTimeout=6", "-o", "ServerAliveInterval=2",
               "-o", "ServerAliveCountMax=3"]
        if resto:
            cmd += ["-o", f"HostName={resto}"]
        cmd += ["cuadrupedo"]
        cmd += (["python3", "-u", "~/ra_cuadrupedo/pi/gemelo_relay.py"] if tipo == "ssh"
                else ["curl", "-sN", "http://127.0.0.1:8080/eventos"])
        return lambda: fuente_proceso(cmd, estado, parar, tipo)
    if tipo == "cmd":
        return lambda: fuente_proceso(["bash", "-c", resto], estado, parar, "cmd")
    if tipo == "udp":
        puerto = int(resto) if resto else PUERTO_REENVIO
        return lambda: fuente_udp(puerto, estado, parar)
    raise SystemExit(f"Fuente desconocida: {texto} "
                     "(csv:<ruta>, stdin, panel[:host], ssh[:host], udp[:puerto], cmd:<comando>)")


# ---------------------------------------------------------------- nodo
def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--fuente", default="ssh")
    ap.add_argument("--salida", choices=("rviz", "gazebo"), default="rviz")
    ap.add_argument("--urdf", default=URDF_DEFECTO)
    ap.add_argument("--velocidad", type=float, default=1.0, help="registros: 2 = el doble de rápido")
    ap.add_argument("--tau", type=float, default=0.2, help="filtro del acelerómetro (s), como el HQP")
    ap.add_argument("--hz", type=float, default=50.0)
    ap.add_argument("--vel-max", type=float, default=6.0, help="gazebo: velocidad máxima de las juntas (rad/s)")
    ap.add_argument("--reenviar", type=int, default=0, help="copia las líneas a 127.0.0.1:PUERTO (0 = no)")
    args, _ = ap.parse_known_args()      # ros2 launch agrega --ros-args
    if args.reenviar and not args.fuente.startswith("udp"):    # (con fuente udp se reenviaría a sí mismo)
        REENVIO["sock"] = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        REENVIO["sock"].setblocking(False)
        REENVIO["destino"] = ("127.0.0.1", args.reenviar)

    import rclpy
    from builtin_interfaces.msg import Duration
    from geometry_msgs.msg import TransformStamped
    from rclpy.node import Node
    from sensor_msgs.msg import JointState
    from tf2_ros import TransformBroadcaster
    from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
    from visualization_msgs.msg import Marker

    modelo = Modelo(ruta_wsl(args.urdf))
    estado = Estado(args.tau)
    parar = threading.Event()
    threading.Thread(target=preparar_fuente(args.fuente, estado, parar, max(args.velocidad, 0.05)),
                     daemon=True).start()

    class Gemelo(Node):
        def __init__(self):
            super().__init__("gemelo")
            self.nombres = list(cal.NOMBRES)
            faltan = [n for n in self.nombres if n not in modelo.moviles]
            if faltan:
                self.get_logger().warn(f"El URDF no tiene estas juntas: {faltan}")
            self.z = 0.0
            self.hz_q, self._n0, self._t0 = 0.0, 0, time.monotonic()
            self.desfase = time.time() - time.monotonic()
            self.t_inicio = time.monotonic()
            if args.salida == "rviz":
                self.pub_js = self.create_publisher(JointState, "joint_states", 10)
                self.tf = TransformBroadcaster(self)
                self.pub_suelo = self.create_publisher(Marker, "gemelo/suelo", 2)
                self.pub_texto = self.create_publisher(Marker, "gemelo/texto", 2)
            else:
                self.pub_jt = self.create_publisher(JointTrajectory, "/joint_trajectory_controller/joint_trajectory", 10)
                self.q_sim, self.q_cmd = {}, None
                self.create_subscription(JointState, "/joint_states",
                                         lambda m: self.q_sim.update(zip(m.name, m.position)), 10)
            self.create_timer(1.0 / args.hz, self.paso)
            self.create_timer(5.0, self.informe)
            self.get_logger().info(f"Gemelo: salida {args.salida}, fuente {args.fuente}, URDF {args.urdf}")

        # -------- cada ciclo
        def paso(self):
            q, (ro, ca), t_q, n = estado.leer()
            ahora = time.monotonic()
            if ahora - self._t0 >= 1.0:
                self.hz_q, self._n0, self._t0 = (n - self._n0) / (ahora - self._t0), n, ahora
            if args.salida == "gazebo":
                return self.paso_gazebo(q)
            sin_datos = q is None
            if sin_datos:
                q = cal.postura("de_pie")
            sello = self.get_clock().now().to_msg()
            js = JointState()
            js.header.stamp = sello
            js.name = self.nombres
            js.position = [float(v) for v in q]
            self.pub_js.publish(js)

            qd = dict(zip(self.nombres, q))
            R = rot_rpy(ro, ca, 0.0)
            pies = [(R @ modelo.en_base(p, qd)[:3, 3], modelo.radio[p]) for p in modelo.pies]
            self.z = -min(w[2] - r for w, r in pies) if pies else 0.0
            t = TransformStamped()
            t.header.stamp = sello
            t.header.frame_id = "odom"
            t.child_frame_id = "base_link"
            t.transform.translation.z = float(self.z)
            qx, qy, qz, qw = cuaternion(ro, ca, 0.0)
            t.transform.rotation.x, t.transform.rotation.y, t.transform.rotation.z, t.transform.rotation.w = qx, qy, qz, qw
            self.tf.sendTransform(t)
            if len(pies) >= 3:
                self.publicar_suelo(sello, [w + np.array([0.0, 0.0, self.z - r]) for w, r in pies])
            self.publicar_texto(sello, ro, ca, t_q, sin_datos)

        def publicar_suelo(self, sello, puntos):
            """Plano por los puntos de apoyo (mínimos cuadrados), como una tabla fina bajo los pies."""
            P = np.array(puntos)
            A = np.c_[P[:, 0], P[:, 1], np.ones(len(P))]
            a, b, c0 = np.linalg.lstsq(A, P[:, 2], rcond=None)[0]
            nrm = np.array([-a, -b, 1.0])
            nrm /= np.linalg.norm(nrm)
            alfa, beta = -math.asin(max(-1.0, min(1.0, nrm[1]))), math.atan2(nrm[0], nrm[2])
            espesor = 0.006
            centro = P.mean(axis=0)
            centro[2] = a * centro[0] + b * centro[1] + c0
            centro = centro - nrm * espesor / 2
            m = Marker()
            m.header.stamp, m.header.frame_id = sello, "odom"
            m.ns, m.id, m.type, m.action = "suelo", 0, Marker.CUBE, Marker.ADD
            m.pose.position.x, m.pose.position.y, m.pose.position.z = (float(v) for v in centro)
            qx, qy, qz, qw = cuaternion(alfa, beta, 0.0)
            m.pose.orientation.x, m.pose.orientation.y, m.pose.orientation.z, m.pose.orientation.w = qx, qy, qz, qw
            m.scale.x = float(np.ptp(P[:, 0]) + 0.12)
            m.scale.y = float(np.ptp(P[:, 1]) + 0.12)
            m.scale.z = espesor
            m.color.r, m.color.g, m.color.b, m.color.a = 0.62, 0.50, 0.36, 0.55
            self.pub_suelo.publish(m)

        def publicar_texto(self, sello, ro, ca, t_q, sin_datos):
            edad = time.monotonic() - t_q
            if sin_datos:
                cabeza = "ESPERANDO DATOS..."
            elif edad > 1.5:
                cabeza = f"SIN DATOS hace {edad:.0f} s"
            else:
                cabeza = f"{estado.etiqueta} | {self.hz_q:.0f} Hz"
            m = Marker()
            m.header.stamp, m.header.frame_id = sello, "odom"
            m.ns, m.id, m.type, m.action = "texto", 0, Marker.TEXT_VIEW_FACING, Marker.ADD
            m.pose.position.z = float(self.z + 0.13)
            m.pose.orientation.w = 1.0
            m.scale.z = 0.022
            m.color.r = m.color.g = m.color.b = 1.0
            m.color.a = 0.95
            if sin_datos or edad > 1.5:
                m.color.g = m.color.b = 0.45
            # solo ASCII: el texto de RViz en WSL dejaba ver únicamente pedazos con « · » y «°» (3-12)
            m.text = f"{cabeza}\nalabeo {G(ro):+.1f} deg  cabeceo {G(ca):+.1f} deg  altura {1000 * self.z:.0f} mm"
            self.pub_texto.publish(m)

        def paso_gazebo(self, q):
            if q is None:
                return
            if self.q_cmd is None:              # parte de donde está el robot simulado
                if all(n in self.q_sim for n in self.nombres):
                    self.q_cmd = [self.q_sim[n] for n in self.nombres]
                elif time.monotonic() - self.t_inicio > 10.0:
                    self.q_cmd = list(q)
                else:
                    return
            paso = args.vel_max / args.hz
            nuevo = []
            for nombre, c, o in zip(self.nombres, self.q_cmd, q):
                v = c + max(-paso, min(paso, o - c))
                lo, hi = modelo.limites.get(nombre, (-math.inf, math.inf))
                nuevo.append(min(max(v, lo), hi))
            self.q_cmd = nuevo
            m = JointTrajectory()
            m.joint_names = self.nombres
            p = JointTrajectoryPoint()
            p.positions = [float(v) for v in nuevo]
            p.time_from_start = Duration(sec=0, nanosec=40_000_000)
            m.points = [p]
            self.pub_jt.publish(m)

        # -------- cada 5 s
        def informe(self):
            q, (ro, ca), t_q, n = estado.leer()
            d = time.time() - time.monotonic()
            if abs(d - self.desfase) > 0.5:
                self.get_logger().warn(f"El reloj de WSL saltó {d - self.desfase:+.1f} s: revisar la hora de Windows "
                                       "(w32tm), si no RViz descarta las TF y Gazebo se congela.")
            self.desfase = d
            if q is None:
                self.get_logger().info(f"{estado.etiqueta}: todavía sin datos.")
                return
            edad = time.monotonic() - t_q
            extra = (f"altura {1000 * self.z:.0f} mm" if args.salida == "rviz" else
                     f"error máx. con la simulación {G(max(abs(self.q_sim.get(k, v) - v) for k, v in zip(self.nombres, q))):.1f}°"
                     if self.q_sim else "esperando /joint_states de Gazebo")
            self.get_logger().info(f"{estado.etiqueta}: {self.hz_q:.0f} Hz (último hace {edad:.1f} s) · "
                                   f"alabeo {G(ro):+.1f}° cabeceo {G(ca):+.1f}° · {extra}")

    from rclpy.executors import ExternalShutdownException
    from rclpy.signals import SignalHandlerOptions
    # Ctrl+C como KeyboardInterrupt en el hilo principal: así ningún temporizador publica con el contexto cerrado
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    nodo = Gemelo()
    try:
        rclpy.spin(nodo)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        parar.set()
        if estado.proc is not None and estado.proc.poll() is None:
            estado.proc.terminate()
        nodo.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
