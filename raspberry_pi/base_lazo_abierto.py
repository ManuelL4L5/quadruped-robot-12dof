#!/usr/bin/env python3
"""Fase 2 del plan de cierre: mover la BASE en lazo abierto con los 4 pies quietos.

    # Solo revisar que toda la secuencia cabe en los límites (sin mover nada):
    python3 base_lazo_abierto.py --destino ninguno
    # Gazebo (WSL Ubuntu-22.04, con la simulación ya corriendo):
    python3 base_lazo_abierto.py --destino gazebo
    # Robot real (en la Pi): de pie en el suelo y sostenido (panel → «de pie»), fuente a 6 A:
    python3 base_lazo_abierto.py --destino robot

Secuencia: un grado de libertad a la vez, cada uno 0 → +A → −A → 0 con perfil de mínimo tirón:
altura, adelante-atrás, lado a lado, alabeo, cabeceo y guiñada. --solo elige algunos (p. ej. --solo z,cabeceo).
Antes de mover, recorre toda la secuencia y comprueba los límites del modelo (y los de la EEPROM en el
robot): si algo no cabe, no mueve nada.

Graba un CSV (pose pedida, ángulos pedidos y medidos, IMU y, en Gazebo, la pose real del cuerpo) y al
final compara la inclinación pedida con la que mide la IMU: es la comprobación de signos antes de
cerrar el lazo en la fase 3. Convención: cabeceo + = nariz abajo, alabeo + = lado izquierdo arriba.
"""
import argparse
import csv
import math
import os
import sys
import time

AQUI = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, AQUI)
import calibracion as cal  # noqa: E402
import cinematica as cin  # noqa: E402

GDL = ("x", "y", "z", "alabeo", "cabeceo", "guinada")
AMPLITUD = {"x": 0.02, "y": 0.015, "z": 0.02, "alabeo": math.radians(6), "cabeceo": math.radians(6),
            "guinada": math.radians(6)}
ORDEN = ("z", "x", "y", "alabeo", "cabeceo", "guinada")
PERIODO = 0.02


def minimo_tiron(s):
    s = min(max(s, 0.0), 1.0)
    return 10 * s ** 3 - 15 * s ** 4 + 6 * s ** 5


def secuencia(gdls, escala, lento):
    """Lista de tramos (gdl, valor inicial, valor final, duración)."""
    tramos = []
    for g in gdls:
        a = AMPLITUD[g] * escala
        tramos += [(g, 0.0, a, 2.0 * lento), (g, a, a, 0.5), (g, a, -a, 3.0 * lento), (g, -a, -a, 0.5),
                   (g, -a, 0.0, 2.0 * lento), (g, 0.0, 0.0, 1.0)]
    return tramos


def base_en(tramos, t):
    """Pose de la base (6 valores) y nombre del gdl en el instante t; None al terminar."""
    for g, v0, v1, d in tramos:
        if t < d:
            b = [0.0] * 6
            b[GDL.index(g)] = v0 + (v1 - v0) * minimo_tiron(t / d)
            return b, g
        t -= d
    return None, None


def inclinacion_acel(ax, ay, az):
    """Alabeo y cabeceo (rad) a partir del acelerómetro quieto (marco del cuerpo, z arriba)."""
    return math.atan2(ay, az), math.atan2(-ax, math.hypot(ay, az))


# ---------------------------------------------------------------- destinos
class Ninguno:
    nombre = "ninguno"

    def __init__(self):
        self.q = cal.postura("de_pie")

    def leer_q(self):
        return list(self.q)

    def enviar(self, q):
        self.q = list(q)

    def extra(self):
        return {}

    def esperar(self, hasta):
        pass

    def ahora(self):
        return self._t

    def cerrar(self):
        pass


class Gazebo:
    nombre = "gazebo"

    def __init__(self):
        import rclpy
        from rclpy.node import Node
        from rclpy.parameter import Parameter
        from nav_msgs.msg import Odometry
        from sensor_msgs.msg import Imu, JointState
        from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
        from builtin_interfaces.msg import Duration
        self._rclpy, self._JT, self._JTP, self._Dur = rclpy, JointTrajectory, JointTrajectoryPoint, Duration
        rclpy.init()
        self.nodo = Node("base_lazo_abierto", parameter_overrides=[Parameter("use_sim_time", value=True)])
        self.estado, self.imu, self.verdad = {}, None, None
        self.nodo.create_subscription(JointState, "/joint_states",
                                      lambda m: self.estado.update(zip(m.name, m.position)), 10)
        self.nodo.create_subscription(Imu, "/imu/data", self._imu, 10)
        self.nodo.create_subscription(Odometry, "/odom/ground_truth", self._verdad, 10)
        # contacto de los pies (contacto_pies.py), en el orden DI, DD, TI, TD
        from std_msgs.msg import Bool
        self.toca = {}
        for p in cin.PATAS:
            self.nodo.create_subscription(Bool, f"/pies/{p}/contacto", lambda m, p=p: self.toca.update({p: m.data}), 10)
        self.pub = self.nodo.create_publisher(JointTrajectory, "/joint_trajectory_controller/joint_trajectory", 10)

    def _imu(self, m):
        a = m.linear_acceleration
        self.imu = (a.x / 9.80665, a.y / 9.80665, a.z / 9.80665)
        w = m.angular_velocity                       # rad/s → °/s, como la línea I del firmware
        self.giro = (math.degrees(w.x), math.degrees(w.y), math.degrees(w.z))

    def _verdad(self, m):
        p, o = m.pose.pose.position, m.pose.pose.orientation
        ro = math.atan2(2 * (o.w * o.x + o.y * o.z), 1 - 2 * (o.x * o.x + o.y * o.y))
        pi_ = math.asin(max(-1.0, min(1.0, 2 * (o.w * o.y - o.z * o.x))))
        ya = math.atan2(2 * (o.w * o.z + o.x * o.y), 1 - 2 * (o.y * o.y + o.z * o.z))
        self.verdad = (p.x, p.y, p.z, ro, pi_, ya)

    def _girar(self, segundos):
        fin = time.monotonic() + segundos
        while time.monotonic() < fin:
            self._rclpy.spin_once(self.nodo, timeout_sec=0.005)

    def leer_q(self):
        fin = time.monotonic() + 10
        while not all(n in self.estado for n in cal.NOMBRES) or self.imu is None:
            if time.monotonic() > fin:
                raise RuntimeError("no llegan /joint_states o /imu/data: ¿está corriendo la simulación?")
            self._girar(0.05)
        return [self.estado[n] for n in cal.NOMBRES]

    def ahora(self):
        return self.nodo.get_clock().now().nanoseconds * 1e-9   # tiempo simulado

    def esperar(self, hasta):
        while self.ahora() < hasta:
            self._rclpy.spin_once(self.nodo, timeout_sec=0.002)

    def enviar(self, q):
        m = self._JT()
        m.joint_names = list(cal.NOMBRES)
        p = self._JTP()
        p.positions = [float(v) for v in q]
        p.time_from_start = self._Dur(sec=0, nanosec=40_000_000)
        m.points = [p]
        self.pub.publish(m)

    def extra(self):
        d = {}
        if self.imu:
            d["ax"], d["ay"], d["az"] = self.imu
        if getattr(self, "giro", None):
            d["gx"], d["gy"], d["gz"] = self.giro
        if self.verdad:
            for k, v in zip(("gt_x", "gt_y", "gt_z", "gt_alabeo", "gt_cabeceo", "gt_guinada"), self.verdad):
                d[k] = v
        d["q_medido"] = [self.estado.get(n, float("nan")) for n in cal.NOMBRES]
        if len(self.toca) == 4:
            d["toca"] = [self.toca[p] for p in cin.PATAS]
        return d

    def cerrar(self):
        self.nodo.destroy_node()
        self._rclpy.shutdown()


class Robot:
    nombre = "robot"

    def __init__(self, puerto, panel=True):
        import subprocess
        from enlace_esp32 import Enlace
        self.panel = panel
        if panel and subprocess.run(["pkill", "-f", "python3 .*panel_esp32[.]py"]).returncode == 0:
            print("Cerré el panel para liberar el puerto (los servos siguen sostenidos).")
            time.sleep(1.0)
        self.e = Enlace(puerto)
        t = time.monotonic()
        self.e.orden("?")
        r = self.e.esperar_mensajes(r"^A \? ", 1, 3.0, t)
        # v0.5 y v0.6 (24-11) son v0.4 con la orden T más rápida y con más par (trote); el resto es igual
        version = next((v for v in ("v0.7", "v0.6", "v0.5", "v0.4") if r and v in r[0]), None)
        if version is None:
            raise RuntimeError(f"el ESP32 no responde como v0.4–v0.7: {r[0] if r else 'sin respuesta'}")
        self.version = version
        if "sostenidos 12/12" not in r[0]:
            raise RuntimeError(f"no están los 12 sostenidos ({r[0]}). Ponlo de pie con el panel primero.")
        self.e.orden("E")
        fin = time.monotonic() + 3
        while len(self.e.limites) < 12 and time.monotonic() < fin:
            time.sleep(0.1)
        self.t0 = time.monotonic()

    def leer_q(self):
        q = self.e.esperar_q(2.0)
        if q is None or -9999 in q[1]:
            raise RuntimeError("no llegan las posiciones de los 12 servos")
        return cal.a_angulos(q[1])

    def fuera_de_eeprom(self, q):
        p = cal.a_pasos(q)
        return [f"servo {i + 1} a {v}, fuera de {self.e.limites[i + 1]}" for i, v in enumerate(p)
                if i + 1 in self.e.limites and not self.e.limites[i + 1][0] <= v <= self.e.limites[i + 1][1]]

    def ahora(self):
        return time.monotonic() - self.t0

    def esperar(self, hasta):
        time.sleep(max(0.0, hasta - self.ahora()))

    def enviar(self, q):
        self.e.objetivos(cal.a_pasos(q))

    def extra(self):
        d = {}
        if self.e.imu:
            d["ax"], d["ay"], d["az"] = self.e.imu[1:4]
            d["gx"], d["gy"], d["gz"] = self.e.imu[4:7]     # °/s (±250°/s), marco del cuerpo
            d["t_imu"] = self.e.imu[0] / 1000.0             # s, reloj del ESP32
        if getattr(self.e, "mag", None):                     # v0.7: magnetómetro, solo para registrarlo
            d["mx"], d["my"], d["mz"] = self.e.mag[1:4]
            d["mag_desborde"] = self.e.mag[4]
        if self.e.q:
            d["q_medido"] = cal.a_angulos(self.e.q[1])
            d["carga_max"] = max(abs(c) for c in self.e.q[2]) / 10.0
        if self.e.fsr:
            d["fsr"] = self.e.fsr[1]
        return d

    def paradas(self):
        return self.e.mensajes_desde(self.t0, r"^A (PARADA|T rechazado|VIGILANCIA)")

    def cerrar(self):
        self.e.orden("X")
        time.sleep(0.2)
        self.e.cerrar()
        lanzador = os.path.join(AQUI, "iniciar_panel.sh")
        if self.panel and os.path.exists(lanzador):
            import subprocess
            subprocess.run([lanzador])


# ---------------------------------------------------------------- programa
def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--destino", choices=("ninguno", "gazebo", "robot"), default="ninguno")
    ap.add_argument("--solo", default=",".join(ORDEN), help="grados de libertad, separados por comas")
    ap.add_argument("--escala", type=float, default=1.0, help="multiplica las amplitudes (máx. 1,5)")
    ap.add_argument("--lento", type=float, default=1.0, help="multiplica las duraciones (≥ 1)")
    ap.add_argument("--puerto", default="auto")
    ap.add_argument("--analizar", metavar="CSV", help="solo analizar un registro ya grabado")
    ap.add_argument("--sin-panel", action="store_true", help="no cerrar ni reabrir el panel (para el simulador)")
    args = ap.parse_args()
    if args.analizar:
        return analizar_csv(args.analizar)
    gdls = [g.strip() for g in args.solo.split(",") if g.strip()]
    malos = [g for g in gdls if g not in GDL]
    if malos:
        print(f"Grados de libertad desconocidos: {malos}. Opciones: {', '.join(ORDEN)}")
        return 1
    escala = min(abs(args.escala), 1.5)
    tramos = secuencia(gdls, escala, max(1.0, args.lento))
    total = sum(d for *_, d in tramos)

    destino = {"ninguno": Ninguno, "gazebo": Gazebo}.get(args.destino)
    try:
        destino = destino() if destino else Robot(args.puerto, panel=not args.sin_panel)
    except RuntimeError as ex:
        print(f"No se puede empezar: {ex}")
        return 1
    codigo = 1
    try:
        q0 = destino.leer_q()
        desvio = max(abs(a - b) for a, b in zip(q0, cal.postura("de_pie")))
        print(f"Postura inicial: a {math.degrees(desvio):.1f}° de «de pie» como máximo")
        if desvio > math.radians(12):
            print("Hay que empezar de pie (desvío > 12°). En el robot: panel → «de pie».")
            return 1
        q_medido0 = q0
        if isinstance(destino, Robot):
            # 18-11: partir de la posición MEDIDA hacía que el robot bajara un poco en cada corrida (el
            # servo cede bajo carga y ese hundimiento se volvía el objetivo siguiente). Se parte de
            # «de pie» exacto, al que se llega con una transición suave antes de la secuencia.
            q0 = cal.postura("de_pie")
        pies = cin.pies(q0)

        # ---- revisión previa de toda la secuencia ----
        problemas, extremos = [], [[math.inf, -math.inf] for _ in range(12)]
        t = 0.0
        while True:
            b, g = base_en(tramos, t)
            if b is None:
                break
            try:
                q = cin.postura_base(pies, b)
            except ValueError as ex:
                problemas.append(f"{g} en t = {t:.2f} s: {ex}")
                break
            p = cal.problemas(q) + (destino.fuera_de_eeprom(q) if isinstance(destino, Robot) else [])
            if p:
                problemas.append(f"{g} en t = {t:.2f} s: {p[0]}")
                break
            for i, v in enumerate(q):
                extremos[i] = [min(extremos[i][0], v), max(extremos[i][1], v)]
            t += PERIODO
        if problemas:
            print("La secuencia sale de los límites; no se mueve nada:", *problemas, sep="\n  ")
            return 1
        print(f"Secuencia revisada: {', '.join(gdls)} en {total:.0f} s, todo dentro de los límites.")
        for k, pata in enumerate(cin.PATAS):
            print(f"  {pata}: " + "  ".join(f"{n} {math.degrees(extremos[3 * k + j][0]):.1f}…"
                                             f"{math.degrees(extremos[3 * k + j][1]):.1f}°"
                                             for j, n in enumerate(("abd", "cadera", "rodilla"))))
        if isinstance(destino, Ninguno):
            return 0

        # ---- movimiento ----
        os.makedirs(os.path.expanduser("~/ra_cuadrupedo/registros"), exist_ok=True)
        ruta = os.path.expanduser(time.strftime(f"~/ra_cuadrupedo/registros/base_{destino.nombre}_%Y-%m-%d_%H%M%S.csv"))
        cols_extra = ["ax", "ay", "az", "gt_x", "gt_y", "gt_z", "gt_alabeo", "gt_cabeceo", "gt_guinada", "carga_max"]
        filas = []
        print(f"Moviendo ({destino.nombre})…", flush=True)
        if q_medido0 is not q0:   # transición suave de lo medido a «de pie» exacto (1,5 s)
            t0 = destino.ahora()
            k = 0
            while destino.ahora() - t0 < 1.5:
                s = minimo_tiron((destino.ahora() - t0) / 1.5)
                destino.enviar([a + s * (b - a) for a, b in zip(q_medido0, q0)])
                k += 1
                destino.esperar(t0 + k * PERIODO)
        t0 = destino.ahora()
        k = 0
        while True:
            t = destino.ahora() - t0
            b, g = base_en(tramos, t)
            if b is None:
                break
            q = cin.postura_base(pies, b)
            destino.enviar(q)
            x = destino.extra()
            filas.append([round(t, 3), g, *b, *q, *x.get("q_medido", [float("nan")] * 12),
                          *[x.get(c, "") for c in cols_extra]])
            if isinstance(destino, Robot) and destino.paradas():
                print("El firmware avisó:", *destino.paradas(), sep="\n  ")
                break
            k += 1
            destino.esperar(t0 + k * PERIODO)
        for _ in range(25):   # medio segundo quieto en la postura inicial
            destino.enviar(q0)
            destino.esperar(destino.ahora() + PERIODO)
        with open(ruta, "w", newline="") as f:
            w = csv.writer(f)
            w.writerow(["t", "gdl", *[f"base_{n}" for n in GDL], *[f"q{i}" for i in range(1, 13)],
                        *[f"qm{i}" for i in range(1, 13)], *cols_extra])
            w.writerows(filas)
        print(f"Registro: {ruta}")

        codigo = analizar(filas, gdls)
    finally:
        destino.cerrar()
    return codigo


def analizar(filas, gdls):
    """Mesetas +A y −A de cada grado de libertad: pedido frente a la IMU y, en Gazebo, a la pose real.
    Columnas de cada fila: t, gdl, base(6), q(12), qm(12), ax, ay, az, gt(6), carga_max."""
    def num(v):
        return float(v) if v not in ("", None) else None
    print("\nMesetas (valor pedido frente a medido, respecto del inicio):")
    imu0 = [r for r in filas[:25] if num(r[-10]) is not None]
    ref = inclinacion_acel(*[sum(num(r[-10 + i]) for r in imu0) / len(imu0) for i in range(3)]) if imu0 else None
    gt0 = next((r for r in filas[:25] if num(r[-7]) is not None), None)
    ok_signos = True
    for g in gdls:
        i = GDL.index(g)
        rs = [r for r in filas if r[1] == g]
        if not rs:
            continue
        a = max(abs(num(r[2 + i])) for r in rs)
        u, f = (1000, "mm") if i < 3 else (180 / math.pi, "°")
        partes = []
        for signo in (+1, -1):
            meseta = [r for r in rs if abs(num(r[2 + i]) - signo * a) < 1e-9 + 1e-6 * a]
            meseta = meseta[len(meseta) // 2:]   # la segunda mitad: ya asentado
            if not meseta:
                continue
            p = f"{signo * a * u:+.1f}{f} →"
            if ref and g in ("alabeo", "cabeceo"):
                j = 0 if g == "alabeo" else 1
                imu = sum(inclinacion_acel(num(r[-10]), num(r[-9]), num(r[-8]))[j] - ref[j] for r in meseta) / len(meseta)
                p += f" IMU {math.degrees(imu):+.2f}°"
                ok_signos &= (imu * signo > 0)
            if gt0 and num(meseta[0][-7]) is not None:
                real = sum(num(r[-7 + i]) - num(gt0[-7 + i]) for r in meseta) / len(meseta)
                p += f" real {real * u:+.2f}{f}"
            partes.append(p)
        # seguimiento de los servos (ángulo pedido frente a medido) y, si no es una inclinación,
        # cuánto se inclinó el cuerpo según la IMU (tendría que quedarse quieto)
        err = [abs(num(r[2 + 6 + j]) - num(r[2 + 18 + j])) for r in rs for j in range(12)
               if num(r[2 + 18 + j]) is not None and not math.isnan(num(r[2 + 18 + j]))]
        if err:
            partes.append(f"servos: error medio {math.degrees(sum(err) / len(err)):.2f}°, máx. {math.degrees(max(err)):.2f}°")
        if ref and g not in ("alabeo", "cabeceo"):
            # promedio en cada meseta (los picos instantáneos son vibración)
            cambios = []
            for signo in (+1, -1):
                ms = [r for r in rs if abs(num(r[2 + i]) - signo * a) < 1e-9 + 1e-6 * a and num(r[-10]) is not None]
                ms = ms[len(ms) // 2:]
                if ms:
                    inc = [inclinacion_acel(num(r[-10]), num(r[-9]), num(r[-8])) for r in ms]
                    cambios.append((sum(x for x, _ in inc) / len(inc) - ref[0], sum(y for _, y in inc) / len(inc) - ref[1]))
            if cambios:
                partes.append("cuerpo en las mesetas: " + ", ".join(
                    f"alabeo {math.degrees(c[0]):+.2f}° cabeceo {math.degrees(c[1]):+.2f}°" for c in cambios))
        print(f"  {g:8s} " + "   ".join(partes))
    if gt0 and num(filas[-1][-7]) is not None:
        gf = filas[-1]
        print(f"  deriva al final: x {1000 * (num(gf[-7]) - num(gt0[-7])):+.1f} mm, "
              f"y {1000 * (num(gf[-6]) - num(gt0[-6])):+.1f} mm, guiñada {math.degrees(num(gf[-2]) - num(gt0[-2])):+.2f}° "
              "(si los pies resbalan, crece)")
    cargas = [num(r[-1]) for r in filas if num(r[-1]) is not None]
    if cargas:
        print(f"  carga máx. {max(cargas):.1f} % (parada a los 45 %)")
    if ref:
        print("\nSignos de la IMU:", "BIEN" if ok_signos else "REVISAR antes de la fase 3")
    return 0 if ok_signos else 2


def analizar_csv(ruta):
    with open(ruta, newline="") as f:
        filas = list(csv.reader(f))[1:]
    gdls = list(dict.fromkeys(r[1] for r in filas))
    return analizar(filas, gdls)


if __name__ == "__main__":
    sys.exit(main())
