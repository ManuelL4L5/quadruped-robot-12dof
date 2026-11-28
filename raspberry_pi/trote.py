#!/usr/bin/env python3
"""Extra del extra (24-11): trote por pares diagonales (control_trote.py), en Gazebo o en el robot.

    # Gazebo (simulación corriendo en el plano, entorno ~/venv_control), con la configuración final:
    python trote.py --destino gazebo
    # Robot real (en la Pi), de pie desde el panel, fuente a 6 A, cable en alto, alguien al lado:
    python3 trote.py --destino robot
    # Mantener apretado un botón para trotar: trote_mando.py (página en el puerto 8081)

Los valores por defecto son la configuración final del 24-11 (FINAL, bitácora 2026-11-24-03):
- apoyo doble: el último 25 % de cada medio ciclo con los 4 pies en el suelo;
- pasos de 4 cm, con el pie a 2,5 cm y medios ciclos de 0,6 s;
- correcciones de postura: adelanto, cabeceo, lateral y subir;
- rumbo en lazo cerrado con el giroscopio.

Requiere el firmware v0.5 o posterior: la v0.4 no deja pasar de 53°/s.

Antes de mover nada recorre toda la trayectoria y comprueba los límites de las articulaciones y la
velocidad que pide a cada servo. En el robot se niega a empezar:
- si pasa de --vel-max o del límite del firmware;
- si el robot no está a menos de --desvio-max de «de pie».
El mismo límite de velocidad se aplica a lo que se envía (en Gazebo emula al firmware).

Seguridad: se detiene si la inclinación filtrada pasa de --incl-max, si algo queda fuera de los límites o
de la EEPROM, o si el firmware avisa una parada. Los FSR solo se registran (no deciden nada).

Graba ~/ra_cuadrupedo/registros/trote_<destino>_<fecha>.csv. Al final informa:
- el avance (en Gazebo);
- la inclinación y el giro (giroscopio y, con el v0.7, magnetómetro);
- el atraso de los servos respecto de lo enviado;
- la carga máxima.
"""
import argparse
import collections
import csv
import math
import os
import sys
import time

AQUI = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, AQUI)
import calibracion as cal  # noqa: E402
from base_lazo_abierto import Gazebo, Robot, minimo_tiron, PERIODO  # noqa: E402
from control_trote import Trote, VEL_FIRMWARES  # noqa: E402

G = math.degrees
KP = 4096 / (2 * math.pi)

# 24-11: configuración final en el robot (firmware v0.6/v0.7). Con el lazo de rumbo, tres corridas de 16 medios
# ciclos terminaron a +0,7–2,4°; ~38 de 60 cm en 11 s; carga ≤ 54 %. Son los valores por defecto.
FINAL = dict(t_medio=0.6, altura=0.025, largo=0.04, medios=16, adelanto=0.009, cabeceo=3.0, fin_x=0.9,
             giro=0.001, giro_b=0.001, rumbo_kp=0.001, rumbo_max=0.004, lateral=-0.002, doble=0.25, subir=0.003,
             vel_max=170.0)


def a_servo(q):
    """Ángulos de los ejes de los servos (rad), para comparar mandado y medido como los ve el firmware."""
    return [(p - cal.CENTRO) / KP for p in cal.a_pasos(q)]


def limitar(q_pedido, q_antes, vel, dt):
    """Limita el cambio de cada servo a vel·dt (en el espacio de los servos) y devuelve los 12 ángulos."""
    pa, pp = cal.a_pasos(q_antes), cal.a_pasos(q_pedido)
    m = vel * dt * KP
    pasos = [a + max(-m, min(m, b - a)) for a, b in zip(pa, pp)]
    return cal.a_angulos(pasos)


def argumentos(argv=None):
    F = FINAL
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--destino", choices=("ninguno", "gazebo", "robot"), default="ninguno")
    ap.add_argument("--t-medio", type=float, default=F["t_medio"], help="duración de cada medio ciclo (s)")
    ap.add_argument("--altura", type=float, default=F["altura"], help="altura del pie en el aire (m)")
    ap.add_argument("--altura-tras", type=float, default=None,
                    help="altura de los pies traseros (m); por defecto, la misma que --altura")
    ap.add_argument("--largo", type=float, default=F["largo"],
                    help="avance por medio ciclo (m); 0 = trote en el sitio; negativo = hacia atrás")
    ap.add_argument("--lado", type=float, default=0.0,
                    help="desplazamiento lateral por medio ciclo (m, + = a la izquierda); para caminar de lado, con "
                         "--largo 0")
    ap.add_argument("--girar", type=float, default=0.0,
                    help="giro por medio ciclo (°, + = a la izquierda); para girar sobre el eje, con --largo 0")
    ap.add_argument("--medios", type=int, default=F["medios"], help="cuántos medios ciclos (pares levantados)")
    ap.add_argument("--adelanto", type=float, default=F["adelanto"], help="cuerpo adelante respecto de los pies (m)")
    ap.add_argument("--hundir", type=float, default=0.0, help="el pie apoyado empuja hasta esto más abajo (m)")
    ap.add_argument("--cabeceo", type=float, default=F["cabeceo"],
                    help="inclina el cuerpo durante el trote (°, + = nariz abajo): sube la cola si se va hacia atrás")
    ap.add_argument("--fin-x", type=float, default=F["fin_x"],
                    help="fracción del vuelo en la que el pie termina de avanzar")
    ap.add_argument("--giro", type=float, default=F["giro"],
                    help="corrección de rumbo (m): pasos izquierdos de largo + giro y derechos de largo − giro "
                         "(+ = corrige hacia la derecha)")
    ap.add_argument("--giro-b", type=float, default=F["giro_b"],
                    help="corrección de rumbo solo con DD+TI apoyadas (m): TI empuja giro-b menos y DD giro-b más "
                         "(+ = corrige hacia la izquierda)")
    ap.add_argument("--giro-fin", type=float, default=0.0,
                    help="corrección de rumbo solo en el último medio paso (m); 24-11: no sirvió, queda en 0")
    ap.add_argument("--rumbo-kp", type=float, default=F["rumbo_kp"],
                    help="lazo cerrado de rumbo con el giroscopio (m por grado de guiñada; 0 = apagado). En cada "
                         "medio ciclo, las patas apoyadas izquierdas empujan kp·guiñada más y las derechas menos")
    ap.add_argument("--rumbo-max", type=float, default=F["rumbo_max"], help="corrección máxima del lazo de rumbo (m)")
    ap.add_argument("--lateral", type=float, default=F["lateral"],
                    help="corre el cuerpo de lado durante el trote (m, + = a la izquierda)")
    ap.add_argument("--doble", type=float, default=F["doble"],
                    help="fracción final de cada medio ciclo con los 4 pies en el suelo (0 = trote puro)")
    ap.add_argument("--subir", type=float, default=F["subir"],
                    help="levanta el cuerpo durante el trote (m) para compensar lo que ceden las patas apoyadas")
    ap.add_argument("--vel-max", type=float, default=F["vel_max"], help="velocidad máxima por servo (°/s)")
    ap.add_argument("--volver", action="store_true",
                    help="al terminar vuelve a «de pie» con los 4 pies apoyados (24-11: giraba 1–2°; por defecto se "
                         "queda en la postura del trote)")
    ap.add_argument("--sin-volver", action="store_true", help="(ya es lo predeterminado; se acepta por compatibilidad)")
    ap.add_argument("--desvio-max", type=float, default=3.0,
                    help="en el robot, desvío máximo de «de pie» para empezar (°)")
    # 24-11: con 15° y filtro de 0,15 s, Gazebo se detuvo con +16° en la IMU y 8° de inclinación real (los
    # golpes de cada pisada entran al acelerómetro). Como en marcha.py: 20° y filtro de 0,3 s.
    ap.add_argument("--incl-max", type=float, default=20.0, help="inclinación filtrada para detenerse (°)")
    ap.add_argument("--filtro", type=float, default=0.3, help="constante de tiempo del filtro del acelerómetro (s)")
    ap.add_argument("--marca", action="store_true",
                    help="empieza con la marca de sincronía de los videos: la base baja 1 cm y vuelve (1,5 s)")
    ap.add_argument("--soltar-a", type=float, default=None,
                    help="prueba del mando: «suelta el botón» a los tantos segundos (termina el paso y se detiene)")
    ap.add_argument("--puerto", default="auto")
    ap.add_argument("--sin-panel", action="store_true")
    return ap.parse_args(argv)


def hacia_adelante(args):
    return args.largo >= 0 and not args.lado and not args.girar


def crear_trote(args, medios=None):
    # 24-11: giro y giro_b se calibraron caminando hacia delante; de lado, hacia atrás o girando no valen (el lazo
    # de rumbo con el giroscopio sigue corrigiendo, salvo al girar: ver ejecutar)
    adelante = hacia_adelante(args)
    return Trote(t_medio=args.t_medio, altura=args.altura, largo=args.largo, medios=medios or args.medios,
                 adelanto=args.adelanto, hundir=args.hundir, cabeceo=math.radians(args.cabeceo), fin_x=args.fin_x,
                 subir=args.subir, doble=args.doble, lateral=args.lateral,
                 giro=args.giro if adelante else 0.0, giro_b=args.giro_b if adelante else 0.0,
                 volver=args.volver, giro_fin=args.giro_fin, altura_tras=args.altura_tras,
                 lado=args.lado, girar=math.radians(args.girar), lazo_como_giro=not adelante)


def comprobar(tr, args, avisar=print):
    """Límites y velocidades de la trayectoria entera. Devuelve el texto del problema, o None si cabe."""
    malos = tr.problemas()
    if malos:
        return f"La trayectoria no cabe en los límites: {malos[0]}"
    v = tr.vel_max_articular()
    vmax = max(w for w, _ in v.values())
    avisar(f"Trote: {tr.medios} medios ciclos de {args.t_medio} s, pie a {100 * args.altura:.1f} cm, "
           f"paso de {100 * args.largo:.1f} cm, {tr.duracion():.1f} s; avance esperado {100 * tr.avance_esperado():.1f} cm"
           + (f", de lado {100 * tr.lado_esperado():+.1f} cm" if args.lado else "")
           + (f", giro {G(tr.giro_esperado()):+.0f}°" if args.girar else "")
           + ("" if hacia_adelante(args) else " (sin giro ni giro-b" + (" ni lazo de rumbo" if args.girar else "") + ")"))
    avisar("  velocidad máx. que pide a los servos: " + ", ".join(f"{t} {G(w):.0f}°/s" for t, (w, _) in v.items())
           + f" (límite --vel-max {args.vel_max:.0f}°/s; firmware v0.4 {G(VEL_FIRMWARES['v0.4']):.0f}°/s, "
             f"v0.5 en adelante {G(VEL_FIRMWARES['v0.5']):.0f}°/s)")
    if args.destino == "robot" and G(vmax) > args.vel_max:
        return "En el robot no: pide más velocidad que --vel-max. Subir --t-medio o bajar --altura."
    return None


def conectar(args):
    """Abre el destino (Gazebo o el robot) y comprueba que el firmware deja la velocidad pedida."""
    destino = Gazebo() if args.destino == "gazebo" else Robot(args.puerto, panel=not args.sin_panel)
    if isinstance(destino, Robot) and math.radians(args.vel_max) > VEL_FIRMWARES[destino.version]:
        destino.cerrar()
        raise RuntimeError(f"el firmware {destino.version} no deja pasar de {G(VEL_FIRMWARES[destino.version]):.0f}°/s "
                           f"(--vel-max {args.vel_max:.0f}); graba el v0.5 o posterior, o baja --vel-max")
    return destino


def ejecutar(destino, tr, args, soltar=None, avisar=print):
    """Una corrida de trote con el destino ya abierto (no lo cierra). Devuelve 0 si terminó bien.

    soltar(t): si devuelve True (el botón del mando se soltó), el trote termina el medio ciclo en curso, da el
    último medio paso que junta los pies y se detiene (Trote.terminar_tras)."""
    global MAG_QUIETO
    filas = []
    codigo = 0
    try:
        q_med = destino.leer_q()
        q0 = cal.postura("de_pie")
        desvio = max(abs(a - b) for a, b in zip(q_med, q0))
        avisar(f"Postura inicial: a {G(desvio):.1f}° de «de pie»")
        if desvio > math.radians(12):
            avisar("Hay que empezar de pie (desvío > 12°).")
            return 1
        # 24-11: tras una corrida con --sin-volver, la siguiente arrancó a 8,8° y la transición a «de pie» con los
        # pies apoyados los dejó corridos: se desvió +16,6° (la anterior, desde 0,8°, salió recta).
        if isinstance(destino, Robot) and desvio > math.radians(args.desvio_max):
            avisar(f"Está a {G(desvio):.1f}° de «de pie» (máx. {args.desvio_max:.0f}°): ponlo «de pie» y vuelve a "
                   "lanzarlo.")
            return 1
        x = destino.extra()
        if "ax" not in x:
            avisar("No llega la IMU.")
            return 1

        # sesgo del giroscopio en z, con el robot quieto (para integrar la guiñada durante el trote)
        sesgo_gz, n_gz, t_ult = 0.0, 0, None
        mag_quieto = []                             # v0.7: el magnetómetro quieto, para comparar con el trote
        # 24-11 (mando): 0,6 s en vez de 1 s, para que el robot empiece antes de caminar al apretar el botón
        t0 = destino.ahora()
        k = 0
        while destino.ahora() - t0 < 0.6:
            x = destino.extra()
            if "gz" in x and x.get("t_imu", destino.ahora()) != t_ult:
                t_ult = x.get("t_imu", destino.ahora())
                sesgo_gz += x["gz"]
                n_gz += 1
            if "mx" in x:
                mag_quieto.append((x["mx"], x["my"], x["mz"]))
            k += 1
            destino.esperar(t0 + k * PERIODO)
        sesgo_gz = sesgo_gz / n_gz if n_gz else 0.0
        if n_gz:
            avisar(f"Sesgo del giroscopio en z (quieto, {n_gz} muestras): {sesgo_gz:+.2f}°/s")
        MAG_QUIETO = mag_quieto

        # transición a «de pie» exacto: 0,5 s si ya está a menos de 3° (lo normal tras «de pie»), si no 1,5 s
        t_trans = 0.5 if desvio <= math.radians(3) else 1.5
        t0 = destino.ahora()
        k = 0
        while destino.ahora() - t0 < t_trans:
            s = minimo_tiron((destino.ahora() - t0) / t_trans)
            destino.enviar([a + s * (b - a) for a, b in zip(q_med, q0)])
            k += 1
            destino.esperar(t0 + k * PERIODO)

        if args.marca:
            # marca de sincronía para los videos (como marcha.py y nivelacion.py): la base baja 1 cm y vuelve en
            # 1 s, con los pies quietos; después 0,5 s quieto
            import cinematica as cin
            pies0 = cin.pies(q0)
            t0 = destino.ahora()
            k = 0
            while destino.ahora() - t0 < 1.5:
                s = min((destino.ahora() - t0) / 1.0, 1.0)
                destino.enviar(cin.postura_base(pies0, (0.0, 0.0, -0.01 * math.sin(math.pi * s), 0.0, 0.0, 0.0)))
                k += 1
                destino.esperar(t0 + k * PERIODO)
            avisar("Marca de sincronía hecha (la base bajó 1 cm y volvió).")

        x = destino.extra()
        gt0 = (x.get("gt_x"), x.get("gt_y"))
        filtro = [x["ax"], x["ay"], x["az"]]
        q_env = list(q0)
        vel = math.radians(args.vel_max)
        guinada, t_imu_ant = 0.0, None             # guiñada integrada del giroscopio (°, + = a la izquierda)
        # lazo cerrado de rumbo: al empezar cada medio ciclo, g = kp · (guiñada media del último ciclo completo),
        # limitada a ±rumbo_max. La media quita el vaivén de cada paso (la guiñada oscila ±2–4° dentro del ciclo).
        historia = collections.deque()             # (t, guiñada) del último ciclo
        k_lazo, g_actual, g_usados = None, 0.0, []
        terminando = False
        t0 = destino.ahora()
        k = 0
        fase_ant = None
        while True:
            t = destino.ahora() - t0
            if t > tr.duracion():
                break
            x = destino.extra()
            if "gz" in x:
                # en el robot, con el reloj del ESP32 (sin contar dos veces la misma línea I); en Gazebo, el simulado
                ti = x.get("t_imu", t0 + t)
                if t_imu_ant is not None and ti > t_imu_ant:
                    guinada += (x["gz"] - sesgo_gz) * min(ti - t_imu_ant, 0.1)
                t_imu_ant = ti
            a = 1 - math.exp(-PERIODO / args.filtro)    # filtro del acelerómetro
            filtro = [f + a * (n - f) for f, n in zip(filtro, (x["ax"], x["ay"], x["az"]))]
            alabeo = math.atan2(filtro[1], filtro[2])
            cabeceo = math.atan2(-filtro[0], math.hypot(filtro[1], filtro[2]))
            if max(abs(alabeo), abs(cabeceo)) > math.radians(args.incl_max):
                avisar(f"  {t:5.1f} s  inclinación {G(alabeo):+.0f}° / {G(cabeceo):+.0f}°: me detengo.")
                codigo = 2
                break
            historia.append((t, guinada))
            while historia and historia[0][0] < t - 2 * args.t_medio:
                historia.popleft()
            km = tr.medio_en(t)
            # el botón del mando: al soltarlo, termina este medio ciclo y da el medio paso de cierre
            if soltar is not None and not terminando and soltar(t):
                if km is not None or t < tr.t_adelanto:
                    if tr.terminar_tras(km):
                        avisar(f"  {t:5.1f} s  botón suelto: termino el paso ({tr.medios} medios ciclos en total)")
                terminando = True
            if args.rumbo_kp and not args.girar and km is not None and km != k_lazo:   # al girar, el lazo estorba
                media = sum(v for _, v in historia) / len(historia)
                g_actual = max(-args.rumbo_max, min(args.rumbo_max, args.rumbo_kp * media))
                tr.fijar_giro(km, g_actual)
                g_usados.append((km, round(media, 1), round(1000 * g_actual, 1)))
                k_lazo = km
            q_ped, fase, kmed, apoyos = tr.angulos(t)
            q_env = limitar(q_ped, q_env, vel, PERIODO)
            malos = cal.problemas(q_env) + (destino.fuera_de_eeprom(q_env) if isinstance(destino, Robot) else [])
            if malos:
                avisar(f"Algo quedó fuera de los límites; me detengo: {malos[0]}")
                codigo = 2
                break
            destino.enviar(q_env)
            if (fase, kmed) != fase_ant and fase == "trote" and kmed % 2 == 0:
                avisar(f"  {t:5.1f} s  ciclo {kmed // 2 + 1}")
            fase_ant = (fase, kmed)
            qm = x.get("q_medido")
            qm = list(qm) if qm and not any(math.isnan(w) for w in qm) else None
            filas.append([round(t, 3), fase, "" if kmed is None else kmed, "".join("1" if b else "0" for b in apoyos),
                          round(G(alabeo), 3), round(G(cabeceo), 3),
                          *[round(x[c], 4) if c in x else "" for c in ("gt_x", "gt_y", "gt_z")],
                          *[round(G(x[c]), 3) if c in x else "" for c in ("gt_alabeo", "gt_cabeceo", "gt_guinada")],
                          x.get("carga_max", ""), *[round(w, 5) for w in q_ped], *[round(w, 5) for w in q_env],
                          *([round(w, 5) for w in qm] if qm else [""] * 12),
                          *(list(x["fsr"]) if "fsr" in x else [""] * 4),
                          round(guinada, 3), round(x["gz"], 3) if "gz" in x else "",
                          *[x[c] if c in x else "" for c in ("mx", "my", "mz", "mag_desborde")],
                          round(1000 * g_actual, 2) if args.rumbo_kp else "",
                          round(t0 + t, 4)])    # tiempo absoluto del destino (en Gazebo, el simulado: videos)
            if isinstance(destino, Robot) and destino.paradas():
                avisar("El firmware avisó: " + " | ".join(destino.paradas()))
                codigo = 2
                break
            k += 1
            destino.esperar(t0 + k * PERIODO)
        x = destino.extra()
        informe(filas, gt0, (x.get("gt_x"), x.get("gt_y")), tr)
        if g_usados:
            print("  lazo de rumbo (medio ciclo: guiñada media del último ciclo → corrección): "
                  + ", ".join(f"{k}: {m:+.1f}° → {g:+.1f} mm" for k, m, g in g_usados))
        gi = [r[COLUMNAS.index("guinada_imu")] for r in filas]
        if gi:
            avisar(f"Listo: {tr.medios} medios ciclos, giro {gi[-1]:+.1f}° (giroscopio)")
        return codigo
    finally:
        if filas:
            guardar(filas, destino)


def main():
    args = argumentos()
    tr = crear_trote(args)
    error = comprobar(tr, args)
    if error:
        print(error)
        return 1
    if args.destino == "ninguno":
        return 0
    try:
        destino = conectar(args)
    except RuntimeError as ex:
        print(f"No se puede empezar: {ex}")
        return 1
    soltar = (lambda t: t >= args.soltar_a) if args.soltar_a is not None else None
    try:
        return ejecutar(destino, tr, args, soltar=soltar)
    finally:
        destino.cerrar()


COLUMNAS = (["t", "fase", "medio", "apoyos", "imu_alabeo", "imu_cabeceo", "gt_x", "gt_y", "gt_z", "gt_alabeo",
             "gt_cabeceo", "gt_guinada", "carga_max"] + [f"qp{i}" for i in range(1, 13)]
            + [f"q{i}" for i in range(1, 13)] + [f"qm{i}" for i in range(1, 13)]
            + ["fsr_di", "fsr_dd", "fsr_ti", "fsr_td", "guinada_imu", "gz", "mx", "my", "mz", "mag_desborde",
               "giro_lazo_mm", "t_abs"])
MAG_QUIETO = []


def rumbo_mag(m):
    """Rumbo (°) del campo horizontal visto desde el cuerpo, sin compensar la inclinación.

    Ejes del AK09916 respecto del acelerómetro del ICM-20948: x igual, y y z al revés (hoja de datos; por
    verificar en este montaje). Con el montaje del 16-11 (cuerpo x = −Y, y = X del chip): Bx = my, By = mx.
    Si el cuerpo gira +ψ (a la izquierda), este ángulo baja ψ: la guiñada es −Δrumbo."""
    return math.degrees(math.atan2(m[0], m[1]))


def _estad(v):
    n = len(v)
    media = sum(v) / n
    return media, (sum((a - media) ** 2 for a in v) / n) ** 0.5


def guardar(filas, destino):
    os.makedirs(os.path.expanduser("~/ra_cuadrupedo/registros"), exist_ok=True)
    ruta = os.path.expanduser(time.strftime(f"~/ra_cuadrupedo/registros/trote_{destino.nombre}_%Y-%m-%d_%H%M%S.csv"))
    with open(ruta, "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(COLUMNAS)
        w.writerows(filas)
    print(f"Registro: {ruta}")


def informe(filas, gt0, gt1, tr):
    if not filas:
        return
    c = {n: i for i, n in enumerate(COLUMNAS)}
    trote = [r for r in filas if r[c["fase"]] == "trote"] or filas
    print("\nResumen:")
    print(f"  inclinación (IMU filtrada) durante el trote: alabeo {min(r[c['imu_alabeo']] for r in trote):+.1f}° a "
          f"{max(r[c['imu_alabeo']] for r in trote):+.1f}°, cabeceo {min(r[c['imu_cabeceo']] for r in trote):+.1f}° a "
          f"{max(r[c['imu_cabeceo']] for r in trote):+.1f}°")
    if trote[0][c["gt_alabeo"]] != "":
        ga = [r[c["gt_alabeo"]] for r in trote]
        gc = [r[c["gt_cabeceo"]] for r in trote]
        print(f"  inclinación real (Gazebo): alabeo {min(ga):+.1f}° a {max(ga):+.1f}°, cabeceo {min(gc):+.1f}° a {max(gc):+.1f}°")
    # mandado (pedido por la trayectoria y enviado tras el límite de velocidad) frente a medido, por servo
    i_qp, i_q, i_qm = c["qp1"], c["q1"], c["qm1"]
    con_med = [r for r in trote if r[i_qm] != ""]
    for nombre, i_ref in (("pedido por la trayectoria", i_qp), ("enviado", i_q)):
        if not con_med:
            break
        peor = {t: 0.0 for t in cal.TIPOS}
        for r in con_med:
            ref = a_servo(r[i_ref:i_ref + 12])
            med = a_servo(r[i_qm:i_qm + 12])
            for j in range(12):
                peor[cal.TIPOS[j % 3]] = max(peor[cal.TIPOS[j % 3]], abs(ref[j] - med[j]))
        print(f"  diferencia máx. medido − {nombre}: " + ", ".join(f"{t} {G(w):.1f}°" for t, w in peor.items()))
    cargas = [r[c["carga_max"]] for r in filas if r[c["carga_max"]] != ""]
    if cargas:
        print(f"  carga máxima de los servos: {max(cargas):.1f} %")
    if gt0[0] is not None and gt1[0] is not None:
        print(f"  avance real (Gazebo): {100 * (gt1[0] - gt0[0]):.1f} cm en x y {100 * (gt1[1] - gt0[1]):+.1f} cm en y "
              f"(esperado {100 * tr.avance_esperado():.1f} cm en x y {100 * tr.lado_esperado():+.1f} cm en y)")
    if tr.girar:
        print(f"  giro esperado: {G(tr.giro_esperado()):+.0f}°")
    gi = [r[c["guinada_imu"]] for r in filas]
    print(f"  giro medido con el giroscopio: {gi[-1]:+.1f}° al final (entre {min(gi):+.1f}° y {max(gi):+.1f}°; "
          f"+ = a la izquierda)")
    por_par = {"DI+TD en el aire": 0.0, "DD+TI en el aire": 0.0}
    for a, b in zip(filas, filas[1:]):
        if b[c["fase"]] == "trote":
            par = "DI+TD en el aire" if int(b[c["medio"]]) % 2 == 0 else "DD+TI en el aire"
            por_par[par] += b[c["guinada_imu"]] - a[c["guinada_imu"]]
    print("  giro por par: " + ", ".join(f"{p} {v:+.1f}°" for p, v in por_par.items()))
    mag = [(r[c["mx"]], r[c["my"]], r[c["mz"]]) for r in trote if r[c["mx"]] != ""]
    if mag and MAG_QUIETO:
        def modulo(m):
            return math.sqrt(m[0] ** 2 + m[1] ** 2 + m[2] ** 2)
        mq, sq = _estad([modulo(m) for m in MAG_QUIETO])
        mt, st = _estad([modulo(m) for m in mag])
        rq = _estad([rumbo_mag(m) for m in MAG_QUIETO])[1]
        r0 = rumbo_mag(mag[0])
        dr = [((rumbo_mag(m) - r0 + 180) % 360) - 180 for m in mag]
        print(f"  magnetómetro, |B|: quieto {mq:.1f} ± {sq:.1f} µT; en el trote {mt:.1f} ± {st:.1f} µT "
              f"(de {min(modulo(m) for m in mag):.1f} a {max(modulo(m) for m in mag):.1f})")
        print(f"  magnetómetro, rumbo: ruido quieto ±{rq:.1f}°; en el trote va de {min(dr):+.1f}° a {max(dr):+.1f}° "
              f"y termina en {-dr[-1]:+.1f}° de guiñada (giroscopio: {gi[-1] - gi[filas.index(trote[0])]:+.1f}°)")
        desb = sum(1 for r in trote if r[c["mag_desborde"]] == 1)
        if desb:
            print(f"  magnetómetro: {desb} muestras con desborde")
    gg = [r[c["gt_guinada"]] for r in filas if r[c["gt_guinada"]] != ""]
    if gg:
        print(f"  giro real (Gazebo): {gg[-1] - gg[0]:+.1f}° (+ = a la izquierda)")


if __name__ == "__main__":
    sys.exit(main())
