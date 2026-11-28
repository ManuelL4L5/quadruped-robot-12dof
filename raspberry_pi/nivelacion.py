#!/usr/bin/env python3
"""Fase 3 del plan de cierre: nivelación de la base con la IMU, con el HQP de control_hqp.py.

    # Gazebo (WSL Ubuntu-22.04, simulación corriendo, con el entorno ~/venv_control):
    python nivelacion.py --destino gazebo --prueba perturbacion
    python nivelacion.py --destino gazebo --prueba nivelar          # en el mundo con rampa
    # Robot real (en la Pi, de pie en el suelo y sostenido, fuente a 6 A):
    python3 nivelacion.py --destino robot --prueba perturbacion

Pruebas:
  perturbacion  inclina la base en lazo abierto (4° de alabeo y 5° de cabeceo, en 2 s), espera 1 s y
                enciende el control: tiene que volver a nivel. Es la prueba de que el lazo funciona.
  nivelar       enciende el control desde la postura actual: nivela lo que haya (la nariz arriba del
                robot real, o una rampa en Gazebo).
  inclinar      con el control encendido, pide inclinaciones respecto del MUNDO (0 → +5° → −5° → 0 en
                cabeceo y después en alabeo): la base sigue a la IMU, no a la cinemática.
  contacto      nivelar durante --duracion (30 s por defecto) esperando que se levante el robot: prueba
                de la parada por pérdida de contacto.

Contacto de los pies (--fsr), con contacto.py (umbrales del panel en el robot, sensores en Gazebo):
  parar      (por defecto) exige los 4 pies apoyados para empezar y, si quedan menos de --min-apoyos
             (3) con carga, se detiene y el robot se queda en el último objetivo. Un solo pie descargado
             solo se avisa: 18-11, en el robot real, al inclinar la nariz arriba o el lado derecho arriba
             5°, el pie DD bajó a 0 mV sin despegarse (el CoM pasa al triángulo de los otros tres; con 4
             patas sobre suelo plano hay un apoyo de más y el FSR mide carga, no contacto).
  registrar  no detiene nada: graba los FSR y al final informa cuánto bajó cada pie en cada tramo y si
             habría perdido el contacto con los umbrales actuales (para ajustarlos con datos).
  no         no los mira.
En Gazebo, --simular-perdida dd,td:4 fuerza la pérdida de DD y TD a los 4 s (prueba del camino de parada).

Graba un CSV y al final informa, por tramo, el error de inclinación (IMU y, en Gazebo, la pose real),
el tiempo de asentamiento, el margen del centro de masa y los residuos de cada nivel del HQP.
"""
import argparse
import csv
import json
import math
import os
import sys
import time

AQUI = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, AQUI)
import calibracion as cal  # noqa: E402
import cinematica as cin  # noqa: E402
from base_lazo_abierto import Gazebo, Robot, minimo_tiron, PERIODO  # noqa: E402
from contacto import PIES, Contacto, leer_umbrales  # noqa: E402
from control_hqp import ControladorHQP  # noqa: E402

G = math.degrees


def inclinacion_suelo(q_art, alabeo, cabeceo):
    """(alabeo, cabeceo) del SUELO bajo los pies respecto de la gravedad, en grados: el plano de los 4 pies
    (cinemática, marco del cuerpo) girado con la inclinación del cuerpo que mide la IMU. Sirve para ver la
    mesa inclinada sin ponerle un sensor."""
    P = cin.pies(q_art)
    a = [P[1][i] - P[2][i] for i in range(3)]
    b = [P[0][i] - P[3][i] for i in range(3)]
    n = [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]]
    if n[2] < 0:
        n = [-v for v in n]
    ca, sa, cc, sc = math.cos(alabeo), math.sin(alabeo), math.cos(cabeceo), math.sin(cabeceo)
    R = [[cc, sc * sa, sc * ca], [0, ca, -sa], [-sc, cc * sa, cc * ca]]     # Ry(cabeceo)·Rx(alabeo)
    nw = [sum(R[i][j] * n[j] for j in range(3)) for i in range(3)]
    return -G(math.atan2(nw[1], nw[2])), -G(math.atan2(-nw[0], math.hypot(nw[1], nw[2])))


def tramos_de(prueba, duracion, amplitud=5.0):
    """Lista de (nombre, segundos, control encendido, objetivo (alabeo, cabeceo) en rad).
    amplitud: grados de la prueba «inclinar». 18-11, con los pies quietos de pie: el cabeceo llega a ±14°
    (rodilla en 45°) y el alabeo a ±24° (abducción en 26,4°)."""
    if prueba == "perturbacion":
        return [("inclinar en lazo abierto", 3.0, False, None), ("control encendido", duracion, True, (0.0, 0.0))]
    if prueba in ("nivelar", "contacto"):
        return [("control encendido", duracion, True, (0.0, 0.0))]
    r, a = math.radians, amplitud
    e = max(0.0, (a - 5.0) / 8.0)   # con el tope de 8°/s, más amplitud necesita más tiempo por tramo
    n = f"{a:g}".replace(".", ",")
    return [("nivel", 3.0, True, (0.0, 0.0)), (f"cabeceo +{n}°", 4.0 + e, True, (0.0, r(a))),
            (f"cabeceo −{n}°", 5.0 + 2 * e, True, (0.0, r(-a))), ("nivel ", 4.0 + e, True, (0.0, 0.0)),
            (f"alabeo +{n}°", 4.0 + e, True, (r(a), 0.0)), (f"alabeo −{n}°", 5.0 + 2 * e, True, (r(-a), 0.0)),
            ("nivel  ", 4.0 + e, True, (0.0, 0.0))]


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--destino", choices=("gazebo", "robot"), required=True)
    ap.add_argument("--prueba", choices=("perturbacion", "nivelar", "inclinar", "contacto"), default="perturbacion")
    ap.add_argument("--duracion", type=float, default=None, help="segundos con el control encendido (8; 30 en «contacto»)")
    ap.add_argument("--amplitud", type=float, default=5.0, help="grados de «inclinar» (cabeceo ≤ 12, alabeo ≤ 20)")
    ap.add_argument("--fsr", choices=("parar", "registrar", "no"), default="parar")
    ap.add_argument("--min-apoyos", type=int, default=3, help="se detiene si quedan menos pies con carga (3)")
    ap.add_argument("--difundir", action="store_true",
                    help="imprime una línea «D {json}» por ciclo, para las gráficas en vivo (demo_en_vivo.py)")
    ap.add_argument("--difundir-cada", type=int, default=1, metavar="N",
                    help="con --difundir, una línea cada N ciclos (18-11: el Wi-Fi de la Pi transmite lento)")
    ap.add_argument("--marca", action="store_true",
                    help="empieza con una marca de sincronía para los videos: la base baja 1 cm y vuelve (1,5 s)")
    ap.add_argument("--simular-perdida", metavar="PIES:S", help="solo Gazebo: forzar la pérdida de contacto (dd,td:4)")
    ap.add_argument("--k-orient", type=float, default=2.0, help="ganancia de la orientación (1/s)")
    ap.add_argument("--giro-max", type=float, default=8.0,
                    help="tope de la velocidad de corrección de la inclinación (°/s). 18-11: con 8 °/s el cuerpo no "
                         "alcanzó a seguir una mesa movida a 20–58 °/s")
    ap.add_argument("--puerto", default="auto")
    ap.add_argument("--sin-panel", action="store_true")
    args = ap.parse_args()
    if args.duracion is None:
        args.duracion = 30.0 if args.prueba == "contacto" else 8.0
    perdida = None
    if args.simular_perdida:
        pies_s, seg = args.simular_perdida.split(":")
        perdida = ([PIES.index(p.strip().upper()) for p in pies_s.split(",")], float(seg))

    try:
        destino = Gazebo() if args.destino == "gazebo" else Robot(args.puerto, panel=not args.sin_panel)
    except RuntimeError as ex:
        print(f"No se puede empezar: {ex}")
        return 1
    try:
        q_med = destino.leer_q()
        q0 = cal.postura("de_pie")
        desvio = max(abs(a - b) for a, b in zip(q_med, q0))
        print(f"Postura inicial: a {G(desvio):.1f}° de «de pie»")
        if desvio > math.radians(12):
            print("Hay que empezar de pie (desvío > 12°).")
            return 1
        x = destino.extra()
        if "ax" not in x:
            print("No llega la IMU.")
            return 1

        # ---- contacto de los pies ----
        umbrales, origen = leer_umbrales()
        contacto = Contacto(umbrales)

        def leer_contacto(x, t):
            """(4 lecturas, 4 estados): mV en el robot, 1/0 en Gazebo; None si no hay datos."""
            if "fsr" in x:
                lect = list(x["fsr"])
                return lect, contacto.con_mv(lect)
            if "toca" in x:
                toca = list(x["toca"])
                if perdida and t >= perdida[1]:
                    for i in perdida[0]:
                        toca[i] = False
                return [int(v) for v in toca], contacto.con_bool(toca)
            return None, None

        if args.fsr != "no":
            print(f"Umbrales de contacto: {origen}: " +
                  ", ".join(f"{p} {umbrales[p]['bajada']}/{umbrales[p]['subida']} mV" for p in PIES))
            lect, estado = leer_contacto(x, 0.0)
            for _ in range(10):   # unas muestras para que se asiente
                destino.esperar(destino.ahora() + PERIODO)
                lect, estado = leer_contacto(destino.extra(), 0.0)
            if estado is None:
                print("No llegan los FSR (ni el contacto de Gazebo).")
                return 1
            print("Pies al empezar:", ", ".join(f"{p} {v}{' mV' if 'fsr' in x else ''} {'apoyado' if e else 'SIN CONTACTO'}"
                                               for p, v, e in zip(PIES, lect, estado)))
            if args.fsr == "parar" and not all(estado):
                print("Para empezar tienen que estar los 4 pies apoyados. Revisa los FSR y los umbrales con el panel.")
                return 1

        # transición a «de pie» exacto (en el robot; en Gazebo ya está ahí)
        t0 = destino.ahora()
        k = 0
        while destino.ahora() - t0 < 1.5:
            s = minimo_tiron((destino.ahora() - t0) / 1.5)
            destino.enviar([a + s * (b - a) for a, b in zip(q_med, q0)])
            k += 1
            destino.esperar(t0 + k * PERIODO)

        ctrl = ControladorHQP(dt=PERIODO, k_orient=args.k_orient, giro_max=math.radians(args.giro_max))
        if args.prueba == "inclinar" and not 0 < args.amplitud <= 12:
            print("La amplitud de «inclinar» va de 0 a 12° (el cabeceo llega como mucho a 14° con los pies quietos).")
            return 1
        tramos = tramos_de(args.prueba, args.duracion, args.amplitud)
        if args.marca:   # marca de sincronía: con el control encendido, la base baja 1 cm y vuelve
            tramos = [("marca", 1.5, True, (0.0, 0.0))] + tramos
        inclinado = cin.postura_base(cin.pies(q0), (0, 0, 0, math.radians(4), math.radians(5), 0))
        print("Tramos:", " → ".join(f"{n} ({d:.0f} s)" for n, d, *_ in tramos), flush=True)

        filas, q_cmd = [], list(q0)
        avisados = set()
        ms_max = 0.0
        t0 = destino.ahora()
        k = 0
        acumulado = 0.0
        for nombre, dur, control, objetivo in tramos:
            t_ini = acumulado
            acumulado += dur
            while destino.ahora() - t0 < acumulado:
                t = destino.ahora() - t0
                x = destino.extra()
                acel = (x["ax"], x["ay"], x["az"])
                info = {}
                # 18-11: seguridad. En Gazebo el robot se volcó al caer sobre la rampa y el control corrió
                # igual sobre un robot patas arriba. Con más de 25° de inclinación no se controla nada.
                ro_m, pi_m = ctrl._inclinacion(acel)
                if abs(ro_m) > math.radians(25) or abs(pi_m) > math.radians(25):
                    print(f"Inclinación de {G(ro_m):+.0f}° / {G(pi_m):+.0f}° (más de 25°): el robot está volcado "
                          "o cayéndose. Me detengo.")
                    return 2
                if not control:   # inclinar en lazo abierto
                    s = minimo_tiron((t - t_ini) / 2.0)
                    q_cmd = [a + s * (b - a) for a, b in zip(q0, inclinado)]
                else:
                    if not ctrl.listo:
                        ctrl.iniciar(q_cmd, acel, q_postura=q0, orient_objetivo=objetivo)
                    c0 = time.perf_counter()
                    desp = None
                    if nombre == "marca" and t - t_ini < 1.0:
                        desp = (0.0, 0.0, -0.01 * math.sin(math.pi * (t - t_ini)))
                    q_cmd, info = ctrl.paso(acel, objetivo=objetivo, desplazamiento=desp)
                    ms_max = max(ms_max, (time.perf_counter() - c0) * 1000)
                    # tolerancia de 0,1° para el redondeo (el control ya se queda 1° adentro de los límites)
                    tol = math.radians(0.1)
                    q_chequeo = [min(max(v, lo + tol), hi - tol) if abs(v - lo) < tol or abs(v - hi) < tol else v
                                 for v, (lo, hi) in zip(q_cmd, [cal.LIMITES[cal.TIPOS[i % 3]] for i in range(12)])]
                    malos = cal.problemas(q_chequeo) + (destino.fuera_de_eeprom(q_cmd) if isinstance(destino, Robot) else [])
                    if malos:
                        print("El control pidió algo fuera de los límites; me detengo:", malos[0])
                        return 2
                lect, estado = leer_contacto(x, t) if args.fsr != "no" else (None, None)
                if estado and control:
                    for p, e in zip(PIES, estado):   # un pie descargado: solo aviso (una vez por pie)
                        if not e and p not in avisados:
                            avisados.add(p)
                            print(f"  aviso: {p} sin carga a los {t:.2f} s (sigue con {sum(estado)} apoyos)", flush=True)
                if args.fsr == "parar" and control and estado and sum(estado) < args.min_apoyos:
                    perdidos = [p for p, e in zip(PIES, estado) if not e]
                    print(f"\nPARADA POR CONTACTO a los {t:.2f} s: {', '.join(perdidos)} sin carga, quedan "
                          f"{sum(estado)} apoyos (mínimo {args.min_apoyos}) "
                          f"(lecturas {dict(zip(PIES, lect))}). No se manda nada más: el robot se queda en el "
                          "último objetivo.")
                    ro_p, pi_p = ctrl._inclinacion(acel)
                    filas.append([round(t, 3), "PARADA por contacto", 0, "", "", G(ro_p), G(pi_p), "", "",
                                  "", "", "", "", "", x.get("carga_max", ""), *q_cmd, *lect, *[int(e) for e in estado],
                                  round(t0 + t, 4)])
                    guardar(filas, destino, args)
                    informe(filas, ms_max)
                    return 3
                destino.enviar(q_cmd)
                ro_imu, pi_imu = ctrl._inclinacion(acel)
                qm = x.get("q_medido")
                q_med_ahora = list(qm) if qm and not any(math.isnan(v) for v in qm) else q_cmd
                filas.append([round(t, 3), nombre, int(control),
                              G(objetivo[0]) if objetivo else "", G(objetivo[1]) if objetivo else "",
                              G(ro_imu), G(pi_imu),
                              G(x["gt_alabeo"]) if "gt_alabeo" in x else "", G(x["gt_cabeceo"]) if "gt_cabeceo" in x else "",
                              1000 * info["margen_com"] if info else "",
                              *(info["residuos"] if info else ["", "", "", ""]),
                              x.get("carga_max", ""), *q_cmd,
                              *(lect if lect else [""] * 4), *([int(e) for e in estado] if estado else [""] * 4),
                              round(t0 + t, 4), *[round(v, 5) for v in q_med_ahora]])
                if args.difundir and k % max(1, args.difundir_cada) == 0:
                    print("D " + json.dumps({
                        # con los ángulos MEDIDOS: con los mandados, el hundimiento de los servos bajo carga
                        # daba ~1,5° de error en el cabeceo de la mesa (18-11)
                        "mesa": [round(v, 2) for v in inclinacion_suelo(q_med_ahora, ro_imu, pi_imu)],
                        "t": round(t, 3), "tramo": nombre.strip(), "control": int(control),
                        "obj": [round(G(objetivo[0]), 2), round(G(objetivo[1]), 2)] if objetivo else None,
                        "imu": [round(G(ro_imu), 3), round(G(pi_imu), 3)],
                        "real": [round(G(x["gt_alabeo"]), 3), round(G(x["gt_cabeceo"]), 3)] if "gt_alabeo" in x else None,
                        "fsr": lect, "apoyos": sum(estado) if estado else None,
                        "carga": x.get("carga_max"), "margen": round(1000 * info["margen_com"], 1) if info else None}),
                        flush=True)
                if isinstance(destino, Robot) and destino.paradas():
                    print("El firmware avisó:", *destino.paradas(), sep="\n  ")
                    return 2
                k += 1
                destino.esperar(t0 + k * PERIODO)

        guardar(filas, destino, args)
        informe(filas, ms_max)
        return 0
    finally:
        destino.cerrar()


def guardar(filas, destino, args):
    os.makedirs(os.path.expanduser("~/ra_cuadrupedo/registros"), exist_ok=True)
    ruta = os.path.expanduser(time.strftime(f"~/ra_cuadrupedo/registros/nivel_{destino.nombre}_{args.prueba}_%Y-%m-%d_%H%M%S.csv"))
    with open(ruta, "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["t", "tramo", "control", "obj_alabeo", "obj_cabeceo", "imu_alabeo", "imu_cabeceo",
                    "real_alabeo", "real_cabeceo", "margen_com_mm", "res_pies", "res_orient", "res_pos",
                    "res_postura", "carga_max", *[f"q{i}" for i in range(1, 13)],
                    *[f"fsr_{p}" for p in PIES], *[f"apoyo_{p}" for p in PIES],
                    "t_abs",    # tiempo simulado (Gazebo) o del reloj monótono (robot): para alinear videos
                    *[f"qm{i}" for i in range(1, 13)]])   # ángulos medidos (los mandados si no hay lectura)
        w.writerows(filas)
    print(f"Registro: {ruta}")
    return ruta


def informe_fsr(filas):
    """Lectura mínima de cada pie por tramo y si habría perdido el contacto (modo «registrar»)."""
    if not filas or len(filas[0]) < 35 or filas[0][27] == "":
        return
    print("\nFSR por tramo (lectura mínima; «PIERDE» = habría parado con los umbrales actuales):")
    for nombre in dict.fromkeys(r[1] for r in filas):
        rs = [r for r in filas if r[1] == nombre and r[27] != ""]
        if rs:
            print(f"  {nombre:24s} " + "  ".join(
                f"{p} mín. {min(r[27 + i] for r in rs)}{' PIERDE' if any(r[31 + i] == 0 for r in rs) else ''}"
                for i, p in enumerate(PIES)))


def informe(filas, ms_max):
    informe_fsr(filas)
    print("\nPor tramo (inclinación en grados; «final» = promedio del último segundo):")
    vistos = list(dict.fromkeys(r[1] for r in filas))
    for nombre in vistos:
        rs = [r for r in filas if r[1] == nombre]
        ult = rs[-50:]
        prom = lambda i: sum(r[i] for r in ult) / len(ult)   # noqa: E731
        linea = f"  {nombre:24s} IMU final: alabeo {prom(5):+.2f} cabeceo {prom(6):+.2f}"
        if rs[0][7] != "":
            linea += f" | real: alabeo {prom(7):+.2f} cabeceo {prom(8):+.2f}"
        if rs[0][2]:
            oa, oc = rs[0][3], rs[0][4]
            linea += f" | objetivo {oa:+.1f} {oc:+.1f}"
            # asentamiento: primer instante desde el cual el error de la IMU (media móvil de 0,2 s, para
            # no contar la vibración) queda < 0,5°
            t_ini, t_as = rs[0][0], None
            n = 10
            sm = [(sum(s[5] for s in rs[max(0, i - n + 1):i + 1]) / len(rs[max(0, i - n + 1):i + 1]),
                   sum(s[6] for s in rs[max(0, i - n + 1):i + 1]) / len(rs[max(0, i - n + 1):i + 1]))
                  for i in range(len(rs))]
            for i in range(len(rs)):
                if all(abs(a - oa) < 0.5 and abs(b - oc) < 0.5 for a, b in sm[i:]):
                    t_as = rs[i][0] - t_ini
                    break
            linea += f" | asentado en {t_as:.1f} s" if t_as is not None else " | NO se asentó a < 0,5°"
            margen = min(r[9] for r in rs if r[9] != "")
            res = [max(r[10 + j] for r in rs) for j in range(4)]
            linea += f" | margen CoM ≥ {margen:.0f} mm | residuos máx. pies {res[0]:.4f} orient {res[1]:.3f}"
        cargas = [r[14] for r in rs if r[14] != ""]
        if cargas:
            linea += f" | carga máx. {max(cargas):.1f} %"
        print(linea)
    print(f"  tiempo del HQP: {ms_max:.1f} ms por ciclo como máximo (ciclo de {PERIODO * 1000:.0f} ms)")


if __name__ == "__main__":
    sys.exit(main())
