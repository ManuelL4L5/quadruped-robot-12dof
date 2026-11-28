#!/usr/bin/env python3
"""Extra del plan de cierre: marcha estática (crawl) con el HQP, en Gazebo o en el robot.

    # Gazebo (WSL Ubuntu-22.04, simulación corriendo en el plano, con el entorno ~/venv_control):
    python marcha.py --destino gazebo --ciclos 3
    # Robot real (en la Pi, de pie en el suelo, fuente a 6 A, alguien al lado):
    python3 marcha.py --destino robot --ciclos 1

Cada ciclo mueve las 4 patas una vez (DI → TD → DD → TI) y el cuerpo avanza `--largo` (4 cm). Por pata:
desplazar el centro de masa al triángulo de las otras tres (--t-desplazar), el paso (--t-paso) y asentar.
Ver control_marcha.py.

Seguridad (igual que nivelacion.py): se detiene si la IMU marca más de 20° (se está cayendo), si el control
pide algo fuera de los límites o de la EEPROM, o si el firmware avisa una parada. Los FSR se registran
(--fsr registrar, por defecto) y no detienen nada: en una marcha, el pie que se levanta pierde carga a
propósito. Con --fsr parar se detiene si alguno de los pies que deberían apoyar queda sin carga más de 0,3 s.

Graba un CSV en ~/ra_cuadrupedo/registros/marcha_<destino>_<fecha>.csv y al final informa, por pata, el
margen del centro de masa al levantarla, el error del pie y del CoM, la inclinación y (Gazebo) el avance real.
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
from base_lazo_abierto import Gazebo, Robot, minimo_tiron, PERIODO  # noqa: E402
from contacto import PIES, Contacto, leer_umbrales  # noqa: E402
from control_marcha import ControladorMarcha  # noqa: E402

G = math.degrees


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--destino", choices=("gazebo", "robot"), required=True)
    ap.add_argument("--ciclos", type=int, default=3, help="ciclos de las 4 patas (cada uno avanza --largo)")
    ap.add_argument("--largo", type=float, default=0.04, help="largo del paso (m)")
    ap.add_argument("--altura", type=float, default=0.03, help="altura del pie en el aire (m)")
    ap.add_argument("--t-desplazar", type=float, default=1.2)
    ap.add_argument("--t-paso", type=float, default=1.0)
    ap.add_argument("--t-asentar", type=float, default=0.3)
    ap.add_argument("--margen", type=float, default=0.025, help="margen del CoM en el triángulo al levantar (m)")
    ap.add_argument("--orden", choices=("diagonal", "lateral"), default="diagonal",
                    help="diagonal: DI → TD → DD → TI; lateral: TI → DI → TD → DD")
    ap.add_argument("--objetivo", choices=("cercano", "incentro"), default="cercano",
                    help="a dónde va el CoM antes de cada paso: el punto más cercano con el margen (cercano) o "
                         "hacia el incentro del triángulo (incentro, lo del 20-11)")
    ap.add_argument("--t-esperar", type=float, default=0.0,
                    help="pausa con los 4 apoyos entre desplazar el CoM y levantar la pata (s)")
    ap.add_argument("--reflejo", type=float, default=7.0,
                    help="si durante un paso la inclinación (filtrada) pasa de estos grados, el pie baja ya y la "
                         "marcha termina centrando el cuerpo (0 = sin reflejo)")
    ap.add_argument("--fsr", choices=("registrar", "parar", "no"), default="registrar")
    ap.add_argument("--toque", action="store_true",
                    help="el pie que baja se queda donde toca el suelo (contacto de Gazebo o FSR del robot). Sin esta "
                         "opción baja hasta 1,2 cm debajo del plano de los apoyos")
    ap.add_argument("--bajar-extra", type=float, default=0.012, help="cuánto más abajo del plano de los apoyos apunta el pie (m)")
    ap.add_argument("--marca", action="store_true", help="empieza con la marca de 1 cm para sincronizar videos")
    ap.add_argument("--puerto", default="auto")
    ap.add_argument("--sin-panel", action="store_true")
    args = ap.parse_args()

    try:
        destino = Gazebo() if args.destino == "gazebo" else Robot(args.puerto, panel=not args.sin_panel)
    except RuntimeError as ex:
        print(f"No se puede empezar: {ex}")
        return 1
    filas = []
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
        umbrales, origen = leer_umbrales()
        contacto = Contacto(umbrales)

        def leer_contacto(x):
            if "fsr" in x:
                return list(x["fsr"]), contacto.con_mv(list(x["fsr"]))
            if "toca" in x:
                return [int(v) for v in x["toca"]], contacto.con_bool(list(x["toca"]))
            return None, None

        # transición a «de pie» exacto
        t0 = destino.ahora()
        k = 0
        while destino.ahora() - t0 < 1.5:
            s = minimo_tiron((destino.ahora() - t0) / 1.5)
            destino.enviar([a + s * (b - a) for a, b in zip(q_med, q0)])
            k += 1
            destino.esperar(t0 + k * PERIODO)

        ctrl = ControladorMarcha(dt=PERIODO, largo=args.largo, altura=args.altura, t_desplazar=args.t_desplazar,
                                 t_paso=args.t_paso, t_asentar=args.t_asentar, margen_objetivo=args.margen,
                                 bajar_extra=args.bajar_extra, t_esperar=args.t_esperar, orden=args.orden,
                                 objetivo=args.objetivo)
        x = destino.extra()
        ctrl.iniciar_marcha(q0, (x["ax"], x["ay"], x["az"]), q_postura=q0)
        fases = ctrl.plan(args.ciclos)
        dur_total = sum(f[2] for f in fases)
        print(f"Marcha: {args.ciclos} ciclos, paso de {100 * args.largo:.0f} cm y {100 * args.altura:.0f} cm de alto, "
              f"{len(fases)} fases, {dur_total:.0f} s", flush=True)
        gt0 = (x.get("gt_x"), x.get("gt_y"))
        q_cmd = list(q0)
        sin_carga_desde = {}
        t0 = destino.ahora()
        k = 0
        margen_al_levantar = []
        reflejo = None
        n_fase = 0
        while n_fase < len(fases):
            fase = fases[n_fase]
            n_fase += 1
            x = destino.extra()
            ctrl.entrar(fase, (x["ax"], x["ay"], x["az"]))
            if fase[0] == "paso":
                margen_al_levantar.append((fase[1], ctrl.fase["margen_inicio"]))
                print(f"  {destino.ahora() - t0:6.1f} s  paso {fase[1].upper()}: CoM a "
                      f"{1000 * ctrl.fase['margen_inicio']:.0f} mm del borde del triángulo", flush=True)
            while True:
                t = destino.ahora() - t0
                x = destino.extra()
                acel = (x["ax"], x["ay"], x["az"])
                ro, pi_ = ctrl._inclinacion(acel)
                # 20-11, Gazebo: el acelerómetro sin filtrar marca ±16° en cada pisada (golpes) con la base a
                # menos de 5°; la seguridad usa la inclinación filtrada del control (0,2 s)
                if abs(ctrl.alabeo) > math.radians(20) or abs(ctrl.cabeceo) > math.radians(20):
                    print(f"Inclinación de {G(ctrl.alabeo):+.0f}° / {G(ctrl.cabeceo):+.0f}°: se está cayendo. Me detengo.")
                    return 2
                incl = G(max(abs(ctrl.alabeo), abs(ctrl.cabeceo)))
                if args.reflejo > 0 and fase[0] == "paso" and incl > args.reflejo and ctrl.bajar_pie():
                    reflejo = (fase[1], round(t, 2), round(G(ctrl.alabeo), 1), round(G(ctrl.cabeceo), 1))
                    print(f"  {t:6.1f} s  REFLEJO: inclinación {G(ctrl.alabeo):+.1f}° / {G(ctrl.cabeceo):+.1f}° con "
                          f"{fase[1].upper()} en el aire; bajo el pie y termino centrando el cuerpo", flush=True)
                    fases = fases[:n_fase] + [("asentar", fase[1], args.t_asentar), ("centrar", None, args.t_desplazar)]
                toca = None
                if args.toque and ctrl.fase["tipo"] == "paso":
                    _, est = leer_contacto(x)
                    if est:
                        toca = est[ctrl.fase["apoyos"].index(False)]
                q_cmd, info = ctrl.paso_marcha(acel, toca=toca)
                tol = math.radians(0.1)
                q_chequeo = [min(max(v, lo + tol), hi - tol) if abs(v - lo) < tol or abs(v - hi) < tol else v
                             for v, (lo, hi) in zip(q_cmd, [cal.LIMITES[cal.TIPOS[i % 3]] for i in range(12)])]
                malos = cal.problemas(q_chequeo) + (destino.fuera_de_eeprom(q_cmd) if isinstance(destino, Robot) else [])
                if malos:
                    print("El control pidió algo fuera de los límites; me detengo:", malos[0])
                    return 2
                lect, estado = leer_contacto(x) if args.fsr != "no" else (None, None)
                if args.fsr == "parar" and estado:
                    for i, p in enumerate(PIES):
                        if ctrl.fase["apoyos"][i] and not estado[i]:
                            sin_carga_desde.setdefault(p, t)
                            if t - sin_carga_desde[p] > 0.3:
                                print(f"PARADA: {p} debería apoyar y lleva 0,3 s sin carga ({lect}).")
                                return 3
                        else:
                            sin_carga_desde.pop(p, None)
                destino.enviar(q_cmd)
                qm = x.get("q_medido")
                qm = list(qm) if qm and not any(math.isnan(v) for v in qm) else [""] * 12
                filas.append([round(t, 3), fase[0], fase[1] or "", "".join("1" if a else "0" for a in ctrl.fase["apoyos"]),
                              round(1000 * info["margen_com"], 2), round(1000 * info["err_pie"], 2),
                              round(1000 * info["err_com"], 2), round(G(ctrl.alabeo), 3), round(G(ctrl.cabeceo), 3),
                              *[round(x[c], 4) if c in x else "" for c in ("gt_x", "gt_y", "gt_z", "gt_guinada")],
                              x.get("carga_max", ""), *[round(v, 5) for v in q_cmd],
                              *(lect if lect else [""] * 4), round(t0 + t, 4),
                              *[round(x[c], 5) if c in x else "" for c in ("gt_alabeo", "gt_cabeceo")],
                              *[round(v, 5) if v != "" else "" for v in qm]])
                if isinstance(destino, Robot) and destino.paradas():
                    print("El firmware avisó:", *destino.paradas(), sep="\n  ")
                    return 2
                k += 1
                destino.esperar(t0 + k * PERIODO)
                if info["terminada"]:
                    break
        x = destino.extra()
        informe(filas, margen_al_levantar, gt0, (x.get("gt_x"), x.get("gt_y")), args)
        if reflejo:
            print(f"  la marcha se cortó por el reflejo: pata {reflejo[0].upper()} a los {reflejo[1]} s "
                  f"({reflejo[2]:+}° / {reflejo[3]:+}°)")
            return 4
        return 0
    finally:
        if filas:
            guardar(filas, destino)
        destino.cerrar()


def guardar(filas, destino):
    os.makedirs(os.path.expanduser("~/ra_cuadrupedo/registros"), exist_ok=True)
    ruta = os.path.expanduser(time.strftime(f"~/ra_cuadrupedo/registros/marcha_{destino.nombre}_%Y-%m-%d_%H%M%S.csv"))
    with open(ruta, "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["t", "fase", "pata", "apoyos", "margen_com_mm", "err_pie_mm", "err_com_mm", "imu_alabeo",
                    "imu_cabeceo", "gt_x", "gt_y", "gt_z", "gt_guinada", "carga_max", *[f"q{i}" for i in range(1, 13)],
                    *[f"fsr_{p}" for p in PIES], "t_abs", "gt_alabeo", "gt_cabeceo", *[f"qm{i}" for i in range(1, 13)]])
        w.writerows(filas)
    print(f"Registro: {ruta}")


def informe(filas, margenes, gt0, gt1, args):
    print("\nResumen:")
    print("  margen del CoM al levantar cada pata: " + ", ".join(f"{p.upper()} {1000 * m:.0f} mm" for p, m in margenes))
    print(f"  margen mínimo del CoM durante la marcha (modelo): {min(r[4] for r in filas):.1f} mm")
    print(f"  error máximo del pie en el aire (modelo): {max(r[5] for r in filas):.1f} mm;"
          f" del CoM: {max(r[6] for r in filas):.1f} mm")
    print(f"  inclinación (IMU filtrada): alabeo {min(r[7] for r in filas):+.1f}° a {max(r[7] for r in filas):+.1f}°, "
          f"cabeceo {min(r[8] for r in filas):+.1f}° a {max(r[8] for r in filas):+.1f}°")
    cargas = [r[13] for r in filas if r[13] != ""]
    if cargas:
        print(f"  carga máxima de los servos: {max(cargas):.1f} %")
    if filas[0][-14] != "":
        ga = [G(r[-14]) for r in filas if r[-14] != ""]
        gc = [G(r[-13]) for r in filas if r[-13] != ""]
        print(f"  inclinación real (Gazebo): alabeo {min(ga):+.1f}° a {max(ga):+.1f}°, cabeceo {min(gc):+.1f}° a {max(gc):+.1f}°")
    if gt0[0] is not None and gt1[0] is not None:
        print(f"  avance real (Gazebo): {100 * (gt1[0] - gt0[0]):.1f} cm en x y {100 * (gt1[1] - gt0[1]):+.1f} cm en y "
              f"(esperado {100 * args.ciclos * args.largo:.0f} cm)")


if __name__ == "__main__":
    sys.exit(main())
