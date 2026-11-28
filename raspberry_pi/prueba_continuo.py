#!/usr/bin/env python3
"""Prueba de los objetivos continuos (orden T) y de la vigilancia del firmware v0.4, EN LA CUNA.

    python3 ~/ra_cuadrupedo/pi/prueba_continuo.py                 # las 4 fases
    python3 ~/ra_cuadrupedo/pi/prueba_continuo.py --amplitud 3    # onda más chica (grados)

Antes: el robot en la cuna con las patas en el aire, la fuente a 4 A y el firmware v0.4 grabado.
Cierra el panel (tiene el puerto) y lo vuelve a abrir al terminar. Los 12 servos quedan SOSTENIDOS
donde terminan: se sueltan desde el panel (SOLTAR TODOS).

Fases:
  1. onda       las 4 caderas van y vuelven a la vez (+-amplitud, en ángulo del URDF) con la rodilla
                fija respecto al muslo: el servo de rodilla también se mueve (mecanismo D). Las 4 patas
                tienen que ir hacia adelante y hacia atrás JUNTAS. Se mide el seguimiento.
  2. vigilancia se deja de mandar T: el firmware tiene que avisar en ~200 ms y las patas quedarse quietas.
  3. salto      una T con un objetivo 300 pasos más lejos: se tiene que rechazar sin moverse nada.
  4. rampa      se pide +150 pasos de golpe en la cadera DI: el firmware lo limita a 600 pasos/s.

Registro: ~/ra_cuadrupedo/registros/continuo_<fecha>.csv (objetivo mandado y lectura Q a 50 Hz).
"""
import argparse
import csv
import math
import os
import subprocess
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import calibracion as cal  # noqa: E402
from enlace_esp32 import Enlace  # noqa: E402

AQUI = os.path.dirname(os.path.abspath(__file__))
REGISTROS = os.path.expanduser("~/ra_cuadrupedo/registros")
PERIODO = 0.02
resultados = []


def informe(nombre, ok, detalle):
    resultados.append((nombre, ok, detalle))
    print(f"  [{'OK ' if ok else 'MAL'}] {nombre}: {detalle}", flush=True)


def cerrar_panel():
    r = subprocess.run(["pkill", "-f", "python3 .*panel_esp32[.]py"])
    if r.returncode == 0:
        print("Cerré el panel para liberar el puerto.")
        time.sleep(1.0)


def abrir_panel():
    lanzador = os.path.join(AQUI, "iniciar_panel.sh")
    if os.path.exists(lanzador):
        subprocess.run([lanzador])


def mandar_durante(e, segundos, objetivo_en, escritor, t0_global):
    """Manda T a 50 Hz durante 'segundos'; objetivo_en(t) da los 12 pasos. Registra cada ciclo."""
    t0 = time.monotonic()
    siguiente = t0
    while True:
        t = time.monotonic() - t0
        if t > segundos:
            return
        obj = objetivo_en(t)
        e.objetivos(obj)
        q = e.q
        if escritor and q:
            escritor.writerow([f"{time.monotonic() - t0_global:.3f}", q[0], *obj, *q[1], *q[2]])
        siguiente += PERIODO
        time.sleep(max(0.0, siguiente - time.monotonic()))


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--puerto", default="auto")
    ap.add_argument("--amplitud", type=float, default=5.0, help="grados de la onda de las caderas (máx. 10)")
    ap.add_argument("--periodo", type=float, default=4.0, help="segundos por vaivén")
    ap.add_argument("--ciclos", type=int, default=3)
    ap.add_argument("--fases", default="onda,vigilancia,salto,rampa")
    ap.add_argument("--sin-panel", action="store_true", help="no cerrar ni reabrir el panel (para el simulador)")
    args = ap.parse_args()
    fases = args.fases.split(",")
    amp = math.radians(min(abs(args.amplitud), 10.0))
    if args.sin_panel:
        global cerrar_panel, abrir_panel
        cerrar_panel = abrir_panel = lambda: None

    cerrar_panel()
    os.makedirs(REGISTROS, exist_ok=True)
    ruta = os.path.join(REGISTROS, time.strftime("continuo_%Y-%m-%d_%H%M%S.csv"))
    try:
        e = Enlace(args.puerto)
    except Exception as ex:
        print(f"No pude abrir el puerto: {ex}")
        abrir_panel()
        return 1
    print(f"Puerto {e.puerto}")
    codigo = 1
    try:
        # ---------- 0. Firmware, servos y sostener ----------
        t = time.monotonic()
        e.orden("?")
        r = e.esperar_mensajes(r"^A \? ", 1, 3.0, t)
        if not r or "v0.4" not in r[0]:
            print(f"El ESP32 no responde como v0.4: {r[0] if r else 'sin respuesta a «?»'}.")
            print("Graba el firmware v0.4 (grabar_esp32.sh) y aprieta RST.")
            return 1
        print(r[0])
        e.orden("E")   # escaneo: el firmware vuelve a mandar los límites de la EEPROM (líneas L)
        fin = time.monotonic() + 3.0
        while len(e.limites) < 12 and time.monotonic() < fin:
            time.sleep(0.1)
        print(f"Límites de la EEPROM leídos: {len(e.limites)}/12")
        q = e.esperar_q(3.0)
        if q is None:
            print("No llegan líneas Q (telemetría de los servos).")
            return 1
        if -9999 in q[1]:
            print(f"No responden los servos {[i + 1 for i, p in enumerate(q[1]) if p == -9999]}: revisa la fuente.")
            return 1
        print("Posiciones:", q[1])
        t = time.monotonic()
        e.orden("H 0")
        r = e.esperar_mensajes(r"^A H \d+ ", 12, 5.0, t)
        malos = [m for m in r if " ok" not in m]
        if len(r) < 12 or malos:
            print("No se sostuvieron los 12:", malos or f"solo {len(r)} respuestas")
            return 1
        print("Los 12 sostenidos.")
        time.sleep(0.3)
        base = list(e.esperar_q()[1])
        q_base = cal.a_angulos(base)
        malos = cal.problemas(q_base)
        if malos:
            print("Aviso: la postura actual ya está fuera de algún límite del modelo:", malos)

        with open(ruta, "w", newline="") as f:
            w = csv.writer(f)
            w.writerow(["t", "t_esp"] + [f"obj{i}" for i in range(1, 13)] + [f"pos{i}" for i in range(1, 13)]
                       + [f"carga{i}" for i in range(1, 13)])
            t_ini = time.monotonic()

            # ---------- 1. Onda en las 4 caderas ----------
            if "onda" in fases:
                print(f"\n1. Onda: caderas ±{math.degrees(amp):.1f}° a la vez, {args.ciclos} vaivenes de "
                      f"{args.periodo:.1f} s. Mira que las 4 patas vayan JUNTAS hacia adelante y atrás.")
                caderas = (1, 4, 7, 10)   # índice de la cadera de cada pata en los 12

                def onda(tt):
                    d = amp * math.sin(2 * math.pi * tt / args.periodo)
                    qq = list(q_base)
                    for i in caderas:
                        qq[i] += d          # q1 + d con q2 igual: la rodilla acompaña (mecanismo D)
                    return cal.a_pasos(qq)

                extremos = [onda(args.periodo / 4), onda(3 * args.periodo / 4)]
                fuera = [m for x in extremos for m in cal.problemas(cal.a_angulos(x))]
                if fuera:
                    print("La onda saldría de los límites del modelo; baja --amplitud:", fuera)
                    return 1
                n0 = sum(1 for _ in e.mensajes_desde(0, r"^A T rechazado"))
                t_onda = time.monotonic() - t_ini
                mandar_durante(e, args.ciclos * args.periodo, onda, w, t_ini)
                mandar_durante(e, 0.5, lambda tt: onda(0), w, t_ini)   # quieto en la base, todavía con T
                rech = sum(1 for _ in e.mensajes_desde(0, r"^A T rechazado")) - n0
                informe("onda sin rechazos", rech == 0, f"{rech} avisos de T rechazadas")
                f.flush()
                # seguimiento: objetivo mandado frente a la posición leída (caderas y rodillas)
                errores = []
                with open(ruta) as g:
                    for fila in csv.DictReader(g):
                        if float(fila["t"]) >= t_onda + 0.5:   # sin el arranque
                            for i in (2, 3, 5, 6, 8, 9, 11, 12):
                                errores.append(abs(int(fila[f"obj{i}"]) - int(fila[f"pos{i}"])))
                if errores:
                    medio = sum(errores) / len(errores)
                    informe("seguimiento", max(errores) <= 40,
                            f"error medio {medio:.1f} pasos ({medio * 360 / 4096:.2f}°), máx. {max(errores)} pasos "
                            f"({max(errores) * 360 / 4096:.1f}°); incluye el retardo de un ciclo")

            # ---------- 2. Vigilancia ----------
            if "vigilancia" in fases:
                print("\n2. Vigilancia: dejo de mandar T.")
                ultimo = list(e.esperar_q()[1]) if "onda" not in fases else cal.a_pasos(q_base)
                if "onda" not in fases:   # hace falta una secuencia activa para probar la vigilancia
                    mandar_durante(e, 0.5, lambda tt: ultimo, w, t_ini)
                t_corte = time.monotonic()
                r = e.esperar_mensajes(r"^A VIGILANCIA", 1, 1.5, t_corte)
                demora = (time.monotonic() - t_corte) * 1000
                informe("aviso de vigilancia", bool(r), f"{r[0] if r else 'no llegó'} (a los ~{demora:.0f} ms)")
                muestras = []
                fin = time.monotonic() + 1.0
                while time.monotonic() < fin:
                    qq = e.esperar_q()
                    if qq:
                        muestras.append(qq[1])
                        w.writerow([f"{time.monotonic() - t_ini:.3f}", qq[0], *ultimo, *qq[1], *qq[2]])
                desvio = max(abs(a - b) for m in muestras for a, b in zip(m, ultimo)) if muestras else 999
                informe("quieto sin T", desvio <= 8, f"desvío máx. {desvio} pasos del último objetivo en 1 s")

            # ---------- 3. Salto rechazado ----------
            if "salto" in fases:
                print("\n3. Salto: una T con la cadera DI 300 pasos más allá (tiene que rechazarse).")
                actual = list(e.esperar_q()[1])
                pedido = list(actual)
                pedido[1] += 300 if actual[1] + 300 <= e.limites.get(2, (0, 4095))[1] else -300
                time.sleep(1.1)   # el firmware avisa como mucho 1 vez por segundo
                t = time.monotonic()
                e.objetivos(pedido)
                r = e.esperar_mensajes(r"^A T rechazado", 1, 1.0, t)
                time.sleep(0.5)
                despues = list(e.esperar_q()[1])
                movio = max(abs(a - b) for a, b in zip(actual, despues))
                informe("salto rechazado", bool(r) and "salto" in r[0], r[0] if r else "no llegó el rechazo")
                informe("no se movió", movio <= 8, f"cambio máx. {movio} pasos")

            # ---------- 4. Rampa limitada ----------
            if "rampa" in fases:
                print("\n4. Rampa: pido +150 pasos de golpe en la cadera DI; el firmware lo limita a 600 pasos/s.")
                actual = list(e.esperar_q()[1])
                lejos = list(actual)
                lejos[1] += 150 if actual[1] + 150 <= e.limites.get(2, (0, 4095))[1] else -150
                t_r = time.monotonic()
                mandar_durante(e, 1.0, lambda tt: lejos, w, t_ini)
                mandar_durante(e, 1.0, lambda tt: actual, w, t_ini)
                e.orden("X")
                f.flush()
                # velocidad de la cadera DI medida en el registro
                filas = []
                with open(ruta) as g:
                    for fila in csv.DictReader(g):
                        if float(fila["t"]) >= t_r - t_ini:
                            filas.append((int(fila["t_esp"]), int(fila["pos2"])))
                vel = 0.0
                for (ta, pa), (tb, pb) in zip(filas, filas[1:]):
                    if tb > ta:
                        vel = max(vel, abs(pb - pa) * 1000 / (tb - ta))
                alcanzo = max(abs(p - actual[1]) for _, p in filas) if filas else 0
                informe("rampa limitada", vel <= 800, f"velocidad máx. medida {vel:.0f} pasos/s (límite 600, "
                                                      f"con el redondeo de la lectura)")
                informe("rampa completa", alcanzo >= 140, f"llegó a {alcanzo} de 150 pasos")
                r = e.esperar_mensajes(r"^A X ok", 1, 1.0, t_r)
                informe("orden X", bool(r), r[0] if r else "sin respuesta")

        cargas = []
        with open(ruta) as g:
            for fila in csv.DictReader(g):
                cargas.append(max(abs(int(fila[f"carga{i}"])) for i in range(1, 13)))
        if cargas:
            informe("carga", max(cargas) < 300, f"carga máx. {max(cargas) / 10:.1f} % (parada en 45 %)")
        avisos = e.mensajes_desde(0, r"^A (PARADA|T rechazado|VIGILANCIA|T activo)")
        print("\nMensajes del firmware:", *avisos[-8:], sep="\n  ")
        codigo = 0 if all(ok for _, ok, _ in resultados) else 2
    finally:
        print(f"\nRegistro: {ruta}")
        print("Los servos quedan SOSTENIDOS; suéltalos desde el panel si hace falta.")
        e.cerrar()
        abrir_panel()
    print("\nResumen:", "TODO OK" if codigo == 0 else "HAY FALLAS", f"({sum(ok for _, ok, _ in resultados)}/{len(resultados)})")
    return codigo


if __name__ == "__main__":
    sys.exit(main())
