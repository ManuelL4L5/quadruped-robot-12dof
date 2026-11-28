#!/usr/bin/env python3
"""ESP32 simulado en un puerto virtual (pty), con el protocolo del firmware cuadrupedo v0.4.

Sirve para probar los programas de la Pi (prueba_continuo.py, el controlador) sin el robot:

    python3 simulador_esp32.py            # imprime el puerto, p. ej. /dev/pts/5
    python3 ../pi/prueba_continuo.py --puerto /dev/pts/5 --sin-panel

Imita: ?, E (líneas L), H, R, X, T (vigilancia, límite de 600 pasos/s, rechazo de saltos > 200),
G/P rechazadas con T activas, y la telemetría F, I y Q a 50 Hz. Cada servo va hacia su objetivo a la
velocidad pedida (sin aceleración ni carga real). NO prueba el firmware: solo el lado de la Pi.
"""
import math
import os
import pty
import select
import sys
import time
import tty

VEL_MAX, SALTO_MAX, VIGILANCIA = 600, 200, 0.2
LIM = {i: (600, 3500) for i in range(1, 13)}

maestro, esclavo = pty.openpty()
tty.setraw(esclavo)
print(os.ttyname(esclavo), flush=True)

pos = [2048.0] * 13
for i, p in zip(range(1, 13), [2048, 1593, 2059, 2048, 2503, 2037, 2048, 1593, 2059, 2048, 2503, 2037]):
    pos[i] = float(p)
obj = [None] * 13
vel = [0.0] * 13
sost = [False] * 13
continuo, parada, t_ult_t, t_aviso, n_t, n_rech = False, False, 0.0, 0.0, 0, 0
t0 = time.monotonic()


def ms():
    return int((time.monotonic() - t0) * 1000)


def sale(texto):
    os.write(maestro, (texto + "\n").encode())


def aviso(motivo):
    global t_aviso, n_rech
    n_rech += 1
    if time.monotonic() - t_aviso >= 1.0:
        t_aviso = time.monotonic()
        sale(f"A T rechazado ({n_rech} en total): {motivo}")


def orden(l):
    global continuo, parada, t_ult_t, n_t
    p = l.split()
    if not p:
        return
    c = p[0]
    if c == "?":
        sale(f"A ? cuadrupedo v0.4 (simulado) | sostenidos {sum(sost[1:])}/12 | continuo {'sí' if continuo else 'no'}")
    elif c == "E":
        sale(f"B {ms()} DEL 1 2 3 4 5 6")
        sale(f"B {ms()} TRAS 7 8 9 10 11 12")
        for i in range(1, 13):
            sale(f"L {i} {LIM[i][0]} {LIM[i][1]}")
    elif c in ("H", "R") and len(p) == 2:
        a = int(p[1])
        for i in (range(1, 13) if a == 0 else [a]):
            if c == "H":
                sost[i], obj[i], vel[i] = True, round(pos[i]), 0
                sale(f"A H {i} ok: sostenido en {round(pos[i])}")
            else:
                sost[i] = False
                sale(f"A R {i} ok: suelto")
        if c == "H" and a == 0 and parada:
            parada = False
            sale("A H 0: rearmado después de la PARADA")
        if c == "R" and continuo:
            continuo = False
            sale("A R: objetivos continuos terminados: se quedan en el último objetivo")
    elif c == "X":
        if continuo:
            continuo = False
            sale(f"A X ok: se quedan en el último objetivo ({n_t} T aceptadas)")
        else:
            sale("A X ok: no había objetivos continuos")
    elif c in ("G", "D", "P") and continuo:
        sale(f"A {c} rechazado: hay objetivos continuos activos")
    elif c == "T":
        if len(p) != 13:
            return aviso("hacen falta 12 posiciones")
        ped = [None] + [int(x) for x in p[1:]]
        if parada:
            return aviso("hubo una PARADA; manda «H 0» para rearmar")
        for i in range(1, 13):
            if not sost[i]:
                return aviso(f"el servo {i} no está sostenido")
            if not LIM[i][0] <= ped[i] <= LIM[i][1]:
                return aviso(f"servo {i} a {ped[i]}, fuera de sus límites")
            if abs(ped[i] - obj[i]) > SALTO_MAX:
                return aviso(f"servo {i}: salto de {ped[i] - obj[i]} pasos (máximo {SALTO_MAX})")
        ahora = time.monotonic()
        dt = min(max((ahora - t_ult_t) if continuo else 0.02, 0.005), 0.04)
        paso = max(1, int(VEL_MAX * dt))
        for i in range(1, 13):
            d = max(-paso, min(paso, ped[i] - obj[i]))
            obj[i] += d
            vel[i] = min(800, max(10, abs(d) * 1.25 / dt))
        if not continuo:
            sale("A T activo: objetivos continuos (vigilancia 200 ms)")
        continuo, t_ult_t, n_t = True, ahora, n_t + 1
    else:
        sale(f"A orden no reconocida: {l}")


sale("M cuadrupedo v0.4 (simulado)")
resto, t_ciclo = b"", time.monotonic()
while True:
    listo, _, _ = select.select([maestro], [], [], 0.002)
    if listo:
        try:
            datos = os.read(maestro, 4096)
        except OSError:
            datos = b""
        resto += datos
        *lineas, resto = resto.split(b"\n")
        for l in lineas:
            orden(l.decode(errors="replace").strip())
    ahora = time.monotonic()
    if continuo and ahora - t_ult_t > VIGILANCIA:
        continuo = False
        sale(f"A VIGILANCIA: {int((ahora - t_ult_t) * 1000)} ms sin objetivos: se quedan en el último objetivo")
    if ahora - t_ciclo >= 0.02:
        dt, t_ciclo = ahora - t_ciclo, ahora
        for i in range(1, 13):
            if sost[i] and obj[i] is not None:
                d = obj[i] - pos[i]
                v = vel[i] if vel[i] > 0 else 300
                pos[i] += max(-v * dt, min(v * dt, d))
        sale(f"F {ms()} 0 0 0 0")
        sale(f"I {ms()} 0.0100 -0.0200 0.9990 0.10 -0.20 0.05 30.0")
        cargas = [round(20 * math.copysign(1, (obj[i] or pos[i]) - pos[i])) if sost[i] else 0 for i in range(1, 13)]
        sale(f"Q {ms()} " + " ".join(str(round(pos[i])) for i in range(1, 13)) + " " + " ".join(map(str, cargas)))
