#!/usr/bin/env python3
"""Muestra lo que imprime el ESP32-S3 por su USB nativo, sin reiniciarlo.

Uso, en la Pi:
    python3 leer_esp32.py [segundos]

Abre el puerto con DTR y RTS como los deja el kernel al abrir, así que no toca el
reinicio del USB nativo y el sketch sigue corriendo. Para reiniciarlo, usar
reiniciar_esp32.py (el 17-11 se vio que los reinicios por DTR/RTS no son fiables
con el ESP32 en su plaquita).
"""
import sys

import serial

segundos = float(sys.argv[1]) if len(sys.argv) > 1 else 8

import glob

s = serial.Serial()
# El ESP32 por su identificador fijo (tras un RST con el puerto abierto puede volver como ttyACM1).
s.port = (sorted(glob.glob("/dev/serial/by-id/*Espressif*")) or ["/dev/ttyACM0"])[0]
s.baudrate = 115200
s.timeout = 0.2
s.dtr = True
s.rts = True
s.open()

import time

fin = time.time() + segundos
try:
    while time.time() < fin:
        datos = s.read(4096)
        if datos:
            sys.stdout.write(datos.decode("utf-8", "replace"))
            sys.stdout.flush()
except BrokenPipeError:
    pass
s.close()
