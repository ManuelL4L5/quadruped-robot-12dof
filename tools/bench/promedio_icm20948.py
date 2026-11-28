# Promedia la salida del sketch esp32/prueba_icm20948 durante unos segundos.
#
# Uso:  python promedio_icm20948.py COM5 20 chip_arriba
#   COM5         puerto del USB-C marcado COM/UART del ESP32-S3
#   20           segundos que promedia (el sketch imprime 2 líneas por segundo)
#   chip_arriba  etiqueta de la toma; va en el nombre del CSV
#
# Reinicia el ESP32 por RTS para ver de nuevo el WHO_AM_I, y guarda cada
# lectura en banco/salida/icm20948_<etiqueta>_<fecha>.csv.
# El robot tiene que estar quieto durante toda la toma.

import csv
import datetime
import math
import pathlib
import sys
import time

import serial

puerto, segundos, etiqueta = sys.argv[1], float(sys.argv[2]), sys.argv[3]

s = serial.Serial()
s.port, s.baudrate, s.timeout = puerto, 115200, 1
s.dtr = False  # con DTR y RTS en falso, el ESP32 arranca normal
s.rts = False
s.open()
s.rts = True   # EN en bajo: reinicio
time.sleep(0.1)
s.rts = False
s.reset_input_buffer()

filas = []
t_fin = None
t_limite = time.time() + 15  # para el arranque y el WHO_AM_I
while True:
    linea = s.readline().decode("utf-8", "replace").rstrip()
    ahora = time.time()
    if t_fin is None and ahora > t_limite:
        print("No llegaron lecturas en 15 s. Revisa el puerto y el monitor serie del IDE (debe estar cerrado).")
        break
    if t_fin is not None and ahora > t_fin:
        break
    if not linea:
        continue
    partes = linea.split("|")
    if len(partes) == 4:
        try:
            a = [float(x) for x in partes[0].split()]
            g = [float(x) for x in partes[1].split()]
            temp = float(partes[2])
            pulsos = float(partes[3])
        except ValueError:
            print(linea)
            continue
        if len(a) == 4 and len(g) == 3:
            if t_fin is None:
                print(f"Promediando {segundos:.0f} s, no muevas el robot...")
                t_fin = ahora + segundos
            filas.append(a[:3] + g + [temp, pulsos])
            continue
    print(linea)
s.close()

if filas:
    n = len(filas)
    medias = [sum(f[i] for f in filas) / n for i in range(8)]
    desv = [math.sqrt(sum((f[i] - medias[i]) ** 2 for f in filas) / n) for i in range(8)]
    modulo = math.sqrt(sum(m * m for m in medias[:3]))
    print()
    print(f"Toma «{etiqueta}», {n} lecturas")
    print(f"  aceleración [g]:   ax {medias[0]:+.4f}  ay {medias[1]:+.4f}  az {medias[2]:+.4f}   |a| {modulo:.4f}")
    print(f"    desviación:      {desv[0]:.4f}  {desv[1]:.4f}  {desv[2]:.4f}")
    print(f"  giro [grados/s]:   gx {medias[3]:+.3f}  gy {medias[4]:+.3f}  gz {medias[5]:+.3f}")
    print(f"  temperatura {medias[6]:.1f} °C, INT {medias[7]:.0f} pulsos/s")

    salida = pathlib.Path(__file__).parent / "salida"
    salida.mkdir(exist_ok=True)
    fecha = datetime.datetime.now().strftime("%Y-%m-%d_%H%M")
    ruta = salida / f"icm20948_{etiqueta}_{fecha}.csv"
    with open(ruta, "w", newline="", encoding="utf-8") as f:
        w = csv.writer(f, delimiter=";")
        w.writerow(["ax_g", "ay_g", "az_g", "gx_dps", "gy_dps", "gz_dps", "T_C", "int_pulsos_s"])
        w.writerows(filas)
    print(f"  CSV: {ruta}")
