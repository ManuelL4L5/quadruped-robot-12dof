#!/usr/bin/env python3
"""Reinicia el ESP32-S3 del robot hasta que arranque el sketch (y no el modo de descarga).

Uso, en la Pi:
    python3 reiniciar_esp32.py

Por qué (17-11): montado en su plaquita, el ESP32 arranca a veces en modo de descarga después
de un reinicio que no sea el botón RST: el registro de arranque marca GPIO0 bajo (boot:0x23 o
0x03), aunque GPIO0 lee alto con el chip andando. Pasa con el RTS del USB nativo y con el
watchdog, y en las pruebas fue al azar: unas veces arranca el sketch y otras no. Suelto, fuera
de la plaquita, arrancaba bien. Se sospecha de algo en la plaquita que deja GPIO0 en el límite
al reiniciar (por verificar con el multímetro).

Mientras tanto, este script: lleva el chip al cargador de la ROM si hace falta, lo reinicia con
el watchdog del RTC (pulso largo, como el watchdog_reset del esptool oficial), espera a que el
USB vuelva y mira si el cargador sigue respondiendo. Si responde, reintenta (hasta 8 veces).
Usa esptool como biblioteca (el 4.7 de apt) y escribe el watchdog en una sola conexión: cada
conexión nueva de esptool lo desactiva.
"""
import os
import sys
import time

from esptool.cmds import detect_chip

PUERTO = os.environ.get("PUERTO", "/dev/ttyACM0")
WDTCONFIG0, WDTCONFIG1, WDTWPROTECT, CLAVE = 0x60008098, 0x6000809C, 0x600080B0, 0x50D83AA1
ANCHO = 255  # duración del reinicio, en ciclos del reloj lento (el máximo)
INTENTOS = 8


def silencio():
    """Calla la salida de esptool (imprime 'Connecting...' y similares)."""
    sys.stdout.flush()
    viejo = os.dup(1)
    nulo = os.open(os.devnull, os.O_WRONLY)
    os.dup2(nulo, 1)
    return viejo, nulo


def restaurar(estado):
    sys.stdout.flush()
    os.dup2(estado[0], 1)
    os.close(estado[0])
    os.close(estado[1])


def esperar_puerto():
    t0 = time.time()
    while not os.path.exists(PUERTO) and time.time() - t0 < 8:
        time.sleep(0.2)
    time.sleep(1.5)  # que termine de enumerar antes de abrirlo


def en_rom():
    """Devuelve la conexión con el cargador de la ROM, o None si no responde (sketch corriendo)."""
    for _ in range(3):
        s = silencio()
        try:
            return detect_chip(port=PUERTO, baud=115200, connect_mode="no_reset", connect_attempts=1)
        except Exception as e:
            if "Input/output error" in str(e) or "could not open" in str(e).lower():
                time.sleep(1.0)  # el puerto todavía se está reconectando
                continue
            return None
        finally:
            restaurar(s)
    return None


def reiniciar_wdt(esp):
    esp.write_reg(WDTWPROTECT, CLAVE)
    esp.write_reg(WDTCONFIG1, 2000)
    try:
        esp.write_reg(WDTCONFIG0, (1 << 31) | (5 << 28) | (1 << 8) | ANCHO)
        esp.write_reg(WDTWPROTECT, 0)
    except Exception:
        pass  # el chip puede reiniciarse antes de contestar
    try:
        esp._port.close()
    except Exception:
        pass


esp = en_rom()
if esp is None:  # corre un sketch: pasarlo al cargador por el USB
    s = silencio()
    try:
        esp = detect_chip(port=PUERTO, baud=115200, connect_mode="default_reset", connect_attempts=3)
    except Exception:
        esp = None  # visto el 17-11: este reinicio a veces reconecta el USB y deja el sketch corriendo
    finally:
        restaurar(s)
    if esp is None:
        esperar_puerto()
        esp = en_rom()
        if esp is None:
            print("ESP32 reiniciado: el sketch arrancó (al pasar por el USB).")
            sys.exit(0)
for i in range(1, INTENTOS + 1):
    reiniciar_wdt(esp)
    esperar_puerto()
    esp = en_rom()
    if esp is None:
        print(f"ESP32 reiniciado: el sketch arrancó (intento {i}).")
        sys.exit(0)
    print(f"Intento {i}: arrancó en modo de descarga; reintento.")
print(f"Sigue en modo de descarga tras {INTENTOS} intentos: aprieta el botón RST del ESP32.")
sys.exit(1)
