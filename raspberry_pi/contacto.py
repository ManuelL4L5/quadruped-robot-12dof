#!/usr/bin/env python3
"""Contacto de los 4 pies (DI, DD, TI, TD) con histéresis, para la parada por pérdida de contacto.

Robot real: los mV de los FSR (línea F del firmware) con los umbrales del panel, guardados en
~/ra_cuadrupedo/config/fsr_umbrales.json ({"DI": {"subida": 800, "bajada": 400}, ...}):
    sin contacto -> con contacto   cuando supera «subida»
    con contacto -> sin contacto   cuando baja de «bajada» durante `confirmar` muestras seguidas
Se pierde el contacto al cruzar «bajada», sin esperar a que el FSR llegue a 0: algunos pies tardan
~1 s en volver a 0 (18-11).

Gazebo: el Bool de /pies/<pata>/contacto (contacto_pies.py), con la misma confirmación.

    python3 contacto.py     # prueba con datos sintéticos
"""
import json
import os

PIES = ("DI", "DD", "TI", "TD")
RUTA_UMBRALES = os.path.expanduser("~/ra_cuadrupedo/config/fsr_umbrales.json")
UMBRALES_INICIALES = {p: {"subida": 800, "bajada": 400} for p in PIES}   # los del panel


def leer_umbrales():
    """(umbrales, de_donde): los guardados con el panel, o los iniciales si no hay archivo."""
    try:
        with open(RUTA_UMBRALES, encoding="utf-8") as f:
            u = json.load(f)
        return {p: {"subida": int(u[p]["subida"]), "bajada": int(u[p]["bajada"])} for p in PIES}, RUTA_UMBRALES
    except (OSError, ValueError, KeyError):
        return json.loads(json.dumps(UMBRALES_INICIALES)), "valores iniciales del panel (no hay archivo guardado)"


class Contacto:
    def __init__(self, umbrales=None, confirmar=3):
        self.umbrales = umbrales or leer_umbrales()[0]
        self.confirmar = confirmar          # muestras seguidas bajo «bajada» (3 a 50 Hz = 60 ms)
        self.estado = [None] * 4
        self.cuenta = [0] * 4

    def con_mv(self, mv):
        """Actualiza con los 4 mV de los FSR y devuelve los 4 estados (True = apoyado)."""
        for i, p in enumerate(PIES):
            u = self.umbrales[p]
            if self.estado[i] is None:
                self.estado[i] = mv[i] > u["bajada"]
            elif self.estado[i]:
                self.cuenta[i] = self.cuenta[i] + 1 if mv[i] < u["bajada"] else 0
                if self.cuenta[i] >= self.confirmar:
                    self.estado[i], self.cuenta[i] = False, 0
            elif mv[i] > u["subida"]:
                self.estado[i] = True
        return list(self.estado)

    def con_bool(self, toca):
        """Lo mismo con un sí/no por pie (Gazebo)."""
        return self.con_mv([2 * self.umbrales[p]["subida"] if t else 0 for p, t in zip(PIES, toca)])


if __name__ == "__main__":
    c = Contacto({p: {"subida": 800, "bajada": 400} for p in PIES})
    serie = [[2000, 2000, 2000, 2000]] * 3 + [[2000, 350, 2000, 2000]] * 2 + [[2000, 2000, 2000, 2000]] \
        + [[2000, 300, 2000, 2000]] * 4 + [[2000, 600, 2000, 2000]] * 2 + [[2000, 900, 2000, 2000]]
    for k, mv in enumerate(serie):
        print(k, mv, c.con_mv(mv))
    print("Esperado: DD ignora las 2 muestras bajas (3-4), pasa a False en la 8 (3 seguidas < 400), "
          "sigue False con 600 y vuelve a True con 900.")
