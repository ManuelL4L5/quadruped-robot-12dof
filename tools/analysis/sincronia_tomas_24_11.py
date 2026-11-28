#!/usr/bin/env python3
"""Desfase de cada video del celular del 24-11 respecto de su registro (t = 0 del registro = empieza la marcha o
el trote, después de la marca de sincronía). Usa informe/sincronia.py con una búsqueda amplia, porque no hay
hora de inicio aproximada: prueba todo el video.

    python informe/sincronia_tomas_24_11.py
"""
import os
import subprocess
import sys

AQUI = os.path.dirname(os.path.abspath(__file__))
RAIZ = os.path.dirname(AQUI)
sys.path.insert(0, AQUI)
import sincronia  # noqa: E402

TOMAS = {
    "toma1_trote16_193743": "trote_robot_2026-11-24_193743_BUENA.csv",
    "toma2_trote32_194110": "trote_robot_2026-11-24_194110_BUENA_32medios.csv",
    "toma3_trote32_angulo2_195011": "trote_robot_2026-11-24_195011_BUENA_32medios_otro_angulo.csv",
    "toma4_marcha_194545": "marcha_robot_2026-11-24_194545_BUENA.csv",
    "toma5_atras_203519": "trote_robot_2026-11-24_203519_BUENA_atras.csv",
}


def duracion(ruta):
    r = subprocess.run(["ffprobe", "-v", "error", "-show_entries", "format=duration", "-of", "csv=p=0", ruta],
                       capture_output=True, text=True)
    return float(r.stdout.strip())


if __name__ == "__main__":
    for video, reg in TOMAS.items():
        rv = os.path.join(RAIZ, "videos", "tomas_24-11", video + ".mp4")
        rr = os.path.join(RAIZ, "registros", "tomas_24-11", reg)
        dur_v = duracion(rv)
        dur_r = sincronia.rapidez_registro(rr)[0][-1]
        # el registro entero tiene que caber en el video: el desfase va de 0 a dur_v − dur_r
        hi = max(dur_v - dur_r, 1.0)
        aprox = hi / 2
        c, d = sincronia.sincronizar(rv, rr, aprox, margen=hi / 2 + 1.0)
        print(f"{video}: desfase {d:.3f} s (correlación {c:.3f}); video {dur_v:.1f} s, registro {dur_r:.1f} s")
