#!/usr/bin/env python3
"""Sincroniza un video del celular con su registro: en qué segundo del video está t = 0 del registro.

    python informe/sincronia.py videos/celular_2_inclinaciones.MOV registros/nivel_robot_inclinar_....csv 22.1

El tercer argumento es el desfase aproximado (de las horas de inicio). Se busca ±4 s alrededor.

Método: la «energía de movimiento» del video (diferencia entre cuadros consecutivos, después de compensar
el temblor de la cámara con correlación de fase) se correlaciona con la rapidez de las articulaciones del
registro (Σ|dq/dt| de los ángulos mandados). Antes de t = 0 el robot está quieto, así que el comienzo de
la marca (la base baja 1 cm) y de cada tramo fija el desfase al cuadro.
"""
import csv
import subprocess
import sys

import numpy as np

FPS, W, H = 30.0, 480, 270
BORDE = 24


def energia_video(video, desde, dur):
    cmd = ["ffmpeg", "-v", "error", "-ss", f"{desde:.3f}", "-t", f"{dur:.3f}", "-i", video,
           "-vf", f"fps={FPS},scale={W}:{H}", "-pix_fmt", "gray", "-f", "rawvideo", "-"]
    p = subprocess.Popen(cmd, stdout=subprocess.PIPE)
    ventana = np.outer(np.hanning(H), np.hanning(W))
    previo, previo_f, e = None, None, []
    while True:
        b = p.stdout.read(W * H)
        if len(b) < W * H:
            break
        img = np.frombuffer(b, np.uint8).reshape(H, W).astype(np.float32)
        f = np.fft.fft2((img - img.mean()) * ventana)
        if previo is None:
            e.append(0.0)
        else:
            r = f * np.conj(previo_f)
            c = np.fft.ifft2(r / (np.abs(r) + 1e-9)).real
            dy, dx = np.unravel_index(np.argmax(c), c.shape)
            dy = dy - H if dy > H // 2 else dy
            dx = dx - W if dx > W // 2 else dx
            mov = np.roll(previo, (dy, dx), axis=(0, 1))
            d = np.abs(img - mov)[BORDE:-BORDE, BORDE:-BORDE]
            e.append(float(np.mean(d)))
        previo, previo_f = img, f
    t = desde + np.arange(len(e)) / FPS
    return t, np.array(e)


def rapidez_registro(ruta):
    filas = list(csv.DictReader(open(ruta, newline="", encoding="utf-8", errors="replace")))
    t = np.array([float(r["t"]) for r in filas])
    q = np.array([[float(r[f"q{i}"]) for i in range(1, 13)] for r in filas])
    v = np.r_[0, np.sum(np.abs(np.diff(q, axis=0)), axis=1) / np.maximum(np.diff(t), 1e-3)]
    return t, v


def sincronizar(video, registro, aprox, margen=4.0):
    tr, vr = rapidez_registro(registro)
    dur = tr[-1]
    tv, ev = energia_video(video, max(0.0, aprox - margen - 4), dur + 2 * margen + 6)
    # el primer cuadro no tiene diferencia
    ev[0] = ev[1] if len(ev) > 1 else 0
    mejor = None
    for d in np.arange(aprox - margen, aprox + margen, 1 / FPS / 2):
        rel = tv - d                                   # tiempo del registro de cada cuadro
        sel = (rel > -3) & (rel < dur + 1)
        s = np.interp(rel[sel], tr, vr, left=0.0, right=0.0)
        if sel.sum() < 30 or s.std() == 0:
            continue
        c = np.corrcoef(ev[sel], s)[0, 1]
        if mejor is None or c > mejor[0]:
            mejor = (c, d)
    return mejor


if __name__ == "__main__":
    c, d = sincronizar(sys.argv[1], sys.argv[2], float(sys.argv[3]))
    print(f"desfase {d:.3f} s (correlación {c:.3f})")
