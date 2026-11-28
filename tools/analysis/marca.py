#!/usr/bin/env python3
"""Afina la sincronía de un video del celular con la MARCA del registro (la base baja 1 cm y vuelve en 1 s).

    python informe/marca.py VIDEO REGISTRO DESFASE_APROX "x0,y0,x1,y1" "x0,y0,x1,y1"

Las dos cajas (en píxeles del video 1920×1080) son el cuerpo del robot y una referencia quieta (la fuente,
el borde de la mesa). En cada cuadro (60 por segundo) se mide el desplazamiento vertical de las dos cajas
con correlación de fase; la resta quita el temblor de la cámara y deja el movimiento del cuerpo. Eso se
correlaciona con la altura de la base del registro (cinemática directa de los ángulos medidos) en
[−1,5 s, 2,5 s] y da el desfase con ~1/60 s.
"""
import csv
import os
import subprocess
import sys

import numpy as np

RAIZ = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(RAIZ, "pi"))
import cinematica as cin  # noqa: E402

W, H, FPS = 1920, 1080, 60.0


def altura_registro(ruta):
    filas = list(csv.DictReader(open(ruta, newline="", encoding="utf-8", errors="replace")))
    clave = "qm" if filas[0].get("qm1") not in (None, "") else "q"
    t = np.array([float(r["t"]) for r in filas])
    h = np.array([-np.mean(np.array(cin.pies([float(r[f"{clave}{i}"]) for i in range(1, 13)]))[:, 2]) for r in filas])
    return t, h


def desplazamiento(a, b):
    """Desplazamiento (dy, dx) de b respecto de a, con interpolación parabólica."""
    fa, fb = np.fft.fft2(a - a.mean()), np.fft.fft2(b - b.mean())
    r = fb * np.conj(fa)
    c = np.fft.ifft2(r / (np.abs(r) + 1e-9)).real
    iy, ix = np.unravel_index(np.argmax(c), c.shape)

    def fino(i, eje):
        n = c.shape[eje]
        m1 = c[(iy - 1) % n, ix] if eje == 0 else c[iy, (ix - 1) % n]
        p1 = c[(iy + 1) % n, ix] if eje == 0 else c[iy, (ix + 1) % n]
        c0 = c[iy, ix]
        den = m1 - 2 * c0 + p1
        d = i + (0.5 * (m1 - p1) / den if den != 0 else 0)
        return d - n if d > n / 2 else d
    return fino(iy, 0), fino(ix, 1)


def medir(video, desde, dur, caja_cuerpo, caja_ref):
    cmd = ["ffmpeg", "-v", "error", "-ss", f"{desde:.3f}", "-t", f"{dur:.3f}", "-i", video,
           "-vf", f"fps={FPS}", "-pix_fmt", "gray", "-f", "rawvideo", "-"]
    p = subprocess.Popen(cmd, stdout=subprocess.PIPE)
    ref0 = cue0 = None
    vent = {}
    sal = []
    while True:
        b = p.stdout.read(W * H)
        if len(b) < W * H:
            break
        img = np.frombuffer(b, np.uint8).reshape(H, W).astype(np.float32)
        partes = []
        for k, (x0, y0, x1, y1) in (("c", caja_cuerpo), ("r", caja_ref)):
            sub = img[y0:y1, x0:x1]
            if k not in vent:
                vent[k] = np.outer(np.hanning(sub.shape[0]), np.hanning(sub.shape[1]))
            partes.append(sub * vent[k])
        if cue0 is None:
            cue0, ref0 = partes
        dyc, _ = desplazamiento(cue0, partes[0])
        dyr, _ = desplazamiento(ref0, partes[1])
        sal.append(dyc - dyr)
    t = desde + np.arange(len(sal)) / FPS
    return t, np.array(sal)


def afinar(video, registro, aprox, caja_cuerpo, caja_ref, margen=1.0):
    tr, h = altura_registro(registro)
    tv, d = medir(video, aprox - margen - 1.5, 2 * margen + 4.5, caja_cuerpo, caja_ref)
    mejor = None
    for off in np.arange(aprox - margen, aprox + margen, 1 / 120):
        rel = tv - off
        sel = (rel > -1.5) & (rel < 2.5)
        hh = np.interp(rel[sel], tr, h, left=h[0])
        c = np.corrcoef(d[sel], -hh)[0, 1]          # la base baja → el cuerpo baja en la imagen (y crece)
        if mejor is None or c > mejor[0]:
            mejor = (c, off)
    c, off = mejor
    # escala: píxeles por metro de la caída (para comprobar que es la marca y no otra cosa)
    rel = tv - off
    sel = (rel > -1.5) & (rel < 2.5)
    k = np.polyfit(-np.interp(rel[sel], tr, h, left=h[0]), d[sel], 1)[0]
    return off, c, k, (tv, d, tr, h)


if __name__ == "__main__":
    caja = lambda s: tuple(int(v) for v in s.split(","))   # noqa: E731
    off, c, k, _ = afinar(sys.argv[1], sys.argv[2], float(sys.argv[3]), caja(sys.argv[4]), caja(sys.argv[5]))
    print(f"desfase {off:.3f} s (correlación {c:.3f}; {k / 100:.1f} px por cm de bajada)")
