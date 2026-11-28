"""Mide el ángulo del borde delantero de la mesa en un video del celular (cuadro a cuadro, sin OpenCV).

    python angulo_mesa_video.py video.MOV salida.csv [fps]

El borde de la mesa es la transición blanco (tablero) → marrón (canto) más fuerte de la mitad inferior de la
imagen. En cada columna se busca esa transición y se ajusta una recta robusta (descartando las columnas
tapadas por el robot, los cables o la mano). Ángulo positivo = el lado derecho de la imagen sube.
"""
import csv
import subprocess
import sys

import numpy as np

FFMPEG = "ffmpeg"
W, H = 640, 360


def recta_robusta(x, y, iters=4, tol=3.0):
    sel = np.ones_like(x, dtype=bool)
    for _ in range(iters):
        if sel.sum() < 20:
            return None
        a, b = np.polyfit(x[sel], y[sel], 1)
        r = np.abs(y - (a * x + b))
        lim = max(tol, 2.5 * np.median(r[sel]))
        sel = r < lim
    return a, b, sel.mean()


def main():
    video, salida = sys.argv[1], sys.argv[2]
    fps = float(sys.argv[3]) if len(sys.argv) > 3 and not sys.argv[3].startswith("-") else 10.0
    cmd = [FFMPEG, "-v", "error", "-i", video, "-vf", f"fps={fps},scale={W}:{H}", "-f", "rawvideo",
           "-pix_fmt", "gray", "-"]
    p = subprocess.Popen(cmd, stdout=subprocess.PIPE)
    filas, i, prev = [], 0, None
    x = np.arange(W, dtype=float)
    while True:
        buf = p.stdout.read(W * H)
        if len(buf) < W * H:
            break
        img = np.frombuffer(buf, np.uint8).reshape(H, W).astype(float)
        zona = img[H // 2:, :]                       # mitad inferior
        g = zona[2:, :] - zona[:-2, :]               # gradiente vertical (negativo: claro arriba, oscuro abajo)
        # cerca del borde anterior si ya hay uno (evita saltar al zócalo o a la sombra)
        if prev is not None and "--seguir" in sys.argv:
            a0, b0 = prev
            yy = (a0 * x + b0 - H // 2).astype(int)
            mask = np.full(g.shape, False)
            for c in range(W):
                lo, hi = max(0, yy[c] - 25), min(g.shape[0], yy[c] + 25)
                mask[lo:hi, c] = True
            g = np.where(mask, g, 0)
        fila_borde = np.argmin(g, axis=0) + 1 + H // 2
        fuerza = -np.min(g, axis=0)
        ok = fuerza > 40
        ajuste = recta_robusta(x[ok], fila_borde[ok].astype(float)) if ok.sum() > 20 else None
        t = i / fps
        if ajuste:
            a, b, frac = ajuste
            prev = (a, b)
            ang = -np.degrees(np.arctan(a))          # la imagen tiene y hacia abajo
            filas.append([round(t, 3), round(ang, 3), round(b + a * W / 2, 1), round(frac, 2)])
        else:
            filas.append([round(t, 3), "", "", 0])
        i += 1
    with open(salida, "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["t_video", "angulo_borde", "y_centro", "frac_inliers"])
        w.writerows(filas)
    angs = [r[1] for r in filas if r[1] != ""]
    print(f"{salida}: {len(filas)} cuadros, ángulo {min(angs):+.1f}..{max(angs):+.1f}°")


if __name__ == "__main__":
    main()
