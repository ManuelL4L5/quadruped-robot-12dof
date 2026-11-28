#!/usr/bin/env python3
"""Cifras de las tomas filmadas (para la presentación y el informe), sacadas de los registros.

    python informe/cifras_tomas.py
"""
import csv
import os
import sys

import numpy as np

RAIZ = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
REG = os.path.join(RAIZ, "registros")
sys.path.insert(0, os.path.join(RAIZ, "informe"))
import mesa_inclinada as mi  # noqa: E402


def leer(ruta):
    with open(ruta, newline="", encoding="utf-8") as f:
        return list(csv.DictReader(f))


def num(v):
    try:
        return float(v)
    except (TypeError, ValueError):
        return np.nan


def serie(fs, k):
    return np.array([num(f.get(k)) for f in fs])


def mesetas(fs):
    """Error medio |IMU − objetivo| en el último segundo de cada tramo con objetivo."""
    t = serie(fs, "t")
    tramos = [f["tramo"].strip() for f in fs]
    sal = []
    for nombre in dict.fromkeys(tramos):
        idx = [i for i, n in enumerate(tramos) if n == nombre]
        ult = [i for i in idx if t[i] >= t[idx[-1]] - 1.0]
        oa, oc = serie(fs, "obj_alabeo")[ult], serie(fs, "obj_cabeceo")[ult]
        if np.all(np.isnan(oa)):
            continue
        ea = np.mean(serie(fs, "imu_alabeo")[ult]) - np.nanmean(oa)
        ec = np.mean(serie(fs, "imu_cabeceo")[ult]) - np.nanmean(oc)
        sal.append((nombre, np.nanmean(oa), np.nanmean(oc), ea, ec))
    return sal


def generales(fs, nombre):
    c = serie(fs, "carga_max")
    m = serie(fs, "margen_com_mm")
    ap = np.array([[num(f.get(f"apoyo_{p}")) for p in ("DI", "DD", "TI", "TD")] for f in fs])
    linea = f"  {nombre}: duración {serie(fs, 't')[-1]:.1f} s"
    if not np.all(np.isnan(c)):
        linea += f"; carga máx. {np.nanmax(c):.1f} %"
    if not np.all(np.isnan(m)):
        linea += f"; margen del CoM mín. {np.nanmin(m):.0f} mm"
    if not np.all(np.isnan(ap)):
        linea += f"; pies con carga mín. {int(np.nanmin(np.nansum(ap, axis=1)))}"
    print(linea)


def asentamiento(fs, t_on, tol=0.5, n=10):
    t = serie(fs, "t")
    a, c = serie(fs, "imu_alabeo"), serie(fs, "imu_cabeceo")
    k = np.ones(n) / n
    sa, sc = np.convolve(a, k, "same"), np.convolve(c, k, "same")
    sel = np.flatnonzero(t >= t_on)
    i_on = sel[0]
    pert = (sa[i_on], sc[i_on])
    for i in sel:
        if np.all(np.abs(sa[i:len(t) - n]) < tol) and np.all(np.abs(sc[i:len(t) - n]) < tol):
            return t[i] - t_on, pert
    return np.nan, pert


print("== Toma 2: inclinaciones ±10°")
for nombre, ruta in (("robot", os.path.join(REG, "nivel_robot_inclinar_2026-11-18_230037.csv")),
                     ("Gazebo", os.path.join(REG, "gazebo", "nivel_gazebo_inclinar_2026-11-18_230230.csv"))):
    fs = leer(ruta)
    generales(fs, nombre)
    errs = []
    for tr, oa, oc, ea, ec in mesetas(fs):
        errs += [abs(ea), abs(ec)]
        print(f"     {tr:16s} objetivo ({oa:+5.1f}, {oc:+5.1f})  error alabeo {ea:+.2f}°  cabeceo {ec:+.2f}°")
    print(f"     error máx. en mesetas: {max(errs):.2f}°")

print("== Toma 3: perturbación")
for nombre, ruta in (("robot", os.path.join(REG, "nivel_robot_perturbacion_2026-11-18_230412.csv")),
                     ("Gazebo", os.path.join(REG, "gazebo", "nivel_gazebo_perturbacion_2026-11-18_230456.csv"))):
    fs = leer(ruta)
    generales(fs, nombre)
    ts, (pa, pc) = asentamiento(fs, 4.5)
    print(f"     al encender el control: alabeo {pa:+.2f}°, cabeceo {pc:+.2f}°; queda < 0,5° a los {ts:.1f} s")

print("== Toma 4b: mesa inclinada")
ruta = os.path.join(REG, "nivel_robot_nivelar_2026-11-18_232201.csv")
fs = leer(ruta)
generales(fs, "robot")
t, cuerpo, m = mi.leer(ruta)
ms, cs = mi.suave(m[:, 1]), mi.suave(cuerpo[:, 1])
inc = np.abs(ms) > 2
print(f"     mesa (cabeceo): {ms.min():+.1f}° a {ms.max():+.1f}°; con |mesa| > 2° durante {inc.sum() * 0.02:.1f} s")
print(f"     cuerpo: |error| medio {np.mean(np.abs(cs)):.2f}° en toda la toma, {np.mean(np.abs(cs[inc])):.2f}° con la mesa > 2°")
for lim in (1.0, 2.0):
    print(f"     con la mesa > 2°, el cuerpo está dentro de ±{lim:.0f}° el {100 * np.mean(np.abs(cs[inc]) < lim):.0f} % del tiempo")
print(f"     sin el control, el cuerpo seguiría a la mesa: pico {np.max(np.abs(ms)):.1f}° frente a "
      f"|cuerpo| medio {np.mean(np.abs(cs[inc])):.2f}° → reducción ≈ {np.mean(np.abs(ms[inc])) / np.mean(np.abs(cs[inc])):.1f}×")
