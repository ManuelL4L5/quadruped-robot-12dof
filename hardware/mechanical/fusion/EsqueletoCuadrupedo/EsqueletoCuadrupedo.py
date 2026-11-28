# -*- coding: utf-8 -*-
"""Esqueleto parametrico del cuadrupedo para Fusion 360.

Crea el componente "Esqueleto" con:
  - parametros de usuario (Modificar > Cambiar parametros) con todas las cotas;
  - bocetos: planta, frente de cada lado, plano sagital de cada pata (pose de pie, extremos de la
    zancada, cajas de los servos ST3215 y discos), plano de cada rodilla;
  - ejes de construccion de las 12 articulaciones (abduccion, cadera, rodilla de cada pata).

Si cambias un parametro, vuelve a ejecutar el script: borra el esqueleto anterior y lo rehace.
Convenciones del robot: X adelante, Y izquierda, Z arriba. El script detecta si tu Fusion trabaja
con Y arriba o Z arriba y adapta las coordenadas (o fuerza Z_ARRIBA = True/False).
"""
import math
import traceback

import adsk.core
import adsk.fusion

Z_ARRIBA = None          # None: automatico segun las preferencias de Fusion; True/False para forzar
POSE_MODELADO = 'recta'  # 'recta': pata estirada hacia abajo (articulaciones a cero), la pose de pie queda como
                         #          referencia de construccion. Es la pose para modelar y exportar el URDF.
                         # 'de_pie': la pata dibujada en la pose de pie (muslo inclinado)

# nombre, valor (mm, o una expresion de Fusion como texto), comentario. Pata de 90/95 desde el 2026-10-09 (antes 80/85).
PARAMETROS = [
    ('L1_muslo', 90.0, 'muslo: eje de cadera a eje de rodilla'),
    ('L2_tibia', 95.0, 'tibia: eje de rodilla a centro del pie'),
    ('h_cadera', '0.78 * (L1_muslo + L2_tibia)', 'altura del eje de cadera sobre el centro del pie, de pie (78 % de L1+L2)'),
    ('r_pie', 13.0, 'radio de la cupula de TPU del pie'),
    ('zancada', 112.0, 'recorrido del pie en apoyo, centrado bajo la cadera (100 con 80/85, escalado x(L1+L2)/165)'),
    ('D_x', 200.0, 'distancia entre ejes de cadera delanteros y traseros'),
    ('w_r', 45.0, 'medio ancho del cuerpo en los ejes de abduccion'),
    ('w_l', 40.0, 'desplazamiento lateral del plano de la pata respecto al eje de abduccion'),
    ('d_z', 30.0, 'eje de cadera por debajo del eje de abduccion'),
    ('servo_L', 45.22, 'ST3215: largo de la carcasa'),
    ('servo_W', 24.72, 'ST3215: ancho de la carcasa'),
    ('servo_H', 35.0, 'ST3215: alto de la carcasa (direccion del eje)'),
    ('servo_eje', 10.11, 'ST3215: eje de salida medido desde el extremo de salida'),
    ('servo_conector', 6.0, 'espacio tras el servo para el conector del cable'),
    ('hub_D', 19.2, 'ST3215: diametro de los discos'),
    ('hub_mas', 20.3, 'ST3215: cara del disco motriz desde el plano medio'),
    ('hub_menos', 16.95, 'ST3215: cara del disco pasivo desde el plano medio'),
]

PATAS = [  # nombre, signo x (adelante), signo y (izquierda)
    ('DI', +1, +1), ('DD', +1, -1), ('TI', -1, +1), ('TD', -1, -1),
]


def run(context):
    ui = None
    try:
        app = adsk.core.Application.get()
        ui = app.userInterface
        design = adsk.fusion.Design.cast(app.activeProduct)
        if design is None:
            ui.messageBox('Abre un diseño de Fusion (espacio de trabajo Design) y vuelve a ejecutar.')
            return

        # ----- orientacion: robot (X adelante, Y izquierda, Z arriba) -> Fusion
        z_arriba = Z_ARRIBA
        if z_arriba is None:
            pref = app.preferences.generalPreferences.defaultModelingOrientation
            z_arriba = (pref == adsk.core.DefaultModelingOrientations.ZUpModelingOrientation)

        def P3(x, y, z):
            """Punto del robot en mm -> Point3D de Fusion (cm)."""
            if z_arriba:
                return adsk.core.Point3D.create(x / 10.0, y / 10.0, z / 10.0)
            return adsk.core.Point3D.create(x / 10.0, z / 10.0, -y / 10.0)

        # ----- parametros de usuario (se crean si no existen; si existen se respeta su valor)
        up = design.userParameters
        V = {}
        for nombre, valor, comentario in PARAMETROS:
            p = up.itemByName(nombre)
            if p is None:
                expr = valor if isinstance(valor, str) else '%g mm' % valor
                p = up.add(nombre, adsk.core.ValueInput.createByString(expr), 'mm', comentario)
            V[nombre] = p.value * 10.0           # Fusion guarda longitudes en cm
        L1, L2, h = V['L1_muslo'], V['L2_tibia'], V['h_cadera']
        if h >= L1 + L2 or h <= abs(L1 - L2):
            ui.messageBox('h_cadera debe estar entre |L1 - L2| y L1 + L2.')
            return

        # ----- componente nuevo (borra el anterior)
        root = design.rootComponent
        for occ in list(root.occurrences):
            if occ.component.name == 'Esqueleto':
                occ.deleteMe()
        occ = root.occurrences.addNewComponent(adsk.core.Matrix3D.create())
        comp = occ.component
        comp.name = 'Esqueleto'

        # ----- planos base segun la orientacion
        if z_arriba:
            plano_planta, plano_frente, plano_sagital = comp.xYConstructionPlane, comp.yZConstructionPlane, comp.xZConstructionPlane
            eje_planta, eje_frente, eje_sagital = 2, 0, 1      # indice de la coordenada normal (Fusion)
        else:
            plano_planta, plano_frente, plano_sagital = comp.xZConstructionPlane, comp.yZConstructionPlane, comp.xYConstructionPlane
            eje_planta, eje_frente, eje_sagital = 1, 0, 2

        def plano_offset(base, indice, coord_mm, nombre):
            """Plano paralelo a 'base' cuya coordenada normal (Fusion, cm) es coord_mm/10. Se prueba el
            signo del desplazamiento porque la normal del plano base puede apuntar a cualquiera de los dos lados."""
            objetivo = coord_mm / 10.0
            if abs(objetivo) < 1e-9:
                return base
            for signo in (1.0, -1.0):
                inp = comp.constructionPlanes.createInput()
                inp.setByOffset(base, adsk.core.ValueInput.createByReal(signo * objetivo))
                pl = comp.constructionPlanes.add(inp)
                o = pl.geometry.origin
                if abs((o.x, o.y, o.z)[indice] - objetivo) < 1e-6:
                    pl.name = nombre
                    return pl
                pl.deleteMe()
            raise RuntimeError('No pude crear el plano ' + nombre)

        def boceto(plano, nombre):
            sk = comp.sketches.add(plano)
            sk.name = nombre
            return sk

        def pt(sk, x, y, z):
            return sk.modelToSketchSpace(P3(x, y, z))

        def linea(sk, a, b, construccion=False):
            ln = sk.sketchCurves.sketchLines.addByTwoPoints(pt(sk, *a), pt(sk, *b))
            ln.isConstruction = construccion
            return ln

        def circulo(sk, c, r_mm, construccion=False):
            ci = sk.sketchCurves.sketchCircles.addByCenterRadius(pt(sk, *c), r_mm / 10.0)
            ci.isConstruction = construccion
            return ci

        def punto(sk, p):
            return sk.sketchPoints.add(pt(sk, *p))

        def poligono(sk, puntos, construccion=False):
            for i in range(len(puntos)):
                linea(sk, puntos[i], puntos[(i + 1) % len(puntos)], construccion)

        def eje(nombre, p1, p2):
            inp = comp.constructionAxes.createInput()
            inp.setByTwoPoints(p1, p2)
            ax = comp.constructionAxes.add(inp)
            ax.name = nombre

        # ----- cinematica de la pose de pie (rodilla hacia atras)
        def ik(x, z):
            c2 = (x * x + z * z - L1 * L1 - L2 * L2) / (2 * L1 * L2)
            q2 = math.acos(max(-1.0, min(1.0, c2)))
            q1 = math.atan2(x, -z) - math.atan2(L2 * math.sin(q2), L1 + L2 * math.cos(q2))
            xk, zk = L1 * math.sin(q1), -L1 * math.cos(q1)
            return (xk, zk), (x, z)

        S, r_pie = V['zancada'], V['r_pie']
        sL, sW, sH, se, sc = V['servo_L'], V['servo_W'], V['servo_H'], V['servo_eje'], V['servo_conector']
        hD, hm, hp = V['hub_D'], V['hub_mas'], V['hub_menos']
        Dx, wr, wl, dz = V['D_x'], V['w_r'], V['w_l'], V['d_z']
        z_suelo = -dz - h - r_pie
        (xk0, zk0), _ = ik(0.0, -h)
        recta = (POSE_MODELADO == 'recta')

        # ================= planta (z = 0, nivel de los ejes de abduccion)
        sk = boceto(plano_planta, 'Planta (z = ejes de abducción)')
        poligono(sk, [(-Dx / 2 - 25, -wr - 12, 0), (Dx / 2 + 25, -wr - 12, 0), (Dx / 2 + 25, wr + 12, 0), (-Dx / 2 - 25, wr + 12, 0)], True)
        linea(sk, (-Dx / 2 - 40, 0, 0), (Dx / 2 + 40, 0, 0), True)      # eje longitudinal
        puntos_roll = {}
        for nombre, sx, sy in PATAS:
            xh, yr, yp = sx * Dx / 2, sy * wr, sy * (wr + wl)
            # servo de abduccion: eje a lo largo de X, tumbado, cuerpo hacia el centro (en Y), salida hacia fuera
            poligono(sk, [(xh - sH / 2, yr + sy * se, 0), (xh + sH / 2, yr + sy * se, 0),
                          (xh + sH / 2, yr - sy * (sL - se), 0), (xh - sH / 2, yr - sy * (sL - se), 0)])
            linea(sk, (xh - sH / 2, yr - sy * (sL - se + sc), 0), (xh + sH / 2, yr - sy * (sL - se + sc), 0), True)  # conector
            # discos del servo de abduccion: motriz hacia fuera del cuerpo (adelante en las delanteras, atras en las traseras)
            p_mot = punto(sk, (xh + sx * hm, yr, 0))
            p_pas = punto(sk, (xh - sx * hp, yr, 0))
            puntos_roll[nombre] = (p_mot, p_pas)
            punto(sk, (xh, yr, 0))
            linea(sk, (xh, yr, 0), (xh, yp, 0), True)                    # horquilla de cadera (proyeccion)
            punto(sk, (xh, yp, 0))
            circulo(sk, (xh, yp, 0), r_pie, True)                         # pie de pie
            linea(sk, (xh - S / 2, yp, 0), (xh + S / 2, yp, 0), True)     # zancada
            circulo(sk, (xh - S / 2, yp, 0), r_pie, True)
            circulo(sk, (xh + S / 2, yp, 0), r_pie, True)
        for nombre, sx, sy in PATAS:
            eje(nombre + ' eje abducción', *puntos_roll[nombre])

        # ================= frente de cada lado (x = +-D_x/2)
        puntos_pitch = {}
        for sx, etiqueta in ((+1, 'delantero'), (-1, 'trasero')):
            xh = sx * Dx / 2
            pl = plano_offset(plano_frente, eje_frente, xh, 'Plano frente ' + etiqueta)
            sk = boceto(pl, 'Frente %s (x = %g)' % (etiqueta, xh))
            linea(sk, (xh, -wr - wl - 40, z_suelo), (xh, wr + wl + 40, z_suelo), True)   # suelo
            linea(sk, (xh, 0, 40), (xh, 0, z_suelo), True)                                  # eje de simetria
            for nombre, sx2, sy in PATAS:
                if sx2 != sx:
                    continue
                yr, yp = sy * wr, sy * (wr + wl)
                punto(sk, (xh, yr, 0))
                # servo de abduccion visto de frente: tumbado (ancho W en vertical), cuerpo hacia el centro
                poligono(sk, [(xh, yr + sy * se, -sW / 2), (xh, yr - sy * (sL - se), -sW / 2),
                              (xh, yr - sy * (sL - se), sW / 2), (xh, yr + sy * se, sW / 2)], True)
                linea(sk, (xh, yr, 0), (xh, yp, -dz), True)                                # horquilla
                # servo de cadera: eje a lo largo de Y, cuerpo hacia arriba
                poligono(sk, [(xh, yp - sH / 2, -dz - se), (xh, yp + sH / 2, -dz - se),
                              (xh, yp + sH / 2, -dz + sL - se), (xh, yp - sH / 2, -dz + sL - se)])
                linea(sk, (xh, yp - sH / 2, -dz + sL - se + sc), (xh, yp + sH / 2, -dz + sL - se + sc), True)
                p_mot = punto(sk, (xh, yp + sy * hm, -dz))                                  # disco motriz hacia fuera
                p_pas = punto(sk, (xh, yp - sy * hp, -dz))
                puntos_pitch[nombre] = (p_mot, p_pas)
                punto(sk, (xh, yp, -dz))
                if recta:
                    linea(sk, (xh, yp, -dz), (xh, yp, -dz - L1 - L2), True)                  # pata recta
                    punto(sk, (xh, yp, -dz - L1))                                            # rodilla (pata recta)
                    circulo(sk, (xh, yp, -dz - L1 - L2), r_pie, True)
                else:
                    linea(sk, (xh, yp, -dz), (xh, yp, -dz - h), True)                        # pata de pie (proyeccion)
                circulo(sk, (xh, yp, -dz - h), r_pie, True)                                  # pie en la pose de pie
        for nombre, sx, sy in PATAS:
            eje(nombre + ' eje cadera', *puntos_pitch[nombre])

        # ================= plano sagital de cada pata (y = +-(w_r + w_l))
        for nombre, sx, sy in PATAS:
            xh, yp = sx * Dx / 2, sy * (wr + wl)
            pl = plano_offset(plano_sagital, eje_sagital, (yp if z_arriba else -yp), 'Plano sagital ' + nombre)
            sk = boceto(pl, 'Sagital %s (y = %g)' % (nombre, yp))
            cad = (xh, yp, -dz)
            rod_pie = (xh + xk0, yp, -dz + zk0)
            pie_pie = (xh, yp, -dz - h)
            if recta:
                rod = (xh, yp, -dz - L1)
                pie = (xh, yp, -dz - L1 - L2)
                # la pose de pie queda como referencia (construccion)
                linea(sk, cad, rod_pie, True)
                linea(sk, rod_pie, pie_pie, True)
                circulo(sk, rod_pie, hD / 2, True)
                circulo(sk, pie_pie, r_pie, True)
            else:
                rod, pie = rod_pie, pie_pie
            punto(sk, (xh, yp, 0))                                                          # eje de abduccion (fuera del plano)
            linea(sk, (xh, yp, 0), cad, True)
            linea(sk, (xh - S / 2 - 30, yp, z_suelo), (xh + S / 2 + 30, yp, z_suelo), True)  # suelo (pose de pie)
            # pata en la pose de modelado
            punto(sk, cad)
            punto(sk, rod)
            punto(sk, pie)
            linea(sk, cad, rod)
            linea(sk, rod, pie)
            circulo(sk, cad, hD / 2)
            circulo(sk, rod, hD / 2)
            circulo(sk, pie, r_pie)
            # servo de cadera (cuerpo hacia arriba) y servo de rodilla (cuerpo hacia la cadera, sobre el muslo)
            poligono(sk, [(xh - sW / 2, yp, -dz - se), (xh + sW / 2, yp, -dz - se),
                          (xh + sW / 2, yp, -dz + sL - se), (xh - sW / 2, yp, -dz + sL - se)])
            ux, uz = (cad[0] - rod[0]) / L1, (cad[2] - rod[2]) / L1                        # rodilla -> cadera
            vx, vz = -uz, ux
            esq = []
            for a, b in ((-se, -sW / 2), (sL - se, -sW / 2), (sL - se, sW / 2), (-se, sW / 2)):
                esq.append((rod[0] + a * ux + b * vx, yp, rod[2] + a * uz + b * vz))
            poligono(sk, esq)
            a = sL - se + sc
            linea(sk, (rod[0] + a * ux - sW / 2 * vx, yp, rod[2] + a * uz - sW / 2 * vz),
                  (rod[0] + a * ux + sW / 2 * vx, yp, rod[2] + a * uz + sW / 2 * vz), True)
            # extremos de la zancada (construccion)
            for xf in (-S / 2, S / 2):
                (xk, zk), _ = ik(xf, -h)
                linea(sk, cad, (xh + xk, yp, -dz + zk), True)
                linea(sk, (xh + xk, yp, -dz + zk), (xh + xf, yp, -dz - h), True)
                circulo(sk, (xh + xf, yp, -dz - h), r_pie, True)

        # ================= plano de cada rodilla (x = x_cadera + x_rodilla): eje de rodilla
        for nombre, sx, sy in PATAS:
            xh, yp = sx * Dx / 2, sy * (wr + wl)
            xr, zr = (xh, -dz - L1) if recta else (xh + xk0, -dz + zk0)
            pl = plano_offset(plano_frente, eje_frente, xr, 'Plano rodilla ' + nombre)
            sk = boceto(pl, 'Rodilla %s (x = %.1f)' % (nombre, xr))
            p_mot = punto(sk, (xr, yp + sy * hm, zr))
            p_pas = punto(sk, (xr, yp - sy * hp, zr))
            punto(sk, (xr, yp, zr))
            linea(sk, (xr, yp - sH / 2, zr), (xr, yp + sH / 2, zr), True)                  # ancho de la carcasa
            eje(nombre + ' eje rodilla', p_mot, p_pas)

        q2 = math.degrees(math.atan2(0 - xk0, -h - zk0) - math.atan2(xk0, -zk0))
        ui.messageBox('Esqueleto creado (%s, pata %s).\n\nL1 = %g, L2 = %g, h = %g mm; de pie la rodilla queda a %.0f°, %.0f mm detrás de la cadera.\n'
                      'Cuerpo: D_x = %g, plano de pata en y = ±%g.\n\nCambia las cotas en Modificar > Cambiar parámetros y vuelve a ejecutar el script.'
                      % ('Z arriba' if z_arriba else 'Y arriba', 'recta (articulaciones a cero)' if recta else 'en pose de pie',
                         L1, L2, h, q2, -xk0, Dx, wr + wl))
    except Exception:
        if ui:
            ui.messageBox('Error:\n' + traceback.format_exc())
