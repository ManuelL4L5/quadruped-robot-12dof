# -*- coding: utf-8 -*-
"""Cajas de reserva de la electronica del cuerpo para Fusion 360.

Crea el componente "Electronica (reserva)" con un cuerpo semitransparente por componente o zona,
en las posiciones de la propuesta (mecanica/fig/cuerpo_distribucion.png). Mismo origen que el
componente "Esqueleto": centro del cuerpo, a la altura de los ejes de abduccion.

Las cajas de la Pi 5 y de los adaptadores son envolventes: inserta los STEP reales
(referencia/componentes/) y alinealos con la caja; luego puedes ocultar o borrar la caja.
Si vuelves a ejecutar el script, borra el componente anterior y lo rehace.
Convenciones del robot: X adelante, Y izquierda, Z arriba (mm).
"""
import traceback

import adsk.core
import adsk.fusion

Z_ARRIBA = None          # None: automatico segun las preferencias de Fusion; True/False para forzar
NOMBRE = 'Electronica (reserva)'

# nombre, x0, x1, y0, y1, z0, z1  (mm, marco del robot). Suelo interior en z = -15; cubierta en z = +15,5
CAJAS = [
    # ---- nivel inferior: potencia y peso
    ('Bateria 3S 2200 (108 x 34,5 x 25, 183 g)', -54.0, 54.0, -17.25, 17.25, -15.0, 10.0),
    ('Adaptador bus IZQ (reemplazar por STEP)', -21.0, 21.0, 21.0, 54.0, -15.0, -1.0),
    ('Adaptador bus DER (reemplazar por STEP)', -21.0, 21.0, -54.0, -21.0, -15.0, -1.0),
    ('Zona nodo P+ P- (medir el PCT-218)', -74.0, -60.0, -20.0, 20.0, -15.0, -2.0),
    ('Zona XT60 + fusible principal 30 A', -74.0, -30.0, 30.0, 54.0, -15.0, -3.0),
    ('Zona C1 1000 uF + TVS', -74.0, -30.0, -54.0, -30.0, -15.0, -3.0),
    ('Matek BEC12S-PRO (35 x 24 x 5,5)', 26.0, 61.0, -54.0, -30.0, -15.0, -9.5),
    ('Zona F2 5 A + C2 (rama logica)', 26.0, 61.0, 30.0, 54.0, -15.0, -3.0),
    # ---- nivel superior: computo
    ('Raspberry Pi 5 (envolvente, reemplazar por STEP)', -42.5, 45.5, -28.0, 28.0, 25.5, 43.5),
    ('ESP32-S3-DevKitC-1 en zocalo (62,7 x 25,4)', -20.0, 42.7, 30.0, 55.4, 15.5, 29.0),
    ('IMU ICM-20948 CJMCU (26 x 15, cables soldados)', -13.0, 13.0, -7.5, 7.5, 15.5, 19.0),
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

        z_arriba = Z_ARRIBA
        if z_arriba is None:
            pref = app.preferences.generalPreferences.defaultModelingOrientation
            z_arriba = (pref == adsk.core.DefaultModelingOrientations.ZUpModelingOrientation)

        def P3(x, y, z):
            if z_arriba:
                return adsk.core.Point3D.create(x / 10.0, y / 10.0, z / 10.0)
            return adsk.core.Point3D.create(x / 10.0, z / 10.0, -y / 10.0)

        dir_x = adsk.core.Vector3D.create(1, 0, 0)
        dir_y = adsk.core.Vector3D.create(0, 1, 0) if z_arriba else adsk.core.Vector3D.create(0, 0, -1)

        root = design.rootComponent
        for occ in list(root.occurrences):
            if occ.component.name == NOMBRE:
                occ.deleteMe()
        occ = root.occurrences.addNewComponent(adsk.core.Matrix3D.create())
        comp = occ.component
        comp.name = NOMBRE

        tbm = adsk.fusion.TemporaryBRepManager.get()
        parametrico = design.designType == adsk.fusion.DesignTypes.ParametricDesignType
        bf = None
        if parametrico:
            bf = comp.features.baseFeatures.add()
            bf.startEdit()
        for nombre, x0, x1, y0, y1, z0, z1 in CAJAS:
            centro = P3((x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2)
            obb = adsk.core.OrientedBoundingBox3D.create(centro, dir_x, dir_y,
                                                         (x1 - x0) / 10.0, (y1 - y0) / 10.0, (z1 - z0) / 10.0)
            caja = tbm.createBox(obb)
            if parametrico:
                comp.bRepBodies.add(caja, bf)
            else:
                comp.bRepBodies.add(caja)
        if parametrico:
            bf.finishEdit()

        # nombres y transparencia (despues de cerrar la operacion base, en el mismo orden)
        cuerpos = comp.bRepBodies
        for i, (nombre, *_) in enumerate(CAJAS):
            if i < cuerpos.count:
                cuerpos.item(i).name = nombre
                try:
                    cuerpos.item(i).opacity = 0.45
                except Exception:
                    pass

        ui.messageBox('Creadas %d cajas en «%s» (%s).\n\nInserta los STEP de la Pi 5 y de los adaptadores '
                      '(D:\\Repos\\ra-cuadrupedo\\referencia\\componentes) y alinéalos con sus cajas.'
                      % (cuerpos.count, NOMBRE, 'Z arriba' if z_arriba else 'Y arriba'))
    except Exception:
        if ui:
            ui.messageBox('Error:\n' + traceback.format_exc())
