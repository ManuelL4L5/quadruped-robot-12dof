# -*- coding: utf-8 -*-
"""Cajas de reserva de la electronica del cuerpo para Fusion 360, version 6 del despiece.

Crea el componente "Electronica (reserva v6)" con un cuerpo semitransparente por componente o zona,
con las posiciones de mecanica/despiece_cuerpo_v6.html (2026-10-22). Mismo origen que el componente
"Esqueleto": centro del cuerpo, a la altura de los ejes de abduccion.

Diferencias con la reserva v5:
- el BEC va en un soporte de clic impreso con la cubierta (mecanica/soporte_bec.md): sale el nervio,
  el BEC pasa a y -55,9 / -49,9 con los componentes hacia +y, y las cajas «Disenar en la cubierta» y
  «Disenar en la tapa» marcan las piezas del soporte con sus cotas nominales (ajustalas al medir tu BEC);
- primera version sin VBAT_SENSE (R1, R2, C5) ni el PTC F3: la plaquita de la rama logica lleva solo C2.

Diferencias de la v5 con ReservaElectronica (v4 y anterior):
- el nodo (dos PCT-218) va en una cuna impresa con la cubierta, detras de la Pi;
- la cadena bateria -> XT60H -> fusible de 30 A va por el carril derecho de la bandeja; el par XT60H
  va suelto en coleta y el balanceo pasa por un alargue, para desenchufar la bateria por el hueco;
- la rama logica (F2, BEC de canto, C2 y el PTC de VLOG) y C1 con el TVS suben a la cubierta;
  C2 + F3 + R1 y C1 + TVS van en dos plaquitas de perfboard sobre postes de 7 mm (2026-10-19, revisado
  el 20-10). Los postes son parte de la cubierta: las cajas «Poste» marcan su sitio y su medida;
- el adaptador del bus derecho pasa a la esquina trasera izquierda, girado;
- la alarma BX100 con carcasa va hundida 2 mm en un bolsillo del suelo;
- los fusibles de pata van en linea con terminales crimpados (zonas de funda termorretractil).

Las cajas son envolventes: inserta los STEP reales (referencia/componentes/) y alinealos.
Las cajas de "hueco" y "zona" marcan donde NO debe haber material.
Si vuelves a ejecutar el script, borra el componente anterior y lo rehace; no toca las reservas v4 ni v5
(oculta o borra la v5 a mano si ya no la necesitas).
Convenciones del robot: X adelante, Y izquierda, Z arriba (mm).
"""
import traceback

import adsk.core
import adsk.fusion

Z_ARRIBA = None          # None: automatico segun las preferencias de Fusion; True/False para forzar
NOMBRE = 'Electronica (reserva v6)'

# nombre, x0, x1, y0, y1, z0, z1  (mm, marco del robot). Suelo interior en z = -15; cubierta de z = 13 a 15,5; tapa desde z = 50,5
CAJAS = [
    # ---- bandeja: potencia y peso
    ('Bateria 3S 2200 (108 x 34,5 x 25) sobre espuma de 2 mm', -54.0, 54.0, -17.25, 17.25, -15.5, 9.5),
    ('Adaptador bus DEL con componentes (reemplazar por STEP)', -21.0, 21.0, 20.2, 54.8, -15.0, 0.6),
    ('Conector Dupont del UART del adaptador DEL', 8.4, 15.8, 21.0, 23.5, -7.9, 6.1),
    ('Adaptador bus TRAS con componentes (esquina trasera izq., girado)', -65.0, -23.0, 21.2, 55.8, -15.0, 0.6),
    ('Conector Dupont del UART del adaptador TRAS', -59.8, -52.4, 22.0, 24.5, -7.9, 6.1),
    ('Par XT60H suelto en coleta, guardado de plano (medir 36-41)', -50.0, -8.8, -38.4, -22.0, -15.0, -5.8),
    ('Portafusibles MINI 30 A de lado, tapa hacia la bateria', 2.0, 44.0, -46.0, -21.0, -15.0, -1.0),
    ('Alarma BX100 con carcasa (41 x 13 x 29), hundida 2 mm', -58.5, -17.5, -57.5, -44.5, -17.0, 12.0),
    ('Alargue de balanceo JST-XH enchufado a la alarma', -66.0, -58.5, -53.9, -48.2, -10.0, 2.3),
    ('Conector del alargue de balanceo (suelto, sobre el XT60H)', -48.0, -35.7, -27.2, -21.5, -5.8, 1.7),
    ('Fusible pata DI soldado (funda)', -15.0, 15.0, 40.0, 53.0, 3.0, 9.0),
    ('Fusible pata TI soldado (funda)', -68.0, -40.0, 35.0, 48.0, 2.0, 8.0),
    ('Fusible pata TD soldado (funda)', -68.0, -40.0, -44.0, -31.0, 2.0, 8.0),
    ('Fusible pata DD soldado (funda)', 3.0, 33.0, -56.0, -43.0, 3.0, 9.0),
    # ---- huecos a cortar en piezas impresas
    ('Hueco: bolsillo de la alarma en el suelo (deja piel de 0,5)', -59.0, -17.0, -57.5, -44.0, -17.0, -15.0),
    ('Hueco: paso izquierdo de la cubierta', -40.0, -24.0, 36.0, 52.0, 12.0, 16.5),
    ('Hueco: paso derecho de la cubierta', -40.0, -24.0, -52.0, -36.0, 12.0, 16.5),
    ('Hueco: paso del tronco de la cubierta', 44.0, 56.0, -46.0, -34.0, 12.0, 16.5),
    # ---- cubierta: computo, rama logica y nodo
    ('Raspberry Pi 5 + Active Cooler (envolvente, reemplazar por STEP)', -42.5, 45.55, -29.2, 28.0, 25.5, 43.3),
    ('Enchufe USB-C recto de la coleta (parte rigida <= 16 mm)', -37.3, -25.3, -45.0, -29.2, 25.6, 32.0),
    ('ESP32-S3 en zocalo sobre perfboard con separadores de 3 mm', -23.0, 43.6, 30.0, 55.4, 15.5, 35.9),
    ('Antena del ESP32 (sobresale 6,5 mm de la placa)', -26.5, -23.0, 33.8, 51.8, 32.7, 35.8),
    ('IMU ICM-20948 (26 x 15) con cables soldados', -13.0, 13.0, -7.5, 7.5, 15.5, 21.5),
    ('Portafusibles F2 5 A de lado, tapa arriba', -23.5, 18.5, -57.0, -43.0, 15.5, 41.0),
    # BEC de canto en su soporte de clic, componentes hacia +y (mecanica/soporte_bec.md)
    ('BEC Matek BEC12S-PRO: PCB 35 x 24 x 1,6', 25.0, 60.0, -55.9, -54.3, 15.5, 39.5),
    ('BEC: componentes (envolvente de 4,4; deja libres el dedo y la esquina del poste)', 25.0, 58.4, -54.3, -49.9, 21.5, 39.5),
    ('BEC: diodo SMC junto a los agujeros', 25.55, 34.6, -54.3, -51.7, 15.5, 22.1),
    ('BEC: componentes bajos del canto inferior (detras del dedo)', 40.6, 57.5, -54.3, -53.1, 15.5, 23.7),
    ('BEC: resistencias de la esquina lejana (pasan a 0,2 de la pared delantera del poste)', 57.5, 59.8, -54.3, -53.7, 17.1, 20.9),
    ('Zona: soldaduras del BEC por detras (cortar a <= 1 mm)', 25.3, 27.8, -56.9, -55.9, 24.9, 38.75),
    ('Disenar en la cubierta: soporte BEC, fondo del poste lejano (raiz del clic)', 60.1, 62.1, -57.3, -52.3, 15.5, 40.9),
    ('Disenar en la cubierta: soporte BEC, pared trasera del poste', 58.5, 60.1, -57.3, -56.1, 15.5, 40.9),
    ('Disenar en la cubierta: soporte BEC, pared delantera del poste (tope de vuelco)', 58.5, 60.1, -53.5, -52.3, 15.5, 37.0),
    ('Disenar en la cubierta: soporte BEC, diente de clic (chaflan 0,8 x 45)', 59.3, 60.1, -56.1, -54.5, 39.7, 40.9),
    ('Disenar en la cubierta: soporte BEC, tope cercano (chaflan 1,0 x 45 arriba en +x)', 22.6, 24.9, -57.3, -54.1, 15.5, 21.5),
    ('Disenar en la cubierta: soporte BEC, labio trasero', 24.9, 28.0, -57.3, -56.1, 15.5, 21.5),
    ('Disenar en la cubierta: soporte BEC, dedo del logo', 35.8, 39.6, -54.1, -52.6, 15.5, 21.0),
    ('Disenar en la tapa: pisador del BEC (pegado a la falda)', 36.2, 37.8, -57.5, -54.3, 40.2, 50.5),
    ('Espuma del pisador (celda cerrada, no conductora)', 36.2, 37.8, -56.1, -54.3, 39.5, 40.2),
    ('Plaquita rama logica (perfboard FR-4 doble cara 10x5) con C2, a 7 mm de la cubierta (hasta z 44,1 si C2 es de 10x20)', 19.4, 44.8, -48.9, -36.2, 22.5, 44.1),
    ('Plaquita rama logica: oreja de una columna (el tornillo izquierdo no queda en el canto)', 16.86, 19.4, -41.28, -36.2, 22.5, 24.1),
    ('Plaquita del tronco (perfboard FR-4 doble cara 7x7) con C1 y el TVS, a 7 mm de la cubierta (vuela 1,3 mm sobre el canto)', 57.0, 74.78, -40.0, -22.22, 22.5, 44.1),
    ('Zona: soldaduras bajo la plaquita de la rama logica', 19.4, 44.8, -48.9, -36.2, 21.0, 22.5),
    ('Zona: soldaduras bajo la plaquita del tronco', 57.0, 74.78, -40.0, -22.22, 21.0, 22.5),
    ('Poste de plaquita (disenar en la cubierta: diam. 4,6, alto 7, agujero 1,8 x 7,5 para M2 x 8) en (20,67; -40,01)', 18.37, 22.97, -42.31, -37.71, 15.5, 22.5),
    ('Poste de plaquita (disenar en la cubierta: diam. 4,6, alto 7, agujero 1,8 x 7,5 para M2 x 8) en (40,99; -42,55)', 38.69, 43.29, -44.85, -40.25, 15.5, 22.5),
    ('Poste de plaquita (disenar en la cubierta: diam. 4,6, alto 7, agujero 1,8 x 7,5 para M2 x 8) en (60,81; -26,03)', 58.51, 63.11, -28.33, -23.73, 15.5, 22.5),
    ('Poste de plaquita (disenar en la cubierta: diam. 4,6, alto 7, agujero 1,8 x 7,5 para M2 x 8) en (70,97; -36,19)', 68.67, 73.27, -38.49, -33.89, 15.5, 22.5),
    ('Cuna del nodo (impresa con la cubierta) + 2 PCT-218', -73.5, -49.6, -44.8, 44.8, 15.5, 33.0),
    ('Zona: palancas del nodo abiertas', -70.0, -53.0, -42.7, 42.7, 31.5, 39.0),
    ('Zona: cables del nodo bajo la Pi (sin nervios)', -49.6, -24.0, -42.0, 42.0, 15.5, 25.5),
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
                    cuerpos.item(i).opacity = 0.25 if nombre.startswith(('Hueco', 'Zona')) else 0.45
                except Exception:
                    pass

        ui.messageBox('Creadas %d cajas en «%s» (%s).\n\nInserta los STEP de la Pi 5 y de los adaptadores '
                      '(D:\\Repos\\ra-cuadrupedo\\referencia\\componentes) y alinéalos con sus cajas.\n'
                      'Las cajas «Hueco» y «Zona» marcan dónde no debe haber material.'
                      % (cuerpos.count, NOMBRE, 'Z arriba' if z_arriba else 'Y arriba'))
    except Exception:
        if ui:
            ui.messageBox('Error:\n' + traceback.format_exc())
