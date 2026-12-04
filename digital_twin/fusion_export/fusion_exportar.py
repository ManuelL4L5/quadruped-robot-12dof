"""Solo lectura (fusion.py leer): mallas del ensamble en coordenadas del mundo, para el gemelo (3-12-2026).

Por cada cuerpo visible de cada ocurrencia (todas las anidadas) calcula una malla gruesa con el MeshCalculator y la
guarda en mallas/_fusion/NNNN.bin (float32 x, y, z en cm y luego int32 de los triangulos). indice.json lleva, por
cuerpo, la ruta de la ocurrencia, el nombre, los conteos y la caja envolvente que da Fusion; y, por union de giro, el
origen y el eje actuales y su valor. No cambia nada del diseño.
"""
import array
import json
import math
import os
import time
import adsk.core, adsk.fusion

try:
    SALIDA = os.path.normpath(os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'meshes', '_fusion'))
except NameError:    # ejecutado con exec(), sin __file__
    SALIDA = os.path.expanduser(os.path.join('~', 'gemelo_mallas_fusion'))
CALIDAD = 'baja'      # baja | normal


def run(_context: str):
    t0 = time.time()
    app = adsk.core.Application.get()
    d = adsk.fusion.Design.cast(app.activeProduct)
    root = d.rootComponent
    if not app.activeDocument.name.startswith('Ensamble') or \
            'DI giro: q1 cadera' not in {j.name for j in root.asBuiltJoints}:
        print('ERROR: el documento activo (%s) no es el ensamble del robot; no se exporto nada' %
              app.activeDocument.name)
        return
    os.makedirs(SALIDA, exist_ok=True)
    for f in os.listdir(SALIDA):
        if f.endswith('.bin'):
            os.remove(os.path.join(SALIDA, f))
    q = adsk.fusion.TriangleMeshQualityOptions
    calidad = q.LowQualityTriangleMesh if CALIDAD == 'baja' else q.NormalQualityTriangleMesh
    cuerpos, n, peor, total = [], 0, 0.0, 0
    for o in root.allOccurrences:
        if not o.isVisible:
            continue
        for b in o.bRepBodies:
            if not b.isVisible:
                continue
            mc = b.meshManager.createMeshCalculator()
            mc.setQuality(calidad)
            m = mc.calculate()
            xyz = m.nodeCoordinatesAsFloat
            tri = m.nodeIndices
            nombre = '%04d.bin' % n
            with open(os.path.join(SALIDA, nombre), 'wb') as f:
                array.array('f', xyz).tofile(f)
                array.array('i', tri).tofile(f)
            bb = b.boundingBox
            lo = [bb.minPoint.x, bb.minPoint.y, bb.minPoint.z]
            hi = [bb.maxPoint.x, bb.maxPoint.y, bb.maxPoint.z]
            mlo = [min(xyz[k::3]) for k in range(3)]
            mhi = [max(xyz[k::3]) for k in range(3)]
            dif = max(max(abs(a - c) for a, c in zip(lo, mlo)), max(abs(a - c) for a, c in zip(hi, mhi)))
            peor = max(peor, dif)
            cuerpos.append({'archivo': nombre, 'ocurrencia': o.fullPathName, 'cuerpo': b.name,
                            'nodos': len(xyz) // 3, 'triangulos': len(tri) // 3, 'caja_cm': [lo, hi],
                            'dif_caja_cm': dif})
            total += len(tri) // 3
            n += 1
    uniones = []
    for j in root.asBuiltJoints:
        mov = j.jointMotion
        u = {'nombre': j.name, 'tipo': mov.jointType,
             'o1': j.occurrenceOne.fullPathName if j.occurrenceOne else '',
             'o2': j.occurrenceTwo.fullPathName if j.occurrenceTwo else ''}
        if mov.jointType == 1:
            g = j.geometry
            p, v = g.origin, g.primaryAxisVector
            u.update(valor_grados=math.degrees(mov.rotationValue), origen_cm=[p.x, p.y, p.z], eje=[v.x, v.y, v.z])
        uniones.append(u)
    ocurrencias = {}
    for o in root.allOccurrences:
        ocurrencias[o.fullPathName] = {'transform': list(o.transform2.asArray()), 'fija': o.isGrounded,
                                       'visible': o.isVisible}
    with open(os.path.join(SALIDA, 'indice.json'), 'w', encoding='utf-8') as f:
        json.dump({'documento': app.activeDocument.name, 'calidad': CALIDAD, 'pendiente': d.snapshots.hasPendingSnapshot,
                   'cuerpos': cuerpos, 'uniones': uniones, 'ocurrencias': ocurrencias}, f, ensure_ascii=False, indent=1)
    print('%d cuerpos, %d triangulos, peor diferencia entre la caja de Fusion y la de la malla %.4f mm, %.1f s' % (
        n, total, peor * 10, time.time() - t0))
    print('pendiente: %s' % d.snapshots.hasPendingSnapshot)
