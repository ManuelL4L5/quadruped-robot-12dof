#!/usr/bin/env python3
"""Mallas del ensamble de Fusion para el URDF del gemelo (3-12-2026).

    python exportar_mallas.py                # pide a Fusion las mallas (solo lectura) y regenera todo
    python exportar_mallas.py --sin-fusion   # regenera con lo ya exportado en mallas/_fusion

Con un Python que tenga numpy y matplotlib:  python -X utf8 exportar_mallas.py --sin-fusion
El paso 1 se pedía a Fusion por un puente local (FUSION_PUENTE, no incluido). Sin él: correr fusion_exportar.py
en Fusion (Utilidades → Scripts y complementos), que deja las mallas en ../meshes/_fusion, y luego --sin-fusion.

1. Fusion (fusion_exportar.py, solo lectura): una malla gruesa por cuerpo visible, en el mundo de Fusion (cm), y las
   uniones con su valor, origen y eje. El mundo de Fusion es base_link: x adelante, y izquierda, z arriba, z = 0 en
   los ejes de abduccion (la DI esta en x 100, y +45; las traseras, en x -100).
2. Cada cuerpo va al eslabon de su grupo rigido (las uniones rigidas de Fusion). Los grupos se nombran por la union
   de giro que los mueve: abduccion -> horquilla, cadera -> muslo, rodilla -> tibia, y las barras de la rodilla.
   Pie_DI va al eslabon <pata>_pie. Del servo solo van las carcasas y los discos (el motor, la PCB y los engranajes
   quedan dentro).
3. Pose de cada eslabon en ese mundo: cinematica del URDF generado con los angulos de Fusion (q1 = -«q1 cadera»,
   q2 = «q2 rodilla», signos medidos en los pasos 44-58; abduccion en 0). Los vertices pasan al marco del eslabon y
   se escriben como STL binario en metros, uno por eslabon y material (cuerpo, pata, servo, metal, pie).
4. ra_cuadrupedo_gemelo.urdf: copia del URDF generado con las mallas como visual; mismas juntas, limites, colisiones
   e inercias (la bateria pierde su caja visual: el robot va con la fuente). Sin las barras de la rodilla.
   ra_cuadrupedo_gemelo_barras.urdf: lo mismo mas manivela, balancin, biela corta y biela larga, con juntas mimic de
   la cadera y la rodilla (las calcula robot_state_publisher). Solo para RViz: Gazebo no cierra lazos ni mimics.
   ra_cuadrupedo_gemelo_gazebo.urdf: el xacro con gazebo:=true (ros2_control, IMU, contactos) con las mismas mallas.
5. Verificacion: releidos del disco, los URDF del gemelo son su URDF de origen salvo los visuales (y las barras); los
   ejes de las uniones de Fusion en el marco de cada eslabon caen donde los pone el URDF; las cajas de cada malla
   puesta con la cinematica del URDF escrito coinciden con las de Fusion; los paralelogramos de la rodilla se cierran
   en otras poses (version con barras); y vistas contra Fusion en la carpeta VISTAS.
"""
import argparse
import json
import math
import re
import struct
import subprocess
import sys
import time
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np

AQUI = Path(__file__).resolve().parent
RAIZ = AQUI.parent                                   # digital_twin/
CRUDO = RAIZ / 'meshes' / '_fusion'
MALLAS = RAIZ / 'meshes'
PAQUETE = RAIZ.parent / 'ros2_ws' / 'src' / 'ra_cuadrupedo_description'
URDF_ORIGEN = PAQUETE / 'urdf' / 'ra_cuadrupedo.urdf'
# en WSL, para la variante de Gazebo (ra_cuadrupedo_gemelo_gazebo.urdf): el xacro del paquete ya compilado
XACRO_WSL = __import__('os').environ.get('XACRO_WSL', '~/ros2_ws/src/ra_cuadrupedo_description/urdf/'
                                                     'ra_cuadrupedo.urdf.xacro')
SALIDAS = {'v1': RAIZ / 'urdf' / 'ra_cuadrupedo_gemelo.urdf',
           'barras': RAIZ / 'urdf' / 'ra_cuadrupedo_gemelo_barras.urdf',
           'gazebo': RAIZ / 'urdf' / 'ra_cuadrupedo_gemelo_gazebo.urdf'}
URI = 'file://MESHES_DIR/'                           # gemelo.launch.py lo cambia por la carpeta meshes/
FUSION = Path(__import__('os').environ.get('FUSION_PUENTE', 'fusion.py'))
VISTAS = AQUI / 'vistas'
PATAS = ('di', 'dd', 'ti', 'td')
INTERNOS = ('GE_27', 'MOTOR-1723', 'PCB-CHAZUO')    # dentro de la carcasa del servo: no se ven
LIMITE_TRI = 50000
# Colores del robot real: cuerpo en PETG Matte Apricot, patas en PETG-CF, servos negros, rodamientos y discos de metal
MATERIALES = {'cuerpo': (0.93, 0.80, 0.58), 'pata': (0.17, 0.17, 0.18), 'servo': (0.06, 0.06, 0.07),
              'metal': (0.74, 0.74, 0.77), 'pie': (0.04, 0.04, 0.04)}
GIRO_A_ESLABON = {'q0 abducción': ('horquilla', 'base_link'), 'q1 cadera': ('muslo', 'horquilla'),
                  'q2 rodilla': ('tibia', 'muslo'), 'manivela S': ('manivela', 'horquilla'),
                  'balancín H': ('balancin', 'horquilla'), 'biela corta M': ('biela_corta', 'manivela'),
                  'biela larga B2': ('biela_larga', 'balancin')}
BARRAS = ('balancin', 'manivela', 'biela_corta', 'biela_larga')
EJE_Y_NEG = np.array([0.0, -1.0, 0.0])


# ------------------------------------------------------------------------------------------------ algebra
def rot_eje(eje, a):
    x, y, z = np.asarray(eje, float) / np.linalg.norm(eje)
    c, s, v = math.cos(a), math.sin(a), 1 - math.cos(a)
    return np.array([[c + x * x * v, x * y * v - z * s, x * z * v + y * s],
                     [y * x * v + z * s, c + y * y * v, y * z * v - x * s],
                     [z * x * v - y * s, z * y * v + x * s, c + z * z * v]])


def rot_rpy(r, p, y):
    return rot_eje((0, 0, 1), y) @ rot_eje((0, 1, 0), p) @ rot_eje((1, 0, 0), r)


def ry(a):
    """Giro de a rad alrededor de +y (el de los scripts de Fusion: x' = c x + s z, z' = -s x + c z)."""
    return rot_eje((0, 1, 0), a)


def hom(R=None, p=None):
    T = np.eye(4)
    if R is not None:
        T[:3, :3] = R
    if p is not None:
        T[:3, 3] = p
    return T


def a_local(T, v):
    return (v - T[:3, 3]) @ T[:3, :3]


def a_mundo(T, v):
    return v @ T[:3, :3].T + T[:3, 3]


def norm_g(a):
    return -((-a + 180.0) % 360.0 - 180.0)


def dist_linea(punto, p0, d):
    d = d / np.linalg.norm(d)
    w = punto - p0
    return float(np.linalg.norm(w - (w @ d) * d))


def angulo(u, v):
    c = abs(u @ v) / np.linalg.norm(u) / np.linalg.norm(v)
    return math.degrees(math.acos(min(1.0, c)))


# ------------------------------------------------------------------------------------------------ URDF
def leer_juntas(raiz):
    juntas = []
    for j in raiz.findall('joint'):
        o = j.find('origin')
        xyz = [float(x) for x in o.get('xyz', '0 0 0').split()] if o is not None else [0, 0, 0]
        r = [float(x) for x in o.get('rpy', '0 0 0').split()] if o is not None else [0, 0, 0]
        e = j.find('axis')
        m = j.find('mimic')
        juntas.append({'nombre': j.get('name'), 'tipo': j.get('type'), 'padre': j.find('parent').get('link'),
                       'hijo': j.find('child').get('link'), 'T0': hom(rot_rpy(*r), xyz),
                       'eje': np.array([float(x) for x in (e.get('xyz') if e is not None else '1 0 0').split()]),
                       'mimic': None if m is None else (m.get('joint'), float(m.get('multiplier', 1)),
                                                        float(m.get('offset', 0)))})
    return juntas


def fk(juntas, q):
    T = {'base_link': np.eye(4)}
    pend = list(juntas)
    while pend:
        listos = [j for j in pend if j['padre'] in T]
        if not listos:
            raise SystemExit('el arbol del URDF no se puede recorrer desde base_link')
        for j in listos:
            M = T[j['padre']] @ j['T0']
            if j['tipo'] in ('revolute', 'continuous'):
                a = q[j['mimic'][0]] * j['mimic'][1] + j['mimic'][2] if j['mimic'] else q.get(j['nombre'], 0.0)
                M = M @ hom(rot_eje(j['eje'], a))
            T[j['hijo']] = M
            pend.remove(j)
    return T


def q_pose(abd, q1, q2):
    q = {}
    for p in PATAS:
        q.update({p + '_abd_joint': abd, p + '_cadera_joint': q1, p + '_rodilla_joint': q2})
    return q


# ------------------------------------------------------------------------------------------------ Fusion
def exportar_de_fusion():
    py, t0 = sys.executable, time.time()
    for orden in (['puerto'], ['leer', str(AQUI / 'fusion_exportar.py')]):
        r = subprocess.run([py, '-I', '-X', 'utf8', str(FUSION)] + orden, capture_output=True, text=True,
                           encoding='utf-8', env={**__import__('os').environ, 'FUSION_TIMEOUT': '540'})
        print((r.stdout + r.stderr).strip())
        if r.returncode:
            raise SystemExit('fusion.py %s fallo' % orden[0])
    indice = CRUDO / 'indice.json'      # fusion.py no avisa si el script falla: se mira que el indice sea nuevo
    if not indice.exists() or indice.stat().st_mtime < t0 - 2:
        raise SystemExit('Fusion no exporto (ver arriba); mallas/_fusion quedo como estaba')


def cargar():
    ind = json.loads((CRUDO / 'indice.json').read_text(encoding='utf-8'))
    cuerpos = []
    for c in ind['cuerpos']:
        raw = (CRUDO / c['archivo']).read_bytes()
        nv = c['nodos']
        v = np.frombuffer(raw[:nv * 12], np.float32).reshape(-1, 3).astype(float) / 100.0    # cm -> m
        t = np.frombuffer(raw[nv * 12:], np.int32).reshape(-1, 3).copy()
        cuerpos.append(dict(c, v=v, t=t))
    return ind, cuerpos


class Grupos:
    """Grupos rigidos de ocurrencias, por las uniones rigidas de Fusion."""

    def __init__(self, uniones):
        self.p, self.nodos = {}, set()
        for u in uniones:
            for o in (u['o1'], u['o2']):
                self.nodos.add(o)
                self.p.setdefault(o, o)
        for u in uniones:
            if u['tipo'] == 0:
                self.p[self.raiz(u['o1'])] = self.raiz(u['o2'])

    def raiz(self, a):
        while self.p[a] != a:
            self.p[a] = self.p[self.p[a]]
            a = self.p[a]
        return a

    def de(self, ruta):
        partes = ruta.split('+')
        for k in range(len(partes), 0, -1):
            r = '+'.join(partes[:k])
            if r in self.nodos:
                return self.raiz(r)
        return None


def asignar(ind, cuerpos):
    """Eslabon y material de cada cuerpo; los internos del servo se descartan."""
    g = Grupos(ind['uniones'])
    g2e = {g.raiz('Cuerpo:1'): 'base_link'}
    padres = []
    for u in ind['uniones']:
        m = re.match(r'^(DI|DD|TI|TD) giro: (.+)$', u['nombre'])
        if m and m.group(2) in GIRO_A_ESLABON:
            hijo, padre = GIRO_A_ESLABON[m.group(2)]
            p = m.group(1).lower()
            e = '%s_%s' % (p, hijo)
            r = g.raiz(u['o1'])
            if g2e.get(r, e) != e:
                raise SystemExit('un grupo rigido en dos eslabones: %s y %s' % (g2e[r], e))
            g2e[r] = e
            padres.append((u['nombre'], u['o2'], padre if padre == 'base_link' else '%s_%s' % (p, padre)))
    for nombre, o2, padre in padres:     # la pieza de referencia de cada giro debe estar en el eslabon padre
        if g2e.get(g.raiz(o2)) != padre:
            raise SystemExit('%s: la referencia %s esta en %s, no en %s' % (nombre, o2, g2e.get(g.raiz(o2)), padre))
    sin, descartados = [], 0
    for c in cuerpos:
        ruta = c['ocurrencia']
        if 'SCS215' in ruta and any(n in ruta for n in INTERNOS):
            c['eslabon'] = None
            descartados += 1
            continue
        e = g2e.get(g.de(ruta))
        if e is None:
            sin.append(ruta)
            c['eslabon'] = None
            continue
        hoja = ruta.split('+')[-1]
        if hoja.startswith('Pie_DI'):
            e, mat = e.replace('_tibia', '_pie'), 'pie'
        elif '684ZZ' in ruta or '舵盘' in ruta:
            mat = 'metal'
        elif 'SCS215' in ruta:
            mat = 'servo'
        else:
            mat = 'cuerpo' if e == 'base_link' else 'pata'
        c['eslabon'], c['material'] = e, mat
    if sin:
        raise SystemExit('cuerpos sin eslabon: %s' % sin)
    return descartados


def pose_de_fusion(ind):
    v = {u['nombre']: u.get('valor_grados') for u in ind['uniones']}
    q, peor = {}, 0.0
    for p in PATAS:
        P = p.upper()
        abd = norm_g(v['%s giro: q0 abducción' % P])
        if abs(abd) > 1e-6:
            raise SystemExit('abduccion de la %s en %.4f grados: falta medir su signo' % (P, abd))
        q1 = -math.radians(norm_g(v['%s giro: q1 cadera' % P]))
        q2 = math.radians(norm_g(v['%s giro: q2 rodilla' % P]))
        a1, at = -q1, -(q1 + q2)
        # las barras deben cumplir las relaciones del paralelogramo (paso 58)
        for n, e in (('manivela S', at), ('balancín H', at), ('biela corta M', -at), ('biela larga B2', a1 - at)):
            peor = max(peor, abs(norm_g(v['%s giro: %s' % (P, n)] - math.degrees(e))))
        q.update({p + '_abd_joint': 0.0, p + '_cadera_joint': q1, p + '_rodilla_joint': q2})
    return q, peor


# ------------------------------------------------------------------------------------------------ barras
def barras(ind, T, q):
    """Marcos actuales de las barras (pivote y giro alrededor de +y) y sus juntas mimic para el URDF con barras."""
    org = {u['nombre']: np.array(u['origen_cm']) / 100.0 for u in ind['uniones'] if 'origen_cm' in u}
    eje = {u['nombre']: np.array(u['eje']) for u in ind['uniones'] if 'eje' in u}
    marcos, juntas, ojos = {}, [], {}
    for p in PATAS:
        P = p.upper()
        q1, q2 = q[p + '_cadera_joint'], q[p + '_rodilla_joint']
        a1, at = -q1, -(q1 + q2)
        y = T[p + '_muslo'][1, 3]

        def piv(n):
            nombre = '%s giro: %s' % (P, n)
            if angulo(eje[nombre], np.array([0, 1.0, 0])) > 1e-4:
                raise SystemExit('%s no es paralelo a y' % nombre)
            o = org[nombre].copy()
            o[1] = y
            return o
        H, S, M, B2 = piv('balancín H'), piv('manivela S'), piv('biela corta M'), piv('biela larga B2')
        ojos[p] = {'T': piv('biela larga T'), 'B1': piv('biela corta B1'), 'H': H, 'K': piv('q2 rodilla')}
        marcos[p + '_balancin'] = hom(ry(at), H)
        marcos[p + '_manivela'] = hom(ry(at), S)
        marcos[p + '_biela_corta'] = hom(None, M)
        marcos[p + '_biela_larga'] = hom(ry(a1), B2)
        Th, Tm = T[p + '_horquilla'], T[p + '_muslo']
        cad, rod = p + '_cadera_joint', p + '_rodilla_joint'

        def junta(nombre, padre, hijo, xyz, fuente, mult):
            juntas.append({'nombre': nombre, 'tipo': 'continuous', 'padre': padre, 'hijo': hijo, 'T0': hom(None, xyz),
                           'eje': EJE_Y_NEG.copy(), 'mimic': (fuente, mult, 0.0)})
        junta(p + '_balancin_joint', p + '_muslo', p + '_balancin', a_local(Tm, H), rod, 1.0)
        junta(p + '_manivela_v_joint', p + '_horquilla', p + '_manivela_v', a_local(Th, S), cad, 1.0)
        junta(p + '_manivela_joint', p + '_manivela_v', p + '_manivela', np.zeros(3), rod, 1.0)
        junta(p + '_biela_corta_v_joint', p + '_manivela', p + '_biela_corta_v', a_local(marcos[p + '_manivela'], M),
              cad, -1.0)
        junta(p + '_biela_corta_joint', p + '_biela_corta_v', p + '_biela_corta', np.zeros(3), rod, -1.0)
        junta(p + '_biela_larga_joint', p + '_balancin', p + '_biela_larga', a_local(marcos[p + '_balancin'], B2),
              rod, -1.0)
    return marcos, juntas, ojos


# ------------------------------------------------------------------------------------------------ STL
def simplificar(v, t, celda):
    """Agrupa vertices en una rejilla de 'celda' m y quita los triangulos que colapsan (si un eslabon pasa del limite)."""
    k = np.floor(v / celda).astype(np.int64)
    _, inv = np.unique(k, axis=0, return_inverse=True)
    inv = inv.ravel()
    nv = np.zeros((inv.max() + 1, 3))
    np.add.at(nv, inv, v)
    nv /= np.bincount(inv)[:, None]
    nt = inv[t]
    ok = (nt[:, 0] != nt[:, 1]) & (nt[:, 1] != nt[:, 2]) & (nt[:, 0] != nt[:, 2])
    return nv, nt[ok]


def escribir_stl(ruta, v, t):
    tri = v[t].astype(np.float32)
    n = np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0])
    n /= np.maximum(np.linalg.norm(n, axis=1, keepdims=True), 1e-20)
    datos = np.zeros(len(t), dtype=[('n', '<f4', 3), ('v', '<f4', (3, 3)), ('a', '<u2')])
    datos['n'], datos['v'] = n, tri
    with open(ruta, 'wb') as f:
        f.write(b'ra_cuadrupedo gemelo, exportar_mallas.py'.ljust(80, b' '))
        f.write(struct.pack('<I', len(t)))
        f.write(datos.tobytes())


def juntar(partes):
    vs, ts, base = [], [], 0
    for v, t in partes:
        vs.append(v)
        ts.append(t + base)
        base += len(v)
    return np.vstack(vs), np.vstack(ts)


# ------------------------------------------------------------------------------------------------ URDF de salida
def nuevo_urdf(texto, visuales, extra_juntas=()):
    parser = ET.XMLParser(target=ET.TreeBuilder(insert_comments=True))
    robot = ET.fromstring(texto, parser=parser)
    for i, (n, rgb) in enumerate(MATERIALES.items()):
        m = ET.Element('material', name='gemelo_' + n)
        ET.SubElement(m, 'color', rgba='%.2f %.2f %.2f 1' % rgb)
        robot.insert(i, m)
    for link in robot.findall('link'):
        n = link.get('name')
        viejos = link.findall('visual')
        if n == 'bateria' or n in visuales:
            hijos = list(link)
            pos = hijos.index(viejos[0]) if viejos else len(hijos)
            for v in viejos:
                link.remove(v)
            for k, (archivo, mat) in enumerate(visuales.get(n, ())):
                v = ET.Element('visual')
                ET.SubElement(v, 'origin', xyz='0 0 0', rpy='0 0 0')
                ET.SubElement(ET.SubElement(v, 'geometry'), 'mesh', filename=URI + archivo)
                ET.SubElement(v, 'material', name='gemelo_' + mat)
                link.insert(pos + k, v)
    if extra_juntas:
        robot.append(ET.Comment(' ===== Barras de la rodilla (mecanismo D): solo visual. Sus juntas son mimic de la '
                                'cadera y la rodilla (las calcula robot_state_publisher); los lazos cerrados no caben '
                                'en un URDF, pero con estas relaciones los paralelogramos se cierran solos. ===== '))
        hechos = set()
        for j in extra_juntas:
            if j['hijo'] not in hechos:
                link = ET.SubElement(robot, 'link', name=j['hijo'])
                for archivo, mat in visuales.get(j['hijo'], ()):
                    v = ET.SubElement(link, 'visual')
                    ET.SubElement(v, 'origin', xyz='0 0 0', rpy='0 0 0')
                    ET.SubElement(ET.SubElement(v, 'geometry'), 'mesh', filename=URI + archivo)
                    ET.SubElement(v, 'material', name='gemelo_' + mat)
                hechos.add(j['hijo'])
            x = ET.SubElement(robot, 'joint', name=j['nombre'], type=j['tipo'])
            ET.SubElement(x, 'parent', link=j['padre'])
            ET.SubElement(x, 'child', link=j['hijo'])
            ET.SubElement(x, 'origin', xyz=' '.join('%.6f' % c for c in j['T0'][:3, 3]), rpy='0 0 0')
            ET.SubElement(x, 'axis', xyz='%g %g %g' % tuple(j['eje']))
            f, k, c = j['mimic']
            ET.SubElement(x, 'mimic', joint=f, multiplier='%g' % k, offset='%g' % c)
    ET.indent(robot, space='  ')
    return robot


def guardar_urdf(robot, ruta, que):
    cab = ('<?xml version="1.0" ?>\n<!-- GENERADO por digital_twin/fusion_export/exportar_mallas.py el %s, no editar a mano.\n'
           '     %s\n     Mallas: el ensamble «Ensamble» de Fusion (de pie), una por eslabon y material, en el marco de\n'
           '     cada eslabon y en metros (%s). Juntas, limites, colisiones e inercias: las del URDF del paquete\n'
           '     ra_cuadrupedo_description (config/robot.yaml), sin cambios. -->\n') % (
        time.strftime('%Y-%m-%d %H:%M'), que, URI)
    ruta.write_text(cab + ET.tostring(robot, encoding='unicode') + '\n', encoding='utf-8')


def esqueleto(e, fuera=frozenset(), raiz=True):
    """El URDF sin visuales, comentarios ni materiales del gemelo (y sin los eslabones y juntas de 'fuera'), en una
    forma comparable: si coincide con la del URDF de origen, juntas, limites, colisiones e inercias no cambiaron."""
    hijos = []
    for h in e:
        if not isinstance(h.tag, str) or h.tag == 'visual':
            continue
        if raiz and (h.get('name', '') in fuera or (h.tag == 'material' and h.get('name', '').startswith('gemelo_'))):
            continue
        hijos.append(esqueleto(h, raiz=False))
    return e.tag, tuple(sorted(e.attrib.items())), (e.text or '').strip(), tuple(hijos)


# ------------------------------------------------------------------------------------------------ vistas
def dibujar(ax, piezas, elev, azim, titulo):
    from mpl_toolkits.mplot3d.art3d import Poly3DCollection
    tris, cols = [], []
    d = np.array([math.cos(math.radians(elev)) * math.cos(math.radians(azim)),
                  math.cos(math.radians(elev)) * math.sin(math.radians(azim)), math.sin(math.radians(elev))])
    luz = d + np.array([0, 0, 0.6])
    luz /= np.linalg.norm(luz)
    for v, t, mat in piezas:
        tri = v[t]
        n = np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0])
        n /= np.maximum(np.linalg.norm(n, axis=1, keepdims=True), 1e-20)
        k = 0.30 + 0.70 * np.abs(n @ luz)
        base = np.array(MATERIALES[mat])
        cols.append(np.clip(base[None, :] * k[:, None] + 0.04, 0, 1))
        tris.append(tri)
    tris, cols = np.vstack(tris), np.vstack(cols)
    ax.add_collection3d(Poly3DCollection(tris, facecolors=cols, edgecolors='none', linewidths=0))
    lo, hi = tris.reshape(-1, 3).min(0), tris.reshape(-1, 3).max(0)
    c, r = (lo + hi) / 2, (hi - lo).max() / 2
    ax.set_xlim(c[0] - r, c[0] + r)
    ax.set_ylim(c[1] - r, c[1] + r)
    ax.set_zlim(c[2] - r, c[2] + r)
    ax.set_box_aspect((1, 1, 1))
    ax.set_proj_type('ortho')
    ax.view_init(elev=elev, azim=azim)
    ax.set_axis_off()
    ax.set_title(titulo, color='w', fontsize=11)


def vistas(locales, juntas_b, q_fusion):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    VISTAS.mkdir(parents=True, exist_ok=True)

    def piezas(q):
        T = fk(juntas_b, q)
        return [(a_mundo(T[e], v), t, mat) for (e, mat), (v, t) in locales.items()]
    d = np.array([1.0, -1.25, 0.8])                      # la misma direccion que fusion_captura.py
    elev, azim = math.degrees(math.atan2(d[2], math.hypot(d[0], d[1]))), math.degrees(math.atan2(d[1], d[0]))
    salidas = []
    fus = VISTAS / 'fusion_iso.png'
    fig = plt.figure(figsize=(16, 7), facecolor='#2b2f3a')
    if fus.exists():
        a0 = fig.add_subplot(1, 2, 1)
        a0.imshow(plt.imread(fus))
        a0.set_axis_off()
        a0.set_title('Fusion (ensamble, de pie)', color='w', fontsize=11)
    a1 = fig.add_subplot(1, 2, 2, projection='3d', facecolor='#2b2f3a')
    dibujar(a1, piezas(q_fusion), elev, azim, 'URDF del gemelo con barras, cinematica del URDF, mismos angulos')
    fig.tight_layout()
    salidas.append(VISTAS / 'comparacion_fusion_urdf.png')
    fig.savefig(salidas[-1], dpi=110, facecolor=fig.get_facecolor())
    plt.close(fig)

    trote = {}
    for p in PATAS:      # un medio ciclo de trote: DI y TD en el aire, DD y TI apoyadas y atras
        aire = p in ('di', 'td')
        trote.update({p + '_abd_joint': 0.0, p + '_cadera_joint': -0.35 if aire else -0.85,
                      p + '_rodilla_joint': 1.65 if aire else 1.30})
    poses = (('echado', q_pose(0.0, -1.2125, 2.3038)), ('agachado', q_pose(0.0, -0.95, 1.85)),
             ('trote (DI y TD en el aire)', trote), ('abduccion +0,3 rad', q_pose(0.3, -0.6981, 1.3528)))
    fig = plt.figure(figsize=(16, 9), facecolor='#2b2f3a')
    for i, (n, q) in enumerate(poses):
        ax = fig.add_subplot(2, 2, i + 1, projection='3d', facecolor='#2b2f3a')
        dibujar(ax, piezas(q), elev if i != 3 else 10.0, azim if i != 3 else 0.0, n)
    fig.tight_layout()
    salidas.append(VISTAS / 'poses_urdf_barras.png')
    fig.savefig(salidas[-1], dpi=100, facecolor=fig.get_facecolor())
    plt.close(fig)
    return salidas


# ------------------------------------------------------------------------------------------------ principal
def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--sin-fusion', action='store_true', help='usar lo ya exportado en mallas/_fusion')
    ap.add_argument('--sin-vistas', action='store_true')
    args = ap.parse_args()
    if not args.sin_fusion:
        exportar_de_fusion()
    ind, cuerpos = cargar()
    if ind.get('pendiente'):
        print('AVISO: Fusion tenia un movimiento pendiente al exportar')
    descartados = asignar(ind, cuerpos)
    texto = URDF_ORIGEN.read_text(encoding='utf-8')
    raiz = ET.fromstring(texto)
    juntas = leer_juntas(raiz)
    r_pie = float(raiz.find("link[@name='di_pie']/collision/geometry/sphere").get('radius'))
    q, peor_rel = pose_de_fusion(ind)
    T = fk(juntas, q)
    print('pose de Fusion: cadera %.3f, rodilla %.3f grados en las 4 patas | barras fuera de las relaciones del '
          'paralelogramo: %.4f grados' % (math.degrees(q['di_cadera_joint']), math.degrees(q['di_rodilla_joint']),
                                           peor_rel))
    marcos_b, juntas_b, ojos = barras(ind, T, q)
    marcos = dict(T, **marcos_b)

    # Mallas por eslabon y material, en el marco del eslabon
    grupos = {}
    for c in cuerpos:
        if c['eslabon']:
            grupos.setdefault((c['eslabon'], c['material']), []).append((c['v'], c['t']))
    locales, mundo, visuales = {}, {}, {}
    for f in MALLAS.glob('*.stl'):
        f.unlink()
    por_eslabon = {}
    for (e, mat), partes in sorted(grupos.items()):
        v, t = juntar(partes)
        mundo[(e, mat)] = (v, t)
        locales[(e, mat)] = (a_local(marcos[e], v), t)
        por_eslabon[e] = por_eslabon.get(e, 0) + len(t)
    for e, n in por_eslabon.items():
        if n > LIMITE_TRI:
            for clave in [k for k in locales if k[0] == e]:
                v, t = simplificar(*locales[clave], 0.0006)
                print('%s/%s simplificado: %d -> %d triangulos' % (clave + (len(locales[clave][1]), len(t))))
                locales[clave] = (v, t)
            por_eslabon[e] = sum(len(locales[k][1]) for k in locales if k[0] == e)
    for (e, mat), (v, t) in sorted(locales.items()):
        archivo = '%s__%s.stl' % (e, mat)
        escribir_stl(MALLAS / archivo, v, t)
        visuales.setdefault(e, []).append((archivo, mat))
    print('%d cuerpos en %d eslabones (%d internos del servo descartados), %d STL, %d triangulos' % (
        sum(1 for c in cuerpos if c['eslabon']), len(por_eslabon), descartados, len(locales),
        sum(por_eslabon.values())))

    # URDF
    v1 = nuevo_urdf(texto, visuales)
    guardar_urdf(v1, SALIDAS['v1'], 'Version para RViz y Gazebo: las mismas juntas que el URDF original, sin barras.')
    vb = nuevo_urdf(texto, visuales, juntas_b)
    guardar_urdf(vb, SALIDAS['barras'], 'Version con las barras de la rodilla (juntas mimic): SOLO RViz.')
    r = subprocess.run(['wsl', '-d', 'Ubuntu-22.04', '--', 'bash', '-lc',
                        'source /opt/ros/humble/setup.bash && source ~/ros2_ws/install/setup.bash && '
                        'xacro %s gazebo:=true' % XACRO_WSL],
                       capture_output=True, text=True, encoding='utf-8')
    xg = None
    if r.returncode == 0 and '<robot' in r.stdout:
        xg = r.stdout[r.stdout.index('<robot'):]
        vg = nuevo_urdf(xg, visuales)
        guardar_urdf(vg, SALIDAS['gazebo'], 'Version para Gazebo: el xacro con gazebo:=true (ros2_control, IMU, '
                                            'contactos), sin barras.')
    else:
        print('no se pudo generar la version de Gazebo: %s' % (r.stderr.strip()[-300:] or 'sin salida'))

    # Verificacion 0: releidos del disco, fuera de los visuales (y de las barras) son el URDF de origen
    barras_fuera = frozenset({j['hijo'] for j in juntas_b} | {j['nombre'] for j in juntas_b})
    origen = {'v1': esqueleto(raiz), 'barras': esqueleto(raiz)}
    if xg:
        origen['gazebo'] = esqueleto(ET.fromstring(xg))
    elif SALIDAS['gazebo'].exists():
        print('AVISO: %s es de una corrida anterior' % SALIDAS['gazebo'].name)
    escritos = {k: ET.parse(SALIDAS[k]).getroot() for k in origen}
    for k, robot in escritos.items():
        igual = esqueleto(robot, barras_fuera if k == 'barras' else frozenset()) == origen[k]
        print('%s: %s | %d mallas visuales, %d juntas mimic' % (
            SALIDAS[k].name, 'fuera de los visuales, IGUAL a su URDF de origen' if igual else 'DIFIERE de su origen',
            len(robot.findall('link/visual/geometry/mesh')), len(robot.findall('joint/mimic'))))
        if not igual:
            raise SystemExit('el URDF del gemelo cambio algo mas que los visuales')
    juntas_w = leer_juntas(escritos['barras'])

    # Verificacion 1: ejes de las uniones de Fusion en el marco de cada eslabon
    org = {u['nombre']: np.array(u['origen_cm']) / 100.0 for u in ind['uniones'] if 'origen_cm' in u}
    eje = {u['nombre']: np.array(u['eje']) for u in ind['uniones'] if 'eje' in u}
    informe = {'triangulos': {e: n for e, n in sorted(por_eslabon.items())}, 'ejes_mm': {}, 'pies': {}}
    print('\nejes de Fusion en el marco del URDF (distancia al eje del URDF, mm | angulo, grados):')
    for p in PATAS:
        P = p.upper()
        Th, Tm, Tt = T[p + '_horquilla'], T[p + '_muslo'], T[p + '_tibia']
        sy = 1 if p in ('di', 'ti') else -1
        chequeos = []
        for nombre, Tl, punto, dir_urdf in (
                ('q0 abducción', Th, np.zeros(3), np.array([1.0, 0, 0])),
                ('q1 cadera', Th, np.array([0, 0.040 * sy, -0.030]), np.array([0, 1.0, 0])),
                ('q1 cadera', Tm, np.zeros(3), np.array([0, 1.0, 0])),
                ('q2 rodilla', Tm, np.array([0, 0, -0.090]), np.array([0, 1.0, 0])),
                ('q2 rodilla', Tt, np.zeros(3), np.array([0, 1.0, 0]))):
            n = '%s giro: %s' % (P, nombre)
            p0, dl = a_local(Tl, org[n]), Tl[:3, :3].T @ eje[n]
            chequeos.append((dist_linea(punto, p0, dl) * 1000, angulo(dl, dir_urdf)))
        informe['ejes_mm'][p] = {'horquilla': max(chequeos[0][0], chequeos[1][0]), 'muslo': max(chequeos[2][0],
                                 chequeos[3][0]), 'tibia': chequeos[4][0],
                                 'angulo_max': max(c[1] for c in chequeos)}
        # Pie: la esfera de colision del URDF (r 13 mm en el origen del pie) contra la malla impresa. En el marco del
        # pie, el radio de la parte de abajo; en el mundo de Fusion (de pie), su punto mas bajo contra el de la esfera.
        vp, _ = locales[(p + '_pie', 'pie')]
        abajo = vp[vp[:, 2] < 0]
        radio = float(np.linalg.norm(abajo, axis=1).max()) * 1000
        wz = float(mundo[(p + '_pie', 'pie')][0][:, 2].min())
        suelo = (wz - (T[p + '_pie'][2, 3] - r_pie)) * 1000
        informe['pies'][p] = {'radio_malla_mm': round(radio, 3), 'suelo_malla_menos_esfera_mm': round(suelo, 3)}
        print('  %s: abduccion %.4f | cadera en la horquilla %.4f | cadera en el muslo %.4f | rodilla en el muslo %.4f '
              '| rodilla en la tibia %.4f | angulo max %.5f | pie: radio de la malla %.2f mm (esfera %.1f), su punto '
              'mas bajo de pie queda %+.2f mm respecto al de la esfera' % (
                  P, chequeos[0][0], chequeos[1][0], chequeos[2][0], chequeos[3][0], chequeos[4][0],
                  max(c[1] for c in chequeos), radio, r_pie * 1000, suelo))

    # Verificacion 2: cajas de cada eslabon puesto con la cinematica del URDF escrito (con barras) contra las de Fusion
    Tb = fk(juntas_w, q)
    peor_caja = 0.0
    for (e, mat), (v, t) in locales.items():
        w = a_mundo(Tb[e], v)
        if len(v) == len(mundo[(e, mat)][0]):
            peor_caja = max(peor_caja, float(np.abs(w.min(0) - mundo[(e, mat)][0].min(0)).max()),
                            float(np.abs(w.max(0) - mundo[(e, mat)][0].max(0)).max()))
    informe['cajas_mm'] = peor_caja * 1000
    print('cajas de los eslabones puestos con el URDF (version con barras) contra Fusion: %.6f mm' % (peor_caja * 1000))

    # Verificacion 3: cierre de los paralelogramos con las juntas mimic, en otras poses
    rng = np.random.default_rng(3)
    poses = [q_pose(0, -0.6981, 1.3528), q_pose(0, -0.95, 1.85), q_pose(0, -1.2125, 2.3038)]
    while len(poses) < 300:
        q1, q2 = rng.uniform(-1.7453, 0.7854), rng.uniform(0.7854, 2.3038)
        if -0.2356 <= q1 + q2 <= 1.5097:
            poses.append(q_pose(rng.uniform(-0.4608, 0.4608), q1, q2))
    loc = {}
    for p in PATAS:
        loc[p] = {'T_bl': a_local(marcos[p + '_biela_larga'], ojos[p]['T']), 'T_ti': a_local(T[p + '_tibia'], ojos[p]['T']),
                  'B1_bc': a_local(marcos[p + '_biela_corta'], ojos[p]['B1']),
                  'B1_ba': a_local(marcos[p + '_balancin'], ojos[p]['B1'])}
    peor_T = peor_B1 = 0.0
    for qq in poses:
        Tq = fk(juntas_w, qq)
        for p in PATAS:
            peor_T = max(peor_T, np.linalg.norm(a_mundo(Tq[p + '_biela_larga'], loc[p]['T_bl']) -
                                                a_mundo(Tq[p + '_tibia'], loc[p]['T_ti'])))
            peor_B1 = max(peor_B1, np.linalg.norm(a_mundo(Tq[p + '_biela_corta'], loc[p]['B1_bc']) -
                                                  a_mundo(Tq[p + '_balancin'], loc[p]['B1_ba'])))
    informe['cierre_mm'] = {'T': peor_T * 1000, 'B1': peor_B1 * 1000, 'poses': len(poses)}
    print('cierre de los paralelogramos en %d poses (de pie, agachado, echado y al azar dentro de los limites): '
          'ojo T %.4f mm, ojo B1 %.4f mm' % (len(poses), peor_T * 1000, peor_B1 * 1000))
    (VISTAS).mkdir(parents=True, exist_ok=True)
    (VISTAS / 'informe_mallas.json').write_text(json.dumps(informe, indent=1, ensure_ascii=False), encoding='utf-8')
    print('triangulos por eslabon: %s' % ', '.join('%s %d' % kv for kv in informe['triangulos'].items()))
    if not args.sin_vistas:
        for s in vistas(locales, juntas_w, q):
            print('vista:', s)


if __name__ == '__main__':
    main()
