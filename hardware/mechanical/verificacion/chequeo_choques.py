# -*- coding: utf-8 -*-
"""Chequeo de choques de un despiece extraído con v5_extraer.js (posición armada, E = 0).
Reporta solo lo que es nuevo o cambió respecto a la v4: sólido-sólido, cable-sólido y cable-cable.
Las curvas de los cables se evalúan como CatmullRomCurve3 'centripetal' de three.js r128.
Uso: python v5_chequeo.py geo_v5.json geo_v4.json"""
import json, math, sys
sys.stdout.reconfigure(encoding='utf-8')
V5 = json.load(open(sys.argv[1], encoding='utf-8'))
V4 = json.load(open(sys.argv[2], encoding='utf-8'))

def clave_geo(g):
    return json.dumps({k: (round(v, 3) if isinstance(v, float) else v) for k, v in g.items() if k not in ('color', 'transp')}, sort_keys=True, default=str)
def clave_cable(c):
    return json.dumps([[round(p[0], 2), round(p[1], 2), round(p[2], 2), p[3]] for p in c['pts']] + [round(c['r'], 2)])
GEO4 = {clave_geo(r['geo']) for r in V4['reg'] if r['geo']}
CAB4 = {clave_cable(c) for c in V4['cables']}

# ------------------------------------------------------------ sólidos
class S:
    def __init__(s, r, i):
        g = r['geo']; s.i = i; s.r = r; s.g = g; s.f = g['forma']; s.bb = g.get('bb')
        s.capa = r['capa']; s.info = (r['info'] or '')[:70]; s.L = r['linea']
        s.nuevo = clave_geo(g) not in GEO4
        s.transp = g.get('transp', False)
    def nombre(s): return 'L%d %s' % (s.L, s.info or ('(%s %s)' % (s.capa, s.f)))

def dist(s, p):
    x, y, z = p; g = s.g
    if s.f in ('caja', 'barra'):
        b = s.bb
        if s.f == 'barra':   # barra en el plano XZ: distancia a un rectángulo girado
            A, B = g['A'], g['B']; dx, dz = B[0] - A[0], B[1] - A[1]; L = math.hypot(dx, dz); ux, uz = dx / L, dz / L
            px, pz = x - A[0], z - A[1]; u = px * ux + pz * uz; v = -px * uz + pz * ux
            du = max(-u, u - L); dv = abs(v) - g['ancho'] / 2; dy = max(g['y0'] - y, y - g['y1'])
            d = [du, dv, dy]
            if all(t <= 0 for t in d): return max(d)
            return math.sqrt(sum(max(t, 0) ** 2 for t in d))
        dx = max(b[0] - x, x - b[1]); dy = max(b[2] - y, y - b[3]); dz = max(b[4] - z, z - b[5])
        if dx <= 0 and dy <= 0 and dz <= 0: return max(dx, dy, dz)
        return math.sqrt(max(dx, 0) ** 2 + max(dy, 0) ** 2 + max(dz, 0) ** 2)
    if s.f == 'placa':
        b = s.bb; u, v = {'xy': (x, y), 'yz': (y, z), 'xz': (x, z)}[g['plano']]
        w = {'xy': z, 'yz': x, 'xz': y}[g['plano']]; lo, hi = g['a0'], g['a0'] + g['t']
        r0 = g['rect']
        # distancia 2D a la región (rectángulo menos huecos), negativa dentro
        dr = max(r0[0] - u, u - r0[1], r0[2] - v, v - r0[3])
        d2 = dr
        for h in g['huecos']:
            if isinstance(h, dict):
                dh = h['r'] - math.hypot(u - h['c'][0], v - h['c'][1])          # positiva dentro del hueco
            else:
                dh = min(u - h[0], h[1] - u, v - h[2], h[3] - v)
            d2 = max(d2, dh)                                                   # región = rect ∩ no-hueco
        dw = max(lo - w, w - hi)
        if d2 <= 0 and dw <= 0: return max(d2, dw)
        return math.sqrt(max(d2, 0) ** 2 + max(dw, 0) ** 2)
    if s.f == 'cil':
        e = g['eje']
        if e == 'z': u, v, w = x, y, z
        elif e == 'x': u, v, w = y, z, x
        else: u, v, w = x, z, y
        dr = math.hypot(u - g['c1'], v - g['c2']) - g['r']; da = max(g['a0'] - w, w - g['a1'])
        if dr <= 0 and da <= 0: return max(dr, da)
        return math.sqrt(max(dr, 0) ** 2 + max(da, 0) ** 2)
    if s.f == 'esfera':
        c = g['c']; return math.dist(p, (c['x'], c['y'], c['z'])) - g['r']
    return 99

def superficie(s, paso=0.7):
    b = s.bb
    def rng(a0, a1):
        n = max(2, int(math.ceil((a1 - a0) / paso)) + 1)
        return [a0 + (a1 - a0) * i / (n - 1) for i in range(n)]
    pts = []
    if s.f in ('caja', 'placa', 'barra'):
        X, Y, Z = rng(b[0], b[1]), rng(b[2], b[3]), rng(b[4], b[5])
        for x in X:
            for y in Y: pts += [(x, y, b[4]), (x, y, b[5])]
            for z in Z: pts += [(x, b[2], z), (x, b[3], z)]
        for y in Y:
            for z in Z: pts += [(b[0], y, z), (b[1], y, z)]
        if s.f != 'caja': pts = [p for p in pts if dist(s, p) < 0.4]
    elif s.f == 'cil':
        g = s.g; A = rng(g['a0'], g['a1']); n = max(12, int(2 * math.pi * g['r'] / paso))
        for a in A:
            for k in range(n):
                t = 2 * math.pi * k / n; u = g['c1'] + g['r'] * math.cos(t); v = g['c2'] + g['r'] * math.sin(t)
                pts.append({'z': (u, v, a), 'x': (a, u, v), 'y': (u, a, v)}[g['eje']])
        for rr in (0, g['r'] / 2):
            for a in (g['a0'], g['a1']):
                for k in range(8):
                    t = 2 * math.pi * k / 8; u = g['c1'] + rr * math.cos(t); v = g['c2'] + rr * math.sin(t)
                    pts.append({'z': (u, v, a), 'x': (a, u, v), 'y': (u, a, v)}[g['eje']])
    elif s.f == 'esfera':
        c = s.g['c']; R = s.g['r']
        for i in range(12):
            for k in range(24):
                th = math.pi * i / 11; ph = 2 * math.pi * k / 24
                pts.append((c['x'] + R * math.sin(th) * math.cos(ph), c['y'] + R * math.sin(th) * math.sin(ph), c['z'] + R * math.cos(th)))
    return pts

def solapan(a, b, m=0.0):
    A, B = a.bb, b.bb
    return all(A[2 * i] - m < B[2 * i + 1] and B[2 * i] - m < A[2 * i + 1] for i in range(3))

SOL = [S(r, i) for i, r in enumerate(V5['reg']) if r['geo'] and r['geo']['forma'] not in ('lazo', 'toro') and r['capa'] not in ('barrido', 'conector')]
CACHE = {}
def sup(s):
    if s.i not in CACHE: CACHE[s.i] = superficie(s)
    return CACHE[s.i]
def penetracion(a, b):
    """profundidad aproximada de interpenetración (positiva = choque)."""
    da = min(dist(b, p) for p in sup(a)); db = min(dist(a, p) for p in sup(b))
    return -min(da, db)

print('=== SÓLIDO-SÓLIDO (penetración > 0,05 mm; al menos uno nuevo o cambiado; sin pieza-pieza ni unión-pieza) ===')
res = []
for ia, a in enumerate(SOL):
    for b in SOL[ia + 1:]:
        if not (a.nuevo or b.nuevo): continue
        if a.capa == 'pieza' and b.capa == 'pieza': continue
        if {a.capa, b.capa} == {'union', 'pieza'}: continue
        if not solapan(a, b, 0.05): continue
        pe = penetracion(a, b)
        if pe > 0.05: res.append((pe, a.nombre(), b.nombre()))
for pe, a, b in sorted(res, reverse=True):
    print('%6.2f  %s  ×  %s' % (pe, a, b))
print('total', len(res))

# ------------------------------------------------------------ cables (CatmullRomCurve3 centripetal de three.js)
def crc(pts, n_por_tramo=24):
    P = [tuple(p[:3]) for p in pts]; l = len(P); out = []
    def sub(a, b): return tuple(a[k] - b[k] for k in range(3))
    def add2(a, b): return tuple(2 * a[k] - b[k] for k in range(3))
    N = (l - 1) * n_por_tramo
    for j in range(N + 1):
        t = j / N; p = (l - 1) * t; ip = int(math.floor(p)); w = p - ip
        if w == 0 and ip == l - 1: ip = l - 2; w = 1
        p0 = P[ip - 1] if ip > 0 else add2(P[0], P[1])
        p1 = P[ip]; p2 = P[ip + 1]
        p3 = P[ip + 2] if ip + 2 < l else add2(P[l - 1], P[l - 2])
        d = lambda a, b: sum((a[k] - b[k]) ** 2 for k in range(3)) ** 0.25
        dt0, dt1, dt2 = d(p0, p1), d(p1, p2), d(p2, p3)
        if dt1 < 1e-4: dt1 = 1.0
        if dt0 < 1e-4: dt0 = dt1
        if dt2 < 1e-4: dt2 = dt1
        q = []
        for k in range(3):
            x0, x1, x2, x3 = p0[k], p1[k], p2[k], p3[k]
            t1 = ((x1 - x0) / dt0 - (x2 - x0) / (dt0 + dt1) + (x2 - x1) / dt1) * dt1
            t2 = ((x2 - x1) / dt1 - (x3 - x1) / (dt1 + dt2) + (x3 - x2) / dt2) * dt1
            c0, c1, c2, c3 = x1, t1, -3 * x1 + 3 * x2 - 2 * t1 - t2, 2 * x1 - 2 * x2 + t1 + t2
            q.append(c0 + c1 * w + c2 * w * w + c3 * w * w * w)
        out.append(tuple(q))
    # longitud acumulada
    s = [0.0]
    for a, b in zip(out, out[1:]): s.append(s[-1] + math.dist(a, b))
    return out, s

CAB = []
for i, c in enumerate(V5['cables']):
    m, s = crc(c['pts'])
    CAB.append({'i': i, 'c': c, 'm': m, 's': s, 'nuevo': clave_cable(c) not in CAB4, 'nom': 'L%d %s' % (c['linea'], (c['info'] or '')[:60]), 'col': c['color']})

EXTREMO = 4.0   # mm de cada extremo que se ignoran (ahí los cables entran en su componente o se juntan con otro)
print('\n=== CABLE-SÓLIDO (penetración > 0,1 mm, fuera de 4 mm de los extremos; cable o sólido nuevo) ===')
res = []
for C in CAB:
    r = C['c']['r']; L = C['s'][-1]
    idx = [k for k, sk in enumerate(C['s']) if EXTREMO < sk < L - EXTREMO]
    if not idx: continue
    pts = [C['m'][k] for k in idx]
    xs = [p[0] for p in pts]; ys = [p[1] for p in pts]; zs = [p[2] for p in pts]
    bbc = [min(xs) - r, max(xs) + r, min(ys) - r, max(ys) + r, min(zs) - r, max(zs) + r]
    for s in SOL:
        if not (C['nuevo'] or s.nuevo): continue
        if s.transp: continue                      # horquillas, tapa, alarma y fundas translúcidas
        B = s.bb
        if not all(bbc[2 * k] < B[2 * k + 1] and B[2 * k] < bbc[2 * k + 1] for k in range(3)): continue
        dmin, pmin = min((dist(s, p) - r, p) for p in pts)
        if dmin < -0.1: res.append((dmin, C['nom'], s.nombre(), tuple(round(v, 1) for v in pmin)))
for d, a, b, p in sorted(res):
    print('%6.2f  %s  ×  %s  en %s' % (d, a, b, p))
print('total', len(res))

print('\n=== CABLE-CABLE (solape > 0,05 mm, fuera de 4 mm de los extremos; al menos uno nuevo) ===')
res = []
def mismo_par(a, b):
    pa, pb = a['c']['pts'], b['c']['pts']
    if len(pa) != len(pb) or a['c']['info'] != b['c']['info']: return False
    return all(abs(p[0] - q[0]) < 1e-6 and abs(p[1] - q[1]) < 1e-6 for p, q in zip(pa, pb))
for ia, A in enumerate(CAB):
    for B in CAB[ia + 1:]:
        if not (A['nuevo'] or B['nuevo']): continue
        if mismo_par(A, B): continue
        ra, rb = A['c']['r'], B['c']['r']
        La, Lb = A['s'][-1], B['s'][-1]
        pa = [A['m'][k] for k, sk in enumerate(A['s']) if EXTREMO < sk < La - EXTREMO]
        pb = [B['m'][k] for k, sk in enumerate(B['s']) if EXTREMO < sk < Lb - EXTREMO]
        if not pa or not pb: continue
        # filtro rápido por caja
        ba = [min(p[k] for p in pa) for k in range(3)] + [max(p[k] for p in pa) for k in range(3)]
        bbx = [min(p[k] for p in pb) for k in range(3)] + [max(p[k] for p in pb) for k in range(3)]
        m = ra + rb + 0.1
        if any(ba[k] - m > bbx[k + 3] or bbx[k] - m > ba[k + 3] for k in range(3)): continue
        dmin, pp = 9e9, None
        for p in pa:
            for q in pb:
                d = math.dist(p, q)
                if d < dmin: dmin, pp = d, p
        sol = dmin - ra - rb
        if sol < -0.05: res.append((sol, A['nom'], B['nom'], tuple(round(v, 1) for v in pp)))
for d, a, b, p in sorted(res):
    print('%6.2f  %s  ×  %s  en %s' % (d, a, b, p))
print('total', len(res))
