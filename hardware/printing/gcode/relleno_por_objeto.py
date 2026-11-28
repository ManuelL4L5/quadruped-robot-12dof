# Relleno impreso por objeto en G-codes de Creality Print (OrcaSlicer): material por tipo de linea y
# separacion media de las lineas de relleno giroide (cruces con lineas de barrido), para compararla con
# G-codes de densidad conocida. Uso: python -I relleno_por_objeto.py <gcode> [<gcode> ...]
import collections
import statistics
import sys


def leer(ruta):
    obj = tipo = None
    z = 0.0
    x = y = None
    material = collections.defaultdict(collections.Counter)            # objeto -> tipo -> mm de filamento
    ralo = collections.defaultdict(lambda: collections.defaultdict(list))  # objeto -> z -> segmentos
    global_ = None
    with open(ruta, encoding='utf-8', errors='replace') as f:
        for ln in f:
            if ln[0] == ';':
                if ln.startswith('; printing object '):
                    obj = ln[18:].split(' id:')[0].strip()
                elif ln.startswith('; stop printing object'):
                    obj = None
                elif ln.startswith(';TYPE:'):
                    tipo = ln[6:].strip()
                elif ln.startswith(';Z:'):
                    z = float(ln[3:])
                elif ln.startswith('; sparse_infill_density ='):
                    global_ = ln.split('=')[1].strip()
                continue
            if not (ln.startswith('G1 ') or ln.startswith('G0 ') or ln.startswith('G2 ') or ln.startswith('G3 ')):
                continue
            nx, ny, e = x, y, 0.0
            for p in ln.split(';')[0].split()[1:]:
                c = p[0]
                if c == 'X':
                    nx = float(p[1:])
                elif c == 'Y':
                    ny = float(p[1:])
                elif c == 'E':
                    e = float(p[1:])
            if obj and e > 0 and x is not None and (nx != x or ny != y):
                material[obj][tipo] += e
                if tipo == 'Sparse infill':
                    ralo[obj][z].append((x, y, nx, ny))
            x, y = nx, ny
    return global_, material, ralo


def separacion(segs):
    """Separacion media entre lineas vecinas, en la direccion de barrido con mas cruces."""
    mejor = None
    for eje in (0, 1):
        a, b = (0, 2) if eje == 0 else (1, 3)       # coordenada que fija la linea de barrido
        o0, o1 = (1, 3) if eje == 0 else (0, 2)     # coordenada a lo largo de la linea de barrido
        vals = sorted(v for s in segs for v in (s[a], s[b]))
        if len(vals) < 20:
            continue
        lo, hi = vals[len(vals) // 10], vals[9 * len(vals) // 10]
        gaps = []
        for k in range(15):
            c = lo + (hi - lo) * (k + 0.5) / 15
            cruces = []
            for s in segs:
                p0, p1 = s[a], s[b]
                if (p0 < c <= p1) or (p1 < c <= p0):
                    t = (c - p0) / (p1 - p0)
                    cruces.append(s[o0] + t * (s[o1] - s[o0]))
            cruces.sort()
            gaps += [q - p for p, q in zip(cruces, cruces[1:]) if q - p > 0.2]
        if len(gaps) < 10:
            continue
        med = statistics.median(gaps)
        buenos = [g for g in gaps if g < 3 * med]
        sep = sum(buenos) / len(buenos)
        if mejor is None or sep < mejor:
            mejor = sep
    return mejor


for ruta in sys.argv[1:]:
    g, material, ralo = leer(ruta)
    print(f'\n{ruta.split(chr(92))[-1]}   (global: {g})')
    for obj, tipos in material.items():
        total = sum(tipos.values())
        r = tipos.get('Sparse infill', 0.0)
        s = tipos.get('Internal solid infill', 0.0)
        seps = [separacion(segs) for z, segs in sorted(ralo[obj].items())]
        seps = [v for v in seps if v]
        sep = f'{statistics.median(seps):.2f} mm en {len(seps)} capas' if seps else '-'
        print(f'  {obj}: filamento {total / 1000:6.2f} m | relleno ralo {100 * r / total:4.1f} % |'
              f' solido interno {100 * s / total:4.1f} % | separacion del giroide {sep}')
