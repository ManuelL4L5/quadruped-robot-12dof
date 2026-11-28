#!/usr/bin/env python3
"""Marcha estática (crawl) con el HQP de control_hqp.py: una pata por vez, el centro de masa siempre dentro
del triángulo de las tres que apoyan.

Por cada pata, en el orden DI → TD → DD → TI (el del plan de cierre; `orden="lateral"` da TI → DI → TD → DD):
  1. desplazar  (4 apoyos): el centro de masa va al punto más cercano que queda `margen_objetivo` adentro
                del triángulo de las otras tres patas. Con los pies en rectángulo, la diagonal opuesta pasa
                por el centro: sin este desplazamiento, al levantar la pata el CoM quedaría justo en el borde.
     esperar    (4 apoyos, opcional `t_esperar`): quieto, para que el cuerpo termine de llegar.
  2. paso       (3 apoyos): la pata se levanta `altura`, avanza `largo` y baja (seno² en z, mínimo tirón en x,
                el avance empieza cuando ya subió un poco). El CoM queda quieto respecto de los 3 apoyos y,
                como restricción dura, a más de `margen_com` de los bordes del triángulo.
  3. asentar    (4 apoyos): queda quieto un momento.
Al final de todas las patas, el CoM vuelve al centro de los 4 pies.

Niveles del HQP (igual que la nivelación, salvo los pies y el CoM):
  1. pies de apoyo con velocidad cero y el pie en el aire siguiendo su trayectoria
  2. orientación de la base (alabeo y cabeceo de la IMU)
  3. centro de masa (x, y) y altura de la base, respecto del centro de los pies de apoyo
  4. postura de referencia
Desigualdades: límites de las articulaciones, mecanismo de rodilla (q1 + q2) y CoM dentro del polígono de
los pies que apoyan.

El marco es el de la base re-anclada en cada ciclo (control_hqp.py): las posiciones de referencia se dan
respecto del centro de los pies de apoyo, que en el mundo no se mueven.

    python control_marcha.py      # prueba sin robot: 2 ciclos de marcha con una simulación cinemática
"""
import math
import os
import sys

import numpy as np
import pinocchio as pin

AQUI = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, AQUI)
import calibracion as cal  # noqa: E402
import cinematica as cin  # noqa: E402
from control_hqp import ControladorHQP, GRANDE  # noqa: E402

# 21-11, robot real: con margen de 4 cm el cuerpo va y viene 4–9 cm antes de cada paso y los pies resbalan
# al llevarlo hacia atrás. Se probó el orden lateral (TI → DI → TD → DD): con estos pies (20 × 17 cm) y
# este margen, el CoM se mueve casi lo mismo (`python control_marcha.py --comparar`), así que se queda el
# diagonal. Lo que sí ahorra es ir al punto más cercano con el margen (objetivo "cercano"): ~12 % menos.
ORDENES = {"lateral": ("ti", "di", "td", "dd"), "diagonal": ("di", "td", "dd", "ti")}
ORDEN = ORDENES["diagonal"]
IDX = {p: i for i, p in enumerate(cin.PATAS)}            # di 0, dd 1, ti 2, td 3


def minimo_tiron(s):
    s = min(max(s, 0.0), 1.0)
    return s ** 3 * (10 - 15 * s + 6 * s * s)


def margen_poligono(punto, vertices):
    """Distancia (positiva = adentro) del punto al borde más cercano de un polígono convexo."""
    c = np.mean(vertices, axis=0)
    orden = sorted(range(len(vertices)), key=lambda i: math.atan2(vertices[i][1] - c[1], vertices[i][0] - c[0]))
    V = [np.asarray(vertices[i], float) for i in orden]
    m = math.inf
    for a, b in zip(V, V[1:] + V[:1]):
        t = b - a
        n = np.array([t[1], -t[0]]) / np.linalg.norm(t)
        if n @ (c - a) > 0:
            n = -n                                          # normal hacia afuera
        m = min(m, n @ (a - np.asarray(punto, float)))
    return m


def punto_con_margen(inicio, vertices, margen):
    """Sobre el segmento del `inicio` al incentro del triángulo, el primer punto con `margen` adentro."""
    V = [np.asarray(v, float) for v in vertices]
    a, b, c = V
    la, lb, lc = np.linalg.norm(b - c), np.linalg.norm(a - c), np.linalg.norm(a - b)
    incentro = (la * a + lb * b + lc * c) / (la + lb + lc)
    inicio = np.asarray(inicio, float)
    if margen_poligono(inicio, V) >= margen:
        return inicio
    lo, hi = 0.0, 1.0
    if margen_poligono(incentro, V) < margen:
        return incentro                                     # el triángulo no da para ese margen
    for _ in range(40):
        mid = 0.5 * (lo + hi)
        if margen_poligono(inicio + mid * (incentro - inicio), V) >= margen:
            hi = mid
        else:
            lo = mid
    return inicio + hi * (incentro - inicio)


def punto_cercano_con_margen(inicio, vertices, margen):
    """El punto más cercano al `inicio` que queda a `margen` o más adentro del triángulo (el triángulo
    encogido `margen` es semejante, con centro en el incentro). Mueve el CoM lo mínimo necesario."""
    V = [np.asarray(v, float) for v in vertices]
    a, b, c = V
    la, lb, lc = np.linalg.norm(b - c), np.linalg.norm(a - c), np.linalg.norm(a - b)
    incentro = (la * a + lb * b + lc * c) / (la + lb + lc)
    r = margen_poligono(incentro, V)                          # radio inscrito
    inicio = np.asarray(inicio, float)
    if r <= margen:
        return incentro
    if margen_poligono(inicio, V) >= margen:
        return inicio
    W = [incentro + (v - incentro) * (r - margen) / r for v in V]
    mejor, d_mejor = None, math.inf
    for p, q in zip(W, W[1:] + W[:1]):
        t = q - p
        s = min(max((inicio - p) @ t / (t @ t), 0.0), 1.0)
        x = p + s * t
        if np.linalg.norm(x - inicio) < d_mejor:
            mejor, d_mejor = x, np.linalg.norm(x - inicio)
    return mejor


class ControladorMarcha(ControladorHQP):
    def __init__(self, dt=0.02, largo=0.04, altura=0.03, t_desplazar=1.2, t_paso=1.0, t_asentar=0.3,
                 margen_com=0.010, margen_objetivo=0.025, k_com=3.0, bajar_extra=0.012, precarga=0.002,
                 t_esperar=0.0, orden="diagonal", objetivo="cercano", **kw):
        super().__init__(dt=dt, margen_com=margen_com, **kw)
        self.largo, self.altura = largo, altura
        # objetivo del CoM antes de cada paso: "cercano" = lo mínimo para tener el margen (21-11);
        # "incentro" = sobre la recta hacia el incentro (lo de antes, mueve más el cuerpo)
        self.orden = ORDENES[orden] if isinstance(orden, str) else tuple(orden)
        self.objetivo_com = punto_cercano_con_margen if objetivo == "cercano" else punto_con_margen
        # 21-11, robot real: con el CoM recién llegado al triángulo, el cuerpo todavía se movía y se volcó hacia
        # la pata levantada. `t_esperar`: pausa con los 4 apoyos entre desplazar y el paso (fase «esperar»).
        self.t_esperar = t_esperar
        # 20-11, Gazebo: con los servos que ceden bajo carga y la base nivelada con la IMU, el «suelo» del modelo
        # se inclina respecto del real y el pie volvía 7–13 mm en el aire. Ahora baja hasta el plano de los
        # apoyos menos `bajar_extra`, y si hay sensor de contacto se queda donde tocó (menos `precarga`).
        self.bajar_extra, self.precarga = bajar_extra, precarga
        self.t_desplazar, self.t_paso, self.t_asentar = t_desplazar, t_paso, t_asentar
        self.margen_objetivo, self.k_com = margen_objetivo, k_com

    # ---------------------------------------------------------------- plan
    def plan(self, ciclos, orden=None):
        """Lista de fases: (tipo, pata, duración)."""
        fases = []
        for _ in range(ciclos):
            for p in orden or self.orden:
                fases.append(("desplazar", p, self.t_desplazar))
                if self.t_esperar > 0:
                    fases.append(("esperar", p, self.t_esperar))
                fases += [("paso", p, self.t_paso), ("asentar", p, self.t_asentar)]
        fases.append(("centrar", None, self.t_desplazar))
        return fases

    def iniciar_marcha(self, q_art, acel, q_postura=None):
        self.iniciar(q_art, acel, q_postura=q_postura)
        m, d = self.modelo, self.datos
        q = self._estado(acel)
        pin.forwardKinematics(m, d, q)
        pin.updateFramePlacements(m, d)
        P = np.array([d.oMf[f].translation for f in self.f_pies])
        com = pin.centerOfMass(m, d, q)
        self.altura_base = d.oMf[self.f_base].translation[2] - P[:, 2].mean()
        self.com_centro = com[:2] - P[:, :2].mean(axis=0)      # CoM respecto del centro de los 4 pies
        self.fase = None

    def _geometria(self, acel):
        m, d = self.modelo, self.datos
        q = self._estado(acel)
        pin.computeJointJacobians(m, d, q)
        pin.updateFramePlacements(m, d)
        P = np.array([d.oMf[f].translation for f in self.f_pies])
        com = pin.centerOfMass(m, d, q)
        return q, P, com

    def entrar(self, fase, acel):
        """Prepara una fase: referencias relativas a los pies de apoyo, tomadas del estado actual."""
        tipo, pata, dur = fase
        q, P, com = self._geometria(acel)
        apoyos = [True] * 4
        if tipo == "paso":
            apoyos[IDX[pata]] = False
        c = P[apoyos].mean(axis=0)
        self.fase = {"tipo": tipo, "pata": pata, "dur": dur, "apoyos": apoyos, "t": 0.0,
                     "com_ini": com[:2] - c[:2]}
        if tipo == "desplazar":
            otras = [P[i, :2] for i in range(4) if i != IDX[pata]]
            destino = self.objetivo_com(com[:2], otras, self.margen_objetivo)
            self.fase["com_fin"] = destino - c[:2]
        elif tipo == "centrar":
            self.fase["com_fin"] = self.com_centro
        else:
            self.fase["com_fin"] = self.fase["com_ini"]
        if tipo == "paso":
            i = IDX[pata]
            self.fase["r0"] = P[i] - c                      # pie en el aire respecto del centro de los apoyos
            self.fase["margen_inicio"] = margen_poligono(com[:2], [P[j, :2] for j in range(4) if apoyos[j]])
            # llegada: el plano de los 3 apoyos bajo el punto de llegada, un poco más abajo
            A = np.array([[P[j, 0], P[j, 1], 1.0] for j in range(4) if apoyos[j]])
            a_, b_, d_ = np.linalg.solve(A, np.array([P[j, 2] for j in range(4) if apoyos[j]]))
            xy_fin = P[i, :2] + np.array([self.largo, 0.0])
            z_fin = a_ * xy_fin[0] + b_ * xy_fin[1] + d_ - self.bajar_extra
            self.fase["dz_fin"] = (z_fin - c[2]) - self.fase["r0"][2]
            self.fase["tocado"] = None                      # posición (relativa) donde tocó el suelo

    def _ref_pie(self, s):
        f = self.fase
        if f.get("tocado") is not None:
            return f["tocado"]
        s = min(max(s, 0.0), 1.0)
        sx = minimo_tiron((s - 0.15) / 0.7)                  # avanza cuando ya subió
        sz = minimo_tiron((s - 0.5) / 0.5)                   # la llegada más baja se aplica al bajar
        return f["r0"] + np.array([self.largo * sx, 0.0, self.altura * math.sin(math.pi * s) ** 2 + f["dz_fin"] * sz])

    def bajar_pie(self):
        """Reflejo: el pie en el aire baja ya a la altura de llegada (desde su xy actual). Devuelve True si
        había un pie en el aire que todavía no estaba bajando."""
        f = self.fase
        if f is None or f["tipo"] != "paso" or f.get("tocado") is not None or f.get("bajar_ya"):
            return False
        f["bajar_ya"] = True
        f["dur"] = max(f["dur"], f["t"] + 0.4)       # tiempo para que llegue abajo antes de asentar
        return True

    # ---------------------------------------------------------------- un ciclo
    def paso_marcha(self, acel, toca=None):
        """toca: si el pie en el aire está tocando el suelo (sensor de contacto o FSR); None = sin sensor."""
        f = self.fase
        m, d, dt = self.modelo, self.datos, self.dt
        q, P, com = self._geometria(acel)
        J_com = pin.jacobianCenterOfMass(m, d, q)
        apoyos = f["apoyos"]
        c = P[apoyos].mean(axis=0)
        s = min(f["t"] / f["dur"], 1.0)
        s_sig = min((f["t"] + dt) / f["dur"], 1.0)
        if f["tipo"] == "paso" and f.get("bajar_ya") and f.get("tocado") is None:
            # reflejo (ver bajar_pie): el pie baja desde donde está hasta la altura de llegada, sin avanzar más
            i = apoyos.index(False)
            r = P[i] - c
            f["tocado"] = np.array([r[0], r[1], f["r0"][2] + f["dz_fin"]])
            f["t_toque"] = f["t"]
        if f["tipo"] == "paso" and toca and s > 0.6 and f.get("tocado") is None:
            i = apoyos.index(False)
            f["tocado"] = P[i] - c - np.array([0.0, 0.0, self.precarga])   # tocó: se queda ahí, apenas más abajo
            f["t_toque"] = f["t"]

        # nivel 1: pies (apoyo: velocidad cero; en el aire: trayectoria con alimentación directa)
        filas, obj = [], []
        for i, fr in enumerate(self.f_pies):
            J = pin.getFrameJacobian(m, d, fr, pin.LOCAL_WORLD_ALIGNED)[:3]
            filas.append(J)
            if apoyos[i]:
                obj.append(np.zeros(3))
            else:
                ref = c + self._ref_pie(s)
                ff = (self._ref_pie(s_sig) - self._ref_pie(s)) / dt
                obj.append(ff + self.k_pies * (ref - P[i]))
        J1, v1 = np.vstack(filas), np.concatenate(obj)
        # nivel 2: orientación (a nivel)
        Jb = pin.getFrameJacobian(m, d, self.f_base, pin.LOCAL_WORLD_ALIGNED)
        e2 = pin.log3(d.oMf[self.f_base].rotation.T)          # hacia la base a nivel
        w = self.k_orient * e2
        if np.linalg.norm(w) > self.giro_max:
            w *= self.giro_max / np.linalg.norm(w)
        # nivel 3: CoM (xy) y altura de la base, respecto de los apoyos
        a = minimo_tiron(s)
        com_ref = c[:2] + f["com_ini"] + a * (f["com_fin"] - f["com_ini"])
        a_sig = minimo_tiron(s_sig)
        ff_com = (a_sig - a) * (f["com_fin"] - f["com_ini"]) / dt
        z_ref = c[2] + self.altura_base
        J3 = np.vstack([J_com[:2], Jb[2:3]])
        v3 = np.r_[ff_com + self.k_com * (com_ref - com[:2]), self.k_pos * (z_ref - d.oMf[self.f_base].translation[2])]
        # nivel 4: postura
        S = np.zeros((12, self.nv))
        S[np.arange(12), self.iv] = 1.0
        v4 = self.k_post * (self.q_postura - self.q_art)
        niveles = [(J1, v1), (Jb[3:], w), (J3, v3), (S, v4)]

        # desigualdades
        lo = np.full(self.nv, -GRANDE)
        hi = np.full(self.nv, GRANDE)
        lo[self.iv] = np.maximum(-self.vel_max, (self.q_min - self.q_art) / dt)
        hi[self.iv] = np.minimum(self.vel_max, (self.q_max - self.q_art) / dt)
        malo = lo > hi
        lo[malo] = hi[malo] = 0.5 * (lo[malo] + hi[malo])
        C, cl, cu = [], [], []
        for k in range(4):
            fila = np.zeros(self.nv)
            fila[self.iv[3 * k + 1]] = fila[self.iv[3 * k + 2]] = dt
            sm = self.q_art[3 * k + 1] + self.q_art[3 * k + 2]
            C.append(fila)
            cl.append(self.lim_tibia[0] - sm)
            cu.append(self.lim_tibia[1] - sm)
        V = [P[i, :2] for i in range(4) if apoyos[i]]
        cen = np.mean(V, axis=0)
        orden = sorted(range(len(V)), key=lambda i: math.atan2(V[i][1] - cen[1], V[i][0] - cen[0]))
        V = [V[i] for i in orden]
        margen_min = math.inf
        for a_, b_ in zip(V, V[1:] + V[:1]):
            t = b_ - a_
            n = np.array([t[1], -t[0]]) / np.linalg.norm(t)
            if n @ (cen - a_) > 0:
                n = -n
            dist = n @ (a_ - com[:2])
            margen_min = min(margen_min, dist)
            C.append(dt * (n @ J_com[:2]))
            cl.append(-GRANDE)
            cu.append(dist - self.margen_com)
        C, cl, cu = np.array(C), np.array(cl), np.array(cu)

        v, residuos = self._hqp(niveles, lo, hi, C, cl, cu)
        q_sig = pin.integrate(m, q, v * dt)
        self.q_art = np.array(q_sig[self.iq])
        f["t"] += dt
        err_pie = 0.0
        if not all(apoyos):
            i = apoyos.index(False)
            err_pie = float(np.linalg.norm(c + self._ref_pie(s) - P[i]))
        info = {"alabeo": self.alabeo, "cabeceo": self.cabeceo, "residuos": residuos, "margen_com": margen_min,
                "err_pie": err_pie, "err_com": float(np.linalg.norm(com_ref - com[:2])),
                "vel_art_max": float(np.max(np.abs(v[self.iv]))), "terminada": f["t"] >= f["dur"] - 1e-9}
        return list(self.q_art), info


# ---------------------------------------------------------------- prueba sin robot
def _imu_plana(q_art, apoyos):
    """Acelerómetro de un cuerpo cuyos pies de apoyo están en un plano horizontal (la normal del plano
    de 3 de los apoyos, en el marco del cuerpo)."""
    P = [np.array(p) for p, a in zip(cin.pies(q_art), apoyos) if a][:3]
    n = np.cross(P[1] - P[0], P[2] - P[0])
    n /= np.linalg.norm(n)
    return tuple(n if n[2] > 0 else -n)


def _prueba(orden, objetivo, margen, largo, ciclos=2, detalle=True):
    import time
    ctrl = ControladorMarcha(orden=orden, objetivo=objetivo, margen_objetivo=margen, largo=largo)
    q0 = cal.postura("de_pie")
    ctrl.iniciar_marcha(q0, (0.0, 0.0, 1.0), q_postura=q0)
    fases = ctrl.plan(ciclos=ciclos)
    peor = {"margen": math.inf, "err_pie": 0.0, "err_com": 0.0}
    recorrido, margenes = [], []
    t0 = time.perf_counter()
    n = 0
    for fase in fases:
        acel = _imu_plana(ctrl.q_art, [True] * 4)
        ctrl.entrar(fase, acel)
        if fase[0] in ("desplazar", "centrar"):
            recorrido.append(float(np.linalg.norm(ctrl.fase["com_fin"] - ctrl.fase["com_ini"])))
        if fase[0] == "paso":
            margenes.append(ctrl.fase["margen_inicio"])
            if detalle:
                print(f"{fase[1].upper()}: margen del CoM al levantar {1000 * ctrl.fase['margen_inicio']:.0f} mm")
        while True:
            acel = _imu_plana(ctrl.q_art, ctrl.fase["apoyos"])
            q, info = ctrl.paso_marcha(acel)
            n += 1
            peor["margen"] = min(peor["margen"], info["margen_com"])
            peor["err_pie"] = max(peor["err_pie"], info["err_pie"])
            peor["err_com"] = max(peor["err_com"], info["err_com"])
            prob = cal.problemas(q)
            if prob:
                print("fuera de límites:", prob[0])
                sys.exit(1)
            if info["terminada"]:
                break
    ms = (time.perf_counter() - t0) / n * 1000
    print(f"[{orden}, {objetivo}, margen {1000 * margen:.0f} mm, paso {100 * largo:.0f} cm] desplazamientos del CoM "
          f"antes de cada paso (mm): {' '.join(f'{1000 * v:.0f}' for v in recorrido[:-1])}; total por ciclo "
          f"{1000 * sum(recorrido[:-1]) / ciclos:.0f} mm; margen al levantar {1000 * min(margenes):.0f}–"
          f"{1000 * max(margenes):.0f} mm; mínimo en el paso {1000 * peor['margen']:.0f} mm")
    if not detalle:
        return
    P_fin = cin.pies(ctrl.q_art)
    P_ini = cin.pies(q0)
    print(f"{n} ciclos de control ({n * ctrl.dt:.1f} s), {ms:.1f} ms por ciclo")
    print(f"margen mínimo del CoM {1000 * peor['margen']:.1f} mm; error máx. del pie {1000 * peor['err_pie']:.1f} mm; "
          f"error máx. del CoM {1000 * peor['err_com']:.1f} mm")
    print("pies al final respecto de la base (mm), frente a los de pie:",
          [tuple(round(1000 * (a - b), 1) for a, b in zip(pf, pi)) for pf, pi in zip(P_fin, P_ini)])


if __name__ == "__main__":
    if "--comparar" in sys.argv:
        for orden, objetivo in (("diagonal", "incentro"), ("diagonal", "cercano"), ("lateral", "incentro"),
                                ("lateral", "cercano")):
            for margen in (0.03, 0.04):
                _prueba(orden, objetivo, margen, 0.03, ciclos=2, detalle=False)
    else:
        _prueba("diagonal", "cercano", 0.025, 0.04)
