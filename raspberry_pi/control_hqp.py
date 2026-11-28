#!/usr/bin/env python3
"""Control cinemático por tareas con prioridades (HQP) del cuadrúpedo, con la IMU en el lazo.

Es la misma estructura que la tarea de la EC2 (A1, ProxQP), con el modelo del robot (URDF, Pinocchio):
cada tarea es  J_i · v = v_i*  con  v_i* = K_i (x_i* − x_i), y la jerarquía se resuelve con un QP por
nivel; lo que logra cada nivel queda fijo (igualdad) para los siguientes.

    Restricciones en todos los niveles (desigualdades duras):
      - límites de las articulaciones (posición llevada a velocidad, y velocidad máxima);
      - límite acoplado del mecanismo de rodilla D: −13,5° ≤ q1 + q2 ≤ 86,5°;
      - centro de masa (proyectado) dentro del polígono de apoyo, con un margen.
    Niveles:
      1. los 4 pies quietos: velocidad cero                      (12 ecuaciones)
      2. la orientación de la base (alabeo y cabeceo medidos con la IMU; guiñada del modelo)   (3)
      3. la posición de la base respecto del centro de los pies, en ejes de la gravedad          (3)
      4. postura de referencia de las articulaciones             (12)

Estimación en cada ciclo: la orientación de la base es el alabeo y el cabeceo de la IMU (acelerómetro
filtrado) con la guiñada del modelo; los pies están donde dice la cinemática. Si el cuerpo real queda
inclinado (servos que ceden, suelo inclinado), la tarea 2 lo ve y mueve las articulaciones hasta
nivelarlo: es el lazo cerrado por la IMU, con acción integral (las articulaciones acumulan la corrección).

18-11: la primera versión fijaba los pies en posiciones ABSOLUTAS del mundo. Con la orientación medida,
esas 12 ecuaciones dejaban las articulaciones determinadas, y la tarea de los pies (más prioritaria)
deshacía lo que corregía la de orientación: con una IMU fija en −1,2°, solo corregía 1,4° y se detenía.
Por eso ahora los pies van con velocidad cero y la base se sostiene respecto del centro de los pies.

Las articulaciones que se mandan son las del modelo integrado (q ← q + v·dt), no las medidas.
"""
import math
import os
import sys

import numpy as np
import pinocchio as pin

# ros-jazzy-proxsuite deja su módulo de Python fuera de la ruta que agrega ROS (18-11)
for _d in ("/opt/ros/jazzy/lib/python3/dist-packages", "/opt/ros/humble/lib/python3/dist-packages"):
    if os.path.isdir(_d) and _d not in sys.path:
        sys.path.append(_d)
import proxsuite  # noqa: E402

AQUI = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, AQUI)
import calibracion as cal  # noqa: E402
import cinematica as cin  # noqa: E402

URDF = os.path.join(AQUI, "modelo", "ra_cuadrupedo.urdf")
GRANDE = 1e6
EPS_QP = 1e-6


def rpy_de(R):
    return pin.rpy.matrixToRpy(R)


class ControladorHQP:
    def __init__(self, dt=0.02, k_pies=10.0, k_orient=2.0, k_pos=2.0, k_post=0.5, vel_max=2.0,
                 margen_com=0.015, tau_imu=0.2, giro_max=math.radians(8)):
        self.dt = dt
        self.k_pies, self.k_orient, self.k_pos, self.k_post = k_pies, k_orient, k_pos, k_post
        # 18-11: tope de la velocidad angular que pide la tarea de orientación. Sin él, con 10° de error
        # (rampa en Gazebo) pedía 20°/s y el cuerpo se pasaba 2,5° antes de asentarse.
        self.giro_max = giro_max
        self.vel_max, self.margen_com, self.tau_imu = vel_max, margen_com, tau_imu
        self.modelo = pin.buildModelFromUrdf(URDF, pin.JointModelFreeFlyer())
        self.datos = self.modelo.createData()
        m = self.modelo
        ids = [m.getJointId(n) for n in cal.NOMBRES]
        self.iq = np.array([m.joints[i].idx_q for i in ids])     # articulaciones en el orden de los IDs
        self.iv = np.array([m.joints[i].idx_v for i in ids])
        self.f_pies = [m.getFrameId(f"{p}_pie") for p in cin.PATAS]
        self.f_base = m.getFrameId("base_link")
        margen = math.radians(1.0)   # 18-11: no llegar al límite exacto (el QP lo toca con tolerancia 1e-7)
        self.q_min = m.lowerPositionLimit[self.iq].copy() + margen
        self.q_max = m.upperPositionLimit[self.iq].copy() - margen
        self.lim_tibia = (cal.LIM_TIBIA[0] + margen, cal.LIM_TIBIA[1] - margen)
        self.nv = m.nv
        self.listo = False

    # ---------------------------------------------------------------- estimación
    def _inclinacion(self, acel):
        ax, ay, az = acel
        return math.atan2(ay, az), math.atan2(-ax, math.hypot(ay, az))

    def iniciar(self, q_art, acel, q_postura=None, orient_objetivo=(0.0, 0.0)):
        """q_art: 12 ángulos de partida (los que se mandan). acel: acelerómetro (g) en el marco del cuerpo."""
        self.q_art = np.array(q_art, float)
        self.q_postura = np.array(q_postura if q_postura is not None else q_art, float)
        self.alabeo, self.cabeceo = self._inclinacion(acel)
        self.guinada = 0.0
        R = pin.rpy.rpyToMatrix(self.alabeo, self.cabeceo, self.guinada)
        # posición de la base respecto del centro de los pies, en ejes de la gravedad: se mantiene
        centro = np.mean([R @ np.array(p) for p in cin.pies(self.q_art)], axis=0)
        self.desfase_base = -centro
        self.objetivo = orient_objetivo
        self.listo = True

    def _estado(self, acel):
        """q (19): base en el origen con la orientación de la IMU (filtrada); articulaciones mandadas."""
        a = self.dt / (self.tau_imu + self.dt)
        al, ca = self._inclinacion(acel)
        self.alabeo += a * (al - self.alabeo)
        self.cabeceo += a * (ca - self.cabeceo)
        R = pin.rpy.rpyToMatrix(self.alabeo, self.cabeceo, self.guinada)
        q = pin.neutral(self.modelo)
        q[3:7] = pin.Quaternion(R).coeffs()
        q[self.iq] = self.q_art
        return q

    # ---------------------------------------------------------------- un ciclo
    def paso(self, acel, objetivo=None, desplazamiento=None):
        """Un ciclo del control. objetivo = (alabeo, cabeceo) en el mundo; desplazamiento = (x, y, z) de la
        base respecto de donde empezó (sobre el centro de los pies). Devuelve (12 ángulos, información)."""
        if objetivo is not None:
            self.objetivo = objetivo
        desp = np.zeros(3) if desplazamiento is None else np.array(desplazamiento, float)
        m, d, dt = self.modelo, self.datos, self.dt
        q = self._estado(acel)
        pin.computeJointJacobians(m, d, q)
        pin.updateFramePlacements(m, d)
        com = pin.centerOfMass(m, d, q)
        J_com = pin.jacobianCenterOfMass(m, d, q)

        # tarea 1: pies quietos (velocidad cero; su posición la da la cinemática en cada ciclo)
        J1 = np.vstack([pin.getFrameJacobian(m, d, f, pin.LOCAL_WORLD_ALIGNED)[:3] for f in self.f_pies])
        e1 = np.zeros(12)
        # tarea 2: orientación de la base (alabeo y cabeceo objetivo en el mundo; guiñada inicial)
        Jb = pin.getFrameJacobian(m, d, self.f_base, pin.LOCAL_WORLD_ALIGNED)
        R = d.oMf[self.f_base].rotation
        R_obj = pin.rpy.rpyToMatrix(self.objetivo[0], self.objetivo[1], 0.0)
        e2 = pin.log3(R_obj @ R.T)
        # tarea 3: posición de la base respecto del centro de los pies (ejes de la gravedad)
        centro = np.mean([d.oMf[f].translation for f in self.f_pies], axis=0)
        e3 = centro + self.desfase_base + desp - d.oMf[self.f_base].translation
        # tarea 4: postura
        S = np.zeros((12, self.nv))
        S[np.arange(12), self.iv] = 1.0
        e4 = self.q_postura - self.q_art
        w = self.k_orient * e2
        if np.linalg.norm(w) > self.giro_max:
            w *= self.giro_max / np.linalg.norm(w)
        niveles = [(J1, self.k_pies * e1), (Jb[3:], w), (Jb[:3], self.k_pos * e3), (S, self.k_post * e4)]

        # desigualdades: cotas de caja (articulaciones) y generales (rodilla D y centro de masa)
        lo = np.full(self.nv, -GRANDE)
        hi = np.full(self.nv, GRANDE)
        lo[self.iv] = np.maximum(-self.vel_max, (self.q_min - self.q_art) / dt)
        hi[self.iv] = np.minimum(self.vel_max, (self.q_max - self.q_art) / dt)
        malo = lo > hi
        lo[malo] = hi[malo] = 0.5 * (lo[malo] + hi[malo])
        C, cl, cu = [], [], []
        for k in range(4):   # q1 + q2 de cada pata
            fila = np.zeros(self.nv)
            fila[self.iv[3 * k + 1]] = fila[self.iv[3 * k + 2]] = dt
            s = self.q_art[3 * k + 1] + self.q_art[3 * k + 2]
            C.append(fila)
            cl.append(self.lim_tibia[0] - s)
            cu.append(self.lim_tibia[1] - s)
        # polígono de apoyo (DI → DD → TD → TI), en xy; normales hacia afuera
        poligono = [d.oMf[self.f_pies[i]].translation[:2] for i in (0, 1, 3, 2)]
        margen_min = math.inf
        for a, b in zip(poligono, poligono[1:] + poligono[:1]):
            t = b - a
            n = np.array([t[1], -t[0]]) / np.linalg.norm(t)
            centro = np.mean(poligono, axis=0)
            if n @ (centro - a) > 0:
                n = -n
            dist = n @ (a - com[:2])            # distancia del CoM al borde (positiva = adentro)
            margen_min = min(margen_min, dist)
            C.append(dt * (n @ J_com[:2]))
            cl.append(-GRANDE)
            cu.append(dist - self.margen_com)
        C, cl, cu = np.array(C), np.array(cl), np.array(cu)

        v, residuos = self._hqp(niveles, lo, hi, C, cl, cu)
        q_sig = pin.integrate(m, q, v * dt)
        self.q_art = np.array(q_sig[self.iq])
        self.guinada = rpy_de(pin.Quaternion(q_sig[3:7]).toRotationMatrix())[2]
        info = {"alabeo": self.alabeo, "cabeceo": self.cabeceo, "residuos": residuos,
                "margen_com": margen_min, "vel_art_max": float(np.max(np.abs(v[self.iv])))}
        return list(self.q_art), info

    def _hqp(self, niveles, lo, hi, C, cl, cu):
        nv = self.nv
        A_eq, b_eq = np.zeros((0, nv)), np.zeros(0)
        v = np.zeros(nv)
        for J, objetivo in niveles:
            H = J.T @ J + EPS_QP * np.eye(nv)
            g = -J.T @ objetivo
            n_eq = A_eq.shape[0]
            qp = proxsuite.proxqp.dense.QP(nv, n_eq, C.shape[0], True)
            qp.settings.eps_abs = 1e-7
            qp.settings.verbose = False
            qp.init(H, g, A_eq if n_eq else None, b_eq if n_eq else None, C, cl, cu, lo, hi)
            qp.solve()
            v = np.asarray(qp.results.x).copy()
            A_eq = np.vstack([A_eq, J])
            b_eq = np.r_[b_eq, J @ v]
        return v, [float(np.linalg.norm(J @ v - o)) for J, o in niveles]


if __name__ == "__main__":
    # Prueba sin robot: el cuerpo empieza inclinado 5° (cabeceo) y 4° (alabeo) según una IMU ficticia que
    # sigue al modelo; el control tiene que llevarlo a nivel.
    c = ControladorHQP()
    q0 = cal.postura("de_pie")
    inclinado = cin.postura_base(cin.pies(q0), (0, 0, 0, math.radians(4), math.radians(5), 0))

    def imu_de(q_art):   # cuánto quedaría inclinado el cuerpo con estos ángulos, si los pies están en plano
        P = cin.pies(q_art)
        n = np.cross(np.array(P[1]) - np.array(P[2]), np.array(P[0]) - np.array(P[3]))   # normal del plano
        n = n / np.linalg.norm(n)
        if n[2] < 0:
            n = -n
        return tuple(n)   # el acelerómetro quieto marca la vertical real: la normal del suelo en el cuerpo
    c.iniciar(inclinado, imu_de(inclinado), q_postura=q0)
    import time
    t = time.perf_counter()
    for k in range(250):
        q, info = c.paso(imu_de(c.q_art))
        if k % 25 == 0 or k == 249:
            print(f"t = {k * 0.02:4.1f} s  alabeo {math.degrees(info['alabeo']):+.2f}°  "
                  f"cabeceo {math.degrees(info['cabeceo']):+.2f}°  margen CoM {1000 * info['margen_com']:.0f} mm  "
                  f"residuos {[round(r, 4) for r in info['residuos']]}")
    print(f"{(time.perf_counter() - t) / 250 * 1000:.2f} ms por ciclo;  problemas: {cal.problemas(q) or 'ninguno'}")
