#!/usr/bin/env python3
"""Comprueba que la Pi tiene lo necesario para el controlador (HQP) y cuánto tarda cada pieza.

    source /opt/ros/jazzy/setup.bash && python3 ~/ra_cuadrupedo/pi/verificar_control.py

1. numpy (y scipy, opcional).
2. Pinocchio: carga modelo/ra_cuadrupedo.urdf con base flotante, revisa los nombres de las
   articulaciones, la altura de los pies en «de pie» y el centro de masa, y mide cinemática + jacobianos.
3. ProxQP (proxsuite): resuelve un QP del tamaño del HQP (18 variables) y mide el tiempo.
4. Plan B sin ProxQP: espacio nulo con numpy (pseudo-inversas), como el --metodo nulo de la EC2.

Para un control a 50 Hz hay 20 ms por ciclo: lo que importa es que todo sume bastante menos.
"""
import math
import os
import sys
import time

AQUI = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, AQUI)
# ros-jazzy-proxsuite deja su módulo de Python en esta carpeta, que el setup.bash de ROS no agrega (18-11).
_PROX = "/opt/ros/jazzy/lib/python3/dist-packages"
if os.path.isdir(_PROX) and _PROX not in sys.path:
    sys.path.append(_PROX)
URDF = os.path.join(AQUI, "modelo", "ra_cuadrupedo.urdf")
estado = []


def linea(nombre, ok, detalle):
    estado.append((nombre, ok))
    print(f"[{'OK   ' if ok else 'FALTA'}] {nombre}: {detalle}", flush=True)


def cronometrar(f, n=500):
    f()
    t = time.perf_counter()
    for _ in range(n):
        f()
    return (time.perf_counter() - t) / n * 1e3   # ms


print(f"Python {sys.version.split()[0]} en {os.uname().machine}")
try:
    import numpy as np
    linea("numpy", True, np.__version__)
except ImportError:
    linea("numpy", False, "sudo apt install python3-numpy")
    sys.exit(1)
try:
    import scipy
    linea("scipy", True, scipy.__version__)
except ImportError:
    linea("scipy", False, "opcional (sudo apt install python3-scipy)")

import calibracion as cal  # noqa: E402

# ---------- Pinocchio ----------
pin = None
try:
    import pinocchio as pin
    linea("pinocchio", True, pin.__version__)
except ImportError as ex:
    linea("pinocchio", False, f"{ex}. ¿Hiciste source /opt/ros/jazzy/setup.bash? Si no está: instalar_control.sh")

if pin is not None:
    if not os.path.exists(URDF):
        linea("URDF", False, f"no está {URDF} (copiar pi/modelo/ desde la laptop)")
    else:
        modelo = pin.buildModelFromUrdf(URDF, pin.JointModelFreeFlyer())
        datos = modelo.createData()
        nombres = [modelo.names[i] for i in range(2, modelo.njoints)]   # 0 universo, 1 base flotante
        # Pinocchio ordena las patas a su manera (18-11: dd, di, td, ti): el controlador busca por nombre.
        faltan_n = [n for n in cal.NOMBRES if not modelo.existJointName(n)]
        idx_q = [modelo.joints[modelo.getJointId(n)].idx_q for n in cal.NOMBRES] if not faltan_n else []
        linea("URDF", not faltan_n, f"nq = {modelo.nq}, nv = {modelo.nv}; las 12 articulaciones "
              f"{'están' if not faltan_n else 'NO están: ' + str(faltan_n)}; orden de Pinocchio: "
              f"{', '.join(n.replace('_joint', '') for n in nombres[::3])}… (se mapean por nombre)")
        rod = modelo.upperPositionLimit[modelo.joints[modelo.getJointId("di_rodilla_joint")].idx_q]
        linea("límite de rodilla", abs(math.degrees(rod) - 132) < 0.1, f"{math.degrees(rod):.1f}° (tiene que ser 132)")

        q = pin.neutral(modelo)
        for i, v in zip(idx_q, cal.postura("de_pie")):
            q[i] = v
        pin.forwardKinematics(modelo, datos, q)
        pin.updateFramePlacements(modelo, datos)
        pies = [modelo.getFrameId(f"{p}_pie") for p in cal.PATAS]
        z = [datos.oMf[i].translation[2] for i in pies]
        com = pin.centerOfMass(modelo, datos, q)
        masa = sum(modelo.inertias[i].mass for i in range(modelo.njoints))
        esperado = -(0.1873 - 0.013)   # base_link a 0,1873 m; el centro de la cúpula a r_pie del suelo
        linea("de pie", all(abs(v - esperado) < 0.002 for v in z),
              f"pies a z = {[round(v, 4) for v in z]} m de base_link (esperado {esperado:.4f}); "
              f"CoM ({com[0]:.4f}, {com[1]:.4f}, {com[2]:.4f}) m; masa {masa:.3f} kg")

        def cinematica():
            pin.computeJointJacobians(modelo, datos, q)
            pin.updateFramePlacements(modelo, datos)
            for i in pies:
                pin.getFrameJacobian(modelo, datos, i, pin.LOCAL_WORLD_ALIGNED)
            pin.jacobianCenterOfMass(modelo, datos, q)
        linea("tiempo de cinemática", True, f"{cronometrar(cinematica):.3f} ms por ciclo (4 pies + CoM)")

# ---------- ProxQP ----------
try:
    import proxsuite
    n, neq, nin = 18, 12, 24
    rng = np.random.default_rng(0)
    M = rng.standard_normal((n, n))
    H = M.T @ M + np.eye(n)
    g = rng.standard_normal(n)
    A = rng.standard_normal((neq, n))
    b = rng.standard_normal(neq)
    C = rng.standard_normal((nin, n))
    lo, up = -10 * np.ones(nin), 10 * np.ones(nin)

    def qp():
        s = proxsuite.proxqp.dense.QP(n, neq, nin)
        s.init(H, g, A, b, C, lo, up)
        s.solve()
        return s
    s = qp()
    ok = s.results.info.status == proxsuite.proxqp.QPSolverOutput.PROXQP_SOLVED
    linea("proxsuite (ProxQP)", ok, f"{getattr(proxsuite, '__version__', '?')}; QP de 18 variables, 12 igualdades y 24 "
          f"desigualdades en {cronometrar(qp, 200):.3f} ms ({'resuelto' if ok else s.results.info.status})")
except ImportError as ex:
    linea("proxsuite (ProxQP)", False, f"{ex}. Plan B: espacio nulo con numpy (abajo)")

# ---------- Plan B: espacio nulo ----------
rng = np.random.default_rng(1)
J1, J2, J3 = rng.standard_normal((12, 18)), rng.standard_normal((3, 18)), rng.standard_normal((3, 18))
e1, e2, e3 = rng.standard_normal(12), rng.standard_normal(3), rng.standard_normal(3)


def nulo():
    P1 = np.linalg.pinv(J1, rcond=1e-6)
    dq = P1 @ e1
    N1 = np.eye(18) - P1 @ J1
    J2N = J2 @ N1
    dq = dq + np.linalg.pinv(J2N, rcond=1e-6) @ (e2 - J2 @ dq)
    N2 = N1 - np.linalg.pinv(J2N, rcond=1e-6) @ J2N
    dq = dq + np.linalg.pinv(J3 @ N2, rcond=1e-6) @ (e3 - J3 @ dq)
    return dq
linea("espacio nulo (numpy)", True, f"3 tareas (pies, CoM, orientación) en {cronometrar(nulo):.3f} ms")

faltan = [n for n, ok in estado if not ok and n != "scipy"]
print("\nResumen:", "listo para el HQP" if not faltan else f"falta: {', '.join(faltan)}")
sys.exit(0 if not faltan else 2)
