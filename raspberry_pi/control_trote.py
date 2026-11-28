#!/usr/bin/env python3
"""Extra del extra (24-11): trote, los pares diagonales DI+TD y DD+TI se levantan a la vez.

Lazo abierto con cinemática inversa por pata: con dos apoyos el polígono de apoyo es una línea y el HQP de
la marcha estática (control_marcha.py) no sirve tal cual. Aquí solo hay trayectorias de los pies en el
marco de la base y `cinematica.inversa` para cada pata.

Cada medio ciclo (`t_medio` s) un par está en el aire y el otro empuja:
  - pie en el aire (fase s de 0 a 1): x va de donde estaba a +L/2 respecto de su posición «de pie» con
    mínimo tirón entre s = 0 y s = fin_x (0,75), y z = z0 + h·sin²(πs) (despega y aterriza con velocidad
    vertical cero; en el último tramo solo baja, para no empujar el pie contra el suelo);
  - pie apoyado: x retrocede en línea recta lo que avanza el cuerpo (L, o L/2 en el primer y el último
    medio ciclo, para empezar y terminar con los 4 pies en «de pie»).
Con `largo` = 0 es el trote en el sitio. El avance esperado es (medios − 1)·L.

`adelanto` corre el cuerpo hacia delante respecto de los pies (todos los pies retroceden lo mismo, en
rampa antes de empezar): el CoM del modelo está unos mm detrás del centro de los pies, que es donde se
cruzan las dos diagonales.

Los servos del robot tienen un límite de velocidad en el firmware (orden T: 600 pasos/s ≈ 53°/s en v0.4,
2000 pasos/s ≈ 176°/s en v0.5); `vel_max_articular()` da la que pide la trayectoria para comprobarlo antes
de mover nada.

    python control_trote.py      # prueba sin robot: límites, velocidades y avance esperado
"""
import math
import os
import sys

AQUI = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, AQUI)
import calibracion as cal  # noqa: E402
import cinematica as cin  # noqa: E402

PARES = (("di", "td"), ("dd", "ti"))
IDX = {p: i for i, p in enumerate(cin.PATAS)}            # di 0, dd 1, ti 2, td 3
VEL_FIRMWARES = {"v0.4": 600 * 2 * math.pi / 4096,      # rad/s: VEL_MAX_CONTINUO de cada firmware
                 "v0.5": 2000 * 2 * math.pi / 4096,
                 "v0.6": 2000 * 2 * math.pi / 4096,      # v0.6: igual que v0.5, con par al 80 % en las T
                 "v0.7": 2000 * 2 * math.pi / 4096}      # v0.7: v0.6 + magnetómetro en la telemetría
VEL_FIRMWARE = VEL_FIRMWARES["v0.4"]


def minimo_tiron(s):
    s = min(max(s, 0.0), 1.0)
    return s ** 3 * (10 - 15 * s + 6 * s * s)


class Trote:
    def __init__(self, q0=None, t_medio=0.5, altura=0.02, largo=0.0, medios=8, adelanto=0.0, t_adelanto=1.0,
                 t_final=0.5, hundir=0.0, cabeceo=0.0, fin_x=0.75, subir=0.0, doble=0.0, lateral=0.0, giro=0.0,
                 giro_b=0.0, volver=True, giro_fin=0.0, altura_tras=None, lado=0.0, girar=0.0,
                 lazo_como_giro=False):
        self.q0 = list(q0 if q0 is not None else cal.postura("de_pie"))
        self.pies0 = cin.pies(self.q0)
        self.t_medio, self.altura, self.largo, self.medios = t_medio, altura, largo, max(1, medios)
        self.adelanto, self.t_adelanto, self.t_final, self.hundir = adelanto, t_adelanto, t_final, hundir
        # 24-11, robot en el suelo: el cuerpo se iba ~7° de nariz arriba y los pies traseros casi no despegaban.
        # cabeceo (rad, + = nariz abajo) inclina el cuerpo durante el trote, en rampa como el adelanto.
        self.cabeceo = cabeceo
        self.fin_x = min(max(fin_x, 0.3), 1.0)
        # 24-11, robot con el v0.6: cada pata apoyada cede 2–2,6 mm de media (hasta 5–8 mm al aterrizar).
        # subir (m) levanta el cuerpo durante el trote, en rampa como el adelanto, para compensarlo.
        self.subir = subir
        # 24-11, robot: con dos apoyos los pies resbalaban (3 de 21 cm). doble = fracción final de cada medio
        # ciclo con los 4 pies en el suelo: el par que vuela aterriza en s = 1 − doble y empuja con los otros.
        self.doble = min(max(doble, 0.0), 0.5)
        # 24-11, robot: con DI+TD en el aire el cuerpo caía 8–9° a la izquierda y con DD+TI se quedaba derecho:
        # el CoM está corrido hacia DI. lateral (m, + = cuerpo a la izquierda) lo corre de lado, en rampa.
        self.lateral = lateral
        # 24-11, robot con pasos de 4 cm: terminaba girado a la izquierda. giro (m, + = corrige a la derecha):
        # las patas izquierdas dan pasos de largo + giro y las derechas de largo − giro (como un tanque).
        # 24-11: caminar de lado y girar sobre el eje. Por medio ciclo el cuerpo se desplaza (largo, lado) y gira
        # `girar` (rad, + = a la izquierda); cada pie da el paso S_i = (largo − girar·y_i, lado + girar·x_i), con
        # (x_i, y_i) su posición «de pie» respecto del centro de la base (el pie apoyado retrocede −S_i).
        self.lado, self.girar = lado, girar
        self.L = [largo + (giro if p in ("di", "ti") else -giro) - girar * self.pies0[i][1]
                  for i, p in enumerate(cin.PATAS)]
        self.Ly = [lado + girar * self.pies0[i][0] for i in range(4)]
        # 24-11, de lado en Gazebo: el lazo de rumbo (solo diferencia izquierda/derecha en x) llegaba al tope y
        # el cuerpo giraba −17°. lazo_como_giro=True aplica la corrección como un giro completo (también la
        # componente lateral, delanteras contra traseras). Hacia delante queda como estaba (lo grabado).
        self.lazo_como_giro = lazo_como_giro
        # 24-11, robot (giroscopio): de los −10 a −13° de giro, −10° salían de los medios ciclos con DD+TI
        # apoyadas. giro_b (m, + = corrige a la izquierda): en esos medios ciclos TI empuja giro_b menos y DD
        # giro_b más.
        self.giro_b = giro_b
        # 24-11, robot (giroscopio): la vuelta a «de pie» con los 4 pies apoyados giraba 1,2–1,9° al final.
        # volver=False se queda en la postura del trote (adelanto, cabeceo, lateral y subir) al terminar.
        self.volver = volver
        # 24-11, robot: el último medio paso giró +1,5°, +2,8° y +3,0° (a la izquierda) en tres corridas.
        # giro_fin (m, + = corrige a la derecha): en ese medio paso la pata apoyada izquierda empuja giro_fin
        # más y la derecha giro_fin menos.
        self.giro_fin = giro_fin
        # 24-11, robot: los pies traseros se veían arrastrar (estimado: 1,5 cm de media en el aire, frente a 2,2 cm
        # de los delanteros). altura_tras (m) levanta más los traseros; None = la misma altura para los cuatro.
        self.altura_tras = altura if altura_tras is None else altura_tras
        # 24-11, lazo cerrado de rumbo: corrección de cada medio ciclo (m, + = corrige a la derecha), la fija
        # trote.py con el giroscopio al empezar ese medio ciclo (fijar_giro). Las patas apoyadas izquierdas
        # empujan g más y las derechas g menos.
        self.g_lazo = [0.0] * self.medios
        # x e y de cada pie (respecto de «de pie», sin el adelanto) al principio de cada medio ciclo
        self.x_ini = [[0.0] * 4 for _ in range(self.medios)]
        self.y_ini = [[0.0] * 4 for _ in range(self.medios)]
        self._recalcular(0)

    def _recalcular(self, desde):
        """Rehace x_ini e y_ini a partir del medio ciclo `desde` (el suyo no cambia), y x_fin e y_fin."""
        x, y = list(self.x_ini[desde]), list(self.y_ini[desde])
        for k in range(desde, self.medios):
            self.x_ini[k], self.y_ini[k] = list(x), list(y)
            aire = self.par_en_aire(k)
            for p in cin.PATAS:
                i = IDX[p]
                if p in aire:
                    x[i], y[i] = self.x_fin_aire(k, i), self.y_fin_aire(k, i)
                else:
                    x[i] -= self.avance_medio(k, i)
                    y[i] -= self.avance_medio_y(k, i)
        self.x_fin, self.y_fin = list(x), list(y)

    def medio_en(self, t):
        """Índice del medio ciclo de trote en el instante t, o None fuera del trote."""
        r = t - self.t_adelanto
        if r < 0 or r >= self.medios * self.t_medio:
            return None
        return min(int(r / self.t_medio), self.medios - 1)

    def fijar_giro(self, k, g):
        """Corrección de rumbo del medio ciclo k (m). Llamarla ANTES de pedir ángulos de ese medio ciclo."""
        self.g_lazo[k] = g
        self._recalcular(k)

    def terminar_tras(self, k):
        """Termina el trote: completa el medio ciclo k y da un último medio paso que junta los pies (24-11, mando
        con botón). k = None si todavía no empezó (se queda en medio paso de arranque + medio de cierre).
        Llamarla durante el medio ciclo k, no después. Devuelve True si acortó el trote."""
        nuevos = 2 if k is None else k + 2
        if nuevos >= self.medios:
            return False
        self.medios = nuevos
        self._recalcular(0 if k is None else k + 1)
        return True

    # ------------------------------------------------------------------ plan
    def par_en_aire(self, k):
        return PARES[k % 2]

    def avance_medio(self, k, i=None):
        """Lo que retrocede (respecto del cuerpo) un pie apoyado en el medio ciclo k; i = pata (o el promedio)."""
        L = self.largo if i is None else self.L[i]
        if self.medios == 1:
            return 0.0
        d = L / 2 if k in (0, self.medios - 1) else L
        if i is not None and self.giro_b and k % 2 == 0 and 0 < k < self.medios - 1:   # DD+TI apoyadas
            d += {"ti": -self.giro_b, "dd": self.giro_b}.get(cin.PATAS[i], 0.0)
        if i is not None and self.giro_fin and k == self.medios - 1 and cin.PATAS[i] not in self.par_en_aire(k):
            d += self.giro_fin if cin.PATAS[i] in ("di", "ti") else -self.giro_fin
        if i is not None and self.g_lazo[k] and cin.PATAS[i] not in self.par_en_aire(k):
            d += self.g_lazo[k] if cin.PATAS[i] in ("di", "ti") else -self.g_lazo[k]
        return d

    def x_fin_aire(self, k, i=None):
        L = self.largo if i is None else self.L[i]
        return 0.0 if k == self.medios - 1 else L / 2

    def avance_medio_y(self, k, i=None):
        """Lo que se corre de lado (respecto del cuerpo) un pie apoyado en el medio ciclo k."""
        L = self.lado if i is None else self.Ly[i]
        if self.medios == 1:
            return 0.0
        d = L / 2 if k in (0, self.medios - 1) else L
        if i is not None and self.lazo_como_giro and self.g_lazo[k] and cin.PATAS[i] not in self.par_en_aire(k):
            # la corrección g en x equivale a un giro −g/|y|; su componente lateral es −(g/|y|)·x
            x0, y0 = self.pies0[i][0], self.pies0[i][1]
            d += -(self.g_lazo[k] / abs(y0)) * x0
        return d

    def y_fin_aire(self, k, i=None):
        L = self.lado if i is None else self.Ly[i]
        return 0.0 if k == self.medios - 1 else L / 2

    def lado_esperado(self):
        return sum(self.avance_medio_y(k) for k in range(self.medios))

    def giro_esperado(self):
        """Giro total del cuerpo (rad) que pide `girar`: medio en el primer y el último medio ciclo."""
        return self.girar * (self.medios - 1) if self.medios > 1 else 0.0

    def duracion(self):
        return (2 if self.volver else 1) * self.t_adelanto + self.medios * self.t_medio + self.t_final

    def avance_esperado(self):
        return sum(self.avance_medio(k) for k in range(self.medios))

    # ------------------------------------------------------------------ trayectoria
    def estado(self, t):
        """(fase, índice del medio ciclo o None, 4 pies en base_link, apoyos [di, dd, ti, td])."""
        ta, tm = self.t_adelanto, self.t_medio
        pies = [list(p) for p in self.pies0]
        apoyos = [True] * 4
        if t < ta:                                          # el cuerpo se adelanta
            adel, fase, k = minimo_tiron(t / ta), "adelantar", None
            xs, ys = [0.0] * 4, [0.0] * 4
        elif t < ta + self.medios * tm:                     # trote
            adel, fase = 1.0, "trote"
            k = min(int((t - ta) / tm), self.medios - 1)
            s = (t - ta - k * tm) / tm
            aire = self.par_en_aire(k)
            xs, ys = [], []
            beta = 1.0 - self.doble                          # fracción del medio ciclo en el aire
            for p in cin.PATAS:
                i = IDX[p]
                x0, y0 = self.x_ini[k][i], self.y_ini[k][i]
                d, dy = self.avance_medio(k, i), self.avance_medio_y(k, i)
                if p in aire:
                    # aterriza en s = beta donde, retrocediendo con el cuerpo, llega a x_fin_aire en s = 1
                    x_aterriza = self.x_fin_aire(k, i) + d * (1.0 - beta)
                    y_aterriza = self.y_fin_aire(k, i) + dy * (1.0 - beta)
                    if s >= beta:
                        xs.append(x_aterriza - d * (s - beta))
                        ys.append(y_aterriza - dy * (s - beta))
                        continue
                    apoyos[i] = False
                    sa = s / beta
                    # 24-11: la cadera TI llegó dos veces al 46 % (PARADA) justo al final de su vuelo: el pie
                    # tocaba el suelo cuando todavía avanzaba. El avance termina en s = fin_x y después solo baja.
                    xs.append(x0 + (x_aterriza - x0) * minimo_tiron(sa / self.fin_x))
                    ys.append(y0 + (y_aterriza - y0) * minimo_tiron(sa / self.fin_x))
                    # 24-11: con sin(πs) el pie llegaba al suelo a h·π/T (16 cm/s con 2,5 cm y 0,5 s) y la
                    # cadera TI llegó al 46,8 % de carga (PARADA del firmware). sin² llega con velocidad cero.
                    h = self.altura_tras if p in ("ti", "td") else self.altura
                    pies[i][2] += h * math.sin(math.pi * min(max(sa, 0.0), 1.0)) ** 2
                else:
                    xs.append(x0 - d * s)
                    ys.append(y0 - dy * s)
                    pies[i][2] -= self.hundir * math.sin(math.pi * s)
        else:                                               # vuelta a «de pie»
            tt = t - ta - self.medios * tm
            k = None
            xs = list(self.x_fin)      # donde terminaron (con giro_fin no es exactamente 0)
            ys = list(self.y_fin)
            if not self.volver:
                adel, fase = 1.0, "fin"
            elif tt < ta:
                adel, fase = 1 - minimo_tiron(tt / ta), "volver"
            else:
                adel, fase = 0.0, "fin"
        # adel (0 a 1) es la fracción del adelanto y del cabeceo aplicada. Pie en el marco de la base:
        # R^T · (p − t), con t = (adelanto, 0, 0) y R el cabeceo (igual que cinematica.postura_base).
        R = cin.rotacion(0.0, adel * self.cabeceo, 0.0)
        for i in range(4):
            d = (pies[i][0] + xs[i] - adel * self.adelanto, pies[i][1] + ys[i] - adel * self.lateral,
                 pies[i][2] - adel * self.subir)
            pies[i] = [R[0][j] * d[0] + R[1][j] * d[1] + R[2][j] * d[2] for j in range(3)]
        return fase, k, pies, apoyos

    def angulos(self, t):
        fase, k, pies, apoyos = self.estado(t)
        q = []
        for i, p in enumerate(cin.PATAS):
            q += cin.inversa(p, pies[i])
        return q, fase, k, apoyos

    # ------------------------------------------------------------------ comprobaciones
    def vel_max_articular(self, dt=0.002):
        """Velocidad máxima pedida (rad/s) por tipo de SERVO y el instante en que ocurre.

        Es la del eje del servo, que es lo que limita el firmware: el de la rodilla mueve la tibia por el
        mecanismo D, así que gira q1 + q2 (no q2)."""
        mx = {tipo: (0.0, 0.0) for tipo in cal.TIPOS}

        def ejes(q):   # ejes de los servos sin redondear a pasos (redondeados, cada 2 ms, cuantizan en 44°/s)
            return [v for k in range(4) for v in (q[3 * k], q[3 * k + 1], q[3 * k + 1] + q[3 * k + 2])]
        qa = ejes(self.angulos(0.0)[0])
        t = dt
        while t <= self.duracion():
            q = ejes(self.angulos(t)[0])
            for j in range(12):
                v = abs(q[j] - qa[j]) / dt
                tipo = cal.TIPOS[j % 3]
                if v > mx[tipo][0]:
                    mx[tipo] = (v, t)
            qa = q
            t += dt
        return mx

    def problemas(self, dt=0.01):
        """Lista de instantes con ángulos fuera de los límites (vacía si todo cabe)."""
        malos = []
        t = 0.0
        while t <= self.duracion():
            try:
                q, _, _, _ = self.angulos(t)
            except ValueError as ex:
                malos.append((round(t, 2), str(ex)))
            else:
                p = cal.problemas(q)
                if p:
                    malos.append((round(t, 2), p[0]))
            t += dt
        return malos


def _prueba():
    G = math.degrees
    print("velocidad máxima de la orden T por articulación: "
          + ", ".join(f"{k} {G(w):.0f}°/s" for k, w in VEL_FIRMWARES.items()) + "\n")
    for t_medio, h, L in ((0.8, 0.015, 0.03), (0.4, 0.025, 0.03), (0.35, 0.025, 0.03), (0.3, 0.025, 0.03)):
        tr = Trote(t_medio=t_medio, altura=h, largo=L, medios=8, adelanto=0.006)
        v = tr.vel_max_articular()
        malos = tr.problemas()
        print(f"t_medio {t_medio} s, h {100 * h:.1f} cm, L {100 * L:.0f} cm: "
              f"{tr.duracion():.1f} s, avance esperado {100 * tr.avance_esperado():.1f} cm, "
              f"{'sin problemas de límites' if not malos else 'LÍMITES: ' + str(malos[0])}")
        print("   velocidad máx. pedida: " + ", ".join(f"{t} {G(w):.0f}°/s" for t, (w, _) in v.items())
              + ("" if max(w for w, _ in v.values()) <= VEL_FIRMWARES["v0.4"] else "  ← pasa el límite del v0.4"))
    tr = Trote(medios=3, largo=0.03)
    print("\nposiciones x de los pies (cm) al principio de cada medio ciclo, L = 3 cm:")
    for k, xs in enumerate(tr.x_ini + [tr.x_fin]):
        print(f"   {k}: " + "  ".join(f"{p} {100 * x:+.1f}" for p, x in zip(cin.PATAS, xs)))
    q, _, _, _ = Trote().angulos(1e9)
    print(f"\nal final, desvío de «de pie»: {G(max(abs(a - b) for a, b in zip(q, cal.postura('de_pie')))):.2f}°")


if __name__ == "__main__":
    _prueba()
