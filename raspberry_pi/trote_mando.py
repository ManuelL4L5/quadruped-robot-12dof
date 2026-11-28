#!/usr/bin/env python3
"""Mando del trote (24-11): una página con botones de MANTENER APRETADO para trotar.

Mientras se mantiene «Avanzar», el robot trota con la configuración final de trote.py. Con «Retroceder»
(27-11) trota hacia atrás con el modo del 24-11: --largo -0.04 --adelanto 0.012 --rumbo-kp 0.0007. Al soltarlo, termina el medio
ciclo en curso, da el último medio paso que junta los pies y se detiene; nunca se queda con un par en el aire.
La página avisa cada 100 ms que el botón sigue apretado. Si deja de hacerlo durante LATIDO_MAX (Wi-Fi caído,
pestaña cerrada o en segundo plano), se toma como soltado.

Como máximo trota MEDIOS_MAX medios ciclos por vez.

Demostraciones (27-11, para la presentación): un botón por cada prueba que funcionó antes del trote, con el
comando de su toma (DEMOS; la perturbación queda fuera a pedido del usuario). Cada una corre su script en un
proceso aparte; «Detener» le manda Ctrl+C (SIGINT) y, si no sale en 5 s, SIGTERM.

También tiene «Poner de pie» (sostener los 12 y la pose «de pie» en 1,5 s), necesario antes de cada trote:
trote.py no arranca a más de 3° de «de pie».

Mientras trota o pone de pie usa el puerto serie, así que cierra el panel (8080) y lo vuelve a abrir al
terminar.

    # en la Pi:
    ~/ra_cuadrupedo/pi/iniciar_mando.sh            # → http://<ip de la Pi>:8081
    # en Gazebo (WSL, con la simulación corriendo y el entorno ~/venv_control):
    python trote_mando.py --destino gazebo
"""
import argparse
import json
import os
import signal
import subprocess
import sys
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

AQUI = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, AQUI)
import calibracion as cal  # noqa: E402
import trote as T  # noqa: E402
from base_lazo_abierto import minimo_tiron, PERIODO  # noqa: E402

LATIDO_MAX = 0.6     # s sin latido de la página = botón suelto
MEDIOS_MAX = 60      # 36 s como máximo por vez

cerrojo = threading.Lock()
estado = {"fase": "listo", "mensaje": "", "registro": ""}
mando = {"apretado": False, "latido": 0.0, "hilo": None, "proc": None}

# Demostraciones: clave → (nombre en la página, detalle, script y argumentos). Los comandos son los de las tomas
# (RA-Proyecto-Evidencias): 18-11 para la base y la nivelación, 24-11 para la marcha estática (sin --marca).
# La nivelación va con --fsr registrar: los FSR traseros marcan carga con el pie en el aire (21-11).
DEMOS = {
    "levantarse": ("Levantarse", "echado → de pie en 3 s (parte echado)", ["poner_pose.py", "de_pie"]),
    "base": ("Base en lazo abierto", "±2 cm y ±6°, un eje a la vez (54 s)", ["base_lazo_abierto.py", "--destino", "robot"]),
    "inclinar": ("Inclinaciones ±10°", "con la IMU y el HQP (≈ 35 s)",
                 ["nivelacion.py", "--destino", "robot", "--prueba", "inclinar", "--amplitud", "10", "--fsr", "registrar"]),
    "nivelar": ("Mesa inclinada", "mantiene el cuerpo nivelado 40 s (tope 15 °/s)",
                ["nivelacion.py", "--destino", "robot", "--prueba", "nivelar", "--duracion", "40", "--giro-max", "15",
                 "--fsr", "registrar"]),
    "marcha": ("Marcha estática", "3 ciclos de 5 cm, siempre 3 pies en el suelo",
               ["marcha.py", "--destino", "robot", "--ciclos", "3", "--largo", "0.05", "--altura", "0.02",
                "--t-desplazar", "2.0", "--t-paso", "1.5", "--margen", "0.04", "--t-esperar", "0.5", "--reflejo", "6",
                "--bajar-extra", "0.004"]),
    "echarse": ("Echarse", "de pie → echado en 3 s", ["poner_pose.py", "echado", "--ms", "3000"]),
}
ARGS = None          # avanzar: la configuración final de trote.py
ARGS_ATRAS = None    # retroceder
ATRAS = ["--largo=-0.04", "--adelanto", "0.012", "--rumbo-kp", "0.0007"]   # modo hacia atrás del 24-11


def avisar(texto):
    print(texto, flush=True)
    with cerrojo:
        estado["mensaje"] = texto.strip()


def poner_fase(fase, mensaje=None):
    with cerrojo:
        estado["fase"] = fase
        if mensaje is not None:
            estado["mensaje"] = mensaje


def ocupado():
    h = mando["hilo"]
    return h is not None and h.is_alive()


def abrir_panel():
    lanzador = os.path.join(AQUI, "iniciar_panel.sh")
    if ARGS.destino == "robot" and os.path.exists(lanzador):
        subprocess.run([lanzador], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)


# ---------------------------------------------------------------- trabajos (uno a la vez, en su hilo)
def trotar(args):
    soltado = {"ya": False}

    def soltar(t):
        if not mando["apretado"] or time.monotonic() - mando["latido"] > LATIDO_MAX:
            if not soltado["ya"]:
                soltado["ya"] = True
                poner_fase("terminando")
            return True
        return False

    try:
        destino = T.conectar(args)
    except RuntimeError as ex:
        poner_fase("error", f"No se puede empezar: {ex}")
        abrir_panel()
        return
    codigo = 9
    try:
        tr = T.crear_trote(args, medios=MEDIOS_MAX)
        codigo = T.ejecutar(destino, tr, args, soltar=soltar, avisar=avisar)
    except Exception as ex:  # noqa: BLE001 — que el mando siga vivo y lo diga en la página
        avisar(f"Error: {ex}")
    finally:
        destino.cerrar()          # en el robot manda X (se quedan en el último objetivo) y reabre el panel
        mando["apretado"] = False
    poner_fase("listo" if codigo == 0 else "error")


def de_pie():
    q0 = cal.postura("de_pie")
    try:
        if ARGS.destino == "gazebo":
            from base_lazo_abierto import Gazebo
            g = Gazebo()
            try:
                q = g.leer_q()
                t0 = g.ahora()
                k = 0
                while g.ahora() - t0 < 1.5:
                    s = minimo_tiron((g.ahora() - t0) / 1.5)
                    g.enviar([a + s * (b - a) for a, b in zip(q, q0)])
                    k += 1
                    g.esperar(t0 + k * PERIODO)
            finally:
                g.cerrar()
        else:
            from enlace_esp32 import Enlace
            subprocess.run(["pkill", "-f", "python3 .*panel_esp32[.]py"])
            time.sleep(1.0)
            with Enlace(ARGS.puerto) as e:
                t = time.monotonic()
                e.orden("H 0")                     # sostener los 12 donde están (rearma tras una PARADA)
                e.esperar_mensajes(r"^A H ", 12, 3.0, t)
                t = time.monotonic()
                e.orden("P 1500 " + " ".join(str(p) for p in cal.a_pasos(q0)))
                r = e.esperar_mensajes(r"^A P ", 1, 3.0, t)
                if not r or "ok" not in r[0]:
                    raise RuntimeError(r[0] if r else "el ESP32 no respondió a la pose")
                time.sleep(1.8)
        poner_fase("listo", "De pie.")
    except Exception as ex:  # noqa: BLE001
        poner_fase("error", f"No pude ponerlo de pie: {ex}")
    finally:
        abrir_panel()


def demo(clave):
    nombre, _, cmd = DEMOS[clave]
    codigo = 9
    try:
        # el mismo entorno que a mano: ROS (Pinocchio) + python3 sin búfer para ver cada línea en la página
        proc = subprocess.Popen(
            ["bash", "-c", 'source /opt/ros/jazzy/setup.bash >/dev/null 2>&1; exec python3 -u "$@"', "demo",
             os.path.join(AQUI, cmd[0])] + cmd[1:],
            cwd=AQUI, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, bufsize=1,
            start_new_session=True)
        mando["proc"] = proc
        for linea in proc.stdout:
            linea = linea.rstrip()
            if linea:
                avisar(f"{nombre}: {linea}")
        codigo = proc.wait()
    except Exception as ex:  # noqa: BLE001
        avisar(f"{nombre}: error {ex}")
    finally:
        mando["proc"] = None
        abrir_panel()             # por si se detuvo antes de reabrirlo él mismo
    if codigo == 0:
        poner_fase("listo", f"{nombre}: terminó bien.")
    else:
        with cerrojo:
            ultimo = estado["mensaje"]
        poner_fase("error", f"{nombre}: terminó con código {codigo}. Último mensaje: {ultimo}")


def detener():
    """Botón «Detener»: suelta el trote (termina el paso) o le manda Ctrl+C a la demostración en curso."""
    mando["apretado"] = False
    proc = mando["proc"]
    if proc is None or proc.poll() is not None:
        return
    try:
        os.killpg(proc.pid, signal.SIGINT)
    except ProcessLookupError:
        return

    def rematar():
        time.sleep(5.0)
        if proc.poll() is None:
            try:
                os.killpg(proc.pid, signal.SIGTERM)
            except ProcessLookupError:
                pass
    threading.Thread(target=rematar, daemon=True).start()


def lanzar(trabajo, fase):
    if ocupado():
        return False
    poner_fase(fase, "")
    mando["hilo"] = threading.Thread(target=trabajo, daemon=True)
    mando["hilo"].start()
    return True


# ---------------------------------------------------------------- web
class Manejador(BaseHTTPRequestHandler):
    def log_message(self, *a):
        pass

    def responder(self, codigo, tipo, cuerpo):
        datos = cuerpo.encode() if isinstance(cuerpo, str) else cuerpo
        self.send_response(codigo)
        self.send_header("Content-Type", tipo)
        self.send_header("Content-Length", str(len(datos)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.write(datos)

    def do_GET(self):
        if self.path == "/":
            self.responder(200, "text/html; charset=utf-8", PAGINA)
        elif self.path == "/estado":
            with cerrojo:
                e = dict(estado)
            e["ocupado"] = ocupado()
            e["apretado"] = mando["apretado"]
            self.responder(200, "application/json", json.dumps(e))
        else:
            self.responder(404, "text/plain", "no existe")

    def do_POST(self):
        largo = int(self.headers.get("Content-Length", 0))
        if largo:
            self.rfile.read(largo)
        if self.path in ("/empezar", "/empezar_atras"):
            args = ARGS_ATRAS if self.path == "/empezar_atras" else ARGS
            mando["latido"] = time.monotonic()
            mando["apretado"] = True
            if not lanzar(lambda: trotar(args), "trotando"):
                with cerrojo:
                    fase = estado["fase"]
                if fase != "trotando":       # ocupado poniendo de pie o terminando: no se encadena otro trote
                    mando["apretado"] = False
            self.responder(200, "text/plain", "ok")
        elif self.path == "/latido":
            mando["latido"] = time.monotonic()
            self.responder(200, "text/plain", "ok")
        elif self.path == "/soltar":
            mando["apretado"] = False
            self.responder(200, "text/plain", "ok")
        elif self.path == "/de_pie":
            self.responder(200 if lanzar(de_pie, "de_pie") else 409, "text/plain", "ok")
        elif self.path.startswith("/demo/"):
            clave = self.path[len("/demo/"):]
            if clave not in DEMOS or ARGS.destino != "robot":
                self.responder(404, "text/plain", "no existe (las demostraciones son solo en el robot)")
            else:
                self.responder(200 if lanzar(lambda: demo(clave), "demo") else 409, "text/plain", "ok")
        elif self.path == "/detener":
            detener()
            self.responder(200, "text/plain", "ok")
        else:
            self.responder(404, "text/plain", "no existe")


PAGINA = """<!doctype html>
<html lang="es"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1, user-scalable=no">
<title>Mando del trote</title>
<style>
:root { --fondo:#f6f7f9; --tarjeta:#fff; --texto:#1c2430; --suave:#667085; --borde:#e2e6ec;
        --verde:#16a34a; --ambar:#d97706; --rojo:#dc2626; --azul:#2563eb; }
@media (prefers-color-scheme: dark) {
  :root { --fondo:#0f141b; --tarjeta:#18202a; --texto:#e6eaf0; --suave:#98a2b3; --borde:#2a3441; } }
* { box-sizing:border-box; }
body { margin:0; background:var(--fondo); color:var(--texto); font:16px/1.4 system-ui, sans-serif;
       -webkit-user-select:none; user-select:none; }
main { max-width:520px; margin:0 auto; padding:16px; display:flex; flex-direction:column; gap:16px; }
h1 { font-size:20px; margin:0; }
.tarjeta { background:var(--tarjeta); border:1px solid var(--borde); border-radius:14px; padding:16px; }
.botones { display:grid; grid-template-columns:1fr 1fr; gap:12px; }
.trotar { width:100%; aspect-ratio:1/1; border-radius:50%; border:0; font-size:22px; font-weight:700;
          color:#fff; background:var(--verde); touch-action:none; cursor:pointer; -webkit-touch-callout:none; }
#retroceder { background:#7c3aed; }
.trotar.apretado, #retroceder.apretado { background:var(--azul); transform:scale(.97); }
.trotar:disabled, #retroceder:disabled { background:var(--suave); }
.fila { display:flex; gap:12px; align-items:center; justify-content:space-between; flex-wrap:wrap; }
button.chico { font-size:16px; padding:10px 16px; border-radius:10px; border:1px solid var(--borde);
               background:var(--tarjeta); color:var(--texto); cursor:pointer; }
#detener { width:100%; font-size:20px; font-weight:700; padding:14px; border-radius:12px; border:0; color:#fff;
            background:var(--rojo); cursor:pointer; }
#detener:disabled { background:var(--suave); opacity:.5; }
h2 { font-size:17px; margin:0 0 6px; }
.nota { color:var(--suave); margin:0 0 12px; font-size:14px; }
.demos { display:grid; grid-template-columns:1fr 1fr; gap:10px; }
.btn-demo { text-align:left; padding:12px; border-radius:12px; border:1px solid var(--borde); background:var(--fondo);
            color:var(--texto); cursor:pointer; font-size:16px; font-weight:700; }
.btn-demo small { display:block; font-weight:400; color:var(--suave); font-size:13px; margin-top:4px; }
.btn-demo:disabled { opacity:.45; }
#fase { font-weight:700; }
.listo { color:var(--verde); } .trotando, .demo { color:var(--azul); } .terminando, .de_pie { color:var(--ambar); }
.error { color:var(--rojo); }
#mensaje { color:var(--suave); min-height:1.4em; word-break:break-word; }
a { color:var(--azul); }
</style></head><body><main>
<div class="fila"><h1>Mando del trote</h1><a id="panel" href="#">Panel ↗</a></div>
<div class="tarjeta">
  <div class="fila"><span>Estado: <span id="fase">—</span></span>
  <button class="chico" id="depie">Poner de pie</button></div>
  <div id="mensaje"></div>
</div>
<div class="botones">
  <button class="trotar" id="avanzar">▲<br>Avanzar</button>
  <button class="trotar" id="retroceder">▼<br>Retroceder</button>
</div>
<button id="detener">■ Detener</button>
<div class="tarjeta">
  <h2>Pruebas antes del trote</h2>
  <p class="nota">Un toque y corre el comando de su toma. Antes de cada una: <b>Poner de pie</b> (salvo «Levantarse»,
  que parte echado). «Detener» la corta.</p>
  <div class="demos"><!--DEMOS--></div>
</div>
<div class="tarjeta" style="color:var(--suave)">
  Mantén apretado un botón para trotar. Al soltarlo termina el paso y se detiene; si se corta la conexión
  pasa lo mismo. Antes de cada trote: <b>Poner de pie</b> (no arranca a más de 3° de «de pie»).
  Máximo 36 s por vez. Fuente a 6 A, cable en alto y alguien al lado.
</div>
</main>
<script>
const fase = document.getElementById('fase'), mensaje = document.getElementById('mensaje');
const botones = [{el: document.getElementById('avanzar'), ruta: '/empezar'},
                 {el: document.getElementById('retroceder'), ruta: '/empezar_atras'}];
document.getElementById('panel').href = 'http://' + location.hostname + ':8080';
let activo = null, latido = null;
function post(ruta) { return fetch(ruta, {method:'POST'}).catch(() => {}); }
function apretar(b, ev) {
  ev.preventDefault();
  if (activo || b.el.disabled) return;
  activo = b; b.el.classList.add('apretado');
  try { b.el.setPointerCapture(ev.pointerId); } catch (e) {}
  post(b.ruta);
  latido = setInterval(() => post('/latido'), 100);
}
function soltar(ev) {
  if (ev) ev.preventDefault();
  if (!activo) return;
  activo.el.classList.remove('apretado'); activo = null;
  clearInterval(latido); latido = null;
  post('/soltar');
}
for (const b of botones) {
  b.el.addEventListener('pointerdown', ev => apretar(b, ev));
  b.el.addEventListener('pointerup', soltar);
  b.el.addEventListener('pointercancel', soltar);
  b.el.addEventListener('lostpointercapture', soltar);
  b.el.addEventListener('contextmenu', ev => ev.preventDefault());
}
document.addEventListener('visibilitychange', () => { if (document.hidden) soltar(); });
window.addEventListener('blur', () => soltar());
document.getElementById('depie').addEventListener('click', () => post('/de_pie'));
document.getElementById('detener').addEventListener('click', () => post('/detener'));
const demos = [...document.querySelectorAll('.btn-demo')];
for (const d of demos) d.addEventListener('click', () => post('/demo/' + d.dataset.clave));
const NOMBRES = {listo:'listo', trotando:'trotando', terminando:'terminando el paso', de_pie:'poniendo de pie',
                 demo:'prueba en curso', error:'detenido'};
async function refrescar() {
  try {
    const e = await (await fetch('/estado')).json();
    fase.textContent = NOMBRES[e.fase] || e.fase; fase.className = e.fase;
    mensaje.textContent = e.mensaje || '';
    for (const b of botones) b.el.disabled = e.ocupado && !(e.fase === 'trotando' && activo === b);
    document.getElementById('depie').disabled = e.ocupado;
    for (const d of demos) d.disabled = e.ocupado;
    document.getElementById('detener').disabled = !e.ocupado;
  } catch (err) { fase.textContent = 'sin conexión'; fase.className = 'error'; }
}
setInterval(refrescar, 300); refrescar();
</script></body></html>
"""
PAGINA = PAGINA.replace("<!--DEMOS-->", "".join(
    f'<button class="btn-demo" data-clave="{c}">{n}<small>{d}</small></button>' for c, (n, d, _) in DEMOS.items()))


def main():
    global ARGS, ARGS_ATRAS
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--destino", choices=("robot", "gazebo"), default="robot")
    ap.add_argument("--http", type=int, default=8081)
    ap.add_argument("--puerto", default="auto")
    a = ap.parse_args()
    ARGS = T.argumentos(["--destino", a.destino, "--puerto", a.puerto])
    ARGS_ATRAS = T.argumentos(["--destino", a.destino, "--puerto", a.puerto] + ATRAS)
    # misma comprobación que trote.py, con un trote largo como el que puede pedir el botón, en los dos sentidos
    for nombre, args in (("avanzar", ARGS), ("retroceder", ARGS_ATRAS)):
        error = T.comprobar(T.crear_trote(args, medios=16), args)
        if error:
            print(f"{nombre}: {error}")
            return 1
    srv = ThreadingHTTPServer(("0.0.0.0", a.http), Manejador)
    print(f"Mando del trote en http://0.0.0.0:{a.http} ({a.destino})", flush=True)
    try:
        srv.serve_forever()
    except KeyboardInterrupt:
        pass
    return 0


if __name__ == "__main__":
    sys.exit(main())
