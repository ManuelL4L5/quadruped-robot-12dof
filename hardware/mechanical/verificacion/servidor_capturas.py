# -*- coding: utf-8 -*-
"""Servidor local para revisar el despiece: sirve la carpeta de capturas y guarda los PNG que la página
le envía por POST /captura?nombre=xxx (cuerpo = data URL). Uso: python servidor_capturas.py <carpeta> <puerto>"""
import base64, os, sys, urllib.parse
from http.server import SimpleHTTPRequestHandler, ThreadingHTTPServer
from functools import partial

RAIZ = os.path.abspath(sys.argv[1]); PUERTO = int(sys.argv[2])
SALIDA = os.path.join(RAIZ, 'capturas'); os.makedirs(SALIDA, exist_ok=True)

class H(SimpleHTTPRequestHandler):
    def do_POST(self):
        u = urllib.parse.urlparse(self.path)
        if u.path != '/captura':
            self.send_response(404); self.end_headers(); return
        nombre = urllib.parse.parse_qs(u.query).get('nombre', ['captura'])[0]
        nombre = ''.join(c for c in nombre if c.isalnum() or c in '-_') or 'captura'
        datos = self.rfile.read(int(self.headers.get('Content-Length', 0))).decode('ascii')
        png = base64.b64decode(datos.split(',', 1)[1])
        with open(os.path.join(SALIDA, nombre + '.png'), 'wb') as f: f.write(png)
        self.send_response(200); self.send_header('Content-Type', 'text/plain'); self.end_headers(); self.wfile.write(b'ok')
    def log_message(self, *a): pass

ThreadingHTTPServer(('127.0.0.1', PUERTO), partial(H, directory=RAIZ)).serve_forever()
