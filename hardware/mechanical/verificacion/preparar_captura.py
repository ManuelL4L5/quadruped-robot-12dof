# -*- coding: utf-8 -*-
"""Copia un despiece a la carpeta de capturas con un gancho de depuración (window.__dbg) y preserveDrawingBuffer.
Uso: python preparar_captura.py <despiece.html> <salida.html>"""
import sys
src = open(sys.argv[1], encoding='utf-8').read()
a = "renderer = new THREE.WebGLRenderer({ antialias: true });"
b = "requestAnimationFrame(bucle);\n})();"
assert a in src and b in src, 'no encontré los puntos de enganche'
src = src.replace(a, "renderer = new THREE.WebGLRenderer({ antialias: true, preserveDrawingBuffer: true });")
src = src.replace(b, """requestAnimationFrame(bucle);
window.__dbg = { renderer, scene, camera, controls, VISTAS, vis, aplicarVis, distancia, P, GR,
  setE: v => { Eobj = E = v; aplicarE(); },
  vista: (nombre, r) => { const v = VISTAS[nombre]; camera.position.copy(v.obj.clone().add(v.dir.clone().normalize().multiplyScalar(distancia(r || v.r)))); controls.target.copy(v.obj); controls.update(); tween = null; },
  camara: (pos, obj) => { camera.position.copy(P(...pos)); controls.target.copy(P(...obj)); controls.update(); tween = null; } };
})();""")
open(sys.argv[2], 'w', encoding='utf-8').write(src)
print('ok')
