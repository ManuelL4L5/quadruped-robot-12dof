// Extrae la geometría de un despiece (v4 o v5) ejecutando su bloque de geometría con funciones de registro.
// Uso: node v5_extraer.js <despiece.html> <salida.json>
const fs = require('fs');
const vm = require('vm');
const SRC = process.argv[2];
const lines = fs.readFileSync(SRC, 'utf8').split(/\r?\n/);
const ini = lines.findIndex(l => l.startsWith('/* ------------------------------------------------------------ bandeja'));
const fin = lines.findIndex(l => l.startsWith('function construirCables'));
const etIni = lines.findIndex(l => l.startsWith('const etiquetas = []'));
const etFin = lines.findIndex(l => l.startsWith('/* ------------------------------------------------------------ visibilidad'));
const cuerpo = lines.slice(ini, fin).join('\n').replace('cables.push({ pts, color, r, info, mesh: null });', 'cables.push({ pts, color, r, info, mesh: null, linea: linea() });');
const etiq = lines.slice(etIni, etFin).join('\n');

const reg = [];
function linea() {
  const st = new Error().stack.split('\n');
  let n = null; for (const s of st) { const m = s.match(/despiece:(\d+)/); if (m) n = +m[1]; }
  return n;
}
const ctx = { console, Math, JSON, Object, Array, String, Number, linea, reg };
const pre = `
const P = (x, y, z) => ({x, y, z});
const css = () => '#c2327a';
function mat(color, o = {}) { return { color, ...o }; }
const ACERO = mat('acero'), LATON = mat('laton'), SERVO = mat('servo'), DISCO = mat('disco');
const C = { tray: '#6f8fb5', cunas: '#8f73b3', deck: '#4e9e8a', lid: '#a3adb9', hatch: '#c69f3a', nodo: '#c0704e' };
const GR = {};
function grupo(id, off) { GR[id] = { off }; }
grupo('tray', [0, 0, 0]); grupo('cunaD', [80, 0, 0]); grupo('cunaT', [-80, 0, 0]);
grupo('deck', [0, 0, 70]); grupo('nodo', [0, 0, 104]); grupo('lid', [0, 0, 135]); grupo('hatch', [0, 0, -85]);
const THREE = {
  Mesh: function (geo, m) { this.geo = geo; this.m = m; this.position = { copy: v => { this.pos = v; } }; this.rotation = {}; this.userData = {}; },
  SphereGeometry: function (r) { this.tipo = 'esfera'; this.r = r; },
  TorusGeometry: function (R, t) { this.tipo = 'toro'; this.R = R; this.t = t; },
  LineLoop: function (geo) { this.geo = geo; this.userData = {}; },
  BufferGeometry: function () { this.setFromPoints = p => { this.pts = p; return this; }; },
  LineBasicMaterial: function () {},
};
function poner(gid, me, capa, info, pieza) { reg.push({ linea: linea(), gid, capa, pieza: pieza || null, info: info || null, me }); return me; }
function caja(x0, x1, y0, y1, z0, z1, m) { return { forma: 'caja', x0, x1, y0, y1, z0, z1, color: m && m.color, transp: !!(m && m.transparent), bb: [x0, x1, y0, y1, z0, z1] }; }
function cil(eje, a0, a1, c1, c2, r, m) {
  const lo = Math.min(a0, a1), hi = Math.max(a0, a1);
  let bb;
  if (eje === 'x') bb = [lo, hi, c1 - r, c1 + r, c2 - r, c2 + r];
  else if (eje === 'y') bb = [c1 - r, c1 + r, lo, hi, c2 - r, c2 + r];
  else bb = [c1 - r, c1 + r, c2 - r, c2 + r, lo, hi];
  return { forma: 'cil', eje, a0: lo, a1: hi, c1, c2, r, color: m && m.color, transp: !!(m && m.transparent), bb };
}
function placa(plano, r, huecos, a0, t, m) {
  let bb;
  if (plano === 'xy') bb = [r[0], r[1], r[2], r[3], a0, a0 + t];
  else if (plano === 'yz') bb = [a0, a0 + t, r[0], r[1], r[2], r[3]];
  else bb = [r[0], r[1], a0, a0 + t, r[2], r[3]];
  return { forma: 'placa', plano, rect: r, huecos, a0, t, color: m && m.color, transp: !!(m && m.transparent), bb };
}
function barra(A, B, ancho, y0, y1, m) {
  const dx = B[0] - A[0], dz = B[1] - A[1], L = Math.hypot(dx, dz), nx = -dz / L * ancho / 2, nz = dx / L * ancho / 2;
  const xs = [A[0] + nx, A[0] - nx, B[0] + nx, B[0] - nx], zs = [A[1] + nz, A[1] - nz, B[1] + nz, B[1] - nz];
  return { forma: 'barra', A, B, ancho, y0, y1, color: m && m.color, bb: [Math.min(...xs), Math.max(...xs), y0, y1, Math.min(...zs), Math.max(...zs)] };
}
function pieza(gid, id, me, info) { poner(gid, me, 'pieza', info, id); }
const elec = (gid, me, info) => poner(gid, me, 'elec', info);
const union = (gid, me, info) => poner(gid, me, 'union', info);
`;
vm.createContext(ctx);
vm.runInContext(pre, ctx, { filename: 'pre' });
vm.runInContext(cuerpo + '\nthis.cables = cables;', ctx, { filename: 'despiece', lineOffset: ini });
ctx.capaEt = { appendChild() {} };
ctx.document = { createElement: () => ({}) };
vm.runInContext(etiq + '\nthis.etiquetas = etiquetas;', ctx, { filename: 'despiece', lineOffset: etIni });

const out = {
  reg: reg.map(r => {
    const me = r.me;
    let geo;
    if (me.forma) geo = me;
    else if (me.geo && me.geo.tipo === 'esfera') geo = { forma: 'esfera', c: me.pos, r: me.geo.r, bb: [me.pos.x - me.geo.r, me.pos.x + me.geo.r, me.pos.y - me.geo.r, me.pos.y + me.geo.r, me.pos.z - me.geo.r, me.pos.z + me.geo.r] };
    else if (me.geo && me.geo.tipo === 'toro') geo = { forma: 'toro', c: me.pos, R: me.geo.R, t: me.geo.t };
    else if (me.geo && me.geo.pts) geo = { forma: 'lazo', pts: me.geo.pts };
    return { linea: r.linea, gid: r.gid, capa: r.capa, pieza: r.pieza, info: r.info, geo };
  }),
  cables: ctx.cables.map(c => ({ linea: c.linea, color: c.color, r: c.r, info: c.info, pts: c.pts })),
  etiquetas: ctx.etiquetas.map(e => ({ txt: e.el.textContent, p: e.p, g: e.g, clase: e.el.className, dep: e.dep })),
};
fs.writeFileSync(process.argv[3], JSON.stringify(out, null, 1));
console.log('elementos', out.reg.length, 'cables', out.cables.length, 'etiquetas', out.etiquetas.length);
