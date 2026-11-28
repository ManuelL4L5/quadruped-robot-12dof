# -*- coding: utf-8 -*-
"""
gen_kicad.py — Generador del proyecto KiCad 10 del sistema eléctrico del cuadrúpedo
(Robótica Avanzada, UTEC). Fuente de verdad: regenera TODOS los entregables.

Uso:  python gen_kicad.py            (genera + verifica con kicad-cli)
      python gen_kicad.py --no-verify (solo genera)

Solo biblioteca estándar de Python 3.12. La conversión PDF→PNG usa PyMuPDF (fitz)
si está disponible; si no, se omite con un aviso.
"""
from __future__ import annotations

import os
import re
import sys
import json
import uuid
import shutil
import subprocess
import xml.etree.ElementTree as ET
from pathlib import Path

# --------------------------------------------------------------------------- rutas
OUT = Path(r"D:\Repos\ra-cuadrupedo\electrica")
SALIDA = OUT / "salida"
KICAD_CLI = r"D:\Program Files (x86)\KiCad\10.0\bin\kicad-cli.exe"
SYMDIR = Path(r"D:\Program Files (x86)\KiCad\10.0\share\kicad\symbols")
PROJECT = "cuadrupedo"

FECHA = "2026-09-14"
REV = "A"
EMPRESA = "Proyecto de Robótica Avanzada — UTEC"

NS = uuid.UUID("6b7d1c2e-3f40-4a51-8b62-7c83d94e0f15")  # espacio de nombres fijo


def U(name: str) -> str:
    """UUID reproducible (uuid5) a partir de un nombre estable."""
    return str(uuid.uuid5(NS, name))


UUID_ROOT = U("R")
UUID_SHEET = {k: U("S_" + k) for k in ("DI", "DD", "TI", "TD", "COMP")}
PATH_ROOT = "/" + UUID_ROOT
PATH_PATA = {k: PATH_ROOT + "/" + UUID_SHEET[k] for k in ("DI", "DD", "TI", "TD")}
PATH_COMP = PATH_ROOT + "/" + UUID_SHEET["COMP"]
K_PATA = {"DI": 1, "DD": 2, "TI": 3, "TD": 4}

G = 1.27  # rejilla


def fmt(v: float) -> str:
    s = f"{round(v, 4):.4f}".rstrip("0").rstrip(".")
    return "0" if s in ("-0", "") else s


def q(s: str) -> str:
    """Cadena entre comillas con escapes de KiCad."""
    s = s.replace("\\", "\\\\").replace('"', '\\"').replace("\n", "\\n")
    return '"' + s + '"'


# --------------------------------------------------------------------------- S-expresiones
class Sym(str):
    """Átomo sin comillas."""


def sexp_parse(text: str):
    """Parser mínimo: devuelve listas anidadas; cadenas -> str, átomos -> Sym."""
    i, n = 0, len(text)
    stack = [[]]
    while i < n:
        c = text[i]
        if c in " \t\r\n":
            i += 1
        elif c == "(":
            stack.append([])
            i += 1
        elif c == ")":
            lst = stack.pop()
            stack[-1].append(lst)
            i += 1
        elif c == '"':
            j = i + 1
            buf = []
            while j < n:
                ch = text[j]
                if ch == "\\":
                    nxt = text[j + 1]
                    buf.append({"n": "\n", "t": "\t", "r": "\r"}.get(nxt, nxt))
                    j += 2
                elif ch == '"':
                    break
                else:
                    buf.append(ch)
                    j += 1
            stack[-1].append("".join(buf))
            i = j + 1
        else:
            j = i
            while j < n and text[j] not in " \t\r\n()\"":
                j += 1
            stack[-1].append(Sym(text[i:j]))
            i = j
    assert len(stack) == 1, "paréntesis desbalanceados"
    return stack[0]


def sexp_dump(node, depth=0) -> str:
    """Serializa con el estilo de sangrado de KiCad (una lista por línea)."""
    ind = "\t" * depth
    if isinstance(node, Sym):
        return ind + str(node)
    if isinstance(node, str):
        return ind + q(node)
    # lista: cabecera = átomos iniciales en la misma línea
    head, rest = [], []
    for k, item in enumerate(node):
        if not rest and not isinstance(item, list):
            head.append(str(item) if isinstance(item, Sym) else q(item))
        else:
            rest.append(item)
    line = ind + "(" + " ".join(head)
    if not rest:
        return line + ")"
    # caso especial: (pts (xy ..) (xy ..)) y listas cortas de listas planas en una línea
    if head and head[0] == "pts":
        inner = " ".join("(" + " ".join(str(a) for a in it) + ")" for it in rest)
        return line + "\n" + ind + "\t" + inner + "\n" + ind + ")"
    out = [line]
    for it in rest:
        out.append(sexp_dump(it, depth + 1))
    out.append(ind + ")")
    return "\n".join(out)


def find_all(node, key):
    return [it for it in node if isinstance(it, list) and it and it[0] == key]


def find_one(node, key):
    r = find_all(node, key)
    return r[0] if r else None


# --------------------------------------------------------------------------- símbolos oficiales
def extract_symbol_block(lib_path: Path, name: str) -> str:
    """Extrae el bloque (symbol "name" ...) equilibrando paréntesis (respeta cadenas)."""
    text = lib_path.read_text(encoding="utf-8")
    m = re.search(r'^\t\(symbol "%s"' % re.escape(name), text, re.M)
    if not m:
        raise KeyError(f"{name} no está en {lib_path.name}")
    i = m.start() + 1  # el "(" de symbol
    depth = 0
    j = i
    in_str = False
    while j < len(text):
        c = text[j]
        if in_str:
            if c == "\\":
                j += 1
            elif c == '"':
                in_str = False
        else:
            if c == '"':
                in_str = True
            elif c == "(":
                depth += 1
            elif c == ")":
                depth -= 1
                if depth == 0:
                    return text[i:j + 1]
        j += 1
    raise ValueError("bloque sin cerrar")


_official_cache: dict[str, list] = {}


def official_symbol(lib: str, name: str) -> list:
    """Devuelve el árbol del símbolo oficial renombrado a "lib:name"."""
    key = f"{lib}:{name}"
    if key not in _official_cache:
        tree = sexp_parse(extract_symbol_block(SYMDIR / f"{lib}.kicad_sym", name))[0]
        assert tree[0] == "symbol" and tree[1] == name
        tree[1] = key
        _official_cache[key] = tree
    return _official_cache[key]


# --------------------------------------------------------------------------- símbolos propios
def _prop(name, value, x, y, hide=False, justify=None, size=1.27):
    eff = [Sym("effects"), [Sym("font"), [Sym("size"), Sym(fmt(size)), Sym(fmt(size))]]]
    if justify:
        eff.append([Sym("justify")] + [Sym(j) for j in justify.split()])
    if hide:
        eff.append([Sym("hide"), Sym("yes")])
    return [Sym("property"), name, value, [Sym("at"), Sym(fmt(x)), Sym(fmt(y)), Sym("0")], eff]


def _pin(etype, x, y, rot, length, name, number):
    return [Sym("pin"), Sym(etype), Sym("line"),
            [Sym("at"), Sym(fmt(x)), Sym(fmt(y)), Sym(str(rot))],
            [Sym("length"), Sym(fmt(length))],
            [Sym("name"), name, [Sym("effects"), [Sym("font"), [Sym("size"), Sym("1.27"), Sym("1.27")]]]],
            [Sym("number"), number, [Sym("effects"), [Sym("font"), [Sym("size"), Sym("1.27"), Sym("1.27")]]]]]


def box_symbol(name, ref_prefix, left, right, width, desc, keywords="", len_left=2.54, len_right=2.54):
    """Símbolo rectangular. left/right: listas top→bottom de (número, nombre, tipo) o None (hueco).
    Pines de 2,54 mm de paso y 2,54 mm de longitud; en el lado con pines no_connect se usan 5,08 mm
    (len_left/len_right) para que la cruz del no_connect no toque el número de pin.
    Extremos en la rejilla de 1,27 mm."""
    n = max(len(left), len(right))
    y0 = (n - 1) * G            # fila 0 (arriba) en coordenadas de librería (y hacia arriba)
    top = y0 + 2.54
    hw = width / 2
    body = [Sym("symbol"), f"{name}_0_1",
            [Sym("rectangle"), [Sym("start"), Sym(fmt(-hw)), Sym(fmt(top))],
             [Sym("end"), Sym(fmt(hw)), Sym(fmt(-top))],
             [Sym("stroke"), [Sym("width"), Sym("0.254")], [Sym("type"), Sym("default")]],
             [Sym("fill"), [Sym("type"), Sym("background")]]]]
    pins = [Sym("symbol"), f"{name}_1_1"]
    for i, p in enumerate(left):
        if p:
            num, pname, et = p
            pins.append(_pin(et, -(hw + len_left), y0 - i * 2.54, 0, len_left, pname, num))
    for i, p in enumerate(right):
        if p:
            num, pname, et = p
            pins.append(_pin(et, hw + len_right, y0 - i * 2.54, 180, len_right, pname, num))
    sym = [Sym("symbol"), name,
           [Sym("pin_names"), [Sym("offset"), Sym("1.016")]],
           [Sym("exclude_from_sim"), Sym("no")], [Sym("in_bom"), Sym("yes")], [Sym("on_board"), Sym("yes")],
           _prop("Reference", ref_prefix, 0, top + 1.27),
           _prop("Value", name, 0, -top - 1.27),
           _prop("Footprint", "", 0, 0, hide=True),
           _prop("Datasheet", "", 0, 0, hide=True),
           _prop("Description", desc, 0, 0, hide=True)]
    if keywords:
        sym.append(_prop("ki_keywords", keywords, 0, 0, hide=True))
    sym += [body, pins, [Sym("embedded_fonts"), Sym("no")]]
    return sym


def power_symbol_5v2() -> list:
    """Copia de power:+5V renombrada a +5V2 (red de 5,2 V del Matek)."""
    tree = sexp_parse(extract_symbol_block(SYMDIR / "power.kicad_sym", "+5V"))[0]

    def walk(node):
        for k, it in enumerate(node):
            if isinstance(it, list):
                walk(it)
            elif isinstance(it, str) and not isinstance(it, Sym):
                if it == "+5V":
                    node[k] = "+5V2"
                elif it.startswith("+5V_"):
                    node[k] = "+5V2_" + it[4:]
                elif it.startswith("Power symbol creates"):
                    node[k] = "Símbolo de potencia: red de 5,2 V del Matek BEC12S-PRO (etiqueta global \"+5V2\")"
    walk(tree)
    return tree


PI, PO, PA, IN, OUTP, BI = "power_in", "power_out", "passive", "input", "output", "bidirectional"

CUSTOM = {
    "LiPo_3S": box_symbol(
        "LiPo_3S", "BT",
        left=[None, None, None, ("3", "B-", PA), ("4", "B1", PA), ("5", "B2", PA), ("6", "B+", PA)],
        # + y − separados una fila (5,08 mm), alineados con los pines 1/2 del XT60
        right=[("1", "+", PO), None, ("2", "-", PO)],
        width=15.24,
        desc="Batería LiPo 3S CNHL 2200 mAh 40C. B- … B+ = conector de balanceo JST-XH 4 pines",
        keywords="bateria lipo"),
    "XT60": box_symbol(
        # pareja acoplada de 4 pines: 1/2 lado batería (hembra, cable de BT1), 3/4 lado robot (macho)
        "XT60", "J", left=[("1", "+", PA), None, ("2", "-", PA)], right=[("3", "+", PA), None, ("4", "-", PA)],
        width=10.16,
        desc="Par XT60 macho/hembra ya acoplado (desconexión principal). 1(+)/2(−): lado batería; "
             "3(+)/4(−): lado robot"),
    "Alarma_BX100": box_symbol(
        "Alarma_BX100", "A", left=[], right=[("1", "-", PA), ("2", "C1", PA), ("3", "C2", PA), ("4", "C3", PA)],
        width=15.24, desc="Alarma de celdas BX100 (va en el conector de balanceo)"),
    "Molex_5267_3P": box_symbol(
        # filas a 5,08 mm (huecos): la etiqueta VPATA no queda pegada al hilo DATA
        "Molex_5267_3P", "J", left=[], right=[("1", "DATA", PA), None, ("2", "VCC", PA), None, ("3", "GND", PA)],
        width=15.24, desc="Conector (header) Molex 5267 3 pines, paso 2,50 mm (hub). Orden visto desde la placa"),
    "ST3215": box_symbol(
        "ST3215", "M", left=[("3", "DATA", BI), None, ("2", "VCC", PI), None, ("1", "GND", PI)], right=[],
        width=15.24, desc="Servo Feetech ST-3215-C018 (12 V, 30 kg·cm). Orden visto desde el servo: VCC siempre el central"),
    "Matek_BEC12S-PRO": box_symbol(
        "Matek_BEC12S-PRO", "U",
        left=[("1", "IN+", PI), ("2", "IN-", PI), None, ("5", "EN", IN)],
        right=[("3", "OUT+", PO), ("4", "OUT-", PA)],   # OUT- pasivo: evita dos power_out en GND (ver README)
        width=20.32, desc="Buck Matek BEC12S-PRO 9–55 V → 5,2 V, 5 A. EN sin conectar", len_left=5.08),
    "RaspberryPi5": box_symbol(
        "RaspberryPi5", "U",
        left=[("1", "VBUS_USBC", PI), ("2", "GND", PI), None, ("6", "GPIO_5V", PA)],
        right=[("3", "USBA_VBUS", PO), ("4", "USBA_D+", BI), ("5", "USBA_D-", BI)],
        width=33.02, len_left=5.08,
        desc="Raspberry Pi 5 16 GB. Entrada por USB-C con un cable de 100 W (5 A) cortado y soldado al buck; "
             "alternativa: pines 5 V del GPIO"),
    "ESP32-S3-DevKitC-1": box_symbol(
        "ESP32-S3-DevKitC-1", "U",
        left=[("1", "5V", PI), ("3", "3V3", PO), None, ("9", "USB_D+", BI), ("10", "USB_D-", BI), None, ("2", "GND", PI)],
        # 17-11: los buses quedaron soldados al revés del 15-11 y se cambió el firmware:
        # UART1 (bus DEL, A2) en GPIO15/21 y UART2 (bus TRAS, A3) en GPIO17/18.
        right=[("6", "GPIO15", OUTP), ("7", "GPIO21", IN), None, ("4", "GPIO17", OUTP), ("5", "GPIO18", IN), None, ("8", "GPIO1", IN)],
        width=27.94, len_left=5.08, desc="ESP32-S3-DevKitC-1 (solo pines usados). UART1 (bus DEL): TX=GPIO15, RX=GPIO21. UART2 (bus TRAS): TX=GPIO17, RX=GPIO18 (cableado del 2026-11-17). GPIO1 = ADC1_CH0"),
    "Waveshare_BusServoAdapterA": box_symbol(
        "Waveshare_BusServoAdapterA", "A",
        # tipos vistos desde el adaptador: TXD entra al SN74LVC1G126, RXD sale del SN74LVC1G125
        left=[("2", "VIN", PI), None, ("4", "RXD", OUTP), ("5", "TXD", IN), None, ("3", "GND_UART", PA), ("1", "GND_PWR", PI)],
        right=[("6", "DATA_A", BI), ("7", "VCC_A", PO), ("8", "GND_A", PA), None, ("9", "DATA_B", BI), ("10", "VCC_B", PO), ("11", "GND_B", PA)],
        width=30.48, len_right=5.08,
        desc="Waveshare Bus Servo Adapter (A). H1 KF350-2P (GND, DC_IN0 9–12,6 V); H2 UART (GND, RXD, TXD); "
             "H3/H5 puertos de servo (DATA, DC_IN0 «MAX 6A», GND). SN74LVC1G126 (TX) + SN74LVC1G125 (RX) a 3,3 V, pull-up 10 k en DATA. Jumper H4 en «A» = UART externo. "
             "TXD/RXD llevan el nombre del pin del MCU al que se conectan (TX-TX, RX-RX): eléctricamente TXD es entrada del adaptador (al SN74LVC1G126) y RXD salida (del SN74LVC1G125)"),
    "+5V2": power_symbol_5v2(),
}


def lib_file_text() -> str:
    root = [Sym("kicad_symbol_lib"), [Sym("version"), Sym("20241209")], [Sym("generator"), "gen_kicad"],
            [Sym("generator_version"), "1.0"]]
    for name in CUSTOM:
        root.append(CUSTOM[name])
    return sexp_dump(root) + "\n"


def deep_copy_tree(tree: list) -> list:
    return sexp_parse(sexp_dump(tree))[0]


def custom_symbol(name: str) -> list:
    """Copia para lib_symbols con nombre 'cuadrupedo:Name'."""
    tree = deep_copy_tree(CUSTOM[name])
    tree[1] = f"{PROJECT}:{name}"
    return tree


# --------------------------------------------------------------------------- geometría de pines
def symbol_pins(tree: list) -> dict:
    """{número: (x, y, rot, longitud, nombre, tipo)} en coordenadas de librería."""
    pins = {}
    for sub in find_all(tree, "symbol"):
        for p in find_all(sub, "pin"):
            at = find_one(p, "at")
            ln = find_one(p, "length")
            nm = find_one(p, "name")[1]
            num = find_one(p, "number")[1]
            pins[num] = (float(at[1]), float(at[2]), int(float(at[3])), float(ln[1]), nm, str(p[1]))
    return pins


def symbol_props(tree: list) -> dict:
    """Posiciones de librería de Reference y Value: {nombre: (x, y, justify|None)}"""
    out = {}
    for p in find_all(tree, "property"):
        at = find_one(p, "at")
        eff = find_one(p, "effects")
        j = find_one(eff, "justify") if eff else None
        out[p[1]] = (float(at[1]), float(at[2]), " ".join(j[1:]) if j else None)
    return out


def xf(px: float, py: float, rot: int, mirror: str | None) -> tuple[float, float]:
    """Coordenada de librería (y hacia arriba) → desplazamiento en el esquema (y hacia abajo)."""
    x, y = px, -py
    if mirror == "x":
        y = -y
    elif mirror == "y":
        x = -x
    r = rot % 360
    if r == 90:
        x, y = y, -x
    elif r == 180:
        x, y = -x, -y
    elif r == 270:
        x, y = -y, x
    return x, y


# --------------------------------------------------------------------------- hoja
class Placed:
    def __init__(self, sch, lib_id, x, y, rot, mirror, pins):
        self.sch, self.lib_id, self.x, self.y, self.rot, self.mirror, self.pins = sch, lib_id, x, y, rot, mirror, pins

    def pin(self, number: str) -> tuple[float, float]:
        px, py, prot, ln, nm, et = self.pins[number]
        dx, dy = xf(px, py, self.rot, self.mirror)
        return (round(self.x + dx, 4), round(self.y + dy, 4))


class Sch:
    def __init__(self, filename: str, title: str, uuid_name: str, paths: list[str]):
        self.filename = filename
        self.title = title
        self.uuid = U(uuid_name)
        self.paths = paths            # rutas jerárquicas en las que existe esta hoja
        self.lib_symbols: dict[str, list] = {}
        self.items: list[str] = []
        self.sheets: list[str] = []
        self.counter = 0
        self.pin_points: list[tuple[float, float]] = []   # extremos de pin (comprobación de rejilla)
        self.pwr_n = 0
        self.flg_n = 0

    # ---- utilidades
    def _uid(self, kind: str) -> str:
        self.counter += 1
        return U(f"{self.filename}/{kind}/{self.counter}")

    def _lib(self, lib_id: str) -> list:
        if lib_id not in self.lib_symbols:
            lib, name = lib_id.split(":", 1)
            if lib == PROJECT:
                self.lib_symbols[lib_id] = custom_symbol(name)
            else:
                self.lib_symbols[lib_id] = official_symbol(lib, name)
        return self.lib_symbols[lib_id]

    # ---- símbolos
    def sym(self, lib_id, ref, value, x, y, rot=0, mirror=None, refs=None, ref_at=None, val_at=None,
            hide_ref=False, hide_val=False, desc=None, extra_props=None) -> Placed:
        tree = self._lib(lib_id)
        pins = symbol_pins(tree)
        lp = symbol_props(tree)
        if refs is None:
            refs = {p: ref for p in self.paths}
        first_ref = refs[self.paths[0]]
        plc = Placed(self, lib_id, x, y, rot, mirror, pins)
        for n in pins:
            self.pin_points.append(plc.pin(n))

        def prop_line(name, val, at, hide, justify=None):
            eff = f"(effects (font (size 1.27 1.27))"
            if justify:
                eff += f" (justify {justify})"
            if hide:
                eff += " (hide yes)"
            eff += ")"
            return f"\t\t(property {q(name)} {q(val)} (at {fmt(at[0])} {fmt(at[1])} {at[2] if len(at) > 2 else 0}) {eff})"

        def default_at(pname):
            px, py, j = lp.get(pname, (0, 0, None))
            dx, dy = xf(px, py, 0, None)   # los campos no giran con el símbolo
            return (x + dx, y + dy, 0), j

        lines = [f"\t(symbol (lib_id {q(lib_id)}) (at {fmt(x)} {fmt(y)} {rot})"]
        if mirror:
            lines.append(f"\t\t(mirror {mirror})")
        lines.append(f"\t\t(unit 1) (exclude_from_sim no) (in_bom yes) (on_board yes) (dnp no)")
        lines.append(f"\t\t(uuid {q(self._uid('sym'))})")
        if ref.startswith("#"):
            hide_ref = True             # símbolos de potencia: referencia oculta
        ra, rj = default_at("Reference")
        if ref_at:                      # (x, y, rot, justify|None)
            ra, rj = (ref_at[0], ref_at[1], ref_at[2]), ref_at[3]
        va, vj = default_at("Value")
        if val_at:
            va, vj = (val_at[0], val_at[1], val_at[2]), val_at[3]
        lines.append(prop_line("Reference", first_ref, ra, hide_ref, rj))
        lines.append(prop_line("Value", value, va, hide_val, vj))
        lines.append(prop_line("Footprint", "", (x, y, 0), True))
        lines.append(prop_line("Datasheet", "", (x, y, 0), True))
        d = desc if desc is not None else ""
        lines.append(prop_line("Description", d, (x, y, 0), True))
        for pn, pv in (extra_props or {}).items():
            lines.append(prop_line(pn, pv, (x, y, 0), True))
        for n in pins:
            lines.append(f"\t\t(pin {q(n)} (uuid {q(self._uid('pin'))}))")
        lines.append(f"\t\t(instances (project {q(PROJECT)}")
        for p in self.paths:
            lines.append(f"\t\t\t(path {q(p)} (reference {q(refs[p])}) (unit 1))")
        lines.append("\t\t))")
        lines.append("\t)")
        self.items.append("\n".join(lines))
        return plc

    def gnd(self, x, y, rot=0, refs_fmt=None) -> Placed:
        self.pwr_n += 1
        return self.sym("power:GND", self._pwr_ref("#PWR", self.pwr_n), "GND", x, y, rot,
                        refs=self._pwr_refs("#PWR", self.pwr_n, refs_fmt))

    def power(self, lib_id, value, x, y, rot=0, val_at=None) -> Placed:
        self.pwr_n += 1
        return self.sym(lib_id, self._pwr_ref("#PWR", self.pwr_n), value, x, y, rot,
                        refs=self._pwr_refs("#PWR", self.pwr_n, None), val_at=val_at)

    def flag(self, x, y, rot=0, val_at=None) -> Placed:
        self.flg_n += 1
        return self.sym("power:PWR_FLAG", self._pwr_ref("#FLG", self.flg_n), "PWR_FLAG", x, y, rot,
                        refs=self._pwr_refs("#FLG", self.flg_n, None), val_at=val_at)

    # referencias de potencia únicas por hoja/instancia
    def _pwr_ref(self, prefix, n):
        return prefix + self.pwr_prefix(self.paths[0]) + f"{n:02d}"

    def _pwr_refs(self, prefix, n, _unused):
        return {p: prefix + self.pwr_prefix(p) + f"{n:02d}" for p in self.paths}

    def pwr_prefix(self, path: str) -> str:  # se sobreescribe por hoja
        return "0"

    # ---- cableado
    def wire(self, *pts, width=0):
        pts = [tuple(p) for p in pts]
        for a, b in zip(pts, pts[1:]):
            self.items.append(
                f"\t(wire (pts (xy {fmt(a[0])} {fmt(a[1])}) (xy {fmt(b[0])} {fmt(b[1])}))"
                f" (stroke (width {fmt(width)}) (type default)) (uuid {q(self._uid('wire'))}))")

    def junction(self, p):
        self.items.append(f"\t(junction (at {fmt(p[0])} {fmt(p[1])}) (diameter 0) (color 0 0 0 0) (uuid {q(self._uid('junc'))}))")

    def nc(self, p):
        self.items.append(f"\t(no_connect (at {fmt(p[0])} {fmt(p[1])}) (uuid {q(self._uid('nc'))}))")

    def label(self, name, p, rot=0):
        justify = {0: "left bottom", 180: "right bottom", 90: "left bottom", 270: "right bottom"}[rot]
        self.items.append(
            f"\t(label {q(name)} (at {fmt(p[0])} {fmt(p[1])} {rot}) (effects (font (size 1.27 1.27)) (justify {justify}))"
            f" (uuid {q(self._uid('label'))}))")

    def hlabel(self, name, shape, p, rot=0):
        justify = {0: "left", 180: "right", 90: "left", 270: "right"}[rot]
        self.items.append(
            f"\t(hierarchical_label {q(name)} (shape {shape}) (at {fmt(p[0])} {fmt(p[1])} {rot})"
            f" (effects (font (size 1.27 1.27)) (justify {justify})) (uuid {q(self._uid('hlabel'))}))")

    def text(self, s, p, size=1.27, bold=False, justify="left bottom", rot=0):
        font = f"(font (size {fmt(size)} {fmt(size)})" + (" (thickness 0.254) (bold yes)" if bold else "") + ")"
        self.items.append(
            f"\t(text {q(s)} (exclude_from_sim no) (at {fmt(p[0])} {fmt(p[1])} {rot})"
            f" (effects {font} (justify {justify})) (uuid {q(self._uid('text'))}))")

    def sheet(self, name, file, uid, page, x, y, w, h, pins):
        """pins: lista de (nombre, tipo, lado, offset) — lado: 'L','R','T','B'; offset a lo largo del lado."""
        # el nombre empieza a la derecha del pin superior más a la derecha, para que su cable no lo cruce
        top_offs = [off for _, _, side, off in pins if side == "T"]
        name_x = x + max(top_offs) + 2.54 if top_offs else x
        lines = [f"\t(sheet (at {fmt(x)} {fmt(y)}) (size {fmt(w)} {fmt(h)}) (exclude_from_sim no) (in_bom yes) (on_board yes) (dnp no)",
                 "\t\t(stroke (width 0.1524) (type solid)) (fill (color 0 0 0 0.0000))",
                 f"\t\t(uuid {q(uid)})",
                 f"\t\t(property \"Sheetname\" {q(name)} (at {fmt(name_x)} {fmt(y - 0.7)} 0) (effects (font (size 1.27 1.27) (thickness 0.254) (bold yes)) (justify left bottom)))",
                 f"\t\t(property \"Sheetfile\" {q(file)} (at {fmt(x)} {fmt(y + h + 0.7)} 0) (hide yes) (effects (font (size 1.27 1.27)) (justify left top)))"]
        pts = {}
        for pname, ptype, side, off in pins:
            # convención de KiCad (demos oficiales): (180 left), (0 right), (90 right), (270 left) → texto dentro
            if side == "L":
                px, py, rot, j = x, y + off, 180, "left"
            elif side == "R":
                px, py, rot, j = x + w, y + off, 0, "right"
            elif side == "T":
                px, py, rot, j = x + off, y, 90, "right"
            else:
                px, py, rot, j = x + off, y + h, 270, "left"
            pts[pname] = (round(px, 4), round(py, 4))
            self.pin_points.append(pts[pname])
            lines.append(f"\t\t(pin {q(pname)} {ptype} (at {fmt(px)} {fmt(py)} {rot}) (uuid {q(self._uid('spin'))})"
                         f" (effects (font (size 1.27 1.27)) (justify {j})))")
        lines.append(f"\t\t(instances (project {q(PROJECT)} (path {q(PATH_ROOT)} (page {q(str(page))}))))")
        lines.append("\t)")
        self.sheets.append("\n".join(lines))
        return pts

    # ---- salida
    def render(self, root=False) -> str:
        out = ["(kicad_sch (version 20250114) (generator \"eeschema\") (generator_version \"9.0\")",
               f"\t(uuid {q(self.uuid)})",
               "\t(paper \"A4\")",
               "\t(title_block",
               f"\t\t(title {q(self.title)})",
               f"\t\t(date {q(FECHA)})",
               f"\t\t(rev {q(REV)})",
               f"\t\t(company {q(EMPRESA)})",
               "\t)",
               "\t(lib_symbols"]
        for lid in sorted(self.lib_symbols):
            out.append(sexp_dump(self.lib_symbols[lid], 2))
        out.append("\t)")
        out += self.items
        out += self.sheets
        if root:
            out.append("\t(sheet_instances (path \"/\" (page \"1\")))")
        out.append("\t(embedded_fonts no)")
        out.append(")")
        return "\n".join(out) + "\n"

    def check_grid(self):
        bad = [p for p in self.pin_points if abs(p[0] / G - round(p[0] / G)) > 1e-3 or abs(p[1] / G - round(p[1] / G)) > 1e-3]
        if bad:
            raise SystemExit(f"{self.filename}: extremos de pin fuera de la rejilla de 1,27 mm: {bad[:5]}")


# --------------------------------------------------------------------------- hoja raíz
def build_root() -> Sch:
    s = Sch("cuadrupedo.kicad_sch", "Cuadrúpedo RA — potencia y distribución", "R", [PATH_ROOT])
    s.pwr_prefix = lambda path: "0"

    # ---- batería, alarma, XT60 (arriba a la izquierda)
    # DY baja el grupo para que el tramo vertical J1.3 → F1 tenga sitio para la etiqueta VBAT_RAW
    DY = 5.08
    a1 = s.sym(f"{PROJECT}:Alarma_BX100", "A1", "Alarma BX100", 27.94, 55.88 + DY,
               ref_at=(20.32, 47.0 + DY, 0, "left"), val_at=(20.32, 64.77 + DY, 0, "left"))
    bt = s.sym(f"{PROJECT}:LiPo_3S", "BT1", "LiPo 3S 2200 mAh 40C (CNHL)", 55.88, 52.07 + DY,
               ref_at=(48.26, 39.37 + DY, 0, "left"), val_at=(48.26, 66.04 + DY, 0, "left"))
    j1 = s.sym(f"{PROJECT}:XT60", "J1", "XT60", 87.63, 46.99 + DY,
               ref_at=(87.63, 40.64 + DY, 0, None), val_at=(87.63, 53.34 + DY, 0, None))
    # balanceo: A1 (-,C1,C2,C3) <-> BT1 (B-,B1,B2,B+)
    for pa, pb in (("1", "3"), ("2", "4"), ("3", "5"), ("4", "6")):
        s.wire(a1.pin(pa), bt.pin(pb))
    s.text("Umbral 3,5 V/celda (10,5 V).\nDesconectar al guardar.", (20.32, 71.12 + DY))
    # + y - de la batería al XT60 (lado batería, a la izquierda de J1)
    s.wire(bt.pin("1"), j1.pin("1"))
    s.wire(bt.pin("2"), j1.pin("2"))
    # lado robot: VBAT_RAW sale de J1.3 hacia F1 y GND de J1.4 (J1 queda en serie, sin ramales
    # entre BT1 y el conector)
    YP = 33.02
    p3, p4 = j1.pin("3"), j1.pin("4")
    XR = p3[0] + 2.54                # columna del lado robot, a la derecha de los pines 3/4 de J1
    f1 = s.sym("Device:Fuse", "F1", "MINI 30 A", 104.14, YP, rot=90,
               ref_at=(104.14, 29.21, 90, None), val_at=(104.14, 36.83, 90, None),
               desc="portafusibles en línea 12 AWG, a menos de 5 cm del XT60")
    s.wire(p3, (XR, p3[1]), (XR, YP), f1.pin("1"))
    s.label("VBAT_RAW", (XR, p3[1] - 3.81), 90)
    s.wire(p4, (XR, p4[1]), (XR, p4[1] + 7.62))
    s.gnd(XR, p4[1] + 7.62)
    s.text("J1: par XT60 acoplado, en serie.\n"
           "F1: portafusibles en línea 12 AWG,\na menos de 5 cm del XT60.",
           (63.5, 78.74))

    X0, X1 = 111.76, 259.08         # tronco P+ (X0 = derivación DI, X1 = pin VBAT de la hoja Cómputo)
    s.wire(f1.pin("2"), (X0, YP))
    s.wire((X0, YP), (X1, YP), width=0.5)
    # +BATT, PWR_FLAG, C1, D1 junto al nodo
    s.junction((X0, YP))
    s.wire((X0, YP), (X0, YP - 2.54))
    s.power("power:+BATT", "+BATT", X0, YP - 2.54)
    xf_ = 124.46
    s.junction((xf_, YP))
    s.wire((xf_, YP), (xf_, YP - 2.54))
    s.flag(xf_, YP - 2.54)
    xc = 152.4
    s.junction((xc, YP))
    c1 = s.sym("Device:C_Polarized", "C1", "1000 µF / 25 V baja ESR", xc, YP + 6.35,
               ref_at=(xc + 2.54, YP + 3.81, 0, "left"), val_at=(xc + 2.54, YP + 8.89, 0, "left"))
    s.wire((xc, YP), c1.pin("1"))
    s.wire(c1.pin("2"), (xc, YP + 12.7))
    s.gnd(xc, YP + 12.7)
    xd = 190.5
    s.junction((xd, YP))
    # TVS unidireccional SMBJ15A = símbolo de zener (Device no tiene TVS unidireccional; D_TVS es bidireccional).
    # rot=270: pin 1 (K) arriba, pin 2 (A) abajo
    d1 = s.sym("Device:D_Zener", "D1", "SMBJ15A", xd, YP + 6.35, rot=270,
               ref_at=(xd + 7.62, YP + 3.81, 90, None), val_at=(xd + 7.62, YP + 8.89, 90, None),
               desc="TVS unidireccional SMBJ15A (15 V): cátodo a +BATT, ánodo a GND")
    s.wire((xd, YP), d1.pin("1"))
    s.wire(d1.pin("2"), (xd, YP + 12.7))
    s.gnd(xd, YP + 12.7)
    s.text("TVS unidireccional:\ncátodo (K) a +BATT,\nánodo (A) a GND", (xd + 3.81, YP + 20.32))

    # ---- hojas de pata
    SW, SH = 17.78, 22.86
    SY = 64.77
    YM = 116.84                      # tronco P- (GND)
    XS = [106.68, 142.24, 177.8, 213.36]
    names = [("DI", "Pata DI (delantera izq.)", "BUS_DEL"), ("DD", "Pata DD (delantera der.)", "BUS_DEL"),
             ("TI", "Pata TI (trasera izq.)", "BUS_TRAS"), ("TD", "Pata TD (trasera der.)", "BUS_TRAS")]
    for (key, nm, bus), sx in zip(names, XS):
        pins = s.sheet(nm, "pata.kicad_sch", UUID_SHEET[key], 2 + K_PATA[key] - 1, sx, SY, SW, SH,
                       [("VBAT", "passive", "T", 5.08), ("GND", "passive", "B", 5.08), ("DATA", "bidirectional", "R", 11.43)])
        pv, pg, pd = pins["VBAT"], pins["GND"], pins["DATA"]
        if abs(pv[0] - X0) > 1e-6:       # en X0 ya hay junction (inicio del tronco)
            s.junction((pv[0], YP))
        s.wire((pv[0], YP), pv)
        s.wire(pg, (pg[0], YM))
        s.junction((pg[0], YM))
        s.wire(pd, (pd[0] + 5.08, pd[1]))
        s.label(bus, (pd[0] + 5.08, pd[1]), 0)

    # ---- hoja de cómputo
    CX, CY, CW, CH = 251.46, 78.74, 27.94, 27.94
    cp = s.sheet("Cómputo", "computo.kicad_sch", UUID_SHEET["COMP"], 6, CX, CY, CW, CH,
                 [("VBAT", "passive", "T", 7.62), ("GND", "passive", "B", 7.62),
                  ("BUS_DEL", "bidirectional", "L", 8.89), ("BUS_TRAS", "bidirectional", "L", 13.97)])
    pv, pg = cp["VBAT"], cp["GND"]
    s.wire((pv[0], YP), pv)              # extremo del tronco P+ (X1 = pv[0])
    assert abs(pv[0] - X1) < 1e-6, (pv, X1)
    s.wire(pg, (pg[0], YM))
    for nm in ("BUS_DEL", "BUS_TRAS"):
        p = cp[nm]
        s.wire(p, (p[0] - 5.08, p[1]))
        s.label(nm, (p[0] - 5.08, p[1]), 180)

    # ---- tronco P- (GND). PWR_FLAG en GND: el XT60 (J1, pasivo) separa GND del pin "-" (power_out) de BT1
    XG0 = 99.06
    s.wire((XG0, YM), (pg[0], YM), width=0.5)
    s.gnd(XG0, YM)
    s.flag(XG0, YM)

    # ---- textos informativos
    s.text("NODO P+ / P− : 1 PCT-218 por polo (8 bocas: tronco, 4 patas, lógica y 2 libres), montado en el robot.\n"
           "Tronco 14 AWG. Pelar 10 mm y tirar del cable al cerrar.", (20.32, 142.24))
    s.text("Ramas a patas: 18 AWG silicona, ≤ 35 cm, en estrella desde el nodo\n"
           "(nunca encadenar potencia por los cables de los servos).", (20.32, 86.36))
    s.text("IDs de servos: DI 1-2-3, DD 4-5-6, TI 7-8-9, TD 10-11-12\n(abducción, cadera, rodilla).", (20.32, 97.79))
    s.text("Bus DEL = DI + DD (IDs 1-6, UART1); bus TRAS = TI + TD (IDs 7-12, UART2).\n"
           "Un hub doble por cuna, un solo DATA por hub.\n"
           "Cable de datos: DATA + GND trenzados 24 AWG, SIN hilo VCC.", (20.32, 109.22))
    s.text("Tronco P+ (14 AWG)", (X1 - 2.54, YP - 1.27), justify="right bottom")
    s.text("Tronco P− (14 AWG)", (pg[0] - 2.54, YM + 2.54), justify="right top")
    s.text("Hojas: pata.kicad_sch (4 instancias DI/DD/TI/TD, páginas 2-5; referencias F{k}0, C{k}0, J{k}n, M{k}n)\n"
           "y computo.kicad_sch (página 6).", (20.32, 154.94))
    s.text("Cuadrúpedo RA — sistema eléctrico: batería 3S, nodo de potencia, 4 hubs de pata y cómputo",
           (20.32, 22.86), size=1.778, bold=True)
    s.check_grid()
    return s


# --------------------------------------------------------------------------- hoja pata
def build_pata() -> Sch:
    paths = [PATH_PATA[k] for k in ("DI", "DD", "TI", "TD")]
    s = Sch("pata.kicad_sch", "Pata — hub y 3 servos", "SCH_PATA", paths)
    kk = {PATH_PATA[k]: K_PATA[k] for k in K_PATA}
    s.pwr_prefix = lambda path: str(kk[path])

    def refs(pattern):
        return {p: pattern.format(k=kk[p]) for p in paths}

    # ---- entrada VBAT -> fusible -> VPATA, condensador del hub
    YV = 33.02
    s.hlabel("VBAT", "passive", (20.32, YV), 180)
    f1 = s.sym("Device:Fuse", "F10", "MINI 10 A", 33.02, YV, rot=90, refs=refs("F{k}0"),
               ref_at=(33.02, 29.21, 90, None), val_at=(33.02, 36.83, 90, None),
               desc="portafusibles en línea 18 AWG en la entrada del hub")
    s.wire((20.32, YV), f1.pin("1"))
    xn = 43.18
    s.wire(f1.pin("2"), (xn, YV))
    s.junction((xn, YV))
    c1 = s.sym("Device:C_Polarized", "C10", "1000 µF / 25 V baja ESR", xn, YV + 6.35, refs=refs("C{k}0"),
               ref_at=(xn + 2.54, YV + 3.81, 0, "left"), val_at=(xn + 2.54, YV + 8.89, 0, "left"))
    s.wire((xn, YV), c1.pin("1"))
    s.wire(c1.pin("2"), (xn, YV + 12.7))
    s.gnd(xn, YV + 12.7)
    # PWR_FLAG en VPATA: el fusible aísla la red del PWR_FLAG de +BATT (ERC "power pin not driven")
    xfl = 53.34
    s.wire((xn, YV), (xfl, YV))
    s.junction((xfl, YV))
    s.wire((xfl, YV), (xfl, YV - 2.54))
    s.flag(xfl, YV - 2.54)
    s.wire((xfl, YV), (60.96, YV))
    s.label("VPATA", (60.96, YV), 0)
    # GND y DATA de la hoja
    s.hlabel("GND", "passive", (20.32, 53.34), 180)
    s.wire((20.32, 53.34), (25.4, 53.34))
    s.gnd(25.4, 53.34)
    s.text("portafusibles en\nlínea 18 AWG", (20.32, 44.45))
    s.hlabel("DATA", "bidirectional", (20.32, 68.58), 180)
    s.wire((20.32, 68.58), (30.48, 68.58))
    s.label("DATA", (30.48, 68.58), 0)

    # ---- headers del hub y servos
    # bloque de conectores y servos en el centro de la hoja; notas en la columna derecha y a la izquierda
    XJ, XM = 139.7, 182.88
    rows = [("J{k}1", "M{k}1", "ST-3215-C018 abducción", 45.72),
            ("J{k}2", "M{k}2", "ST-3215-C018 cadera", 91.44),
            ("J{k}3", "M{k}3", "ST-3215-C018 rodilla", 137.16)]
    for jref, mref, mval, yc in rows:
        j = s.sym(f"{PROJECT}:Molex_5267_3P", jref.format(k=1), "Molex 5267 3P", XJ, yc, refs=refs(jref),
                  ref_at=(XJ - 7.62, yc - 10.16, 0, "left"), val_at=(XJ - 7.62, yc + 10.16, 0, "left"))
        m = s.sym(f"{PROJECT}:ST3215", mref.format(k=1), mval, XM, yc, refs=refs(mref),
                  ref_at=(XM - 7.62, yc - 10.16, 0, "left"), val_at=(XM - 7.62, yc + 10.16, 0, "left"))
        # J.1 DATA <-> M.3 DATA ; J.2 VCC <-> M.2 VCC ; J.3 GND <-> M.1 GND
        s.wire(j.pin("1"), m.pin("3"))
        s.wire(j.pin("2"), m.pin("2"))
        s.wire(j.pin("3"), m.pin("1"))
        xl = j.pin("1")[0] + 3.81
        s.label("DATA", (xl, j.pin("1")[1]), 0)
        s.label("VPATA", (xl, j.pin("2")[1]), 0)
        xg = j.pin("3")[0] + 11.43
        pg = (xg, j.pin("3")[1])
        s.junction(pg)
        s.wire(pg, (xg, pg[1] + 3.81))
        s.gnd(xg, pg[1] + 3.81)
    s.text("cable de 3 hilos del servo (≈ 20 cm)", (XJ + 8.89, 31.75))
    XN = 205.74                      # columna de notas a la derecha de los servos
    s.text("Hub: placa perforada 5×7 cm. 12 V y GND del hub con hilo\n"
           "de 18 AWG (hasta 8 A), SOLDADOS al hub, no enchufados, con\n"
           "alivio de tensión: si el GND se suelta, hasta 8 A vuelven por\n"
           "el GND del hilo de datos y queman la placa lógica.\n"
           "Cada servo en su propio conector (contacto 5264 ≈ 3 A).", (XN, 50.8))
    s.text("Las redes DATA / VPATA / GND de los tres conectores\n"
           "se unen en el hub (mismo hilo de datos).", (XN, 93.98))
    s.text("Referencias por instancia: pata k → F{k}0, C{k}0,\n"
           "J{k}1-3, M{k}1-3 (DI=1, DD=2, TI=3, TD=4).", (XN, 139.7))
    s.text("IDs por instancia (k = 1 DI, 2 DD, 3 TI, 4 TD):\n"
           "M{k}1 = 3k−2 abducción, M{k}2 = 3k−1 cadera, M{k}3 = 3k rodilla\n"
           "→ DI 1-2-3, DD 4-5-6, TI 7-8-9, TD 10-11-12.\n"
           "Todos salen de fábrica con el mismo ID: asignarlos de uno en uno\n"
           "en banco (adaptador con jumper H4 en «B», por USB).",
           (20.32, 111.76))
    s.check_grid()
    return s


# --------------------------------------------------------------------------- hoja cómputo
def build_computo() -> Sch:
    s = Sch("computo.kicad_sch", "Cómputo — Pi 5, ESP32-S3 y adaptadores de bus", "SCH_COMP", [PATH_COMP])
    s.pwr_prefix = lambda path: "5"

    # ---- entradas jerárquicas
    s.hlabel("GND", "passive", (20.32, 25.4), 180)
    s.wire((20.32, 25.4), (27.94, 25.4))
    s.gnd(27.94, 25.4)
    YV = 35.56
    s.hlabel("VBAT", "passive", (20.32, YV), 180)
    f2 = s.sym("Device:Fuse", "F2", "MINI 5 A", 33.02, YV, rot=90,
               ref_at=(33.02, 31.75, 90, None), val_at=(33.02, 39.37, 90, None),
               desc="portafusibles en línea 18 AWG de la rama lógica")
    s.wire((20.32, YV), f2.pin("1"))
    xn = 48.26
    s.wire(f2.pin("2"), (xn, YV))
    s.junction((xn, YV))
    c2 = s.sym("Device:C_Polarized", "C2", "1000 µF / 25 V baja ESR", xn, YV + 6.35,
               # referencia a la derecha: a la izquierda quedaba pegada al «+» de polaridad
               ref_at=(xn + 2.54, YV + 3.81, 0, "left"), val_at=(xn - 2.54, YV + 8.89, 0, "right"))
    s.wire((xn, YV), c2.pin("1"))
    s.wire(c2.pin("2"), (xn, YV + 12.7))
    s.gnd(xn, YV + 12.7)
    # PWR_FLAG en VLOG (el fusible F2 aísla la red del PWR_FLAG de +BATT)
    xfl = 55.88
    s.wire((xn, YV), (xfl, YV))
    s.junction((xfl, YV))
    s.wire((xfl, YV), (xfl, YV - 2.54))
    s.flag(xfl, YV - 2.54)

    # ---- Matek BEC
    u1 = s.sym(f"{PROJECT}:Matek_BEC12S-PRO", "U1", "Matek BEC12S-PRO (alt. BEC20S-PRO)", 81.28, 39.37,
               ref_at=(71.12, 31.75, 0, "left"), val_at=(71.12, 55.88, 0, "left"))
    s.wire((xfl, YV), u1.pin("1"))
    s.label("VLOG", (60.96, YV), 0)
    p = u1.pin("2")
    s.wire(p, (63.5, p[1]), (63.5, YV + 12.7))      # pines izquierdos de 5,08 mm: extremo en x = 66,04
    s.gnd(63.5, YV + 12.7)
    s.nc(u1.pin("5"))
    # +5V2 la impulsa OUT+ (power_out); un PWR_FLAG adicional daría conflicto power_out/power_out en ERC
    po = u1.pin("3")
    s.wire(po, (101.6, po[1]))
    s.power(f"{PROJECT}:+5V2", "+5V2", 101.6, po[1])
    p = u1.pin("4")
    s.wire(p, (96.52, p[1]), (96.52, YV + 12.7))
    s.gnd(96.52, YV + 12.7)
    s.text("5,2 V por defecto: NO puentear los pads 8V/12V.\nSin protección de polaridad inversa.\n"
           "Entrada mínima 9 V (BEC12S) / 7 V (BEC20S): respetar la alarma a 10,5 V.", (71.12, 64.77))

    # Primera versión (2026-10-22): sin divisor de batería (R1, R2, C5 y VBAT_SENSE) ni PTC F3 hacia los
    # adaptadores. La alarma de celdas vigila la batería; F3 queda como mejora (VLOG en 22 AWG mientras tanto).
    s.text("v1: sin VBAT_SENSE (la alarma de celdas vigila la batería)\n"
           "ni PTC F3: VLOG en 22 AWG para que F2 lo proteja", (20.32, 77.47))

    # ---- Raspberry Pi 5
    YB = 95.25                       # 3,81 mm más abajo: deja sitio a la nota del cable USB-C sobre U2
    DX = 10.16                       # bloque Pi desplazado a la derecha: el valor largo de C3 no llega al marco
    # +5,08 mm: pines izquierdos de 5,08 mm y la X de GPIO_5V lejos de la bajada de GND (xg2)
    u2 = s.sym(f"{PROJECT}:RaspberryPi5", "U2", "Raspberry Pi 5 16 GB", 81.28 + DX + 5.08, YB + 3.81,
               ref_at=(62.23 + DX + 7.62, YB - 4.0, 0, "left"), val_at=(62.23 + DX + 7.62, YB + 12.7, 0, "left"))
    xp = 33.02 + DX
    s.power(f"{PROJECT}:+5V2", "+5V2", xp, YB)
    s.wire((xp, YB), u2.pin("1"))
    # C3 2,54 mm más a la izquierda: su referencia va a la derecha (a la izquierda se pegaba al «+»)
    xc3, xc4 = 38.1 + DX, 48.26 + DX
    for xc, ref, lib, val, vside in ((xc3, "C3", "Device:C_Polarized", "1000 µF / 25 V baja ESR", -1), (xc4, "C4", "Device:C", "100 nF", 1)):
        s.junction((xc, YB))
        vj = "left" if vside > 0 else "right"
        c = s.sym(lib, ref, val, xc, YB + 6.35, ref_at=(xc + 2.54, YB + 3.81, 0, "left"), val_at=(xc + vside * 2.54, YB + 8.89, 0, vj))
        s.wire((xc, YB), c.pin("1"))
        s.wire(c.pin("2"), (xc, YB + 12.7))
        s.gnd(xc, YB + 12.7)
    p = u2.pin("2")
    xg2 = 59.69 + DX
    s.wire(p, (xg2, p[1]), (xg2, YB + 12.7))
    s.gnd(xg2, YB + 12.7)
    s.nc(u2.pin("6"))
    for pin, net in (("3", "USB_VBUS"), ("4", "USB_DP"), ("5", "USB_DM")):
        p = u2.pin(pin)
        s.wire(p, (p[0] + 5.08, p[1]))
        s.label(net, (p[0] + 5.08, p[1]), 0)
    s.text("cable USB-C de 100 W (5 A) cortado a ≤ 30 cm y soldado al Matek; PSU_MAX_CURRENT=5000 en la EEPROM",
           (33.02 + DX, YB - 7.62))
    s.text("GPIO_5V: alternativa, alimentar por pines 2/4 del GPIO", (64.77 + DX, YB + 17.78))
    s.text("cable USB-A a USB-C con datos (micro-ROS)", (106.68 + DX, YB + 12.7))

    # ---- ESP32-S3
    YE = 124.46
    u3 = s.sym(f"{PROJECT}:ESP32-S3-DevKitC-1", "U3", "ESP32-S3-DevKitC-1", 152.4, YE,
               ref_at=(138.43, YE - 12.7, 0, "left"), val_at=(138.43, YE + 12.7, 0, "left"))
    for pin, net in (("1", "USB_VBUS"), ("9", "USB_DP"), ("10", "USB_DM")):
        p = u3.pin(pin)
        s.wire(p, (p[0] - 7.62, p[1]))
        s.label(net, (p[0] - 7.62, p[1]), 180)
    p = u3.pin("2")
    s.wire(p, (p[0] - 5.08, p[1]))
    s.gnd(p[0] - 5.08, p[1])
    s.nc(u3.pin("3"))
    for pin, net in (("6", "UART1_TX"), ("7", "UART1_RX"), ("4", "UART2_TX"), ("5", "UART2_RX")):
        p = u3.pin(pin)
        s.wire(p, (p[0] + 5.08, p[1]))
        s.label(net, (p[0] + 5.08, p[1]), 0)
    s.nc(u3.pin("8"))                # antes VBAT_SENSE: sin divisor de batería en la v1
    s.text("micro-ROS por USB; UART1/UART2 a los adaptadores (TX-TX, RX-RX, sin cruzar)", (138.43, YE + 16.51))

    # ---- adaptadores Waveshare A2 (DEL) y A3 (TRAS)
    XA = 223.52                      # pines derechos de 5,08 mm: extremos en la misma x que antes
    for ref, yc, val, tx, rx, bus in (("A2", 55.88, "Adaptador bus DEL", "UART1_TX", "UART1_RX", "BUS_DEL"),
                                        ("A3", 101.6, "Adaptador bus TRAS", "UART2_TX", "UART2_RX", "BUS_TRAS")):
        a = s.sym(f"{PROJECT}:Waveshare_BusServoAdapterA", ref, val, XA, yc,
                  ref_at=(XA - 15.24, yc - 12.7, 0, "left"), val_at=(XA - 15.24, yc + 12.7, 0, "left"))
        # lado izquierdo
        p = a.pin("2"); s.wire(p, (p[0] - 7.62, p[1])); s.label("VLOG", (p[0] - 7.62, p[1]), 180)
        p = a.pin("4"); s.wire(p, (p[0] - 7.62, p[1])); s.label(rx, (p[0] - 7.62, p[1]), 180)
        p = a.pin("5"); s.wire(p, (p[0] - 7.62, p[1])); s.label(tx, (p[0] - 7.62, p[1]), 180)
        pu, pp = a.pin("3"), a.pin("1")
        xg = pp[0] - 5.08
        s.wire(pu, (xg, pu[1]), (xg, pp[1]))
        s.wire(pp, (xg, pp[1]))
        s.junction((xg, pp[1]))
        s.wire((xg, pp[1]), (xg, pp[1] + 2.54))
        s.gnd(xg, pp[1] + 2.54)
        # lado derecho
        p = a.pin("6"); s.wire(p, (p[0] + 5.08, p[1])); s.hlabel(bus, "bidirectional", (p[0] + 5.08, p[1]), 0)
        s.nc(a.pin("7"))
        p = a.pin("8")
        s.wire(p, (p[0] + 5.08, p[1]))
        s.gnd(p[0] + 5.08, p[1])
        # a 1,27 mm en una línea se saldría del marco: dos líneas a la derecha del GND de GND_A
        s.text("hilo VCC del cable\nadaptador→hub CORTADO", (p[0] + 8.89, p[1] + 1.27))
        for pin in ("9", "10", "11"):
            s.nc(a.pin(pin))
        s.text("puerto B sin usar", (a.pin("10")[0] + 3.81, a.pin("10")[1] + 0.5))
        s.text("jumper H4 en «A» (UART externo)", (XA - 15.24, yc + 16.51))

    s.text("Rama lógica 18 AWG (cable comprado; mismo calibre que el portafusibles F2). "
           "Los adaptadores se alimentan a 12 V por su bornera KF350 (no por USB).", (20.32, 152.4))
    s.text("Buses de servos: DATA + GND trenzados hacia los hubs (BUS_DEL = DI + DD, BUS_TRAS = TI + TD).", (20.32, 157.48))
    s.check_grid()
    return s


# --------------------------------------------------------------------------- proyecto
def kicad_pro_text() -> str:
    pro = {
        "board": {"design_settings": {"defaults": {}, "rule_severities": {}, "rules": {}}, "layer_presets": [], "viewports": []},
        "boards": [],
        "cvpcb": {"equivalence_files": []},
        "libraries": {"pinned_footprint_libs": [], "pinned_symbol_libs": []},
        "meta": {"filename": f"{PROJECT}.kicad_pro", "version": 3},
        "net_settings": {
            "classes": [{"bus_width": 12, "clearance": 0.2, "diff_pair_gap": 0.25, "diff_pair_via_gap": 0.25,
                         "diff_pair_width": 0.2, "line_style": 0, "microvia_diameter": 0.3, "microvia_drill": 0.1,
                         "name": "Default", "pcb_color": "rgba(0, 0, 0, 0.000)", "priority": 2147483647,
                         "schematic_color": "rgba(0, 0, 0, 0.000)", "track_width": 0.2, "via_diameter": 0.6,
                         "via_drill": 0.3, "wire_width": 6}],
            "meta": {"version": 4},
            "net_colors": None, "netclass_assignments": None, "netclass_patterns": []},
        "pcbnew": {"last_paths": {"gencad": "", "idf": "", "netlist": "", "plot": "", "pos_files": "", "specctra_dsn": "",
                                  "step": "", "svg": "", "vrml": ""}, "page_layout_descr_file": ""},
        "schematic": {
            "annotate_start_num": 0,
            "bom_export_filename": "${PROJECTNAME}.csv",
            "bom_fmt_presets": [],
            "bom_fmt_settings": {"field_delimiter": ",", "keep_line_breaks": False, "keep_tabs": False, "name": "CSV",
                                 "ref_delimiter": ",", "ref_range_delimiter": "", "string_delimiter": "\""},
            "bom_presets": [],
            "bom_settings": {"exclude_dnp": False, "fields_ordered": [
                {"group_by": False, "label": "Reference", "name": "Reference", "show": True},
                {"group_by": True, "label": "Value", "name": "Value", "show": True},
                {"group_by": False, "label": "Description", "name": "Description", "show": True},
                {"group_by": False, "label": "Qty", "name": "${QUANTITY}", "show": True}],
                "filter_string": "", "group_symbols": True, "include_excluded_from_bom": False, "name": "",
                "sort_asc": True, "sort_field": "Reference"},
            "connection_grid_size": 50.0,
            "drawing": {"dashed_lines_dash_length_ratio": 12.0, "dashed_lines_gap_length_ratio": 3.0,
                        "default_bus_thickness": 12.0, "default_junction_size": 40.0, "default_line_thickness": 6.0,
                        "default_text_size": 50.0, "default_wire_thickness": 6.0, "field_names": [],
                        "intersheets_ref_own_page": False, "intersheets_ref_prefix": "", "intersheets_ref_short": False,
                        "intersheets_ref_show": False, "intersheets_ref_suffix": "", "junction_size_choice": 3,
                        "label_size_ratio": 0.375, "operating_point_overlay_i_precision": 3,
                        "operating_point_overlay_i_range": "~A", "operating_point_overlay_v_precision": 3,
                        "operating_point_overlay_v_range": "~V", "overbar_offset_ratio": 1.23, "pin_symbol_size": 25.0,
                        "text_offset_ratio": 0.15},
            "legacy_lib_dir": "", "legacy_lib_list": [],
            "meta": {"version": 1},
            "net_format_name": "Pcbnew",
            "page_layout_descr_file": f"{PROJECT}.kicad_wks", "plot_directory": "salida/", "space_save_all_events": True,
            "spice_current_sheet_as_root": False, "spice_external_command": "spice \"%I\"",
            "spice_model_current_sheet_as_root": True, "spice_save_all_currents": False,
            "spice_save_all_dissipations": False, "spice_save_all_voltages": False,
            "subpart_first_id": 65, "subpart_id_separator": 0},
        "sheets": [[UUID_ROOT, "Raíz"], [UUID_SHEET["DI"], "Pata DI (delantera izq.)"],
                   [UUID_SHEET["DD"], "Pata DD (delantera der.)"], [UUID_SHEET["TI"], "Pata TI (trasera izq.)"],
                   [UUID_SHEET["TD"], "Pata TD (trasera der.)"], [UUID_SHEET["COMP"], "Cómputo"]],
        "text_variables": {},
    }
    return json.dumps(pro, indent=2, ensure_ascii=False) + "\n"


def sym_lib_table_text() -> str:
    # Device y power con la variable de KiCad 10 (portátil entre máquinas; la tabla global de esta
    # instalación apunta a una ruta inexistente, por eso se declaran también en la tabla del proyecto)
    return ("(sym_lib_table\n"
            "  (version 7)\n"
            f'  (lib (name "{PROJECT}")(type "KiCad")(uri "${{KIPRJMOD}}/{PROJECT}.kicad_sym")(options "")(descr "Símbolos propios del cuadrúpedo"))\n'
            '  (lib (name "Device")(type "KiCad")(uri "${KICAD10_SYMBOL_DIR}/Device.kicad_sym")(options "")(descr "KiCad oficial"))\n'
            '  (lib (name "power")(type "KiCad")(uri "${KICAD10_SYMBOL_DIR}/power.kicad_sym")(options "")(descr "KiCad oficial"))\n'
            ")\n")


def worksheet_text() -> str:
    """Plantilla de página por defecto de KiCad con las etiquetas del bloque de título en español."""
    wks = (SYMDIR.parent / "template" / "pagelayout_default.kicad_wks").read_text(encoding="utf-8")
    for a, b in (('"Date: %D"', '"Fecha: %D"'), ('"Size: %Z"', '"Tamaño: %Z"'), ('"Id: %S/%N"', '"Página: %S/%N"'),
                 ('"Title: %T"', '"Título: %T"'), ('"File: %F"', '"Archivo: %F"'), ('"Sheet: %P"', '"Hoja: %P"')):
        if a not in wks:
            raise SystemExit(f"pagelayout_default.kicad_wks: no se encontró {a}")
        wks = wks.replace(a, b)
    return wks


README = """# Sistema eléctrico del cuadrúpedo — proyecto KiCad 10

Esquema de **cableado de sistema** (sin PCB) del robot cuadrúpedo de Robótica Avanzada (UTEC):
batería LiPo 3S, nodo de potencia, cuatro hubs de pata con tres servos Feetech ST-3215-C018 cada uno,
y el bloque de cómputo (Raspberry Pi 5, ESP32-S3 y dos adaptadores de bus Waveshare).

## Regenerar

```
python gen_kicad.py              # genera todo y ejecuta ERC, PDF y netlist con kicad-cli
python gen_kicad.py --no-verify  # solo genera los ficheros
```

`gen_kicad.py` es la fuente de verdad: escribe los `.kicad_sch`, la librería `cuadrupedo.kicad_sym`,
`sym-lib-table`, `cuadrupedo.kicad_pro`, la plantilla de página `cuadrupedo.kicad_wks` y, en `salida/`, `erc.rpt`, `cuadrupedo.pdf`, `netlist.xml`
y una imagen PNG por página (`pag_N.png`, requiere PyMuPDF). Los UUID se derivan con `uuid5`
de nombres fijos, así que regenerar no cambia nada. Requiere Python 3.12 (solo biblioteca estándar)
y KiCad 10.0 en `D:\\Program Files (x86)\\KiCad\\10.0` (`kicad-cli`, librerías `Device`/`power` y la
plantilla de página por defecto, de las que el generador copia lo que necesita).

## Hojas

| Página | Fichero | Contenido |
|---|---|---|
| 1 | `cuadrupedo.kicad_sch` | Raíz: batería BT1 + alarma de celdas A1, XT60 J1 en serie (símbolo de pareja acoplada de 4 pines: BT1 entra por J1.1/J1.2 a la izquierda y `VBAT_RAW`/GND salen de J1.3/J1.4 a la derecha), fusible principal F1 (MINI 30 A), nodo P+/P− (troncos gruesos con derivación a cada rama), C1 1000 µF, D1 SMBJ15A (TVS unidireccional, cátodo a +BATT), PWR_FLAG en +BATT y en GND (tronco P−), cuatro hojas de pata y la hoja de cómputo. |
| 2–5 | `pata.kicad_sch` (×4) | Hub de una pata: fusible MINI 10 A, 1000 µF, tres conectores (headers) Molex 5267 y tres servos (abducción, cadera, rodilla). Instancias DI, DD, TI, TD. |
| 6 | `computo.kicad_sch` | Rama lógica: fusible MINI 5 A, 1000 µF, Matek BEC12S-PRO → +5V2, Pi 5, ESP32-S3, adaptadores A2 (bus DEL) y A3 (bus TRAS). Primera versión sin divisor de batería (VBAT_SENSE) ni PTC F3 hacia los adaptadores (2026-10-22). |

Todos los electrolíticos (C1, C2, C3, C10–C40) son del lote comprado «1000 µF / 25 V baja ESR» (7 de 10 unidades).

Redes principales: `+BATT` (tras F1), `VBAT_RAW` (tras el XT60), `VPATA` (tras el fusible de cada hub),
`VLOG` (12 V lógica), `+5V2`, `USB_VBUS`/`USB_DP`/`USB_DM` (Pi → ESP32), `UART1_TX/RX` (ESP32 ↔ A2),
`UART2_TX/RX` (ESP32 ↔ A3), `BUS_DEL` (DI + DD + A2.DATA_A), `BUS_TRAS` (TI + TD + A3.DATA_A).

Referencias por instancia de pata k (DI=1, DD=2, TI=3, TD=4): `F{k}0`, `C{k}0`, `J{k}1..J{k}3`, `M{k}1..M{k}3`.

## Símbolos

Oficiales de KiCad (`Device`, `power`) copiados en la caché `lib_symbols` de cada hoja; propios en
`cuadrupedo.kicad_sym` (LiPo_3S, XT60, Alarma_BX100, Molex_5267_3P, ST3215, Matek_BEC12S-PRO,
RaspberryPi5, ESP32-S3-DevKitC-1, Waveshare_BusServoAdapterA y el símbolo de potencia +5V2).
Pines de 2,54 mm de paso y longitud, salvo en el lado con `no_connect` (Matek, Pi 5 y ESP32 a la izquierda,
adaptador Waveshare a la derecha), donde miden 5,08 mm para que la cruz no tape el número de pin; el conector
Molex y el servo ST3215 tienen sus tres filas a 5,08 mm para que las etiquetas DATA/VPATA no se peguen al hilo vecino,
y los pines `+`/`−` del XT60 y de la batería también van a 5,08 mm para que sus hilos no parezcan unidos.
El XT60 se dibuja como la pareja macho/hembra acoplada con 4 pines (1 `+` / 2 `−` lado batería, 3 `+` / 4 `−`
lado robot) para que quede en serie entre BT1 y F1; las redes BT1.+↔J1.1 y BT1.−↔J1.2 son de dos nodos.
Son desviaciones deliberadas y solo gráficas: todos los extremos caen en la rejilla de 1,27 mm.
`sym-lib-table` apunta a la librería del proyecto y, además, a `Device` y `power` mediante la variable
`${KICAD10_SYMBOL_DIR}` (portátil), porque la tabla global de esta instalación de KiCad apunta a una ruta inexistente.
El símbolo D1 es `Device:D_Zener`, la representación habitual en KiCad de un TVS unidireccional
(`Device:D_TVS` es bidireccional y correspondería a un SMBJ15CA).

`cuadrupedo.kicad_wks` es la plantilla de página por defecto de KiCad 10 con las etiquetas del bloque de
título traducidas (Título, Hoja, Archivo, Tamaño, Fecha, Página); la referencia el `.kicad_pro`.

## ERC

%ERC%
"""


# --------------------------------------------------------------------------- verificación
def run(cmd: list[str]) -> tuple[int, str]:
    print("$", " ".join(cmd))
    r = subprocess.run(cmd, cwd=str(OUT), capture_output=True, text=True, encoding="utf-8", errors="replace")
    out = (r.stdout or "") + (r.stderr or "")
    print(out.strip())
    return r.returncode, out


def verify() -> dict:
    res = {}
    rc, out = run([KICAD_CLI, "sch", "erc", "--output", r"salida\erc.rpt", "--format", "report", "--severity-all",
                   "cuadrupedo.kicad_sch"])
    res["erc_rc"] = rc
    rpt = (SALIDA / "erc.rpt").read_text(encoding="utf-8", errors="replace") if (SALIDA / "erc.rpt").exists() else ""
    m = re.search(r"\*\* ERC messages: (\d+)\s+Errors (\d+)\s+Warnings (\d+)", rpt)
    res["erc_errors"], res["erc_warnings"] = (int(m.group(2)), int(m.group(3))) if m else (-1, -1)
    rc, _ = run([KICAD_CLI, "sch", "export", "pdf", "--output", r"salida\cuadrupedo.pdf", "cuadrupedo.kicad_sch"])
    res["pdf_rc"] = rc
    rc, _ = run([KICAD_CLI, "sch", "export", "netlist", "--format", "kicadxml", "--output", r"salida\netlist.xml",
                 "cuadrupedo.kicad_sch"])
    res["netlist_rc"] = rc
    res["png"] = pdf_to_png()
    res["netlist_checks"] = check_netlist()
    return res


def pdf_to_png() -> list[str]:
    try:
        import fitz  # PyMuPDF
    except ImportError:
        print("PyMuPDF no disponible: se omite la conversión PDF → PNG")
        return []
    pdf = SALIDA / "cuadrupedo.pdf"
    if not pdf.exists():
        return []
    doc = fitz.open(str(pdf))
    files = []
    for i, page in enumerate(doc, 1):
        pix = page.get_pixmap(dpi=110)
        f = SALIDA / f"pag_{i}.png"
        pix.save(str(f))
        files.append(str(f))
    return files


def check_netlist() -> list[str]:
    """Comprobaciones de la especificación sobre salida/netlist.xml."""
    path = SALIDA / "netlist.xml"
    if not path.exists():
        return ["FALLO: no existe netlist.xml"]
    root = ET.parse(path).getroot()
    nets: dict[str, set[tuple[str, str]]] = {}
    for net in root.iter("net"):
        name = net.get("name")
        nodes = set()
        for nd in net.findall("node"):
            nodes.add((nd.get("ref"), nd.get("pin")))
        nets[name] = nodes
    # nombre de pin -> número por símbolo
    pinname = {}
    for lp in root.iter("libpart"):
        key = (lp.get("lib"), lp.get("part"))
        for p in lp.iter("pin"):
            pinname[(key, p.get("name"))] = p.get("num")
    comp_lib = {}
    for c in root.iter("comp"):
        ls = c.find("libsource")
        comp_lib[c.get("ref")] = (ls.get("lib"), ls.get("part"))

    def node(ref, pname):
        return (ref, pinname[(comp_lib[ref], pname)])

    def net_of(ref, pname):
        n = node(ref, pname)
        for name, nodes in nets.items():
            if n in nodes:
                return name
        return None

    out = []

    def chk(cond, msg):
        out.append(("OK  " if cond else "FALLO ") + msg)
        return cond

    batt = nets.get("+BATT", set())
    gnd = nets.get("GND", set())
    # a nivel de pin: detecta también un C1 o un D1 girados (C1.1 = +, D1.K = cátodo)
    need = {("F1", "2"), ("C1", "1"), node("D1", "K"), ("F10", "1"), ("F20", "1"), ("F30", "1"), ("F40", "1"), ("F2", "1")}
    chk(need <= batt, f"+BATT contiene F1.2, C1.1(+), D1.K (cátodo), F10..F40.1, F2.1 (faltan: {sorted(need - batt)})")
    need_g = {("C1", "2"), node("D1", "A")}
    chk(need_g <= gnd, f"GND contiene C1.2(−) y D1.A (ánodo) (faltan: {sorted(need_g - gnd)})")
    # XT60 en serie: BT1.+ → J1.1 | J1.3 → VBAT_RAW → F1.1 ; BT1.− → J1.2 | J1.4 → GND
    vraw = nets.get("VBAT_RAW", nets.get("/VBAT_RAW", set()))
    chk(vraw == {("J1", "3"), ("F1", "1")}, f"VBAT_RAW = J1.3 (lado robot) + F1.1 (nodos: {sorted(vraw)})")
    chk(("J1", "4") in gnd and not ({("J1", "1"), ("J1", "2"), ("BT1", "1"), ("BT1", "2")} & (gnd | vraw)),
        "J1.4 en GND; BT1.+/− solo llegan a J1.1/J1.2 (ningún ramal entre BT1 y el XT60)")
    n_pos = [nodes for nodes in nets.values() if ("BT1", "1") in nodes]
    n_neg = [nodes for nodes in nets.values() if ("BT1", "2") in nodes]
    chk(n_pos == [{("BT1", "1"), ("J1", "1")}] and n_neg == [{("BT1", "2"), ("J1", "2")}],
        f"BT1.1 ↔ J1.1 y BT1.2 ↔ J1.2 como redes de dos nodos ({n_pos}, {n_neg})")
    vlog = [nodes for n, nodes in nets.items() if n == "VLOG" or n.endswith("/VLOG")]
    chk(bool(vlog) and ("F2", "2") in vlog[0] and ("C2", "1") in vlog[0] and ("U1", "1") in vlog[0],
        "VLOG = F2.2 + C2.1 + entrada del BEC (U1.1), es decir, después de F2")
    chk(not any(n.endswith("VBAT_SENSE") for n in nets) and not any(r in {c[0] for v in nets.values() for c in v} for r in ("R1", "R2", "C5")),
        "sin divisor de batería en la v1 (ni VBAT_SENSE, ni R1, R2 o C5)")
    for bus, ks, adap in (("BUS_DEL", (1, 2), "A2"), ("BUS_TRAS", (3, 4), "A3")):
        name = [n for n in nets if n.endswith(bus) or n == bus]
        nodes = nets.get(name[0], set()) if name else set()
        servos = {node(f"M{k}{i}", "DATA") for k in ks for i in (1, 2, 3)}
        heads = {node(f"J{k}{i}", "DATA") for k in ks for i in (1, 2, 3)}
        ok = servos <= nodes and heads <= nodes and node(adap, "DATA_A") in nodes
        chk(ok, f"{bus} ({name[0] if name else '?'}) = 6 DATA de servos {ks} + 6 headers + {adap}.DATA_A ({len(nodes)} nodos)")
    gref = {r for r, _ in gnd}
    exp = {"J1", "C1", "D1", "U1", "U2", "U3", "A2", "A3"} | {f"M{k}{i}" for k in (1, 2, 3, 4) for i in (1, 2, 3)} \
        | {f"J{k}{i}" for k in (1, 2, 3, 4) for i in (1, 2, 3)} | {f"C{k}0" for k in (1, 2, 3, 4)}
    chk(exp <= gref, f"GND une batería, nodo, hubs, servos, Pi, ESP32 y adaptadores (faltan: {sorted(exp - gref)})")
    for net, a, b in (("UART1_TX", ("U3", "GPIO15"), ("A2", "TXD")), ("UART1_RX", ("U3", "GPIO21"), ("A2", "RXD")),
                      ("UART2_TX", ("U3", "GPIO17"), ("A3", "TXD")), ("UART2_RX", ("U3", "GPIO18"), ("A3", "RXD"))):
        name = [n for n in nets if n.endswith("/" + net) or n == net]
        nodes = nets.get(name[0], set()) if name else set()
        chk(nodes == {node(*a), node(*b)}, f"{net} = {a[0]}.{a[1]} + {b[0]}.{b[1]} (nodos: {sorted(nodes)})")
    bad = []
    for k in (1, 2, 3, 4):
        for i in (1, 2, 3):
            n = net_of(f"M{k}{i}", "VCC")
            refs = {r for r, _ in nets.get(n, set())}
            if refs & {"A2", "A3"}:
                bad.append(f"M{k}{i}")
    chk(not bad, f"ningún pin VCC de servo conectado a un adaptador (violan: {bad})")
    return out


# --------------------------------------------------------------------------- main
def main():
    OUT.mkdir(parents=True, exist_ok=True)
    SALIDA.mkdir(exist_ok=True)
    (OUT / f"{PROJECT}.kicad_sym").write_text(lib_file_text(), encoding="utf-8")
    (OUT / "sym-lib-table").write_text(sym_lib_table_text(), encoding="utf-8")
    (OUT / f"{PROJECT}.kicad_wks").write_text(worksheet_text(), encoding="utf-8")
    (OUT / f"{PROJECT}.kicad_pro").write_text(kicad_pro_text(), encoding="utf-8")
    root, pata, comp = build_root(), build_pata(), build_computo()
    (OUT / "cuadrupedo.kicad_sch").write_text(root.render(root=True), encoding="utf-8")
    (OUT / "pata.kicad_sch").write_text(pata.render(), encoding="utf-8")
    (OUT / "computo.kicad_sch").write_text(comp.render(), encoding="utf-8")
    print("ficheros generados en", OUT)
    erc_line = "ERC no ejecutado en esta regeneración (`--no-verify`); ver `salida/erc.rpt`."
    res = None
    if "--no-verify" not in sys.argv:
        res = verify()
        print("\n".join(res["netlist_checks"]))
        erc_line = f"Último ERC (`salida/erc.rpt`): {res['erc_errors']} errores, {res['erc_warnings']} avisos."
    (OUT / "README.md").write_text(README.replace("%ERC%", erc_line + "\n\n" + ERC_NOTES), encoding="utf-8")
    if res:
        print(json.dumps({k: v for k, v in res.items() if k != "netlist_checks"}, ensure_ascii=False))
        ok = res["erc_errors"] == 0 and all(l.startswith("OK") for l in res["netlist_checks"]) \
            and res["pdf_rc"] == 0 and res["netlist_rc"] == 0
        print("RESULTADO:", "OK" if ok else "CON FALLOS")


ERC_NOTES = """Decisiones tomadas para que ERC quede en 0 errores (la matriz de conflictos de pines de KiCad
considera error dos pines `power_out` en la misma red y `output`↔`output`):

- **PWR_FLAG** solo donde no hay un pin `power_out` real en la red: en `+BATT` (aislada de la batería por F1),
  en `GND` (el XT60 J1, de pines pasivos, la separa del pin `-` `power_out` de BT1; flag en el tronco P−),
  en `VPATA` de cada pata (aislada por F10..F40) y en `VLOG` (aislada por F2). No se pone en `+5V2`
  (la impulsa `OUT+` del Matek): con el flag KiCad marcaría «Power output y Power output conectados».
- `Matek_BEC12S-PRO.OUT-` es `passive` (no `power_out`): en GND ya está el PWR_FLAG del tronco P−.
- Los pines TXD/RXD del adaptador llevan el nombre del pin del MCU al que se conectan (TX-TX, RX-RX);
  eléctricamente TXD es entrada del adaptador (al SN74LVC1G126) y RXD salida (del SN74LVC1G125), y así están
  tipados. Los GPIO del ESP32 conservan `output` (TX: GPIO17, GPIO15) e `input` (RX: GPIO18, GPIO21), de modo que
  cada red UART es `output`↔`input` y ERC detecta un cruce TX/RX (comprobado en una copia con A2 cruzado:
  2 errores, «Output y Output conectados» en UART1_TX e «Input pin not driven» en UART1_RX).
- Los pines sin uso (`EN`, `GPIO_5V`, `3V3`, `VCC_A`, puerto B del adaptador) llevan `no_connect`.
- D1 (SMBJ15A, TVS unidireccional) usa `Device:D_Zener`: cátodo (K, pin 1) a `+BATT` y ánodo (A, pin 2) a `GND`;
  el generador lo comprueba en el netlist.

Avisos ERC: ninguno. Si al abrir el proyecto en el editor aparece «biblioteca no encontrada» para `Device`
o `power`, comprobar que la variable `${KICAD10_SYMBOL_DIR}` (usada en `sym-lib-table`) apunta a las
librerías de la instalación de KiCad 10 (Preferencias → Configurar rutas).
"""

if __name__ == "__main__":
    main()
