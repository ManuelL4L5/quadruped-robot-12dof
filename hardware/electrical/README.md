# Sistema eléctrico del cuadrúpedo — proyecto KiCad 10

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
y KiCad 10.0 en `D:\Program Files (x86)\KiCad\10.0` (`kicad-cli`, librerías `Device`/`power` y la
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

Último ERC (`salida/erc.rpt`): 0 errores, 0 avisos.

Decisiones tomadas para que ERC quede en 0 errores (la matriz de conflictos de pines de KiCad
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

