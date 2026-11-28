# Ajustes de impresión (Creality Print 6 · Ender-3 V3 Plus · Hyper PLA)

## Problema: la cara que apoya sobre soportes sale fea

Diagnóstico del perfil `ultima_version_old` (2026-10-06):

| Parámetro | Tenía | Efecto |
|---|---|---|
| Espaciado de la interfaz superior | 0,5 mm | Techo del soporte ralo: la cara se cuelga entre línea y línea y salen los surcos |
| Distancia Z superior | 0,25 mm | Más de una capa de hueco (0,20 mm): la primera capa de la pieza casi no se apoya |
| Capas de interfaz superiores | 2 | Poca base para el techo |
| Velocidad de interfaz | 80 mm/s | Con 12 000 mm/s² de aceleración, el techo queda irregular |

Ventilador (100 %) y temperatura (220 °C) estaban bien.

## Perfiles nuevos

`crear_perfiles_soporte.py` crea dos perfiles en Creality Print. Son iguales a `ultima_version_old`
salvo por la interfaz:

- distancia Z 0,20 mm;
- 3 capas de interfaz;
- espaciado de 0,2 mm;
- patrón rectilíneo;
- velocidad de interfaz de 50 mm/s y de soporte de 100 mm/s.

| Perfil | Soportes |
|---|---|
| `soportes_limpios_arbol` | De árbol, como antes |
| `soportes_limpios_normal` | Normales: techo continuo, mejor para caras planas grandes |

Creality Print los muestra después de cerrarlo y volver a abrirlo.

## Pieza de prueba

`prueba_soportes.stl` (la genera `generar_prueba_soportes.py`) es una «L» de 45 × 25 × 15 mm: una
placa que vuela 33 mm con el patrón de agujeros del horn. Se imprime una vez con cada perfil y se
comparan la cara de abajo y los agujeros.

## Si todavía no queda bien

| Lo que ves | Qué cambiar |
|---|---|
| La cara sigue con surcos | Espaciado de la interfaz a 0,15 o 0 (macizo) |
| El soporte cuesta mucho sacarlo | Distancia Z a 0,24 mm |
| Hilos y gotitas | Calibraciones de Creality Print: temperatura y luego retracción |

Y lo más efectivo para caras funcionales: **orientar la pieza** para que esa cara vaya apoyada en la
cama o hacia arriba, nunca sobre soportes.

## Leer un G-code ya laminado

El G-code de Creality Print solo guarda el relleno global de la placa, no el valor propio de cada pieza.
`gcode/` tiene dos scripts para medirlo (`python -I <script> <gcode>`):

- `relleno_por_objeto.py`: filamento por tipo de línea y separación del giroide de cada pieza. Con el
  perfil de la pata, 60 % da 0,85–0,88 mm; 50 %, 1,06 mm, y 40 %, 1,31 mm.
- `regiones_solidas.py`: zonas de sólido interno por capa. Confirma el 100 % en piezas chicas, donde el
  laminador hace sólida toda zona de relleno de menos de 15 mm².

Lo que llevó cada pieza impresa está en la nota `RA-Proyecto-Registro-Impresion` de la bóveda.
