# Perfiles de Creality Print 6.2 para las piezas de la pata (PETG-CF Flashforge, Ender-3 V3 Plus 0.4)

Creados el 2026-10-28 y calibrados el mismo día con el menú Calibración de Creality Print (temperatura, flujo y
pressure advance). Son perfiles de usuario que heredan de los de sistema de Creality Print: solo guardan lo que
cambia.

La copia del filamento es el archivo tal como lo guardó Creality Print. Al guardar, quita las claves que
coinciden con el padre (3 capas sin ventilador, 90 % en voladizos, rango hasta 260 °C...) y escribe los valores
como listas. Esos valores siguen en vigor: los hereda.

| Archivo | Tipo | Hereda de |
|---|---|---|
| `filament/PETG-CF Flashforge - Pata RA.json` | Filamento | `Generic PETG-CF @Creality Ender-3 V3 Plus 0.4 nozzle` |
| `process/0.16mm Pata RA PETG-CF.json` | Proceso | `0.20mm Standard @Creality Ender-3 V3 Plus 0.4 nozzle` |

**Instalar:** copiar cada `.json` y su `.info` en
`%APPDATA%\Creality\Creality Print\6.0\user\default\filament\` y `...\process\`, y reiniciar Creality Print.
En el PC del autor ya están instalados.

## Filamento

**Ficha de Flashforge** ([página del producto](https://www.flashforge.com/products/flashforge-petg-cf)):

| Parámetro | Valor |
|---|---|
| Boquilla | 200–240 °C (su página empresarial dice 220–270 °C) |
| Cama | 60–80 °C |
| Velocidad | 40–250 mm/s |
| Ventilador | 50–100 % |
| Retracción | 1–2 mm a 30–50 mm/s |
| Secado | 70 °C durante 5 h |
| Almacenaje | ≤ 20 % HR |
| Boquilla recomendada | ⌀0,4 |

| Parámetro | Valor | Por qué |
|---|---|---|
| Boquilla | 245 °C; 250 °C en la primera capa (heredado del perfil de Creality) | Torre de temperatura de 230 a 255 °C (28-10): al subir la temperatura los voladizos caen menos, pero salen más hilos. 245 °C es el compromiso. Pasa los 240 °C de la ficha principal, pero está dentro del rango de la página empresarial (220–270 °C) |
| Cama | 75 °C. Primera capa: 75 °C en PEI texturizada y lisa, 80 °C en la placa fría | Dentro de 60–80 °C. La texturizada heredaba 80 °C en la primera capa; en el perfil guardado el 28-10 quedó en 75 °C. Sobre PEI liso, usar pegamento en barra como **separador**: el PETG se pega tanto que arranca trozos de la placa |
| Flujo | 0,938 | Calibración de flujo (28-10): paso 1 → +5 % (0,95 × 1,05 = 0,9975); paso 2 → −6 % (0,9975 × 0,94 = 0,938) |
| Volumen máximo | 8 mm³/s | Margen sobre lo que piden las velocidades del proceso (≤ 5,8 mm³/s) |
| Ventilador | 30–50 %, 90 % en voladizos, apagado en las 3 primeras capas | Menos aire que la ficha para mejorar la adhesión entre capas: son piezas estructurales |
| Tiempo mínimo de capa | 12 s | Las piezas chicas (bielas, manivela) se enfrían entre capas |
| Retracción | 1 mm a 35 mm/s, z-hop de 0,4 mm | Extrusor directo; mínimo de la ficha |
| Pressure advance | 0,06, activado | Patrón PA (28-10; «Modelo PA», extrusor directo, de 0 a 0,08 cada 0,005). De 0 a 0,035 queda un grumo en la esquina; de 0,055 a 0,065 la esquina sale limpia y del mismo ancho que las patas; se tomó el centro. Desde 0,07 la muesca interior se mete hacia la punta |

## Proceso

| Grupo | Valores |
|---|---|
| Capas | 0,16 mm; primera capa de 0,24 mm |
| Anchos | 0,45 mm; pared exterior y superficie superior de 0,42 mm; primera capa de 0,5 mm |
| Paredes | **5** (regla del proyecto: 5–6 perímetros en piezas con servos e insertos). Subir a 6 en las que abrazan servos |
| Cubiertas | 6 capas arriba (≥ 1 mm) y 5 abajo (≥ 0,8 mm) |
| Relleno | **40 % giroide**. Para bielas, manivela y piezas pequeñas muy cargadas: modificador al 100 % |
| Velocidades (mm/s) | Pared exterior 40, interior 60; relleno 80; sólido interno 60; superior 40; huecos 30; primera capa 25 (relleno 35); puentes 25; desplazamiento 300 |
| Aceleraciones (mm/s²) | 3000 por defecto; pared exterior y superior 1500; primera capa 500; desplazamiento 5000 |
| Otros | Costuras escalonadas en las paredes interiores; evitar cruzar paredes; frenar en perímetros curvados; compensación de pata de elefante de 0,15 mm; flujo de puentes 0,9; soportes (si se activan) a 0,24 mm en Z y 0,5 mm en XY |

## Antes de imprimir las piezas de verdad

1. **Secar el filamento** a 70 °C durante 5 h (ficha de Flashforge) y guardarlo con desecante.
2. **Boquilla:** el PETG-CF es abrasivo. Creality da la V3 Plus como compatible con PETG-CF (boquilla
   tri-metal integrada), pero el perfil de máquina de Creality Print dice «brass». Revisar el desgaste de la
   punta cada kilo y tener una de repuesto.
3. **Calibraciones de Creality Print (menú Calibración): hechas el 28-10.** Los resultados están en la tabla
   del filamento. Trampas de Creality Print 6.2:
   - **Dónde van los resultados:** la proporción de caudal y la PA están en el perfil de **filamento**
     (pestaña Filamento → Información básica), no en el de proceso.
   - **Flujo, paso 2:** antes de imprimir, un diálogo pide el bloque elegido en el paso 1. Se eligió 0 porque
     el +5 ya estaba guardado en el perfil. No se comprobó si Creality Print lo habría sumado dos veces. El paso
     2 solo baja: del bloque elegido hasta −9 %.
   - **Patrón PA:** en la bandeja solo aparece un bloque; el patrón se genera al laminar. Los chevrones
     apuntan a +X y la PA crece con X: el de más adentro es el valor inicial y el que toca el marco, el final.
     Mientras el proyecto está abierto, el G-code laminado queda en
     `%TEMP%\crealityprint_model\<fecha>\<proyecto>\Metadata\.*.gcode`, con un `SET_PRESSURE_ADVANCE` por
     chevrón. Al cerrar el proyecto se borra.
   - **Las calibraciones cambian el perfil de proceso en memoria:** la de PA laminó con capas de 0,2 mm y el
     perímetro exterior a 98 mm/s. Al terminar, abrir un proyecto nuevo y restaurar el proceso con ↺, sin guardar.
   - **Actualizaciones de perfiles:** antes de aceptar una, revisar qué cambia. Los perfiles de usuario solo
     guardan diferencias y heredan el resto (por ejemplo, los 250 °C de la primera capa).
4. **Volver a imprimir la probeta de ajuste de los 684ZZ y de los insertos** (`../prueba_rodamientos.stl`) con
   el perfil calibrado. El PETG-CF encoge distinto que el PETG, y el ajuste a presión elegido con la probeta
   anterior puede cambiar. Si cambia, actualizar `ajuste_asiento` en `mecanica/mecanismo_d.json` y regenerar
   las piezas.

   **Impresa el 28-10:** en la placa, el 684ZZ entra bien en el asiento de ⌀9,15. En la tira de ojos no entra
   en el de 9,2, aunque el G-code de los dos agujeros es igual. La tira tiene celdas cuadradas y no representa
   los ojos redondos de las bielas: falta `../prueba_ojos.stl` (el porqué está en `../generar_prueba_ojos.py`).

## Orientación de las piezas

- **Agujeros de rodamientos y de tornillos de hombro con el eje vertical (Z):** salen redondos y a medida.
- **Placas del muslo, bielas y manivela tumbadas:** las cargas van en el plano de las capas. Una pieza
  impresa de pie se parte entre capas.
- **Ninguna carga de tracción o flexión importante debe abrir las capas.**
