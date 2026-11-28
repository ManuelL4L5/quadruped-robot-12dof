# Soporte del Matek BEC12S-PRO (propuesta para la cubierta v6)

Diseño elegido el 2026-10-22 entre 5 conceptos evaluados por 3 jueces: espacio e integración, robustez y térmica, fabricación. Es un híbrido sobre el concepto «postes en los extremos». Todas las cotas están en mm y en el marco del despiece v5 (x a lo largo del robot, y lateral, z vertical). La cara superior de la cubierta está en z = 15,5.

El mapa de componentes sale de la foto oficial de Matek (±0,3 mm). **Mide tu placa e imprime la probeta antes que la cubierta.**

## Ranking

| Concepto | Media | Por qué |
|---|---|---|
| Postes en los extremos (clic lejano + escuadra) | 7,7 | El único que sujeta el BEC en x, y y z sin la tapa y sin consumibles. **Base del diseño final** |
| Canaleta abierta (U + L + dedo + pisadores en la tapa) | 7,3 | El más compacto, pero sin la tapa no sujeta nada en z y traquetea |
| Atrapado por la tapa | 6,8 | Buena idea contra la vibración (espuma), pero sin la tapa queda suelto |
| Cuna con V en los cantos y dedo de clic | 6,6 | Supone la orientación contraria a la real; su nariz es un voladizo de 1,1 mm |
| VHB y brida | 4,9 | El que más ocupa; se gasta en cada desmontaje, pierde agarre con el calor y pisa componentes |

## Principio

- **Montaje:** el BEC entra de canto, en vertical desde arriba, con los componentes hacia dentro (+y) y el lado de los agujeros hacia F2. Solo se toca por sus cantos y por la franja del logo.
- **Extremo de los puentes 12V/8V:** entra en un poste en U impreso con la cubierta. El poste flexa 0,6–0,8 mm y cierra con un diente sobre la esquina superior (clic).
- **Extremo de los agujeros:** apoya en un tope bajo con labio trasero, por debajo de IN. Las 4 almohadillas quedan libres por las dos caras.
- **Abajo:** un dedo en la zona del logo frena la cara de componentes.
- **Con la tapa puesta:** un pisador con espuma bloquea la subida y evita el golpeteo.
- **Ocupa** 233 mm² en planta, frente a los 262,5 del BEC y el nervio del v5. Sin tornillos, sin VHB y sin bridas.

## Piezas (cubierta, impresas boca arriba y sin soportes)

| Pieza | Cotas | Posición |
|---|---|---|
| Nervio del v5 | **se elimina** | era x 25–60, y −51,5/−49,5, z 15,5–25 |
| Poste lejano · fondo | 2,0 × 5,0 × 25,4 | x 60,1–62,1; y −57,3/−52,3; z 15,5–40,9 |
| Poste lejano · pared trasera | 1,6 × 1,2 × 25,4 | x 58,5–60,1; y −57,3/−56,1; z 15,5–40,9 |
| Poste lejano · pared delantera (solo tope de vuelco) | 1,6 × 1,2 × 21,5 | x 58,5–60,1; y −53,5/−52,3; z 15,5–37,0 |
| Diente de clic (voladizo de 0,8, chaflán de entrada de 0,8 × 45°) | 0,8 × 1,6 × 1,2 | x 59,3–60,1; y −56,1/−54,5; z 39,7–40,9 |
| Tope cercano (chaflán de 1,0 × 45° arriba en +x) | 2,3 × 3,2 × 6,0 | x 22,6–24,9; y −57,3/−54,1; z 15,5–21,5 |
| Labio trasero (chaflán de 0,4) | 3,1 × 1,2 × 6,0 | x 24,9–28,0; y −57,3/−56,1; z 15,5–21,5 |
| Dedo del logo (chaflán de 0,4) | 3,8 × 1,5 × 5,5 | x 35,8–39,6; y −54,1/−52,6; z 15,5–21,0 |

Radios de raíz:
- 1,0 en las caras −x de las paredes del poste;
- 0,5 en la cara +x del fondo;
- **ninguno** dentro del canal, donde apoya la esquina del PCB.

## Tapa

- **Pisador:** 1,6 × 3,2 × 10,3, pegado a la falda, en x 36,2–37,8, y −57,5/−54,3, z 40,2–50,5.
- **Espuma bajo el pisador:** de celda cerrada **no conductora** (nunca la negra antiestática), de 1 mm, pegada con silicona neutra.
- **Ranuras sobre el BEC:** se recomienda ensancharlas a y −56/−49,5, para que caigan sobre la cara de componentes.

## Posición del BEC

- **Caja:** x 25–60, y −55,9/−49,9, z 15,5–39,5.
- **PCB:** en y −55,9/−54,3.
- **Agujeros:** en x 26,55; OUT en z 37,6, G en 33,7, G en 29,9 e IN en 26,1.

## Parámetros para Fusion

| Parámetro | Valor | Qué fija | Ajustar si |
|---|---|---|---|
| X0 | 25 | canto de los agujeros (cara del tope en X0 − J_X) | quieres correr el BEC en x |
| L_BEC | 35 | largo del PCB; el fondo queda en X0 + L_BEC + J_X | tu calibre da otra cifra |
| H_BEC | 24 | alto del PCB; cara inferior del diente en 15,5 + H_BEC + J_DIENTE | mide otra cosa (alguna tienda dice 25) |
| T_PCB | 1,6 | grosor del PCB y ancho del canal | mide 1,2 o 1,0 |
| E_COMP | 4,4 | alto de los componentes (solo la envolvente) | el grosor total no es 6,0 |
| G_FALDA | 0,2 | holgura a la falda | la falda roza al cerrar (0,3–0,4) |
| E_PARED | 1,2 | paredes del poste y labio | — |
| J_Y | 0,2 | holgura en y por cara | va duro (0,25) o traquetea (0,15) |
| J_RES | 0,8 | hueco para las resistencias de la esquina lejana | mides sus alturas (altura + 0,3) |
| J_X | 0,1 | holgura en x por extremo | traquetea (0–0,05) o no entra (0,15) |
| E_FONDO | 2,0 | rigidez del clic | clic blando (2,5) |
| SOLAPE | 1,6 | cuánto abrazan las paredes del poste | máx. 2,5 |
| Z_PDEL | 37,0 | alto de la pared delantera (debajo del LED) | el LED está en otra altura |
| DIENTE | 0,8 | vuelo del diente | se suelta (1,0) o cuesta (0,7) |
| E_DIENTE | 1,2 | grosor del diente | se rompe (1,5) |
| J_DIENTE | 0,2 | holgura del diente sobre el canto | no hace clic (0,3) |
| CH_TOPE | 1,0 | chaflán del tope (hace el clic) | ≥ DIENTE + J_X + 0,1 |
| H_ESC | 6,0 | alto del tope y del labio | ≤ z_IN − 3 − 15,5 |
| DEDO_X0 / DEDO_L | 35,8 / 3,8 | zona libre del logo | el diodo acaba en otro sitio |
| LADO | +1 | variante espejo (−1) | con los agujeros hacia F2 y OUT arriba, tus componentes quedan hacia fuera |

## Qué medir con el calibre

1. **Orientación.** Con los componentes hacia ti y los agujeros a la izquierda, OUT tiene que quedar **abajo**. Si sale al revés, usa LADO = −1.
2. **Medidas del PCB.** Largo, alto y grosor, en el extremo libre.
3. **Zona del dedo.** Dónde acaba el diodo y dónde empiezan los componentes pequeños después del logo, en el canto opuesto a OUT.
4. **Esquina lejana.** Altura de las 3 resistencias y posición del LED.
5. **Cara de atrás.** Que sea plana donde tocan la pared trasera y el labio, y que las soldaduras salgan ≤ 1,0 mm.

## Montaje y servicio

1. Imprime una **probeta**: la franja x 20–64, y −58/−51, sobre una placa de 2,5 mm (20–30 min). Comprueba el clic y los roces, y ajusta J_X, J_Y, J_DIENTE y J_RES.
2. Suelda en la mesa la coleta en OUT y la G de arriba, y el par de entrada en IN y la G de abajo, con los hilos por la cara de componentes. Corta por detrás a ≤ 1,0 mm. Comprueba que los puentes 12V/8V siguen abiertos y que la salida da 5,x V.
3. Con la tapa quitada, baja el BEC en vertical dentro del canal. En los últimos 5 mm empuja el canto superior con una espátula de plástico, sin apoyar en los MLCC ni en el inductor, hasta oír el clic.
4. Pon una gota de silicona neutra como alivio de tirón sobre las soldaduras de OUT y G y el final de la funda de la coleta.
5. Pega la espuma del pisador y cierra la tapa.
6. Haz una prueba térmica con la Pi a plena carga. Si pasa de ~60 °C, abre ranuras de 2 × 18 en la falda (x 32–56, z 18–36).

**Para sacarlo:** quita la tapa, empuja la parte alta del poste ~0,8 mm hacia +x (no más de 1,0), sube el BEC 1 mm, suelta el poste y sigue subiendo.

## Pendiente en el despiece v6

- **Quitar** el nervio (L507), el BEC viejo (L535), F3 (L549) y R1 (L550).
- **Añadir** las piezas de esta hoja.
- **Redibujar los cables**, para que acaben en las almohadillas reales (x 26,55):
  - L699: (23,21; −47,63; 25,1) → (23,4; −49,8; 27,6) → (24,9; −52,2; 27,4) → (26,55; −53,7; 26,1);
  - L700: (20,67; −45,09; 25,1) → (21,3; −47,2; 30) → (22,8; −50,5; 31,4) → (24,9; −52,6; 30,4) → (26,55; −53,7; 29,9);
  - L701: (26,55; −51,9; 37,6) → (24,4; −51,7; 40,2) → (21,6; −52,4; 43,1) → (19,5; −53; 43,5) → el resto igual que en el v5.
- **Pasar** `verificacion/chequeo_choques.py`. Con la geometría del v5 y estos cambios, el análisis no encontró choques.
