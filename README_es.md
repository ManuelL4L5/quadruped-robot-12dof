# Cuadrúpedo de 12 GDL — control por tareas priorizadas con realimentación de la IMU

*[English version](README.md)*

<p align="center"><img src="media/trot.gif" width="90%" alt="Trote: robot real, Gazebo y datos registrados"></p>

Cuadrúpedo de 12 grados de libertad diseñado, construido y programado desde cero:
- **Control:** un controlador cinemático por **tareas priorizadas (HQP)** corre a bordo a 50 Hz en una **Raspberry
  Pi 5**, con la **IMU en el lazo**. El centro de masa se mantiene dentro del polígono de apoyo como restricción
  dura.
- **Simulación:** el mismo programa mueve el robot real y un modelo en **Gazebo**, y cada prueba se hizo en los dos.
- **Locomoción:** además de nivelarse, el robot camina con una marcha estática y trota con el rumbo en lazo cerrado.
- **Gemelo digital:** hecho con el ensamble CAD, sigue al robot real en vivo en RViz y en Gazebo.

Desarrollado para el curso *Robótica Avanzada* de la UTEC (Lima, Perú). **Diseño, electrónica, firmware, software
de control y pruebas: Manuel Salazar.**

## Resultados

| Prueba | Resultado |
|---|---|
| Inclinar la base en lazo abierto (pies quietos) | 5–12 % de error, porque los servos ceden bajo carga |
| Las mismas inclinaciones con la IMU en el lazo | 0,3–1,9 % de error (≤ 0,1° para ±5°) |
| Seguir referencias de ±10° en alabeo y cabeceo | ≤ 0,16° de error |
| Empujón de ~5° | vuelve a nivel en ~2 s |
| Mesa inclinada a mano (±5°) | el cuerpo se mantiene cerca de la horizontal |
| Marcha estática | 12 cm en 3 ciclos (Gazebo: 14,3 cm) |
| Trote con apoyo doble | 38 cm en 11 s y 84 cm en 21 s |
| Rumbo en lazo cerrado con el giroscopio | ≤ 2,4° en 16 medios ciclos (≈ 5° en 32); sin el lazo, 2,5–16,6° |
| Otros modos | hacia atrás (64 cm), de lado y girando sobre su eje |

<table>
<tr>
<td width="50%"><img src="media/leveling_tilting_table.gif" alt="Nivelación sobre una mesa inclinada"><br><sub>Se nivela mientras se inclina la mesa a mano.</sub></td>
<td width="50%"><img src="media/imu_tilt_tracking.gif" alt="Seguimiento de inclinaciones"><br><sub>Sigue referencias de ±10° con la IMU en el lazo.</sub></td>
</tr>
<tr>
<td><img src="media/static_walk.gif" alt="Marcha estática"><br><sub>Marcha estática: una pata por vez, con el CoM dentro del triángulo de apoyo.</sub></td>
<td><img src="media/trot_backwards.gif" alt="Trote hacia atrás"><br><sub>Trote hacia atrás.</sub></td>
</tr>
</table>

## El robot

| | |
|---|---|
| Actuadores | 12 servos de bus Feetech ST3215 (12 V, bus semidúplex de 1 Mbps, encoder de 12 bits) |
| Patas | muslo de 90 mm, tibia de 95 mm, pie esférico. El servo de rodilla va en la cadera y mueve la tibia con dos paralelogramos («mecanismo D»), impresos en PETG-CF |
| Cómputo | Raspberry Pi 5 (Ubuntu 24.04, ROS 2 Jazzy) + ESP32-S3 |
| Sensores | IMU ICM-20948 por SPI (acelerómetro calibrado en 6 caras) y un FSR 400 en cada pie |
| Masa | 2,39 kg (modelo); huella de 200 × 170 mm de pie |

## Cómo funciona

- **HQP** (`raspberry_pi/control_hqp.py`):
  - control cinemático por tareas priorizadas con Pinocchio y ProxQP;
  - restricciones: los límites articulares, el límite acoplado del mecanismo de rodilla y el margen del CoM;
  - la orientación de la base se corrige con la IMU (lazo externo), encima del lazo de posición de cada servo
    (lazo interno).
- **Nivelación** (`nivelacion.py`): recuperación ante perturbaciones, nivelación sobre una superficie inclinada y
  seguimiento de inclinaciones.
- **Marcha estática** (`control_marcha.py`, `marcha.py`):
  - una pata por vez;
  - el CoM se mueve dentro del triángulo de apoyo antes de levantar cada pata;
  - un reflejo corta el paso si el cuerpo se inclina demasiado.
- **Trote** (`control_trote.py`, `trote.py`):
  - pares diagonales con una fase de apoyo doble y correcciones de postura;
  - el rumbo en lazo cerrado con el giroscopio integrado;
  - `trote_mando.py` es un mando web con botones de mantener apretado.
- **Firmware** (`firmware/cuadrupedo`):
  - bus de servos y objetivos continuos con límite de velocidad;
  - telemetría de los servos, la IMU y los FSR;
  - vigilancia de la comunicación y parada por sobrecarga de un servo;
  - un panel web en la Pi (`panel_esp32.py`) lo muestra en vivo. Los programas de la Pi también paran si el cuerpo
    se inclina más de un límite.
- **Simulación** (`ros2_ws/src/ra_cuadrupedo_description`):
  - URDF/xacro, Gazebo Classic con ros2_control, IMU y sensores de contacto en los pies;
  - `config/robot.yaml` es la única fuente de medidas, masas y límites.

## Gemelo digital

<table>
<tr>
<td width="50%"><img src="media/digital_twin_fair.jpg" alt="El robot real junto a su gemelo digital en RViz"><br><sub>En vivo en la feria ELMT Day (UTEC, diciembre de 2026): el robot real y su gemelo en RViz, en la misma pose.</sub></td>
<td width="50%"><img src="media/digital_twin_rviz.gif" alt="El gemelo digital repitiendo un trote grabado en RViz"><br><sub>El gemelo repite un trote grabado. Las barras de la rodilla se mueven con juntas mimic.</sub></td>
</tr>
</table>

- **Del CAD al URDF** (`digital_twin/fusion_export/`):
  - el ensamble de Fusion 360 se exporta como una malla por eslabón y material (59 STL);
  - cada malla se coloca con la cinemática del propio URDF y se comprueba contra el ensamble;
  - las juntas, los límites, las colisiones y las inercias son las del paquete del modelo;
  - un segundo URDF agrega los paralelogramos de la rodilla (manivela, balancín y las dos bielas) como juntas
    mimic, para que RViz muestre el mecanismo real en movimiento.
- **Gemelo** (`digital_twin/gemelo.py`): lee la telemetría del ESP32 (los 12 encoders de los servos y la IMU, a
  50 Hz).
  - **En RViz** publica los ángulos y la orientación de la base según la IMU, con el pie más bajo en el suelo y un
    plano por los cuatro pies, así se ve la mesa inclinada.
  - **En Gazebo** manda los mismos ángulos medidos al controlador de trayectorias, y el robot simulado sigue al real
    con su propia física.
- **Fuentes:**
  - en vivo por SSH, con un relé en la Pi (`raspberry_pi/gemelo_relay.py`), así se ve cualquier rutina;
  - el panel web sin cambios;
  - o un registro CSV grabado.

  El enlace serie y el panel le copian la telemetría al relé solo mientras existe su archivo bandera. El gemelo
  solo lee: nunca le manda nada al robot.

En una PC con ROS 2 Humble (WSL):

```bash
bash digital_twin/gemelo.sh ssh              # RViz, en vivo desde el robot
bash digital_twin/gemelo_gazebo.sh udp       # Gazebo, alimentado por el gemelo de RViz (requiere compilar ros2_ws)
bash digital_twin/gemelo.sh csv:<registro.csv>   # repetir un registro de los programas del robot
```

## Estructura del repositorio

```
firmware/                programas del ESP32-S3: el del robot (cuadrupedo) y las pruebas de puesta en marcha
raspberry_pi/            el control que corre en el robot (HQP, nivelación, marchas, panel y mando web)
ros2_ws/src/ra_cuadrupedo_description/   URDF/xacro, lanzador de Gazebo, controladores, cinemática de la pata
simulation/              scripts para correr los mismos programas contra Gazebo (WSL) y grabar su cámara
digital_twin/            gemelo en vivo en RViz y Gazebo, URDF con las mallas del CAD, exportación desde Fusion 360
hardware/
  mechanical/            scripts de diseño paramétrico (mecanismo de rodilla, cuerpo, pies), scripts de Fusion 360, figuras
  electrical/            esquemáticos de KiCad (cómputo, hubs de las patas), scripts generadores, PDF
  printing/              perfiles de impresión en PETG-CF y piezas de prueba
tools/
  bench/                 pruebas de banco: servos, bus, calibración de la IMU, análisis de la marcha
  analysis/              figuras del reporte, sincronía de los videos y videos combinados
  gait_design/           estudio de parámetros de las marchas
docs/figures/            figuras del reporte
media/                   GIFs y fotos de las pruebas
```

## Cómo se usa

En el robot (Raspberry Pi, con `source /opt/ros/jazzy/setup.bash`):

```bash
python3 raspberry_pi/poner_pose.py de_pie                                            # ponerse de pie
python3 raspberry_pi/nivelacion.py --destino robot --prueba inclinar --amplitud 10   # inclinaciones de ±10°
python3 raspberry_pi/marcha.py --destino robot                                       # marcha estática
python3 raspberry_pi/trote.py --destino robot                                        # trote
```

- **En Gazebo:** los mismos programas corren con `--destino gazebo`, con la simulación levantada con
  `simulation/base_en_gazebo.sh` (ROS 2 Humble).
- **Opciones:** cada programa las documenta en su docstring y con `--help`.
- **Modelo:** el paquete tiene su propio [README](ros2_ws/src/ra_cuadrupedo_description/README.md).

## Licencia

[MIT](LICENSE) © 2026 Manuel Salazar
