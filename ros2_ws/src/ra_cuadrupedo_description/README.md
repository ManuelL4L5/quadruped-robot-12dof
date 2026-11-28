# ra_cuadrupedo_description

Modelo URDF del cuadrúpedo de 12 grados de libertad del proyecto de Robótica Avanzada (UTEC 2026-2).
Sirve para RViz, para Gazebo Classic con `ros2_control` y para cualquier herramienta que lea URDF
(Pinocchio, MATLAB, etc.).

**Estado (17-10-2026).** Probado en Ubuntu 22.04 + ROS 2 Humble + Gazebo 11:

- **Postura y alturas.** Aparece de pie y cambia de postura con un error articular menor de 0,4°.
  - De pie: 0,1872 m (el diseño dice 0,1873).
  - Agachado: 0,1542 m (diseño: 0,1544).
  - Echado: 0,0982 m (diseño: 0,0985).
- **Quieto, no se desliza:** 0,01 mm por minuto.
- **Al cambiar de postura no vibra:** con `pose.py`, la vibración del cuerpo es de 0,01–0,04 mm.
- **Sensores.** Los 4 de contacto y la IMU funcionan.
- **Cinemática.** Coincide con la del diseño (repositorio del proyecto: `esqueleto.py`,
  `mecanismo_d.py`, marchas) con un error de 1e-13 mm.
- **Masas.** Son **estimaciones**: 2,39 kg en total. Ver [Masas](#masas).

## 1. Instalación

```bash
sudo apt update && sudo apt upgrade        # el lanzador usa opciones recientes del spawner de controladores
sudo apt install ros-humble-xacro ros-humble-robot-state-publisher ros-humble-joint-state-publisher-gui \
  ros-humble-rviz2 ros-humble-gazebo-ros-pkgs ros-humble-gazebo-ros2-control \
  ros-humble-ros2-control ros-humble-ros2-controllers
mkdir -p ~/ra_proyecto_ws/src
cp -r ra_cuadrupedo_description ~/ra_proyecto_ws/src/
cd ~/ra_proyecto_ws && colcon build --symlink-install
source ~/ra_proyecto_ws/install/setup.bash
```

Si copias los archivos desde Windows, quítales los `\r` y dales permiso de ejecución **antes de
compilar**:

```bash
cd ~/ra_proyecto_ws/src/ra_cuadrupedo_description
find . -type f -exec sed -i 's/\r$//' {} +
chmod +x scripts/*.py
```

## 2. Uso rápido

| Qué | Comando |
|---|---|
| Ver el modelo en RViz y mover las articulaciones con deslizadores | `ros2 launch ra_cuadrupedo_description ver.launch.py` |
| Simular en Gazebo (aparece de pie) | `ros2 launch ra_cuadrupedo_description gazebo.launch.py` |
| Gazebo sin ventana, con RViz | `ros2 launch ra_cuadrupedo_description gazebo.launch.py gui:=false rviz:=true` |
| Mandar una postura | `ros2 run ra_cuadrupedo_description pose.py agachado` |
| Cinemática directa de una pata | `ros2 run ra_cuadrupedo_description cinematica_pata.py di 0 -0.6981 1.3528` |
| Cinemática inversa de una pata | `ros2 run ra_cuadrupedo_description cinematica_pata.py di --inversa 0.1 0.085 -0.1743` |
| Ángulo del servo de rodilla real | `ros2 run ra_cuadrupedo_description rodilla_d.py -0.6981 1.3528` |
| Revisar masas, centro de masas y cinemática (sin Gazebo) | `ros2 run ra_cuadrupedo_description revisar_modelo.py` |
| URDF plano, sin xacro | `urdf/ra_cuadrupedo.urdf` (ya generado) |

**Detalles de los comandos:**

- **`pose.py`.** Acepta:
  - `de_pie`, `agachado` o `echado`;
  - 3 ángulos en rad, iguales en las 4 patas;
  - 12 ángulos en rad, en el orden de los IDs.

  Comprueba los límites antes de mandar y espera la confirmación del controlador. Lleva los
  **pies en línea recta** con un perfil de mínimo tirón (arranca y frena suave), así que los pies
  apoyados no se arrastran. Si esa recta saliera de los límites, interpola en ángulos; con
  `--articular` se fuerza la interpolación en ángulos.
- **`cinematica_pata.py`.** El primer argumento es la pata: `di`, `dd`, `ti` o `td`.
- **Regenerar el URDF plano:** `xacro urdf/ra_cuadrupedo.urdf.xacro gazebo:=false > urdf/ra_cuadrupedo.urdf`.

**Gazebo en WSL:**

- **Hora de Windows.** Si está desfasada, Gazebo se congela a ratos. Para medirla:
  `w32tm /stripchart /computer:time.windows.com /dataonly /samples:3`. Si hay desfase, se corrige
  en PowerShell como administrador con `Set-Date -Adjust -0:00:0S.ss -DisplayHint Time`. Usa el
  desfase medido: si sale negativo, la PC va adelantada.
- **Si al cerrar con Ctrl+C queda Gazebo abierto** (pasa a veces): `pkill -9 gzserver; pkill -9 gzclient`.

## 3. Interfaces de ROS en la simulación

| Tópico o acción | Tipo | Para qué |
|---|---|---|
| `/joint_trajectory_controller/joint_trajectory` | `trajectory_msgs/JointTrajectory` | **Mandar posiciones articulares** de forma continua, por ejemplo una consigna nueva a 50–100 Hz. |
| `/joint_trajectory_controller/follow_joint_trajectory` | `control_msgs/action/FollowJointTrajectory` | Mandar una meta y saber si se alcanzó (tolerancia de 0,05 rad). Si 1 s después del tiempo pedido no se llegó, da ABORTED. |
| `/joint_states` | `sensor_msgs/JointState` | Posición, velocidad y esfuerzo de las 12 articulaciones, a ~1000 Hz |
| `/imu/data` | `sensor_msgs/Imu` | IMU del cuerpo a 200 Hz, en el marco `imu_link` |
| `/pies/<pata>/contacto` | `std_msgs/Bool` | ¿Toca el pie el suelo? A 50 Hz; hace de FSR |
| `/pies/<pata>/contactos` | `gazebo_msgs/ContactsState` | Contactos crudos de Gazebo. La fuerza va en el marco del pie, girado con la tibia |
| `/odom/ground_truth` | `nav_msgs/Odometry` | Posición real del cuerpo. **Solo existe en la simulación**: sirve para comprobar, no para controlar |
| `/robot_description`, `/tf` | | Los publica robot_state_publisher |

**Cosas que conviene saber:**

1. **Lee `/joint_states` por nombre** (`msg.name`), no por posición: no sale en el orden de los IDs.
   Por ejemplo, `dd_cadera` llega antes que `dd_abd`.
2. **Manda las 12 articulaciones en cada mensaje.** Se pueden mandar menos, pero entonces el
   controlador mantiene las demás donde están en ese momento.
3. **El tópico no confirma la entrega** (best effort): un mensaje suelto se puede perder. Para
   consignas continuas no importa; para una orden única usa la acción (como `pose.py`) o publica
   varias veces. Por ejemplo:
   `ros2 topic pub --times 3 --rate 2 /joint_trajectory_controller/joint_trajectory trajectory_msgs/msg/JointTrajectory "{joint_names: [di_abd_joint, di_cadera_joint, di_rodilla_joint], points: [{positions: [0.0, -0.6981, 1.3528], time_from_start: {sec: 1}}]}"`
4. **El controlador no recorta a los límites.** Gazebo frena la articulación en el tope, pero el
   controlador sigue empujando con todo el par. Tu código debe respetar los límites del URDF y el
   límite acoplado de la rodilla (sección 4).
5. **Para que no vibre, manda trayectorias suaves con los pies apoyados quietos.**
   - Si interpolas directamente en ángulos entre dos posturas, a mitad de camino los pies apoyados
     dejan de estar donde estaban y resbalan por el suelo. Ese roce a saltos hace vibrar el robot
     (lo medimos: ~0,3° a 7–25 Hz).
   - Planifica el movimiento de los pies (o del cuerpo) en el espacio y pásalo a ángulos con la
     cinemática inversa, como hace `pose.py`.
   - Abrir la abducción con las cuatro patas apoyadas obliga a los pies a resbalar hacia fuera; en
     el robot real conviene abrirla pata por pata.
6. **Tiempo de simulación.** Los nodos que lo usen necesitan `use_sim_time`:
   - en `ros2 run`: `ros2 run <paquete> <nodo> --ros-args -p use_sim_time:=true`;
   - en un lanzador: el parámetro `use_sim_time: True`.

   El lanzador publica `/clock` a 1000 Hz.

## 4. El modelo

### Marcos y nombres

- **`base_link`:** centro del cuerpo en x e y, **a la altura de los ejes de abducción**. x apunta
  adelante, y a la izquierda y z arriba. De pie queda a **0,1873 m** del suelo.
- **Patas:**
  - `di` = delantera izquierda;
  - `dd` = delantera derecha;
  - `ti` = trasera izquierda;
  - `td` = trasera derecha.
- **Eslabones de cada pata:**
  - `<pata>_horquilla`: gira con la abducción y lleva los servos de cadera y de rodilla;
  - `<pata>_muslo`;
  - `<pata>_tibia`;
  - `<pata>_pie`: esfera de r = 13 mm, fija a la tibia.
- **Fijos al cuerpo:** `bateria` e `imu_link`.

### Articulaciones

| ID | Articulación | Eje | Límites (rad) |
|---|---|---|---|
| 1, 4, 7, 10 | `di_abd_joint`, `dd_abd_joint`, `ti_abd_joint`, `td_abd_joint` | +x en las izquierdas, −x en las derechas | −0,4608 … 0,4608 (±26,4°) |
| 2, 5, 8, 11 | `<pata>_cadera_joint` | −y | −1,7453 … 0,7854 (−100° … 45°) |
| 3, 6, 9, 12 | `<pata>_rodilla_joint` | −y | 0,7854 … 2,3038 (45° … 132°)¹ |

¹ Hasta el 2026-11-12 era 146° (2,5482), el límite del mecanismo D. Se bajó a 136° porque el nervio de
refuerzo de la tibia toca el muslo: se midió en 142,7° en la pata DI y en unos 138° en la DD. El
2026-11-17 se bajó a 132°, común a las cuatro patas, porque las traseras topan antes (TI 133,9°,
TD 134,6°).

**Convención de ángulos.** Es la misma del diseño, así que las fórmulas del proyecto valen sin
cambiar signos:
- **abd:** positivo = pie **hacia fuera**, en las cuatro patas.
- **cadera (q1):** se mide desde la vertical; positivo = pie **hacia adelante**.
- **rodilla (q2):** relativa al muslo; positivo = rodilla **hacia atrás**. Las cuatro rodillas
  apuntan atrás.
- **cero:** la pata recta hacia abajo. Está fuera del rango de la rodilla, así que el robot nunca
  pasa por ahí.

| Postura | abd | cadera | rodilla | base_link sobre el suelo |
|---|---|---|---|---|
| `de_pie` | 0 | −0,6981 (−40,0°) | 1,3528 (77,5°) | 0,1873 m |
| `agachado` | 0 | −0,95 | 1,85 | 0,1544 m |
| `echado` | 0 | −1,2125 (−69,5°) | 2,3038 (132°): en el límite | 0,1184 m |

`echado` deja el pie justo bajo la cadera. Antes fue [0, −1,3533, 2,5345] (q2 = 145,2°, base a
0,0985 m) y, del 2026-11-12 al 2026-11-17, [0, −1,2536, 2,3736] (136°, base a 0,1125 m).

### Medidas

En metros. Están en `config/robot.yaml`:

| Medida | Valor |
|---|---|
| Eje de abducción | (±0,100, ±0,045, 0) desde base_link |
| Eje de cadera | 0,040 m hacia fuera y 0,030 m hacia abajo desde el de abducción |
| Muslo `L1` | 0,090 |
| Tibia `L2`, hasta el centro del pie | 0,095 |
| Radio del pie | 0,013 |
| Caja del cuerpo | 0,2486 × 0,120 × 0,0725 |

### La rodilla real no es una articulación directa (importante para el robot real)

En el robot, el servo de rodilla va en la cadera y mueve la tibia con dos paralelogramos
(el «mecanismo D»). El URDF no admite cadenas cerradas, así que aquí la rodilla es una
articulación directa muslo–tibia. Esto **no cambia la cinemática** y en la simulación se manda
`q2` directamente. Al pasar al robot real:

1. **El servo de rodilla da el ángulo absoluto de la tibia, no `q2`:**
   `θ1 = q1 + q2 + 53,5°`. Cada vez que se mueve la cadera hay que volver a mandar la rodilla.
   `scripts/rodilla_d.py` hace la conversión.
2. **Hay un límite acoplado** que el URDF no puede expresar: **−13,5° ≤ q1 + q2 ≤ 86,5°**
   (−0,2356 … 1,5097 rad). `pose.py` lo comprueba; tu controlador también debe hacerlo.
3. **Abducción y cadera van directas:** servo = ±articulación + desfase.
4. **Calibración en el robot montado:**
   - el **signo** de cada servo, que depende del lado y de hacia dónde mira el servo;
   - el **cero** de cada servo;
   - en las patas traseras el servo de rodilla está girado media vuelta respecto al delantero
     (ver `rodilla_d.py`).

### Masas

Están en `config/robot.yaml`, sección `masas`, por eslabón, con su centro de masas y su inercia.

| Eslabón | kg |
|---|---|
| `base_link`: estructura, 4 servos de abducción, electrónica y cables | 0,926 |
| `bateria`: LiPo 3S 2200 mAh | 0,183 |
| `horquilla`, por pata: servos de cadera y rodilla, soporte y piezas del mecanismo | 0,224 delante, 0,228 detrás |
| `muslo` | 0,054 |
| `tibia` | 0,036 |
| `pie` | 0,004 |
| **Total** | **2,390** |

- **Origen:**
  - modelo FDM de las piezas impresas (PETG);
  - fichas técnicas (ST3215 = 55 g);
  - un presupuesto de electrónica.
- **Por verificar:**
  - la horquilla de abducción, que todavía no está diseñada (se supusieron 30 g);
  - unos 30 g de detalles del cuerpo.
- **Al llegar las piezas:** se pesan y se corrige `config/robot.yaml`. Las inercias se recalculan
  con `mecanica/inercias_urdf.py` del repositorio del proyecto. No hace falta tocar el xacro.
- **Centro de masas de pie:** (−6, 0, −12) mm respecto a base_link, unos 175 mm sobre el suelo.

### Simulación

- **Control de las articulaciones:** se mandan por esfuerzo, y el `joint_trajectory_controller`
  cierra un PID de posición, igual que el lazo interno de un ST3215.
  - p = 40 N·m/rad (la rigidez medida de un ST3215);
  - i = 20, que quita el error bajo carga;
  - d = 0,1–0,3;
  - par máximo de 2,94 N·m por articulación;
  - todo en `config/controladores.yaml`.
- **Amortiguamiento de cada articulación:** 0,5 N·m·s/rad (`robot.yaml`, `gazebo.amortiguamiento`),
  como la fricción de la reductora de un ST3215 (SmallDog midió ~0,9). Con 0,01 el robot rebotaba
  al moverse.
- **Física:** paso de 1 ms y solucionador `world` de ODE (`worlds/plano.world`). El solucionador
  rápido (`quick`) hacía que el robot quieto se deslizara 1,2 cm por minuto.
- **Suelo:** fricción 1,0.
- **Pie:** contacto con rigidez 1e6 N/m (`config/robot.yaml`, sección `gazebo`).
- **Arranque:**
  - Gazebo arranca en pausa;
  - los controladores se cargan;
  - a los 5 s se quita la pausa, y en el primer paso de la física se activan y sostienen el robot.

  Si en una PC lenta el robot se cae al aparecer, usa `espera_pausa:=10.0`.
- **Avisos que aparecen y no importan:**
  - `The root link base_link has an inertia specified in the URDF, but KDL does not support...`:
    es normal en robots con base flotante;
  - 12 avisos `'ff_velocity_scale' parameters is not defined...`;
  - `"allow_nonzero_velocity_at_trajectory_end" is set to true`;
  - errores de `ALSA lib` (Gazebo no encuentra tarjeta de sonido).

## 5. Archivos

| Archivo | Qué es |
|---|---|
| `config/robot.yaml` | **Todas las medidas, masas, límites y posturas.** Lo leen el xacro y los scripts |
| `urdf/ra_cuadrupedo.urdf.xacro` | Modelo principal. Argumento `gazebo:=true/false` |
| `urdf/pata.xacro` | Macro de una pata, con el sensor de contacto del pie |
| `urdf/gazebo.xacro` | ros2_control, IMU y posición real (solo con `gazebo:=true`) |
| `urdf/inercias.xacro` | Macros de inercia de caja, cilindro y esfera |
| `urdf/ra_cuadrupedo.urdf` | URDF plano ya generado, sin las partes de Gazebo |
| `config/controladores.yaml` | Controladores, ganancias y tolerancias |
| `config/gazebo.yaml` | `/clock` a 1000 Hz |
| `launch/ver.launch.py`, `launch/gazebo.launch.py` | Lanzadores |
| `worlds/plano.world` | Mundo plano y física |
| `scripts/pose.py` | Ejemplo: mandar una postura con la acción, con los pies en línea recta y comprobando límites |
| `scripts/cinematica_pata.py` | Cinemática directa e inversa de una pata, en la convención del URDF. Se puede copiar sola a tu código |
| `scripts/rodilla_d.py` | Conversión al servo de rodilla real y límite acoplado |
| `scripts/contacto_pies.py` | Contactos de Gazebo → `Bool` por pie |
| `scripts/revisar_modelo.py` | Comprobación de masas y cinemática |
| `scripts/parametros.py` | Lee `config/robot.yaml` (lo usan los demás scripts) |

## 6. Pendiente o supuesto

- **Límites:**
  - abducción hacia dentro: se supuso simétrica a la de hacia fuera (±26,4°);
  - cadera: no tiene tope calculado, se supusieron −100° … 45°.
- **Orientación de la IMU sobre la cubierta:** sin definir. Aquí sus ejes son los de base_link.
- **Servos:** el sentido y el cero de cada uno se calibran en el robot montado.
- **Visual:** solo formas simples (cajas, cilindros y esferas). Las mallas del CAD pueden agregarse
  después; no cambian nada más.
