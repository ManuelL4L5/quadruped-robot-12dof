# 12-DOF Quadruped Robot — Prioritized Task Control with IMU Feedback

*[Versión en español](README_es.md)*

<p align="center"><img src="media/trot.gif" width="90%" alt="Trotting: real robot, Gazebo and logged data"></p>

A 12-DOF quadruped designed, built and programmed from scratch. A **hierarchical quadratic programming (HQP)**
kinematic controller runs on board at 50 Hz on a **Raspberry Pi 5**, with the **IMU in the loop** and the centre
of mass kept inside the support polygon as a hard constraint. The same program drives the real robot and a
**Gazebo** model, and every test was run in both. On top of the leveling work, the robot walks with a static
crawl gait and trots with closed-loop heading. A **digital twin** built from the CAD assembly mirrors the real
robot live in RViz and Gazebo.

Developed for the *Robótica Avanzada* course at UTEC (Lima, Peru). **Design, electronics, firmware, control
software and experiments by Manuel Salazar.**

## Results

| Test | Result |
|---|---|
| Base tilt in open loop (feet fixed) | 5–12 % error, because the servos yield under load |
| Same tilts with the IMU in the loop | 0.3–1.9 % error (≤ 0.1° for ±5°) |
| Tracking ±10° roll and pitch references | ≤ 0.16° error |
| Push of ~5° | back to level in ~2 s |
| Table tilted by hand (±5°) | body kept close to level |
| Static crawl gait | 12 cm in 3 cycles (Gazebo: 14.3 cm) |
| Trot with double support | 38 cm in 11 s and 84 cm in 21 s |
| Closed-loop heading with the gyro | ≤ 2.4° drift in 16 half cycles (≈ 5° in 32); 2.5–16.6° without it |
| Other modes | backwards (64 cm), sideways and turning in place |

<table>
<tr>
<td width="50%"><img src="media/leveling_tilting_table.gif" alt="Leveling on a tilting table"><br><sub>Leveling while the table is tilted by hand.</sub></td>
<td width="50%"><img src="media/imu_tilt_tracking.gif" alt="IMU tilt tracking"><br><sub>Tracking ±10° references with the IMU in the loop.</sub></td>
</tr>
<tr>
<td><img src="media/static_walk.gif" alt="Static walk"><br><sub>Static crawl gait: one leg at a time, CoM inside the support triangle.</sub></td>
<td><img src="media/trot_backwards.gif" alt="Trotting backwards"><br><sub>Trotting backwards.</sub></td>
</tr>
</table>

<p align="center">
  <img src="docs/figures/f04_comparacion_abierto_cerrado.png" width="48%" alt="Open loop vs closed loop">
  <img src="docs/figures/f14_rumbo_lazo_cerrado.png" width="48%" alt="Closed-loop heading">
</p>

## The robot

| | |
|---|---|
| Actuators | 12 × Feetech ST3215 bus servos (12 V, 1 Mbps half-duplex bus, 12-bit encoder) |
| Legs | thigh 90 mm, shank 95 mm, spherical foot; the knee servo sits at the hip and drives the shank through two parallelograms ("D mechanism"), printed in PETG-CF |
| Computing | Raspberry Pi 5 (Ubuntu 24.04, ROS 2 Jazzy) + ESP32-S3 |
| Sensors | ICM-20948 IMU over SPI (accelerometer calibrated on 6 faces); an FSR 400 in each foot |
| Mass | 2.39 kg (model), 200 × 170 mm footprint standing |

## How it works

```
 Raspberry Pi 5 (Python, 50 Hz)                         ESP32-S3 (firmware)             robot
 ┌─────────────────────────────────────────┐  USB   ┌──────────────────────────┐  bus  ┌─────────────┐
 │ task references (base pose, feet, gait) │ ─────► │ continuous joint targets │ ────► │ 12 × ST3215 │
 │ HQP: Pinocchio + ProxQP                 │        │ speed limit, watchdog,   │ ◄──── │ (encoders)  │
 │   1. feet fixed / swing trajectories    │ ◄───── │ stop on servo overload   │       └─────────────┘
 │   2. base orientation ◄── IMU           │        │ IMU (SPI), FSRs (ADC)    │ ◄──── IMU, foot FSRs
 │   CoM in support polygon (constraint)   │        └──────────────────────────┘
 └─────────────────────────────────────────┘
```

- **HQP** (`raspberry_pi/control_hqp.py`): kinematic control by prioritized tasks with Pinocchio and ProxQP. Joint
  limits, the coupled limit of the knee mechanism and the CoM margin are constraints. The base orientation is
  corrected from the IMU (outer loop) on top of the servos' own position loop (inner loop).
- **Leveling** (`nivelacion.py`): perturbation recovery, leveling on a tilted surface and tilt tracking.
- **Static walk** (`control_marcha.py`, `marcha.py`): one leg at a time; the CoM moves inside the support triangle
  before each lift, with a reflex that aborts the step if the body tilts too much.
- **Trot** (`control_trote.py`, `trote.py`): diagonal pairs with a double-support phase, posture corrections and a
  closed heading loop on the integrated gyro. `trote_mando.py` is a web remote with hold-to-walk buttons.
- **Firmware** (`firmware/cuadrupedo`): servo bus, continuous targets with a speed limit, telemetry (servos, IMU,
  FSR), a communication watchdog and a stop on servo overload; a web panel on the Pi (`panel_esp32.py`) shows it
  live. The programs on the Pi also stop if the body tilts past a limit.
- **Simulation:** `ros2_ws/src/ra_cuadrupedo_description` (URDF/xacro, Gazebo Classic + ros2_control, IMU and foot
  contact sensors). `config/robot.yaml` is the single source of dimensions, masses and limits.

## Digital twin

<table>
<tr>
<td width="50%"><img src="media/digital_twin_fair.jpg" alt="The real robot next to its digital twin in RViz"><br><sub>Live at the ELMT Day fair (UTEC, December 2026): the real robot and its twin in RViz, in the same pose.</sub></td>
<td width="50%"><img src="media/digital_twin_rviz.gif" alt="The digital twin replaying a trot log in RViz"><br><sub>The twin replaying a logged trot. The knee linkages move through mimic joints.</sub></td>
</tr>
</table>

- **CAD to URDF** (`digital_twin/fusion_export/`):
  - the Fusion 360 assembly is exported as one mesh per link and material (59 STL files);
  - each mesh is placed with the URDF's own kinematics and checked against the assembly;
  - joints, limits, collisions and inertias stay those of the model package;
  - a second URDF adds the knee parallelograms (crank, rocker and both rods) as mimic joints, so RViz shows the
    real linkage moving.
- **Twin** (`digital_twin/gemelo.py`): reads the ESP32 telemetry (the 12 servo encoders and the IMU, at 50 Hz).
  - **In RViz** it publishes the joint states and the base orientation from the IMU, with the lowest foot on the
    ground and a plane through the four feet, so a tilted table shows up.
  - **In Gazebo** it sends the same measured angles to the joint trajectory controller, and the simulated robot
    follows the real one with its own physics.
- **Sources:**
  - live over SSH, through a relay on the Pi (`raspberry_pi/gemelo_relay.py`), so every routine is mirrored;
  - the unchanged web panel;
  - or a recorded CSV log.

  The serial link and the panel copy the telemetry to the relay only while its flag file exists. The twin is
  read-only: it never writes to the robot.

On a PC with ROS 2 Humble (WSL):

```bash
bash digital_twin/gemelo.sh ssh              # RViz, live from the robot
bash digital_twin/gemelo_gazebo.sh udp       # Gazebo, fed by the RViz twin (needs ros2_ws built)
bash digital_twin/gemelo.sh csv:<log.csv>    # replay a log recorded by the robot programs
```

## Repository layout

```
firmware/                ESP32-S3 sketches: the robot firmware (cuadrupedo) and bring-up tests
raspberry_pi/            control code that runs on the robot (HQP, leveling, gaits, web panel and remote)
ros2_ws/src/ra_cuadrupedo_description/   URDF/xacro, Gazebo launch, controllers, leg kinematics
simulation/              scripts to run the same programs against Gazebo (WSL) and record its camera
digital_twin/            live twin in RViz and Gazebo, URDFs with the CAD meshes, Fusion 360 export
hardware/
  mechanical/            parametric design scripts (knee mechanism, body, feet), Fusion 360 API scripts, figures
  electrical/            KiCad schematics (computing, leg hubs), generator scripts, PDF
  printing/              PETG-CF print profiles and test parts
tools/
  bench/                 bench tests: servos, bus, IMU calibration, gait analysis
  analysis/              figures of the report, video synchronisation and the combined videos
  gait_design/           gait parameter study
docs/figures/            figures from the report
media/                   GIFs and photos of the experiments
```

## Running it

On the robot (Raspberry Pi, `source /opt/ros/jazzy/setup.bash`):

```bash
python3 raspberry_pi/poner_pose.py de_pie                                            # stand up
python3 raspberry_pi/nivelacion.py --destino robot --prueba inclinar --amplitud 10   # ±10° tilt tracking
python3 raspberry_pi/marcha.py --destino robot                                       # static walk
python3 raspberry_pi/trote.py --destino robot                                        # trot
```

The same programs run against Gazebo with `--destino gazebo`, with the simulation started from
`simulation/base_en_gazebo.sh` (ROS 2 Humble). Every program documents its options in its docstring and `--help`.
The model package has its own [README](ros2_ws/src/ra_cuadrupedo_description/README.md).

> The code comments and the command-line options are in Spanish.

## License

[MIT](LICENSE) © 2026 Manuel Salazar
