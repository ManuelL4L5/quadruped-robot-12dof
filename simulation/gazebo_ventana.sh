#!/bin/bash
# Abre la simulación del cuadrúpedo CON ventana (WSL Ubuntu-22.04, Humble). Queda abierta hasta cerrarla.
source /opt/ros/humble/setup.bash
source ~/ra_proyecto_ws/install/setup.bash
export ALSOFT_DRIVERS=null   # OpenAL puede colgar gzserver 30 s al abrir el audio
# cerrar una simulación anterior y esperar a que suelte el puerto (si no, el gzserver nuevo muere al arrancar)
pkill -f gzserver; pkill -f gzclient
for i in $(seq 1 20); do pgrep -f 'gzserver|gzclient' >/dev/null || break; sleep 0.5; done
pkill -9 -f 'gzserver|gzclient'; sleep 1
exec ros2 launch /mnt/d/Repos/ra-cuadrupedo/wsl/gazebo_inclinado.launch.py gui:=true "$@"   # p. ej. mundo:=/mnt/d/Repos/ra-cuadrupedo/wsl/rampa_10.world z:=0.57