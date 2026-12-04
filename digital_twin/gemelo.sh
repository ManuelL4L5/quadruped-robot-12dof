#!/bin/bash
# Gemelo digital en RViz (WSL Ubuntu-22.04, Humble): el robot real, o un registro, en tiempo real.
#
#   bash digital_twin/gemelo.sh panel           # robot real, solo con el panel de la Pi
#   bash digital_twin/gemelo.sh ssh             # robot real con raspberry_pi/gemelo_relay.py (50 Hz)
#   bash digital_twin/gemelo.sh csv:<registro>  # repite un registro CSV de los programas del robot
#   panel:<IP> o ssh:<IP> si cuadrupedo.local no resuelve.
#
# Lo que recibe lo reenvía a 127.0.0.1:47475: «gemelo_gazebo.sh udp» lo toma de ahí (RViz y Gazebo a la vez con
# un solo ssh; dos gemelos con ssh se quitan el relé de la Pi uno al otro).
# Variables: URDF=<ruta> (otro modelo, p. ej. urdf/ra_cuadrupedo_gemelo.urdf, sin las barras de la rodilla),
# RVIZ=false (sin ventana),
# VELOCIDAD=2 (registros), REENVIAR=0 (no reenviar), GEMELO_DOMINIO (dominio ROS, 31 por defecto).
# Ctrl+C cierra todo.
AQUI=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
source /opt/ros/humble/setup.bash
[ -f "$AQUI/../ros2_ws/install/setup.bash" ] && source "$AQUI/../ros2_ws/install/setup.bash"
export ROS_LOCALHOST_ONLY=1                  # con la red en modo espejo, el descubrimiento solo anda así
export ROS_DOMAIN_ID=${GEMELO_DOMINIO:-31}
export PYTHONDONTWRITEBYTECODE=1             # que ros2 launch no deje __pycache__ en esta carpeta
FUENTE=${1:-ssh}
URDF=${URDF:-$AQUI/urdf/ra_cuadrupedo_gemelo_barras.urdf}
if [ "${RVIZ:-true}" = "true" ] && grep -q "use_gfxredir = 0" /mnt/wslg/weston.log 2>/dev/null; then
  echo "AVISO: WSLg arrancó en COPY MODE: la ventana de RViz puede quedar solo en la barra de tareas."
  echo "       Si no se ve: cerrar con Ctrl+C, en PowerShell «wsl --shutdown» y volver a lanzar."
fi
exec ros2 launch "$AQUI/gemelo.launch.py" fuente:="$FUENTE" urdf:="$URDF" rviz:="${RVIZ:-true}" \
  velocidad:="${VELOCIDAD:-1.0}" reenviar:="${REENVIAR:-47475}"
