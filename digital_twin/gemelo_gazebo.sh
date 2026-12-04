#!/bin/bash
# Gemelo físico en Gazebo (WSL Ubuntu-22.04, Humble): el robot simulado recibe en su JTC los ángulos que mide
# el robot real (o un registro) y los sigue con su propia física, como base_lazo_abierto.py --destino gazebo.
#
#   bash digital_twin/gemelo_gazebo.sh panel | ssh | csv:<ruta>
#   bash digital_twin/gemelo_gazebo.sh udp     # con gemelo.sh (RViz) ya conectado:
#        toma lo que este reenvía, así no abre otro ssh (el relé de la Pi atiende a un solo gemelo).
#
# Abre su propio Gazebo y cierra cualquier otro que esté abierto.
# Variables: GUI=false (sin ventana), GEMELO_DOMINIO (dominio ROS, 32 por defecto: así puede correr a la par
# del gemelo de RViz, que usa el 31). Ctrl+C cierra todo, también Gazebo.
AQUI=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
source /opt/ros/humble/setup.bash
source "$AQUI/../ros2_ws/install/setup.bash"   # el paquete ra_cuadrupedo_description (colcon build en ros2_ws)
export ALSOFT_DRIVERS=null                   # OpenAL puede colgar gzserver 30 s al abrir el audio
export ROS_LOCALHOST_ONLY=1
export ROS_DOMAIN_ID=${GEMELO_DOMINIO:-32}
FUENTE=${1:-ssh}
GUI=${GUI:-true}
LOG=/tmp/gemelo_gazebo_launch.log

if [ "$GUI" = "true" ] && grep -q "use_gfxredir = 0" /mnt/wslg/weston.log 2>/dev/null; then
  echo "AVISO: WSLg arrancó en COPY MODE: la ventana de Gazebo puede quedar solo en la barra de tareas."
  echo "       Si no se ve: cerrar con Ctrl+C, en PowerShell «wsl --shutdown» y volver a lanzar."
fi
# cerrar una simulación anterior y esperar a que suelte el puerto (los corchetes: que pkill no se mate a sí mismo)
pkill -f '[g]zserver'; pkill -f '[g]zclient'
for i in $(seq 1 20); do pgrep -f '[g]zserver|[g]zclient' >/dev/null || break; sleep 0.5; done
pkill -9 -f '[g]zserver|[g]zclient' 2>/dev/null; sleep 1

# env --default-signal: bash deja SIGINT ignorado en lo que lanza con «&»; así el Ctrl+C de cerrar() le llega
setsid env --default-signal=INT ros2 launch ra_cuadrupedo_description gazebo.launch.py gui:="$GUI" > "$LOG" 2>&1 &
LANZ=$!
cerrar() {                                   # Gazebo va en otra sesión (setsid): hay que cerrarlo aquí
  [ -n "$CERRADO" ] && return; CERRADO=1
  kill -INT -- "-$LANZ" 2>/dev/null
  for i in $(seq 1 20); do kill -0 "$LANZ" 2>/dev/null || break; sleep 0.5; done
  kill -9 -- "-$LANZ" 2>/dev/null
  pkill -9 -f '[g]zserver|[g]zclient' 2>/dev/null
}
trap cerrar EXIT                             # y salir: si no, un Ctrl+C mientras espera seguiría el guion
trap 'cerrar; exit 130' INT
trap 'cerrar; exit 143' TERM
trap 'cerrar; exit 129' HUP                  # HUP: también si se cierra la pestaña de la terminal

echo "Esperando la simulación (hasta 120 s; registro en $LOG)…"
listo=no
for i in $(seq 1 120); do
  # los dos controladores activos (spawner) y la física sin pausa (respuesta de /unpause_physics)
  if grep -q "Configured and activated" "$LOG" && grep -q "Empty_Response" "$LOG"; then
    listo=si; break
  fi
  sleep 1
done
if [ "$listo" != si ]; then
  echo "La simulación no quedó lista en 120 s. Últimas líneas del registro:"; tail -n 15 "$LOG"; exit 1
fi
# si la hora de Windows difiere de la del RTC, el reloj salta y Gazebo se congela: comprobar que /clock avanza
t1=$(timeout 5 ros2 topic echo --once /clock 2>/dev/null | awk '/sec:/{print $2; exit}')
sleep 2
t2=$(timeout 5 ros2 topic echo --once /clock 2>/dev/null | awk '/sec:/{print $2; exit}')
if [ -n "$t1" ] && [ "$t1" = "$t2" ]; then
  echo "AVISO: el tiempo simulado no avanza (¿la hora de Windows está desfasada? ver w32tm)."
fi
echo "Simulación lista tras ${i} s. Gemelo: $FUENTE"
python3 -u "$AQUI/gemelo.py" --salida gazebo --fuente "$FUENTE"
