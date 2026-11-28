#!/bin/bash
# Lanza la simulación sin ventana, corre la fase 2 (base en lazo abierto) y la cierra.
source /opt/ros/humble/setup.bash
source ~/ra_proyecto_ws/install/setup.bash
export ALSOFT_DRIVERS=null
pkill -f gzserver; pkill -f gzclient; sleep 1
ros2 launch ra_cuadrupedo_description gazebo.launch.py gui:=false > /tmp/fase2_launch.log 2>&1 &
LANZ=$!
# esperar a que el controlador esté activo y la física sin pausa
for i in $(seq 1 90); do
  if grep -q "unpause_physics" /tmp/fase2_launch.log && ros2 control list_controllers 2>/dev/null | grep -q "joint_trajectory_controller.*active"; then break; fi
  sleep 1
done
echo "simulación lista tras ${i} s"; sleep 3
cd /mnt/d/Repos/ra-cuadrupedo/pi
python3 -u base_lazo_abierto.py --destino gazebo ${1:-}
echo "codigo: $?"
kill $LANZ; sleep 2; pkill -f gzserver; pkill -f robot_state_publisher
grep -i -e error -e "fall" /tmp/fase2_launch.log | grep -v -i "rtf" | head -5