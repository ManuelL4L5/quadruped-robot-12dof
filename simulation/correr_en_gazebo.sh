#!/bin/bash
# Corre un programa de pi/ contra la simulación (Gazebo ya abierto con gazebo_ventana.sh), con el entorno
# que tiene Pinocchio y ProxQP. Uso: correr_en_gazebo.sh nivelacion.py --destino gazebo --prueba inclinar
source /opt/ros/humble/setup.bash
source ~/ra_proyecto_ws/install/setup.bash
cd /mnt/d/Repos/ra-cuadrupedo/pi
exec ~/venv_control/bin/python -u "$@"