#!/bin/bash
# Dependencias del controlador (HQP) en la Pi: Pinocchio, ProxQP y numpy/scipy/yaml, desde el
# repositorio de ROS 2 Jazzy (ya configurado por instalar_pi.sh).
# Uso, en una terminal propia (pide la contraseña de sudo):
#   ssh cuadrupedo
#   sudo bash ~/ra_cuadrupedo/pi/instalar_control.sh
# Después, para comprobar:
#   source /opt/ros/jazzy/setup.bash && python3 ~/ra_cuadrupedo/pi/verificar_control.py
set -eo pipefail
if [ "$(id -u)" -ne 0 ]; then echo "Ejecútalo con sudo:  sudo bash ~/ra_cuadrupedo/pi/instalar_control.sh"; exit 1; fi
export DEBIAN_FRONTEND=noninteractive NEEDRESTART_MODE=a
echo "=== $(date +%H:%M:%S) Paquetes disponibles"
apt-get update
apt-cache policy ros-jazzy-pinocchio ros-jazzy-proxsuite | grep -E '^ros|Candidate'
echo "=== $(date +%H:%M:%S) Instalando"
apt-get install -y ros-jazzy-pinocchio python3-numpy python3-scipy python3-yaml python3-serial
# ProxQP aparte: si no hubiera paquete para arm64, el controlador usa el plan B (espacio nulo con numpy).
apt-get install -y ros-jazzy-proxsuite || echo "AVISO: ros-jazzy-proxsuite no se pudo instalar; queda el plan B."
echo "=== $(date +%H:%M:%S) Listo. Comprobar con:"
echo "  source /opt/ros/jazzy/setup.bash && python3 ~/ra_cuadrupedo/pi/verificar_control.py"
