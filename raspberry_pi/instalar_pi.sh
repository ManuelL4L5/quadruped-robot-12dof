#!/bin/bash
# Instalacion inicial de la Raspberry Pi 5 del cuadrupedo (Ubuntu Server 24.04).
# Uso, en una terminal propia:  ssh cuadrupedo   y despues   sudo bash ~/instalar_pi.sh
# Hace: sistema al dia, PSU_MAX_CURRENT=5000 en la EEPROM, ROS 2 Jazzy (ros-base) y herramientas.
# Al terminar reinicia la Pi. El registro queda en ~/instalar_pi.log
set -eo pipefail
if [ "$(id -u)" -ne 0 ]; then echo "Ejecutalo con sudo:  sudo bash ~/instalar_pi.sh"; exit 1; fi
U=manuel
LOG=/home/$U/instalar_pi.log
exec > >(tee -a "$LOG") 2>&1
export DEBIAN_FRONTEND=noninteractive NEEDRESTART_MODE=a
paso() { echo; echo "=== $(date +%H:%M:%S)  $*"; }

paso "1/5 Sistema al dia (10-20 min)"
apt-get update
apt-get -y full-upgrade

paso "2/5 EEPROM: PSU_MAX_CURRENT=5000 (el Matek no negocia USB PD)"
if rpi-eeprom-config | grep -q '^PSU_MAX_CURRENT=5000$'; then
  echo "ya estaba puesto"
else
  rpi-eeprom-config > /tmp/boot.conf
  sed -i '/^PSU_MAX_CURRENT=/d' /tmp/boot.conf
  echo 'PSU_MAX_CURRENT=5000' >> /tmp/boot.conf
  rpi-eeprom-config --apply /tmp/boot.conf
fi

paso "3/5 Repositorio oficial de ROS 2"
apt-get install -y software-properties-common curl locales
locale-gen en_US en_US.UTF-8
update-locale LC_ALL=en_US.UTF-8 LANG=en_US.UTF-8
add-apt-repository -y universe
V=$(curl -s https://api.github.com/repos/ros-infrastructure/ros-apt-source/releases/latest | grep -F '"tag_name"' | awk -F'"' '{print $4}')
C=$(. /etc/os-release && echo "${UBUNTU_CODENAME:-$VERSION_CODENAME}")
echo "ros2-apt-source $V para $C"
curl -L -o /tmp/ros2-apt-source.deb "https://github.com/ros-infrastructure/ros-apt-source/releases/download/${V}/ros2-apt-source_${V}.${C}_all.deb"
dpkg -i /tmp/ros2-apt-source.deb
apt-get update

paso "4/5 ROS 2 Jazzy (ros-base) y herramientas"
apt-get install -y ros-jazzy-ros-base ros-dev-tools stress-ng tmux htop python3-serial
# esptool graba el ESP32-S3 desde la Pi por su USB nativo (/dev/ttyACM0).
# El paquete de Ubuntu (4.7) no trae el stub: grabar con --no-stub (17-11).
apt-get install -y esptool
[ -f /etc/ros/rosdep/sources.list.d/20-default.list ] || rosdep init

paso "5/5 Listo: $(date). Reinicio en 10 s para aplicar la EEPROM y el kernel nuevo"
sleep 10
reboot