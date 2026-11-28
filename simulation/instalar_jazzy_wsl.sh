#!/bin/bash
# ROS 2 Jazzy de escritorio en el WSL Ubuntu 24.04 de la laptop (D:\WSL\Ubuntu-24.04),
# para ver el robot real: RViz2 y PlotJuggler, con los tópicos que publica la Pi.
#
# Uso, desde Windows (como root dentro del WSL; no pide contraseña):
#   wsl -d Ubuntu-24.04 -u root -- bash /mnt/d/Repos/ra-cuadrupedo/wsl/instalar_jazzy_wsl.sh
# El registro queda en /root/instalar_jazzy.log.
#
# No configura la red: para ver los tópicos de la Pi hace falta networkingMode=mirrored
# en %USERPROFILE%\.wslconfig y ROS_DOMAIN_ID=24 (el de la Pi) en el .bashrc del usuario.
set -eo pipefail
if [ "$(id -u)" -ne 0 ]; then echo "Ejecutalo como root: wsl -d Ubuntu-24.04 -u root -- bash $0"; exit 1; fi
LOG=/root/instalar_jazzy.log
exec > >(tee -a "$LOG") 2>&1
export DEBIAN_FRONTEND=noninteractive NEEDRESTART_MODE=a
paso() { echo; echo "=== $(date +%H:%M:%S)  $*"; }

paso "1/4 Sistema al dia"
apt-get update
apt-get -y full-upgrade

paso "2/4 Repositorio oficial de ROS 2"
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

paso "3/4 ROS 2 Jazzy desktop (RViz2), PlotJuggler y herramientas (descarga grande)"
apt-get install -y ros-jazzy-desktop ros-dev-tools ros-jazzy-plotjuggler-ros \
  ros-jazzy-xacro ros-jazzy-joint-state-publisher-gui ros-jazzy-robot-state-publisher

paso "4/4 rosdep"
[ -f /etc/ros/rosdep/sources.list.d/20-default.list ] || rosdep init
echo "Listo: $(date). Falta: crear el usuario (primer arranque), ROS_DOMAIN_ID=24 y red en modo espejo."
