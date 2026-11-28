#!/bin/bash
# Deja el .bashrc del usuario del WSL listo para ver los tópicos de la Pi.
# Uso: wsl -d Ubuntu-24.04 -u root -- bash /mnt/d/Repos/ra-cuadrupedo/wsl/configurar_usuario_wsl.sh manuel
set -e
U="${1:-manuel}"
B="/home/$U/.bashrc"
[ -f "$B" ] || { echo "No existe $B"; exit 1; }
if grep -q "cuadrupedo: ROS 2" "$B"; then
  echo "Ya estaba configurado."
  exit 0
fi
cat >> "$B" <<'FIN'

# --- cuadrupedo: ROS 2 Jazzy y el mismo dominio que la Raspberry (17-11-2026) ---
[ -f /opt/ros/jazzy/setup.bash ] && source /opt/ros/jazzy/setup.bash
export ROS_DOMAIN_ID=24
FIN
chown "$U:$U" "$B"
echo "Listo: $B"
