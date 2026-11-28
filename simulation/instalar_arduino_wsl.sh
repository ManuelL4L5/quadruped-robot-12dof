#!/bin/bash
# arduino-cli y el núcleo esp32 3.3.10 en el WSL Ubuntu 24.04, para compilar el firmware del ESP32
# sin el antivirus de Windows (17-11: RAV bloqueó ~20 compilaciones en Windows con «CreateProcess»).
#
# Uso (como el usuario, no root):
#   wsl -d Ubuntu-24.04 -- bash /mnt/d/Repos/ra-cuadrupedo/wsl/instalar_arduino_wsl.sh
# Compilar después:
#   ~/bin/arduino-cli compile --fqbn esp32:esp32:esp32s3:CDCOnBoot=cdc --output-dir <carpeta> <sketch>
set -eo pipefail
mkdir -p ~/bin
cd /tmp
curl -fsSL -o arduino-cli.tar.gz https://downloads.arduino.cc/arduino-cli/arduino-cli_latest_Linux_64bit.tar.gz
tar -xzf arduino-cli.tar.gz -C ~/bin arduino-cli
~/bin/arduino-cli version
[ -f ~/.arduino15/arduino-cli.yaml ] || ~/bin/arduino-cli config init
~/bin/arduino-cli config add board_manager.additional_urls https://espressif.github.io/arduino-esp32/package_esp32_index.json || true
~/bin/arduino-cli core update-index
~/bin/arduino-cli core install esp32:esp32@3.3.10
~/bin/arduino-cli core list
echo "Listo: $(date)"
