#!/usr/bin/env bash
# Graba el ESP32-S3 desde la Pi por su USB nativo (conector «USB» de la DevKitC).
#
# Uso, en la Pi:
#   ./grabar_esp32.sh <carpeta>
# donde <carpeta> tiene la salida de
#   arduino-cli compile --fqbn esp32:esp32:esp32s3:CDCOnBoot=cdc --output-dir <carpeta> <sketch>
# compilada en la laptop y copiada con scp.
#
# Graba por separado el bootloader, las particiones, boot_app0 y la app, en
# vez del merged.bin de 4 MB: así no borra ni escribe el relleno vacío.
# Sin argumento --todo, graba solo la app (0x10000), que es lo único que cambia
# entre sketches compilados con las mismas opciones de placa.
#
# El esptool de Ubuntu (4.7) no trae el stub, así que va con --no-stub.
# Antes de grabar, hay que detener lo que tenga abierto el puerto (el nodo puente).
#
# Al terminar NO usa el «hard_reset» de esptool: con el ESP32 montado en su
# plaquita, cualquier reinicio corto lo deja en modo de descarga (17-11). En su
# lugar, reiniciar_esp32.py lo reinicia con el watchdog del RTC y un pulso largo,
# y después leer_esp32.py muestra los primeros segundos del sketch.
set -euo pipefail
aqui="$(cd "$(dirname "$0")" && pwd)"

dir="${1:?falta la carpeta con los .bin}"
modo="${2:-app}"
# El ESP32 por su identificador fijo: tras un RST con el puerto abierto puede volver como ttyACM1.
puerto="${PUERTO:-$(ls /dev/serial/by-id/*Espressif* 2>/dev/null | head -1)}"
puerto="${puerto:-/dev/ttyACM0}"
app=$(ls "$dir"/*.ino.bin)

# El panel (panel_esp32.py) tiene el puerto abierto: cerrarlo antes de grabar.
if pkill -f 'python3 .*panel_esp32[.]py'; then
  echo "Cerré panel_esp32.py para liberar el puerto. Vuelve a abrirlo con iniciar_panel.sh."
  sleep 1
fi

if [ "$modo" = "--todo" ]; then
  boot=$(ls "$dir"/*.ino.bootloader.bin)
  part=$(ls "$dir"/*.ino.partitions.bin)
  b0="$dir/boot_app0.bin"
  [ -f "$b0" ] || { echo "Falta boot_app0.bin en $dir (copiarlo de tools/partitions del núcleo esp32)"; exit 1; }
  esptool --chip esp32s3 --port "$puerto" --no-stub --before default_reset --after no_reset \
    write_flash 0x0 "$boot" 0x8000 "$part" 0xe000 "$b0" 0x10000 "$app"
else
  esptool --chip esp32s3 --port "$puerto" --no-stub --before default_reset --after no_reset \
    write_flash 0x10000 "$app"
fi
if [ "${REINICIO_AUTO:-0}" = "1" ]; then
  echo "--- Reinicio en modo normal y primeros segundos del sketch ---"
  python3 "$aqui/reiniciar_esp32.py"
  python3 "$aqui/leer_esp32.py" 3
else
  # 17-11: con el ESP32 en su plaquita el reinicio por software no es fiable (GPIO0); el RST sí.
  echo ">>> Grabado. Aprieta el botón RST del ESP32. <<<"
fi
"$aqui/iniciar_panel.sh"   # el panel se reconecta solo cuando el ESP32 vuelve
