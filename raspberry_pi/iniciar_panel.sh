#!/usr/bin/env bash
# Arranca (o reinicia) el panel de telemetría en segundo plano y dice dónde abrirlo.
# Uso, en la Pi:  ~/ra_cuadrupedo/pi/iniciar_panel.sh        Registro: ~/esp32/panel.log
aqui="$(cd "$(dirname "$0")" && pwd)"
pkill -f 'python3 .*panel_esp32[.]py' && sleep 1
mkdir -p ~/esp32
setsid nohup python3 "$aqui/panel_esp32.py" > ~/esp32/panel.log 2>&1 < /dev/null &
sleep 2
if curl -s -o /dev/null http://localhost:8080/; then
  for ip in $(hostname -I); do
    case "$ip" in *:*) ;; *) echo "Panel en http://$ip:8080" ;; esac
  done
else
  echo "El panel no respondió; mira ~/esp32/panel.log"
  tail -5 ~/esp32/panel.log
fi
