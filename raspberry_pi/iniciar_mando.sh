#!/usr/bin/env bash
# Arranca (o reinicia) el mando del trote en segundo plano y dice dónde abrirlo.
# Uso, en la Pi:  ~/ra_cuadrupedo/pi/iniciar_mando.sh        Registro: ~/esp32/mando.log
aqui="$(cd "$(dirname "$0")" && pwd)"
pkill -f 'python3 .*trote_mando[.]py' && sleep 1
mkdir -p ~/esp32
setsid nohup python3 "$aqui/trote_mando.py" > ~/esp32/mando.log 2>&1 < /dev/null &
for i in $(seq 1 20); do
  curl -s -o /dev/null http://localhost:8081/ && break
  sleep 0.5
done
if curl -s -o /dev/null http://localhost:8081/; then
  for ip in $(hostname -I); do
    case "$ip" in *:*) ;; *) echo "Mando del trote en http://$ip:8081" ;; esac
  done
else
  echo "El mando no respondió; mira ~/esp32/mando.log"
  tail -5 ~/esp32/mando.log
fi
