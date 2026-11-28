#!/bin/bash
# Prueba de alimentacion de la Pi 5 del cuadrupedo. No necesita sudo.
#
# Cada 2 s registra la tension de entrada (EXT5V), get_throttled, la temperatura,
# la frecuencia de la CPU y el ventilador (PWM y rpm), en tres fases: reposo,
# carga (stress-ng en los 4 nucleos) y enfriamiento. Durante la carga pide bajar
# la fuente de banco a 10,5 V (la alarma de la bateria 3S) y despues volver a 12,0 V.
#
# Uso:  bash ~/prueba_alimentacion.sh [etiqueta] [s_reposo] [s_carga] [s_enfriamiento]
#       Por defecto: matek 30 120 30  (unos 3 min).
# Deja: ~/pruebas_alimentacion/<etiqueta>_<fecha>.csv
set -u
export LC_ALL=C

ETQ=${1:-matek}
T_REPOSO=${2:-30}
T_CARGA=${3:-120}
T_ENFRIA=${4:-30}
PASO=2      # s entre lecturas
T_MAX=85    # corta la carga si la CPU llega a esta temperatura

DIR="$HOME/pruebas_alimentacion"
mkdir -p "$DIR"
CSV="$DIR/${ETQ}_$(date +%Y%m%d_%H%M%S).csv"
echo "t_s,fase,ext5v_v,throttled,temp_c,arm_mhz,fan_pwm,fan_rpm,nota" > "$CSV"

# Entero de 32 bits (big-endian) del device tree, o "?" si no existe
u32() {
  if [ -r "$1" ]; then od -An -tu4 --endian=big "$1" | tr -d ' \n'; else printf '?'; fi
}

# Bits de get_throttled en palabras
decodificar() {
  local v=$(( $1 )) s=""
  (( v & 0x1 ))     && s+=" BAJO-VOLTAJE-AHORA"
  (( v & 0x10000 )) && s+=" hubo-bajo-voltaje"
  (( v & 0x2 ))     && s+=" frecuencia-limitada"
  (( v & 0x4 ))     && s+=" throttling"
  (( v & 0x40000 )) && s+=" hubo-throttling"
  (( v & 0x8 ))     && s+=" limite-termico"
  (( v & 0x80000 )) && s+=" hubo-limite-termico"
  printf '%s' "${s:- ok}"
}

# Ventilador del conector FAN (driver pwm-fan del kernel), si lo hay
FAN=""
for h in "${HWMON_DIR:-/sys/class/hwmon}"/hwmon*; do
  if [ "$(cat "$h/name" 2>/dev/null)" = pwmfan ]; then FAN=$h; fi
done

leer() {
  EXT=$(vcgencmd pmic_read_adc EXT5V_V | sed -E 's/.*=([0-9.]+)V.*/\1/')
  THR=$(vcgencmd get_throttled | cut -d= -f2)
  TMP=$(vcgencmd measure_temp | sed -E 's/temp=([0-9.]+).*/\1/')
  MHZ=$(( $(vcgencmd measure_clock arm | cut -d= -f2) / 1000000 ))
  PWM=$(cat "$FAN/pwm1" 2>/dev/null || echo -)
  RPM=$(cat "$FAN/fan1_input" 2>/dev/null || echo -)
}

INICIO=$(date +%s)
registrar() {   # $1 = fase, $2 = nota (opcional)
  leer
  local t=$(( $(date +%s) - INICIO ))
  printf '%s,%s,%.3f,%s,%s,%s,%s,%s,%s\n' "$t" "$1" "$EXT" "$THR" "$TMP" "$MHZ" "$PWM" "$RPM" "${2:-}" >> "$CSV"
  printf '%4d s  %-12s EXT5V %.3f V  %-8s %5s C  %4s MHz  vent %3s/255 %5s rpm %s\n' \
    "$t" "$1" "$EXT" "$THR" "$TMP" "$MHZ" "$PWM" "$RPM" "$(decodificar "$THR")"
}

avisar() {
  printf '\n==================================================\n>>> %s\n==================================================\n\n' "$1"
}

STRESS_PID=""
terminar() { if [ -n "$STRESS_PID" ]; then kill "$STRESS_PID" 2>/dev/null; fi; return 0; }
trap terminar EXIT

thr0=$(vcgencmd get_throttled | cut -d= -f2)
echo "Prueba de alimentacion '$ETQ'  $(date '+%F %T')"
echo "Kernel $(uname -r), encendida hace $(uptime -p | sed 's/^up //')"
echo "max_current (device tree): $(u32 /proc/device-tree/chosen/power/max_current) mA"
echo "usb_max_current_enable: $(u32 /proc/device-tree/chosen/power/usb_max_current_enable)"
echo "usb_over_current_detected: $(u32 /proc/device-tree/chosen/power/usb_over_current_detected)"
echo "Ventilador: ${FAN:-no encontrado (si va al 5 V del GPIO, gira siempre)}"
echo "get_throttled al empezar: $thr0 ->$(decodificar "$thr0")"
echo "CSV: $CSV"

# --- Reposo
avisar "REPOSO (${T_REPOSO} s): anota la corriente de la fuente"
fin=$(( $(date +%s) + T_REPOSO ))
while [ "$(date +%s)" -lt "$fin" ]; do registrar reposo; sleep "$PASO"; done

# --- Carga
avisar "CARGA (${T_CARGA} s): CPU al 100 %, anota la corriente de la fuente"
t0=$(date +%s)
fin=$(( t0 + T_CARGA ))
stress-ng --cpu 4 --cpu-method matrixprod --timeout "${T_CARGA}s" --quiet &
STRESS_PID=$!
sleep 1
if ! kill -0 "$STRESS_PID" 2>/dev/null; then   # por si el metodo no existe
  stress-ng --cpu 4 --timeout "${T_CARGA}s" --quiet &
  STRESS_PID=$!
fi
bajar=$(( T_CARGA / 3 ))
subir=$(( 2 * T_CARGA / 3 ))
estado=12
while [ "$(date +%s)" -lt "$fin" ] && kill -0 "$STRESS_PID" 2>/dev/null; do
  dt=$(( $(date +%s) - t0 ))
  nota=""
  if [ "$estado" = 12 ] && [ "$dt" -ge "$bajar" ]; then
    avisar "BAJA LA FUENTE A 10,5 V (sin apagarla) y anota la corriente"
    estado=10.5; nota="pedido_10.5V"
  elif [ "$estado" = 10.5 ] && [ "$dt" -ge "$subir" ]; then
    avisar "VUELVE LA FUENTE A 12,0 V"
    estado=fin; nota="pedido_12V"
  fi
  registrar carga "$nota"
  if [ "${TMP%.*}" -ge "$T_MAX" ] 2>/dev/null; then
    avisar "La CPU llego a ${TMP} C: corto la carga"
    break
  fi
  sleep "$PASO"
done
kill "$STRESS_PID" 2>/dev/null
wait "$STRESS_PID" 2>/dev/null
STRESS_PID=""
if [ "$estado" = 10.5 ]; then avisar "VUELVE LA FUENTE A 12,0 V"; fi

# --- Enfriamiento
avisar "ENFRIAMIENTO (${T_ENFRIA} s)"
fin=$(( $(date +%s) + T_ENFRIA ))
while [ "$(date +%s)" -lt "$fin" ]; do registrar enfriamiento; sleep "$PASO"; done

# --- Resumen
echo
echo "Resumen por fase:"
awk -F, -v fan="$FAN" 'NR > 1 {
  f = $2; v = $3 + 0; t = $5 + 0; m = $6 + 0; r = $8 + 0
  n[f]++; s[f] += v
  if (!(f in vmin) || v < vmin[f]) vmin[f] = v
  if (!(f in vmax) || v > vmax[f]) vmax[f] = v
  if (!(f in tmax) || t > tmax[f]) tmax[f] = t
  if (!(f in mmin) || m < mmin[f]) mmin[f] = m
  if (!(f in rmax) || r > rmax[f]) rmax[f] = r
} END {
  k = split("reposo carga enfriamiento", orden, " ")
  for (i = 1; i <= k; i++) {
    f = orden[i]
    if (!(f in n)) continue
    printf "  %-12s EXT5V min %.3f / prom %.3f / max %.3f V   temp max %.1f C   frec min %d MHz", f, vmin[f], s[f] / n[f], vmax[f], tmax[f], mmin[f]
    if (fan != "") printf "   vent max %d rpm", rmax[f]
    printf "\n"
  }
}' "$CSV"
thr1=$(vcgencmd get_throttled | cut -d= -f2)
echo "get_throttled al final: $thr1 ->$(decodificar "$thr1")"
echo "CSV: $CSV"
