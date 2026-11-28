// Firmware del cuadrúpedo v0.7 (24-11): telemetría + movimiento por articulación + poses +
// objetivos continuos para el controlador de la Pi.
// v0.3: línea Q con la posición y la carga de los 12 servos en cada ciclo (50 Hz), para grabar
// las poses; la parada por carga se revisa en cada ciclo; «sostener» reintenta si no confirma.
// v0.4: orden T (los 12 objetivos, pensada para mandarse a 50 Hz) con VIGILANCIA: si pasan
// VIGILANCIA_MS sin una T, los servos se quedan en el último objetivo y se avisa. Cada T se limita
// a VEL_MAX_CONTINUO (el objetivo avanza hacia lo pedido, sin saltos) y se rechaza entera si algún
// objetivo está a más de SALTO_MAX pasos del actual. Tras una PARADA, las T se rechazan hasta «H 0».
// v0.5 (24-11, para el trote): las T admiten hasta 2000 pasos/s (antes 600) y escriben también la
// aceleración del servo (ACEL_CONTINUO; antes quedaba la de «sostener», 20, que no dejaba subir y bajar
// el pie a tiempo). Las poses (P) y los movimientos G/D siguen con ACEL y sus velocidades de antes.
// v0.6 (24-11, trote): mientras hay T, el par se limita al 80 % (PAR_CONTINUO) y la PARADA salta si un
// servo pasa del 70 % durante 3 ciclos seguidos (60 ms) o del 90 % en uno; con el 50 % y el 45 % de
// siempre, las caderas del trote topaban con el límite y la parada saltaba al apoyar. Al terminar las T
// (X, vigilancia o parada) vuelven el 50 % y el 45 %.
// v0.7 (24-11): lee el magnetómetro AK09916 del ICM-20948 por su I2C maestro interno (modo continuo a
// 100 Hz) y lo manda en la línea N, solo para registrarlo (nada lo usa). Si no responde, sigue sin él.
//
// Es la telemetría de esp32/telemetria más órdenes desde la Pi, una por línea:
//   H n          sostener: activa el par en la posición actual (sin saltos), con el par limitado
//                al 50 %. n = 1..12, o 0 = los 12
//   R n          soltar: quita el par. n = 1..12, o 0 = los 12
//   D n delta    mover n en delta pasos desde su objetivo actual (tiene que estar sostenido)
//   G n pos      mover n a la posición pos (tiene que estar sostenido)
//   P ms p1..p12 pose: los 12 a la vez, con velocidades proporcionales al recorrido para que
//                lleguen juntos en ms milisegundos (los 12 tienen que estar sostenidos)
//   V vel        velocidad de los movimientos, en pasos/s (50 a 600)
//   E            escanear los buses y releer los límites
//   T p1..p12    objetivos continuos de los 12 (tienen que estar sostenidos). Sin respuesta si se
//                aceptan; «A T activo» al empezar, «A T rechazado: ...» (como mucho 1 por segundo)
//   X            terminar los objetivos continuos ya (se quedan en el último objetivo)
//   ?            versión y estado
// Responde cada orden con una línea «A ...» (salvo las T aceptadas).
// Mientras hay objetivos continuos activos se rechazan G, D y P.
// PARADA: si un servo sostenido marca más del 45 % de carga (con el par limitado al 50 %, es que
// está trabado), todos pasan a sostenerse donde están y se avisa con «A PARADA ...».
//
// Salida, una línea por mensaje (t = millis()):
//   F t mvDI mvDD mvTI mvTD                      FSR en mV, 50 Hz
//   I t ax ay az gx gy gz temp                   IMU calibrada, marco del cuerpo, 50 Hz
//   N t mx my mz desborde                        v0.7: magnetómetro en µT, EJES DEL AK09916 (sin calibrar), 50 Hz
//   S t id pos volt temp par carga obj ancla     un servo cada 20 ms; carga en ‰ con signo;
//                                                obj y ancla = -1 si no está sostenido; pos = -9999 si no responde
//   Q t pos1..pos12 carga1..carga12              los 12 servos en cada ciclo (50 Hz); -9999 si no responde
//   L id min max                                 límites de la EEPROM de cada servo
//   B t bus id id ...                            escaneo
//   A texto                                      respuesta a una orden
//   M texto                                      mensajes
//
// SEGURIDAD:
//   - Al arrancar no escribe nada en los servos.
//   - Solo escribe en la RAM de 0x28 a 0x31 (par, aceleración, objetivo, tiempo, velocidad y
//     límite de par). Nunca en la EEPROM (ID, offset, límites) ni en su bloqueo (0x37);
//     escribirRam() rechaza otras direcciones.
//   - Un movimiento de una articulación solo se acepta si está sostenida y el destino cae dentro
//     de sus límites de la EEPROM y a menos de VENTANA pasos de donde se la sostuvo (el «ancla»).
//     Una pose exige los 12 sostenidos y cada destino dentro de los límites de la EEPROM.
//     Así ningún destino cruza el salto 4095 -> 0 de la lectura.
//   - Los servos mantienen su último objetivo aunque el ESP32 se reinicie.
//
// Compilar: arduino-cli compile --fqbn esp32:esp32:esp32s3:CDCOnBoot=cdc --output-dir <carpeta> cuadrupedo
// Grabar en la Pi: ~/ra_cuadrupedo/pi/grabar_esp32.sh <carpeta> (y apretar RST si no arranca)

#include <SPI.h>

// Va antes de cualquier función (prototipos automáticos del IDE de Arduino).
struct EstadoServo {
  bool vivo;       // respondió al leer los límites
  int min, max;    // límites de la EEPROM (lectura)
  bool sostenido;  // este firmware le activó el par
  int ancla;       // posición donde se lo sostuvo
  int objetivo;
};

const char *VERSION = "cuadrupedo v0.7 (24-11)";

// ================= Pines (cableado del 17-11) =================
const int DEL_TX = 15, DEL_RX = 21;    // UART1 -> adaptador A2: bus DEL (DI + DD, IDs 1-6)
const int TRAS_TX = 17, TRAS_RX = 18;  // UART2 -> adaptador A3: bus TRAS (TI + TD, IDs 7-12)
const int IMU_SCK = 12, IMU_MOSI = 11, IMU_MISO = 13, IMU_CS = 10, IMU_INT = 14;
const int PIE_PIN[4] = {4, 5, 1, 2};   // DI, DD, TI, TD (ADC1)

// ================= Servos: protocolo Feetech STS a 1 Mbps =================
HardwareSerial &busDel = Serial1;
HardwareSerial &busTras = Serial2;
const uint8_t INST_PING = 0x01, INST_READ = 0x02, INST_WRITE = 0x03, INST_SYNC_WRITE = 0x83;
const uint8_t REG_MIN = 0x09, REG_PAR = 0x28, REG_OBJETIVO = 0x2A, REG_LIM_PAR = 0x30, REG_POS = 0x38;
const uint8_t RAM_DESDE = 0x28, RAM_HASTA = 0x31;  // única zona en la que se escribe
const int VENTANA = 300;                           // pasos alrededor del ancla (~26°)
const int PAR_LIMITE = 500;                        // 50 % del par máximo (RAM 0x30)
const int CARGA_PARADA = 450;                      // ‰: por encima, está trabado contra el límite
const int PAR_CONTINUO = 800;                      // v0.6: par mientras hay T (trote)
const int CARGA_PARADA_CONTINUO = 700;             // v0.6: ‰ durante CICLOS_PARADA_CONTINUO ciclos seguidos
const int CICLOS_PARADA_CONTINUO = 3;              // 60 ms
const int CARGA_PARADA_YA = 900;                   // v0.6: con T, por encima de esto para en el acto
const uint8_t ACEL = 20;
int velocidad = 300;                               // pasos/s (~26°/s)
EstadoServo servo[13];

// Objetivos continuos (orden T)
const int VEL_MAX_CONTINUO = 2000;    // pasos/s (~176°/s): el objetivo no avanza más rápido que esto (v0.4: 600)
const int VEL_SERVO_CONTINUO = 2400;  // pasos/s: tope de la velocidad que se le escribe al servo (v0.4: 800)
const uint8_t ACEL_CONTINUO = 150;    // aceleración del servo en las T (v0.4: la de sostener, ACEL = 20)
const int SALTO_MAX = 200;            // pasos (~18°): más lejos que esto del objetivo actual = error de la Pi
const uint32_t VIGILANCIA_MS = 200;   // sin T durante este tiempo: se quedan en el último objetivo
bool continuo = false;                // hay una secuencia de T en curso
bool paradaActiva = false;            // hubo una PARADA: no se aceptan T hasta «H 0»
uint32_t tUltimaT = 0, tAvisoT = 0, nT = 0, nRechazosT = 0;
int posMedida[13];                    // última posición leída en la línea Q (-9999 si no respondió)

uint8_t sumaChk(const uint8_t *p, int n) {
  uint8_t s = 0;
  for (int i = 2; i < n; i++) s += p[i];
  return (uint8_t)~s;
}

HardwareSerial &busDeServo(int id) { return id <= 6 ? busDel : busTras; }

int transaccion(HardwareSerial &bus, uint8_t id, uint8_t inst, const uint8_t *par, uint8_t nPar,
                uint8_t *datos, uint8_t maxDatos) {
  if (inst != INST_PING && inst != INST_READ && inst != INST_WRITE) return -1;
  if (nPar > 10) return -1;
  uint8_t pkt[20];
  int n = 0;
  pkt[n++] = 0xFF;
  pkt[n++] = 0xFF;
  pkt[n++] = id;
  pkt[n++] = nPar + 2;
  pkt[n++] = inst;
  for (int i = 0; i < nPar; i++) pkt[n++] = par[i];
  pkt[n] = sumaChk(pkt, n);
  n++;
  while (bus.available()) bus.read();
  bus.write(pkt, n);
  bus.flush();
  uint8_t r[64];
  int m = 0;
  uint32_t t0 = micros();
  while (micros() - t0 < 3000) {
    if (!bus.available()) continue;
    uint8_t c = bus.read();
    if (m < (int)sizeof(r)) r[m++] = c;
    int ini = 0;
    if (m < n) {
      if (memcmp(r, pkt, m) == 0) continue;  // todavía puede ser el eco
    } else if (memcmp(r, pkt, n) == 0) {
      ini = n;
    }
    for (int i = ini; i + 5 < m; i++) {
      if (r[i] != 0xFF || r[i + 1] != 0xFF || r[i + 2] != id) continue;
      int len = r[i + 3];
      if (len < 2 || i + 3 + len >= m) continue;
      if (sumaChk(r + i, 3 + len) != r[i + 3 + len]) continue;
      int nd = len - 2;
      if (nd > maxDatos) nd = maxDatos;
      for (int k = 0; k < nd; k++) datos[k] = r[i + 5 + k];
      return nd;
    }
  }
  return -1;
}

bool escribirRam(int id, uint8_t dir, const uint8_t *datos, uint8_t n) {
  if (id < 1 || id > 12 || n < 1 || n > 8) return false;
  if (dir < RAM_DESDE || dir + n - 1 > RAM_HASTA) return false;  // nunca la EEPROM
  uint8_t par[9];
  par[0] = dir;
  for (int i = 0; i < n; i++) par[1 + i] = datos[i];
  return transaccion(busDeServo(id), id, INST_WRITE, par, n + 1, nullptr, 0) >= 0;
}

int leer2(int id, uint8_t reg) {
  uint8_t p[2] = {reg, 2}, d[2];
  if (transaccion(busDeServo(id), id, INST_READ, p, 2, d, 2) != 2) return -99999;
  return d[0] | (d[1] << 8);
}

int leerPos(int id) {
  int v = leer2(id, REG_POS);
  if (v == -99999) return v;
  return (v & 0x8000) ? -(v & 0x7FFF) : v;  // bit 15 = signo
}

void leerLimites() {
  for (int id = 1; id <= 12; id++) {
    uint8_t p[2] = {REG_MIN, 4}, d[4];
    EstadoServo &s = servo[id];
    if (transaccion(busDeServo(id), id, INST_READ, p, 2, d, 4) == 4) {
      s.vivo = true;
      s.min = d[0] | (d[1] << 8);
      s.max = d[2] | (d[3] << 8);
      Serial.printf("L %d %d %d\n", id, s.min, s.max);
    } else {
      s.vivo = false;
      Serial.printf("L %d -1 -1\n", id);
    }
  }
}

void escanear() {
  HardwareSerial *buses[2] = {&busDel, &busTras};
  const char *nombres[2] = {"DEL", "TRAS"};
  for (int b = 0; b < 2; b++) {
    Serial.printf("B %lu %s", (unsigned long)millis(), nombres[b]);
    for (int id = 0; id <= 20; id++)
      if (transaccion(*buses[b], id, INST_PING, nullptr, 0, nullptr, 0) >= 0) Serial.printf(" %d", id);
    Serial.println();
  }
  leerLimites();
}

// Par, aceleración, objetivo, tiempo (0) y velocidad, en UNA escritura desde 0x28.
bool escribirObjetivo(int id, int pos) {
  uint8_t b[8] = {1, ACEL, (uint8_t)(pos & 0xFF), (uint8_t)(pos >> 8), 0, 0,
                  (uint8_t)(velocidad & 0xFF), (uint8_t)(velocidad >> 8)};
  return escribirRam(id, RAM_DESDE, b, 8);
}

void sostener(int id) {
  EstadoServo &s = servo[id];
  if (!s.vivo) { Serial.printf("A H %d rechazado: no respondió al leer los límites\n", id); return; }
  int p = leerPos(id);
  if (p == -99999) { Serial.printf("A H %d rechazado: no responde\n", id); return; }
  if (p < s.min || p > s.max) { Serial.printf("A H %d rechazado: está en %d, fuera de sus límites %d-%d\n", id, p, s.min, s.max); return; }
  uint8_t lim[2] = {(uint8_t)(PAR_LIMITE & 0xFF), (uint8_t)(PAR_LIMITE >> 8)};
  // 17-11: dentro de «H 0» el servo 10 no confirmó una vez (la escritura sí se aplicó): reintentar.
  bool okLim = false, okObj = false;
  for (int k = 0; k < 3 && !okLim; k++) okLim = escribirRam(id, REG_LIM_PAR, lim, 2);
  for (int k = 0; k < 3 && !okObj; k++) okObj = escribirObjetivo(id, p);
  if (!okLim || !okObj) {
    uint8_t q[2] = {REG_PAR, 1}, par = 0;  // ¿quedó con par igual? entonces sí está sostenido
    if (!(transaccion(busDeServo(id), id, INST_READ, q, 2, &par, 1) == 1 && par == 1)) {
      Serial.printf("A H %d error: no confirmó la escritura (3 intentos)\n", id);
      return;
    }
  }
  s.sostenido = true;
  s.ancla = p;
  s.objetivo = p;
  Serial.printf("A H %d ok: sostenido en %d\n", id, p);
}

void soltar(int id) {
  uint8_t cero = 0;
  bool ok = escribirRam(id, REG_PAR, &cero, 1);
  servo[id].sostenido = false;
  Serial.printf("A R %d %s\n", id, ok ? "ok: suelto" : "error: no confirmó (revisar)");
}

void mover(int id, int destino) {
  EstadoServo &s = servo[id];
  if (!s.sostenido) { Serial.printf("A G %d rechazado: primero sostenerlo (H %d)\n", id, id); return; }
  int lo = max(s.min, s.ancla - VENTANA), hi = min(s.max, s.ancla + VENTANA);
  if (destino < lo || destino > hi) {
    Serial.printf("A G %d rechazado: %d fuera del rango permitido %d-%d\n", id, destino, lo, hi);
    return;
  }
  if (!escribirObjetivo(id, destino)) { Serial.printf("A G %d error: no confirmó la escritura\n", id); return; }
  s.objetivo = destino;
  Serial.printf("A G %d ok: objetivo %d\n", id, destino);
}

// v0.6: límite de par de los 12 sostenidos (RAM 0x30).
void limitePar(int valor) {
  uint8_t lim[2] = {(uint8_t)(valor & 0xFF), (uint8_t)(valor >> 8)};
  for (int id = 1; id <= 12; id++) {
    if (!servo[id].sostenido) continue;
    bool ok = false;
    for (int k = 0; k < 3 && !ok; k++) ok = escribirRam(id, REG_LIM_PAR, lim, 2);
    if (!ok) Serial.printf("M límite de par %d: el servo %d no confirmó\n", valor, id);
  }
}

// Todos los sostenidos pasan a sostenerse donde están (sin saltos).
void parada(int id, int carga) {
  for (int i = 1; i <= 12; i++) {
    EstadoServo &s = servo[i];
    if (!s.sostenido) continue;
    int p = leerPos(i);
    if (p == -99999 || p < s.min || p > s.max) continue;
    escribirObjetivo(i, p);
    s.objetivo = p;
    s.ancla = p;
  }
  if (continuo) limitePar(PAR_LIMITE);
  continuo = false;
  paradaActiva = true;
  Serial.printf("A PARADA: el servo %d marcó %d ‰ de carga; todos se sostienen donde están "
                "(las T se rechazan hasta «H 0»)\n", id, carga);
}

// SYNC WRITE (0x83) desde 0x29: aceleración, objetivo, tiempo (0) y velocidad de varios servos de un
// bus, en un solo paquete a la difusión (0xFE), que no tiene respuesta.
void enviarSync(HardwareSerial &bus, const int *ids, const int *pos, const int *vel, int n, uint8_t acel) {
  uint8_t pkt[8 + 8 * 6];
  int k = 0;
  pkt[k++] = 0xFF;
  pkt[k++] = 0xFF;
  pkt[k++] = 0xFE;
  pkt[k++] = 4 + 8 * n;
  pkt[k++] = INST_SYNC_WRITE;
  pkt[k++] = REG_OBJETIVO - 1;   // 0x29, aceleración (dentro de la zona de RAM permitida)
  pkt[k++] = 7;
  for (int i = 0; i < n; i++) {
    pkt[k++] = ids[i];
    pkt[k++] = acel;
    pkt[k++] = pos[i] & 0xFF;
    pkt[k++] = pos[i] >> 8;
    pkt[k++] = 0;
    pkt[k++] = 0;
    pkt[k++] = vel[i] & 0xFF;
    pkt[k++] = vel[i] >> 8;
  }
  pkt[k] = sumaChk(pkt, k);
  k++;
  while (bus.available()) bus.read();
  bus.write(pkt, k);
  bus.flush();
  delayMicroseconds(300);
  while (bus.available()) bus.read();  // eco del paquete, si el adaptador lo devuelve
}

void pose(int ms, const int *destino) {  // destino[1..12]
  if (ms < 500 || ms > 10000) { Serial.printf("A P rechazado: duración %d fuera de 500-10000 ms\n", ms); return; }
  for (int id = 1; id <= 12; id++) {
    EstadoServo &s = servo[id];
    if (!s.sostenido) { Serial.printf("A P rechazado: el servo %d no está sostenido (Sostener todos primero)\n", id); return; }
    if (destino[id] < s.min || destino[id] > s.max) {
      Serial.printf("A P rechazado: servo %d a %d, fuera de sus límites %d-%d\n", id, destino[id], s.min, s.max);
      return;
    }
  }
  int ahora[13], vel[13], lenta = 0;
  for (int id = 1; id <= 12; id++) {
    ahora[id] = leerPos(id);
    if (ahora[id] == -99999) { Serial.printf("A P rechazado: el servo %d no responde\n", id); return; }
    int v = (abs(destino[id] - ahora[id]) * 1000 + ms - 1) / ms;
    if (v < 10) v = 10;  // 0 sería «sin límite» en el servo
    if (v > 600) { v = 600; lenta = id; }
    vel[id] = v;
  }
  static const int IDS_DEL[6] = {1, 2, 3, 4, 5, 6}, IDS_TRAS[6] = {7, 8, 9, 10, 11, 12};
  enviarSync(busDel, IDS_DEL, destino + 1, vel + 1, 6, ACEL);
  enviarSync(busTras, IDS_TRAS, destino + 7, vel + 7, 6, ACEL);
  for (int id = 1; id <= 12; id++) {
    servo[id].objetivo = destino[id];
    servo[id].ancla = destino[id];
  }
  if (lenta) Serial.printf("A P ok en %d ms (el servo %d iba a pasar de 600 pasos/s: llegará más tarde)\n", ms, lenta);
  else Serial.printf("A P ok: pose en %d ms\n", ms);
}

// ================= Objetivos continuos (orden T) =================
// Avisos de T rechazadas: como mucho uno por segundo, con la cuenta de los que se callaron.
void avisoT(const char *motivo) {
  nRechazosT++;
  if (millis() - tAvisoT < 1000) return;
  tAvisoT = millis();
  Serial.printf("A T rechazado (%lu en total): %s\n", (unsigned long)nRechazosT, motivo);
}

void objetivosContinuos(const int *pedido) {  // pedido[1..12]
  char msg[96];
  if (paradaActiva) { avisoT("hubo una PARADA; manda «H 0» para rearmar"); return; }
  for (int id = 1; id <= 12; id++) {
    EstadoServo &s = servo[id];
    if (!s.sostenido) { snprintf(msg, sizeof msg, "el servo %d no está sostenido", id); avisoT(msg); return; }
    if (pedido[id] < s.min || pedido[id] > s.max) {
      snprintf(msg, sizeof msg, "servo %d a %d, fuera de sus límites %d-%d", id, pedido[id], s.min, s.max);
      avisoT(msg);
      return;
    }
    if (abs(pedido[id] - s.objetivo) > SALTO_MAX) {
      snprintf(msg, sizeof msg, "servo %d: salto de %d pasos (máximo %d)", id, pedido[id] - s.objetivo, SALTO_MAX);
      avisoT(msg);
      return;
    }
  }
  if (!continuo) limitePar(PAR_CONTINUO);   // v0.6: primera T de la secuencia
  uint32_t ahora = millis();
  uint32_t dt = continuo ? ahora - tUltimaT : 20;  // ms desde la T anterior
  if (dt < 5) dt = 5;
  if (dt > 40) dt = 40;
  int pasoMax = VEL_MAX_CONTINUO * (int)dt / 1000;
  if (pasoMax < 1) pasoMax = 1;
  int nuevo[13], vel[13];
  for (int id = 1; id <= 12; id++) {
    int d = constrain(pedido[id] - servo[id].objetivo, -pasoMax, pasoMax);
    nuevo[id] = servo[id].objetivo + d;
    int v = abs(d) * 1250 / (int)dt;  // llegar en ~dt, con 25 % de margen
    // 18-11: si el servo va atrasado respecto del objetivo, que lo alcance en ~40 ms. Sin esto, al
    // llegar el objetivo a lo pedido (d = 0) la velocidad caía a 10 pasos/s y el servo se quedaba
    // corto (la rampa de 150 pasos llegó a 119 en 1 s).
    if (posMedida[id] != -9999) v = max(v, abs(nuevo[id] - posMedida[id]) * 25);
    vel[id] = constrain(v, 10, VEL_SERVO_CONTINUO);   // 0 sería «sin límite» en el servo
  }
  static const int IDS_DEL[6] = {1, 2, 3, 4, 5, 6}, IDS_TRAS[6] = {7, 8, 9, 10, 11, 12};
  enviarSync(busDel, IDS_DEL, nuevo + 1, vel + 1, 6, ACEL_CONTINUO);
  enviarSync(busTras, IDS_TRAS, nuevo + 7, vel + 7, 6, ACEL_CONTINUO);
  for (int id = 1; id <= 12; id++) {
    servo[id].objetivo = nuevo[id];
    servo[id].ancla = nuevo[id];
  }
  if (!continuo) Serial.printf("A T activo: objetivos continuos (vigilancia %lu ms)\n", (unsigned long)VIGILANCIA_MS);
  continuo = true;
  tUltimaT = ahora;
  nT++;
}

void terminarContinuo(const char *motivo) {
  if (!continuo) return;
  continuo = false;
  limitePar(PAR_LIMITE);   // v0.6: vuelve el 50 %
  Serial.printf("A %s: se quedan en el último objetivo (%lu T aceptadas)\n", motivo, (unsigned long)nT);
}

void enviarServo(int id) {
  uint8_t p[2] = {REG_POS, 8}, d[8];
  HardwareSerial &bus = busDeServo(id);
  EstadoServo &s = servo[id];
  if (transaccion(bus, id, INST_READ, p, 2, d, 8) != 8) {
    Serial.printf("S %lu %d -9999 0 0 -1 0 -1 -1\n", (unsigned long)millis(), id);
    return;
  }
  int v = d[0] | (d[1] << 8);
  int pos = (v & 0x8000) ? -(v & 0x7FFF) : v;
  int c = d[4] | (d[5] << 8);
  int carga = (c & 0x400) ? -(c & 0x3FF) : (c & 0x3FF);  // bit 10 = signo
  uint8_t p2[2] = {REG_PAR, 1}, t;
  int par = transaccion(bus, id, INST_READ, p2, 2, &t, 1) == 1 ? t : -1;
  if (par == 0) s.sostenido = false;  // alguien lo soltó (o el servo se reinició)
  Serial.printf("S %lu %d %d %.1f %d %d %d %d %d\n", (unsigned long)millis(), id, pos, d[6] / 10.0f, d[7], par,
                carga, s.sostenido ? s.objetivo : -1, s.sostenido ? s.ancla : -1);
}

// Los 12 servos en cada ciclo: posición y carga (un READ de 8 bytes desde 0x38 por servo, ~0,4 ms).
// Revisa la parada por carga en cada ciclo.
void enviarRapido() {
  int pos[13], carga[13];
  for (int id = 1; id <= 12; id++) {
    uint8_t p[2] = {REG_POS, 8}, d[8];
    if (transaccion(busDeServo(id), id, INST_READ, p, 2, d, 8) != 8) {
      pos[id] = -9999;
      carga[id] = 0;
      continue;
    }
    int v = d[0] | (d[1] << 8), c = d[4] | (d[5] << 8);
    pos[id] = (v & 0x8000) ? -(v & 0x7FFF) : v;
    carga[id] = (c & 0x400) ? -(c & 0x3FF) : (c & 0x3FF);
  }
  for (int id = 1; id <= 12; id++) posMedida[id] = pos[id];
  Serial.printf("Q %lu", (unsigned long)millis());
  for (int id = 1; id <= 12; id++) Serial.printf(" %d", pos[id]);
  for (int id = 1; id <= 12; id++) Serial.printf(" %d", carga[id]);
  Serial.println();
  // v0.6: con T, 70 % durante 60 ms seguidos o 90 % en un ciclo; sin T, 45 % como siempre.
  static int sobre[13];
  for (int id = 1; id <= 12; id++) {
    if (!servo[id].sostenido || pos[id] == -9999) { sobre[id] = 0; continue; }
    int c = abs(carga[id]);
    bool para;
    if (continuo) {
      sobre[id] = c > CARGA_PARADA_CONTINUO ? sobre[id] + 1 : 0;
      para = sobre[id] >= CICLOS_PARADA_CONTINUO || c > CARGA_PARADA_YA;
    } else {
      sobre[id] = 0;
      para = c > CARGA_PARADA;
    }
    if (para) {
      for (int k = 1; k <= 12; k++) sobre[k] = 0;
      parada(id, carga[id]);
      break;
    }
  }
}

// ================= Órdenes desde la Pi =================
char linea[96];  // una pose: P + 13 números
int nLinea = 0;

void procesarOrden(char *l) {
  int a = 0, b = 0;
  char c = l[0];
  if (c == 'T') {
    int v[13], n = 0;
    char *p = l + 1, *fin;
    while (n < 13) {
      long x = strtol(p, &fin, 10);
      if (fin == p) break;
      v[n++] = (int)x;
      p = fin;
    }
    if (n != 12) { avisoT("hacen falta 12 posiciones"); return; }
    int pedido[13];
    for (int id = 1; id <= 12; id++) pedido[id] = v[id - 1];
    objetivosContinuos(pedido);
    return;
  }
  if (c == 'X' && l[1] == 0) {
    if (continuo) terminarContinuo("X ok");
    else Serial.println("A X ok: no había objetivos continuos");
    return;
  }
  if (c == '?' && l[1] == 0) {
    int sost = 0;
    for (int id = 1; id <= 12; id++) sost += servo[id].sostenido;
    Serial.printf("A ? %s | sostenidos %d/12 | continuo %s | parada %s | T aceptadas %lu, rechazadas %lu\n", VERSION,
                  sost, continuo ? "sí" : "no", paradaActiva ? "sí (manda H 0)" : "no", (unsigned long)nT,
                  (unsigned long)nRechazosT);
    return;
  }
  if ((c == 'G' || c == 'D' || c == 'P') && continuo) {
    Serial.printf("A %c rechazado: hay objetivos continuos activos (manda X o deja de mandar T)\n", c);
    return;
  }
  if (c == 'E' && l[1] == 0) { escanear(); return; }
  if (c == 'V' && sscanf(l + 1, "%d", &a) == 1) {
    if (a < 50 || a > 600) { Serial.printf("A V rechazado: %d fuera de 50-600 pasos/s\n", a); return; }
    velocidad = a;
    Serial.printf("A V ok: %d pasos/s\n", velocidad);
    return;
  }
  if ((c == 'H' || c == 'R') && sscanf(l + 1, "%d", &a) == 1 && a >= 0 && a <= 12) {
    for (int id = (a == 0 ? 1 : a); id <= (a == 0 ? 12 : a); id++) (c == 'H') ? sostener(id) : soltar(id);
    if (c == 'H' && a == 0 && paradaActiva) {
      paradaActiva = false;
      Serial.println("A H 0: rearmado después de la PARADA (se aceptan T otra vez)");
    }
    if (c == 'R') terminarContinuo("R: objetivos continuos terminados");
    return;
  }
  if ((c == 'D' || c == 'G') && sscanf(l + 1, "%d %d", &a, &b) == 2 && a >= 1 && a <= 12) {
    mover(a, c == 'D' ? servo[a].objetivo + b : b);
    return;
  }
  if (c == 'P') {
    int v[14], n = 0;
    char *p = l + 1, *fin;
    while (n < 14) {
      long x = strtol(p, &fin, 10);
      if (fin == p) break;
      v[n++] = (int)x;
      p = fin;
    }
    if (n == 13) {  // ms + 12 destinos
      int destino[13];
      for (int id = 1; id <= 12; id++) destino[id] = v[id];
      pose(v[0], destino);
    } else {
      Serial.printf("A P rechazado: hacen falta la duración y 12 posiciones (llegaron %d números)\n", n);
    }
    return;
  }
  Serial.printf("A orden no reconocida: %s\n", l);
}

void leerOrdenes() {
  while (Serial.available()) {
    char ch = Serial.read();
    if (ch == '\n' || ch == '\r') {
      if (nLinea > 0) {
        linea[nLinea] = 0;
        procesarOrden(linea);
        nLinea = 0;
      }
    } else if (nLinea < (int)sizeof(linea) - 1) {
      linea[nLinea++] = ch;
    }
  }
}

// ================= IMU ICM-20948 por SPI =================
SPISettings ajustesImu(1000000, MSBFIRST, SPI_MODE0);
const uint8_t WHO_AM_I = 0x00, USER_CTRL = 0x03, PWR_MGMT_1 = 0x06, PWR_MGMT_2 = 0x07,
              ACCEL_XOUT_H = 0x2D, REG_BANK_SEL = 0x7F;
const uint8_t ACCEL_CONFIG = 0x14, BANCO_0 = 0x00, BANCO_2 = 0x20;
const float LSB_POR_G = 8192.0f;  // ±4 g
const float SESGO[3] = {-0.4113f, -0.7461f, -0.0978f};  // calibración del 16-11, ejes del chip
const float ESCALA[3] = {1.0014f, 1.0011f, 0.9948f};
bool imuOk = false;

void imuLeerRegs(uint8_t reg, uint8_t *buf, size_t n) {
  SPI.beginTransaction(ajustesImu);
  digitalWrite(IMU_CS, LOW);
  SPI.transfer(reg | 0x80);
  for (size_t i = 0; i < n; i++) buf[i] = SPI.transfer(0x00);
  digitalWrite(IMU_CS, HIGH);
  SPI.endTransaction();
}

uint8_t imuLeer(uint8_t reg) {
  uint8_t v;
  imuLeerRegs(reg, &v, 1);
  return v;
}

void imuEscribir(uint8_t reg, uint8_t valor) {
  SPI.beginTransaction(ajustesImu);
  digitalWrite(IMU_CS, LOW);
  SPI.transfer(reg & 0x7F);
  SPI.transfer(valor);
  digitalWrite(IMU_CS, HIGH);
  SPI.endTransaction();
}

bool iniciarImu() {
  pinMode(IMU_CS, OUTPUT);
  digitalWrite(IMU_CS, HIGH);
  pinMode(IMU_INT, INPUT);
  SPI.begin(IMU_SCK, IMU_MISO, IMU_MOSI, IMU_CS);
  SPI.beginTransaction(ajustesImu);
  SPI.transfer(0x00);
  SPI.endTransaction();
  delay(100);
  imuEscribir(REG_BANK_SEL, BANCO_0);
  for (int i = 0; i < 5; i++) {
    if (imuLeer(WHO_AM_I) != 0xEA) return false;
    delay(10);
  }
  imuEscribir(PWR_MGMT_1, 0x80);
  delay(100);
  imuEscribir(PWR_MGMT_1, 0x01);
  delay(50);
  imuEscribir(USER_CTRL, 0x10);
  imuEscribir(PWR_MGMT_2, 0x00);
  imuEscribir(REG_BANK_SEL, BANCO_2);
  uint8_t cfg = imuLeer(ACCEL_CONFIG);
  imuEscribir(ACCEL_CONFIG, (cfg & ~0x06) | (1 << 1));  // ±4 g
  bool fsOk = ((imuLeer(ACCEL_CONFIG) >> 1) & 0x03) == 1;
  imuEscribir(REG_BANK_SEL, BANCO_0);
  delay(50);
  return fsOk && imuLeer(USER_CTRL) == 0x10;
}

// ================= Magnetómetro AK09916 (v0.7), por el I2C maestro del ICM-20948 =================
const uint8_t BANCO_3 = 0x30, I2C_MST_STATUS = 0x17, EXT_SLV_SENS_DATA_00 = 0x3B;
const uint8_t I2C_MST_CTRL = 0x01, I2C_SLV0_ADDR = 0x03, I2C_SLV0_REG = 0x04, I2C_SLV0_CTRL = 0x05;
const uint8_t I2C_SLV4_ADDR = 0x13, I2C_SLV4_REG = 0x14, I2C_SLV4_CTRL = 0x15, I2C_SLV4_DO = 0x16,
              I2C_SLV4_DI = 0x17;
const uint8_t AK_DIR = 0x0C, AK_WIA2 = 0x01, AK_HXL = 0x11, AK_CNTL2 = 0x31, AK_CNTL3 = 0x32;
bool magOk = false;

// Una transacción por el esclavo 4 (se borra sola al terminar); espera I2C_SLV4_DONE.
bool magSlv4(uint8_t dir, uint8_t reg, uint8_t dato) {
  imuEscribir(REG_BANK_SEL, BANCO_3);
  imuEscribir(I2C_SLV4_ADDR, dir);
  imuEscribir(I2C_SLV4_REG, reg);
  imuEscribir(I2C_SLV4_DO, dato);
  imuEscribir(I2C_SLV4_CTRL, 0x80);
  imuEscribir(REG_BANK_SEL, BANCO_0);
  for (int i = 0; i < 50; i++) {
    if (imuLeer(I2C_MST_STATUS) & 0x40) return true;
    delay(1);
  }
  return false;
}

int magLeerReg(uint8_t reg) {
  if (!magSlv4(AK_DIR | 0x80, reg, 0)) return -1;
  imuEscribir(REG_BANK_SEL, BANCO_3);
  int v = imuLeer(I2C_SLV4_DI);
  imuEscribir(REG_BANK_SEL, BANCO_0);
  return v;
}

bool iniciarMag() {
  imuEscribir(REG_BANK_SEL, BANCO_0);
  imuEscribir(USER_CTRL, 0x30);              // SPI (I2C_IF_DIS) + I2C maestro
  imuEscribir(REG_BANK_SEL, BANCO_3);
  imuEscribir(I2C_MST_CTRL, 0x07);           // 345,6 kHz
  imuEscribir(REG_BANK_SEL, BANCO_0);
  delay(10);
  int wia = magLeerReg(AK_WIA2);
  if (wia != 0x09) {
    Serial.printf("M magnetómetro: WIA2 = %d (se esperaba 9); sigo sin él\n", wia);
    imuEscribir(USER_CTRL, 0x10);
    return false;
  }
  magSlv4(AK_DIR, AK_CNTL3, 0x01);           // reinicio
  delay(10);
  magSlv4(AK_DIR, AK_CNTL2, 0x08);           // continuo, 100 Hz
  delay(10);
  // Esclavo 0: en cada muestra lee 8 bytes desde HXL (x, y, z, TMPS y ST2, que libera el dato)
  imuEscribir(REG_BANK_SEL, BANCO_3);
  imuEscribir(I2C_SLV0_ADDR, AK_DIR | 0x80);
  imuEscribir(I2C_SLV0_REG, AK_HXL);
  imuEscribir(I2C_SLV0_CTRL, 0x88);
  imuEscribir(REG_BANK_SEL, BANCO_0);
  delay(20);
  return true;
}

void enviarMag() {
  uint8_t b[8];
  imuLeerRegs(EXT_SLV_SENS_DATA_00, b, 8);
  int16_t x = (int16_t)(b[0] | (b[1] << 8)), y = (int16_t)(b[2] | (b[3] << 8)), z = (int16_t)(b[4] | (b[5] << 8));
  Serial.printf("N %lu %.2f %.2f %.2f %d\n", (unsigned long)millis(), x * 0.15f, y * 0.15f, z * 0.15f,
                (b[7] >> 3) & 1);
}

void enviarImu() {
  const int n = 4;
  float sa[3] = {0, 0, 0}, sg[3] = {0, 0, 0}, st = 0;
  for (int k = 0; k < n; k++) {
    uint8_t b[14];
    imuLeerRegs(ACCEL_XOUT_H, b, 14);
    int16_t v[7];
    for (int i = 0; i < 7; i++) v[i] = (int16_t)((b[2 * i] << 8) | b[2 * i + 1]);
    for (int i = 0; i < 3; i++) {
      sa[i] += (v[i] / LSB_POR_G - SESGO[i]) / ESCALA[i];
      sg[i] += v[3 + i] / 131.0f;
    }
    st += v[6] / 333.87f + 21.0f;
  }
  float ac[3], gc[3];
  for (int i = 0; i < 3; i++) {
    ac[i] = sa[i] / n;
    gc[i] = sg[i] / n;
  }
  // Chip -> cuerpo (montaje del 16-11): x = -Y, y = X, z = Z
  Serial.printf("I %lu %.4f %.4f %.4f %.2f %.2f %.2f %.1f\n", (unsigned long)millis(), -ac[1], ac[0], ac[2],
                -gc[1], gc[0], gc[2], st / n);
}

// ================= FSR =================
int leerFsr(int pin) {
  uint32_t s = 0;
  for (int k = 0; k < 8; k++) s += analogReadMilliVolts(pin);
  return s / 8;
}

// ================= Programa =================
uint32_t tCiclo = 0;
int siguienteServo = 1;

void setup() {
  Serial.begin(115200);
  Serial.setTxTimeoutMs(5);  // si nadie lee el puerto, no frenar el ciclo
  for (int id = 0; id <= 12; id++) {
    servo[id] = {false, 0, 4095, false, -1, -1};
    posMedida[id] = -9999;
  }
  busDel.begin(1000000, SERIAL_8N1, DEL_RX, DEL_TX);
  busTras.begin(1000000, SERIAL_8N1, TRAS_RX, TRAS_TX);
  imuOk = iniciarImu();
  magOk = imuOk && iniciarMag();
  delay(500);
  Serial.printf("M %s | IMU %s | mag %s | DEL TX15/RX21 | TRAS TX17/RX18 | FSR DI4 DD5 TI1 TD2\n", VERSION,
                imuOk ? "ok" : "NO RESPONDE", magOk ? "ok" : "no");
  escanear();
  tCiclo = millis();
}

void loop() {
  leerOrdenes();
  if (continuo && millis() - tUltimaT > VIGILANCIA_MS) {
    char m[64];
    snprintf(m, sizeof m, "VIGILANCIA: %lu ms sin objetivos", (unsigned long)(millis() - tUltimaT));
    terminarContinuo(m);
  }
  if (millis() - tCiclo < 20) return;
  tCiclo += 20;
  if (millis() - tCiclo > 200) tCiclo = millis();

  Serial.printf("F %lu %d %d %d %d\n", (unsigned long)millis(), leerFsr(PIE_PIN[0]), leerFsr(PIE_PIN[1]),
                leerFsr(PIE_PIN[2]), leerFsr(PIE_PIN[3]));
  if (imuOk) enviarImu();
  if (magOk) enviarMag();
  enviarRapido();
  enviarServo(siguienteServo);
  siguienteServo = siguienteServo % 12 + 1;
}
