// Prueba de integración del cuadrúpedo (17-11). SOLO LECTURA: no mueve nada.
//
// Cada segundo imprime:
//   - la IMU ICM-20948 por SPI, a ±4 g, con la calibración del 16-11 y los ejes
//     pasados al marco del cuerpo (x adelante, y izquierda, z arriba), más la
//     inclinación que sale de la gravedad;
//   - los 4 FSR por el ADC1, en mV (promedio de 16 lecturas);
//   - los 12 servos: posición, tensión, temperatura y si tienen el par activado.
// Al arrancar y cada 10 s, además, hace ping a los IDs 0-20 en los dos buses.
//
// A los servos solo les manda PING (0x01) y READ (0x02). transaccion() rechaza
// cualquier otra instrucción, así que este sketch no puede activar el par ni
// mover ningún servo.
//
// Se compila con la salida serie por el USB nativo y se graba desde la Pi:
//   laptop: arduino-cli compile --fqbn esp32:esp32:esp32s3:CDCOnBoot=cdc --output-dir <carpeta> prueba_integracion
//   Pi:     ~/ra_cuadrupedo/pi/grabar_esp32.sh <carpeta>   y después   cat /dev/ttyACM0

#include <SPI.h>
#include "driver/gpio.h"

// Va antes de cualquier función: el IDE de Arduino genera los prototipos al
// principio del archivo, y uno de ellos devuelve este tipo.
struct EstadoServo {
  bool ok;
  int pos;
  float volt;
  int temp;
  int par;  // -1 si no se pudo leer
};

// ================= Pines (cableado del 17-11) =================
// Los buses quedaron soldados al revés del diseño del 15-11, y se cambió el
// firmware en vez de los cables: DEL va en 15/21 y TRAS en 17/18.
const int DEL_TX = 15, DEL_RX = 21;    // UART1 -> adaptador A2: bus DEL (DI + DD, IDs 1-6)
const int TRAS_TX = 17, TRAS_RX = 18;  // UART2 -> adaptador A3: bus TRAS (TI + TD, IDs 7-12)
const int IMU_SCK = 12, IMU_MOSI = 11, IMU_MISO = 13, IMU_CS = 10, IMU_INT = 14;  // SPI2
const char *PIE_NOMBRE[4] = {"DI", "DD", "TI", "TD"};
const int PIE_PIN[4] = {4, 5, 1, 2};   // ADC1; el usuario los cambió así al cablear (17-11)

// ================= Servos: protocolo Feetech STS a 1 Mbps =================
HardwareSerial &busDel = Serial1;
HardwareSerial &busTras = Serial2;
const uint8_t INST_PING = 0x01, INST_READ = 0x02;
const uint8_t REG_PAR = 0x28, REG_POS = 0x38;  // 0x38: pos(2) vel(2) carga(2) tensión(1) temp(1)

uint8_t sumaChk(const uint8_t *p, int n) {  // suma desde el byte 2 hasta n-1
  uint8_t s = 0;
  for (int i = 2; i < n; i++) s += p[i];
  return (uint8_t)~s;
}

// Manda una instrucción y espera la respuesta hasta 3 ms. Devuelve cuántos
// bytes de datos trajo, o -1 si no hubo respuesta válida.
int transaccion(HardwareSerial &bus, uint8_t id, uint8_t inst, const uint8_t *par, uint8_t nPar,
                uint8_t *datos, uint8_t maxDatos) {
  if (inst != INST_PING && inst != INST_READ) return -1;  // solo lectura, siempre
  uint8_t pkt[12];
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
    // Si el adaptador devuelve el eco de lo enviado, se salta.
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
      if (sumaChk(r + i, 3 + len) != r[i + 3 + len]) continue;  // respuesta corrupta
      int nd = len - 2;
      if (nd > maxDatos) nd = maxDatos;
      for (int k = 0; k < nd; k++) datos[k] = r[i + 5 + k];
      return nd;
    }
  }
  return -1;
}

bool ping(HardwareSerial &bus, uint8_t id) {
  return transaccion(bus, id, INST_PING, nullptr, 0, nullptr, 0) >= 0;
}

EstadoServo leerServo(HardwareSerial &bus, uint8_t id) {
  EstadoServo e = {false, 0, 0, 0, -1};
  uint8_t p[2] = {REG_POS, 8}, d[8];
  if (transaccion(bus, id, INST_READ, p, 2, d, 8) != 8) return e;
  int v = d[0] | (d[1] << 8);
  e.pos = (v & 0x8000) ? -(v & 0x7FFF) : v;  // bit 15 = signo
  e.volt = d[6] / 10.0f;
  e.temp = d[7];
  uint8_t p2[2] = {REG_PAR, 1}, t;
  if (transaccion(bus, id, INST_READ, p2, 2, &t, 1) == 1) e.par = t;
  e.ok = true;
  return e;
}

// Bus en el que respondió cada ID en el último escaneo (nullptr si en ninguno).
// Así la prueba muestra los servos aunque los buses estén cruzados, y avisa.
HardwareSerial *busDeId[21] = {nullptr};

void escanear() {
  Serial.println("Pines: DEL TX15/RX21 | TRAS TX17/RX18 | IMU SCK12 MOSI11 MISO13 CS10 INT14 | FSR DI4 DD5 TI1 TD2");
  HardwareSerial *buses[2] = {&busDel, &busTras};
  const char *nombres[2] = {"DEL (esperado 1-6) ", "TRAS (esperado 7-12)"};
  for (int id = 0; id <= 20; id++) busDeId[id] = nullptr;
  int cruzados = 0;
  for (int b = 0; b < 2; b++) {
    Serial.printf("Escaneo %s:", nombres[b]);
    int n = 0;
    for (int id = 0; id <= 20; id++) {
      if (ping(*buses[b], id)) {
        Serial.printf(" %d", id);
        n++;
        busDeId[id] = buses[b];
        bool esperadoDel = (id >= 1 && id <= 6);
        if ((b == 0) != esperadoDel) cruzados++;
      }
    }
    Serial.printf("  (%d servos)\n", n);
  }
  if (cruzados)
    Serial.printf("AVISO: %d servos responden en el bus contrario al del diseño. Abajo se leen en el bus donde respondieron.\n", cruzados);
}

// ================= IMU ICM-20948 por SPI =================
SPISettings ajustesImu(1000000, MSBFIRST, SPI_MODE0);
const uint8_t WHO_AM_I = 0x00, USER_CTRL = 0x03, PWR_MGMT_1 = 0x06, PWR_MGMT_2 = 0x07,
              INT_PIN_CFG = 0x0F, INT_ENABLE_1 = 0x11, ACCEL_XOUT_H = 0x2D, REG_BANK_SEL = 0x7F;
const uint8_t ACCEL_CONFIG = 0x14, BANCO_0 = 0x00, BANCO_2 = 0x20;  // ACCEL_CONFIG está en el banco 2
const float LSB_POR_G = 8192.0f;  // ±4 g
// Calibración del 16-11, en los ejes del chip: a = (leída - sesgo) / escala
const float SESGO[3] = {-0.4113f, -0.7461f, -0.0978f};
const float ESCALA[3] = {1.0014f, 1.0011f, 0.9948f};

bool imuOk = false;
volatile uint32_t pulsosInt = 0;
void IRAM_ATTR alPulsoInt() { pulsosInt++; }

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
  int buenos = 0;
  for (int i = 0; i < 5; i++) {
    if (imuLeer(WHO_AM_I) == 0xEA) buenos++;
    delay(10);
  }
  if (buenos < 5) return false;

  imuEscribir(PWR_MGMT_1, 0x80);  // reinicio
  delay(100);
  imuEscribir(PWR_MGMT_1, 0x01);  // despierta; USER_CTRL va después de despertarlo
  delay(50);
  imuEscribir(USER_CTRL, 0x10);    // solo SPI
  imuEscribir(PWR_MGMT_2, 0x00);
  imuEscribir(INT_PIN_CFG, 0x00);
  imuEscribir(INT_ENABLE_1, 0x01);
  imuEscribir(REG_BANK_SEL, BANCO_2);
  uint8_t cfg = imuLeer(ACCEL_CONFIG);
  imuEscribir(ACCEL_CONFIG, (cfg & ~0x06) | (1 << 1));  // ACCEL_FS_SEL = 1: ±4 g
  bool fsOk = ((imuLeer(ACCEL_CONFIG) >> 1) & 0x03) == 1;
  imuEscribir(REG_BANK_SEL, BANCO_0);
  delay(50);
  attachInterrupt(digitalPinToInterrupt(IMU_INT), alPulsoInt, RISING);
  return fsOk && imuLeer(USER_CTRL) == 0x10;
}

// Promedia n lecturas y devuelve aceleración [g] y giro [grados/s] en el marco
// del cuerpo, y la temperatura.
void leerImu(int n, float a[3], float g[3], float &temp) {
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
    delay(1);
  }
  float ac[3], gc[3];
  for (int i = 0; i < 3; i++) {
    ac[i] = sa[i] / n;
    gc[i] = sg[i] / n;
  }
  // Chip -> cuerpo (montaje del 16-11): x = -Y, y = X, z = Z
  a[0] = -ac[1]; a[1] = ac[0]; a[2] = ac[2];
  g[0] = -gc[1]; g[1] = gc[0]; g[2] = gc[2];
  temp = st / n;
}

// ================= FSR =================
int leerFsr(int pin) {
  uint32_t s = 0;
  for (int k = 0; k < 16; k++) s += analogReadMilliVolts(pin);
  return s / 16;
}

// Diagnóstico del divisor: lee el FSR con la resistencia interna (~45 kΩ)
// hacia 3V3 o hacia GND. Con la de 10 kΩ a GND bien puesta y el pie en el
// aire: sin ≈ 0, arriba ≈ 0,6 V (10k contra 45k), abajo ≈ 0. Si la de 10 kΩ
// no llega a GND: arriba ≈ 3,1 V y abajo ≈ 0. Si el FSR está apretado (pocos
// kΩ): los tres altos y parecidos. Espera 30 ms por el condensador de 100 nF.
int leerFsrCon(int pin, int modo) {  // 0 sin, 1 hacia 3V3, 2 hacia GND
  gpio_num_t g = (gpio_num_t)pin;
  gpio_pullup_dis(g);
  gpio_pulldown_dis(g);
  if (modo == 1) gpio_pullup_en(g);
  if (modo == 2) gpio_pulldown_en(g);
  delay(30);
  int v = leerFsr(pin);
  gpio_pullup_dis(g);
  gpio_pulldown_dis(g);
  return v;
}

// ================= Programa =================
uint32_t tAnterior = 0, pulsosAnterior = 0, bloque = 0;

void setup() {
  Serial.begin(115200);
  uint32_t t = millis();
  while (!Serial && millis() - t < 3000) delay(10);

  busDel.begin(1000000, SERIAL_8N1, DEL_RX, DEL_TX);
  busTras.begin(1000000, SERIAL_8N1, TRAS_RX, TRAS_TX);
  imuOk = iniciarImu();
  tAnterior = millis();
  pulsosAnterior = pulsosInt;
}

void imprimirPata(const char *nombre, HardwareSerial &bus, int id0) {
  Serial.printf("%-4s", nombre);
  for (int id = id0; id < id0 + 3; id++) {
    EstadoServo e = leerServo(busDeId[id] ? *busDeId[id] : bus, id);
    if (e.ok)
      Serial.printf(" | %2d: pos %5d %5.1f V %3d C par %d", id, e.pos, e.volt, e.temp, e.par);
    else
      Serial.printf(" | %2d: sin respuesta                 ", id);
  }
  Serial.println();
}

void loop() {
  uint32_t ahora = millis();
  if (ahora - tAnterior < 1000) return;
  float porSegundo = (pulsosInt - pulsosAnterior) * 1000.0f / (ahora - tAnterior);
  tAnterior = ahora;
  pulsosAnterior = pulsosInt;

  Serial.printf("\n--- %lu s ---\n", (unsigned long)(ahora / 1000));
  if (bloque++ % 10 == 0) escanear();

  if (imuOk) {
    float a[3], g[3], temp;
    leerImu(20, a, g, temp);
    float modulo = sqrtf(a[0] * a[0] + a[1] * a[1] + a[2] * a[2]);
    float alabeo = atan2f(a[1], a[2]) * 57.2958f;
    float cabeceo = atan2f(-a[0], sqrtf(a[1] * a[1] + a[2] * a[2])) * 57.2958f;
    Serial.printf("IMU  a = (%+.3f %+.3f %+.3f) g  |a| %.3f | giro (%+.2f %+.2f %+.2f) grados/s | %.1f C | INT %.0f/s\n",
                  a[0], a[1], a[2], modulo, g[0], g[1], g[2], temp, porSegundo);
    Serial.printf("     alabeo %+.1f grados (+ = lado derecho abajo) | cabeceo %+.1f grados (+ = nariz abajo)\n",
                  alabeo, cabeceo);
  } else {
    Serial.println("IMU  NO RESPONDE (WHO_AM_I distinto de 0xEA o configuracion fallida). Revisa SCK12 MOSI11 MISO13 CS10 y 3V3.");
  }

  Serial.print("FSR ");
  for (int p = 0; p < 4; p++) Serial.printf(" | %s (GPIO%d) %4d mV", PIE_NOMBRE[p], PIE_PIN[p], leerFsr(PIE_PIN[p]));
  Serial.println();
  if (bloque % 5 == 1) {
    Serial.print("FSR divisor (sin / interna a 3V3 / interna a GND, mV)");
    for (int p = 0; p < 4; p++)
      Serial.printf(" | %s %d / %d / %d", PIE_NOMBRE[p], leerFsrCon(PIE_PIN[p], 0), leerFsrCon(PIE_PIN[p], 1),
                    leerFsrCon(PIE_PIN[p], 2));
    Serial.println();
  }

  imprimirPata("DI", busDel, 1);
  imprimirPata("DD", busDel, 4);
  imprimirPata("TI", busTras, 7);
  imprimirPata("TD", busTras, 10);
}
