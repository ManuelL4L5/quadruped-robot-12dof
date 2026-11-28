// Telemetría del cuadrúpedo para el panel de la Pi (17-11). SOLO LECTURA: no mueve nada.
//
// Manda por el USB nativo una línea de texto por mensaje, con los campos
// separados por espacios (t = millis() del ESP32):
//   F t mvDI mvDD mvTI mvTD             FSR en mV, 50 Hz (promedio de 8 lecturas)
//   I t ax ay az gx gy gz temp          IMU calibrada en el marco del cuerpo (g, grados/s, C), 50 Hz
//   S t id pos volt temp par            un servo cada 20 ms, en rotación (cada uno a ~4 Hz);
//                                       si no responde: pos = -9999
//   B t bus id id id ...                escaneo de los IDs 0-20 (bus = DEL o TRAS), al arrancar y al recibir 'E'
//   M texto                             mensajes
// Es el lado de lectura del protocolo serie del firmware final.
//
// A los servos solo les manda PING (0x01) y READ (0x02): transaccion() rechaza
// cualquier otra instrucción.
//
// Compilar: arduino-cli compile --fqbn esp32:esp32:esp32s3:CDCOnBoot=cdc --output-dir <carpeta> telemetria
// Grabar en la Pi: ~/ra_cuadrupedo/pi/grabar_esp32.sh <carpeta>
// Ver: ~/ra_cuadrupedo/pi/panel_esp32.py  y abrir http://<ip de la Pi>:8080

#include <SPI.h>

// ================= Pines (cableado del 17-11) =================
const int DEL_TX = 15, DEL_RX = 21;    // UART1 -> adaptador A2: bus DEL (DI + DD, IDs 1-6)
const int TRAS_TX = 17, TRAS_RX = 18;  // UART2 -> adaptador A3: bus TRAS (TI + TD, IDs 7-12)
const int IMU_SCK = 12, IMU_MOSI = 11, IMU_MISO = 13, IMU_CS = 10, IMU_INT = 14;
const int PIE_PIN[4] = {4, 5, 1, 2};   // DI, DD, TI, TD (ADC1)

// ================= Servos: protocolo Feetech STS a 1 Mbps =================
HardwareSerial &busDel = Serial1;
HardwareSerial &busTras = Serial2;
const uint8_t INST_PING = 0x01, INST_READ = 0x02;
const uint8_t REG_PAR = 0x28, REG_POS = 0x38;

uint8_t sumaChk(const uint8_t *p, int n) {
  uint8_t s = 0;
  for (int i = 2; i < n; i++) s += p[i];
  return (uint8_t)~s;
}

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

HardwareSerial &busDeServo(int id) { return id <= 6 ? busDel : busTras; }

void escanear() {
  HardwareSerial *buses[2] = {&busDel, &busTras};
  const char *nombres[2] = {"DEL", "TRAS"};
  for (int b = 0; b < 2; b++) {
    Serial.printf("B %lu %s", (unsigned long)millis(), nombres[b]);
    for (int id = 0; id <= 20; id++)
      if (transaccion(*buses[b], id, INST_PING, nullptr, 0, nullptr, 0) >= 0) Serial.printf(" %d", id);
    Serial.println();
  }
}

void enviarServo(int id) {
  uint8_t p[2] = {REG_POS, 8}, d[8];
  HardwareSerial &bus = busDeServo(id);
  if (transaccion(bus, id, INST_READ, p, 2, d, 8) != 8) {
    Serial.printf("S %lu %d -9999 0 0 -1\n", (unsigned long)millis(), id);
    return;
  }
  int v = d[0] | (d[1] << 8);
  int pos = (v & 0x8000) ? -(v & 0x7FFF) : v;
  uint8_t p2[2] = {REG_PAR, 1}, t;
  int par = transaccion(bus, id, INST_READ, p2, 2, &t, 1) == 1 ? t : -1;
  Serial.printf("S %lu %d %d %.1f %d %d\n", (unsigned long)millis(), id, pos, d[6] / 10.0f, d[7], par);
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
  busDel.begin(1000000, SERIAL_8N1, DEL_RX, DEL_TX);
  busTras.begin(1000000, SERIAL_8N1, TRAS_RX, TRAS_TX);
  imuOk = iniciarImu();
  delay(500);
  Serial.printf("M telemetria v1 | IMU %s | DEL TX15/RX21 | TRAS TX17/RX18 | FSR DI4 DD5 TI1 TD2\n",
                imuOk ? "ok" : "NO RESPONDE");
  escanear();
  tCiclo = millis();
}

void loop() {
  while (Serial.available()) {
    char c = Serial.read();
    if (c == 'E') escanear();
    if (c == 'V')
      Serial.printf("M telemetria v1 | IMU %s\n", imuOk ? "ok" : "NO RESPONDE");
  }
  if (millis() - tCiclo < 20) return;
  tCiclo += 20;
  if (millis() - tCiclo > 200) tCiclo = millis();  // si se atrasó mucho, no recuperar a ráfagas

  Serial.printf("F %lu %d %d %d %d\n", (unsigned long)millis(), leerFsr(PIE_PIN[0]), leerFsr(PIE_PIN[1]),
                leerFsr(PIE_PIN[2]), leerFsr(PIE_PIN[3]));
  if (imuOk) enviarImu();
  enviarServo(siguienteServo);
  siguienteServo = siguienteServo % 12 + 1;
}
