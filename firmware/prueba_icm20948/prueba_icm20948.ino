// Prueba rápida del ICM-20948 (placa CJMCU-20948) por SPI en el ESP32-S3.
//
// Conexión (bus SPI2 asignado el 15-11):
//   Módulo   ESP32-S3
//   VCC      3V3 (nunca 5 V: la placa no tiene regulador)
//   GND      GND
//   SCL      GPIO12  (SCK)
//   SDA      GPIO11  (MOSI)
//   AD0      GPIO13  (MISO)
//   nCS      GPIO10  (CS)
//   INT      GPIO14
//   FSY      GND
//   ACL, ADA sin conectar
//
// IDE de Arduino: placa «ESP32S3 Dev Module», USB-C marcado COM/UART,
// monitor serie a 115200.
//
// Qué debe salir: WHO_AM_I = 0xEA. Con el módulo quieto, el giro cerca de
// 0 grados/s; al girarlo, el giro cambia. La columna INT cuenta los pulsos
// del pin INT por segundo. La aceleración sale sin corregir: este chip tiene
// sesgos de −0,41 g en X y −0,75 g en Y (calibración del 16-11 en
// RA-Proyecto-Pruebas-Banco), así que |a| no da 1 g hasta corregirla.

#include <SPI.h>

const int PIN_SCK = 12, PIN_MISO = 13, PIN_MOSI = 11, PIN_CS = 10, PIN_INT = 14;

// 1 MHz para la prueba con cables sueltos (el chip admite hasta 7 MHz).
SPISettings ajustes(1000000, MSBFIRST, SPI_MODE0);

// Registros del banco 0 (REG_BANK_SEL existe en todos los bancos).
const uint8_t WHO_AM_I = 0x00, USER_CTRL = 0x03, PWR_MGMT_1 = 0x06,
              PWR_MGMT_2 = 0x07, INT_PIN_CFG = 0x0F, INT_ENABLE_1 = 0x11,
              ACCEL_XOUT_H = 0x2D, REG_BANK_SEL = 0x7F;
// Banco 2: ACCEL_CONFIG, con ACCEL_FS_SEL en los bits 2:1.
const uint8_t ACCEL_CONFIG = 0x14, BANCO_0 = 0x00, BANCO_2 = 0x20;
const uint8_t ID_ICM20948 = 0xEA;

// Escala del acelerómetro: 0 = ±2 g, 1 = ±4 g, 2 = ±8 g, 3 = ±16 g.
// Desde el 16-11 va en ±4 g: con el sesgo de −0,75 g del eje Y, ±2 g satura
// a solo −1,25 g reales.
const uint8_t ACCEL_FS = 1;
const float LSB_POR_G = 16384.0f / (1 << ACCEL_FS);

volatile uint32_t pulsosInt = 0;
void IRAM_ATTR alPulsoInt() { pulsosInt++; }

bool idCorrecto = false;
uint32_t tAnterior = 0, pulsosAnterior = 0;

void leerRegs(uint8_t reg, uint8_t *buf, size_t n) {
  SPI.beginTransaction(ajustes);
  digitalWrite(PIN_CS, LOW);
  SPI.transfer(reg | 0x80);  // bit 7 en 1: lectura
  for (size_t i = 0; i < n; i++) buf[i] = SPI.transfer(0x00);
  digitalWrite(PIN_CS, HIGH);
  SPI.endTransaction();
}

uint8_t leerReg(uint8_t reg) {
  uint8_t v;
  leerRegs(reg, &v, 1);
  return v;
}

void escribirReg(uint8_t reg, uint8_t valor) {
  SPI.beginTransaction(ajustes);
  digitalWrite(PIN_CS, LOW);
  SPI.transfer(reg & 0x7F);  // bit 7 en 0: escritura
  SPI.transfer(valor);
  digitalWrite(PIN_CS, HIGH);
  SPI.endTransaction();
}

void setup() {
  Serial.begin(115200);
  delay(1500);
  Serial.println();
  Serial.println("=== Prueba del ICM-20948 por SPI ===");

  pinMode(PIN_CS, OUTPUT);
  digitalWrite(PIN_CS, HIGH);
  pinMode(PIN_INT, INPUT);
  SPI.begin(PIN_SCK, PIN_MISO, PIN_MOSI, PIN_CS);

  // Una transferencia con CS en alto deja el reloj en su nivel de reposo
  // antes de la primera transacción real.
  SPI.beginTransaction(ajustes);
  SPI.transfer(0x00);
  SPI.endTransaction();
  delay(100);

  escribirReg(REG_BANK_SEL, 0x00);
  int buenos = 0;
  uint8_t id = 0;
  for (int i = 0; i < 5; i++) {
    id = leerReg(WHO_AM_I);
    Serial.printf("WHO_AM_I = 0x%02X\n", id);
    if (id == ID_ICM20948) buenos++;
    delay(20);
  }

  if (buenos == 5) {
    Serial.println("OK: responde el ICM-20948 (0xEA).");
    idCorrecto = true;
  } else if (buenos > 0) {
    Serial.println("INESTABLE: responde solo a veces. Revisa las soldaduras y acorta los cables.");
  } else if (id == 0x00 || id == 0xFF) {
    Serial.println("NO RESPONDE. Revisa en este orden:");
    Serial.println("  1. 3,3 V entre VCC y GND del modulo (con el multimetro).");
    Serial.println("  2. nCS -> GPIO10.");
    Serial.println("  3. SCL -> GPIO12 y SDA -> GPIO11 (que no esten cruzados).");
    Serial.println("  4. AD0 -> GPIO13.");
  } else {
    Serial.println("VALOR INESPERADO: revisa que SCL y SDA no esten cruzados y que AD0 vaya al GPIO13.");
  }
  if (!idCorrecto) {
    Serial.println("Prueba detenida. Corrige y pulsa RST en el ESP32.");
    return;
  }

  escribirReg(PWR_MGMT_1, 0x80);   // reinicio del chip
  delay(100);
  escribirReg(PWR_MGMT_1, 0x01);   // despierta, reloj automático
  delay(50);
  // Tras el reinicio el chip queda dormido e ignora esta escritura (USER_CTRL
  // leía 0x00 el 16-11), así que va después de despertarlo.
  escribirReg(USER_CTRL, 0x10);    // I2C_IF_DIS: solo SPI
  escribirReg(PWR_MGMT_2, 0x00);   // acelerómetro y giróscopo encendidos
  escribirReg(INT_PIN_CFG, 0x00);  // INT activo en alto, push-pull, pulso de 50 us
  escribirReg(INT_ENABLE_1, 0x01); // un pulso en INT con cada dato nuevo

  // Escala del acelerómetro: se cambian solo los bits 2:1 de ACCEL_CONFIG,
  // para no tocar el filtro que trae por defecto.
  escribirReg(REG_BANK_SEL, BANCO_2);
  uint8_t cfgAntes = leerReg(ACCEL_CONFIG);
  escribirReg(ACCEL_CONFIG, (cfgAntes & ~0x06) | (ACCEL_FS << 1));
  uint8_t cfgDespues = leerReg(ACCEL_CONFIG);
  escribirReg(REG_BANK_SEL, BANCO_0);
  delay(50);
  Serial.printf("Tras el reinicio: WHO_AM_I = 0x%02X, PWR_MGMT_1 = 0x%02X (esperado 0x01), USER_CTRL = 0x%02X (esperado 0x10)\n",
                leerReg(WHO_AM_I), leerReg(PWR_MGMT_1), leerReg(USER_CTRL));
  Serial.printf("ACCEL_CONFIG: 0x%02X -> 0x%02X (ACCEL_FS_SEL = %d; esperado %d)\n",
                cfgAntes, cfgDespues, (cfgDespues >> 1) & 0x03, ACCEL_FS);

  attachInterrupt(digitalPinToInterrupt(PIN_INT), alPulsoInt, RISING);
  tAnterior = millis();
  pulsosAnterior = pulsosInt;

  Serial.printf("Escalas: +-%d g y +-250 grados/s.\n", 2 << ACCEL_FS);
  Serial.println("    ax     ay     az    |a| [g] |      gx      gy      gz [grados/s] | T [C] | INT [pulsos/s]");
}

void loop() {
  if (!idCorrecto) {
    delay(1000);
    return;
  }
  uint32_t ahora = millis();
  if (ahora - tAnterior < 500) return;

  uint32_t p = pulsosInt;
  float porSegundo = (p - pulsosAnterior) * 1000.0f / (ahora - tAnterior);
  tAnterior = ahora;
  pulsosAnterior = p;

  uint8_t b[14];
  leerRegs(ACCEL_XOUT_H, b, 14);  // aceleración (6 bytes), giro (6) y temperatura (2)
  int16_t v[7];
  for (int i = 0; i < 7; i++) v[i] = (int16_t)((b[2 * i] << 8) | b[2 * i + 1]);

  float ax = v[0] / LSB_POR_G, ay = v[1] / LSB_POR_G, az = v[2] / LSB_POR_G;
  float gx = v[3] / 131.0f, gy = v[4] / 131.0f, gz = v[5] / 131.0f;        // LSB/(grados/s) a +-250
  float t = v[6] / 333.87f + 21.0f;
  float a = sqrtf(ax * ax + ay * ay + az * az);

  Serial.printf("%6.3f %6.3f %6.3f  %6.3f  | %7.2f %7.2f %7.2f | %5.1f | %6.0f\n",
                ax, ay, az, a, gx, gy, gz, t, porSegundo);
}
