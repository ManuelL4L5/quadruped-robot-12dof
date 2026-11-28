// Diagnóstico del cableado del ICM-20948 (CJMCU-20948) en el ESP32-S3.
// Mismo cableado que prueba_icm20948. Corre una vez al arrancar (RST para repetir).
//
// 1) Lee cada pin con el pull-down y el pull-up internos del ESP32. Las
//    resistencias de la placa en SCL y SDA tiran a VCC: si el módulo tiene
//    tensión y esos cables llegan, esos pines leen 1 incluso con pull-down.
// 2) Prueba el chip por I2C (SDA = GPIO11, SCL = GPIO12, nCS en alto). Si
//    responde así, la alimentación, SCL y SDA están bien.
// 3) Prueba WHO_AM_I por SPI en modos 0 y 3, a 250 kHz y a 1 MHz.

#include <SPI.h>
#include <Wire.h>

const int PIN_SCK = 12, PIN_MISO = 13, PIN_MOSI = 11, PIN_CS = 10, PIN_INT = 14;
const int pines[] = {10, 11, 12, 13, 14};
const char *nombres[] = {"nCS (GPIO10)", "SDA (GPIO11)", "SCL (GPIO12)", "AD0 (GPIO13)", "INT (GPIO14)"};

void sondearPines() {
  Serial.println("1) Pines leidos con pull-down y con pull-up internos (1 = alto):");
  for (int i = 0; i < 5; i++) {
    pinMode(pines[i], INPUT_PULLDOWN);
    delay(5);
    int pd = digitalRead(pines[i]);
    pinMode(pines[i], INPUT_PULLUP);
    delay(5);
    int pu = digitalRead(pines[i]);
    pinMode(pines[i], INPUT);
    Serial.printf("   %-13s con pull-down: %d   con pull-up: %d\n", nombres[i], pd, pu);
  }
}

void probarI2C() {
  Serial.println("2) I2C con SDA = GPIO11, SCL = GPIO12 y nCS en alto:");
  pinMode(PIN_CS, OUTPUT);
  digitalWrite(PIN_CS, HIGH);
  pinMode(PIN_MISO, INPUT_PULLDOWN);  // AD0 bajo: direccion 0x68
  delay(10);
  Wire.begin(PIN_MOSI, PIN_SCK, 100000);
  int encontrados = 0;
  for (uint8_t dir = 1; dir < 127; dir++) {
    Wire.beginTransmission(dir);
    if (Wire.endTransmission() == 0) {
      encontrados++;
      Wire.beginTransmission(dir);
      Wire.write(0x00);
      Wire.endTransmission(false);
      int v = -1;
      if (Wire.requestFrom((int)dir, 1) == 1) v = Wire.read();
      Serial.printf("   responde 0x%02X; su registro 0x00 = 0x%02X\n", dir, v & 0xFF);
    }
  }
  if (encontrados == 0) Serial.println("   nadie responde por I2C");
  Wire.end();
}

uint8_t whoamiSPI(uint32_t hz, uint8_t modo) {
  SPISettings s(hz, MSBFIRST, modo);
  SPI.beginTransaction(s);  // deja el reloj en reposo con CS en alto
  SPI.transfer(0x00);
  SPI.endTransaction();
  SPI.beginTransaction(s);
  digitalWrite(PIN_CS, LOW);
  SPI.transfer(0x80);  // lectura del registro 0x00
  uint8_t v = SPI.transfer(0x00);
  digitalWrite(PIN_CS, HIGH);
  SPI.endTransaction();
  return v;
}

void probarSPI() {
  Serial.println("3) WHO_AM_I por SPI (esperado 0xEA):");
  pinMode(PIN_CS, OUTPUT);
  digitalWrite(PIN_CS, HIGH);
  SPI.begin(PIN_SCK, PIN_MISO, PIN_MOSI, PIN_CS);
  const uint32_t velocidades[] = {250000, 1000000};
  const uint8_t modos[] = {SPI_MODE0, SPI_MODE3};
  for (int m = 0; m < 2; m++) {
    for (int f = 0; f < 2; f++) {
      uint8_t v1 = whoamiSPI(velocidades[f], modos[m]);
      uint8_t v2 = whoamiSPI(velocidades[f], modos[m]);
      Serial.printf("   modo %d a %4lu kHz: 0x%02X 0x%02X\n", m == 0 ? 0 : 3,
                    (unsigned long)(velocidades[f] / 1000), v1, v2);
    }
  }
  SPI.end();
}

void setup() {
  Serial.begin(115200);
  delay(1500);
  Serial.println();
  Serial.println("=== Diagnostico del cableado del ICM-20948 ===");
  sondearPines();
  probarI2C();
  probarSPI();
  Serial.println("Fin del diagnostico.");
}

void loop() {}
