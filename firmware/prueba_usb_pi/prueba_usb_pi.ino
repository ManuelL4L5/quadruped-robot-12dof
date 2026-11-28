// Prueba de programación del ESP32-S3 desde la Raspberry Pi por el USB nativo.
//
// Se compila con la salida serie por el USB nativo (GPIO19/20), que en la Pi
// aparece como /dev/ttyACM0:
//   arduino-cli compile --fqbn esp32:esp32:esp32s3:CDCOnBoot=cdc ...
// y se graba desde la Pi con esptool por ese mismo puerto.
//
// Imprime cada segundo la fecha de compilación y el tiempo encendido. Si la
// Pi lee estas líneas por /dev/ttyACM0, el firmware nuevo quedó grabado: el
// sketch anterior (prueba_icm20948) imprimía por la UART0, no por el USB.

const char *COMPILADO = __DATE__ " " __TIME__;
uint32_t n = 0;

void setup() {
  Serial.begin(115200);
  delay(500);
}

void loop() {
  Serial.printf("Hola desde el ESP32-S3 | compilado %s | encendido %lu s | linea %lu\n",
                COMPILADO, (unsigned long)(millis() / 1000), (unsigned long)n++);
  delay(1000);
}
