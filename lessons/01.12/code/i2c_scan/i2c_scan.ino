// Pico / Pico 2, Arduino-Pico Earle Philhower. Монитор порта: 115200 бод.
// Задача опыта: проверить ответ устройства на адресе; это ещё не проверка изображения OLED.
// OLED на штатном месте A3: SDA GP4, SCL GP5, питание 3.3 В.
// Только штатная Wire.h. Подтяжки SDA/SCL должны идти к 3.3 В.
#include <Wire.h>
const int SDA_GPIO = 4;  // Данные I2C.
const int SCL_GPIO = 5;  // Тактовый сигнал I2C.

void setup() {
  Serial.begin(115200);
  Wire.setSDA(SDA_GPIO);  // Выводы задаём до Wire.begin().
  Wire.setSCL(SCL_GPIO);
  Wire.begin();
}

void loop() {
  for (int address = 0x08; address <= 0x77; address++) {
    Wire.beginTransmission(address);
    int status = Wire.endTransmission();
    if (status == 0) {
      Serial.print("Found I2C address: 0x");
      Serial.println(address, HEX);
    }
  }
  Serial.println("Scan finished");
  delay(2000);
}
