// Pico / Pico 2, Arduino-Pico Earle Philhower. Монитор порта: 115200 бод.
// Задача опыта: проверить сборку, загрузку и выполнение по LED и строкам счётчика; внешние узлы не нужны.
// Внешние устройства не нужны. Эти include проверяют наличие штатных библиотек.
#include <SPI.h>
#include <Servo.h>
#include <Wire.h>

unsigned long step = 0;
bool ledOn = false;

void setup() {
  pinMode(LED_BUILTIN, OUTPUT);  // Встроенный светодиод Pico без Wi-Fi.
  Serial.begin(115200);
  delay(1500);  // Даём USB-порту время появиться на компьютере.
  Serial.println("Hello, robot!");
}

void loop() {
  ledOn = !ledOn;
  digitalWrite(LED_BUILTIN, ledOn);
  step++;
  Serial.print("Step: ");
  Serial.println(step);
  delay(1000);
}
