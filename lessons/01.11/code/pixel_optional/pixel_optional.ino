// Pico / Pico 2, Arduino-Pico Earle Philhower. Монитор порта: 115200 бод.
// Задача опыта: показать передачу буфера цветов адресным LED; нужны питание и библиотека.
// Дополнительный домашний пример: установите Adafruit NeoPixel.
// Плата 5.2.1G: 8 RGB на GP22. Нужна работающая линия питания +5 В.
// Для другой цепочки проверьте число пикселей и порядок каналов.
#include <Adafruit_NeoPixel.h>
const int LED_GPIO = 22;  // Управление DIN встроенной адресной цепочки.
const int LED_COUNT = 8;
Adafruit_NeoPixel pixels(LED_COUNT, LED_GPIO, NEO_GRB + NEO_KHZ800);

void setup() {
  pixels.begin();
  pixels.clear();
  pixels.show();  // Изменение буфера само по себе не меняет цвет LED.
}

void loop() {
  // Низкая яркость: 20 из 255 на зелёном канале каждого пикселя.
  for (int index = 0; index < LED_COUNT; index++) {
    pixels.setPixelColor(index, 0, 20, 0);
  }
  pixels.show();
  delay(500);
  pixels.clear();
  pixels.show();
  delay(500);
}
