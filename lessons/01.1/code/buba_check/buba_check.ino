// Проверяем доступность всех трёх регламентных библиотек.
#include <Servo.h>
#include <Wire.h>
#include <SPI.h>

void setup() {
    pinMode(LED_BUILTIN, OUTPUT);
    Serial.begin(115200);
}

void loop() {
    static unsigned long n = 0;
    digitalWrite(LED_BUILTIN, !digitalRead(LED_BUILTIN));
    Serial.print("BUBA: ");
    Serial.println(n++);
    delay(500);
}
