// Pico / Pico 2, Arduino-Pico Earle Philhower. Монитор порта: 115200 бод.
// Задача опыта: сопоставить два канала ADC с поверхностью под каждым датчиком до выбора порогов.
// OUT: левый датчик GP27 / A1 / X6.2, правый GP28 / A2 / X6.1.
// Питание по паспорту модуля; общий GND; OUT только 0..3.3 В.
const int LINE_LEFT = 27;   // Аналоговый выход левого датчика.
const int LINE_RIGHT = 28;  // Аналоговый выход правого датчика.

void setup() {
  Serial.begin(115200);
  // По умолчанию analogRead() возвращает 0..1023 (10 бит).
  // Переключаемся на 12 бит: 0..4095, как в следующих примерах калибровки.
  analogReadResolution(12);
}

void loop() {
  int left = analogRead(LINE_LEFT);
  int right = analogRead(LINE_RIGHT);
  Serial.print("L: ");
  Serial.print(left);
  Serial.print(" R: ");
  Serial.println(right);
  delay(200);
}
