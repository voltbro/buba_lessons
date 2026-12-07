// Pico / Pico 2, Arduino-Pico Earle Philhower. Монитор порта: 115200 бод.
// Задача опыта: из времени Echo получить сантиметры; отдельно обозначить отсутствие достоверного эха.
// HC-SR04: +5 В от X20, общий GND. XS2 замкнута, XS1 разомкнута.
// Echo идёт через делитель платы: нельзя подавать 5 В прямо на GPIO Pico.
const int TRIGGER = 8;                        // GP8 / X15.5: выход запуска датчика.
const int ECHO = 9;                           // GP9 / X15.6: вход импульса Echo после делителя.
const unsigned long ECHO_TIMEOUT_US = 25000;  // Предельное ожидание, мкс.

void beginUltrasonic() {
  pinMode(TRIGGER, OUTPUT);
  digitalWrite(TRIGGER, LOW);
  pinMode(ECHO, INPUT);
}

float distanceCm() {
  digitalWrite(TRIGGER, LOW);
  delayMicroseconds(3);
  digitalWrite(TRIGGER, HIGH);
  delayMicroseconds(10);
  digitalWrite(TRIGGER, LOW);

  unsigned long durationUs = pulseIn(ECHO, HIGH, ECHO_TIMEOUT_US);
  if (durationUs == 0) {
    return -1;  // Тайм-аут: расстояние неизвестно, а не равно нулю.
  }
  // 0.0343 см/мкс — скорость звука; путь до цели и обратно делим на 2.
  float distance = durationUs * 0.0343f / 2;
  if (distance < 2 || distance > 400) {
    return -1;  // За пределами принятого рабочего диапазона датчика.
  }
  return distance;
}

void setup() {
  Serial.begin(115200);
  beginUltrasonic();
}

void loop() {
  float distance = distanceCm();
  if (distance < 0) {
    Serial.println("No valid echo");
  } else {
    Serial.print("Distance cm: ");
    Serial.println(distance, 1);
  }
  delay(100);  // Между запусками больше 65 мс.
}
