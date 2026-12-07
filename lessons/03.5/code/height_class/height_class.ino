// Pico / Pico 2, Arduino-Pico Earle Philhower. Монитор порта: 115200 бод.
// Задача опыта: из расстояния вниз оценить высоту и принять класс только в пределах допуска.
// Датчик смотрит ВНИЗ из неподвижной точки. Моторы не включаем.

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

// Учебная геометрия. Измерьте свои значения перед опытом.
const float EMPTY_DISTANCE_CM = 35;  // От датчика до пустого поля, см.
const float BLOCK_HEIGHT_CM = 5;     // Высота одного кубика, см.
const float TOLERANCE_CM = 1.5f;     // Допустимое отличие от класса, см.
const int MAX_BLOCKS = 3;
const int SAMPLES = 5;

float medianDistanceCm() {
  float sorted[SAMPLES];
  bool allValid = true;
  for (int index = 0; index < SAMPLES; index++) {
    sorted[index] = distanceCm();
    if (sorted[index] < 0) {
      allValid = false;
    }
    delay(65);
  }
  if (!allValid) {
    return -1;  // В этом опыте требуем все пять достоверных измерений.
  }
  for (int pass = 0; pass < SAMPLES - 1; pass++) {
    for (int index = 0; index < SAMPLES - 1 - pass; index++) {
      if (sorted[index] > sorted[index + 1]) {
        float saved = sorted[index];
        sorted[index] = sorted[index + 1];
        sorted[index + 1] = saved;
      }
    }
  }
  return sorted[SAMPLES / 2];
}

int classify(float distance) {
  if (distance < 0) {
    return -1;
  }
  // Только для взгляда вниз: было до пола 35 см, стало до верха 30 — высота 5.
  float heightCm = EMPTY_DISTANCE_CM - distance;
  int bestClass = -1;
  float bestErrorCm = TOLERANCE_CM;
  for (int blocks = 0; blocks <= MAX_BLOCKS; blocks++) {
    float expectedCm = blocks * BLOCK_HEIGHT_CM;
    // Близость проверяем в сантиметрах. Не выбираем класс вне допуска,
    // даже если среди остальных этот оказался самым близким.
    float errorCm = abs(heightCm - expectedCm);
    if (errorCm <= bestErrorCm) {
      bestErrorCm = errorCm;
      bestClass = blocks;
    }
  }
  return bestClass;  // 0..3 кубика, либо -1: класс не определён.
}

void setup() {
  Serial.begin(115200);
  beginUltrasonic();
}

void loop() {
  float distance = medianDistanceCm();
  int blocks = classify(distance);
  Serial.print("Distance cm: ");
  Serial.print(distance, 1);
  if (blocks < 0) {
    Serial.println("; class unknown");
  } else {
    Serial.print("; blocks: ");
    Serial.println(blocks);
  }
  delay(200);
}
