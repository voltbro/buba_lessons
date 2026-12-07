// Pico / Pico 2, Arduino-Pico Earle Philhower. Монитор порта: 115200 бод.
// Задача опыта: перевести ADC в напряжение и приблизительное расстояние; проверить модель линейкой.
// Sharp GP2Y0A21YK0F (10..80 см): OUT X6.3 / GP26, VCC X20 +5 В, GND X10.
// X7 даёт 3.3 В: для питания этого Sharp не подходит. ADC только 0..3.3 В.
const int SHARP_GPIO = 26;           // Аналоговый выход дальномера.
const float ADC_REFERENCE_V = 3.3f;  // Номинальное опорное напряжение, В.
const int TABLE_SIZE = 8;
// Приблизительная типовая кривая, НЕ калибровка конкретного экземпляра.
// После измерений замените VOLTAGE_V средними напряжениями своего датчика.
const float DISTANCE_CM[TABLE_SIZE] = {10, 15, 20, 30, 40, 50, 60, 80};
const float VOLTAGE_V[TABLE_SIZE] = {2.35f, 1.65f, 1.30f, 0.92f, 0.73f, 0.60f, 0.50f, 0.40f};

float distanceCm(float voltageV) {
  // Таблица должна убывать, иначе интерполяция не имеет смысла.
  for (int index = 0; index < TABLE_SIZE - 1; index++) {
    if (VOLTAGE_V[index] <= VOLTAGE_V[index + 1]) {
      return -1;
    }
  }
  for (int index = 0; index < TABLE_SIZE - 1; index++) {
    if (voltageV <= VOLTAGE_V[index] && voltageV >= VOLTAGE_V[index + 1]) {
      // Доля между напряжениями: 0 на ближней опоре, 1 на дальней.
      // Например, 2.00 В между 2.35 и 1.65 В даёт part=0.5.
      float part = (voltageV - VOLTAGE_V[index]) / (VOLTAGE_V[index + 1] - VOLTAGE_V[index]);
      // Напряжение ближе к линейной зависимости от 1/d, чем от d.
      float inverseNear = 1.0f / DISTANCE_CM[index];
      float inverseFar = 1.0f / DISTANCE_CM[index + 1];
      // Интерполируем 1/d, затем вернёмся к d. Для 10 и 15 см при part=0.5
      // получим (1/10+1/15)/2, обратная величина которого равна 12 см.
      float inverseDistance = inverseNear + part * (inverseFar - inverseNear);
      return 1.0f / inverseDistance;
    }
  }
  return -1;  // Вне таблицы: это не ноль сантиметров.
}

void setup() {
  Serial.begin(115200);
  // По умолчанию ADC возвращает 0..1023 (10 бит).
  // Выбираем 12 бит: 0..4095, как при калибровке в уроке 01.6.
  analogReadResolution(12);
}

void loop() {
  int raw = analogRead(SHARP_GPIO);
  float voltageV = raw * ADC_REFERENCE_V / 4095;
  float distance = distanceCm(voltageV);
  Serial.print("ADC: ");
  Serial.print(raw);
  Serial.print(" V: ");
  Serial.print(voltageV, 2);
  if (distance < 0) {
    Serial.println("; outside table");
  } else {
    Serial.print("; approx cm: ");
    Serial.println(distance, 1);
  }
  delay(100);
}
// Ближе 10 см показания неоднозначны: число не доказывает, что цель далеко.
