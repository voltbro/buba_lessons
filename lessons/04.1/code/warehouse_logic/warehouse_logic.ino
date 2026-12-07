// Pico / Pico 2, Arduino-Pico Earle Philhower. Монитор порта: 115200 бод.
// Задача опыта: проверить итоговую чётность по исходной расстановке отдельно от движения.
// Только вычисления на искусственных данных: моторы и датчики не используются.
const bool SENIOR_CLASSES = false;  // false: 9 класс, true: 10–11 классы.
const int ZONE_COUNT = 10;
// Индекс — номер зоны 0..9; значение — число кубиков. -1 означает неизвестность.
const int8_t initial[ZONE_COUNT] = {0, 1, 2, 1, 0, 2, 1, 2, 0, 1};

int resultMask(const int8_t* zones, bool senior) {
  int lastClass = 2;
  int firstClass = 0;
  if (senior) {
    lastClass = 3;
    firstClass = 1;
  }
  int sums[4] = {0, 0, 0, 0};  // Сумма номеров зон для каждого класса.
  for (int zone = 0; zone < ZONE_COUNT; zone++) {
    int blocks = zones[zone];
    if (blocks < 0 || blocks > lastClass) {
      return -1;
    }
    sums[blocks] += zone;
  }

  int mask = 0;
  // Три бита: классы 0/1/2 для 9 класса или 1/2/3 для старших.
  for (int bit = 0; bit < 3; bit++) {
    int blocks = firstClass + bit;
    bool odd = sums[blocks] % 2 != 0;
    if (odd) {
      mask |= 1 << bit;  // Включаем бит, если сумма нечётная.
    }
  }
  return mask;
}

void setup() {
  Serial.begin(115200);
}

void loop() {
  int mask = resultMask(initial, SENIOR_CLASSES);
  if (mask < 0) {
    Serial.println("Unknown or invalid zone");
  } else {
    Serial.print("Mask: ");
    Serial.println(mask);
  }
  delay(1000);
}
