// Pico / Pico 2, Arduino-Pico Earle Philhower. Монитор порта: 115200 бод.
// Задача опыта: вывести группы городов и троичную сумму, не меняя исходные данные.
// Только искусственные данные для проверки отчёта. Моторы не включаем.
const int CITY_COUNT = 9;
// Индекс 0 — город 1. Значение: 0 пусто, 1 одиночный груз, 2 стопка.
const int8_t initial[CITY_COUNT] = {2, 0, 1, 0, 2, 1, 0, 1, 2};

int32_t checksum(const int8_t* cities) {
  int32_t sum = 0;
  int32_t power = 1;  // Сначала 3^0, затем 3^1, 3^2 и так далее.
  for (int city = 0; city < CITY_COUNT; city++) {
    if (cities[city] < 0 || cities[city] > 2) {
      return -1;
    }
    sum += cities[city] * power;
    power *= 3;
  }
  return sum;
}

void printGroup(int blocks) {
  bool first = true;
  for (int city = 0; city < CITY_COUNT; city++) {
    if (initial[city] == blocks) {
      if (!first) {
        Serial.print(',');
      }
      Serial.print(city + 1);  // Человеку выводим номер 1..9, а не индекс 0..8.
      first = false;
    }
  }
  Serial.println();
}

void setup() {
  Serial.begin(115200);
}

void loop() {
  Serial.print("Stacks: ");
  printGroup(2);
  Serial.print("Single loads: ");
  printGroup(1);
  int32_t sum = checksum(initial);
  Serial.print("Checksum: ");
  Serial.println(sum);
  delay(1000);
}
