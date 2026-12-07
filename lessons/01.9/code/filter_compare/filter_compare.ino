// Pico / Pico 2, Arduino-Pico Earle Philhower. Монитор порта: 115200 бод.
// Задача опыта: сравнить уменьшение шума и задержку настоящего изменения двумя фильтрами.
// Левый датчик линии: GP27 / A1 / X6.2. Общий GND, OUT только 0..3.3 В.
// Для Sharp из 01.7 замените SENSOR_GPIO на 26.
const int SENSOR_GPIO = 27;
const int WINDOW_SIZE = 5;  // Нечётное число отсчётов для медианы.
const float ALPHA = 0.25f;  // Доля нового значения в сглаживании, 0 < ALPHA <= 1.
int samples[WINDOW_SIZE];
int nextSample = 0;
float smoothed = 0;

int median() {
  int sorted[WINDOW_SIZE];
  for (int index = 0; index < WINDOW_SIZE; index++) {
    sorted[index] = samples[index];
  }
  // Сортируем копию простыми обменами, чтобы не менять историю измерений.
  for (int pass = 0; pass < WINDOW_SIZE - 1; pass++) {
    for (int index = 0; index < WINDOW_SIZE - 1 - pass; index++) {
      if (sorted[index] > sorted[index + 1]) {
        int saved = sorted[index];
        sorted[index] = sorted[index + 1];
        sorted[index + 1] = saved;
      }
    }
  }
  return sorted[WINDOW_SIZE / 2];  // Средний по порядку, не среднее арифметическое.
}

void setup() {
  Serial.begin(115200);
  // По умолчанию ADC возвращает 0..1023 (10 бит).
  // Выбираем 12 бит: 0..4095, как при калибровке в уроке 01.6.
  analogReadResolution(12);
  int first = analogRead(SENSOR_GPIO);
  for (int index = 0; index < WINDOW_SIZE; index++) {
    samples[index] = first;
  }
  smoothed = first;  // Начинаем с измерения, а не с искусственного нуля.
}

void loop() {
  int raw = analogRead(SENSOR_GPIO);
  samples[nextSample] = raw;
  nextSample++;
  if (nextSample == WINDOW_SIZE) {
    nextSample = 0;
  }
  smoothed += ALPHA * (raw - smoothed);
  int middle = median();

  // Подписи распознаются Serial Plotter как три отдельных графика.
  Serial.print("raw:");
  Serial.print(raw);
  Serial.print("\tmedian:");
  Serial.print(middle);
  Serial.print("\tsmoothed:");
  Serial.println(smoothed, 1);
  delay(40);
}
