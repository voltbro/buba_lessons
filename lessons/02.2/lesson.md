# Урок 02.2. Измерение скорости вращения колёс

ВсОШ по робототехнике, сезон 2026/27.

## 1. Какую задачу решаем

Одинаковый ШИМ в 02.1 не гарантировал одинаковое вращение. Чтобы исправлять разницу, нужно измерять скорость. Энкодер уже выдаёт число отсчётов, но само число не является скоростью: 1000 отсчётов могли накопиться и за секунду, и за минуту.

Нужно узнать **изменение счётчика за измеренное время**, а затем связать его с оборотами и метрами. В этом опыте моторы не включаем: медленно вращаем колёса рукой, если редукторы это допускают. Цель — проверить вычисление до включения регулятора.

## 2. Как будем решать

### От отсчётов к оборотам

Из 01.4 берём `TICKS_LEFT` и `TICKS_RIGHT` — отсчёты x4 за полный оборот. Пусть для условного колеса N=1000. Если за интервал счёт изменился на 200, колесо прошло `200/1000 = 0,2` оборота.

Если на это ушло 0,2 с, вращение составляет `0,2/0,2 = 1` оборот в секунду, или 60 об/мин. Общая формула: `rpm = 60 * deltaTicks / (N * elapsedS)`. Знак оставляем: вращение назад должно дать отрицательную скорость.

### От оборотов к линейной скорости

За оборот колесо без проскальзывания проходит длину окружности `π * D`. При диаметре 0,063 м это примерно 0,198 м. Один оборот в секунду соответствует примерно 0,198 м/с.

В коде сначала функция расстояния переводит приращение отсчётов в метры, затем делим путь на фактическое время в секундах. Имена `speedLeftMps` и `speedRightMps` специально содержат единицы: их нельзя без пересчёта сравнивать с заданием в об/мин.

### Почему измеряем время, а не подставляем 0,1

Будем рассчитывать скорость примерно каждые 100 мс. Но чтение, печать и другие действия тоже занимают время. Поэтому `SAMPLE_MS` задаёт минимальный интервал, а в формулу идёт реальная разность `nowMs - previousMs`, умноженная на 0,001.

Чем короче окно, тем быстрее реакция, но сильнее влияние одного отсчёта. При N=1000 и окне 0,1 с один отсчёт соответствует 0,6 об/мин. При окне 0,05 с — уже 1,2 об/мин. Длинное окно уменьшает эту ступеньку, но позднее замечает изменение скорости.

![Счётчик и оценка скорости](assets/principle.svg)

## 3. Программа и её разбор

### Частота вращения и линейная скорость

[Скачать скетч `wheel_speed.ino`](code/wheel_speed/wheel_speed.ino). Откройте его в Arduino IDE с выбранной платой из урока 01.1.

```cpp
// Pico / Pico 2, Arduino-Pico Earle Philhower. Монитор порта: 115200 бод.
// Задача опыта: получить об/мин и м/с по приращению счётчика за фактически измеренное время.
// Вращайте колёса рукой. Эта программа моторы не включает.

// Энкодеры штатных моторов: левый через X1, правый через X2.
const int LEFT_A = 2;               // GP2: канал A левого энкодера.
const int LEFT_B = 3;               // GP3: канал B левого энкодера.
const int RIGHT_A = 6;              // GP6: канал A правого энкодера.
const int RIGHT_B = 7;              // GP7: канал B правого энкодера.
const int ENCODER_LEFT_SIGN = 1;    // Подберите в 01.4: вперёд счёт растёт.
const int ENCODER_RIGHT_SIGN = -1;  // Это настройки примера, не измерение.
volatile int32_t countLeft = 0;     // volatile: значение меняется в IRQ.
volatile int32_t countRight = 0;
volatile uint8_t previousLeftState = 0;
volatile uint8_t previousRightState = 0;

// Счёт x4: учитываем оба фронта A и B, как во всём нашем курсе.
// Строка — прежнее состояние AB, столбец — новое: 00, 01, 10, 11.
// +1 и -1 — шаг в разных направлениях; 0 — нет шага или неверный переход.
const int8_t ENCODER_STEP[16] = {
    0,
    1,
    -1,
    0,  // Из 00.
    -1,
    0,
    0,
    1,  // Из 01.
    1,
    0,
    0,
    -1,  // Из 10.
    0,
    -1,
    1,
    0  // Из 11.
};

uint8_t readEncoderState(int pinA, int pinB) {
  int channelA = digitalRead(pinA);
  int channelB = digitalRead(pinB);
  return channelA * 2 + channelB;  // Два бита AB как число 0..3.
}

// В прерываниях только читаем входы и обновляем счётчики.
void leftEncoderEdge() {
  uint8_t state = readEncoderState(LEFT_A, LEFT_B);
  // В каждой строке таблицы четыре варианта нового состояния.
  // Было 00 (0), стало 01 (1): индекс 0*4+1=1, шаг из таблицы +1.
  int index = previousLeftState * 4 + state;
  countLeft += ENCODER_STEP[index];
  previousLeftState = state;
}

void rightEncoderEdge() {
  uint8_t state = readEncoderState(RIGHT_A, RIGHT_B);
  int index = previousRightState * 4 + state;
  countRight += ENCODER_STEP[index];
  previousRightState = state;
}

void beginEncoders() {
  pinMode(LEFT_A, INPUT_PULLUP);
  pinMode(LEFT_B, INPUT_PULLUP);
  pinMode(RIGHT_A, INPUT_PULLUP);
  pinMode(RIGHT_B, INPUT_PULLUP);
  previousLeftState = readEncoderState(LEFT_A, LEFT_B);
  previousRightState = readEncoderState(RIGHT_A, RIGHT_B);
  attachInterrupt(digitalPinToInterrupt(LEFT_A), leftEncoderEdge, CHANGE);
  attachInterrupt(digitalPinToInterrupt(LEFT_B), leftEncoderEdge, CHANGE);
  attachInterrupt(digitalPinToInterrupt(RIGHT_A), rightEncoderEdge, CHANGE);
  attachInterrupt(digitalPinToInterrupt(RIGHT_B), rightEncoderEdge, CHANGE);
}

// int32_t& — ссылка: при readEncoders(left, right) присваивания внутри
// функции меняют именно переданные переменные, а не отдельные копии.
// Два результата сохраняются через параметры, поэтому сама функция void.
void readEncoders(int32_t& left, int32_t& right) {
  noInterrupts();  // Копируем пару без вмешательства IRQ. Только одно ядро.
  left = countLeft;
  right = countRight;
  interrupts();  // Печать и расчёты выполняем после разрешения IRQ.
  left *= ENCODER_LEFT_SIGN;
  right *= ENCODER_RIGHT_SIGN;
}

// УЧЕБНЫЕ ЧИСЛА. Замените результатами измерений из 01.4 и 02.4.
// Не подставляйте сюда число отсчётов x1: наш декодер считает x4.
const float TICKS_LEFT = 1000;          // Отсчётов x4 за оборот левого колеса.
const float TICKS_RIGHT = 1000;         // Отсчётов x4 за оборот правого колеса.
const float DIAMETER_LEFT_M = 0.063f;   // Эффективный диаметр слева, м.
const float DIAMETER_RIGHT_M = 0.063f;  // Эффективный диаметр справа, м.
const float PI_VALUE = 3.14159265f;

float leftDistanceM(int32_t ticks) {
  // PI*диаметр — метры за оборот; ticks/N — число оборотов со знаком.
  // Например, 500 из 1000 отсчётов при D=0.063 м дают около 0.099 м.
  return PI_VALUE * DIAMETER_LEFT_M * ticks / TICKS_LEFT;
}

float rightDistanceM(int32_t ticks) {
  // Для правого колеса используем его собственные диаметр и N, не левые.
  return PI_VALUE * DIAMETER_RIGHT_M * ticks / TICKS_RIGHT;
}

int32_t previousLeft = 0;
int32_t previousRight = 0;
unsigned long previousMs = 0;
const unsigned long SAMPLE_MS = 100;  // Минимальное время между расчётами.

void setup() {
  Serial.begin(115200);
  beginEncoders();
  readEncoders(previousLeft, previousRight);
  previousMs = millis();
}

void loop() {
  unsigned long nowMs = millis();
  if (nowMs - previousMs < SAMPLE_MS) {
    return;
  }
  int32_t left;
  int32_t right;
  readEncoders(left, right);
  int32_t deltaLeft = left - previousLeft;
  int32_t deltaRight = right - previousRight;
  float elapsedS = (nowMs - previousMs) * 0.001f;

  // delta/N — обороты, деление на elapsedS даёт об/с, множитель 60 — об/мин.
  float rpmLeft = 60.0f * deltaLeft / (TICKS_LEFT * elapsedS);
  float rpmRight = 60.0f * deltaRight / (TICKS_RIGHT * elapsedS);
  float speedLeftMps = leftDistanceM(deltaLeft) / elapsedS;
  float speedRightMps = rightDistanceM(deltaRight) / elapsedS;
  Serial.print("L rpm: ");
  Serial.print(rpmLeft, 2);
  Serial.print(" R rpm: ");
  Serial.print(rpmRight, 2);
  Serial.print(" L m/s: ");
  Serial.print(speedLeftMps, 3);
  Serial.print(" R m/s: ");
  Serial.println(speedRightMps, 3);

  previousLeft = left;
  previousRight = right;
  previousMs = nowMs;
}
```

### Разбираем выполнение по шагам

`previousLeft`, `previousRight` и `previousMs` запоминают начало интервала. В `setup()` получаем исходный снимок, чтобы первый расчёт не отсчитывался от произвольного нуля.

В `loop()` проверяем, прошло ли `SAMPLE_MS`. Если нет, `return` завершает только текущий проход; Arduino вызовет `loop()` снова. Когда времени достаточно, читаем два счётчика, вычитаем прошлые значения и переводим миллисекунды в секунды.

Далее отдельно вычисляются четыре величины: две скорости в об/мин и две в м/с. Например, при одинаковых отсчётах, но разных эффективных диаметрах скорости в об/мин могут совпасть, а линейные — различаться. Для прямого движения интересны именно линейные скорости колёс.

В конце обновляем все три прошлых значения. Если забыть это, следующие расчёты будут относиться к растущему интервалу от старта вместо последовательных окон. Печать выполняется вне обработчиков прерываний; устройство чтения x4 остаётся тем же, что в 01.4.

## 4. Выполнение опыта и проверка результата

1. Введите измеренные отсчёты за оборот и эффективные диаметры. Учебные 1000 и 0,063 в исходнике не считаются результатом калибровки вашего робота.
2. Медленно вращайте одно колесо равномерно, затем остановите. Его оценка должна иметь устойчивый знак при вращении и возвращаться к нулю.
3. Вращайте назад: знак должен смениться. Если не так, сначала проверьте 01.4.
4. Сделайте один оборот за время, измеренное независимым секундомером. Сравните среднюю оценку: например, оборот за 2 с соответствует 30 об/мин.
5. Сравните окна 50, 100 и 250 мс, сохраняя похожий режим вращения.

Сильные скачки могут быть следствием неравномерного ручного вращения, короткого окна или пропущенных фронтов. Фильтр не должен скрывать неисправный счётчик.

## 5. Самостоятельная работа

Рассчитайте минимальный шаг оценки скорости для своих N и трёх окон. Выберите окно для медленного измерения и для регулятора. Обоснуйте выбор реакцией и шумом, а не только ровностью графика.

## Источники

- [ЦПМК. Умения и навыки практического тура](https://robot.mipt.ru/uchastnikam/reglament/requirements_26_27_practice/).
- [Примеры ЦПМК](https://robot.mipt.ru/uchastnikam/metodika/code/).
