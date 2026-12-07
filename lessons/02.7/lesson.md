# Урок 02.7. Согласование скоростей при противоположном вращении колёс

ВсОШ по робототехнике, сезон 2026/27.

## 1. Какую задачу решаем

При повороте на месте колёса должны вращаться в противоположные стороны, но с согласованными линейными скоростями по модулю. Иначе середина оси будет уходить, а разворот станет похож на движение по дуге.

В 02.3 оба колеса ехали вперёд. Теперь обычная разность знаковых скоростей вводит в заблуждение: значения −0,1 и +0,1 м/с правильны для разворота, но их разность не равна нулю. Сначала нужно договориться, какие величины сравниваем.

## 2. Как будем решать

### Сравниваем продвижение в заданном направлении

Для левого колеса зададим направление −1, для правого +1. Измеренную скорость каждого умножим на его направление. Тогда для правильного разворота −0,1 слева превращается в +0,1, справа остаётся +0,1.

Это не безусловный модуль. Если колесо пошло **против команды**, после умножения результат останется отрицательным. Такой признак нужен, чтобы заметить ошибочные знаки, а не скрыть их через `abs()`.

### Как исправляем различие

Пусть спроецированная скорость слева 0,12, справа 0,10 м/с. Ошибка +0,02. При `SYNC_GAIN = 180` поправка после округления к целому около 3. Из левого модуля базовой команды 95 вычитаем её, к правому прибавляем, затем возвращаем знаки −/+.

Если быстрее правое колесо, ошибка отрицательна и действия меняются. Поправка ограничена ±40, чтобы одно шумное измерение не вызвало слишком сильное воздействие. Коэффициент — начальная настройка, не паспортный параметр.

Такой закон только уменьшает различие двух скоростей. Он не задаёт точное значение их модулей: оба колеса могут вместе замедлиться при разряде. Для абсолютной скорости понадобились бы отдельные регуляторы. И он не определяет, когда набраны 90°: этот опыт ограничен временем 1400 мс, а остановку по пути изучали в 02.6.

![Противоположные скорости: сравнение модулей](assets/principle.svg)

## 3. Программа и её разбор

### Синхронизация модулей скоростей

[Скачать скетч `turn_sync.ino`](code/turn_sync/turn_sync.ino). Откройте его в Arduino IDE с выбранной платой из урока 01.1.

```cpp
// Pico / Pico 2, Arduino-Pico Earle Philhower. Монитор порта: 115200 бод.
// Задача опыта: сравнивать скорости в направлениях команд при противоположном вращении.
// Плата 5.2.1G: X1 — левый мотор, X2 — правый, через драйверы DRV8870.
// Сначала проверьте направления на подставке по уроку 01.3.
// «Прямое» относится к входам драйвера; движение робота вперёд задают знаки ниже.
const int LEFT_IN1 = 10;  // GP10: HIGH/ШИМ включает левый мотор в прямом направлении; LEFT_IN2 = LOW.
const int LEFT_IN2 = 11;  // GP11: HIGH/ШИМ включает левый мотор в обратном направлении; LEFT_IN1 = LOW.
const int RIGHT_IN1 = 14;  // GP14: HIGH/ШИМ включает правый мотор в прямом направлении; RIGHT_IN2 = LOW.
const int RIGHT_IN2 = 15;  // GP15: HIGH/ШИМ включает правый мотор в обратном направлении; RIGHT_IN1 = LOW.
const int MOTOR_LEFT_SIGN = 1;    // 1: вперёд через IN1; -1: через IN2.
const int MOTOR_RIGHT_SIGN = -1;  // Замените по результату 01.3.
const int PWM_MAX = 255;  // Диапазон по умолчанию; здесь ограничиваем команды.
const int PWM_HZ = 20000;         // Частота ШИМ, Гц.

// Знак команды задаёт направление, модуль — заполнение ШИМ, не скорость.
void setMotor(int input1, int input2, int command) {
  // input1/input2 — два входа одного драйвера, command — знаковая команда.
  // Ограничиваем модуль: команда 300 не должна означать заполнение выше 100%.
  command = constrain(command, -PWM_MAX, PWM_MAX);
  if (command >= 0) {
    // Сначала выключаем противоположный вход, затем задаём нужное заполнение.
    analogWrite(input2, 0);
    analogWrite(input1, command);
  } else {
    analogWrite(input1, 0);
    analogWrite(input2, -command);
  }
}

// Положительные команды — движение колёс вперёд после настройки знаков.
void setMotors(int leftCommand, int rightCommand) {
  // Знаки связывают электрическое направление со словом «вперёд» для робота.
  // Например, при знаке -1 команда +100 становится -100: ШИМ идёт на IN2.
  setMotor(LEFT_IN1, LEFT_IN2, leftCommand * MOTOR_LEFT_SIGN);
  setMotor(RIGHT_IN1, RIGHT_IN2, rightCommand * MOTOR_RIGHT_SIGN);
}

void stopMotors() {
  // Нулевой ШИМ на всех четырёх входах: оба двигателя выключены, выбег.
  analogWrite(LEFT_IN1, 0);
  analogWrite(LEFT_IN2, 0);
  analogWrite(RIGHT_IN1, 0);
  analogWrite(RIGHT_IN2, 0);
}

void beginMotors() {
  pinMode(LEFT_IN1, OUTPUT);
  pinMode(LEFT_IN2, OUTPUT);
  pinMode(RIGHT_IN1, OUTPUT);
  pinMode(RIGHT_IN2, OUTPUT);
  digitalWrite(LEFT_IN1, LOW);
  digitalWrite(LEFT_IN2, LOW);
  digitalWrite(RIGHT_IN1, LOW);
  digitalWrite(RIGHT_IN2, LOW);
  // По умолчанию ШИМ 1 кГц; здесь меняем частоту на выбранные 20 кГц.
  analogWriteFreq(PWM_HZ);
}

// SW1/SB1 — пуск, SW2/SB2 — остановка. Нажатая кнопка даёт HIGH.
const int START_BUTTON = 12;  // GP12: нажмите SW1/SB1, чтобы начать опыт.
const int STOP_BUTTON = 13;   // GP13: нажмите SW2/SB2, чтобы прекратить опыт.

bool stopRequested() {
  return digitalRead(STOP_BUTTON) == HIGH;
}

// Пауза с опросом SW2. false означает, что опыт нужно прекратить.
bool pauseMs(unsigned long durationMs) {
  // Запоминаем начало; затем считаем прошедшее время, а не число проходов.
  // Здесь только ожидание с проверкой кнопки; вызывающий код выключает моторы.
  unsigned long startedMs = millis();
  while (millis() - startedMs < durationMs) {
    if (stopRequested()) {
      return false;
    }
    delay(5);
  }
  return true;
}

// Начинаем сразу после нажатия SW1; SW2 может отменить запуск.
bool waitForStart() {
  pinMode(START_BUTTON, INPUT);  // Внешние цепи кнопок уже есть на плате.
  pinMode(STOP_BUTTON, INPUT);
  Serial.println("SW1: start; SW2: stop");
  while (digitalRead(START_BUTTON) == LOW) {
    if (stopRequested()) {
      return false;
    }
    delay(10);
  }
  return !stopRequested();  // При одновременном нажатии приоритет у SW2.
}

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

const int LEFT_DIRECTION = -1;  // Левое колесо назад.
const int RIGHT_DIRECTION = 1;  // Правое колесо вперёд.
const int BASE_COMMAND = 95;    // ШИМ из диапазона 0..255.
const float SYNC_GAIN = 180;    // Поправка ШИМ / (м/с разности скоростей).
const unsigned long SAMPLE_MS = 50;
const unsigned long RUN_MS = 1400;

void setup() {
  Serial.begin(115200);
  beginMotors();
  beginEncoders();
  if (!waitForStart()) {
    return;
  }
  int32_t previousLeft;
  int32_t previousRight;
  readEncoders(previousLeft, previousRight);
  unsigned long previousMs = millis();
  unsigned long startedMs = previousMs;
  setMotors(LEFT_DIRECTION * BASE_COMMAND, RIGHT_DIRECTION * BASE_COMMAND);

  while (millis() - startedMs < RUN_MS && !stopRequested()) {
    unsigned long nowMs = millis();
    if (nowMs - previousMs < SAMPLE_MS) {
      delay(1);
      continue;
    }
    int32_t left;
    int32_t right;
    readEncoders(left, right);
    float elapsedS = (nowMs - previousMs) * 0.001f;
    // В проекции на заданное направление обе скорости должны быть положительными.
    float speedLeftMps = LEFT_DIRECTION * leftDistanceM(left - previousLeft) / elapsedS;
    float speedRightMps = RIGHT_DIRECTION * rightDistanceM(right - previousRight) / elapsedS;
    if (speedLeftMps < -0.025f || speedRightMps < -0.025f) {
      break;
    }
    int correction = int(SYNC_GAIN * (speedLeftMps - speedRightMps));
    correction = constrain(correction, -40, 40);
    int leftCommand = LEFT_DIRECTION * (BASE_COMMAND - correction);
    int rightCommand = RIGHT_DIRECTION * (BASE_COMMAND + correction);
    setMotors(leftCommand, rightCommand);

    Serial.print("L projected m/s: ");
    Serial.print(speedLeftMps, 3);
    Serial.print(" R projected m/s: ");
    Serial.println(speedRightMps, 3);
    previousMs = nowMs;
    previousLeft = left;
    previousRight = right;
  }
  stopMotors();
}

void loop() {
  // Опыт выполняется один раз в setup(). Для повторения перезапустите плату.
}
```

### Разбираем выполнение по шагам

После старта снимаем начальную пару счётчиков и задаём противоположные команды. Каждые примерно 50 мс вычисляем фактический интервал, переводим приращения в метры и делим на секунды.

Умножение на `LEFT_DIRECTION` и `RIGHT_DIRECTION` выполняется до сравнения. Проверка скорости ниже −0,025 м/с прекращает опыт при заметном движении против команды. Затем отдельно считаются `correction`, `leftCommand` и `rightCommand`.

Прочитайте знак каждой операции на конкретном примере: левое быстрее → поправка положительна → модуль левого меньше → модуль правого больше. Если результат получается противоположным, нужно проверить привязку сторон и знаков, а не увеличивать усиление.

В конце обновляем прошлые счётчики и время. По истечении времени или SW2 обнуляем четыре входа. Программа не обещает ровно 90°: она исследует согласование в процессе вращения.

## 4. Выполнение опыта и проверка результата

1. Сначала проверьте направления на подставке и проекции скоростей: обе должны быть положительными при правильном движении.
2. На полу отметьте середину оси. Сделайте короткие развороты с `SYNC_GAIN = 0`, запишите скорости и смещение центра.
3. Повторите с положительным усилением. Сравните уменьшение разности, а не только конечный угол.
4. При росте ошибки проверьте знак коррекции; при колебаниях уменьшите усиление и исследуйте шум измерений.
5. Поменяйте оба направления и повторите в другую сторону. Формула разности проекций остаётся той же.

Боковое скольжение может смещать робота даже при хорошо согласованных энкодерных скоростях. Его нужно видеть по разметке, а не только по графику.

## 5. Самостоятельная работа

Сравните этот опыт с остановкой по углу из 02.6. Объясните, почему можно хорошо согласовать скорости и всё же не попасть в 90°, и наоборот — набрать нужные пути с заметным временным рассогласованием. Предложите, какие измерения понадобятся для объединения двух задач.

## Источники

- [ЦПМК. Умения и навыки практического тура](https://robot.mipt.ru/uchastnikam/reglament/requirements_26_27_practice/).
- [Приложение 2](https://robot.mipt.ru/uchastnikam/reglament/requirements_26_27_practice/).
