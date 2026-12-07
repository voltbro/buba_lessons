# Урок 02.3. Регулирование скорости и согласование вращения колёс

ВсОШ по робототехнике, сезон 2026/27.

## 1. Какую задачу решаем

В 02.2 научились измерять скорость. Теперь используем её, чтобы колесо не просто получало постоянный ШИМ, а приближалось к заданной скорости даже при изменении нагрузки. Задание одинаковое для двух колёс: 0,15 м/с.

Если колесо отстаёт, нужно увеличить команду; если обгоняет задание — уменьшить. Но важно выбрать, насколько её менять и что делать, когда команда уже достигла допустимого предела. Иначе регулятор может раскачивать скорость или долго восстанавливаться после препятствия.

## 2. Как будем решать

### Как получить пропорциональную поправку

Ошибку определим как `error = TARGET_MPS - speedMps`. Задано 0,15, измерено 0,10 — ошибка +0,05 м/с, команду надо повысить. Измерено 0,18 — ошибка −0,03, команду надо снизить.

Умножаем ошибку на `KP = 170`. Для +0,05 получаем прибавку 8,5 единицы ШИМ. Это пропорциональная часть: большая ошибка вызывает большую поправку. Коэффициент выбран для скорости в м/с и ШИМ 0–255; с об/мин те же числа означали бы совсем другое усиление.

Начальную команду `FEED_FORWARD = 85` добавляем как грубую компенсацию трения. Она помогает начать движение, но сама по себе скорость не поддерживает. Общий закон пока выглядит так: `command = 85 + KP * error`.

### Зачем накапливать ошибку

У колеса может оставаться небольшое постоянное отставание. Для его компенсации добавим интегральную часть: на каждом шаге `integral += KI * error * elapsedS`. При постоянной положительной ошибке она постепенно растёт; при отрицательной уменьшается.

Например, при ошибке 0,05 м/с, `KI = 180` и шаге 0,05 с добавка равна 0,45 единицы ШИМ. Если ошибка сохраняется, такие добавки накапливаются. Вместе пропорциональная и интегральная части дают PI-регулятор.

### Почему нельзя бесконечно накапливать поправку

На первом опыте ограничиваем команду 0–160, а интегральную часть — ±80. Если колесо остановлено препятствием, ошибка остаётся положительной, но команда уже максимальна. Дальнейший рост интеграла не ускорит колесо, зато после освобождения создаст избыточную команду.

Поэтому сначала вычисляем пробное значение `candidate`. Принимаем его, если итоговая команда в пределах, либо если ошибка помогает выйти из насыщения. Иначе сохраняем прежний интеграл. Это защита от накопления при насыщении; она не заменяет ограничение времени опыта и остановку.

Две PI-функции получают одинаковое задание, но отдельные измерения и интегралы. При разряде команда может увеличиваться, однако после достижения предела прежняя скорость может стать недоступной.

![Два независимых контура скорости](assets/principle.svg)

## 3. Программа и её разбор

### Две петли PI на скорости колёс

[Скачать скетч `wheel_pi.ino`](code/wheel_pi/wheel_pi.ino). Откройте его в Arduino IDE с выбранной платой из урока 01.1.

```cpp
// Pico / Pico 2, Arduino-Pico Earle Philhower. Монитор порта: 115200 бод.
// Задача опыта: измерять скорость и исправлять команду каждого колеса по ошибке и её накоплению.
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

const float TARGET_MPS = 0.15f;  // Заданная скорость каждого колеса, м/с.
const float KP = 170;            // Пропорциональное усиление: ШИМ / (м/с).
const float KI = 180;            // Интегральное усиление: ШИМ / м.
const int FEED_FORWARD = 85;     // Начальная команда для преодоления трения.
const int COMMAND_LIMIT = 160;   // Ограничиваем команду в первом опыте.
const float INTEGRAL_LIMIT = 80;
const unsigned long SAMPLE_MS = 50;
const unsigned long RUN_MS = 2500;
float integralLeft = 0;
float integralRight = 0;

int piCommand(float speedMps, float elapsedS, float& integral) {
  // Задано 0.15, измерено 0.10 м/с: ошибка +0.05, команду надо повысить.
  float error = TARGET_MPS - speedMps;
  // Пробное накопление ошибки за фактическое время в секундах.
  // Пока не сохраняем его: сначала проверим, не упёрлась ли команда в предел.
  float candidate = integral + KI * error * elapsedS;
  candidate = constrain(candidate, -INTEGRAL_LIMIT, INTEGRAL_LIMIT);
  float command = FEED_FORWARD + KP * error + candidate;

  // При насыщении разрешаем интегралу меняться только в сторону выхода из него.
  bool withinLimits = command >= 0 && command <= COMMAND_LIMIT;
  bool decreaseHigh = command > COMMAND_LIMIT && error < 0;
  bool increaseLow = command < 0 && error > 0;
  if (withinLimits || decreaseHigh || increaseLow) {
    integral = candidate;
  }
  int result = int(FEED_FORWARD + KP * error + integral);
  return constrain(result, 0, COMMAND_LIMIT);
}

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
  setMotors(FEED_FORWARD, FEED_FORWARD);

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
    float speedLeftMps = leftDistanceM(left - previousLeft) / elapsedS;
    float speedRightMps = rightDistanceM(right - previousRight) / elapsedS;
    if (speedLeftMps < -0.025f || speedRightMps < -0.025f) {
      break;  // Вращение назад при команде вперёд: проверьте знаки.
    }
    int leftCommand = piCommand(speedLeftMps, elapsedS, integralLeft);
    int rightCommand = piCommand(speedRightMps, elapsedS, integralRight);
    setMotors(leftCommand, rightCommand);

    Serial.print("L m/s: ");
    Serial.print(speedLeftMps, 3);
    Serial.print(" R m/s: ");
    Serial.println(speedRightMps, 3);
    previousLeft = left;
    previousRight = right;
    previousMs = nowMs;
  }
  stopMotors();
}

void loop() {
  // Опыт выполняется один раз в setup(). Для повторения перезапустите плату.
}
```

### Разбираем выполнение по шагам

Начните с `piCommand()`. Она получает измеренную скорость, прошедшее время и ссылку на интегральную переменную конкретного колеса. По ссылке новое значение интеграла сохраняется между вызовами. Возвращаемое целое число — следующая команда ШИМ.

Условия `withinLimits`, `decreaseHigh`, `increaseLow` названы по смыслу. Например, если команда выше 160, но ошибка уже отрицательна, обновление интеграла уменьшает избыточную команду и должно быть разрешено.

В `setup()` сначала настраиваются моторы и энкодеры. После SW1 снимаем начальные счётчики и время, задаём стартовую команду. Цикл каждые примерно 50 мс вычисляет **реальный** интервал, получает скорости и вызывает регулятор отдельно для каждой стороны. Отрицательная скорость при команде вперёд прекращает опыт: вероятно, неверны знаки.

USB-вывод занимает время, поэтому интервал не является жёстко фиксированным таймером. В формуле используем фактически измеренное время. Через 2,5 с либо по SW2 выходим и явно выключаем моторы.

## 4. Выполнение опыта и проверка результата

1. Проверьте моторные и энкодерные знаки на подставке. Введите свои N и диаметры.
2. На свободном поле сначала исследуйте небольшое пропорциональное усиление при `KI = 0`. Сравнивайте задание, измеренную скорость и команды.
3. Если остаётся постоянная ошибка, понемногу добавляйте интегральную часть. Меняйте один коэффициент за раз и сохраняйте записи.
4. При колебаниях уменьшайте усиление, проверяя также шум скорости и интервал измерения. Постоянно упирающаяся в 160 команда может означать недостижимое задание, а не слишком малый `KP`.
5. Сравните с постоянным ШИМ из 02.1 при небольшой смене нагрузки. Остановку по SW2 проверьте отдельно.

Не удерживайте заклинивший мотор под питанием ради наблюдения интеграла. Для анализа насыщения используйте записи и короткие контролируемые опыты с подходящими пределами.

## 5. Самостоятельная работа

Запишите график скорости и команд для двух пар коэффициентов. Отметьте время приближения к заданию, остаточную ошибку и колебания. Объясните, почему одинаковые скорости колёс ещё не гарантируют идеальную прямую при проскальзывании.

## Источники

- [ЦПМК. Умения и навыки практического тура](https://robot.mipt.ru/uchastnikam/reglament/requirements_26_27_practice/).
- [Методика ЦПМК](https://robot.mipt.ru/uchastnikam/metodika/code/).
