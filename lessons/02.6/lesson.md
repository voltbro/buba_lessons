# Урок 02.6. Поворот на заданный угол

ВсОШ по робототехнике, сезон 2026/27.

## 1. Какую задачу решаем

В маршруте нужно не просто изменить направление, а повернуть на заданный угол. Если вращать колёса противоположно фиксированное время, угол будет зависеть от их скоростей. Вместо времени зададим путь каждого колеса.

Повернёмся на 90° налево вокруг середины оси. Свяжем геометрию разворота с уже знакомой `moveWheels()` из 02.5 и проверим результат по разметке, а не только по энкодерам.

## 2. Как будем решать

### Какой путь проходит колесо при развороте

При идеальном повороте на месте середина оси остаётся на месте, а каждое колесо описывает дугу радиуса, равного половине колеи. Колея — расстояние между линиями контакта колёс, не ширина корпуса.

Длина дуги равна радиусу, умноженному на угол **в радианах**. Поэтому модуль пути колеса `wheelPathM = TRACK_M * angleRad / 2`. Для положительного поворота налево левое колесо движется назад, правое вперёд: передаём −s и +s.

90° — четверть полного оборота, то есть π/2 радиана. В коде общий перевод `angleRad = TURN_DEG * PI_VALUE / 180`. При учебной колее 0,14 м получаем `0,14 * π/2 / 2 ≈ 0,110` м на каждое колесо. При отрицательном угле знаки автоматически поменяются и получится правый поворот.

### Почему измеренная линейкой колея не всегда даёт точный угол

Шины деформируются, опоры скользят, сцепление меняется. Поэтому используем эффективную колею — параметр модели, уточняемый по повторяемым разворотам. Вводим сначала разумное измеренное значение и сравниваем несколько результатов.

Если при одном и том же задании робот устойчиво поворачивается на 80° вместо 90°, можно исследовать поправку `newTrack = oldTrack * 90 / 80`. При старых 0,14 м это 0,1575 м: заданные колесам пути станут длиннее. Это имеет смысл только при повторяемой ошибке масштаба. Большой случайный разброс нельзя убрать одним числом колеи.

Достигнутые энкодерные пути ещё не доказывают точный угол корпуса: независимая разметка проверяет модель целиком. Следим также, не сместилась ли середина оси.

![Разворот на месте](assets/principle.svg)

## 3. Программа и её разбор

### Разворот на 90 градусов влево

[Скачать скетч `turn_angle.ino`](code/turn_angle/turn_angle.ino). Откройте его в Arduino IDE с выбранной платой из урока 01.1.

```cpp
// Pico / Pico 2, Arduino-Pico Earle Philhower. Монитор порта: 115200 бод.
// Задача опыта: превратить заданный угол в противоположные равные пути колёс.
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
const float TRACK_M = 0.140f;           // Эффективная колея, м; настроить по повороту.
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

// Один приём для прямой и поворота: задаём знаковые пути обоих колёс, м.
// Используем равные модули путей: +/+ для прямой, -/+ для поворота налево.
bool moveWheels(float goalLeftM, float goalRightM) {
  int32_t startLeft;
  int32_t startRight;
  readEncoders(startLeft, startRight);
  unsigned long startedMs = millis();

  int signLeft = 1;
  int signRight = 1;
  if (goalLeftM < 0) {
    signLeft = -1;
  }
  if (goalRightM < 0) {
    signRight = -1;
  }
  // Отделяем длину от направления. При цели -0.4 и пройденных -0.1 м
  // прогресс в нужную сторону +0.1 м, а оставшаяся длина 0.3 м.
  float targetLeftM = abs(goalLeftM);
  float targetRightM = abs(goalRightM);

  while (millis() - startedMs < 8000 && !stopRequested()) {
    int32_t left;
    int32_t right;
    readEncoders(left, right);
    float passedLeftM = signLeft * leftDistanceM(left - startLeft);
    float passedRightM = signRight * rightDistanceM(right - startRight);
    float remainingLeftM = targetLeftM - passedLeftM;
    float remainingRightM = targetRightM - passedRightM;

    if (remainingLeftM <= 0 && remainingRightM <= 0) {
      stopMotors();
      return pauseMs(300);  // Оставляем время на выбег перед новым действием.
    }

    // Чем ближе цель, тем меньше базовая команда. Коэффициенты — для настройки.
    float remainingM = max(remainingLeftM, remainingRightM);
    int baseCommand = int(60 + remainingM * 240);
    baseCommand = constrain(baseCommand, 60, 130);

    // Уменьшаем команду опережающего колеса, увеличиваем отстающего.
    int correction = int(220 * (passedLeftM - passedRightM));
    correction = constrain(correction, -35, 35);
    // Колесо, уже достигшее цели, оставим выключенным. Не даём ему минимум 60.
    int leftCommand = 0;
    int rightCommand = 0;
    if (remainingLeftM > 0) {
      leftCommand = constrain(baseCommand - correction, 0, 160);
    }
    if (remainingRightM > 0) {
      rightCommand = constrain(baseCommand + correction, 0, 160);
    }
    setMotors(signLeft * leftCommand, signRight * rightCommand);
    if (!pauseMs(10)) {
      break;
    }
  }
  stopMotors();
  pauseMs(300);
  return false;  // Не достигли цели: истекло время или нажата SW2.
}

const float TURN_DEG = 90;  // Положительный угол — поворот налево.

void setup() {
  Serial.begin(115200);
  beginMotors();
  beginEncoders();
  if (!waitForStart()) {
    return;
  }
  // В формуле дуги нужны радианы: 90 градусов = PI/2 радиана.
  float angleRad = TURN_DEG * PI_VALUE / 180;
  float wheelPathM = TRACK_M * angleRad / 2;
  // Левое колесо назад, правое вперёд: поворот вокруг середины оси.
  bool reached = moveWheels(-wheelPathM, wheelPathM);
  if (reached) {
    Serial.println("Reached encoder target");
  } else {
    Serial.println("Stopped or timeout");
  }
}

void loop() {
  // Опыт выполняется один раз в setup(). Для повторения перезапустите плату.
}
```

### Разбираем выполнение по шагам

Моторный и энкодерный блоки повторяют предыдущие уроки. Новое находится в конце `setup()`: градусы переводим в радианы, вычисляем `wheelPathM`, вызываем `moveWheels(-wheelPathM, wheelPathM)`.

Поскольку цели равны по модулю, закон согласования путей из 02.5 применим. Он снижает команду перед целью, отдельно останавливает колёса и возвращает `false` по SW2 или тайм-ауту. Отдельный регулятор угла в этом скетче не появился.

`TURN_DEG` меняет задание, `TRACK_M` — модель робота. Не подгоняйте задание 90° к 83°, чтобы скрыть неверную колею: сначала разберитесь, какая величина описывает желаемый результат, а какая физическую связь с колёсами.

## 4. Выполнение опыта и проверка результата

1. Отметьте на поле исходное направление оси робота и линию для поворота 90°. Центр поворота задайте по середине оси колёс.
2. Проверьте направления на подставке, затем выполните несколько левых и правых разворотов на полу.
3. Измерьте фактический угол и смещение центра. Ошибку направления сначала исправляйте знаками, не меняя произвольно формулу.
4. При повторяемой ошибке масштаба уточните колею и снова проверьте обе стороны, затем 180°.
5. Повторите на другом покрытии и с другой конечной командой. Зафиксируйте, какая часть ошибки стабильна, а какая зависит от условий.

## 5. Самостоятельная работа

Выполните четыре поворота по 90° и сравните итоговую ориентацию с начальной. Отдельно измерьте смещение центра. Для поворота вокруг одного неподвижного колеса выведите другую пару путей; текущая функция рассчитана на ненулевые равные по модулю цели, поэтому такой опыт требует отдельного закона.

## Источники

- [ЦПМК. Умения и навыки практического тура](https://robot.mipt.ru/uchastnikam/reglament/requirements_26_27_practice/).
- [Приложение 2, пункт о поворотах](https://robot.mipt.ru/uchastnikam/reglament/requirements_26_27_practice/).
