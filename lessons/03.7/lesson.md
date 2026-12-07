# Урок 03.7. Навигация по известному полю

ВсОШ по робототехнике, сезон 2026/27.

## 1. Какую задачу решаем

Набор точных отдельных движений ещё не является маршрутом. Роботу нужно выполнить их в нужном порядке и не перейти к следующему участку, если предыдущий не завершился. Иначе один недоезд меняет старт всех последующих манёвров.

Для первого маршрута выберем свободный квадрат со стороной 0,30 м. Четыре раза повторим прямую и левый поворот на 90°. Это известный маршрут по энкодерам, без поиска пути и без вычисления глобальных координат.

## 2. Как будем решать

### Как описать маршрут без лишних конструкций

Каждая сторона одинаковая, поэтому достаточно цикла `for` с четырьмя повторениями. Внутри видна последовательность: проехать `SIDE_M`, проверить успех, повернуть на `TURN_DEG`, проверить успех.

Поворот переводится в противоположные пути колёс по 02.6. Если колея условно 0,14 м, для 90° модуль пути около 0,110 м. Для прямой передаём 0,30 и 0,30; для левого поворота — отрицательный и положительный пути. Оба действия используют одну функцию `moveWheels()` с равными по модулю заданиями.

### Почему четыре хороших стороны могут дать плохое замыкание

Если первый поворот вместо 90° дал 85°, следующая прямая пойдёт уже в другом направлении. Если ошибки повторяются, они накапливаются. Даже правильно рассчитанные отсчёты не учитывают боковое скольжение и всю деформацию колёс.

Поэтому до полного квадрата отдельно проверяем одну сторону и один поворот. Начальное положение отмечаем по центру оси и направлению, а не приблизительно по краю корпуса. Для реального полигона координаты и длины берут из чертежа, а доступные линии и метки могут служить независимой коррекцией.

### Как реагировать на незавершённый участок

Если `moveWheels()` вернула false из-за SW2 или тайм-аута, прекращаем маршрут. Продолжение по следующей команде означало бы довериться несуществующему новому старту. Если понадобится сложный маршрут, можно позже хранить команды в массиве, но правило проверки результата останется тем же.

![Маршрут по известным узлам](assets/principle.svg)

## 3. Программа и её разбор

### Четыре стороны квадрата

[Скачать скетч `known_route.ino`](code/known_route/known_route.ino). Откройте его в Arduino IDE с выбранной платой из урока 01.1.

```cpp
// Pico / Pico 2, Arduino-Pico Earle Philhower. Монитор порта: 115200 бод.
// Задача опыта: выполнить четыре пары прямая/поворот, проверяя результат каждого действия.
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

const float SIDE_M = 0.30f;  // Сторона учебного квадрата, м.
const float TURN_DEG = 90;   // После каждой стороны — поворот налево.

void setup() {
  Serial.begin(115200);
  beginMotors();
  beginEncoders();
  if (!waitForStart()) {
    return;
  }
  float angleRad = TURN_DEG * PI_VALUE / 180;
  float turnPathM = TRACK_M * angleRad / 2;

  for (int side = 1; side <= 4; side++) {
    bool reached = moveWheels(SIDE_M, SIDE_M);
    if (!reached) {
      Serial.println("Straight section interrupted");
      break;
    }
    reached = moveWheels(-turnPathM, turnPathM);
    if (!reached) {
      Serial.println("Turn interrupted");
      break;
    }
    Serial.print("Completed side: ");
    Serial.println(side);
    if (!pauseMs(200)) {
      break;
    }
  }
  stopMotors();
}

void loop() {
  // Опыт выполняется один раз в setup(). Для повторения перезапустите плату.
}
```

### Разбираем выполнение по шагам

`SIDE_M` и `TURN_DEG` описывают задачу; `TRACK_M`, диаметры и N описывают робота. Не смешивайте изменение поля с подгонкой физических параметров.

После подготовки и SW1 один раз вычисляется угол в радианах и путь поворота. Цикл `side = 1 ... 4` выполняет прямую и поворот. Переменная `reached` сначала хранит результат прямой, затем поворота; после каждой записи стоит своя проверка.

`break` при ошибке выходит из цикла сторон. Ниже расположен общий `stopMotors()`, поэтому маршрут заканчивается выключенными приводами. После успешной стороны печатается её номер и выдерживается пауза с проверкой SW2. Номер означает завершённую пару команд, не посещение зоны, измеренное отдельным датчиком.

В программе нет карты неизвестного поля и нет оценки `x/y`. Чтобы понять, где возникла ошибка, отмечайте промежуточные положения, а не только итоговую точку.

## 4. Выполнение опыта и проверка результата

1. Разметьте квадрат и начальное направление середины оси. Проверьте одну прямую и один поворот отдельно.
2. Запустите полный квадрат и отметьте положение после каждой пары действий.
3. Измерьте конечные смещение и угол. Повторите несколько раз с одинаковым стартом.
4. Для проверки обработки ошибки временно уменьшите лимит движения на одном участке. Маршрут не должен продолжать следующие стороны.
5. Сравните результат при изменении покрытия и нагрузки. Отдельно оцените устойчивый масштаб ошибки и случайный разброс.

## 5. Самостоятельная работа

Составьте маршрут по прямоугольнику и трём контрольным зонам. Сначала запишите последовательность на бумаге, затем решите, какие участки лучше завершать по энкодерам, а какие — по метке 03.3. Опишите, что означает успех каждого действия и откуда начинается следующее.

## Источники

- [ЦПМК. Умения и навыки практического тура](https://robot.mipt.ru/uchastnikam/reglament/requirements_26_27_practice/).
- [Приложение 2, навигация на известном поле](https://robot.mipt.ru/uchastnikam/reglament/requirements_26_27_practice/).
