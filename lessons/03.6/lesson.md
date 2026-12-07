# Урок 03.6. Захват и перемещение объектов

ВсОШ по робототехнике, сезон 2026/27.

## 1. Какую задачу решаем

Нужно перенести лёгкий объект: подъехать, захватить, отъехать и отпустить. По отдельности моторы и серва уже работают, но последовательность может оказаться неверной. Например, робот начнёт отходить до закрытия хвата или продолжит сценарий после неудачного подъезда.

Поэтому опишем перенос как цепочку действий с проверяемым завершением каждого. В этом уроке нет датчика наличия объекта в хвате и механизма сборки стопки: успешная команда ещё не доказывает успешный перенос. Этот разрыв будем проверять наблюдением.

## 2. Как будем решать

### Какие команды надо подготовить

Из 01.10 переносим измеренные `OPEN_US` и `CLOSED_US`, из 02.4–02.5 — знаки, отсчёты за оборот и эффективные диаметры. Учебные 1450/1550 мкс и геометрические числа не являются паспортом вашего хвата.

Движение выполняет знакомая `moveWheels()`. Для подъезда обеим сторонам задаём +0,12 м, для отхода −0,20 м. Это относительные пути от начала каждого действия, а не глобальные координаты.

После команды серве нужно время. `moveGrip()` задаёт длительность и ждёт 700 мс с проверкой SW2. Такой интервал сначала проверяется на своём механизме: слишком короткий запускает движение с незавершённым захватом, слишком длинный расходует время задания.

### Почему каждое действие возвращает результат

`transportObject()` сначала открывает хват. Если ожидание отменено SW2, дальше ехать нельзя. Затем подъезжает: если цель не достигнута до тайм-аута, закрывать хват в неизвестной точке бессмысленно. По той же причине проверяем закрытие и отход перед отпусканием.

Результат `true` означает, что предусмотренные команды и ожидания завершились. Проверка удержания предмета в коде отсутствует. Для настоящего подтверждения нужен подходящий датчик, наблюдаемая механика или отдельное обследование результата.

В любом случае завершающий участок отключает моторы и снимает сигнал сервы. Питание +5 В остаётся, но удерживающее усилие может исчезнуть; конструкция и расположение груза должны учитывать это.

![Хват и объект перед роботом](assets/principle.svg)

## 3. Программа и её разбор

### Сценарий переноса с проверкой завершения движения

[Скачать скетч `grip_transport.ino`](code/grip_transport/grip_transport.ino). Откройте его в Arduino IDE с выбранной платой из урока 01.1.

```cpp
// Pico / Pico 2, Arduino-Pico Earle Philhower. Монитор порта: 115200 бод.
// Задача опыта: выполнить цепочку переноса, не переходя дальше после отмены или тайм-аута.
#include <Servo.h>  // Только штатная Servo из Arduino-Pico.
// Серва X11: 1=GP20, 2=+5 В, 3=GND. У X12 порядок контактов другой.
const int SERVO_GPIO = 20;  // GP20: импульсы управляют положением хвата на X11.
const int OPEN_US = 1450;    // Пример: замените положением открытого хвата из 01.10.
const int CLOSED_US = 1550;  // Пример: замените положением закрытого хвата.
Servo grip;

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

bool moveGrip(int pulseUs) {
  grip.writeMicroseconds(pulseUs);
  return pauseMs(700);  // Дать механизму время; SW2 прерывает ожидание.
}

void releaseServoSignal() {
  grip.detach();  // Питание +5 В остаётся, снимаем только управляющие импульсы.
  pinMode(SERVO_GPIO, OUTPUT);
  digitalWrite(SERVO_GPIO, LOW);
}

bool transportObject() {
  if (!moveGrip(OPEN_US)) {
    return false;
  }
  if (!moveWheels(0.12f, 0.12f)) {
    return false;
  }
  if (!moveGrip(CLOSED_US)) {
    return false;
  }
  if (!moveWheels(-0.20f, -0.20f)) {
    return false;
  }
  return moveGrip(OPEN_US);
}

void setup() {
  Serial.begin(115200);
  beginMotors();
  beginEncoders();
  pinMode(SERVO_GPIO, OUTPUT);
  digitalWrite(SERVO_GPIO, LOW);
  if (!waitForStart()) {
    return;
  }
  grip.attach(SERVO_GPIO, 1000, 2000);
  bool finished = transportObject();
  stopMotors();
  releaseServoSignal();
  if (finished) {
    Serial.println("Sequence finished; verify object");
  } else {
    Serial.println("Transport interrupted or timeout");
  }
}

void loop() {
  // Опыт выполняется один раз в setup(). Для повторения перезапустите плату.
}
```

### Разбираем выполнение по шагам

Начните чтение с `transportObject()`: пять последовательных действий и после каждого проверка результата. Возврат `false` немедленно прекращает сценарий, поэтому код следующего движения не выполняется.

`moveGrip(pulseUs)` возвращает результат `pauseMs(700)`. Сама команда серве не ждёт достижения положения, поэтому пауза выражает наше предположение о достаточном времени. `moveWheels()` возвращает подтверждение по энкодерным путям, не по положению предмета.

В `setup()` сначала моторы установлены в LOW, сигнал сервы тоже LOW. После SW1 включается генерация импульсов и выполняется сценарий. Общие `stopMotors()` и `releaseServoSignal()` стоят после него, поэтому срабатывают и при неуспехе. Вспомогательная функция снятия сигнала вызывает `detach()`, затем явно задаёт LOW.

Сообщение `Sequence finished; verify object` специально требует проверить объект. Оно не должно превращаться в автоматическую отметку успешного захвата при объединении уроков.

## 4. Выполнение опыта и проверка результата

1. Отработайте открытие и закрытие без груза. Проверьте запас до упоров и достаточность паузы.
2. Поставьте лёгкий предмет так, чтобы проверенный подъезд 0,12 м приводил его в рабочую область хвата. Сначала исследуйте одно действие на подставке или неподвижной установке.
3. Выполните полный перенос на свободном поле, наблюдая, когда закрывается хват и удерживается ли предмет при отходе.
4. Нажмите SW2 на разных стадиях. Следующий участок не должен начинаться; проверьте, как ведёт себя груз после снятия сигнала.
5. Повторите с небольшими допустимыми смещениями старта и предмета. Запишите отдельно завершение программы и фактический результат переноса.

## 5. Самостоятельная работа

За пять и более опытов разделите отказы на подъезд, захват, удержание и отпускание. Предложите способ подтверждения каждой стадии. Для стопок выделите подъём и укладку отдельными действиями: существующий сценарий перемещения по полу их не заменяет.

## Источники

- [ЦПМК. Умения и навыки практического тура](https://robot.mipt.ru/uchastnikam/reglament/requirements_26_27_practice/).
- [Конструктив и сменные хваты БУБА](https://robot.mipt.ru/uchastnikam/metodika/robot-assembly/).
- [Arduino-Pico: Servo](https://arduino-pico.readthedocs.io/en/latest/servo.html).
