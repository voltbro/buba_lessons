# Урок 02.5. Перемещение на заданное расстояние

ВсОШ по робототехнике, сезон 2026/27.

## 1. Какую задачу решаем

Робот должен остановиться у заданной зоны, например через 0,4 м. Команда «ехать полторы секунды» зависит от скорости, а скорость меняется с питанием и нагрузкой. Теперь у нас есть измерение пути из 02.4: завершим движение по нему.

Недостаточно дождаться цели одного колеса. Второе может отстать, и робот остановится с поворотом. Нужно следить за обоими путями, уменьшать их расхождение и завершать подачу команды каждому отдельно.

## 2. Как будем решать

### Что считаем заданием

`moveWheels(goalLeftM, goalRightM)` получает два знаковых пути. Для прямого участка передаём 0,4 и 0,4 м, для обратного — отрицательные значения. В начале снимаем счётчики, а во время движения считаем приращения относительно них.

Знак цели выбирает направление, модуль — требуемую длину. Умножая измеренный путь на знак цели, получаем положительный прогресс в требуемую сторону. Например, цель −0,4 м и измеренный путь −0,1 м дают прогресс +0,1 м; осталось 0,3 м.

### Как не дать одному колесу уйти далеко вперёд

Пусть левое прошло 0,20 м, правое 0,18 м. Разность +0,02 м показывает опережение левого. При коэффициенте 220 получаем поправку около 4 единиц ШИМ после преобразования к целому. Из левой команды вычитаем поправку, к правой прибавляем. Если отстаёт левое, разность отрицательна, и действия автоматически меняются.

Это простой закон по разности **путей**, а не PI-регулятор скорости из 02.3. Функция рассчитана на равные по модулю цели двух колёс: прямую или поворот на месте. Для дуги с разными целями понадобилось бы сравнивать относительный прогресс.

### Почему снижаем команду перед концом

На большой скорости после выключения робот ещё катится. Поэтому базовая команда уменьшается вместе с оставшимся путём: `60 + remainingM * 240`, с ограничением 60–130. При остатке 0,1 м получается 84. Числа требуют настройки: нижняя команда должна ещё двигать колесо, верхняя не должна давать чрезмерный разгон.

Достигшее цели колесо получает ноль. Когда достигли оба, моторы выключаются, выдерживается пауза на выбег и возвращается `true`. Если за 8 с цель не достигнута или нажата SW2, возвращается `false`. Поэтому заклинивший или не считающий энкодер не создаёт бесконечный цикл.

![Контроль заданного пути](assets/principle.svg)

## 3. Программа и её разбор

### Перемещение двух колёс по относительным путям

[Скачать скетч `move_distance.ino`](code/move_distance/move_distance.ino). Откройте его в Arduino IDE с выбранной платой из урока 01.1.

```cpp
// Pico / Pico 2, Arduino-Pico Earle Philhower. Монитор порта: 115200 бод.
// Задача опыта: завершать движение по двум измеренным путям, а не только по времени.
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

const float TARGET_DISTANCE_M = 0.40f;  // Прямой участок, м.

void setup() {
  Serial.begin(115200);
  beginMotors();
  beginEncoders();
  if (!waitForStart()) {
    return;
  }
  bool reached = moveWheels(TARGET_DISTANCE_M, TARGET_DISTANCE_M);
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

Сначала найдите вызов `moveWheels(TARGET_DISTANCE_M, TARGET_DISTANCE_M)` в `setup()`: это цель опыта. Затем в функции проследите четыре величины на сторону: исходный счётчик, пройденный путь, оставшийся путь и команду.

`signLeft`/`signRight` отделяют направление от длины; `abs(goal...)` даёт положительные цели. В цикле условие достижения проверяется для **обоих** остатков. `max(remainingLeftM, remainingRightM)` выбирает больший остаток для базовой команды.

Переменные команд сначала равны нулю. Только колесо с положительным остатком получает рассчитанный ШИМ. Поэтому достигшее цели колесо не продолжает получать минимальные 60. `pauseMs(10)` оставляет небольшой интервал и позволяет проверить SW2.

Возвращаемый `bool reached` сохраняет результат. Сообщение `Reached encoder target` означает достижение по энкодерам, а не независимую проверку положения на поле. Физический выбег и проскальзывание всё ещё надо измерять.

## 4. Выполнение опыта и проверка результата

1. Проверьте знаки и геометрию, затем разметьте цель 0,4 м от середины оси. За ней оставьте свободное пространство для выбега.
2. Выполните пять запусков с одинакового положения. Запишите фактическую остановку и приращения обоих счётчиков.
3. Различайте «цель по счётчикам достигнута, но робот перекатился» и «счётчики не дошли, получен тайм-аут». Причины у этих ситуаций разные.
4. При устойчивом перелёте исследуйте конечную команду и выбег. При недоезде — трогание, масштаб пути, питание и лимит времени.
5. Проверьте SW2. Для проверки тайм-аута можно временно уменьшить предел времени, не удерживая моторы механически.

Не настраивайте всё по одному удачному запуску: параметр должен работать на нескольких дистанциях.

## 5. Самостоятельная работа

Проверьте 0,2 и 0,6 м, затем короткое движение назад. Для каждого случая запишите среднюю ошибку и разброс. Объясните, почему минимальная команда помогает преодолеть трение, но может ухудшить точность конца движения.

## Источники

- [ЦПМК. Умения и навыки практического тура](https://robot.mipt.ru/uchastnikam/reglament/requirements_26_27_practice/).
- [Примеры ЦПМК](https://robot.mipt.ru/uchastnikam/metodika/code/).
