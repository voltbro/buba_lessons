# Урок 03.3. Распознавание и подсчёт поперечной разметки

ВсОШ по робототехнике, сезон 2026/27.

## 1. Какую задачу решаем

На линии появились поперечные полосы — метки зон. Хотим остановиться на третьей. Наивное правило «оба датчика чёрные — увеличить счёт» не работает: за время проезда одной широкой полосы цикл выполнится много раз и насчитает несколько зон.

Значит, нужно считать не состояние «видим чёрное», а событие **входа на новую метку**. Для этого программа должна помнить, была ли она уже внутри метки. Разберём, какую память и какие условия добавить к следованию из 03.2.

## 2. Как будем решать

### Как отличить метку от обычной линии

Используем ту же геометрию: при обычном следовании оба датчика у краёв, а достаточно широкая поперечная полоса даёт чёрное обоим. Вход подтверждаем при `left > 0.75 && right > 0.75`. Перед опытом нужно убедиться, что обычный участок этому условию не соответствует.

Состояние `onCross = false` означает «снаружи». При подтверждённом входе меняем его на `true` и один раз увеличиваем `crosses`. Пока находимся внутри, условие входа больше не проверяется. Ждём выход: хотя бы один канал должен стать ниже 0,45.

Разные пороги входа и выхода создают гистерезис. Если колеблющееся значение рядом с границей чуть изменилось, состояние не должно тут же переключаться обратно. Это та же идея памяти, что и при кнопке, но физический смысл порогов здесь относится к поверхности.

### Зачем нужны три чтения

Короткая помеха может одновременно затемнить оба канала. `stableSamples` считает последовательные чтения, подтверждающие именно ожидаемый сейчас переход. Если условие прервалось, счётчик сбрасывается. После трёх чтений принимаем переход.

При шаге около 10 мс это ориентировочно несколько десятков миллисекунд подтверждения, не точный аппаратный таймер. Настоящая узкая полоса при большой скорости тоже может длиться меньше этого времени и быть пропущена. Поэтому защиту от помех нельзя настраивать без проверки ширины и скорости.

На самой метке оба показания почти 1 и разность мало сообщает о направлении. В этом простом поле оставляем нулевую коррекцию и едем прямо. После третьего подтверждённого входа сразу прекращаем подачу команды. Датчики находятся впереди оси, поэтому это ещё не остановка центра робота точно в центре зоны.

![Поперечная линия и два датчика](assets/principle.svg)

## 3. Программа и её разбор

### Счётчик меток с гистерезисом

[Скачать скетч `cross_count.ino`](code/cross_count/cross_count.ino). Откройте его в Arduino IDE с выбранной платой из урока 01.1.

```cpp
// Pico / Pico 2, Arduino-Pico Earle Philhower. Монитор порта: 115200 бод.
// Задача опыта: считать подтверждённые входы на метки, не повторяя счёт внутри одной полосы.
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

// Аналоговые OUT датчиков линии; общий GND, сигнал только 0..3.3 В.
const int LINE_LEFT = 27;   // GP27 / A1 / X6.2: левый датчик.
const int LINE_RIGHT = 28;  // GP28 / A2 / X6.1: правый датчик.
// Условные отсчёты ADC. Замените средними из урока 01.6.
const int WHITE_LEFT = 800;    // Левый датчик над белым.
const int BLACK_LEFT = 3200;   // Левый датчик над чёрным.
const int WHITE_RIGHT = 800;   // Правый датчик над белым.
const int BLACK_RIGHT = 3200;  // Правый датчик над чёрным.
const int MIN_CONTRAST = 100;  // Минимальная разность чёрного и белого, ADC.

// 0 — белое, 1 — чёрное. Работает и при black < white.
float blackLevel(int raw, int white, int black) {
  // raw-white — разность с белым; black-white — весь калибровочный промежуток.
  // При raw=2000, white=800, black=3200: 1200/2400 = 0.5.
  // float(...) нужен ДО деления, иначе два int отбросят дробную часть.
  // Вызываем только после проверки контраста: знаменатель не должен быть нулём.
  float value = float(raw - white) / (black - white);
  // Значения ниже 0 заменяем на 0, выше 1 — на 1; середину не меняем.
  return constrain(value, 0.0f, 1.0f);
}

bool lineCalibrationOK() {
  bool leftOK = abs(BLACK_LEFT - WHITE_LEFT) >= MIN_CONTRAST;
  bool rightOK = abs(BLACK_RIGHT - WHITE_RIGHT) >= MIN_CONTRAST;
  return leftOK && rightOK;
}

float leftBlackLevel() {
  int raw = analogRead(LINE_LEFT);
  return blackLevel(raw, WHITE_LEFT, BLACK_LEFT);
}

float rightBlackLevel() {
  int raw = analogRead(LINE_RIGHT);
  return blackLevel(raw, WHITE_RIGHT, BLACK_RIGHT);
}

const int BASE_COMMAND = 80;
const float LINE_GAIN = 100;
const int TARGET_CROSSES = 3;   // Остановиться на входе в третью метку.
const int CONFIRM_SAMPLES = 3;  // Подтверждение перехода: три чтения подряд.
const unsigned long RUN_MS = 10000;
const unsigned long LOST_LINE_MS = 250;

void setup() {
  Serial.begin(115200);
  beginMotors();
  // По умолчанию ADC возвращает 0..1023 (10 бит).
  // Выбираем 12 бит: 0..4095, как при калибровке в уроке 01.6.
  analogReadResolution(12);
  if (!lineCalibrationOK()) {
    Serial.println("Low contrast: repeat calibration in lesson 01.6");
    return;
  }
  if (!waitForStart()) {
    return;
  }

  bool onCross = false;
  int stableSamples = 0;
  int crosses = 0;
  unsigned long startedMs = millis();
  unsigned long lastSeenMs = startedMs;

  while (millis() - startedMs < RUN_MS && !stopRequested()) {
    float left = leftBlackLevel();
    float right = rightBlackLevel();
    unsigned long nowMs = millis();
    if (left > 0.10f || right > 0.10f) {
      lastSeenMs = nowMs;
    }
    if (nowMs - lastSeenMs > LOST_LINE_MS) {
      break;
    }

    // Вне полосы ждём вход, внутри — выход. Одну и ту же полосу повторно
    // не считаем, пока не подтвердили, что уже выехали с неё.
    bool transition;
    if (onCross) {
      transition = left < 0.45f || right < 0.45f;  // Условие выхода с метки.
    } else {
      transition = left > 0.75f && right > 0.75f;  // Условие входа на метку.
    }
    if (transition) {
      stableSamples++;
    } else {
      stableSamples = 0;
    }
    if (stableSamples >= CONFIRM_SAMPLES) {
      onCross = !onCross;
      stableSamples = 0;
      if (onCross) {
        crosses++;
        if (crosses >= TARGET_CROSSES) {
          break;
        }
      }
    }

    int correction = 0;  // На самой поперечной полосе проезжаем прямо.
    if (!onCross) {
      correction = int(LINE_GAIN * (left - right));
      correction = constrain(correction, -BASE_COMMAND, BASE_COMMAND);
    }
    setMotors(BASE_COMMAND - correction, BASE_COMMAND + correction);
    if (!pauseMs(10)) {
      break;
    }
  }
  stopMotors();
  Serial.print("Stopped. Crosses: ");  // Печатаем после остановки.
  Serial.println(crosses);
}

void loop() {
  // Опыт выполняется один раз в setup(). Для повторения перезапустите плату.
}
```

### Разбираем выполнение по шагам

В начале `crosses = 0`, `onCross = false`, то есть старт должен находиться вне метки. Внутри цикла сначала проверяется, не потеряна ли основная линия, затем выбирается условие перехода по текущему `onCross`.

`transition` — не новое состояние, а ответ «выполняется ли сейчас нужное условие входа или выхода». Только после `CONFIRM_SAMPLES` меняем `onCross`. Операция `!onCross` переводит false в true или наоборот.

Счёт увеличивается лишь в ветке нового true. Подтверждённый выход только разрешает считать следующую полосу. Когда достигли `TARGET_CROSSES`, `break` завершает цикл; ниже него стоят остановка и печать результата. Вывод после остановки не задерживает быстрый подсчёт во время движения.

Остальные ограничения остаются: SW2, потеря линии и общий предел 10 с. Если программа остановилась раньше третьей метки, по одному числу счётчика нельзя автоматически заключить, что сработала именно цель.

## 4. Выполнение опыта и проверка результата

1. Проведите робота руками через полосу и наблюдайте нормализованные значения диагностическим скетчем. Подтвердите различие обычной линии и метки.
2. Для моторного опыта начинайте вне метки. Разместите три полосы с известными промежутками.
3. Сравните фактическое число пересечённых полос и итоговый счёт. Широкая полоса должна считаться один раз.
4. Уменьшите ширину одной полосы либо увеличьте скорость и найдите границу пропусков. Меняйте только один фактор.
5. При двойном счёте исследуйте ложные выходы, шум и пороги. При пропуске — время подтверждения и длительность реального сигнала.

Если по условию центр корпуса должен попасть в зону, измерьте расстояние от датчиков до оси и отдельно спланируйте доезд. Не объявляйте это выполненным только по счётчику входов.

## 5. Самостоятельная работа

Добавьте режим «пропустить N меток и остановиться на следующей». Сначала запишите, в какой момент меняются счётчик и состояние, затем реализуйте. Для двух близких полос проверьте, достаточно ли между ними места и времени для подтверждённого выхода.

## Источники

- [ЦПМК. Умения и навыки практического тура](https://robot.mipt.ru/uchastnikam/reglament/requirements_26_27_practice/).
- [Приложение 2, подсчёт поперечных линий](https://robot.mipt.ru/uchastnikam/reglament/requirements_26_27_practice/).
