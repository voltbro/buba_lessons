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
