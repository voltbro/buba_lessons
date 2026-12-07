// Pico / Pico 2, Arduino-Pico Earle Philhower. Монитор порта: 115200 бод.
// Задача опыта: решать ехать/стоять по достоверному расстоянию и памяти близкого препятствия.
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

// HC-SR04: +5 В от X20, общий GND. XS2 замкнута, XS1 разомкнута.
// Echo идёт через делитель платы: нельзя подавать 5 В прямо на GPIO Pico.
const int TRIGGER = 8;                        // GP8 / X15.5: выход запуска датчика.
const int ECHO = 9;                           // GP9 / X15.6: вход импульса Echo после делителя.
const unsigned long ECHO_TIMEOUT_US = 25000;  // Предельное ожидание, мкс.

void beginUltrasonic() {
  pinMode(TRIGGER, OUTPUT);
  digitalWrite(TRIGGER, LOW);
  pinMode(ECHO, INPUT);
}

float distanceCm() {
  digitalWrite(TRIGGER, LOW);
  delayMicroseconds(3);
  digitalWrite(TRIGGER, HIGH);
  delayMicroseconds(10);
  digitalWrite(TRIGGER, LOW);

  unsigned long durationUs = pulseIn(ECHO, HIGH, ECHO_TIMEOUT_US);
  if (durationUs == 0) {
    return -1;  // Тайм-аут: расстояние неизвестно, а не равно нулю.
  }
  // 0.0343 см/мкс — скорость звука; путь до цели и обратно делим на 2.
  float distance = durationUs * 0.0343f / 2;
  if (distance < 2 || distance > 400) {
    return -1;  // За пределами принятого рабочего диапазона датчика.
  }
  return distance;
}

const int BASE_COMMAND = 70;  // ШИМ, не скорость в м/с.
const float STOP_DISTANCE_CM = 25;
const float CLEAR_DISTANCE_CM = 30;  // Разные пороги создают гистерезис.
const int REQUIRED_NEAR = 2;
const unsigned long RUN_MS = 4500;

void setup() {
  Serial.begin(115200);
  beginMotors();
  beginUltrasonic();
  if (!waitForStart()) {
    return;
  }
  unsigned long startedMs = millis();
  int nearSamples = 0;
  bool obstacleSeen = false;

  while (millis() - startedMs < RUN_MS && !stopRequested()) {
    float distance = distanceCm();
    if (distance < 0) {
      break;  // Нет достоверного эха: не считаем путь свободным.
    }
    if (distance <= STOP_DISTANCE_CM) {
      obstacleSeen = true;
      nearSamples++;
      stopMotors();  // Реагируем уже на первое близкое измерение.
      if (nearSamples >= REQUIRED_NEAR) {
        break;
      }
    } else if (distance >= CLEAR_DISTANCE_CM) {
      // Сброс памяти только у дальнего порога: колебания около 25 см не перезапускают моторы.
      obstacleSeen = false;
      nearSamples = 0;
    } else {
      nearSamples = 0;
    }

    if (obstacleSeen) {
      stopMotors();
    } else {
      setMotors(BASE_COMMAND, BASE_COMMAND);
    }
    if (!pauseMs(65)) {
      break;
    }
  }
  stopMotors();
  Serial.println("Stopped");
}

void loop() {
  // Опыт выполняется один раз в setup(). Для повторения перезапустите плату.
}
