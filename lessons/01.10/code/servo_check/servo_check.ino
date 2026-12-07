// Pico / Pico 2, Arduino-Pico Earle Philhower. Монитор порта: 115200 бод.
// Задача опыта: найти воспроизводимые положения разгруженной сервы в малом диапазоне импульсов.
// Позиционная серва без нагрузки. X11: 1=GP20, 2=+5 В, 3=GND.
// X12: 1=GND, 2=+5 В, 3=GP21. Порядок контактов отличается!
#include <Servo.h>          // Штатная библиотека Arduino-Pico, не версия для AVR.
const int SERVO_GPIO = 20;  // GP20: импульсы задают положение сервы на X11; для X12 укажите 21.
Servo servo;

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

void setup() {
  Serial.begin(115200);
  pinMode(SERVO_GPIO, OUTPUT);
  digitalWrite(SERVO_GPIO, LOW);  // До команды старта импульсов нет.
  if (!waitForStart()) {
    return;
  }

  // Малый диапазон около середины; длительности в микросекундах.
  servo.attach(SERVO_GPIO, 1000, 2000);
  servo.writeMicroseconds(1500);
  bool continueTest = pauseMs(600);

  for (int pulseUs = 1500; pulseUs >= 1400 && continueTest; pulseUs -= 10) {
    servo.writeMicroseconds(pulseUs);
    continueTest = pauseMs(40);
  }
  if (continueTest) {
    continueTest = pauseMs(500);
  }
  for (int pulseUs = 1400; pulseUs <= 1600 && continueTest; pulseUs += 10) {
    servo.writeMicroseconds(pulseUs);
    continueTest = pauseMs(40);
  }
  if (continueTest) {
    servo.writeMicroseconds(1500);
    pauseMs(600);
  }

  servo.detach();  // Снимает импульсы, но не отключает питание +5 В.
  pinMode(SERVO_GPIO, OUTPUT);
  digitalWrite(SERVO_GPIO, LOW);
  Serial.println("Finished; servo pulses off");
}

void loop() {
  // Опыт выполняется один раз в setup(). Для повторения перезапустите плату.
}
