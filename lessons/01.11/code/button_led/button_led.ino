// Pico / Pico 2, Arduino-Pico Earle Philhower. Монитор порта: 115200 бод.
// Задача опыта: получать одно событие на одно устойчивое нажатие, а не на каждый проход loop().
// SW1/SB1 = GP12, SW2/SB2 = GP13. Нажата = HIGH; внешние цепи уже на плате.
const int SW1 = 12;                    // Первое нажатие включает LED, следующее выключает.
const int SW2 = 13;                    // Нажатие всегда выключает LED.
const unsigned long DEBOUNCE_MS = 30;  // Время устойчивого уровня, мс.
const int BUTTON_COUNT = 2;
const int BUTTON_PINS[BUTTON_COUNT] = {SW1, SW2};
bool lastRaw[BUTTON_COUNT];      // Последнее прочитанное состояние.
bool stableState[BUTTON_COUNT];  // Принятое устойчивое состояние.
unsigned long changedMs[BUTTON_COUNT];
bool ledOn = false;

// true только один раз при переходе в устойчивое нажатое состояние.
bool wasPressed(int button) {
  bool raw = digitalRead(BUTTON_PINS[button]) == HIGH;
  unsigned long nowMs = millis();
  if (raw != lastRaw[button]) {
    lastRaw[button] = raw;
    changedMs[button] = nowMs;
  }
  if (raw != stableState[button] && nowMs - changedMs[button] >= DEBOUNCE_MS) {
    stableState[button] = raw;
    return raw;
  }
  return false;
}

void setup() {
  pinMode(LED_BUILTIN, OUTPUT);  // Встроенный LED Pico без Wi-Fi.
  digitalWrite(LED_BUILTIN, LOW);
  for (int button = 0; button < BUTTON_COUNT; button++) {
    pinMode(BUTTON_PINS[button], INPUT);
    bool pressed = digitalRead(BUTTON_PINS[button]) == HIGH;
    lastRaw[button] = pressed;
    stableState[button] = pressed;
    changedMs[button] = millis();
  }
}

void loop() {
  if (wasPressed(0)) {
    ledOn = !ledOn;
  }
  if (wasPressed(1)) {
    ledOn = false;
  }
  digitalWrite(LED_BUILTIN, ledOn);
  delay(2);
}
