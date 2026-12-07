// Pico / Pico 2, Arduino-Pico Earle Philhower. Монитор порта: 115200 бод.
// Задача опыта: увидеть действие каждого входа драйвера и записать направления четырёх включений.
// Номера GPIO контроллера Pico, а не номера ножек на его корпусе.
// Каждый двигатель управляется двумя входами драйвера: IN1 и IN2.
// В этом примере X1 — левый двигатель, X2 — правый.
// Для вращения подаём HIGH или ШИМ на один вход, второй держим в LOW.
const int LEFT_IN1 = 10;   // GP10: HIGH включает левый мотор в прямом направлении; LEFT_IN2 = LOW.
const int LEFT_IN2 = 11;   // GP11: HIGH включает левый мотор в обратном направлении; LEFT_IN1 = LOW.
const int RIGHT_IN1 = 14;  // GP14: HIGH включает правый мотор в прямом направлении; RIGHT_IN2 = LOW.
const int RIGHT_IN2 = 15;  // GP15: HIGH включает правый мотор в обратном направлении; RIGHT_IN1 = LOW.
const int START_BUTTON = 12;  // GP12: нажмите SB1 для запуска теста; на входе появится HIGH.

void setup() {
  // Настраиваем четыре вывода управления двигателями.
  pinMode(LEFT_IN1, OUTPUT);
  pinMode(LEFT_IN2, OUTPUT);
  pinMode(RIGHT_IN1, OUTPUT);
  pinMode(RIGHT_IN2, OUTPUT);

  // Пока все входы драйверов равны нулю, двигатели выключены.
  digitalWrite(LEFT_IN1, LOW);
  digitalWrite(LEFT_IN2, LOW);
  digitalWrite(RIGHT_IN1, LOW);
  digitalWrite(RIGHT_IN2, LOW);

  // Диапазон ШИМ по умолчанию: 0..255. Задаём частоту 20 кГц.
  // По умолчанию частота 1 кГц; в этом опыте выбираем 20 кГц.
  analogWriteFreq(20000);

  // Ждём нажатия кнопки SB1.
  pinMode(START_BUTTON, INPUT);  // Внешняя цепь кнопки уже есть на плате.
  while (digitalRead(START_BUTTON) == LOW) {
    delay(10);
  }

  // 1. Левое колесо: прямое направление, 700 мс.
  analogWrite(LEFT_IN1, 90);
  delay(700);

  // Выключаем двигатель и ждём 800 мс.
  analogWrite(LEFT_IN1, 0);
  delay(800);

  // 2. Левое колесо: обратное направление, 700 мс.
  analogWrite(LEFT_IN2, 90);
  delay(700);

  // Выключаем двигатель и ждём 800 мс.
  analogWrite(LEFT_IN2, 0);
  delay(800);

  // 3. Правое колесо: прямое направление, 700 мс.
  analogWrite(RIGHT_IN1, 90);
  delay(700);

  // Выключаем двигатель и ждём 800 мс.
  analogWrite(RIGHT_IN1, 0);
  delay(800);

  // 4. Правое колесо: обратное направление, 700 мс.
  analogWrite(RIGHT_IN2, 90);
  delay(700);

  // Завершаем тест: выключаем оба двигателя.
  analogWrite(LEFT_IN1, 0);
  analogWrite(LEFT_IN2, 0);
  analogWrite(RIGHT_IN1, 0);
  analogWrite(RIGHT_IN2, 0);
}

void loop() {
  // Тест выполняется один раз в setup().
  // Для повторения заново включите контроллер.
}
