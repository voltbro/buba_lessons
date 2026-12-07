// Pico / Pico 2, Arduino-Pico Earle Philhower. Монитор порта: 115200 бод.
// Задача опыта: измерить вращение колёс, не включая моторы; найти знаки и отсчёты за оборот x4.
// Поднимите колёса и вращайте их рукой. Моторы не включаем.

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

void setup() {
  Serial.begin(115200);
  beginEncoders();
}

void loop() {
  int32_t left;
  int32_t right;
  readEncoders(left, right);
  Serial.print("L ticks: ");
  Serial.print(left);
  Serial.print(" R ticks: ");
  Serial.println(right);
  delay(200);
}
