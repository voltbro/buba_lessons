// Pico / Pico 2, Arduino-Pico Earle Philhower. Монитор порта: 115200 бод.
// OUT датчиков линии: левый GP27 / A1 / X6.2, правый GP28 / A2 / X6.1.
// Общий GND, сигналы ADC только 0..3.3 В. Моторы не включаем.
const int LINE_LEFT = 27;   // GP27 / X6.2: читаем показания левого датчика линии.
const int LINE_RIGHT = 28;  // GP28 / X6.1: читаем показания правого датчика линии.
const int SAMPLES = 64;  // Для одной калибровки читаем каждый датчик 64 раза.
// Если белое и чёрное отличаются меньше чем на 100 отсчётов, не используем
// такую калибровку. Это учебный порог; его выбирают с учётом шума датчиков.
const int MIN_CONTRAST = 100;

// Здесь сохраним показания каждого датчика над известными поверхностями.
// У левого и правого датчиков свои значения: они могут различаться.
int whiteLeft = 0;
int whiteRight = 0;
int blackLeft = 0;
int blackRight = 0;
// Нули выше — только начальные значения. Пока ничего не измерили,
// нельзя считать их настоящими показаниями над белым и чёрным.
bool haveWhite = false;  // Станет true после команды w и измерения белого.
bool haveBlack = false;  // Станет true после команды b и измерения чёрного.

// За один вызов накапливаем 64 показания каждого датчика и считаем среднее.
// Так случайное отклонение одного чтения меньше влияет на калибровку.
// Знак & в int& означает передачу переменной по ссылке, без копирования.
// Например, при вызове measure(whiteLeft, whiteRight) внутри функции
// left — другое имя для whiteLeft, а right — другое имя для whiteRight.
// Присваивая left и right, мы изменяем сами whiteLeft и whiteRight.
// Так функция записывает два результата в переменные вызывающего кода.
void measure(int& left, int& right) {
  // Сначала суммы пустые. В цикле будем добавлять к ним новые показания.
  long sumLeft = 0;
  long sumRight = 0;
  for (int sample = 0; sample < SAMPLES; sample++) {
    sumLeft += analogRead(LINE_LEFT);
    sumRight += analogRead(LINE_RIGHT);
    delay(4);
  }
  // Среднее = сумма показаний / количество чтений.
  // Результаты целые: дробную часть среднего отсчёта здесь отбрасываем.
  left = sumLeft / SAMPLES;
  right = sumRight / SAMPLES;
  // Печатаем опорные значения: их можно записать для следующих уроков.
  Serial.print("L ADC: ");
  Serial.print(left);
  Serial.print(" R ADC: ");
  Serial.println(right);
}

// Переводим показание одного датчика в общую шкалу: белое = 0, чёрное = 1.
// raw — что датчик показывает сейчас; white и black — результаты калибровки
// этого же датчика. Например: raw=2000, white=800, black=3200.
float blackLevel(int raw, int white, int black) {
  // raw - white: насколько текущее показание отличается от белого (1200).
  // black - white: весь промежуток между белым и чёрным (2400).
  // Делим первое на второе: получаем долю этого промежутка, 1200/2400 = 0.5.
  // При raw=white получим 0, при raw=black получим 1.
  // float(...) делает деление дробным. Без него два целых числа
  // 1200 / 2400 дали бы целый результат 0, и значение 0.5 потерялось бы.
  float value = float(raw - white) / (black - white);

  // Из-за шума или другой поверхности raw может выйти за калибровочные границы.
  // constrain оставляет числа от 0 до 1 без изменения, заменяет отрицательные
  // на 0, а числа больше 1 — на 1. Например: -0.1 -> 0; 0.5 -> 0.5; 1.2 -> 1.
  // Если black == white, делить нельзя: контраст проверяем в loop() ДО вызова.
  return constrain(value, 0.0f, 1.0f);
}

void setup() {
  Serial.begin(115200);
  // По умолчанию analogRead() возвращает 0..1023 (10 бит).
  // Переключаемся на 12 бит: 0..4095, как в опыте из урока 01.5.
  analogReadResolution(12);
  delay(1500);  // Даём USB-порту время появиться на компьютере.
  Serial.println("Send w over WHITE, then b over BLACK");
}

void loop() {
  // Если из монитора порта пришёл символ, читаем его как команду.
  if (Serial.available() > 0) {
    char command = Serial.read();
    if (command == 'w' || command == 'W') {
      // До отправки w разместите ОБА датчика над белым фоном.
      measure(whiteLeft, whiteRight);
      haveWhite = true;
    }
    if (command == 'b' || command == 'B') {
      // До отправки b разместите ОБА датчика над широким чёрным образцом.
      measure(blackLeft, blackRight);
      haveBlack = true;
    }
  }

  // Нужны обе опоры: белое И чёрное. Если хотя бы одной ещё нет,
  // выходим из этого вызова loop(). Arduino вызовет loop() снова,
  // и программа продолжит ждать команды. Контроллер не выключается.
  if (!haveWhite || !haveBlack) {
    delay(100);
    return;
  }
  // abs берёт модуль разности: чёрное может давать и большее, и меньшее число.
  // Если хотя бы один датчик почти не различает поверхности, дробь ненадёжна:
  // малый шум даст большую ошибку, а при равных опорах возникнет деление на ноль.
  if (abs(blackLeft - whiteLeft) < MIN_CONTRAST || abs(blackRight - whiteRight) < MIN_CONTRAST) {
    Serial.println("Low contrast: repeat calibration");
    delay(100);
    return;
  }

  // Опоры уже измерены и достаточно различаются. Теперь читаем поверхность
  // под датчиками и пересчитываем каждый канал по ЕГО белому и чёрному.
  int rawLeft = analogRead(LINE_LEFT);
  int rawRight = analogRead(LINE_RIGHT);
  float left = blackLevel(rawLeft, whiteLeft, blackLeft);
  float right = blackLevel(rawRight, whiteRight, blackRight);
  // Выводим два числа 0..1. Цифра 3 задаёт три знака после десятичной точки.
  Serial.print("L black: ");
  Serial.print(left, 3);
  Serial.print(" R black: ");
  Serial.println(right, 3);
  delay(100);
}
