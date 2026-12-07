// Pico / Pico 2, Arduino-Pico Earle Philhower. Монитор порта: 115200 бод.
// Задача опыта: настроить SSD1306 и передать столбцы четырёх цифр без графической библиотеки.
// SSD1306 128x64, штатное место A3: SDA GP4, SCL GP5, питание 3.3 В.
// Только штатная Wire.h; здесь выводим цифры, без графической библиотеки.
#include <Wire.h>
const int SDA_GPIO = 4;
const int SCL_GPIO = 5;
const uint8_t OLED_ADDRESS = 0x3C;  // У некоторых модулей 0x3D; проверьте сканером.
const int PAGE_COUNT = 8;           // Страница — полоса высотой 8 пикселей.
const int SCREEN_WIDTH = 128;       // Ширина экрана в пикселях.

// Каждая строка задаёт 5 столбцов цифры. Младший бит — верхний пиксель.
const uint8_t DIGITS[10][5] = {
    {0x3E, 0x51, 0x49, 0x45, 0x3E},  // 0
    {0x00, 0x42, 0x7F, 0x40, 0x00},  // 1
    {0x42, 0x61, 0x51, 0x49, 0x46},  // 2
    {0x21, 0x41, 0x45, 0x4B, 0x31},  // 3
    {0x18, 0x14, 0x12, 0x7F, 0x10},  // 4
    {0x27, 0x45, 0x45, 0x45, 0x39},  // 5
    {0x3C, 0x4A, 0x49, 0x49, 0x30},  // 6
    {0x01, 0x71, 0x09, 0x05, 0x03},  // 7
    {0x36, 0x49, 0x49, 0x49, 0x36},  // 8
    {0x06, 0x49, 0x49, 0x29, 0x1E}   // 9
};
bool displayReady = false;
unsigned int counter = 0;

// control=0x00: команды; control=0x40: столбцы пикселей.
bool sendBytes(uint8_t control, const uint8_t* bytes, int count) {
  Wire.beginTransmission(OLED_ADDRESS);
  Wire.write(control);
  for (int index = 0; index < count; index++) {
    Wire.write(bytes[index]);
  }
  int status = Wire.endTransmission();
  return status == 0;
}

void sendCommand(uint8_t command) {
  sendBytes(0x00, &command, 1);
}

void setCursor(int page, int column) {
  sendCommand(0xB0 | page);           // Номер страницы.
  sendCommand(column & 0x0F);         // Младшие 4 бита номера столбца.
  sendCommand(0x10 | (column >> 4));  // Старшие 4 бита номера столбца.
}

void clearDisplay() {
  uint8_t emptyColumns[16] = {0};
  for (int page = 0; page < PAGE_COUNT; page++) {
    setCursor(page, 0);
    for (int column = 0; column < SCREEN_WIDTH; column += 16) {
      sendBytes(0x40, emptyColumns, 16);  // Порции помещаются в буфер Wire.
    }
  }
}

void showNumber(unsigned int number) {
  number = number % 10000;  // На экране всегда четыре цифры: 0000..9999.
  setCursor(2, 20);
  unsigned int divisor = 1000;
  for (int position = 0; position < 4; position++) {
    int digit = number / divisor % 10;
    uint8_t columns[6] = {0};
    for (int column = 0; column < 5; column++) {
      columns[column] = DIGITS[digit][column];
    }
    sendBytes(0x40, columns, 6);  // Шестой, пустой столбец разделяет цифры.
    divisor = divisor / 10;
  }
}

void setup() {
  Serial.begin(115200);
  Wire.setSDA(SDA_GPIO);
  Wire.setSCL(SCL_GPIO);
  Wire.begin();
  delay(100);

  // Команды SSD1306: экран выключен во время настройки.
  const uint8_t initCommands[] = {
      0xAE,        // Выключить изображение.
      0xD5, 0x80,  // Тактирование контроллера.
      0xA8, 0x3F,  // 64 строки.
      0xD3, 0x00,  // Нулевое смещение.
      0x40,        // Первая строка изображения.
      0x8D, 0x14,  // Включить преобразователь питания.
      0x20, 0x02,  // Страничная адресация.
      0xA1, 0xC8,  // Ориентация изображения.
      0xDA, 0x12,  // Подключение строк для экрана 128x64.
      0x81, 0x60,  // Контраст.
      0xD9, 0xF1,  // Предзаряд.
      0xDB, 0x40,  // Уровень VCOMH.
      0xA4, 0xA6,  // Показать память экрана, без инверсии.
      0x2E,        // Выключить прокрутку.
      0xAF         // Включить изображение.
  };
  displayReady = sendBytes(0x00, initCommands, sizeof(initCommands));
  if (!displayReady) {
    Serial.println("SSD1306 not found: check address, power and SDA/SCL");
    return;
  }
  clearDisplay();
}

void loop() {
  if (displayReady) {
    showNumber(counter);
    counter++;
  }
  delay(500);
}
