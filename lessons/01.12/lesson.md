# Урок 01.12. Работа с дисплеем по I2C

ВсОШ по робототехнике, сезон 2026/27.

Дисплей полезен там, где Serial Monitor недоступен: на поле можно показать номер зоны, число объектов или диагностический результат. Начнём с обнаружения устройства на шине и выведем число без необходимости устанавливать стороннюю графическую библиотеку.

## 1. Что потребуется и как это работает

Подключите OLED SSD1306 к A3 согласно 01.2: SDA — GP4, SCL — GP5. Проверьте VCC/GND и напряжение подтяжек. На I2C два сигнала, каждому ведомому устройству назначен адрес. Для SSD1306 часто встречается 0x3C, иногда 0x3D. В Arduino-Pico явно задаём выводы `Wire.setSDA(4)` и `Wire.setSCL(5)` перед `Wire.begin()`. Первый скетч проверяет ответы адресов 0x08–0x77 на 100 кГц.

Второй пример для распространённого SSD1306 128×64 с I2C и встроенным преобразователем питания. У другой геометрии, например 128×32, параметры инициализации другие. Передаём команды с управляющим байтом 0x00, данные — с 0x40. Экран состоит из восьми страниц по 8 вертикальных пикселей; для простого числа достаточно массива столбцов цифр 5×7. Это учебная реализация только для цифр, не полноценная библиотека графики. Буфер инициализации и порции данных небольшие, чтобы не зависеть от большого буфера Wire.

Если в домашней среде нужна графика, можно отдельно установить Adafruit SSD1306 и Adafruit GFX через Library Manager либо изучить пример ЦПМК. На туре наличие этих библиотек заранее не предполагаем. Наш минимальный вариант использует только регламентную `Wire.h`.

![Обмен с дисплеем](assets/principle.svg)

## 2. Пример программы

### Поиск устройств на шине

[Скачать скетч `i2c_scan.ino`](code/i2c_scan/i2c_scan.ino). Откройте его в Arduino IDE с выбранной платой из урока 01.1.

```cpp
#include <Wire.h>
void setup(){Serial.begin(115200);Wire.setSDA(4);Wire.setSCL(5);Wire.begin();Wire.setClock(100000);}
void loop(){for(int a=8;a<=0x77;a++){Wire.beginTransmission(a);if(Wire.endTransmission()==0){Serial.print("0x");Serial.println(a,HEX);}}Serial.println("---");delay(2000);}
```

### Минимальный вывод числа на SSD1306 128×64

[Скачать скетч `oled_digits.ino`](code/oled_digits/oled_digits.ino). Откройте его в Arduino IDE с выбранной платой из урока 01.1.

```cpp
#include <Wire.h>
const uint8_t ADDR=0x3C;
const uint8_t DIGIT[10][5]={{0x3E,0x51,0x49,0x45,0x3E},{0,0x42,0x7F,0x40,0},{0x42,0x61,0x51,0x49,0x46},{0x21,0x41,0x45,0x4B,0x31},{0x18,0x14,0x12,0x7F,0x10},{0x27,0x45,0x45,0x45,0x39},{0x3C,0x4A,0x49,0x49,0x30},{1,0x71,9,5,3},{0x36,0x49,0x49,0x49,0x36},{6,0x49,0x49,0x29,0x1E}};
bool send(uint8_t kind,const uint8_t *p,int n){Wire.beginTransmission(ADDR);Wire.write(kind);for(int i=0;i<n;i++)Wire.write(p[i]);return Wire.endTransmission()==0;}
bool cmd(uint8_t c){return send(0,&c,1);}
void position(int page,int col){cmd(0xB0|page);cmd(col&15);cmd(0x10|(col>>4));}
void clearOLED(){uint8_t zero[16]={0};for(int page=0;page<8;page++){position(page,0);for(int k=0;k<8;k++)send(0x40,zero,16);}}
bool ready=false;
void setup(){Wire.setSDA(4);Wire.setSCL(5);Wire.begin();Wire.setClock(100000);delay(100);
  const uint8_t init[]={0xAE,0xD5,0x80,0xA8,0x3F,0xD3,0,0x40,0x8D,0x14,0x20,0x02,0xA1,0xC8,0xDA,0x12,0x81,0x60,0xD9,0xF1,0xDB,0x40,0xA4,0xA6,0x2E,0xAF};
  ready=send(0,init,sizeof(init));if(ready)clearOLED();}
void number(unsigned n){n%=10000;position(2,20);unsigned div=1000;for(int i=0;i<4;i++){uint8_t buf[6]={0};for(int j=0;j<5;j++)buf[j]=DIGIT[n/div%10][j];send(0x40,buf,6);div/=10;}}
void loop() {
  static unsigned n=0;
  if(ready)number(n++);
  delay(500);
}
```

## 3. Проверка результата

Сначала запустите сканер. Если ответ есть, внесите адрес во второй скетч. На экране должно меняться четырёхзначное число. При наличии ответа, но пустом экране проверьте модель контроллера, геометрию, питание и последовательность инициализации. При отсутствии ответа не перебирайте случайные напряжения, проверьте соединение и подтяжки.

## 4. Самостоятельная работа

Замените счётчик на показание АЦП или число обнаруженных объектов. Проверьте, что изменение числа не вызывает остаточных символов. Сравните вывод на экран с Serial Monitor. В движущемся роботе не перерисовывайте весь дисплей в каждом шаге регулятора.

## Источники

- [ЦПМК. Умения и навыки практического тура](https://robot.mipt.ru/uchastnikam/reglament/requirements_26_27_practice/).
- [Arduino-Pico: Wire](https://arduino-pico.readthedocs.io/en/latest/wire.html).
- [Примеры ЦПМК](https://robot.mipt.ru/uchastnikam/metodika/code/).
- [SSD1306: документация контроллера](https://www.solomon-systech.com/product/ssd1306/).
