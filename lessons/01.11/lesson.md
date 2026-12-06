# Урок 01.11. Работа с кнопками и светодиодной индикацией

ВсОШ по робототехнике, сезон 2026/27.

Программа робота часто должна ждать команду проверяющего, показать начало задания и сообщить о результате. Сделаем управление кнопками устойчивым к дребезгу и отделим его от действий робота.

## 1. Что потребуется и как это работает

SB1 и SB2 по карте 5.2.1G подключены к GP12 и GP13 и активны высоким уровнем. SB3 — аппаратный сброс. Сначала работаем со встроенным светодиодом Pico (`LED_BUILTIN`), он не требует дополнительных библиотек и подтверждает выполнение кода. Это не замена требованиям к цветовой индикации конкретного задания.

Механическая кнопка при изменении состояния может несколько раз замыкаться и размыкаться. Запоминаем последнее сырое значение и момент его изменения. Новое стабильное состояние принимаем, только если оно сохраняется 30 мс. Реакция происходит на переход в нажатое состояние, поэтому удержание не запускает действие повторно. В начале программа ждёт отпускания кнопки, если она была зажата при включении.

На БУБА есть адресная цепочка SK6812/совместимая на GP22. Для неё нужен специальный протокол, обычный `digitalWrite` не задаёт цвет. В дополнительном скетче используем распространённую библиотеку `Adafruit NeoPixel`, которую дома можно установить через Library Manager (поиск «Adafruit NeoPixel»). Она не входит в гарантированный перечень Servo/Wire/SPI, поэтому использовать на туре её можно только при наличии и разрешении организаторов. Число пикселей и порядок каналов RGB/GRB/RGBW проверьте по своему модулю. Используйте штатное питание и согласование платы; не подключайте 5-вольтовую ленту напрямую к Pico без проверки.

![Дребезг и стабильное состояние](assets/principle.svg)

## 2. Пример программы

### Две кнопки и встроенная индикация

[Скачать скетч `button_led.ino`](code/button_led/button_led.ino). Откройте его в Arduino IDE с выбранной платой из урока 01.1.

```cpp
struct Button {int pin;bool raw,stable;unsigned long since;
  void begin(int p){pin=p;pinMode(pin,INPUT_PULLDOWN);raw=stable=digitalRead(pin);since=millis();}
  bool pressed(){bool x=digitalRead(pin);unsigned long t=millis();
    if(x!=raw){raw=x;since=t;}if(raw!=stable&&t-since>=30){stable=raw;return stable;}return false;}
};
Button b1,b2;bool on=false;
void setup(){pinMode(LED_BUILTIN,OUTPUT);digitalWrite(LED_BUILTIN,LOW);b1.begin(12);b2.begin(13);}
void loop(){if(b1.pressed())on=!on;if(b2.pressed())on=false;digitalWrite(LED_BUILTIN,on);delay(2);}
```

### Дополнительный домашний пример: адресный LED

[Скачать скетч `pixel_optional.ino`](code/pixel_optional/pixel_optional.ino). Откройте его в Arduino IDE с выбранной платой из урока 01.1.

```cpp
#include <Adafruit_NeoPixel.h>
const bool CONFIRMED=false;
Adafruit_NeoPixel pixels(1,22,NEO_GRB+NEO_KHZ800); // проверить формат; тест одного пикселя
void setup(){if(!CONFIRMED)return;pixels.begin();pixels.setBrightness(24);pixels.clear();pixels.show();}
void loop(){if(!CONFIRMED){delay(100);return;}pixels.setPixelColor(0,pixels.Color(0,255,0));pixels.show();delay(500);pixels.clear();pixels.show();delay(500);}
```

## 3. Проверка результата

Нажмите SB1 несколько раз, затем удерживайте её. Встроенный LED переключается ровно один раз за нажатие. SB2 гасит светодиод. Для адресной цепочки сначала подтвердите тип модуля и библиотеку; скетч включает только один пиксель с небольшой яркостью. Если цвет неверный, проверьте порядок каналов. Если не работает, проверьте питание и направление DIN, не повышайте напряжение GPIO.

## 4. Самостоятельная работа

Добавьте состояние «выполняется», в котором повторное нажатие SB1 ничего не делает, и сигнал завершения. Примените неблокирующее ожидание по millis(). Для олимпиадного применения сверяйте цвет, продолжительность и момент индикации с заданием.

## Источники

- [ЦПМК. Умения и навыки практического тура](https://robot.mipt.ru/uchastnikam/reglament/requirements_26_27_practice/).
- [Карта платы](https://robot.mipt.ru/tools/interconnection-board/5.2.1G/).
- [Adafruit NeoPixel: справочник](https://learn.adafruit.com/adafruit-neopixel-uberguide/arduino-library-use).
