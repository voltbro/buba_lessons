#include <Adafruit_NeoPixel.h>
const bool CONFIRMED=false;
Adafruit_NeoPixel pixels(1,22,NEO_GRB+NEO_KHZ800); // проверить формат; тест одного пикселя
void setup(){if(!CONFIRMED)return;pixels.begin();pixels.setBrightness(24);pixels.clear();pixels.show();}
void loop(){if(!CONFIRMED){delay(100);return;}pixels.setPixelColor(0,pixels.Color(0,255,0));pixels.show();delay(500);pixels.clear();pixels.show();delay(500);}
