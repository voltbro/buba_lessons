#include <Wire.h>
void setup(){Serial.begin(115200);Wire.setSDA(4);Wire.setSCL(5);Wire.begin();Wire.setClock(100000);}
void loop(){for(int a=8;a<=0x77;a++){Wire.beginTransmission(a);if(Wire.endTransmission()==0){Serial.print("0x");Serial.println(a,HEX);}}Serial.println("---");delay(2000);}
