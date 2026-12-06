const int START_PIN=12;
void waitStart(){
  pinMode(START_PIN,INPUT_PULLDOWN);
  while(digitalRead(START_PIN))delay(10);
  while(!digitalRead(START_PIN))delay(10);
  delay(35);
  while(digitalRead(START_PIN))delay(10);
  delay(100);
}
#include <Servo.h>
Servo grip;
const bool CONFIRMED=false; // только после осмотра привода и рычага
void setup(){
  if(!CONFIRMED)return;waitStart();grip.attach(20);grip.writeMicroseconds(1500);delay(600);
  for(int us=1500;us>=1400;us-=10){grip.writeMicroseconds(us);delay(40);}
  delay(500);for(int us=1400;us<=1600;us+=10){grip.writeMicroseconds(us);delay(40);}
  delay(500);grip.writeMicroseconds(1500);
}
void loop(){delay(100);}
