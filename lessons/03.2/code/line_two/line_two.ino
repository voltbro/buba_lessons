// Учебная привязка X1 = левый, X2 = правый. Проверьте на подставке.
const int L1=10, L2=11, R1=14, R2=15;
const int MOTOR_L_SIGN=1, MOTOR_R_SIGN=-1; // заменить по тесту 01.3
const bool CONFIRMED=false; // true только после проверки знаков и монтажа
void motor(int a,int b,int u) {
  u=constrain(u,-255,255);
  if(u>=0){analogWrite(b,0);analogWrite(a,u);}
  else {analogWrite(a,0);analogWrite(b,-u);}
}
void drive(int l,int r){motor(L1,L2,l*MOTOR_L_SIGN);motor(R1,R2,r*MOTOR_R_SIGN);}
void stopDrive(){drive(0,0);} // выбег, не мгновенная остановка
void initDrive(){
  const int pins[]={L1,L2,R1,R2}; for(int p: pins){pinMode(p,OUTPUT);digitalWrite(p,LOW);}
  analogWriteRange(255); analogWriteFreq(20000);
  stopDrive();
}
const int START_PIN=12;
void waitStart(){
  pinMode(START_PIN,INPUT_PULLDOWN);
  while(digitalRead(START_PIN))delay(10);
  while(!digitalRead(START_PIN))delay(10);
  delay(35);
  while(digitalRead(START_PIN))delay(10);
  delay(100);
}
const int LINE_L=26, LINE_R=27;
// Калибровка датчиков: внесите средние белого и чёрного из 01.6.
const int WL=800, BL=3200, WR=800, BR=3200;
float darkness(int raw,int white,int black){
  if(abs(black-white)<100)return 0; // непригодная калибровка
  return constrain(float(raw-white)/(black-white),0.0f,1.0f);
}
float leftDark(){return darkness(analogRead(LINE_L),WL,BL);}
float rightDark(){return darkness(analogRead(LINE_R),WR,BR);}
bool lineCalOK(){return abs(BL-WL)>=100 && abs(BR-WR)>=100;}
void setup(){
  Serial.begin(115200);initDrive();
  analogReadResolution(12);if(!lineCalOK())return;if(!CONFIRMED){Serial.println("Check configuration first");return;} waitStart();
  const int BASE=85;const float KP=100;
  unsigned long t0=millis(),lastSeen=t0;
  while(millis()-t0<6000){float l=leftDark(),r=rightDark();unsigned long now=millis();
    if(l>0.10f||r>0.10f)lastSeen=now;
    if(now-lastSeen>250)break;
    int c=constrain(int(KP*(l-r)),-BASE,BASE);drive(BASE-c,BASE+c);delay(10);
  }stopDrive();
}

void loop(){delay(100);}
