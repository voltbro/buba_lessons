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
const int TRIG=8,ECHO=9; // согласование 5 В обязательно (01.2)
void initUS(){pinMode(TRIG,OUTPUT);digitalWrite(TRIG,LOW);pinMode(ECHO,INPUT);}
float distanceCM(){
  digitalWrite(TRIG,LOW);delayMicroseconds(3);
  digitalWrite(TRIG,HIGH);delayMicroseconds(10);digitalWrite(TRIG,LOW);
  unsigned long t=pulseIn(ECHO,HIGH,25000);
  if(t==0)return -1;
  float d=t*0.0343f/2;
  return (d>=2 && d<=400)?d:-1;
}
void setup(){
  Serial.begin(115200);initDrive();
  initUS();if(!CONFIRMED){Serial.println("Check configuration first");return;} waitStart();
  unsigned long t0=millis();int nearCount=0;bool latched=false;
  while(millis()-t0<4500){float d=distanceCM();Serial.println(d,1);
    if(d<0)break;
    if(d<=25){latched=true;nearCount++;stopDrive();if(nearCount>=2)break;}
    else if(d>=30){latched=false;nearCount=0;}
    else nearCount=0;
    if(latched)stopDrive();else drive(70,70);
    delay(65);
  }stopDrive();
}

void loop(){delay(100);}
