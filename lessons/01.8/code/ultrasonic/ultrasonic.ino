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
void setup(){Serial.begin(115200);initUS();}
void loop(){Serial.println(distanceCM(),1);delay(65);}
