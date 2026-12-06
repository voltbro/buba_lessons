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
const bool CALIBRATED=false;
const float EMPTY_DISTANCE_CM=35.0f,H=5.0f,TOL=1.5f; // только пример
float medianDistance(){float a[5];bool ok=true;
  for(int i=0;i<5;i++){a[i]=distanceCM();if(a[i]<0)ok=false;delay(65);}if(!ok)return -1;
  for(int i=1;i<5;i++){float v=a[i];int j=i;while(j>0&&a[j-1]>v){a[j]=a[j-1];j--;}a[j]=v;}return a[2];}
int classify(float d){if(!CALIBRATED||d<0)return -1;float h=EMPTY_DISTANCE_CM-d;int best=-1;float err=TOL;
  for(int k=0;k<=3;k++){float e=abs(h-k*H);if(e<=err){err=e;best=k;}}return best;}
void setup(){Serial.begin(115200);initUS();}
void loop(){float d=medianDistance();Serial.print(d,1);Serial.print(' ');Serial.println(classify(d));delay(200);}
