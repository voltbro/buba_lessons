const bool CALIBRATED=false;
const int N=8;
const float cm[N]={10,15,20,30,40,50,60,80};
const int rawTable[N]={3000,2450,2080,1550,1200,950,780,560}; // условные данные
float toCM(int x){
  if(!CALIBRATED)return -1;
  for(int i=0;i<N-1;i++)if(rawTable[i]<=rawTable[i+1])return -1;
  for(int i=0;i<N-1;i++)if(x<=rawTable[i]&&x>=rawTable[i+1]){
    float a=float(x-rawTable[i])/(rawTable[i+1]-rawTable[i]);
    return cm[i]+a*(cm[i+1]-cm[i]);
  }return -1;
}
void setup(){Serial.begin(115200);analogReadResolution(12);}
void loop(){int x=analogRead(28);Serial.print(x);Serial.print(' ');Serial.println(toCM(x),2);delay(60);}
