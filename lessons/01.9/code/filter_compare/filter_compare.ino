const int PIN=26;
const float ALPHA=0.25f;
int window[5],pos=0;float ema;
int median5(){int a[5];for(int i=0;i<5;i++)a[i]=window[i];
  for(int i=1;i<5;i++){int v=a[i],j=i;while(j>0&&a[j-1]>v){a[j]=a[j-1];j--;}a[j]=v;}
  return a[2];}
void setup(){Serial.begin(115200);analogReadResolution(12);
  int x=analogRead(PIN);for(int &v:window)v=x;ema=x;}
void loop(){int x=analogRead(PIN);window[pos]=x;pos=(pos+1)%5;ema+=ALPHA*(x-ema);
  Serial.print("raw:");Serial.print(x);Serial.print("\tmed:");Serial.print(median5());
  Serial.print("\tema:");Serial.println(ema,1);delay(40);}
