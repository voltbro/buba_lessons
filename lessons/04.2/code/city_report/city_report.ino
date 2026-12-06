// Искусственные данные: только для проверки вычислений.
const int8_t initial[9]={2,0,1,0,2,1,0,1,2};
int32_t checksum(const int8_t *a){int32_t s=0,p=1;for(int i=0;i<9;i++){
  if(a[i]<0||a[i]>2)return -1;s+=a[i]*p;p*=3;
}return s;}
void printGroup(int k){bool first=true;for(int i=0;i<9;i++)if(initial[i]==k){
  if(!first)Serial.print(',');Serial.print(i+1);first=false;
}Serial.println();}
void setup(){Serial.begin(115200);}
void loop(){printGroup(2);printGroup(1);Serial.println(checksum(initial));delay(1000);}
