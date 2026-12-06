// ТОЛЬКО тест вычислений: эти данные не предназначены для реального заезда.
const bool SENIOR=false;
const int8_t initial[10]={0,1,2,1,0,2,1,2,0,1};
// 9 класс: биты соответствуют классам 0,1,2; старшие: 1,2,3.
int resultMask(const int8_t *a,bool senior){
  int sum[4]={0,0,0,0};
  for(int i=0;i<10;i++){int k=a[i];if(k<0||k>(senior?3:2))return -1;sum[k]+=i;}
  int offset=senior?1:0;int mask=0;
  for(int j=0;j<3;j++)if(sum[j+offset]&1)mask|=1<<j;
  return mask;
}
void setup(){Serial.begin(115200);}
void loop(){Serial.print("mask = ");Serial.println(resultMask(initial,SENIOR));delay(1000);}
