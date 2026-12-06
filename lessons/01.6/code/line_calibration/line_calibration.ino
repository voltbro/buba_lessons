int w[2]={0,0},b[2]={0,0};bool haveW=false,haveB=false;
const int pins[2]={26,27};
void measure(int *v){
  long sum[2]={0,0};for(int k=0;k<64;k++){
    for(int j=0;j<2;j++)sum[j]+=analogRead(pins[j]);delay(4);
  }for(int j=0;j<2;j++)v[j]=sum[j]/64;
  Serial.print(v[0]);Serial.print(' ');Serial.println(v[1]);
}
float norm(int x,int a,int z){return constrain(float(x-a)/(z-a),0.0f,1.0f);}
void setup(){Serial.begin(115200);analogReadResolution(12);}
void loop(){
  if(Serial.available()){
    char c=Serial.read();if(c=='w'){measure(w);haveW=true;}if(c=='b'){measure(b);haveB=true;}
  }
  if(haveW&&haveB){
    if(abs(b[0]-w[0])<100||abs(b[1]-w[1])<100)Serial.println("Low contrast");
    else{Serial.print(norm(analogRead(26),w[0],b[0]),3);Serial.print(' ');
      Serial.println(norm(analogRead(27),w[1],b[1]),3);}
  }delay(100);
}
