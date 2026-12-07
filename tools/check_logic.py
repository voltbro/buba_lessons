#!/usr/bin/env python3
"""Check lesson calculations with native C++ stubs; no board access or upload.

Requires g++. Artifacts go to build/style-checks. These checks cover arithmetic,
encoder transitions and simulated stop/timeout paths, not physical hardware.
"""
from pathlib import Path
import subprocess,json
ROOT=Path(__file__).resolve().parents[1]
OUT=ROOT/'build/style-checks'
OUT.mkdir(parents=True,exist_ok=True)
PREAMBLE=r'''
#include <cassert>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <functional>
#include <algorithm>
#include <iostream>
using std::abs;
constexpr int LOW=0,HIGH=1,INPUT=0,OUTPUT=1,INPUT_PULLUP=2,CHANGE=3;
int pins[40]={};
int pwm[40]={};
int adc[40]={};
unsigned long clockMs=0;
unsigned long echoUs=0;
std::function<void()> copyHook;
struct Console {
 void begin(int){}
 int available(){return 0;}
 char read(){return 0;}
 template<class... T> void print(T... args){}
 template<class... T> void println(T... args){}
} Serial;
template<class T> T constrain(T x,T a,T b){return std::max(a,std::min(b,x));}
using std::max;
int digitalRead(int pin){return pins[pin];}
void digitalWrite(int pin,int v){pins[pin]=v;}
void analogWrite(int pin,int v){pwm[pin]=v;}
int analogRead(int pin){return adc[pin];}
void analogReadResolution(int){}
void analogWriteRange(int){}
void analogWriteFreq(int){}
void pinMode(int,int){}
int digitalPinToInterrupt(int pin){return pin;}
void attachInterrupt(int,void(*)(),int){}
void noInterrupts(){if(copyHook)copyHook();}
void interrupts(){}
unsigned long millis(){return clockMs++;}
void delay(unsigned long ms){clockMs+=ms;}
void delayMicroseconds(unsigned long){}
unsigned long pulseIn(int,int,unsigned long){return echoUs;}
bool closeEnough(double a,double b){return std::abs(a-b)<0.0001;}
'''
tests={
'encoder_test':r'''
int main(){
 beginEncoders();
 for(auto state: {1,3,2,0}) {
  pins[LEFT_A]=state/2; pins[LEFT_B]=state%2; leftEncoderEdge();
 }
 assert(countLeft==4);
 for(auto state: {2,3,1,0}) {
  pins[LEFT_A]=state/2; pins[LEFT_B]=state%2; leftEncoderEdge();
 }
 assert(countLeft==0);
 pins[LEFT_A]=1; pins[LEFT_B]=1; leftEncoderEdge();
 assert(countLeft==0); // Недопустимый переход 00 -> 11.
 countLeft=7; countRight=9;
 int32_t left,right; readEncoders(left,right);
 assert(left==7*ENCODER_LEFT_SIGN && right==9*ENCODER_RIGHT_SIGN);
}
''',
'line_calibration':r'''
int main(){
 assert(closeEnough(blackLevel(800,800,3200),0));
 assert(closeEnough(blackLevel(3200,800,3200),1));
 assert(closeEnough(blackLevel(2000,3200,800),0.5));
 assert(closeEnough(blackLevel(4095,800,3200),1));
 assert(closeEnough(blackLevel(0,800,3200),0));
 adc[LINE_LEFT]=1234;adc[LINE_RIGHT]=2345;
 int left,right;measure(left,right);assert(left==1234 && right==2345);
}
''',
'sharp_calibration':r'''
int main(){
 for(int i=0;i<TABLE_SIZE;i++)assert(closeEnough(distanceCm(VOLTAGE_V[i]),DISTANCE_CM[i]));
 float halfway=(VOLTAGE_V[0]+VOLTAGE_V[1])/2;
 assert(closeEnough(distanceCm(halfway),12.0));
 assert(distanceCm(0.1f)==-1 && distanceCm(3.0f)==-1);
}
''',
'filter_compare':r'''
int main(){
 int values[]={900,10,40,30,20};
 std::copy(values,values+5,samples);assert(median()==30);
 for(int i=0;i<5;i++)assert(samples[i]==values[i]);
 adc[SENSOR_GPIO]=100;setup();adc[SENSOR_GPIO]=400;loop();
 assert(closeEnough(smoothed,175));assert(nextSample==1);
}
''',
'ultrasonic':r'''
int main(){
 echoUs=0;assert(distanceCm()==-1);
 echoUs=1000;assert(closeEnough(distanceCm(),17.15));
 echoUs=50;assert(distanceCm()==-1);
 echoUs=25000;assert(distanceCm()==-1);
}
''',
'wheel_pi':r'''
int main(){
 pins[START_BUTTON]=LOW; pins[STOP_BUTTON]=HIGH;
 assert(!waitForStart()); // SW2 отменяет ожидание старта.
 pins[START_BUTTON]=HIGH;
 assert(!waitForStart()); // Обе кнопки: остановка имеет приоритет.
 pins[STOP_BUTTON]=LOW;
 assert(waitForStart());  // Начинаем по нажатию, отпускать SW1 не требуется.
 float integral=0;int command=piCommand(0,0.05f,integral);
 assert(closeEnough(integral,1.35));assert(command==111);
 integral=0;assert(piCommand(-10,0.05f,integral)==COMMAND_LIMIT);assert(integral==0);
 integral=0;assert(piCommand(10,0.05f,integral)==0);assert(integral==0);
 integral=80;piCommand(0.2f,0.05f,integral);assert(integral<80);
}
''',
'move_distance':r'''
void assertStopped(){assert(pwm[LEFT_IN1]==0 && pwm[LEFT_IN2]==0 && pwm[RIGHT_IN1]==0 && pwm[RIGHT_IN2]==0);}
int main(){
 beginMotors();pins[STOP_BUTTON]=HIGH;
 assert(!moveWheels(.04f,.04f));assertStopped();
 pins[STOP_BUTTON]=LOW;clockMs=0;
 assert(!moveWheels(.04f,.04f));assertStopped(); // Энкодеры стоят: тайм-аут.
 clockMs=0;copyHook=[](){countLeft+=100;countRight-=100;};
 assert(moveWheels(.04f,.04f));assertStopped();
 clockMs=0;copyHook=[](){countLeft-=100;countRight+=100;};
 assert(moveWheels(-.04f,-.04f));assertStopped();
 clockMs=0;copyHook=[](){countLeft-=100;countRight-=100;};
 assert(moveWheels(-.04f,.04f));assertStopped();
}
''',
'height_class':r'''
int main(){
 assert(classify(-1)==-1);
 for(int n=0;n<=3;n++)assert(classify(35-5*n)==n);
 assert(classify(33)==-1);assert(classify(15)==-1);
 echoUs=0;assert(medianDistanceCm()==-1);
 echoUs=1000;assert(closeEnough(medianDistanceCm(),17.15));
}
''',
'warehouse_logic':r'''
int main(){
 assert(resultMask(initial,false)==2);
 int8_t unknown[10]={};unknown[4]=-1;assert(resultMask(unknown,false)==-1);
 int8_t senior[10]={};senior[1]=3;
 assert(resultMask(senior,true)==4);assert(resultMask(senior,false)==-1);
}
''',
'city_report':r'''
int main(){
 assert(checksum(initial)==15725);
 int8_t unknown[9]={};unknown[2]=-1;assert(checksum(unknown)==-1);
}
''',
}
report=[]
for name,body in tests.items():
 ino=next(ROOT.glob('lessons/*/code/'+name+'/'+name+'.ino'))
 src=OUT/(name+'.cpp');src.write_text(PREAMBLE+'\n#include "'+str(ino)+'"\n'+body)
 exe=OUT/name
 subprocess.run(['g++','-std=c++17','-O0',str(src),'-o',str(exe)],check=True)
 p=subprocess.run([str(exe)],capture_output=True,text=True)
 report.append({'sketch':str(ino.relative_to(ROOT)),'ok':p.returncode==0,'output':p.stdout+p.stderr})
 print(('PASS ' if p.returncode==0 else 'FAIL ')+name,flush=True)
(OUT/'logic-report.json').write_text(json.dumps(report,indent=2,ensure_ascii=False)+'\n')
assert all(r['ok'] for r in report)
