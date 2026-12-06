# Урок 03.6. Захват и перемещение объектов

ВсОШ по робототехнике, сезон 2026/27.

Механический хват должен быть частью алгоритма, а не самостоятельной демонстрацией сервопривода. Разберём последовательность: подъезд, остановка, закрытие, перенос, открытие. На первом этапе работаем с простым лёгким объектом на ровном поле.

## 1. Что потребуется и как это работает

Понадобятся проверенный позиционный RC-сервопривод (01.10), совместимый хват и настроенные двигатели с энкодерами (02.5). Подберите открытое и закрытое положения по реальному механизму. У некоторых хватов закрытие означает не захват с подъёмом, а удержание или толкание предмета; не требуйте от механики того, чего она не может выполнить. Достаточно, чтобы после закрытия объект сохранял положение относительно робота при медленном движении.

Положение объекта и точки старта в упражнении известны; автоматическое распознавание можно добавить из 03.4–03.5. Важно, чтобы перед подачей команды сервоприводу робот остановился. Используем короткие перемещения по энкодерам, паузу для завершения движения серво и проверку результата каждого шага. Если движение завершилось по тайм-ауту, дальнейшее действие не выполняется. Это не проверка факта захвата: если датчика обратной связи нет, привод выполняет только заданное положение. Реальное удержание проверяется отдельно.

Работайте с лёгкой мишенью, держите руки вне зоны механики, выключайте питание при заклинивании. Перемещения в примере условные: 0,12 м к объекту, 0,20 м назад к месту разгрузки. Сначала измерьте геометрию, расстояние до мишени и безопасный диапазон импульсов, только затем разрешите запуск.

![Хват и объект перед роботом](assets/principle.svg)

Пример автономный: в папке скетча находится один `.ino`. В начале файла оставлены учебные знаки приводов и, где необходимо, геометрические параметры. Сначала выполните проверки 01.3 и 01.4, затем внесите свои значения и только после этого установите `CONFIRMED=true`. Старт — после нажатия и отпускания SB1 (GP12); до старта моторы выключены. По завершении или тайм-ауту они отключаются. Это остановка выбегом: оставьте запас свободного пространства и держите выключатель доступным.

## 2. Пример программы

### Сценарий переноса с проверкой завершения движения

[Скачать скетч `grip_transport.ino`](code/grip_transport/grip_transport.ino). Откройте его в Arduino IDE с выбранной платой из урока 01.1.

```cpp
#include <Servo.h>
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
const int LA=2, LB=3, RA=6, RB=7;
const int ENC_L_SIGN=1, ENC_R_SIGN=-1; // заменить по тесту 01.4
volatile int32_t nL=0,nR=0;
volatile uint8_t prevL=0,prevR=0;
const int8_t Q[16]={0,1,-1,0, -1,0,0,1, 1,0,0,-1, 0,-1,1,0};
uint8_t readAB(int a,int b){return (digitalRead(a)<<1)|digitalRead(b);}
void irqL(){uint8_t s=readAB(LA,LB);nL+=Q[(prevL<<2)|s];prevL=s;}
void irqR(){uint8_t s=readAB(RA,RB);nR+=Q[(prevR<<2)|s];prevR=s;}
void initEnc(){
  pinMode(LA,INPUT_PULLUP);pinMode(LB,INPUT_PULLUP);
  pinMode(RA,INPUT_PULLUP);pinMode(RB,INPUT_PULLUP);
  prevL=readAB(LA,LB);prevR=readAB(RA,RB);
  attachInterrupt(digitalPinToInterrupt(LA),irqL,CHANGE);
  attachInterrupt(digitalPinToInterrupt(LB),irqL,CHANGE);
  attachInterrupt(digitalPinToInterrupt(RA),irqR,CHANGE);
  attachInterrupt(digitalPinToInterrupt(RB),irqR,CHANGE);
}
void counts(int32_t &l,int32_t &r){
  noInterrupts();l=nL;r=nR;interrupts();
  l*=ENC_L_SIGN;r*=ENC_R_SIGN;
}
// Параметры колёс: внесите результаты калибровки перед CONFIRMED=true.
const float NL=1000, NR=1000; // отсчётов за оборот колеса, x4
const float DL=0.063f, DR=0.063f; // эффективные диаметры, м
const float B=0.140f; // эффективная колея, м
const float PI_F=3.14159265f;
float mL(int32_t n){return PI_F*DL*n/NL;}
float mR(int32_t n){return PI_F*DR*n/NR;}
const int START_PIN=12;
void waitStart(){
  pinMode(START_PIN,INPUT_PULLDOWN);
  while(digitalRead(START_PIN))delay(10);
  while(!digitalRead(START_PIN))delay(10);
  delay(35);
  while(digitalRead(START_PIN))delay(10);
  delay(100);
}
// Один закон для движения по прямой и поворота на месте.
// goalL, goalR — знаковые пути колёс в метрах (оба ненулевые).
bool moveWheels(float goalL,float goalR){
  int32_t l0,r0;counts(l0,r0);unsigned long t0=millis();
  const int sl=goalL>0?1:-1,sr=goalR>0?1:-1;
  float gl=abs(goalL),gr=abs(goalR);
  while(millis()-t0<8000){
    int32_t l,r;counts(l,r);
    float pl=sl*mL(l-l0),pr=sr*mR(r-r0);
    float remL=gl-pl,remR=gr-pr;
    if(remL<=0 && remR<=0){stopDrive();delay(300);return true;}
    float remain=max(remL,remR);
    int base=constrain(int(60+remain*240),60,130); // настроить по опыту
    int corr=constrain(int(220*(pl-pr)),-35,35);
    int ul=remL>0?constrain(base-corr,0,160):0;
    int ur=remR>0?constrain(base+corr,0,160):0;
    drive(sl*ul,sr*ur);delay(10);
  }
  stopDrive();delay(300);return false;
}
Servo grip;
const int OPEN_US=1450,CLOSED_US=1550; // заменить по 01.10
void gripTo(int us){grip.writeMicroseconds(us);delay(700);}
void setup(){
  Serial.begin(115200);initDrive();
  initEnc();if(!CONFIRMED){Serial.println("Check configuration first");return;} waitStart();
  grip.attach(20);gripTo(OPEN_US);
  if(!moveWheels(0.12f,0.12f)){Serial.println("Approach failed");return;}
  gripTo(CLOSED_US);
  if(!moveWheels(-0.20f,-0.20f)){Serial.println("Transport failed");return;}
  gripTo(OPEN_US);Serial.println("Sequence finished; verify object");
}

void loop(){delay(100);}
```

## 3. Проверка результата

Проведите испытание хвата на неподвижном роботе. Убедитесь, что положения не упираются в конструкцию и удерживают предмет. Затем запустите весь сценарий на свободной площадке. Проверьте, что робот не толкает предмет корпусом до захвата, не теряет при обратном движении и отпускает в требуемой зоне. Если захват неудачен, сначала улучшите механику и позиционирование. По отдельности повторите каждый этап.

## 4. Самостоятельная работа

Добавьте распознавание одиночного кубика до подъезда и запрет действия с башенкой. Предложите способ установить факт успешного перемещения: дополнительное измерение дальности в исходной зоне или визуальный осмотр при тренировке.

## Источники

- [ЦПМК. Умения и навыки практического тура](https://robot.mipt.ru/uchastnikam/reglament/requirements_26_27_practice/).
- [Конструктив и сменные хваты БУБА](https://robot.mipt.ru/uchastnikam/metodika/robot-assembly/).
- [Arduino-Pico: Servo](https://arduino-pico.readthedocs.io/en/latest/servo.html).
