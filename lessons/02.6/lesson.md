# Урок 02.6. Поворот на заданный угол

ВсОШ по робототехнике, сезон 2026/27.

Дифференциальный робот может развернуться почти на месте. Свяжем угол поворота с расстоянием, которое должно проехать каждое колесо, и проверим этот расчёт на поле.

## 1. Что потребуется и как это работает

Введём положительное направление поворота против часовой стрелки при виде сверху. Колея B — расстояние между линиями контакта колёс. Для поворота на месте ΔsL=−B·θ/2, ΔsR=+B·θ/2, угол θ в радианах. При B=0,14 м и θ=90° (π/2) получаем около 0,110 м для каждого колеса с противоположными знаками. В расчёте для своего робота используйте измеренную эффективную колею. Для правого поворота θ отрицателен, знаки автоматически поменяются.

Используем функцию `moveWheels` из 02.5, поскольку цели равны по модулю. При развороте скользящие опоры и шины могут давать существенную боковую деформацию и проскальзывание, поэтому эффективную колею лучше уточнить опытным путём. Для первого опыта выберите 90°, положите на поле отметки исходного и целевого направления. Не используйте корпус вместо оси при измерении угла.

Если при расчётной колее B робот повернулся на θreal вместо θcmd, простая поправка Bnew=B·θcmd/θreal применима для повторяемого систематического масштаба ошибки. Она не исправляет случайный снос или потерю энкодерных отсчётов.

![Разворот на месте](assets/principle.svg)

Пример автономный: в папке скетча находится один `.ino`. В начале файла оставлены учебные знаки приводов и, где необходимо, геометрические параметры. Сначала выполните проверки 01.3 и 01.4, затем внесите свои значения и только после этого установите `CONFIRMED=true`. Старт — после нажатия и отпускания SB1 (GP12); до старта моторы выключены. По завершении или тайм-ауту они отключаются. Это остановка выбегом: оставьте запас свободного пространства и держите выключатель доступным.

## 2. Пример программы

### Разворот на 90 градусов влево

[Скачать скетч `turn_angle.ino`](code/turn_angle/turn_angle.ino). Откройте его в Arduino IDE с выбранной платой из урока 01.1.

```cpp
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
void setup(){
  Serial.begin(115200);initDrive();
  initEnc();if(!CONFIRMED){Serial.println("Check configuration first");return;} waitStart();
  float theta=90*PI_F/180;bool ok=moveWheels(-B*theta/2,B*theta/2);
  Serial.println(ok?"Reached counts":"Timeout");
}

void loop(){delay(100);}
```

## 3. Проверка результата

Выполните 90° влево и вправо несколько раз. Измерьте фактический угол по разметке. Если поворачивает в неверную сторону, вернитесь к проверке знаков 01.3–01.4, не меняйте формулу произвольно. Проверьте, как меняется угол при разной конечной скорости и на другом покрытии. Уточните B и повторите 180°.

## 4. Самостоятельная работа

Постройте последовательность четырёх поворотов по 90° в одну сторону и оцените суммарную ошибку. Отдельно оцените смещение центра. Сравните поворот на месте и поворот вокруг одного неподвижного колеса (для последнего нужен отдельный закон, текущая функция рассчитана на ненулевые равные по модулю пути).

## Источники

- [ЦПМК. Умения и навыки практического тура](https://robot.mipt.ru/uchastnikam/reglament/requirements_26_27_practice/).
- [Приложение 2, пункт о поворотах](https://robot.mipt.ru/uchastnikam/reglament/requirements_26_27_practice/).
