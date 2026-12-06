# Урок 02.3. Регулирование скорости и согласование вращения колёс

ВсОШ по робототехнике, сезон 2026/27.

Теперь используем энкодеры как обратную связь. Сначала научимся поддерживать заданную скорость каждого колеса, а затем проверим, насколько хорошо это обеспечивает прямолинейное движение.

## 1. Что потребуется и как это работает

Используем измеренные NL/NR и DL/DR. Зададим одинаковые линейные скорости v* для обоих колёс. Ошибки eL=v*−vL, eR=v*−vR. Пропорциональная часть меняет команду сразу, интегральная компенсирует устойчивое отставание. В примере оставляем начальную команду `FF` как грубую компенсацию трения. Закон u=FF+Kp·e+I, I←I+Ki·e·Δt. Коэффициенты имеют размерности, зависящие от единиц скорости; здесь скорость в м/с, PWM — 0–255. Не переносите коэффициенты из регулятора, рассчитанного на об/мин, без пересчёта.

Период около 50 мс, вычисление использует фактическое Δt. Ограничиваем интеграл и команду; при насыщении не увеличиваем интеграл в сторону насыщения. Поскольку упражнение только про движение вперёд, отрицательная команда не используется. При нулевой заданной скорости регулятор нужно отдельно отключать и обнулять интеграл, а не оставлять базовую команду.

Две независимые петли поддерживают одинаковые целевые скорости, но не гарантируют устранение уже накопленного смещения пути. Для этого можно ввести внешнюю поправку по разности пройденных путей или использовать линию. Начните с малых скоростей и низких коэффициентов, увеличивая по одному.

![Два независимых контура скорости](assets/principle.svg)

Пример автономный: в папке скетча находится один `.ino`. В начале файла оставлены учебные знаки приводов и, где необходимо, геометрические параметры. Сначала выполните проверки 01.3 и 01.4, затем внесите свои значения и только после этого установите `CONFIRMED=true`. Старт — после нажатия и отпускания SB1 (GP12); до старта моторы выключены. По завершении или тайм-ауту они отключаются. Это остановка выбегом: оставьте запас свободного пространства и держите выключатель доступным.

## 2. Пример программы

### Две петли PI на скорости колёс

[Скачать скетч `wheel_pi.ino`](code/wheel_pi/wheel_pi.ino). Откройте его в Arduino IDE с выбранной платой из урока 01.1.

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
const float TARGET=0.15f,KP=170,KI=180;
const int FF=85;
float iL=0,iR=0;
int piStep(float v,float dt,float &integral){
  float e=TARGET-v;float trial=constrain(integral+KI*e*dt,-80.0f,80.0f);
  float u=FF+KP*e+trial;
  if((u>=0&&u<=160)||(u>160&&e<0)||(u<0&&e>0))integral=trial;
  return constrain(int(FF+KP*e+integral),0,160);
}
void setup(){
  Serial.begin(115200);initDrive();
  initEnc();if(!CONFIRMED){Serial.println("Check configuration first");return;} waitStart();
  int32_t ol,orr;counts(ol,orr);unsigned long last=millis(),t0=last;
  drive(FF,FF);
  while(millis()-t0<2500){unsigned long now=millis();if(now-last<50){delay(1);continue;}
    float dt=(now-last)*0.001f;int32_t l,r;counts(l,r);
    float vl=mL(l-ol)/dt,vr=mR(r-orr)/dt;
    if(vl<-0.025f||vr<-0.025f)break;
    drive(piStep(vl,dt,iL),piStep(vr,dt,iR));
    Serial.print(vl,3);Serial.print(' ');Serial.println(vr,3);
    ol=l;orr=r;last=now;
  }stopDrive();
}

void loop(){delay(100);}
```

## 3. Проверка результата

Сначала на подставке убедитесь, что положительная команда даёт положительную скорость обоих колёс. При отрицательной измеренной скорости положительная обратная связь может разогнать мотор, поэтому не запускайте регулятор до проверки знаков. Затем испытайте на поле с достаточным запасом пространства. Запишите заданную и измеренную скорость. Начните с Ki=0, настройте Kp, затем небольшим Ki уменьшите установившуюся ошибку. Если слышны резкие колебания или команда упирается в ограничение, уменьшите коэффициенты и проверьте измерения.

## 4. Самостоятельная работа

Сравните пять заездов из 02.1 с пятью заездами с PI. Оцените среднюю скорость, боковое отклонение и разброс. Попробуйте небольшую безопасную добавочную нагрузку, сравните изменение скорости.

## Источники

- [ЦПМК. Умения и навыки практического тура](https://robot.mipt.ru/uchastnikam/reglament/requirements_26_27_practice/).
- [Методика ЦПМК](https://robot.mipt.ru/uchastnikam/metodika/code/).
