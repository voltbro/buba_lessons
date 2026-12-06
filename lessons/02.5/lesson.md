# Урок 02.5. Перемещение на заданное расстояние

ВсОШ по робототехнике, сезон 2026/27.

В практическом задании обычно важно не просто ехать, а остановиться в определённой зоне. Используем измеренный путь как условие завершения движения и добавим постепенное снижение команды перед целью.

## 1. Что потребуется и как это работает

Зададим путь каждого колеса в метрах. Относительные отсчёты считаются с момента начала движения; преобразование выполняется по уроку 02.4. Для прямого движения goalL=goalR. Остановка по одному колесу или по времени не гарантирует, что второе дошло до нужного положения. В примере каждое колесо перестаёт получать команду при достижении своего пути.

Чтобы уменьшить уход с прямой, сравниваем прогресс pl и pr (метры в заданном направлении). Если левое колесо ушло дальше, уменьшаем его команду и повышаем правую. Это простой регулятор по разности путей, а не PI скорости из 02.3. По мере приближения к цели уменьшаем базовую команду. Нижний предел подбирают так, чтобы мотор ещё мог двигаться под нагрузкой. При нуле команда отключается, но робот ещё может двигаться по инерции; если требуется, добавляют торможение и калибруют остановку. Ограничение времени 8 с не позволяет бесконечно пытаться двигаться при препятствии или неисправности. Пример рассчитан на короткие движения с равными по модулю целями колёс.

Стартовый опыт — 0,4 м. Обязательно внесите свою геометрию, затем подтвердите конфигурацию. Оставьте запас пути после отметки.

![Контроль заданного пути](assets/principle.svg)

Пример автономный: в папке скетча находится один `.ino`. В начале файла оставлены учебные знаки приводов и, где необходимо, геометрические параметры. Сначала выполните проверки 01.3 и 01.4, затем внесите свои значения и только после этого установите `CONFIRMED=true`. Старт — после нажатия и отпускания SB1 (GP12); до старта моторы выключены. По завершении или тайм-ауту они отключаются. Это остановка выбегом: оставьте запас свободного пространства и держите выключатель доступным.

## 2. Пример программы

### Перемещение двух колёс по относительным путям

[Скачать скетч `move_distance.ino`](code/move_distance/move_distance.ino). Откройте его в Arduino IDE с выбранной платой из урока 01.1.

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
  bool ok=moveWheels(0.40f,0.40f);Serial.println(ok?"Reached counts":"Timeout");
}

void loop(){delay(100);}
```

## 3. Проверка результата

Поставьте метку на 0,4 м от центра колёс. Выполните пять заездов. Сравните фактическое положение центра с меткой, а также данные двух энкодеров после остановки. Если робот систематически проезжает дальше, уменьшите конечную скорость или заранее снижайте команду. Если не доезжает, проверьте порог трогания, калибровку и тайм-аут. Не подгоняйте параметры под один удачный опыт.

## 4. Самостоятельная работа

Проверьте 0,2 и 0,6 м, затем небольшое движение назад с отрицательными целями. Составьте таблицу ошибок. Объясните, когда полезнее управлять скоростью, а когда достаточно закона по оставшемуся пути.

## Источники

- [ЦПМК. Умения и навыки практического тура](https://robot.mipt.ru/uchastnikam/reglament/requirements_26_27_practice/).
- [Примеры ЦПМК](https://robot.mipt.ru/uchastnikam/metodika/code/).
