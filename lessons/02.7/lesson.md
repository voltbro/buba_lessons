# Урок 02.7. Согласование скоростей при противоположном вращении колёс

ВсОШ по робототехнике, сезон 2026/27.

В отличие от прямолинейного движения, при развороте колёса имеют противоположные знаки скорости. Сохраним удобную идею синхронизации, но будем сравнивать прогресс каждого колеса в направлении его команды.

## 1. Что потребуется и как это работает

Если левое колесо вращается назад, а правое вперёд, то при развороте на месте ожидается vL≈−vR. Ошибка `vL−vR` здесь неправильна: она удваивает нужную скорость. Вместо этого введём нормированные по знаку скорости pL=−vL и pR=vR. Сравниваем pL−pR, стремясь к нулю. Для правого поворота меняются оба знака.

В примере каждые 50 мс оцениваем скорости и вводим дифференциальную поправку c=K·(pL−pR). Команда по модулю для отстающего колеса увеличивается, для опережающего уменьшается. Коэффициент K выбран как пробное значение. Скорости ограничены, абсолютное задание скорости не регулируется: для этого можно добавить две PI-петли из 02.3. Для точного угла конечное условие задаётся как в 02.6, этот опыт исследует именно согласование в процессе вращения.

Отклонение середины робота при развороте — полезный дополнительный показатель. По одной разности скоростей нельзя обнаружить боковое скольжение опор.

![Противоположные скорости: сравнение модулей](assets/principle.svg)

Пример автономный: в папке скетча находится один `.ino`. В начале файла оставлены учебные знаки приводов и, где необходимо, геометрические параметры. Сначала выполните проверки 01.3 и 01.4, затем внесите свои значения и только после этого установите `CONFIRMED=true`. Старт — после нажатия и отпускания SB1 (GP12); до старта моторы выключены. По завершении или тайм-ауту они отключаются. Это остановка выбегом: оставьте запас свободного пространства и держите выключатель доступным.

## 2. Пример программы

### Синхронизация модулей скоростей

[Скачать скетч `turn_sync.ino`](code/turn_sync/turn_sync.ino). Откройте его в Arduino IDE с выбранной платой из урока 01.1.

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
void setup(){
  Serial.begin(115200);initDrive();
  initEnc();if(!CONFIRMED){Serial.println("Check configuration first");return;} waitStart();
  const int SL=-1,SR=1,BASE=95;const float K=180;
  int32_t ol,orr;counts(ol,orr);unsigned long last=millis(),t0=last;
  drive(SL*BASE,SR*BASE);
  while(millis()-t0<1400){unsigned long now=millis();if(now-last<50){delay(1);continue;}
    float dt=(now-last)*0.001f;int32_t l,r;counts(l,r);
    float pl=SL*mL(l-ol)/dt,pr=SR*mR(r-orr)/dt;
    if(pl<-0.025f||pr<-0.025f)break;
    int c=constrain(int(K*(pl-pr)),-40,40);
    drive(SL*(BASE-c),SR*(BASE+c));
    Serial.print(pl,3);Serial.print(' ');Serial.println(pr,3);
    last=now;ol=l;orr=r;
  }stopDrive();
}

void loop(){delay(100);}
```

## 3. Проверка результата

На подставке проверьте направления. На поле выполните короткий разворот с K=0, затем с положительным K. Сравните графики модулей скоростей и смещение центра. Если расхождение растёт, проверьте знаки и формулу коррекции. При колебаниях уменьшите K; при устойчивой разности скоростей рассмотрите PI.

## 4. Самостоятельная работа

Повторите в противоположную сторону (поменяйте знаки `SL`, `SR`), сохранив одинаковую формулу ошибки. Попробуйте измерить итоговую ошибку 90° с законом из 02.6 и объясните отличие задач синхронизации и остановки по углу.

## Источники

- [ЦПМК. Умения и навыки практического тура](https://robot.mipt.ru/uchastnikam/reglament/requirements_26_27_practice/).
- [Приложение 2](https://robot.mipt.ru/uchastnikam/reglament/requirements_26_27_practice/).
