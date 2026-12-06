# Урок 03.2. Следование по линии с двумя датчиками

ВсОШ по робототехнике, сезон 2026/27.

Два датчика позволяют построить симметричный регулятор. При одинаковых показаниях робот не получает поворотной поправки, а разность помогает определить, в какую сторону сместилась линия.

## 1. Что потребуется и как это работает

Установите левый датчик GP26 и правый GP27 перед осью колёс. Расстояние между ними подберите так, чтобы при движении по центру оба видели края полосы и имели близкие промежуточные значения. Если оба датчика на белом при любом небольшом смещении, возникает мёртвая зона; если оба полностью на чёрном, разность также неинформативна. Используйте калибровку 01.6 для каждого канала.

При смещении линии влево левый датчик получает большее затемнение, чем правый. Ошибка e=qL−qR должна дать левый поворот: uL=base−c, uR=base+c. В простом случае c=Kp·e. Ограничиваем c так, чтобы команды оставались неотрицательными. Это сознательно исключает разворот на месте для поиска линии.

Пара qL≈qR≈0 может означать отсутствие линии, пара ≈1 — поперечную разметку или очень широкую полосу. Не трактуем эти состояния одинаково: в примере длительное отсутствие линии останавливает робота, а поперечные метки будем учитывать в 03.3. Фильтрация сильного шума возможна, но запаздывание особенно чувствительно на быстрых поворотах.

![Два датчика на границах линии](assets/principle.svg)

Пример автономный: в папке скетча находится один `.ino`. В начале файла оставлены учебные знаки приводов и, где необходимо, геометрические параметры. Сначала выполните проверки 01.3 и 01.4, затем внесите свои значения и только после этого установите `CONFIRMED=true`. Старт — после нажатия и отпускания SB1 (GP12); до старта моторы выключены. По завершении или тайм-ауту они отключаются. Это остановка выбегом: оставьте запас свободного пространства и держите выключатель доступным.

## 2. Пример программы

### Симметричный P-регулятор

[Скачать скетч `line_two.ino`](code/line_two/line_two.ino). Откройте его в Arduino IDE с выбранной платой из урока 01.1.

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
const int START_PIN=12;
void waitStart(){
  pinMode(START_PIN,INPUT_PULLDOWN);
  while(digitalRead(START_PIN))delay(10);
  while(!digitalRead(START_PIN))delay(10);
  delay(35);
  while(digitalRead(START_PIN))delay(10);
  delay(100);
}
const int LINE_L=26, LINE_R=27;
// Калибровка датчиков: внесите средние белого и чёрного из 01.6.
const int WL=800, BL=3200, WR=800, BR=3200;
float darkness(int raw,int white,int black){
  if(abs(black-white)<100)return 0; // непригодная калибровка
  return constrain(float(raw-white)/(black-white),0.0f,1.0f);
}
float leftDark(){return darkness(analogRead(LINE_L),WL,BL);}
float rightDark(){return darkness(analogRead(LINE_R),WR,BR);}
bool lineCalOK(){return abs(BL-WL)>=100 && abs(BR-WR)>=100;}
void setup(){
  Serial.begin(115200);initDrive();
  analogReadResolution(12);if(!lineCalOK())return;if(!CONFIRMED){Serial.println("Check configuration first");return;} waitStart();
  const int BASE=85;const float KP=100;
  unsigned long t0=millis(),lastSeen=t0;
  while(millis()-t0<6000){float l=leftDark(),r=rightDark();unsigned long now=millis();
    if(l>0.10f||r>0.10f)lastSeen=now;
    if(now-lastSeen>250)break;
    int c=constrain(int(KP*(l-r)),-BASE,BASE);drive(BASE-c,BASE+c);delay(10);
  }stopDrive();
}

void loop(){delay(100);}
```

## 3. Проверка результата

На вывешенных колёсах подведите чёрный образец сначала под левый, потом под правый датчик. Проверьте направление команды. После этого настройте регулятор на линии с плавными поворотами. Убедитесь, что при смещении робот возвращается к центру, а не уходит дальше. При устойчивых колебаниях уменьшите Kp или базовую скорость. Уберите разметку и проверьте остановку.

## 4. Самостоятельная работа

Проведите серию заездов с разным выносом датчиков перед осью. Сравните максимально устойчивую скорость и поведение в поворотах. Подготовьте функцию `followStep()`, которую можно вызывать из цикла другой задачи.

## Источники

- [ЦПМК. Умения и навыки практического тура](https://robot.mipt.ru/uchastnikam/reglament/requirements_26_27_practice/).
- [ЦПМК: примеры кода](https://robot.mipt.ru/uchastnikam/metodika/code/).
