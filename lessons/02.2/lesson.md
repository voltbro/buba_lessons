# Урок 02.2. Измерение скорости вращения колёс

ВсОШ по робототехнике, сезон 2026/27.

Счётчик энкодера из урока 01.4 сообщает положение. Чтобы получить скорость, возьмём приращение счётчика за известный промежуток времени. Этот способ легко повторить в условиях практического тура.

## 1. Что потребуется и как это работает

Пусть N — число отсчётов x4 за оборот колеса, Δn — изменение счётчика, Δt — время между измерениями в секундах. Тогда скорость вращения в оборотах в секунду равна Δn/(N·Δt), в об/мин — 60Δn/(N·Δt). Для линейной скорости умножаем на длину окружности πD. Знак сохраняем, поэтому движение назад даст отрицательную скорость.

Например, при условных N=1000, Δn=200 и Δt=0,2 с получаем 60 об/мин; для D=0,063 м это примерно 0,198 м/с. Эти числа иллюстрируют расчёт, не спецификацию БУБА. В скетче используем `millis()` и фактическую разность времени. Период измерения 100 мс: короткое окно быстрее реагирует, но при низкой скорости усиливает влияние квантования.

На подставке прокрутите колёса вручную, если механика это допускает. Для измерения под нагрузкой можно перенести функции в проверенный моторный скетч. Устанавливать энкодерную библиотеку не требуется.

![Счётчик и оценка скорости](assets/principle.svg)

## 2. Пример программы

### Частота вращения и линейная скорость

[Скачать скетч `wheel_speed.ino`](code/wheel_speed/wheel_speed.ino). Откройте его в Arduino IDE с выбранной платой из урока 01.1.

```cpp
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
int32_t oldL,oldR;unsigned long last;
void setup(){Serial.begin(115200);initEnc();counts(oldL,oldR);last=millis();}
void loop(){unsigned long now=millis();if(now-last<100)return;
  float dt=(now-last)*0.001f;int32_t l,r;counts(l,r);
  Serial.print(60.0f*(l-oldL)/(NL*dt),2);Serial.print(' ');
  Serial.print(60.0f*(r-oldR)/(NR*dt),2);Serial.print(' ');
  Serial.print(mL(l-oldL)/dt,3);Serial.print(' ');Serial.println(mR(r-oldR)/dt,3);
  oldL=l;oldR=r;last=now;
}
```

## 3. Проверка результата

Введите измеренные NL/NR и DL/DR. При равномерном вращении значения об/мин должны быть приблизительно постоянны; при остановке — близки к нулю. Проверьте отрицательный знак при вращении назад. Поверните колесо ровно один оборот за измеренное внешним секундомером время и сравните среднюю оценку. Если оценки прыгают, сначала убедитесь, что отсчёты не теряются.

## 4. Самостоятельная работа

Измените окно измерения со 100 до 50 и 250 мс. Сравните задержку, шум и минимальный различимый шаг скорости, равный 60/(N·Δt) об/мин. Подберите окно для регулятора.

## Источники

- [ЦПМК. Умения и навыки практического тура](https://robot.mipt.ru/uchastnikam/reglament/requirements_26_27_practice/).
- [Примеры ЦПМК](https://robot.mipt.ru/uchastnikam/metodika/code/).
