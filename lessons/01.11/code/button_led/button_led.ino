struct Button {int pin;bool raw,stable;unsigned long since;
  void begin(int p){pin=p;pinMode(pin,INPUT_PULLDOWN);raw=stable=digitalRead(pin);since=millis();}
  bool pressed(){bool x=digitalRead(pin);unsigned long t=millis();
    if(x!=raw){raw=x;since=t;}if(raw!=stable&&t-since>=30){stable=raw;return stable;}return false;}
};
Button b1,b2;bool on=false;
void setup(){pinMode(LED_BUILTIN,OUTPUT);digitalWrite(LED_BUILTIN,LOW);b1.begin(12);b2.begin(13);}
void loop(){if(b1.pressed())on=!on;if(b2.pressed())on=false;digitalWrite(LED_BUILTIN,on);delay(2);}
