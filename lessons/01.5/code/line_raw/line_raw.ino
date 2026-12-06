void setup(){Serial.begin(115200);analogReadResolution(12);}
void loop(){
  Serial.print("L:");Serial.print(analogRead(26));
  Serial.print("\tR:");Serial.println(analogRead(27));
  delay(40);
}
