# include <Wire.h>
#define SDA 5
#define SCL 4

void setup() {
  Wire.begin(8,SDA, SCL,40000);
  Wire.onReceive(receiveEvent);
  Wire.onRequest(requestEvent);
  Serial.begin(115200);
}

void loop(){
  delay(100);
}

void receiveEvent(int howMany) {
  while(1<Wire.available() ){ //loop through all but the last
    char c = Wire.read(); //receive byte as a character
    Serial.print(c);
  }
  int x = Wire.read();
  Serial.println(x);
}
void requestEvent() {
  Wire.print("hello "); //send a 6 byte message
}