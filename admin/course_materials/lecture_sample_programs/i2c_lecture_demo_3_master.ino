#include <Wire.h>
#define SDA 5
#define SCL 4

byte x = 0;

void setup() {
  // put your setup code here, to run once:
  Wire.begin(SDA, SCL, 40000);
  Serial.begin(115200);

}

void loop() {
  // put your main code here, to run repeatedly:
  Wire.beginTransmission(8);
  Wire.print("x is ");
  Wire.write(x);
  Wire.endTransmission();

  x++;
  if (x%3==0) {
    Wire.requestFrom(8, 6); // request 6 bytes from the slave
    while (Wire.available())
    {
      char c = Wire.read();
      Serial.print(c);
    }
  }
  delay(500);

}
