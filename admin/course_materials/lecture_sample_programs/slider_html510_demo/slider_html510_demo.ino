/*
Demo of slider for MEAM5100 2025
Jessica Weakly
(C)2024 all rights reserved
*/

#include <esp_now.h>
#include "html510.h"
#include <esp_wifi.h>  //for setting mac
#include "body.h"      // html and javascript

HTML510Server h(80);
#define LEDPIN 4

const char* ssid     = "sliderDemo";
const char* password = "";


void handleRoot(){
  h.sendhtml(body);
}

void handleR(){
//  digitalWrite(LEDPIN, HIGH);  // LED ON
  neopixelWrite(2,20,0,0); // Red
  h.sendhtml(body);
}

void handleG(){
//  digitalWrite(LEDPIN, LOW);  // LED ON
  neopixelWrite(2,0, 20,0); // green
  h.sendhtml(body);
}

void handleSlider(){
  String s = "LED ";
  if (h.getVal()>50)  digitalWrite(LEDPIN,HIGH);
  else digitalWrite(LEDPIN,LOW);
  if (digitalRead(LEDPIN)) s = s+ "on";
  else s = s+ "off";
  h.sendplain(s);
}

void setup() {
  Serial.begin(115200);        
  WiFi.softAP(ssid,""); // no password   
  Serial.println(ssid);

  Serial.print("AP IP address: HTML//");  
  Serial.println(WiFi.softAPIP());
  
  
  h.begin();
  h.attachHandler("/R",handleR);
  h.attachHandler("/G",handleG);
  h.attachHandler("/ ",handleRoot);
  h.attachHandler("/slider?val=",handleSlider);

  pinMode(LEDPIN, OUTPUT);
}

void loop() {
  h.serve();
  delay(10);
}

