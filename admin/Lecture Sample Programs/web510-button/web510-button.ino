/*
Demo of button for MEAM5100 2025
Jessica Weakly
(C)2024 all rights reserved
*/

#include <esp_now.h>
#include "html510.h"
#include <esp_wifi.h>  //for setting mac
#include "body.h"      // html and javascript

HTML510Server h(80);
#define LEDPIN 4

const char* ssid     = "buttonDemo";
const char* password = "";

String LEDState = "";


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

void handleHit(){
  static int toggle;
  if (++toggle%2) {
    digitalWrite(LEDPIN,HIGH);
    LEDState="ON";
  } 
  else {
    digitalWrite(LEDPIN,LOW);
    LEDState="OFF";
  }
  h.sendplain(""); //acknowledge
}

void handleLEDstate(){
  String s = "LED state is "+String(LEDState);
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
  h.attachHandler("/hit",handleHit);
  h.attachHandler("/LEDstate",handleLEDstate);

  pinMode(LEDPIN, OUTPUT);
}

void loop() {
  h.serve();
  delay(10);
}

