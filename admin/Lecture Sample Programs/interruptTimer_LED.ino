/*
 Use a hardware timer in ESP32 to blink an LED.

 */

#define LED_PIN 4

uint32_t duty = 30; //duty cycle
uint32_t per = 10000; //period in uS
hw_timer_t * timer = NULL; //timer




void IRAM_ATTR onTimer(){
  if (digitalRead(LED_PIN)) {
      digitalWrite(LED_PIN,LOW);
      timerAlarm(timer, (100-duty)*per/100,true,0);

  } else {
    digitalWrite(LED_PIN,HIGH);
    timerAlarm(timer, duty*per/100,true,0);
  }
}

void setup() {
  Serial.begin(115200);
  pinMode(LED_PIN,OUTPUT);

  Serial.println("timers start setup");
  // Use 1st timer of 2 (counted from zero).
  // Set 80 divider for prescaler (see ESP32 Technical Reference Manual for more info).
  timer = timerBegin(1000000); //no more prescaler, just set to 80 MHz

  if (timer==NULL) {
   Serial.println("timer setup failed");
  }
  // Attach onTimer function to our timer. 3rd param currently must be false
  timerAttachInterrupt(timer, &onTimer);

  // Set alarm to call onTimer function every second (value in microseconds).
  // Repeat the alarm (3rd parameter)
  timerAlarm(timer, duty*per/100, false,0);//fourth parameter for number of autoreloads (may not work... )

  Serial.println("timers setup");
}

void loop() {

  duty=30;
 


}
