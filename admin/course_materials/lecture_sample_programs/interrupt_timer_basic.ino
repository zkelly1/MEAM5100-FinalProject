/*
 Repeat timer example
 This example shows how to use hardware timer in ESP32. The timer calls onTimer
 function every second. 
 */

hw_timer_t * timer = NULL;

volatile uint32_t isrCounter = 0;
int oldCounter = 0;

void IRAM_ATTR onTimer(){
  isrCounter++;
}

void setup() {
  Serial.begin(115200);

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
  timerAlarm(timer, 1000000, true,0);//fourth parameter for number of autoreloads (may not work... )

  Serial.println("timers setup");
}

void loop() {
  // If Timer has fired
  if (isrCounter != oldCounter){
    Serial.print("onTimer no. ");
    Serial.println(isrCounter);
    oldCounter = isrCounter;
  }


}
