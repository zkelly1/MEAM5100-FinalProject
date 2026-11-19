/* demo of single encoder 
 * Output of interrupter into pin 19
 * Use pin 5 and 6 on ESP32C3 Stamp
 * for h-bridge HL = CW, LH = CCW, LL = off, H = brake
 * MEAM5100 
 * copyright 2022 All rights reserved
 */
 
#define CW 1
#define CCW 2
#define OFF 0


#define LEDC_RESOLUTION_BITS 10 // 2^12 = 4096
#define LEDC_RESOLUTION  ((1<<LEDC_RESOLUTION_BITS)-1) //4095
#define LEDC_FREQ_HZ     1000
#define IN1_PIN          5 // enable pin on the hbridge
#define IN2_PIN         6

int count_silence =0;



float targetspeed=0.0;
float vel,invvel;
int pos;
int dir=CW;

float getvel() {
  static int oldtime;
  static int oldpos;
  float vel=0.0;

  if (millis()-oldtime != 0)
    vel =  (pos - oldpos)*100.0/(millis()-oldtime);
  oldtime = millis();
  oldpos = pos;
  return vel;
}

#define KP 0.2
#define KI 0.1
void PID(float vd, float v) {
  static float integ;
  float vel_err = vd-v;
  integ+=vel_err;

  float err = KP*(vel_err) + KI*integ;
  
  if (err>1.0) err = 1.0;    
  if (err<0.0) err = 0.0;

  if ((vel_err) < 0.0) integ *= 0.5; //reset windup
  if (integ* KI > 1.0) integ = 1.0/KI;
  
  if (dir == CW) {
    ledcWrite(IN1_PIN,0);
    ledcWrite(IN2_PIN, err*LEDC_RESOLUTION);
    
  }
  else {
       ledcWrite(IN1_PIN, err*LEDC_RESOLUTION);
       ledcWrite(IN2_PIN, 0);
  }
  Serial.printf("vd = %f, v=%f\n",vd,v);

  //Serial.printf("%s e=%f,I=%f, vel=%f, p=%d\n", dir==CW?"CW ":dir==CCW?"CCW":"OFF", err,integ*KI,v,pos);
}

void updateEncoder() {
  static int oldstate;
  static int oldmillis;
  if (digitalRead(19) != oldstate) {
    oldstate = digitalRead(19);
    if (dir == CW)  pos += 1;
    else            pos -= 1;
    invvel = millis()-oldmillis;
    oldmillis = millis();
    //Serial.println(100.0/invvel);
    PID (targetspeed, 100.0/invvel);
  }
 
}

void setup() {
  Serial.begin(115200);
  pinMode(19,INPUT);
  
  pinMode(IN1_PIN, OUTPUT);
  pinMode(IN2_PIN, OUTPUT);

    
  ledcAttach(IN1_PIN, LEDC_FREQ_HZ, LEDC_RESOLUTION_BITS);
  ledcAttach(IN2_PIN, LEDC_FREQ_HZ, LEDC_RESOLUTION_BITS);

  ledcWrite(IN1_PIN, 0);
  ledcWrite(IN2_PIN, 0);

  Serial.println("starting");
    
 
  delay(5000);
}

void settargetspeed() {
    if ((targetspeed += 0.2)>20.0) {
      targetspeed = 0.0;
      if (dir==CW)
        dir = CCW;
      else 
        dir = CW;
    }
  
}

void loop() {
  static uint32_t tick;
  if (millis() - tick > 100) {
    tick = millis();
    if (getvel() < 1.0) PID(targetspeed, getvel()); // get motor started
    settargetspeed();
  }
  
  updateEncoder();
  delay(1);
}
