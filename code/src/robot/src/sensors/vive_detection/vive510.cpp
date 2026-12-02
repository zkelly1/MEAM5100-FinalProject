/*
 * MEAM510 hacks for Vive Interface V2
 * Dec 2021
 * Use at your own risk
 * 
 * Mark Yim
 * University of Pennsylvania
 * copyright (c) 2021 All Rights Reserved
 */

#include "vive510.h"
//#define DEBUG
//#define DEBUG2

portMUX_TYPE mux = portMUX_INITIALIZER_UNLOCKED;

// need global interrupt Arduino attachInterrupt won't take member function as interrupt
// need to pass THIS as arg since all vive object interrupts call same global interrupt 
void IRAM_ATTR m_pulseISR(void *v) {
  portENTER_CRITICAL_ISR(&mux);
  static_cast<Vive510 *>(v)->pulseISR(micros());
  portEXIT_CRITICAL_ISR(&mux);  
}

Vive510::Vive510(int pin) {
  inputPin = pin;
}

void IRAM_ATTR Vive510::pulseISR(uint32_t timestampUs) {
    if (digitalRead(inputPin)==HIGH) {
      risingUs = timestampUs;
    }
    else { 
      fallingUs = timestampUs;
    }
    if (viveStatus == VIVE_RECEIVING)   processPulse();
}


uint16_t Vive510::xCoord(){
  return xCoordinate;
}

uint16_t Vive510::yCoord(){
  return yCoordinate;
}

int Vive510::isKPulse(uint32_t pulseWidthUs){
  if (pulseWidthUs < 75 ||
      (pulseWidthUs > 85 && pulseWidthUs < 95) ||
      (pulseWidthUs > 106 && pulseWidthUs < 117) ||
      (pulseWidthUs > 127 && pulseWidthUs < 137)
  ) return false;
  else return true;
}

int Vive510::isJPulse(uint32_t pulseWidthUs){
  if (pulseWidthUs < 75 ||
      (pulseWidthUs > 85 && pulseWidthUs < 95) ||
      (pulseWidthUs > 106 && pulseWidthUs < 117) ||
      (pulseWidthUs > 127 && pulseWidthUs < 137)
  ) return true;
  else return false;
}

// move checkflag to be backwards checking...think about whether tu link w/spuriuos
void Vive510::processPulse() {
 // static int checkflag=0;

  if (lastFallingUs != fallingUs) {
    int pulseWidthUs = fallingUs-risingUs;
    
    if (pulseWidthUs > sweepWidthUs) {
      if (pulseWidthUs > 140) { //pulse too long. bad pulse
#ifdef DEBUG2
        ets_printf("P%d Spur %d width:%d \n",inputPin,spurious,pulseWidthUs);
#endif
        pulseType = 0;
      }
      else if (isKPulse(pulseWidthUs)) {
        pulseType = K_TYPE;
#ifdef DEBUG
  ets_printf("\nKPin%d width=%d ", inputPin, pulseWidthUs);
#endif
      } 
      else if (isJPulse(pulseWidthUs)) {
        pulseType = J_TYPE;
#ifdef DEBUG
  ets_printf("\tJPin%d width=%d", inputPin, pulseWidthUs);
#endif
      }
    }
    else { // x sweep or y sweep
#ifdef DEBUG
      ets_printf("Pin%d:%d  r=%d", inputPin,pulseWidthUs,risingUs-lastFallingUs);
#endif
      if (pulseType == J_TYPE)  yCoordinate = risingUs-lastFallingUs;
      if (pulseType == K_TYPE)  xCoordinate = risingUs-lastFallingUs;
      
       spurious = 0;
    }
    
    if (spurious++ > 60) viveStatus=VIVE_SYNC_ONLY;
    
    lastFallingUs = fallingUs;
  }
}

void Vive510::start() {
  // use ESP32 version of attachInterrupt to allow THIS argument
  attachInterruptArg(digitalPinToInterrupt(inputPin), m_pulseISR,  this,  CHANGE);
}

void Vive510::begin() {
  pinMode(inputPin, INPUT);
  start();
}
  
void Vive510::begin(int pin) {
  inputPin = pin;
  pinMode(inputPin, INPUT);
  start();
}
  
void Vive510::stop() {
  detachInterrupt(digitalPinToInterrupt(inputPin));
}

int Vive510::status() {
  return viveStatus;
}

uint32_t  Vive510::sync(int reps){
  int i=0;
  uint32_t lastFallingUs;
  uint32_t startMs = millis();
  lastFallingUs = fallingUs;
  
  while (millis()-startMs < (reps+1)*1000/120) { // count  pulses
    if (lastFallingUs != fallingUs) {
      lastFallingUs = fallingUs;
      i++;
    }
    yield();
  }

  if (i == 0) {
    viveStatus = VIVE_NO_SIGNAL; // just for debugging info
#ifdef DEBUG2
    ets_printf("no signal ");
#endif
  }
  else if (i < 2*reps) {
    viveStatus = VIVE_SYNC_ONLY; // just for debugging info
#ifdef DEBUG2
 ets_printf("missing some pulses %d/%d ",i,2*reps);
#endif
  } 
  else {
    viveStatus = VIVE_RECEIVING;
#ifdef DEBUG2
  ets_printf(" Sweep and Sync received ");
#endif
  }
 
  return viveStatus;
}
