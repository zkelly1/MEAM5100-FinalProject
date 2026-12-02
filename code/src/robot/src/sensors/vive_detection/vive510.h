/*
 * header for MEAM510 hacks for vive interface
 * May 2021
 * Use at your own risk
 * 
 */

#ifndef VIVE510
#define VIVE510

#include <Arduino.h>

// vive status errors
#define VIVE_NO_SIGNAL 0
#define VIVE_SYNC_ONLY 1 
#define VIVE_RECEIVING 2

#define K_TYPE 2
#define J_TYPE 1

class Vive510
{
private:

  volatile uint32_t risingUs ; // updated by interrupts
  volatile uint32_t fallingUs ;
  uint16_t xCoordinate;
  uint16_t yCoordinate;
  int viveStatus = 0;
  int inputPin;               // signal input pin
  int sweepWidthUs=50;
  int pulseType; // 1 is J, 2 is K
  
  uint32_t lastFallingUs;
  int spurious;

  int isJPulse(uint32_t pulseWidthUs);
  int isKPulse(uint32_t pulseWidthUs);
  void processPulse();
  
public:
  Vive510(int pin);
  uint16_t xCoord();
  uint16_t yCoord();
  uint32_t sync(int);
  int status();
  void stop();
  void start();
  void begin();
  void begin(int);
  
   void  pulseISR(uint32_t); // need public for global interrupt Arduino hack
};


#endif
