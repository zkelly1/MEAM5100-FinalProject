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

// Lecture 21, slide 57: compensate for pulse widening in the receiver circuit.
// Start at 3 us; tune this from measured sync widths if the hardware needs it.
constexpr uint32_t VIVE_PULSE_WIDTH_OFFSET_US = 3;

class Vive510
{
private:

  volatile uint32_t risingUs = 0; // updated by interrupts
  volatile uint32_t fallingUs = 0;
  bool haveRisingEdge = false;
  volatile uint16_t xCoordinate = 0;
  volatile uint16_t yCoordinate = 0;
  volatile uint32_t xSweepUs = 0;
  volatile uint32_t ySweepUs = 0;
  volatile bool hasXSweep = false;
  volatile bool hasYSweep = false;
  volatile int viveStatus = 0;
  int inputPin;               // signal input pin
  int sweepWidthUs=50;
  int pulseType = 0; // 1 is J, 2 is K; zero means wait for a new sync
  uint32_t syncFallingUs = 0;
  
  int spurious = 0;

  int isJPulse(uint32_t pulseWidthUs);
  int isKPulse(uint32_t pulseWidthUs);
  void processPulse();
  
public:
  Vive510(int pin);
  uint16_t xCoord();
  uint16_t yCoord();
  // Snapshot coordinates and their actual sweep timestamps under the ISR lock.
  bool readCoordinates(uint16_t &x, uint16_t &y, uint32_t &xUs, uint32_t &yUs);
  uint32_t sync(int);
  int status();
  void stop();
  void start();
  void begin();
  void begin(int);
  
   void  pulseISR(uint32_t); // need public for global interrupt Arduino hack
};


#endif
