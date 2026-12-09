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
      haveRisingEdge = true;
    }
    else { 
      fallingUs = timestampUs;
      // Decode only a complete pulse. A falling edge after a missed rising
      // edge must not be measured from the start of some older pulse.
      if (haveRisingEdge && viveStatus == VIVE_RECEIVING) processPulse();
      haveRisingEdge = false;
    }
}


uint16_t Vive510::xCoord(){
  return xCoordinate;
}

uint16_t Vive510::yCoord(){
  return yCoordinate;
}

bool Vive510::readCoordinates(uint16_t &x, uint16_t &y, uint32_t &xUs, uint32_t &yUs) {
  portENTER_CRITICAL(&mux);
  x = xCoordinate;
  y = yCoordinate;
  xUs = xSweepUs;
  yUs = ySweepUs;
  const bool ready = hasXSweep && hasYSweep;
  portEXIT_CRITICAL(&mux);
  return ready;
}

int Vive510::isKPulse(uint32_t pulseWidthUs){
  // Lecture 21, slide 49. The data bit changes width, but not the sweep axis.
  return (pulseWidthUs >= 70 && pulseWidthUs <= 80) ||
         (pulseWidthUs >= 90 && pulseWidthUs <= 101) ||
         (pulseWidthUs >= 111 && pulseWidthUs <= 122) ||
         (pulseWidthUs > 132 && pulseWidthUs <= 140);
}

int Vive510::isJPulse(uint32_t pulseWidthUs){
  return !isKPulse(pulseWidthUs);
}

void Vive510::processPulse() {
  const uint32_t measuredWidthUs = fallingUs - risingUs;
  // Subtract from pulse width only. The sync-to-sweep coordinate timing and
  // saved map calibration must still use the actual captured edge timestamps.
  const uint32_t pulseWidthUs = measuredWidthUs > VIVE_PULSE_WIDTH_OFFSET_US
      ? measuredWidthUs - VIVE_PULSE_WIDTH_OFFSET_US : 0;

  if (pulseWidthUs > static_cast<uint32_t>(sweepWidthUs)) {
    // Use the lecture's corrected pulse widths, keeping our saved map's axes.
    // Save the sync edge separately: extra short pulses cannot move this origin.
    pulseType = 0;
    // Accept the full sync-width range, including the longer J/K classes.
    // Do not discard a measured pulse just because it falls in a skip-bit
    // class: circuit broadening can move a real sync into that range.
    if (pulseWidthUs <= 140) {
      pulseType = isKPulse(pulseWidthUs) ? K_TYPE : J_TYPE;
      syncFallingUs = fallingUs;
    }
  } else if (pulseWidthUs > 0 && pulseType != 0) {
    const uint32_t coordinate = risingUs - syncFallingUs;

    // Our accepted field coordinates are 1000..8000 us after sync. A later
    // sweep, whose sync was missed, must not inherit the old axis label.
    if (coordinate > 8000) {
      pulseType = 0;
    } else if (coordinate >= 1000) {
      if (pulseType == J_TYPE) {
        yCoordinate = coordinate;
        ySweepUs = fallingUs;
        hasYSweep = true;
      } else {
        xCoordinate = coordinate;
        xSweepUs = fallingUs;
        hasXSweep = true;
      }

      // Each sync authorizes exactly one sweep. Never reuse its axis for
      // another short pulse, even if that next pulse looks like a good reading.
      pulseType = 0;
      spurious = 0;
      return;
    }
    // Ignore early glitches without shifting the saved sync edge.
  }

  if (++spurious > 60) viveStatus = VIVE_SYNC_ONLY;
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

  // A resync starts a new measurement sequence. Both axes must be received
  // again before callers can use a position or compute a heading.
  portENTER_CRITICAL(&mux);
  viveStatus = VIVE_SYNC_ONLY;
  pulseType = 0;
  haveRisingEdge = false;
  hasXSweep = false;
  hasYSweep = false;
  spurious = 0;
  portEXIT_CRITICAL(&mux);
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
