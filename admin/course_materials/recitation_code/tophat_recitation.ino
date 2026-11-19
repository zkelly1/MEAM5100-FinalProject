#include "Wire.h"

// change the pins to whichever you choose
#define SDA 5
#define SCL 4
#define BUTTON 6
#define LED 7

// by defualt all tophat addresses are 0x28
#define TOPHATADDRESS 0x28

uint8_t counter = 0;
bool alive = true;
uint8_t health = 100;

// Function declarations
void updateCounter();
int updateTophat();
uint8_t tophat_recieve();
void tophat_send(uint8_t data);


void setup() {
  // setup the pins for the button and LED, pullup enabled
  pinMode(BUTTON, INPUT_PULLUP);
  pinMode(LED, OUTPUT);

  // initialize i2c communication and serial
  Wire.begin(SDA,SCL,40000);
  Serial.begin(115200);
}

void loop() {
  // update the button counter 
  updateCounter();
  Serial.print("counter = ");
  Serial.print(counter);
  // communicate with tophat, check if robot is alive
  Serial.print("alive: ");
  health = updateTophat();
  Serial.println(health);

  // if not alive turn on external led, and wait for 15 seconds
  if (health <= 0) {
    Serial.print("dead");
    digitalWrite(LED,HIGH);
    
  } else { 
    digitalWrite(LED,LOW);
  }

}

// update the button press counter
void updateCounter() {
  static int previous_state;
  int current_state = digitalRead(BUTTON);
  // if the button is pressed, add 1 to the counter
  if (current_state != previous_state && previous_state == 1) { 
    counter++;
  }
  previous_state = current_state;
}

// -----------------------------------------------------------------------------
// Top Hat functions
// -----------------------------------------------------------------------------

// TODO: Implement for the assignment.
// function description: communicate with the top hat to figure out if robot is dead at a frequency of 2Hz
// input: nothing
// return: robot health
int updateTophat() {
  // Add you code here
  return health;
}

// TODO: Implement for the assignment.
// function description: request health amount from tophat, 
// input: nothing
// return: uint8_t health of robot
uint8_t tophat_recieve() {
  // Add you code here
  return 0;
}

// TODO: Implement for the assignment.
// function description: send the amount of packets/counters taken since last send 
// input: uint8_t number of packets or counters
// return: none
void tophat_send(uint8_t data) {
  Serial.print("sending");
  // Add you code here
}
