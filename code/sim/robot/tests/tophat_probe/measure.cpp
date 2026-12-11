#include "tophat.h"
uint32_t now = 0;
uint32_t millis() {return now;}
int main() {
    setupTophat();
    for (now=0; now<=8000; now+=2) {
        if (now>0 && now%100==0) ++receivedPackets;
        readStamina();
    }
}
