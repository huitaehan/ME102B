#include "Arduino.h"
#include <assert.h>
#include <string.h>
#include "../WheelBench/WheelBench.ino"
int main() {
  setup();
  char arm[]="ARM", test[]="TEST,L,60,500";
  acceptLine(arm); acceptLine(test);
  assert(!pinsReady && !armed && !active);
  assert(outputPinSetups==0 && outputWrites==0);
  puts("PASS: unconfigured wheel sketch never sets or writes output pins");
}
