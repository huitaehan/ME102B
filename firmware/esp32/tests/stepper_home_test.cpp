#include "Arduino.h"
#include <assert.h>
#include <math.h>
#include <string.h>
#include "../StepperHomeTest/StepperHomeTest.ino"

static void send(const char *line) {
  char copy[64]; snprintf(copy,sizeof(copy),"%s",line); acceptLine(copy);
}
static void tick(unsigned int ms=1) {
  for(unsigned int i=0;i<ms;++i) { ++mockMillis; serviceTest(); }
}
static void runModel(bool initiallyPressed) {
  mockLowPins[pins.home]=initiallyPressed;
  send("ARM"); send("HOME30");
  uint32_t began=millis();
  while(moving() && millis()-began<40000) {
    // Model switch edges caused by known pulse counts, not serviceTest's flags.
    if(phase==RELEASE_INITIAL && phaseSteps>=1) mockLowPins[pins.home]=false;
    if(phase==SEEK_HOME && phaseSteps>=3) mockLowPins[pins.home]=true;
    if(phase==BACK_OFF && phaseSteps>=1) mockLowPins[pins.home]=false;
    if(phase==LATCH_HOME && phaseSteps>=2) mockLowPins[pins.home]=true;
    if(phase==MOVE_AWAY && phaseSteps>=1) mockLowPins[pins.home]=false;
    tick();
  }
  assert(phase==COMPLETE && !homed && !pulseHigh && !armed);
  assert(phaseSteps==17); // 30 deg rounded to 17 * 1.8 = 30.6 at full step
  assert(digitalValues[pins.enable]==HIGH); // no idle holding current
  assert(digitalValues[pins.wheelStandby]==LOW && digitalValues[pins.pumpStandby]==LOW);
}
int main() {
  setup(); assert(configured && !armed && digitalValues[pins.enable]==HIGH);
  int initialStepEdges=risingEdges[pins.step];
  tick(5000); assert(digitalValues[pins.enable]==HIGH && risingEdges[pins.step]==initialStepEdges);
  send("HOME30"); assert(!moving());
  send("PINS,PASTED");
  assert(pins.step==27 && pins.dir==33 && pins.enable==32 && pins.home==22);
  send("ARM"); tick(5000); assert(!moving() && digitalValues[pins.enable]==HIGH);
  runModel(false); send("STOP"); assert(!homed && digitalValues[pins.enable]==HIGH);
  runModel(true); send("STOP");

  // Raw contact pauses immediately, before the stable-contact debounce completes.
  mockLowPins[pins.home]=false; send("ARM"); send("HOME30");
  tick(10); long count=phaseSteps;
  mockLowPins[pins.home]=true; tick(10);
  assert(phase==SEEK_HOME && phaseSteps==count);
  mockLowPins[pins.home]=false; tick(30); assert(phase==SEEK_HOME);
  send("STOP"); assert(!moving() && !armed && digitalValues[pins.enable]==HIGH);

  // Stuck pressed: bounded release travel fails instead of moving 30 degrees.
  mockLowPins[pins.home]=true; send("ARM"); send("HOME30");
  while(moving()) tick();
  assert(phase==FAILED && !homed && digitalValues[pins.enable]==HIGH);
  // Unplugged/never-pressed switch: seek has bounded travel and phase timeout.
  mockLowPins[pins.home]=false; send("ARM"); send("HOME30");
  while(moving()) tick();
  assert(phase==FAILED && !homed);
  send("ARM"); send("HOME30"); mockMillis+=PHASE_TIMEOUT_MS; serviceTest();
  assert(phase==FAILED && digitalValues[pins.enable]==HIGH);
  // A pin map cannot be changed while its previous outputs remain configured.
  send("PINS,EARLIER"); assert(pins.step==27 && pins.home==22);
  puts("PASS: boot/idle/complete disable, fixed pin map, two-pass home, bounce, 30-deg pulses, stuck switches, STOP, timeout");
}
