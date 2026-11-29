// Host-only I/O model. This test cannot operate actual hardware.
#define TURRET_DEMO_MODE false
#include "Arduino.h"
#include <assert.h>
bool targetVisible();
bool targetInRange();
void aimAt(float);
#include "../FireTurret/FireTurret.ino"

int main() {
  setup();
  assert(RoverPins::HOME==22 && RoverPins::STEP_ENABLE==32);
  assert(DRIVER_MICROSTEPS==1 && digitalValues[ENABLE_PIN]==HIGH);
  serviceStepper(); assert(!stepperEnabled && digitalValues[ENABLE_PIN]==HIGH);

  char startCommand[]="START";
  acceptLine(startCommand);
  assert(state==HOMING && !strcmp(Serial.lastLine,"STARTED,HOMING"));
  char duplicateStart[]="START";
  acceptLine(duplicateStart);
  assert(!strcmp(Serial.lastLine,"ERR,START,NOT_ALLOWED"));

  // If homing starts on the switch, first move away; contact is not a new home.
  mockLowPins[HOME_PIN]=true; transition(HOMING);
  serviceStateMachine(); assert(state==HOMING && homeReleasing && !homed);
  serviceStepper(); mockMillis+=3; serviceStepper();
  assert(stepperEnabled && pulseHigh && digitalValues[DIR_PIN]!=int(HOME_DIR_HIGH));
  mockMillis+=1; serviceStepper();
  mockLowPins[HOME_PIN]=false; switchRaw=switchStable=false;
  serviceStepper(); assert(!homeReleasing && homeTravel==0);

  // Seek pauses immediately on raw contact while waiting for debounce.
  switchRaw=true; switchStable=false;
  serviceStepper(); assert(!stepperEnabled && !homed);
  switchStable=true; serviceStateMachine();
  assert(state==SEARCH && homed && POST_HOME_ELEVATION_DEG==0);
  assert(target==lroundf(90*STEPS_PER_DEGREE));
  assert(target==50); // 200-step motor, full-step, 1:1: vertical to forward horizontal
  // A visible target cannot start characterization while the nozzle is parking.
  fire=haveVision=rangeKnown=true; lastVision=millis();
  serviceStateMachine(); assert(state==SEARCH);
  serviceStepper(); mockMillis+=3; serviceStepper();
  assert(pulseHigh && digitalValues[DIR_PIN]==!int(HOME_DIR_HIGH));
  mockMillis+=1; serviceStepper();
  position=target; switchRaw=switchStable=false;
  serviceStepper(); assert(digitalValues[ENABLE_PIN]==HIGH && !stepperEnabled);

  // A switch still pressed well into the park move is a fault, not permission
  // to continue all the way through the 90-degree move.
  state=SEARCH; homed=true; pulseHigh=false;
  position=long(ceilf(8*STEPS_PER_DEGREE)); target=50;
  switchRaw=switchStable=true; nextStep=micros();
  stepperEnabled=true; serviceStepper();
  assert(state==FAULT && digitalValues[ENABLE_PIN]==HIGH && !homed);

  // A stuck release switch or excessive seek travel stops all motion.
  mockLowPins[HOME_PIN]=true; transition(HOMING);
  homeTravel=lroundf(8*STEPS_PER_DEGREE); serviceStepper();
  assert(state==FAULT && !homed && digitalValues[ENABLE_PIN]==HIGH);
  mockLowPins[HOME_PIN]=false; transition(HOMING);
  homeTravel=lroundf(120*STEPS_PER_DEGREE); serviceStepper();
  assert(state==HOMING); // -30-degree position to the +90-degree home is in reach
  homeTravel=lroundf(HOME_SEEK_MAX_DEG*STEPS_PER_DEGREE); serviceStepper(); assert(state==FAULT);

  // The separate SCL button requests a home only after a new debounced press.
  state=WAIT_START; startRaw=startStable=previousStart=false; releasedBeforeStart=true;
  mockLowPins[RoverPins::HOME_REQUEST]=true; checkStartButton();
  mockMillis+=31; checkStartButton(); serviceStateMachine(); assert(state==HOMING);
  puts("PASS: disabled boot/idle, home release, contact, travel bounds and SCL request");
}
