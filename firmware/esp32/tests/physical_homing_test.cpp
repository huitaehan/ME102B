// Host-only I/O model. This test cannot operate actual hardware.
#define TURRET_DEMO_MODE false
#define TURRET_AIM_ONLY true // dry path, independent of the sketch's current default
#define TURRET_CALIBRATED false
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

  // First contact keeps the driver energized and pushes a short overtravel
  // toward home, even if the light touch bounces open. It is not yet homed.
  assert(HOME_OVERTRAVEL_STEPS==2);
  switchRaw=true; switchStable=false;
  for(int i=0;i<HOME_OVERTRAVEL_STEPS;++i) {
    if(i==1) switchRaw=false; // bounce during the push does not stop it
    nextStep=micros(); serviceStepper();
    assert(stepperEnabled && pulseHigh && digitalValues[DIR_PIN]==int(HOME_DIR_HIGH));
    mockMillis+=1; serviceStepper(); assert(!pulseHigh);
    serviceStateMachine(); assert(state==HOMING && !homed);
  }
  assert(homeContact && homeOvertravel==HOME_OVERTRAVEL_STEPS);
  // After overtravel: hold (driver stays ON, no more steps) while debouncing.
  switchRaw=true; switchStable=false; long travelled=homeTravel;
  nextStep=micros(); serviceStepper(); serviceStepper();
  assert(stepperEnabled && !pulseHigh && homeTravel==travelled &&
         digitalValues[ENABLE_PIN]==LOW && !homed);
  switchStable=true; serviceStateMachine();
  assert(state==SEARCH && homed && POST_HOME_ELEVATION_DEG==0);
  assert(position==-HOME_OVERTRAVEL_STEPS); // 90-degree reference stays at contact
  nextStep=micros()+2000; // driver stayed on; the park move continues on schedule
  assert(target==lroundf(90*STEPS_PER_DEGREE));
  assert(target==50); // 200-step motor, full-step, 1:1: vertical to forward horizontal
  // A visible target cannot start characterization while the nozzle is parking.
  fire=haveVision=rangeKnown=true; lastVision=millis();
  serviceStateMachine(); assert(state==SEARCH);
  serviceStepper(); mockMillis+=3; serviceStepper();
  assert(pulseHigh && digitalValues[DIR_PIN]==!int(HOME_DIR_HIGH));
  mockMillis+=1; serviceStepper();
  // Fire without valid depth during the park must not cancel it (this froze
  // the nozzle at the switch), and valid range waits until it is parked.
  char unknown[]="RANGE_UNKNOWN"; acceptLine(unknown);
  assert(state==WAIT_RANGE && target==50 && parking);
  fire=rangeKnown=true; lastVision=millis(); serviceStateMachine();
  assert(state==WAIT_RANGE && target==50);
  position=target; switchRaw=switchStable=false;
  serviceStepper(); assert(digitalValues[ENABLE_PIN]==HIGH && !stepperEnabled);
  serviceStateMachine(); assert(!parking && state==CHARACTERIZE);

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

  // Pushed and held, but the switch still opens: fault instead of looping.
  mockLowPins[HOME_PIN]=false; transition(HOMING);
  homeContact=true; homeOvertravel=HOME_OVERTRAVEL_STEPS; pulseHigh=false;
  serviceStateMachine(); assert(state==HOMING); // brief opening is tolerated
  mockMillis+=HOME_HOLD_LOST_MS; serviceStateMachine();
  assert(state==FAULT && !homed && digitalValues[ENABLE_PIN]==HIGH);

  // The separate SCL button requests a home only after a new debounced press.
  state=WAIT_START; startRaw=startStable=previousStart=false; releasedBeforeStart=true;
  mockLowPins[RoverPins::HOME_REQUEST]=true; checkStartButton();
  mockMillis+=31; checkStartButton(); serviceStateMachine(); assert(state==HOMING);
  puts("PASS: disabled boot/idle, home release, held contact with overtravel, uncancellable park, not-held fault, travel bounds and SCL request");
}
