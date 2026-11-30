// Fake I/O only: no physical motors are connected to this test.
#define TURRET_DEMO_MODE false
#define TURRET_AIM_ONLY true // dry path, independent of the sketch's current default
#define TURRET_CALIBRATED false
#include "Arduino.h"
#include <assert.h>
#include <string.h>
bool targetVisible();
bool targetInRange();
void aimAt(float);
#include "../FireTurret/FireTurret.ino"
static void send(const char *line) {
  char copy[96]; snprintf(copy,sizeof(copy),"%s",line); acceptLine(copy);
}
static void stoppedBase() {
  servicePhysicalBase();
  assert(!wheelPulseActive && wheelLeftDuty==0 && wheelRightDuty==0);
  assert(digitalValues[RoverPins::WHEEL_STBY]==LOW && digitalValues[PUMP_PIN]==LOW);
}
int main() {
  setup();
  send("PRACTICE_AIM_START"); assert(practiceAim && !trackingSession && state==WAIT_START);
  assert(!strcmp(Serial.lastLine,"PRACTICE_READY,WHEELS_OFF,PUMP_OFF"));
  send("TRACK_START"); assert(!trackingSession);
  send("TRACK,1,1,1,0.95,20"); serviceStateMachine();
  assert(state==WAIT_START && !homed); stoppedBase();
  send("START"); assert(state==HOMING); stoppedBase();
  // Stand in for completed physical homing/parking; requests never bypass it.
  homed=true; position=target=50; transition(SEARCH);
  serviceStateMachine(); serviceStateMachine(); assert(state==CALCULATE_AIM);
  serviceStateMachine(); assert(aimPending); stoppedBase();
  char reply[96];
  snprintf(reply,sizeof(reply),"AIM_RESULT,%lu,7.32",(unsigned long)aimRequestId);
  send(reply); assert(aimSet && target<position); stoppedBase();
  position=target; serviceStateMachine(); assert(state==HOLD_AIM); stoppedBase();
  pump(true); assert(digitalValues[PUMP_PIN]==LOW);
  send("TRACK,2,0,0,0,0"); serviceStateMachine(); assert(state==WAIT_RANGE); stoppedBase();
  send("TRACK,3,1,1,0.95,-20"); serviceStateMachine(); serviceStateMachine();
  assert(state==CALCULATE_AIM); stoppedBase();
  send("RANGE_UNKNOWN"); assert(state==WAIT_RANGE); stoppedBase();
  send("STOP"); assert(state==FAULT && digitalValues[ENABLE_PIN]==HIGH); stoppedBase();
  send("PRACTICE_AIM_START"); assert(state==FAULT); // reset required
  puts("PASS: practice session, start/home gate, off-axis aim, wheel/pump interlock, invalid depth, STOP");
}
