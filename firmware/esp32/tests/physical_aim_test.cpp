// Fake Arduino I/O only; this executable cannot operate actual hardware.
#define TURRET_DEMO_MODE false
#define TURRET_AIM_ONLY true // dry path, independent of the sketch's current default
#define TURRET_CALIBRATED false
#include "Arduino.h"
#include <assert.h>
#include <math.h>
#include <string.h>
bool targetVisible();
bool targetInRange();
void aimAt(float);
#include "../FireTurret/FireTurret.ino"

static void send(const char *line) {
  char copy[96]; snprintf(copy,sizeof(copy),"%s",line); acceptLine(copy);
}
int main() {
  setup();
  assert(AIM_ONLY && !DEMO_MODE && !CALIBRATED);
  assert(state==WAIT_START && digitalValues[PUMP_PIN]==LOW);
  pump(true); assert(digitalValues[PUMP_PIN]==LOW); // interlock independent of state
  send("FIRE,1,1,0.95"); send("AIM_RESULT,1,7.3209");
  serviceStateMachine(); assert(state==WAIT_START && !aimSet);

  // Model a completed home reference; angle commands do not bypass homing.
  homed=true; position=target=0; transition(CALCULATE_AIM);
  serviceStateMachine(); assert(aimPending && state==CALCULATE_AIM);
  char reply[96];
  snprintf(reply,sizeof(reply),"AIM_RESULT,%lu,7.3209",(unsigned long)aimRequestId);
  send(reply);
  assert(aimSet && !aimPending && target>0);
  float commandedAngle=90.0f-target/STEPS_PER_DEGREE;
  assert(fabsf(commandedAngle-7.3209f)<=0.5f/STEPS_PER_DEGREE+0.0001f);
  position=target; // stand in for actual commanded pulse completion
  serviceStateMachine();
  assert(state==HOLD_AIM && digitalValues[PUMP_PIN]==LOW);
  send("FIRE,1,1,0.95"); serviceStateMachine(); assert(state==HOLD_AIM);
  send("RANGE_UNKNOWN"); assert(state==WAIT_RANGE && digitalValues[PUMP_PIN]==LOW);
  send("STOP"); assert(state==FAULT && digitalValues[ENABLE_PIN]==HIGH);
  pump(true); assert(digitalValues[PUMP_PIN]==LOW);
  puts("PASS: aim-only interlock, start gate, Pi request, angle-to-steps, hold, unknown range, STOP");
}
