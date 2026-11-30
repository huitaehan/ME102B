// Host-only fake I/O: no physical motors or pump.
#define TURRET_DEMO_MODE false
#ifdef TEST_WET_SWEEP
#define TURRET_AIM_ONLY false
#define TURRET_CALIBRATED true
#else
#define TURRET_AIM_ONLY true // dry path, independent of the sketch's current default
#define TURRET_CALIBRATED false
#endif
#include "Arduino.h"
#include <assert.h>
#include <string.h>
bool targetVisible();
bool targetInRange();
void aimAt(float);
#include "../FireTurret/FireTurret.ino"

static uint32_t sequence=0;
static void send(const char *line) {
  char copy[96]; snprintf(copy,sizeof(copy),"%s",line); acceptLine(copy);
}
static void observe() {
  char line[96];
  snprintf(line,sizeof(line),"TRACK,%lu,1,1,0.95,0",(unsigned long)++sequence);
  send(line); if(trackingSession) physicalAligned=true; // model maintained centring
}
static void baseAndPump(bool shooting=false) {
  assert(digitalValues[RoverPins::WHEEL_STBY]==LOW && !wheelPulseActive);
  assert(digitalValues[PUMP_PIN]==((shooting && !AIM_ONLY && !practiceAim)?HIGH:LOW));
}
static void tick() {
  ++mockMillis;
  if(mockMillis%100==0) observe();
  servicePhysicalBase(); serviceStateMachine(); serviceStepper();
  baseAndPump(state==SHOOT);
}
static void prepare(bool practice=false) {
  transition(FAULT); // stand in for a fresh boot/session
  state=WAIT_START; trackingSession=practiceAim=mockRun=false; sequence=0;
  send(practice?"PRACTICE_AIM_START":"TRACK_START");
  assert(practice?practiceAim:trackingSession);
  // Stand in for a successful physical home and horizontal park.
  homed=true; position=target=50; pulseHigh=false; switchRaw=switchStable=false;
  observe(); transition(CALCULATE_AIM); serviceStateMachine(); assert(aimPending);
}
static void plan(const char *values="-3,-8,2,2") {
  char line[96];
  snprintf(line,sizeof(line),"AIM_SWEEP_RESULT,%lu,%s",(unsigned long)aimRequestId,values);
  send(line);
}
static void reachSweep() {
  uint32_t deadline=millis()+10000;
  while(state==CALCULATE_AIM && millis()<deadline) { baseAndPump(); tick(); }
  assert(state==SHOOT && sweepActive); baseAndPump(true);
}
int main() {
  setup();
  prepare(); plan();
  assert(sweepPlanReady && target==elevationSteps(-8)); baseAndPump();
  reachSweep();
  long startPosition=position;
  uint32_t started=millis(), deadline=started+10000, previousRise=0;
  int edges=risingEdges[STEP_PIN];
  while(state==SHOOT && millis()<deadline) {
    tick();
    if(risingEdges[STEP_PIN]!=edges) {
      if(previousRise) assert(micros()-previousRise>=sweepIntervalUs);
      previousRise=micros(); edges=risingEdges[STEP_PIN];
      assert(digitalValues[DIR_PIN]==int(HOME_DIR_HIGH)); // upward sweep
    }
  }
  assert(position<startPosition && position==elevationSteps(2));
  assert(millis()-started>SHOOT_MS); // sweep completion, not the old 3s timer
  assert(state==(AIM_ONLY?HOLD_AIM:FIRE_CHECK)); baseAndPump();
  serviceStepper(); assert(digitalValues[ENABLE_PIN]==HIGH);

  // Explicit STOP and invalid depth cancel movement and pump immediately.
  prepare(); plan(); reachSweep(); send("STOP");
  assert(state==FAULT && !sweepActive && digitalValues[ENABLE_PIN]==HIGH); baseAndPump();
  prepare(); plan(); reachSweep(); send("RANGE_UNKNOWN");
  assert(state==WAIT_RANGE && !sweepActive && target==position); baseAndPump();

  // Timeout is independent of observations staying fresh.
  prepare(); plan(); reachSweep(); mockMillis+=sweepTimeoutMs; observe();
  serviceStateMachine(); assert(state==FAULT && !sweepActive); baseAndPump();

  // Malformed travel/rate/step-resolution plans never start the pump.
  const char *bad[]={"-3,-31,2,5","-3,-8,86,5","-3,2,-8,5","-3,-8,2,0",
                     "-3,-8,2,11","-3,-20,20,5","-3,-3,-2.99,5","-3,-8,2,nan"};
  for(const char *values:bad) {
    prepare(); plan(values); assert(state==FAULT && !sweepPlanReady); baseAndPump();
  }
  // Only pump-disabled firmware can enter practice, and still executes NEMA sweep.
  if(AIM_ONLY) {
    prepare(true); plan(); reachSweep();
    while(state==SHOOT) tick();
    assert(state==HOLD_AIM); baseAndPump();
  }
  puts("PASS: vertical-only sweep, preposition, rate, endpoints, pump timing, dry/wet interlocks and aborts");
}
