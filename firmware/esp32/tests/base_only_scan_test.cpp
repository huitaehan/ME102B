// Fake Arduino I/O only: no physical wheels or stepper move. Build/run on a host, e.g.
//   g++ -std=c++11 -I firmware/esp32/tests firmware/esp32/tests/base_only_scan_test.cpp -o /tmp/base_only_scan_test
#define TURRET_DEMO_MODE false
#define TURRET_AIM_ONLY true
#define TURRET_CALIBRATED false
#define TURRET_BASE_ONLY_TEST true
#include "Arduino.h"
#include <assert.h>
#include <math.h>
#include <string.h>
bool targetVisible();
bool targetInRange();
void aimAt(float);
#include "../FireTurretScan/FireTurretScan.ino"

static uint32_t seq=0;
static void send(const char *line) {
  char copy[96]; snprintf(copy,sizeof(copy),"%s",line); acceptLine(copy);
}
static void frame(bool fireSeen=false, float yaw=0) {
  char line[96];
  snprintf(line,sizeof(line),"TRACK,%lu,%d,%.4f,%.4f,%.3f",(unsigned long)++seq,
           int(fireSeen),fireSeen?1.:0.,fireSeen?.95:0.,static_cast<double>(yaw));
  send(line);
}
static void tick() { servicePhysicalBase(); serviceStateMachine(); servicePhysicalBase(); serviceStepper(); }
static void stepperOff() { assert(!stepperEnabled && digitalValues[ENABLE_PIN]==HIGH); }

int main() {
  setup();
  send("TRACK_START");
  // The unhomed nozzle may be resting on the limit switch; that must not matter.
  mockLowPins[HOME_PIN]=true; checkLimitSwitch(); mockMillis+=31; checkLimitSwitch();
  assert(switchStable);

  // START skips homing: straight to Search, stepper never enabled.
  send("START");
  assert(state==SEARCH && !homed && strstr(Serial.lastLine,"TURRET_HOMING_SKIPPED")!=nullptr);
  tick(); assert(state==SEARCH && scanStarted); stepperOff(); // no Fault from the switch

  // One scan step (left by default) after settle, still frames and dwell.
  mockMillis+=SCAN_SETTLE_MS; tick();
  for(uint32_t i=0;i<SCAN_MIN_FRAMES;++i) { frame(); tick(); }
  mockMillis+=SCAN_DWELL_MS-SCAN_SETTLE_MS; tick();
  assert(wheelPulseActive && scanMoving);

  // Fire appears 10 deg left mid-step: scan stops, Characterize -> Align base.
  frame(true,10); tick(); assert(state==CHARACTERIZE && !wheelPulseActive);
  tick(); assert(state==ALIGN_BASE);
  mockMillis+=TURN_PAUSE_MS; frame(true,10); tick(); assert(wheelPulseActive);
  mockMillis+=wheelPulseDuration; tick(); assert(!wheelPulseActive);

  // Three centred frames over 600 ms: aligned, then hold (no aim request).
  frame(true,0); tick();
  mockMillis+=300; frame(true,0); tick();
  mockMillis+=300; frame(true,0); tick(); assert(state==CHARACTERIZE);
  tick();
  assert(state==HOLD_AIM && strstr(Serial.lastLine,"BASE_ALIGNED,TEST_HOLD")!=nullptr);
  assert(aimRequestId==0 && !aimPending); stepperOff();
  mockMillis+=100; frame(true,0); tick(); assert(state==HOLD_AIM); // stays centred

  // Fire moves off centre: re-align.
  mockMillis+=100; frame(true,15); tick(); assert(state==ALIGN_BASE);

  send("STOP"); assert(state==FAULT); stepperOff();
  puts("PASS: base-only test skips homing, ignores switch, scans, aligns on first fire, holds without aiming, re-aligns, STOP");
}
