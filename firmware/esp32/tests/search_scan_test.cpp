// Fake Arduino I/O only: no physical wheels move. Build/run on a host, e.g.
//   g++ -std=c++11 -I firmware/esp32/tests firmware/esp32/tests/search_scan_test.cpp -o /tmp/search_scan_test
#define TURRET_DEMO_MODE false
#define TURRET_AIM_ONLY true // dry path, independent of the sketch's current default
#define TURRET_CALIBRATED false
#define TURRET_BASE_ONLY_TEST false // full sequence; see base_only_scan_test.cpp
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
static void tick() { servicePhysicalBase(); serviceStateMachine(); servicePhysicalBase(); }
static int logicalLeft() { return wheelLeftDuty*RoverPins::LEFT_FORWARD_SIGN; }
static int logicalRight() { return wheelRightDuty*RoverPins::RIGHT_FORWARD_SIGN; }
static void wheelsOff() {
  assert(!wheelPulseActive && digitalValues[RoverPins::WHEEL_STBY]==LOW);
}
// dir +1 = pivot left (right wheel forward), -1 = pivot right.
static void turning(int dir, int pwm) {
  assert(wheelPulseActive && digitalValues[RoverPins::WHEEL_STBY]==HIGH);
  assert((logicalRight()>0)==(dir>0) && logicalLeft()==-logicalRight());
  assert(pwmValues[RoverPins::LEFT_PWM]==pwm && pwmValues[RoverPins::RIGHT_PWM]==pwm);
}
// Look phase: coast for the settle time, then still frames and the dwell time.
static void look() {
  mockMillis+=SCAN_SETTLE_MS; tick(); assert(!wheelPulseActive);
  for(uint32_t i=0;i<SCAN_MIN_FRAMES;++i) { frame(); tick(); assert(!wheelPulseActive); }
  mockMillis+=SCAN_DWELL_MS-SCAN_SETTLE_MS;
}
// One scan step that turns the left wheel by `ticks` encoder counts.
static void step(long ticks) {
  look(); tick(); turning(scanDir,SCAN_PWM);
  frame(); assert(wheelPulseActive); // a no-fire frame mid-step must not cut it short
  MixedEncoders::counts[0]-=ticks;
  mockMillis+=SCAN_PULSE_MS; tick(); wheelsOff();
  frame(); tick(); assert(!wheelPulseActive); // coasting: no immediate next step
}
static void newSearch() {
  frame(); // explicit no-fire frame clears any fire left over from a previous case
  transition(SEARCH); homed=true; position=target=50; parking=false; tick();
  assert(scanStarted && !scanDone);
}

int main() {
  setup(); wheelsOff();
  send("TRACK_START"); assert(trackingSession);
  assert(fabsf(SCAN_DEG_PER_LEFT_COUNT*7056-360)<0.01f); // 2520 counts/rev, 80 mm, 0.224 m

  // Never scan while the post-home park move is still running.
  transition(SEARCH); homed=true; position=40; target=50; parking=true;
  tick(); assert(!scanStarted); wheelsOff();
  position=target; tick(); assert(!parking && scanStarted && scanDir==SCAN_DEFAULT_DIR);
  // Step-and-look: each step needs settle time, still frames and dwell first.
  step(300); step(300);
  assert(scanSteps==2 && !scanDone);

  // One full revolution (by left encoder) with no fire: stop scanning, stay in Search.
  newSearch();
  for(int i=0;i<7;++i) step(1000); // 7000 counts = 357 deg: not yet a full turn
  assert(!scanDone);
  step(1000);                       // 8000 counts = 408 deg > 360
  assert(scanDone && state==SEARCH && strstr(Serial.lastLine,"SCAN_COMPLETE")!=nullptr);
  look(); tick(); wheelsOff();

  // Wheels commanded but encoder not moving: stop rather than drive blindly.
  newSearch();
  for(int i=0;i<SCAN_STALL_STEPS;++i) step(0);
  look(); tick(); wheelsOff();
  assert(scanDone && strstr(Serial.lastLine,"NO_WHEEL_MOTION")!=nullptr);

  // Time limit.
  newSearch(); mockMillis+=SCAN_MAX_MS; tick(); wheelsOff();
  assert(scanDone && strstr(Serial.lastLine,"TIME_LIMIT")!=nullptr);

  // Fire seen without depth during a step: wheels stop at once.
  newSearch(); look(); tick(); turning(SCAN_DEFAULT_DIR,SCAN_PWM);
  send("RANGE_UNKNOWN"); wheelsOff(); assert(state==WAIT_RANGE);

  // First fire seen mid-step stops the scan and hands over to alignment.
  newSearch(); look(); tick(); turning(1,SCAN_PWM);
  frame(true,-20); wheelsOff(); // fire on the right, opposite the left scan
  tick(); assert(state==CHARACTERIZE); wheelsOff();
  tick(); assert(state==ALIGN_BASE);
  mockMillis+=TURN_PAUSE_MS; frame(true,-20); tick();
  assert(state==ALIGN_BASE && wheelPulseActive && logicalLeft()>0 && logicalRight()<0);

  // Fire lost again: the new scan turns toward the side it was last seen (right).
  mockMillis+=TARGET_MEMORY_MS; frame(); tick();
  assert(state==SEARCH && scanStarted && scanDir==-1);
  look(); tick(); turning(-1,SCAN_PWM);

  send("STOP"); assert(state==FAULT); wheelsOff();
  puts("PASS: scan waits for park, step-and-look, mid-step frames, full turn stop, stall stop, time limit, RANGE_UNKNOWN, fire handover, turn toward lost fire, STOP");
}
