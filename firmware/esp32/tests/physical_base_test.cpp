// Fake Arduino I/O: never operates actual motors. Build/run separately on a host.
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

static uint32_t seq=0;
static void send(const char *line) {
  char copy[96]; snprintf(copy,sizeof(copy),"%s",line); acceptLine(copy);
}
static void observe(float yaw, bool fire=true) {
  char line[96];
  snprintf(line,sizeof(line),"TRACK,%lu,%d,%.4f,%.4f,%.3f",(unsigned long)++seq,
           int(fire),fire?1.:0.,fire?.95:0.,static_cast<double>(yaw));
  send(line);
}
static void stopped() {
  assert(!wheelPulseActive && wheelLeftDuty==0 && wheelRightDuty==0);
  assert(digitalValues[RoverPins::WHEEL_STBY]==LOW);
  assert(pwmValues[RoverPins::LEFT_PWM]==0 && pwmValues[RoverPins::RIGHT_PWM]==0);
  assert(digitalValues[PUMP_PIN]==LOW);
}
static int logicalLeft() { return wheelLeftDuty*RoverPins::LEFT_FORWARD_SIGN; }
static int logicalRight() { return wheelRightDuty*RoverPins::RIGHT_FORWARD_SIGN; }
// Tank turn: equal duty, opposite chassis directions, both channels driven.
// turn=+1 is a left turn (right wheel forward), -1 a right turn.
static void tank(int turn) {
  assert(wheelPulseActive);
  assert((logicalRight()>0)==(turn>0) && logicalLeft()==-logicalRight());
  assert(abs(wheelLeftDuty)>=TURN_MIN_PWM && abs(wheelLeftDuty)<=TURN_MAX_PWM);
  assert(pwmValues[RoverPins::LEFT_PWM]==abs(wheelLeftDuty));
  assert(pwmValues[RoverPins::RIGHT_PWM]==abs(wheelRightDuty));
  assert(digitalValues[RoverPins::LEFT_IN1]==(wheelLeftDuty>0?HIGH:LOW));
  assert(digitalValues[RoverPins::LEFT_IN2]==(wheelLeftDuty<0?HIGH:LOW));
  assert(digitalValues[RoverPins::RIGHT_IN1]==(wheelRightDuty>0?HIGH:LOW));
  assert(digitalValues[RoverPins::RIGHT_IN2]==(wheelRightDuty<0?HIGH:LOW));
  assert(digitalValues[RoverPins::WHEEL_STBY]==HIGH);
}
static void startPulse(float yaw) {
  mockMillis+=TURN_PAUSE_MS; observe(yaw); servicePhysicalBase();
  assert(wheelPulseActive && wheelPulseDuration>=TURN_MIN_PULSE_MS && wheelPulseDuration<=TURN_MAX_PULSE_MS);
}
int main() {
  BaseDemand forward=baseDemand(BaseMotion::Forward,50);
  assert(forward.left==50 && forward.right==50);
  BaseDemand left=baseDemand(BaseMotion::Left,50), right=baseDemand(BaseMotion::Right,50);
  assert(left.left==-50 && left.right==50 && right.left==50 && right.right==-50);
  setup(); stopped();
  observe(20); assert(!haveVision); // TRACK cannot activate without session handshake
  send("TRACK_START"); assert(trackingSession && state==WAIT_START);
  observe(20); serviceStateMachine(); servicePhysicalBase();
  assert(state==WAIT_START); stopped(); // no homing/start bypass
  homed=true; position=target=0; state=SEARCH; // simulate completed physical home
  serviceStateMachine(); serviceStateMachine(); assert(state==ALIGN_BASE);
  servicePhysicalBase(); // first fresh off-centre target can pulse immediately
  tank(1);
  mockMillis+=wheelPulseDuration; servicePhysicalBase(); stopped();
  startPulse(20); tank(1);
  uint32_t started=wheelPulseStarted, duration=wheelPulseDuration, lastFrame=frameId;
  send("TRACK,1,1,1,0.95,20"); send("TRACK,999,1,1,0.95,nan");
  assert(frameId==lastFrame && wheelPulseStarted==started && wheelPulseDuration==duration);
  mockMillis+=duration; servicePhysicalBase(); stopped();
  mockMillis+=TURN_PAUSE_MS; servicePhysicalBase(); stopped(); // cannot repeat old frame
  startPulse(-20); tank(-1);
  observe(20); servicePhysicalBase(); stopped(); // reversal requires a stopped pause
  startPulse(20);
  send("RANGE_UNKNOWN"); assert(state==WAIT_RANGE && !physicalAligned); stopped();
  observe(0, false); serviceStateMachine(); assert(state==WAIT_RANGE); stopped();
  mockMillis+=TARGET_MEMORY_MS; observe(0, false); serviceStateMachine();
  assert(state==SEARCH); stopped();
  observe(20); serviceStateMachine(); serviceStateMachine(); assert(state==ALIGN_BASE);
  startPulse(20);
  mockMillis+=TRACK_FRESH_MS; servicePhysicalBase(); stopped(); // lost stream lease

  // An isolated target can authorize one bounded pulse through a short dropout.
  // Empty frames cannot refresh its age/ID, trigger repeats, or certify centring.
  mockMillis+=TURN_PAUSE_MS;
  observe(20);
  observe(0, false); serviceStateMachine(); servicePhysicalBase();
  assert(fire && !haveBearing && !baseAligned() && state==ALIGN_BASE);
  tank(1);
  uint32_t usedMeasurement=wheelCommandFrame;
  mockMillis+=wheelPulseDuration; servicePhysicalBase(); stopped();
  mockMillis+=TURN_PAUSE_MS; observe(0, false); servicePhysicalBase(); stopped();
  assert(wheelCommandFrame==usedMeasurement);

  // Cached bearings older than the short authorization window cannot start a turn.
  observe(20); mockMillis+=TURN_RETAIN_BEARING_MS;
  observe(0, false); servicePhysicalBase(); stopped();

  // Centred frames must be distinct, fresh, stopped, and span the settling time.
  observe(0); servicePhysicalBase();
  for(int i=0;i<100;++i) servicePhysicalBase();
  assert(!baseAligned() && physicalCenteredFrames==1);
  mockMillis+=300; observe(0); servicePhysicalBase(); assert(!baseAligned());
  mockMillis+=300; observe(0); servicePhysicalBase(); assert(baseAligned()); stopped();
  serviceStateMachine(); assert(state==CHARACTERIZE);
  serviceStateMachine(); assert(state==CALCULATE_AIM);
  serviceStateMachine(); assert(aimPending); stopped();
  char reply[80];
  snprintf(reply,sizeof(reply),"AIM_RESULT,%lu,7.3209",(unsigned long)aimRequestId);
  send(reply); assert(aimSet);
  position=target; serviceStateMachine(); assert(state==HOLD_AIM); stopped();
  observe(20); serviceStateMachine(); assert(state==ALIGN_BASE); // target moved while held
  startPulse(20); send("STOP"); assert(state==FAULT); stopped();
  observe(20); serviceStateMachine(); servicePhysicalBase(); assert(state==FAULT); stopped();
  // Model a new boot/homed session near millis rollover; pulse still expires.
  state=WAIT_START; trackingSession=false; send("TRACK_START");
  mockMillis=UINT32_MAX-330; transition(ALIGN_BASE);
  startPulse(20); mockMillis+=wheelPulseDuration; servicePhysicalBase(); stopped();
  puts("PASS: physical visual alignment, start gate, tank-turn directions, fixed pulses, stale input, settling, aim, STOP");
}
