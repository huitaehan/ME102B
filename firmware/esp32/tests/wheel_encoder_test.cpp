// Host-only fake Arduino I/O; never drives actual hardware.
#include "Arduino.h"
#include <assert.h>
#include <string.h>
#include "../WheelEncoderTest/WheelEncoderTest.ino"

static void send(const char *line) {
  char copy[80]; snprintf(copy,sizeof(copy),"%s",line); acceptLine(copy);
}
static void setAB(int wheel,int state) {
  mockLowPins[wheel==0?LA:RA]=(state&2)==0;
  mockLowPins[wheel==0?LB:RB]=(state&1)==0;
  if(wheel==0) leftISR(); else rightISR();
}
static void cycle(int wheel,bool positive=true) {
  const int up[]={2,0,1,3},down[]={1,0,2,3};
  for(int i=0;i<4;++i) setAB(wheel,positive?up[i]:down[i]);
}
static void disabled() {
  assert(!active && armed==-1 && digitalValues[STBY]==LOW);
  assert(digitalValues[STEPPER_EN]==HIGH && digitalValues[PUMP]==LOW);
  assert(pwmValues[LPWM]==0 && pwmValues[RPWM]==0);
}
static void settle() { mockMillis+=500; serviceRun(); assert(!settling); }
int main() {
  setup(); disabled();
  assert(EXPECTED_COUNTS_PER_WHEEL_REV==1760);
  assert(countsPerRev[0]==2520 && countsPerRev[1]==0);
  send("READ"); assert(strstr(Serial.lastLine,"CPR_L_2520")!=nullptr);
  send("ARM,L"); send("REV,L,1"); disabled(); // cannot run before enabling encoders
  // Separate, explicitly armed open-loop diagnostic: never authorizes REV/JOG.
  send("ARM_MOTOR,L"); send("MOTOR,L,61,200"); disabled();
  send("ARM_MOTOR,L"); send("MOTOR,L,50,201"); disabled();
  send("ARM_MOTOR,L"); send("MOTOR,R,50,200"); disabled();
  send("ARM_MOTOR,L"); send("MOTOR,L,4294967346,200"); disabled();
  send("ARM_MOTOR,L"); send("MOTOR,L,50,200");
  assert(active && motorPulse && duty==50 && pwmValues[LPWM]==50);
  assert(digitalValues[STEPPER_EN]==HIGH && digitalValues[PUMP]==LOW);
  assert(digitalValues[R1]==LOW && digitalValues[R2]==LOW);
  badEdges[0]=1; mockMillis+=199; serviceRun(); assert(active); // diagnostic doesn't use encoder feedback
  ++mockMillis; serviceRun(); disabled(); settle();
  assert(strstr(Serial.lastLine,"POSITION_UNVERIFIED")!=nullptr);
  send("ARM_MOTOR,L"); send("MOTOR,L,-50,200");
  assert(digitalValues[L1]==LOW && digitalValues[L2]==HIGH);
  send("STOP"); disabled(); mockMillis+=500; serviceRun(); disabled();
  mockMillis=UINT32_MAX-100;
  send("ARM_MOTOR,L"); send("MOTOR,L,50,200");
  mockMillis+=200; serviceRun(); disabled(); settle(); // timeout across rollover
  send("ARM_MOTOR,L"); send("JOG,L,1"); disabled();
  send("ENCODERS");
  cycle(0); assert(counts[0]==4 && badEdges[0]==0);
  cycle(0,false); assert(counts[0]==0); // x4 decoding reverses, no accumulated false travel
  cycle(1,false); assert(counts[1]==1); // one B rising edge; actual direction is unknown
  assert(MixedEncoders::snapshot().rightUnknown==1);
  send("ZERO"); assert(counts[0]==0 && counts[1]==0);
  send("CAL,L");
  for(int i=0;i<440;++i) cycle(0);
  send("CAL_DONE"); assert(countsPerRev[0]==1760 && calibrating==-1); disabled();
  send("ARM,L"); send("REV,R,1"); disabled(); // wrong wheel cannot start
  send("ARM,L"); send("REV,L,1");
  assert(active && duty==START_PWM && digitalValues[L1]==HIGH && digitalValues[L2]==LOW);
  assert(pwmValues[RPWM]==255 && digitalValues[R1]==LOW && digitalValues[R2]==LOW);
  for(int i=0;i<439;++i) {
    ++mockMillis; cycle(0); serviceRun(); assert(active && duty<=MAX_PWM);
  }
  ++mockMillis; cycle(0); serviceRun(); disabled(); assert(settling);
  // Report actual extra movement after coast instead of claiming an exact 360 deg.
  cycle(0); settle(); assert(strstr(Serial.lastLine,"ESTIMATED_")!=nullptr);
  send("ZERO"); send("ARM,R"); send("REV,R,-1"); disabled(); // right uncalibrated
  send("CPR,R,440"); send("ARM,R"); send("REV,R,-1");
  assert(active && digitalValues[R1]==LOW && digitalValues[R2]==HIGH);
  for(int i=0;i<440;++i) { ++mockMillis; cycle(1,false); serviceRun(); }
  disabled(); settle();
  send("ZERO"); send("CAL,R");
  for(int i=0;i<630;++i) cycle(1);
  send("CAL_DONE"); assert(countsPerRev[1]==630 && calibrating==-1);
  assert(MixedEncoders::snapshot().rightEstimate==0);
  assert(MixedEncoders::snapshot().rightUnknown==630); // hand direction not guessed
  send("ZERO"); send("ARM,L"); send("REV,L,1");
  mockMillis+=NO_PROGRESS_MS; serviceRun(); disabled(); settle();
  send("ZERO"); send("ARM,L"); send("REV,L,1");
  setAB(0,0); serviceRun(); disabled(); assert(badEdges[0]==1); settle();
  assert(strstr(Serial.lastLine,"NO_VALID_ANGLE_ESTIMATE")!=nullptr);
  setAB(0,3); send("ZERO"); send("ARM,L"); send("REV,L,1"); send("STOP"); disabled();
  send("ARM,L"); send("REV,L,1"); send("CPR,L,1760"); disabled(); settle();
  send("ARM,L"); send("REV,L,1");
  mockMillis+=RUN_TIMEOUT_MS; serviceRun(); disabled(); settle();
  send("ZERO"); send("ARM,L"); send("REV,L,1,61"); disabled();
  send("ARM,L"); send("REV,L,1,4294967346"); disabled();
  send("ARM,L"); send("REV,L,1,50junk"); disabled();
  send("ARM,L"); send("REV,L,1,50");
  assert(active && !motorPulse && fixedRunPwm==50 && duty==50);
  for(int i=0;i<440;++i) {
    ++mockMillis; cycle(0); serviceRun();
    if(active) assert(duty==50); // no ramp or endpoint taper in fixed comparison
  }
  disabled(); settle();
  send("ZERO"); send("ARM,L"); send("JOG,L,1,50");
  assert(active && jog && !motorPulse);
  setAB(0,0); serviceRun(); disabled(); settle(); // invalid transition still stops fixed PWM
  setAB(0,3); setAB(1,3); send("ZERO"); send("WATCH,R");
  assert(watching); disabled();
  send("ARM_MOTOR,R"); assert(armed==-1 && !active); // monitor blocks powered tests
  const int states[]={2,0,1,3};
  for(int state:states) {
    mockLowPins[RA]=(state&2)==0; mockLowPins[RB]=(state&1)==0;
    serviceWatch(); // deliberately don't run ISR: monitor is independent
  }
  assert(watchAEdges[1]==2 && watchBEdges[1]==2 && watchMask[1]==15);
  assert(watchAEdges[0]==0 && watchBEdges[0]==0);
  mockMillis+=10000; serviceWatch(); assert(!watching);
  assert(strstr(Serial.lastLine,"WATCH_END")!=nullptr); disabled();
  send("WATCH,R"); send("STOP"); assert(!watching); disabled();
  puts("PASS: left x4, right B-only pulses, calibration, isolation, limits, no feedback, invalid left edges, STOP, coast report");
}
