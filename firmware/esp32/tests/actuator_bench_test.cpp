#include "Arduino.h"
#include <assert.h>
#include <string.h>
#include "../ActuatorBench/ActuatorBench.ino"

static void send(const char *line) {
  char copy[80]; snprintf(copy,sizeof(copy),"%s",line); acceptLine(copy);
}
static void assertStopped() {
  assert(running==NONE && !stepHigh);
  assert(digitalValues[RoverPins::WHEEL_STBY]==LOW);
  assert(digitalValues[RoverPins::PUMP_STBY]==LOW);
  assert(digitalValues[RoverPins::STEP_ENABLE]==HIGH);
  assert(digitalValues[RoverPins::STEP]==LOW);
}
int main() {
  // No GPIO collisions across motors, switches and all four encoder signals.
  for(int a:RoverPins::OUTPUTS) {
    for(int b:RoverPins::INPUTS) assert(a!=b);
    int occurrences=0; for(int b:RoverPins::OUTPUTS) occurrences+=(a==b);
    assert(occurrences==1);
  }
  for(int a:RoverPins::INPUTS) {
    int occurrences=0; for(int b:RoverPins::INPUTS) occurrences+=(a==b);
    assert(occurrences==1);
  }
  setup(); assertStopped(); assert(armed==NONE && analogReads==0);
  send("TEST,L,60,500"); assertStopped();
  send("ARM,L"); send("TEST,R,60,500"); assertStopped();
  send("TEST,L,60,500");
  assert(running==LEFT_WHEEL && pwmValues[RoverPins::LEFT_PWM]==60);
  assert(digitalValues[RoverPins::LEFT_IN1]==HIGH && digitalValues[RoverPins::LEFT_IN2]==LOW);
  assert(digitalValues[RoverPins::PUMP_STBY]==LOW && digitalValues[RoverPins::STEP_ENABLE]==HIGH);
  assert(digitalValues[RoverPins::RIGHT_IN1]==LOW && digitalValues[RoverPins::RIGHT_IN2]==LOW);
  assert(pwmValues[RoverPins::RIGHT_PWM]==255);
  uint32_t firstStart=startedAt;
  send("ARM,PUMP"); send("PUMP,1000");
  assert(running==LEFT_WHEEL && startedAt==firstStart && durationMs==500);
  mockMillis+=500; serviceActuator(); assertStopped(); assert(armed==NONE);
  send("ARM,R"); send("TEST,R,-60,500");
  assert(digitalValues[RoverPins::RIGHT_IN1]==LOW && digitalValues[RoverPins::RIGHT_IN2]==HIGH);
  send("STOP"); assertStopped();
  send("ARM,PUMP"); send("PUMP,300");
  assert(running==WATER_PUMP && digitalValues[RoverPins::PUMP_STBY]==HIGH);
  assert(digitalValues[RoverPins::WHEEL_STBY]==LOW && digitalValues[RoverPins::STEP_ENABLE]==HIGH);
  mockMillis+=299; serviceActuator(); assert(running==WATER_PUMP);
  mockMillis+=1; serviceActuator(); assertStopped();
  send("ARM,PUMP"); send("PUMP,1001"); assertStopped(); assert(armed==NONE);
  send("ARM,L"); send("TEST,L,81,500"); assertStopped();
  send("ARM,PUMP"); send("PUMP,300junk"); assertStopped();
  send("ARM,PUMP"); send("PUMP,4294967596"); assertStopped();
  send("ARM,L"); send("TEST,L,4294967356,500"); assertStopped();
  send("ARM,STEPPER"); send("STEP,4294967316"); assertStopped();

  int before=risingEdges[RoverPins::STEP];
  send("ARM,STEPPER"); send("STEP,20");
  assert(running==TURRET && remainingSteps==20 && digitalValues[RoverPins::DIR]==HIGH);
  assert(digitalValues[RoverPins::PUMP_STBY]==LOW && digitalValues[RoverPins::WHEEL_STBY]==LOW);
  // Advance in one-microsecond increments to check actual pulse widths/counts.
  uint32_t lastRise=0;
  for(uint32_t t=0;running!=NONE && t<200000;++t) {
    ++mockMicrosOffset;
    bool wasHigh=stepHigh;
    serviceActuator();
    if(!wasHigh && stepHigh) lastRise=micros();
    if(wasHigh && !stepHigh) assert(uint32_t(micros()-lastRise)>=STEP_HIGH_US);
  }
  assertStopped(); assert(risingEdges[RoverPins::STEP]-before==20);
  send("ARM,STEPPER"); send("STEP,-20"); assert(digitalValues[RoverPins::DIR]==LOW);
  mockLowPins[RoverPins::HOME]=true; serviceActuator(); assertStopped();
  send("ARM,STEPPER"); send("STEP,20"); assertStopped();
  mockLowPins[RoverPins::HOME]=false;
  send("ARM,STEPPER"); send("STEP,51"); assertStopped();
  send("ARM,STEPPER"); send("STEP,20"); send("STOP"); assertStopped();
  send("ARM,STEPPER"); send("STEP,20"); mockMillis+=1000;
  serviceActuator(); assertStopped(); // wall-clock timeout even with no STEP service
  mockMillis=UINT32_MAX-100;
  send("ARM,PUMP"); send("PUMP,300"); mockMillis+=300;
  serviceActuator(); assertStopped(); // rollover does not extend the pulse
  assert(analogReads==0);
  puts("PASS: actuator isolation, arming, limits, pulse timing, STEP count, home, STOP, rollover");
}
