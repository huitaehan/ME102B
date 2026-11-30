// Host-only I/O model; does not operate physical hardware.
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
  assert(MIN_ANGLE==-30 && HOME_SEEK_MAX_DEG>=120);
  const bool modes[]={false,true};
  const float angles[]={-3.8f,-30.0f,-30.01f};
  for(bool practice:modes) {
    for(float angle:angles) {
      // Stand in for completed homing/parking, live depth, and (for real mode)
      // completed base alignment, which are exercised in their own tests.
      practiceAim=practice; trackingSession=!practice; mockRun=false;
      homed=fire=rangeKnown=haveVision=haveBearing=physicalAligned=true;
      lastMeasuredTarget=lastVision=millis(); distanceM=1; bearingDeg=0;
      position=target=50; state=CALCULATE_AIM; aimPending=aimSet=false;
      serviceStateMachine(); assert(aimPending);
      assert(strstr(Serial.lastLine,",-30.00,85.00"));
      char reply[96];
      snprintf(reply,sizeof(reply),"AIM_RESULT,%lu,%.4f",(unsigned long)aimRequestId,static_cast<double>(angle));
      send(reply);
      if(angle<-30) { assert(state==FAULT && digitalValues[ENABLE_PIN]==HIGH); continue; }
      assert(aimSet && target>50);
      float commanded=90.0f-target/STEPS_PER_DEGREE;
      assert(commanded>=MIN_ANGLE && commanded<=MAX_ANGLE);
      if(angle==-3.8f) assert(target==52);
      else assert(target==66); // 67 full steps would overshoot to -30.6 degrees
      position=target; serviceStateMachine();
      assert(state==HOLD_AIM && digitalValues[PUMP_PIN]==LOW);
    }
  }
  puts("PASS: real/practice downward requests, step direction, quantized travel bounds and rejection");
}
