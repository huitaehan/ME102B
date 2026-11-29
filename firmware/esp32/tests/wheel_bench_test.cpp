#include "Arduino.h"
#include <assert.h>
#include <string.h>
#define WHEEL_LEFT_IN1 13
#define WHEEL_LEFT_IN2 14
#define WHEEL_RIGHT_IN1 18
#define WHEEL_RIGHT_IN2 19
#define WHEEL_LEFT_PWM 23
#define WHEEL_RIGHT_PWM 26
#define WHEEL_STBY 4
#define WHEEL_WIRING_CONFIRMED true
#include "../WheelBench/WheelBench.ino"

static void send(const char *line) {
  char copy[80]; snprintf(copy,sizeof(copy),"%s",line); acceptLine(copy);
}
static void assertCoast() {
  for(int pin:MOTOR_PINS) assert(digitalValues[pin]==LOW);
  assert(pwmValues[WHEEL_LEFT_PWM]==0 && pwmValues[WHEEL_RIGHT_PWM]==0);
  assert(digitalValues[WHEEL_STBY]==LOW);
  assert(!active);
}
int main() {
  setup();
  assert(pinsReady && !armed); assertCoast();
  send("TEST,L,60,500"); assertCoast(); // no motion without ARM
  send("ARM"); send("TEST,L,60,500");
  assert(active && digitalValues[13]==HIGH && digitalValues[14]==LOW);
  assert(pwmValues[23]==60 && digitalValues[4]==HIGH);
  assert(digitalValues[18]==LOW && digitalValues[19]==LOW && pwmValues[26]==255);
  uint32_t started=pulseStartedAt;
  send("TEST,L,60,1000"); assert(pulseStartedAt==started && pulseDurationMs==500);
  mockMillis=started+499; servicePulse(); assert(active);
  mockMillis=started+500; servicePulse(); assertCoast();
  send("TEST,R,-60,500");
  assert(digitalValues[19]==HIGH && digitalValues[18]==LOW && pwmValues[26]==60);
  assert(digitalValues[13]==LOW && digitalValues[14]==LOW && pwmValues[23]==255);
  send("STOP"); assertCoast(); assert(!armed);
  send("ARM"); send("TEST,L,0,500"); assert(digitalValues[WHEEL_STBY]==LOW);
  send("STOP"); assertCoast();
  send("ARM"); send("TEST,L,81,500"); assertCoast(); assert(!armed);
  send("ARM"); send("TEST,R,60,1001"); assertCoast(); assert(!armed);
  send("ARM"); send("TEST,R,60,500junk"); assertCoast(); assert(!armed);
  send("ARM"); mockMillis=UINT32_MAX-100;
  send("TEST,R,60,500"); mockMillis+=500; servicePulse(); assertCoast();
  assert(!outputPinAllowed(34) && !outputPinAllowed(25) && !outputPinAllowed(6));
  puts("PASS: TB6612 standby, direction, PWM, idle coast, arming, limits, timeout, STOP");
}
