#include <Arduino.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <errno.h>
#include "RoverPins.h"

// Manual, one actuator at a time. No fire detection, homing, or auto firing.
// Wire exactly as the pin map describes; verify motor/driver current ratings first.
enum Actuator { NONE, LEFT_WHEEL, RIGHT_WHEEL, WATER_PUMP, TURRET };
// Explicit declarations avoid Arduino auto-prototypes preceding the enum and
// keep default arguments in one declaration only.
const char *nameOf(Actuator actuator);
void stopOutputs();
void disarm();
void complete(const char *reason);
void serviceActuator();
bool beginTest(Actuator selected);
bool parseNumber(const char *text, int minimum, int maximum, int &value,
                 char separator=0, const char **next=nullptr);
void acceptLine(char *line);
void setup();
void loop();
Actuator armed=NONE, running=NONE;
constexpr int MAX_PWM=80, MAX_STEP_COUNT=50;
constexpr uint32_t MAX_PULSE_MS=1000, STEP_INTERVAL_US=5000, STEP_HIGH_US=5;
uint32_t startedAt=0, durationMs=0, nextStepAt=0, stepHighAt=0;
int remainingSteps=0;
bool stepHigh=false;
char input[80]; size_t inputLength=0; bool dropping=false;

const char *nameOf(Actuator actuator) {
  switch(actuator) {
    case LEFT_WHEEL: return "L";
    case RIGHT_WHEEL: return "R";
    case WATER_PUMP: return "PUMP";
    case TURRET: return "STEPPER";
    default: return "NONE";
  }
}

void stopOutputs() {
  digitalWrite(RoverPins::WHEEL_STBY,LOW);
  digitalWrite(RoverPins::PUMP_STBY,LOW);
  digitalWrite(RoverPins::STEP_ENABLE,HIGH);
  digitalWrite(RoverPins::STEP,LOW);
  analogWrite(RoverPins::LEFT_PWM,0); analogWrite(RoverPins::RIGHT_PWM,0);
  digitalWrite(RoverPins::LEFT_IN1,LOW); digitalWrite(RoverPins::LEFT_IN2,LOW);
  digitalWrite(RoverPins::RIGHT_IN1,LOW); digitalWrite(RoverPins::RIGHT_IN2,LOW);
  stepHigh=false; remainingSteps=0; running=NONE;
}

void disarm() { stopOutputs(); armed=NONE; }

void complete(const char *reason) {
  Actuator completed=running;
  disarm();
  Serial.printf("DONE,%s,%s,DISARMED\n",nameOf(completed),reason);
}

void serviceActuator() {
  if(running==NONE) return;
  if(uint32_t(millis()-startedAt)>=durationMs) {
    complete(running==TURRET?"TIMEOUT":"COAST"); return;
  }
  if(running!=TURRET) return;
  // Bench has no absolute position. Stop on raw limit contact in either direction.
  if(digitalRead(RoverPins::HOME)==LOW) { complete("HOME_LIMIT"); return; }
  uint32_t now=micros();
  if(stepHigh) {
    if(uint32_t(now-stepHighAt)<STEP_HIGH_US) return;
    digitalWrite(RoverPins::STEP,LOW); stepHigh=false;
    if(remainingSteps==0) { complete("STEPS_SENT"); return; }
    // Schedule from the actual falling edge; never catch up with a burst.
    nextStepAt=now+STEP_INTERVAL_US;
  } else if(int32_t(now-nextStepAt)>=0) {
    digitalWrite(RoverPins::STEP,HIGH); stepHigh=true; stepHighAt=now;
    --remainingSteps;
  }
}

bool beginTest(Actuator selected) {
  if(running!=NONE) { Serial.println("ERR,BUSY"); return false; }
  if(armed!=selected) { Serial.println("ERR,ARM_MATCHING_ACTUATOR_FIRST"); return false; }
  stopOutputs(); running=selected; startedAt=millis(); return true;
}

bool parseNumber(const char *text, int minimum, int maximum, int &value, char separator,
                 const char **next) {
  // Reject overflow before conversion to int; a wrapped count must never move hardware.
  if(!*text || (*text!='-' && (*text<'0' || *text>'9'))) return false;
  char *end=nullptr; errno=0;
  long result=strtol(text,&end,10);
  if(errno==ERANGE || result<minimum || result>maximum || *end!=separator) return false;
  value=int(result);
  if(next) *next=end+1;
  return true;
}

void acceptLine(char *line) {
  serviceActuator();
  if(!strcmp(line,"CAPS")) {
    Serial.println("CAPS,ACTUATOR_BENCH_V1,ARM,TEST,PUMP,STEP,STOP,STATUS"); return;
  }
  if(!strcmp(line,"STOP")) { disarm(); Serial.println("DONE,STOP,DISARMED"); return; }
  if(!strcmp(line,"STATUS")) {
    Serial.printf("BENCH,armed=%s,running=%s,steps_remaining=%d\n",
                  nameOf(armed),nameOf(running),remainingSteps); return;
  }
  Actuator selected=NONE;
  if(!strcmp(line,"ARM,L")) selected=LEFT_WHEEL;
  else if(!strcmp(line,"ARM,R")) selected=RIGHT_WHEEL;
  else if(!strcmp(line,"ARM,PUMP")) selected=WATER_PUMP;
  else if(!strcmp(line,"ARM,STEPPER")) selected=TURRET;
  if(selected!=NONE) {
    if(running!=NONE) { Serial.println("ERR,BUSY"); return; }
    disarm(); armed=selected; Serial.printf("DONE,ARM,%s\n",nameOf(armed)); return;
  }
  char wheel=0; int pwm=0, duration=0, count=0;
  const char *durationText=nullptr;
  if(!strncmp(line,"TEST,",5) && strlen(line)>7 && line[6]==',' &&
     ((wheel=line[5])=='L' || wheel=='R') &&
     parseNumber(line+7,-MAX_PWM,MAX_PWM,pwm,',',&durationText) && pwm!=0 &&
     parseNumber(durationText,20,int(MAX_PULSE_MS),duration)) {
    selected=wheel=='L'?LEFT_WHEEL:RIGHT_WHEEL;
    if(!beginTest(selected)) return;
    durationMs=duration;
    int in1=wheel=='L'?RoverPins::LEFT_IN1:RoverPins::RIGHT_IN1;
    int in2=wheel=='L'?RoverPins::LEFT_IN2:RoverPins::RIGHT_IN2;
    int pwmPin=wheel=='L'?RoverPins::LEFT_PWM:RoverPins::RIGHT_PWM;
    int idlePwm=wheel=='L'?RoverPins::RIGHT_PWM:RoverPins::LEFT_PWM;
    digitalWrite(in1,pwm>0?HIGH:LOW); digitalWrite(in2,pwm<0?HIGH:LOW);
    // Both idle direction inputs LOW + PWM HIGH = high-impedance stop.
    analogWrite(idlePwm,255); analogWrite(pwmPin,abs(pwm));
    digitalWrite(RoverPins::WHEEL_STBY,HIGH);
    Serial.printf("TESTING,%c,%d,%d\n",wheel,pwm,duration); return;
  }
  if(!strncmp(line,"PUMP,",5) && parseNumber(line+5,20,int(MAX_PULSE_MS),duration)) {
    if(!beginTest(WATER_PUMP)) return;
    durationMs=duration; digitalWrite(RoverPins::PUMP_STBY,HIGH);
    Serial.printf("TESTING,PUMP,%d\n",duration); return;
  }
  if(!strncmp(line,"STEP,",5) && parseNumber(line+5,-MAX_STEP_COUNT,MAX_STEP_COUNT,count) && count!=0) {
    if(running!=NONE) { Serial.println("ERR,BUSY"); return; }
    if(digitalRead(RoverPins::HOME)==LOW) {
      disarm(); Serial.println("ERR,STEPPER,HOME_LIMIT_PRESSED"); return;
    }
    if(!beginTest(TURRET)) return;
    remainingSteps=abs(count); durationMs=1000;
    digitalWrite(RoverPins::DIR,count>0?HIGH:LOW);
    digitalWrite(RoverPins::STEP_ENABLE,LOW);
    nextStepAt=micros()+2000; // enable wake/settle and direction setup before STEP
    Serial.printf("TESTING,STEPPER,%d_PULSES\n",count); return;
  }
  disarm(); Serial.println("ERR,COMMAND_OR_LIMIT,DISARMED");
}

void setup() {
  Serial.begin(115200);
  // Disable power stages first. External pulls keep these states through reset.
  digitalWrite(RoverPins::WHEEL_STBY,LOW); pinMode(RoverPins::WHEEL_STBY,OUTPUT);
  digitalWrite(RoverPins::PUMP_STBY,LOW); pinMode(RoverPins::PUMP_STBY,OUTPUT);
  digitalWrite(RoverPins::STEP_ENABLE,HIGH); pinMode(RoverPins::STEP_ENABLE,OUTPUT);
  for(int pin:RoverPins::OUTPUTS) {
    if(pin==RoverPins::WHEEL_STBY || pin==RoverPins::PUMP_STBY || pin==RoverPins::STEP_ENABLE) continue;
    digitalWrite(pin,LOW); pinMode(pin,OUTPUT);
  }
  pinMode(RoverPins::HOME,INPUT_PULLUP); pinMode(RoverPins::START,INPUT_PULLUP);
  disarm();
  Serial.println("READY,ACTUATOR_BENCH_V1,DISARMED");
  Serial.println("Manual bench only. Commands: ARM,L/R/PUMP/STEPPER; TEST,L,60,500; PUMP,300; STEP,20; STOP");
}

void loop() {
  serviceActuator();
  for(int n=0;n<128 && Serial.available();++n) {
    char ch=Serial.read();
    if(ch=='\r') continue;
    if(ch=='\n') {
      if(!dropping && inputLength) { input[inputLength]=0; acceptLine(input); }
      dropping=false; inputLength=0;
    } else if(!dropping) {
      if(inputLength<sizeof(input)-1) input[inputLength++]=ch;
      else { dropping=true; disarm(); Serial.println("ERR,LINE_TOO_LONG,DISARMED"); }
    }
  }
  // No delay: service STEP high/low pulse edges promptly.
}
