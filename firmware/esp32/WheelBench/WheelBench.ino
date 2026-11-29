#include <Arduino.h>
// Older configurable wheel-only test. Use ActuatorBench for the assigned
// Feather V2 pin map plus wheel/pump/stepper tests; see ../README.md.
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#if defined(ARDUINO_ARCH_ESP32)
#include <driver/gpio.h>
#endif

// One TB6612FNG: channel A = left wheel, channel B = right wheel.
// Set only after actual wiring, board pins and motor supply are confirmed.
// Defaults intentionally configure no output pins. These macros can also be
// supplied by the host test harness; there is no automatic physical-motion mode.
#ifndef WHEEL_LEFT_IN1
#define WHEEL_LEFT_IN1 -1
#endif
#ifndef WHEEL_LEFT_IN2
#define WHEEL_LEFT_IN2 -1
#endif
#ifndef WHEEL_RIGHT_IN1
#define WHEEL_RIGHT_IN1 -1
#endif
#ifndef WHEEL_RIGHT_IN2
#define WHEEL_RIGHT_IN2 -1
#endif
#ifndef WHEEL_LEFT_PWM
#define WHEEL_LEFT_PWM -1
#endif
#ifndef WHEEL_RIGHT_PWM
#define WHEEL_RIGHT_PWM -1
#endif
#ifndef WHEEL_STBY
#define WHEEL_STBY -1
#endif
#ifndef WHEEL_WIRING_CONFIRMED
#define WHEEL_WIRING_CONFIRMED false
#endif

constexpr int MOTOR_PINS[]={WHEEL_LEFT_IN1,WHEEL_LEFT_IN2,WHEEL_RIGHT_IN1,WHEEL_RIGHT_IN2};
constexpr int CONTROL_PINS[]={WHEEL_LEFT_IN1,WHEEL_LEFT_IN2,WHEEL_LEFT_PWM,
                              WHEEL_RIGHT_IN1,WHEEL_RIGHT_IN2,WHEEL_RIGHT_PWM,WHEEL_STBY};
constexpr int MAX_TEST_PWM=80; // 8-bit analogWrite: 80/255, not calibrated motor speed.
constexpr uint32_t MAX_TEST_MS=1000;
bool pinsReady=false, armed=false, active=false;
char activeWheel='-';
uint32_t pulseStartedAt=0, pulseDurationMs=0;
char input[80]; size_t inputLength=0; bool dropping=false;

bool outputPinAllowed(int pin) {
  // Conservative classic-ESP32 restrictions plus this rover's existing pins.
  if(pin<0 || pin>33 || (pin>=6 && pin<=11)) return false;
  const int excluded[]={0,1,2,3,5,12,15,21,33,25,27,22,32};
  for(int reserved:excluded) if(pin==reserved) return false;
#if defined(ARDUINO_ARCH_ESP32)
  if(!GPIO_IS_VALID_OUTPUT_GPIO(pin)) return false;
#endif
  return true;
}

bool validMotorPins() {
  for(int i=0;i<7;++i) {
    if(!outputPinAllowed(CONTROL_PINS[i])) return false;
    for(int j=0;j<i;++j) if(CONTROL_PINS[i]==CONTROL_PINS[j]) return false;
  }
  return true;
}

void coastAll() {
  if(pinsReady) {
    // PWM low alone short-brakes on TB6612FNG. STBY low makes both outputs
    // high impedance, so pulse completion and STOP really coast both motors.
    digitalWrite(WHEEL_STBY,LOW);
    analogWrite(WHEEL_LEFT_PWM,0); analogWrite(WHEEL_RIGHT_PWM,0);
    for(int pin:MOTOR_PINS) digitalWrite(pin,LOW);
  }
  active=false; activeWheel='-';
}

void disarm() { coastAll(); armed=false; }

void servicePulse() {
  if(active && uint32_t(millis()-pulseStartedAt)>=pulseDurationMs) {
    coastAll(); Serial.println("DONE,TEST,COAST");
  }
}

void acceptLine(char *line) {
  servicePulse();
  if(!strcmp(line,"CAPS")) { Serial.println("CAPS,WHEEL_BENCH_V1,TB6612FNG_V1,ARM,TEST,STOP,STATUS"); return; }
  if(!strcmp(line,"STOP")) { disarm(); Serial.println("DONE,STOP,DISARMED"); return; }
  if(!strcmp(line,"STATUS")) {
    Serial.printf("WHEEL_STATUS,configured=%d,armed=%d,active=%d,wheel=%c\n",
                  int(pinsReady),int(armed),int(active),activeWheel);
    return;
  }
  if(!strcmp(line,"ARM")) {
    if(!pinsReady) { Serial.println("ERR,ARM,CONFIGURE_AND_CONFIRM_WIRING"); return; }
    if(active) { Serial.println("ERR,ARM,BUSY"); return; }
    armed=true; Serial.println("DONE,ARM"); return;
  }
  char wheel=0; int pwm=0, duration=0, used=0;
  if(sscanf(line,"TEST,%c,%d,%d%n",&wheel,&pwm,&duration,&used)==3 && !line[used] &&
     (wheel=='L' || wheel=='R') && pwm>=-MAX_TEST_PWM && pwm<=MAX_TEST_PWM &&
     duration>=20 && duration<=int(MAX_TEST_MS)) {
    if(!armed || !pinsReady) { Serial.println("ERR,TEST,NOT_ARMED"); return; }
    if(active) { Serial.println("ERR,TEST,BUSY"); return; } // Never extend a running pulse.
    coastAll();
    int offset=wheel=='L'?0:2;
    // IN1/IN2 set direction; dedicated PWMA/PWMB sets duty cycle.
    // Keep the unused channel IN1=IN2=LOW with PWM HIGH: high-impedance STOP.
    // PWM LOW instead selects short brake while STBY is HIGH.
    if(pwm!=0) {
      digitalWrite(MOTOR_PINS[offset],pwm>0?HIGH:LOW);
      digitalWrite(MOTOR_PINS[offset+1],pwm<0?HIGH:LOW);
      int selectedPwm=wheel=='L'?WHEEL_LEFT_PWM:WHEEL_RIGHT_PWM;
      int idlePwm=wheel=='L'?WHEEL_RIGHT_PWM:WHEEL_LEFT_PWM;
      analogWrite(idlePwm,255);
      analogWrite(selectedPwm,abs(pwm));
      digitalWrite(WHEEL_STBY,HIGH);
    }
    pulseStartedAt=millis(); pulseDurationMs=duration;
    active=true; activeWheel=wheel;
    Serial.printf("TESTING,%c,%d,%d\n",wheel,pwm,duration);
    return;
  }
  disarm(); Serial.println("ERR,COMMAND_OR_LIMIT,DISARMED");
}

void setup() {
  Serial.begin(115200);
  pinsReady=WHEEL_WIRING_CONFIRMED && validMotorPins();
  if(pinsReady) {
    // Enter standby before configuring direction or PWM outputs.
    digitalWrite(WHEEL_STBY,LOW); pinMode(WHEEL_STBY,OUTPUT);
    for(int pin:CONTROL_PINS) {
      if(pin==WHEEL_STBY) continue;
      digitalWrite(pin,LOW); pinMode(pin,OUTPUT);
    }
    coastAll();
  }
  Serial.println("TB6612FNG WHEEL BENCH: no vision, turret, pump or encoder control");
  Serial.println(pinsReady?"READY,DISARMED":"DISABLED,CONFIGURE_AND_CONFIRM_WIRING");
  Serial.println("Commands: ARM; TEST,L,60,500; TEST,R,-60,500; STOP; STATUS");
}

void loop() {
  servicePulse();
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
  delay(1);
}
