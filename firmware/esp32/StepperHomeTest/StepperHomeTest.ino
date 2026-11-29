#include <Arduino.h>
#include <math.h>
#include <stdio.h>
#include <string.h>
#if defined(ARDUINO_ARCH_ESP32)
#include <driver/gpio.h>
#endif

// Dedicated manual test. Select the physical wiring at compile time so EN can
// be driven HIGH immediately at boot. An external EN pull-up is still required
// during reset/unpowered ESP32. This test never intentionally holds when idle.
constexpr bool USE_EARLIER_PIN_MAP=false; // false = pasted STEP27/DIR33/EN32/LIMIT22
// Match MODE wiring and gearing before ARM. Full-step is the pasted example.
constexpr int MOTOR_STEPS_PER_REV=200, MICROSTEPS=1;
constexpr float GEAR_RATIO=1.0f, HOME_ELEVATION_DEG=90, MOVE_AWAY_DEG=30;
constexpr bool HOME_DIR_HIGH=true; // reverse if the first approach goes away from home
constexpr float STEPS_PER_DEG=MOTOR_STEPS_PER_REV*MICROSTEPS*GEAR_RATIO/360.0f;
constexpr uint32_t DEBOUNCE_MS=25, PHASE_TIMEOUT_MS=30000, HIGH_US=5;
enum Phase { IDLE, RELEASE_INITIAL, SEEK_HOME, BACK_OFF, LATCH_HOME, MOVE_AWAY, COMPLETE, FAILED };
struct PinMap { int step, dir, enable, home, wheelStandby, pumpStandby; };

// Explicit declarations keep Arduino-generated prototypes from preceding types.
bool moving();
void disableOutputs();
void configureDisabled();
void fail(const char *reason);
void sampleSwitch();
void startPhase(Phase next);
void serviceTest();
void acceptLine(char *line);
void setup();
void loop();

PinMap pins=USE_EARLIER_PIN_MAP?PinMap{25,27,22,33,4,13}:PinMap{27,33,32,22,25,13};
Phase phase=IDLE;
bool selected=true, configured=false, armed=false, homed=false;
bool switchRaw=false, switchStable=false, pulseHigh=false, sawRelease=false;
uint32_t switchChanged=0, phaseStarted=0, nextStep=0, pulseStarted=0;
long phaseSteps=0, phaseLimit=0, moveSteps=0;
uint32_t intervalUs=0;
char input[64]; size_t inputLength=0;

bool moving() { return phase>=RELEASE_INITIAL && phase<=MOVE_AWAY; }

void disableOutputs() {
  if(configured) {
    digitalWrite(pins.enable,HIGH); digitalWrite(pins.step,LOW);
    digitalWrite(pins.wheelStandby,LOW); digitalWrite(pins.pumpStandby,LOW);
  }
  pulseHigh=false; armed=false; homed=false;
}

void configureDisabled() {
  // GPIO32 is EN for the current pasted wiring, not STEP/DIR or SLEEP.
  // Pull HIGH before/after OUTPUT configuration; the external 10k pull-up
  // prevents an enabled interval before firmware takes control of the pin.
  pinMode(pins.enable,INPUT_PULLUP);
  digitalWrite(pins.enable,HIGH); pinMode(pins.enable,OUTPUT); digitalWrite(pins.enable,HIGH);
  digitalWrite(pins.wheelStandby,LOW); pinMode(pins.wheelStandby,OUTPUT);
  digitalWrite(pins.pumpStandby,LOW); pinMode(pins.pumpStandby,OUTPUT);
  digitalWrite(pins.step,LOW); pinMode(pins.step,OUTPUT);
  digitalWrite(pins.dir,LOW); pinMode(pins.dir,OUTPUT);
  pinMode(pins.home,INPUT_PULLUP); configured=true;
  disableOutputs();
}

void fail(const char *reason) {
  disableOutputs(); phase=FAILED;
  Serial.printf("STOPPED,%s; fix the cause then ARM again\n",reason);
}

void sampleSwitch() {
  if(!configured) return;
  bool pressed=digitalRead(pins.home)==LOW;
  if(pressed!=switchRaw) { switchRaw=pressed; switchChanged=millis(); }
  if(millis()-switchChanged>=DEBOUNCE_MS && switchStable!=switchRaw) {
    switchStable=switchRaw;
    Serial.println(switchStable?"SWITCH,PRESSED":"SWITCH,RELEASED");
  }
}

void startPhase(Phase next) {
  phase=next; phaseStarted=millis(); phaseSteps=0; pulseHigh=false;
  digitalWrite(pins.step,LOW);
  bool towardHome=next==SEEK_HOME || next==LATCH_HOME;
  digitalWrite(pins.dir,towardHome==HOME_DIR_HIGH?HIGH:LOW);
  digitalWrite(pins.enable,LOW);
  float degreesPerSecond=next==LATCH_HOME?2.0f:5.0f;
  intervalUs=uint32_t(1000000.0f/(STEPS_PER_DEG*degreesPerSecond));
  if(intervalUs<100) intervalUs=100;
  nextStep=micros()+2000; // direction setup and driver wake before first pulse
  phaseLimit=lroundf((next==MOVE_AWAY?MOVE_AWAY_DEG:
                      next==SEEK_HOME?100.0f:next==LATCH_HOME?12.0f:8.0f)*STEPS_PER_DEG);
  if(phaseLimit<1) phaseLimit=1;
  Serial.printf("PHASE,%d,%s,MAX_%ld_PULSES\n",int(next),towardHome?"TOWARD_HOME":"AWAY_FROM_HOME",phaseLimit);
}

void serviceTest() {
  sampleSwitch();
  if(!moving()) {
    if(configured) digitalWrite(pins.enable,HIGH); // idle, armed, complete and failed
    return;
  }
  if(millis()-phaseStarted>=PHASE_TIMEOUT_MS) { fail("PHASE_TIMEOUT"); return; }
  uint32_t now=micros();
  if(pulseHigh) {
    if(now-pulseStarted<HIGH_US) return;
    digitalWrite(pins.step,LOW); pulseHigh=false; nextStep=now+intervalUs;
  }
  if(phase==RELEASE_INITIAL && !switchRaw && !switchStable) { startPhase(SEEK_HOME); return; }
  if(phase==SEEK_HOME && switchRaw && switchStable) { startPhase(BACK_OFF); return; }
  if(phase==BACK_OFF && !switchRaw && !switchStable && phaseSteps>=lroundf(2*STEPS_PER_DEG)) {
    startPhase(LATCH_HOME); return;
  }
  if(phase==LATCH_HOME && switchRaw && switchStable) {
    homed=true; moveSteps=lroundf(MOVE_AWAY_DEG*STEPS_PER_DEG);
    Serial.printf("HOMED,%.2f_DEG_REFERENCE\n",HOME_ELEVATION_DEG);
    sawRelease=false; startPhase(MOVE_AWAY); return;
  }
  if(phase==MOVE_AWAY) {
    if(!switchRaw && !switchStable) sawRelease=true;
    if(sawRelease && switchRaw) { fail("UNEXPECTED_SWITCH_CONTACT"); return; }
    if(!sawRelease && phaseSteps>lroundf(8*STEPS_PER_DEG)) { fail("SWITCH_DID_NOT_RELEASE"); return; }
    if(phaseSteps>=moveSteps) {
      phase=COMPLETE;
      float moved=phaseSteps/STEPS_PER_DEG;
      disableOutputs(); // release holding current; open-loop reference is now invalid
      Serial.printf("DONE,HOME_THEN_30,REQUESTED_%.3f_DEG,COMMANDED_%.3f_DEG,%ld_PULSES,ELEVATION_BEFORE_RELEASE_%.3f_DEG,DRIVER_DISABLED,HOME_REFERENCE_INVALID\n",
                    MOVE_AWAY_DEG,moved,phaseSteps,HOME_ELEVATION_DEG-moved);
      return;
    }
  } else if(phaseSteps>=phaseLimit) { fail("TRAVEL_LIMIT_OR_STUCK_SWITCH"); return; }
  // Pause immediately on raw contact while approaching; wait for stable contact
  // without issuing more steps into the switch during debounce.
  if((phase==SEEK_HOME || phase==LATCH_HOME) && switchRaw) return;
  if(int32_t(now-nextStep)<0) return;
  digitalWrite(pins.step,HIGH); pulseHigh=true; pulseStarted=now; ++phaseSteps;
}

void acceptLine(char *line) {
  if(!strcmp(line,"STOP") || !strcmp(line,"0")) {
    disableOutputs(); phase=IDLE; Serial.println("STOPPED,DISABLED,HOME_REFERENCE_INVALID"); return;
  }
  if(!strcmp(line,"STATUS")) {
    Serial.printf("STATUS,PHASE_%d,ARMED_%d,HOMED_%d,SWITCH_%s,PULSES_%ld\n",
                  int(phase),int(armed),int(homed),switchRaw?"PRESSED":"RELEASED",phaseSteps); return;
  }
  if(moving()) { fail("COMMAND_DURING_MOTION"); return; }
  if(!strncmp(line,"PINS,",5)) {
    PinMap proposed;
    if(!strcmp(line,"PINS,PASTED")) proposed={27,33,32,22,25,13};
    else if(!strcmp(line,"PINS,EARLIER")) proposed={25,27,22,33,4,13};
    else { Serial.println("ERR,USE_PINS_PASTED_OR_EARLIER"); return; }
    if(configured && (proposed.step!=pins.step || proposed.dir!=pins.dir ||
        proposed.enable!=pins.enable || proposed.home!=pins.home ||
        proposed.wheelStandby!=pins.wheelStandby || proposed.pumpStandby!=pins.pumpStandby)) {
      Serial.println("ERR,CHANGE_USE_EARLIER_PIN_MAP_AND_REUPLOAD; startup must match the physical wiring"); return;
    }
#if defined(ARDUINO_ARCH_ESP32)
    if(!GPIO_IS_VALID_GPIO(proposed.home) || !GPIO_IS_VALID_OUTPUT_GPIO(proposed.step) ||
       !GPIO_IS_VALID_OUTPUT_GPIO(proposed.dir) || !GPIO_IS_VALID_OUTPUT_GPIO(proposed.enable)) {
      Serial.println("ERR,PIN_NOT_SUPPORTED_BY_SELECTED_ESP32_TARGET"); return;
    }
#endif
    pins=proposed; selected=true;
    Serial.printf("PINS,STEP_%d,DIR_%d,EN_%d,HOME_%d,WHEEL_STBY_%d,PUMP_STBY_%d\n",
                  pins.step,pins.dir,pins.enable,pins.home,pins.wheelStandby,pins.pumpStandby);
    return;
  }
  if(!strcmp(line,"ARM")) {
    if(!selected) { Serial.println("ERR,SELECT_MATCHING_PIN_PROFILE_FIRST"); return; }
    configureDisabled();
    switchRaw=digitalRead(pins.home)==LOW; switchStable=switchRaw; switchChanged=millis();
    phase=IDLE; homed=false; armed=true;
    Serial.printf("ARMED,MICROSTEPS_%d,GEARING_%.3f,SWITCH_%s\n",MICROSTEPS,GEAR_RATIO,switchRaw?"PRESSED":"RELEASED");
    return;
  }
  if(!strcmp(line,"HOME30")) {
    if(!armed || !configured) { Serial.println("ERR,ARM_FIRST"); return; }
    homed=false; startPhase(switchRaw?RELEASE_INITIAL:SEEK_HOME); return;
  }
  fail("UNKNOWN_COMMAND");
}

void setup() {
  configureDisabled(); // before serial: no wait-for-monitor window with EN floating
  switchRaw=switchStable=digitalRead(pins.home)==LOW; switchChanged=millis();
  Serial.begin(115200);
  Serial.println("STEPPER HOME + 30 DEG TEST V2; DRIVER DISABLED AT BOOT AND WHILE IDLE");
  Serial.printf("BOOT_PINS,STEP_%d,DIR_%d,EN_%d_HIGH_DISABLED,LIMIT_%d\n",pins.step,pins.dir,pins.enable,pins.home);
  Serial.println("Pin map is fixed by USE_EARLIER_PIN_MAP; PINS command confirms matching wiring only.");
  Serial.println("SCL HOME control is a request button, not the reference switch; unused in this serial test.");
  Serial.println("Then ARM; manually check switch with STATUS; HOME30; STOP/0 disables. No automatic start.");
}

void loop() {
  serviceTest();
  for(int n=0;n<128 && Serial.available();++n) {
    char ch=Serial.read();
    if(ch=='!') { fail("EMERGENCY_SERIAL_STOP"); inputLength=0; continue; }
    if(ch=='\r') continue;
    if(ch=='\n') {
      if(inputLength) { input[inputLength]=0; acceptLine(input); }
      inputLength=0;
    } else if(inputLength<sizeof(input)-1) input[inputLength++]=ch;
    else { inputLength=0; fail("LINE_TOO_LONG"); }
  }
}
