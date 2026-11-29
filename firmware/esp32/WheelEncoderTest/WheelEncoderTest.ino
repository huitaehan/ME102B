#include <Arduino.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <errno.h>
#if defined(ARDUINO_ARCH_ESP32)
#if !defined(ARDUINO_ADAFRUIT_FEATHER_ESP32_V2)
#error Select Adafruit ESP32 Feather V2: pasted GPIO7/8 wiring is package-specific.
#endif
#include <soc/soc.h>
#include <soc/gpio_reg.h>
#endif
#ifndef IRAM_ATTR
#define IRAM_ATTR
#endif
#ifndef DRAM_ATTR
#define DRAM_ATTR
#endif

// CURRENT PASTED WIRING, not the older RoverPins map. No automatic start.
constexpr int L1=19,L2=21,LPWM=7,R1=8,R2=4,RPWM=26,STBY=25;
constexpr int PUMP=13,STEPPER_EN=32,LA=34,LB=39,RA=36,RB=37;
static_assert(LA>=32 && LB>=32 && RA>=32 && RB>=32 &&
              LA<=39 && LB<=39 && RA<=39 && RB<=39, "Atomic encoder sampling requires GPIO32..39");
constexpr int START_PWM=30,MAX_PWM=60,END_PWM=35;
constexpr uint32_t RUN_TIMEOUT_MS=25000,NO_PROGRESS_MS=1000,JOG_MS=800;
DRAM_ATTR const int8_t transitions[16]={0,1,-1,0,-1,0,0,1,1,0,0,-1,0,-1,1,0};
volatile int32_t counts[2]={0,0};
volatile uint32_t badEdges[2]={0,0};
volatile uint8_t previous[2]={0,0};
#if defined(ARDUINO_ARCH_ESP32)
portMUX_TYPE encoderMux=portMUX_INITIALIZER_UNLOCKED;
#endif
bool encodersReady=false,active=false,jog=false,settling=false;
bool motorOnlyArmed=false,motorPulse=false;
bool watching=false;
uint32_t watchStarted=0,watchLastPrint=0;
uint8_t watchPrevious[2]={0,0},watchMask[2]={0,0};
uint32_t watchAEdges[2]={0,0},watchBEdges[2]={0,0};
int32_t watchInitial[2]={0,0};
uint32_t motorPulseMs=0;
int armed=-1,selected=-1,calibrating=-1,direction=1,duty=0;
int fixedRunPwm=0; // optional fixed-duty comparison; zero retains original ramp
// Owner specification: 11 full cycles/channel/motor rev, 40:1 gearbox.
// If '11 pulses' is already an edge count, this assumption must be corrected.
constexpr long ENCODER_PPR=11, GEAR_RATIO=40, DECODE_MULTIPLIER=4;
constexpr long EXPECTED_COUNTS_PER_WHEEL_REV=ENCODER_PPR*GEAR_RATIO*DECODE_MULTIPLIER;
// Left: owner's repeated hand measurements 2515/2522, rounded to 2520.
// Right remains unknown until measured; do not copy an unverified left value.
long countsPerRev[2]={2520,0};
int32_t initialCount=0;
uint32_t started=0,lastProgressAt=0,lastPrint=0;
uint32_t coastStarted=0;
int64_t bestProgress=0;
char input[80]; size_t inputLength=0; bool dropping=false;

// Explicit declarations for Arduino's sketch preprocessor.
void IRAM_ATTR leftISR();
void IRAM_ATTR rightISR();
uint8_t IRAM_ATTR readAB(int a,int b);
void coast();
void finish(const char *reason);
void serviceRun();
void driveSelected(int pwm);
void serviceWatch();
void reportWatch(bool complete);
void acceptLine(char *line);
void setup();
void loop();

uint8_t IRAM_ATTR readAB(int a,int b) {
#if defined(ARDUINO_ARCH_ESP32)
  // All four encoder pins are in the GPIO32..39 input bank. Snapshot the bank
  // ONCE rather than mixing two digitalRead samples taken at different times.
  uint32_t levels=REG_READ(GPIO_IN1_REG);
  return uint8_t((((levels>>(a-32))&1)<<1)|((levels>>(b-32))&1));
#else
  return (digitalRead(a)==HIGH?2:0)|(digitalRead(b)==HIGH?1:0);
#endif
}

void IRAM_ATTR updateEncoder(int wheel,int a,int b) {
#if defined(ARDUINO_ARCH_ESP32)
  portENTER_CRITICAL_ISR(&encoderMux);
#endif
  uint8_t state=readAB(a,b);
  uint8_t old=previous[wheel];
  counts[wheel]+=transitions[(old<<2)|state];
  if((old^state)==3) ++badEdges[wheel]; // skipped/invalid A/B transition
  previous[wheel]=state;
#if defined(ARDUINO_ARCH_ESP32)
  portEXIT_CRITICAL_ISR(&encoderMux);
#endif
}
void IRAM_ATTR leftISR() { updateEncoder(0,LA,LB); }
void IRAM_ATTR rightISR() { updateEncoder(1,RA,RB); }

void readCounts(int32_t &left,int32_t &right,uint32_t &badLeft,uint32_t &badRight) {
#if defined(ARDUINO_ARCH_ESP32)
  portENTER_CRITICAL(&encoderMux);
#endif
  left=counts[0]; right=counts[1]; badLeft=badEdges[0]; badRight=badEdges[1];
#if defined(ARDUINO_ARCH_ESP32)
  portEXIT_CRITICAL(&encoderMux);
#endif
}

void resetCounts() {
#if defined(ARDUINO_ARCH_ESP32)
  portENTER_CRITICAL(&encoderMux);
#endif
  counts[0]=counts[1]=0; badEdges[0]=badEdges[1]=0;
  previous[0]=readAB(LA,LB); previous[1]=readAB(RA,RB);
#if defined(ARDUINO_ARCH_ESP32)
  portEXIT_CRITICAL(&encoderMux);
#endif
}

void coast() {
  digitalWrite(STBY,LOW);
  analogWrite(LPWM,0); analogWrite(RPWM,0);
  digitalWrite(L1,LOW); digitalWrite(L2,LOW); digitalWrite(R1,LOW); digitalWrite(R2,LOW);
  digitalWrite(PUMP,LOW); digitalWrite(STEPPER_EN,HIGH);
  duty=0; active=false; armed=-1; motorOnlyArmed=false; watching=false;
}

void reportWatch(bool complete) {
  int32_t l,r; uint32_t bl,br; readCounts(l,r,bl,br);
  Serial.printf("%s,L_A_%lu,L_B_%lu,L_STATES_0x%X,L_ISR_DELTA_%ld,R_A_%lu,R_B_%lu,R_STATES_0x%X,R_ISR_DELTA_%ld,MOTORS_OFF\n",
    complete?"WATCH_END":"WATCH",(unsigned long)watchAEdges[0],(unsigned long)watchBEdges[0],watchMask[0],
    (long)(l-watchInitial[0]),(unsigned long)watchAEdges[1],(unsigned long)watchBEdges[1],watchMask[1],
    (long)(r-watchInitial[1]));
}

void serviceWatch() {
  if(!watching) return;
  // Separate digitalRead polling deliberately independent of register/ISR path.
  // Edge totals are diagnostic only: polling/printing can miss transitions.
  for(int wheel=0;wheel<2;++wheel) {
    uint8_t state=(digitalRead(wheel==0?LA:RA)==HIGH?2:0)|(digitalRead(wheel==0?LB:RB)==HIGH?1:0);
    uint8_t changed=state^watchPrevious[wheel];
    if(changed&2) ++watchAEdges[wheel];
    if(changed&1) ++watchBEdges[wheel];
    watchMask[wheel]|=uint8_t(1<<state); watchPrevious[wheel]=state;
  }
  if(millis()-watchStarted>=10000) { watching=false; reportWatch(true); return; }
  if(millis()-watchLastPrint>=1000) { watchLastPrint=millis(); reportWatch(false); }
}

void driveSelected(int pwm) {
  digitalWrite(selected==0?L1:R1,direction>0?HIGH:LOW);
  digitalWrite(selected==0?L2:R2,direction<0?HIGH:LOW);
  analogWrite(selected==0?RPWM:LPWM,255); // idle channel high impedance
  analogWrite(selected==0?LPWM:RPWM,pwm); duty=pwm;
  digitalWrite(STBY,HIGH);
}

void finish(const char *reason) {
  coast();
  settling=true; coastStarted=millis();
  int32_t l,r; uint32_t bl,br; readCounts(l,r,bl,br);
  int64_t delta=int64_t(selected==0?l:r)-initialCount;
  Serial.printf("DONE,%s,%s,DELTA_%lld_COUNTS,CPR_%ld,BAD_%lu,DISARMED\n",selected==0?"L":"R",reason,
                (long long)delta,countsPerRev[selected],(unsigned long)(selected==0?bl:br));
}

void serviceRun() {
  if(settling && millis()-coastStarted>=500) {
    settling=false;
    int32_t l,r; uint32_t bl,br; readCounts(l,r,bl,br);
    int64_t delta=int64_t(selected==0?l:r)-initialCount;
    if(motorPulse) {
      Serial.printf("SETTLED,%s,MOTOR_ONLY,RAW_%lld_COUNTS,BAD_%lu,POSITION_UNVERIFIED\n",
                    selected==0?"L":"R",(long long)delta,(unsigned long)(selected==0?bl:br));
    } else if((selected==0?bl:br)!=0) {
      Serial.printf("SETTLED,%s,NET_%lld_COUNTS,CPR_%ld,ENCODER_INVALID_NO_VALID_ANGLE_ESTIMATE\n",
                    selected==0?"L":"R",(long long)delta,countsPerRev[selected]);
    } else if(!jog && countsPerRev[selected]>0) {
      double angle=double(delta<0?-delta:delta)*360.0/countsPerRev[selected];
      Serial.printf("SETTLED,%s,NET_%lld_COUNTS,CPR_%ld,ESTIMATED_%.2f_DEG,ERROR_%.2f_DEG\n",
                    selected==0?"L":"R",(long long)delta,countsPerRev[selected],angle,angle-360);
    } else Serial.printf("SETTLED,%s,NET_%lld_COUNTS\n",selected==0?"L":"R",(long long)delta);
  }
  if(!active) return;
  uint32_t elapsed=millis()-started;
  if(motorPulse) {
    // Explicit independent motor diagnostic: bounded by time, never by a possibly
    // corrupt encoder. Normal JOG/REV checks below remain unchanged.
    if(elapsed>=motorPulseMs) finish("MOTOR_ONLY_PULSE_COMPLETE");
    return;
  }
  int32_t l,r; uint32_t bl,br; readCounts(l,r,bl,br);
  int64_t delta=int64_t(selected==0?l:r)-initialCount;
  int64_t progress=delta<0?-delta:delta;
  if((selected==0?bl:br)!=0) { finish("INVALID_AB_TRANSITION_CHECK_WIRING"); return; }
  if(!jog && progress>=countsPerRev[selected]) { finish("ONE_REV_TARGET_REACHED_COAST"); return; }
  if(elapsed>=(jog?JOG_MS:RUN_TIMEOUT_MS)) { finish(jog?"JOG_COMPLETE":"TIMEOUT"); return; }
  // Require cumulative net progress, not merely chatter between two edge states.
  if(progress>=bestProgress+2) { bestProgress=progress; lastProgressAt=millis(); }
  if(millis()-lastProgressAt>=NO_PROGRESS_MS) { finish("NO_ENCODER_PROGRESS_OR_STALL"); return; }
  int requested=fixedRunPwm;
  if(requested==0) {
    requested=START_PWM+int(elapsed/100)*5;
    if(requested>MAX_PWM) requested=MAX_PWM;
    if(!jog && countsPerRev[selected]-progress<=countsPerRev[selected]/8 && requested>END_PWM)
      requested=END_PWM;
  }
  duty=requested;
  analogWrite(selected==0?LPWM:RPWM,duty);
  if(millis()-lastPrint>=200) {
    lastPrint=millis();
    Serial.printf("RUN,%s,PWM_%d,COUNTS_%lld,TARGET_%ld\n",selected==0?"L":"R",duty,
                  (long long)delta,jog?0:countsPerRev[selected]);
  }
}

void acceptLine(char *line) {
  if(!strcmp(line,"STOP") || !strcmp(line,"0")) {
    coast(); calibrating=-1; settling=false; motorPulse=false; Serial.println("STOPPED,ALL_DISABLED"); return;
  }
  if(!strcmp(line,"READ")) {
    int32_t l,r; uint32_t bl,br; readCounts(l,r,bl,br);
    Serial.printf("ENC,L_%ld,R_%ld,BAD_L_%lu,BAD_R_%lu,AB_L_%d%d,AB_R_%d%d\n",
      (long)l,(long)r,(unsigned long)bl,(unsigned long)br,digitalRead(LA),digitalRead(LB),digitalRead(RA),digitalRead(RB));
    Serial.printf("CONFIG,CPR_L_%ld,CPR_R_%ld,RIGHT_ZERO_MEANS_UNCALIBRATED\n",countsPerRev[0],countsPerRev[1]); return;
  }
  if(watching) { Serial.println("WATCH_ACTIVE,MOTORS_OFF; wait ten seconds or STOP"); return; }
  if(active) { finish("COMMAND_DURING_MOTION"); return; }
  if(settling) { Serial.println("WAIT_FOR_SETTLED_REPORT_BEFORE_NEXT_COMMAND"); return; }
  if(!strcmp(line,"WATCH,R") || !strcmp(line,"WATCH,L")) {
    coast(); calibrating=-1;
    if(!encodersReady) { Serial.println("ERR,SEND_ENCODERS_FIRST"); return; }
    uint32_t bl,br; readCounts(watchInitial[0],watchInitial[1],bl,br);
    for(int wheel=0;wheel<2;++wheel) {
      watchPrevious[wheel]=(digitalRead(wheel==0?LA:RA)==HIGH?2:0)|(digitalRead(wheel==0?LB:RB)==HIGH?1:0);
      watchMask[wheel]=uint8_t(1<<watchPrevious[wheel]); watchAEdges[wheel]=watchBEdges[wheel]=0;
    }
    watchStarted=watchLastPrint=millis(); watching=true;
    Serial.printf("WATCH_STARTED,TURN_%c_WHEEL_SLOWLY_BY_HAND_FOR_TEN_SECONDS,MOTORS_OFF\n",line[6]); return;
  }
  if(!strcmp(line,"ARM_MOTOR,L") || !strcmp(line,"ARM_MOTOR,R")) {
    coast(); calibrating=-1;
    armed=line[10]=='L'?0:1; motorOnlyArmed=true;
    Serial.printf("ARMED_MOTOR_ONLY,%s; requires MOTOR command; max 60/255 PWM and 200 ms\n",armed==0?"L":"R"); return;
  }
  if(!strncmp(line,"MOTOR,",6)) {
    // Strict parsing avoids integer overflow or accidental extra fields.
    char wheel=line[6];
    bool valid=strlen(line)>8 && (wheel=='L' || wheel=='R') && line[7]==',';
    char *end=nullptr; long pwm=0, duration=0;
    if(valid) {
      const char *start=line+8; errno=0; pwm=strtol(start,&end,10);
      valid=end!=start && errno==0 && *end==',' && pwm!=0 && pwm>=-MAX_PWM && pwm<=MAX_PWM;
      if(valid) {
        start=end+1; errno=0; duration=strtol(start,&end,10);
        valid=end!=start && errno==0 && *end==0 && duration>=20 && duration<=200;
      }
    }
    int wheelIndex=wheel=='L'?0:1;
    if(!valid || !motorOnlyArmed || armed!=wheelIndex) {
      coast(); Serial.println("ERR,MOTOR_ONLY_REQUIRES_MATCHING_ARM_PWM_1_TO_60_DURATION_20_TO_200"); return;
    }
    int32_t l,r; uint32_t bl,br; readCounts(l,r,bl,br);
    coast(); selected=wheelIndex; initialCount=selected==0?l:r;
    direction=pwm>0?1:-1; motorPulseMs=uint32_t(duration);
    motorPulse=true; active=true; started=millis();
    driveSelected(int(pwm>0?pwm:-pwm));
    Serial.printf("MOTOR_ONLY,%c,PWM_%ld,%ld_MS; no encoder position control\n",wheel,pwm,duration); return;
  }
  if(!strcmp(line,"ENCODERS")) {
    if(encodersReady) { Serial.println("ENCODERS_ALREADY_ENABLED"); return; }
    pinMode(LA,INPUT); pinMode(LB,INPUT); pinMode(RA,INPUT); pinMode(RB,INPUT);
    resetCounts();
#if defined(ARDUINO_ARCH_ESP32)
    attachInterrupt(digitalPinToInterrupt(LA),leftISR,CHANGE);
    attachInterrupt(digitalPinToInterrupt(LB),leftISR,CHANGE);
    attachInterrupt(digitalPinToInterrupt(RA),rightISR,CHANGE);
    attachInterrupt(digitalPinToInterrupt(RB),rightISR,CHANGE);
#endif
    encodersReady=true; Serial.println("ENCODERS_ENABLED,X4_AB_EDGES; motor outputs remain off"); return;
  }
  if(!strcmp(line,"ZERO")) { coast(); calibrating=-1; resetCounts(); Serial.println("ENCODERS_ZEROED"); return; }
  if(!strcmp(line,"CAL,L") || !strcmp(line,"CAL,R")) {
    coast();
    if(!encodersReady) { Serial.println("ERR,SEND_ENCODERS_FIRST"); return; }
    calibrating=line[4]=='L'?0:1; resetCounts();
    Serial.printf("CAL,%s,MOTOR_OFF; mark tyre, rotate EXACTLY ONE WHEEL REVOLUTION by hand, then CAL_DONE\n",
                  calibrating==0?"L":"R"); return;
  }
  if(!strcmp(line,"CAL_DONE")) {
    coast();
    if(calibrating<0) { Serial.println("ERR,SEND_CAL_L_OR_CAL_R_FIRST"); return; }
    int32_t l,r; uint32_t bl,br; readCounts(l,r,bl,br);
    int64_t value=calibrating==0?l:r; if(value<0) value=-value;
    if((calibrating==0?bl:br) || value<8 || value>1000000) {
      Serial.println("ERR,INVALID_CALIBRATION_CHECK_AB_SIGNALS_AND_REPEAT_CAL"); calibrating=-1; return;
    }
    countsPerRev[calibrating]=long(value);
    Serial.printf("CPR_MEASURED,%s,%ld_X4_COUNTS_PER_WHEEL_REV\n",calibrating==0?"L":"R",long(value));
    calibrating=-1; return;
  }
  if(!strcmp(line,"ARM,L") || !strcmp(line,"ARM,R")) {
    coast();
    if(calibrating>=0) { Serial.println("ERR,FINISH_HAND_CALIBRATION_FIRST"); return; }
    if(!encodersReady) { Serial.println("ERR,VERIFY_ENCODER_LEVELS_THEN_SEND_ENCODERS"); return; }
    armed=line[4]=='L'?0:1; Serial.printf("ARMED,%s\n",armed==0?"L":"R"); return;
  }
  if(!strncmp(line,"CPR,",4) && strlen(line)>6 && (line[4]=='L' || line[4]=='R') && line[5]==',') {
    char *end=nullptr; errno=0; long value=strtol(line+6,&end,10);
    if(errno || *end || value<8 || value>1000000) { coast(); Serial.println("ERR,CPR_MUST_BE_MEASURED_8_TO_1000000"); return; }
    coast(); countsPerRev[line[4]=='L'?0:1]=value;
    Serial.printf("CPR_SET,%c,%ld_X4_COUNTS_PER_WHEEL_REV\n",line[4],value); return;
  }
  bool isJog=!strncmp(line,"JOG,",4),isRev=!strncmp(line,"REV,",4);
  bool runFormat=false; int requestedFixedPwm=0;
  if((isJog || isRev) && strlen(line)>=7 && (line[4]=='L' || line[4]=='R') && line[5]==',') {
    const char *tail=line+6;
    if(*tail=='-') ++tail;
    if(*tail=='1') {
      ++tail;
      if(*tail==0) runFormat=true;
      else if(*tail==',') {
        char *end=nullptr; errno=0; const char *start=tail+1;
        long value=strtol(start,&end,10);
        if(end!=start && errno==0 && *end==0 && value>=START_PWM && value<=MAX_PWM) {
          requestedFixedPwm=int(value); runFormat=true;
        }
      }
    }
  }
  if(runFormat) {
    int wheel=line[4]=='L'?0:1;
    if(!encodersReady || motorOnlyArmed || armed!=wheel) { coast(); Serial.println("ERR,ARM_MATCHING_WHEEL_FIRST"); return; }
    if(isRev && countsPerRev[wheel]==0) { coast(); Serial.println("ERR,MEASURE_WHEEL_CPR_FIRST"); return; }
    int32_t l,r; uint32_t bl,br; readCounts(l,r,bl,br);
    if(bl || br) { coast(); Serial.println("ERR,INVALID_AB_EDGES_CHECK_WIRING_THEN_ZERO"); return; }
    coast(); selected=wheel; initialCount=wheel==0?l:r; direction=line[6]=='-'?-1:1;
    motorPulse=false; fixedRunPwm=requestedFixedPwm;
    jog=isJog; active=true; started=lastProgressAt=lastPrint=millis(); bestProgress=0;
    driveSelected(fixedRunPwm?fixedRunPwm:START_PWM);
    Serial.printf("RUNNING,ENCODER_CHECKS_ON,%s,PWM_%d; STOP or ! aborts\n",
                  fixedRunPwm?"FIXED_DUTY":"RAMP",fixedRunPwm?fixedRunPwm:START_PWM); return;
  }
  coast(); Serial.println("ERR,UNKNOWN_COMMAND,DISARMED");
}

void setup() {
  pinMode(STEPPER_EN,INPUT_PULLUP); digitalWrite(STEPPER_EN,HIGH);
  pinMode(STEPPER_EN,OUTPUT); digitalWrite(STEPPER_EN,HIGH);
  digitalWrite(STBY,LOW); pinMode(STBY,OUTPUT);
  digitalWrite(PUMP,LOW); pinMode(PUMP,OUTPUT);
  const int wheelPins[]={L1,L2,LPWM,R1,R2,RPWM};
  for(int pin:wheelPins) { digitalWrite(pin,LOW); pinMode(pin,OUTPUT); }
  coast(); Serial.begin(115200);
  Serial.println("WHEEL ENCODER TEST V5; INPUT_MONITOR; PASTED PIN MAP; stepper/pump OFF");
  Serial.printf("CONFIG,CPR_L_%ld_MEASURED_APPROX,CPR_R_%ld_UNCALIBRATED; nominal specification was %ld\n",
                countsPerRev[0],countsPerRev[1],EXPECTED_COUNTS_PER_WHEEL_REV);
  Serial.println("Verify encoder 3.3V levels first. ENCODERS; CAL,L; hand-turn exactly once; READ; CAL_DONE");
  Serial.println("Then ARM,L; REV,L,1 (or JOG,L,1). Repeat for R. No automatic start.");
  Serial.println("Optional fixed PWM with encoder checks: JOG,L,1,50 or REV,L,1,50 (30..60/255).");
  Serial.println("No-motion input diagnostic: ENCODERS then WATCH,R; hand-turn for ten seconds; paste WATCH_END.");
  Serial.println("Independent motor test: ARM_MOTOR,L; MOTOR,L,50,200. Encoder errors do not stop this TIME-LIMITED pulse.");
}

void loop() {
  serviceRun(); serviceWatch();
  for(int n=0;n<128 && Serial.available();++n) {
    char ch=Serial.read();
    if(ch=='!') { coast(); calibrating=-1; settling=false; inputLength=0; dropping=true; continue; }
    if(ch=='\r') continue;
    if(ch=='\n') {
      if(!dropping && inputLength) { input[inputLength]=0; acceptLine(input); }
      inputLength=0; dropping=false;
    } else if(!dropping) {
      if(inputLength<sizeof(input)-1) input[inputLength++]=ch;
      else { coast(); inputLength=0; dropping=true; Serial.println("ERR,LINE_TOO_LONG,DISABLED"); }
    }
  }
}
