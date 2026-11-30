
#include <Arduino.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "RoverPins.h"
#include "BaseDrive.h"
#include "MixedEncoders.h"
#if defined(ARDUINO_ARCH_ESP32) && !defined(ARDUINO_ADAFRUIT_FEATHER_ESP32_V2)
#error Select Adafruit ESP32 Feather V2: current GPIO7/8 wiring is package-specific.
#endif

#ifndef TURRET_DEMO_MODE
#define TURRET_DEMO_MODE false
#endif
constexpr bool DEMO_MODE=TURRET_DEMO_MODE;
// Keep true while using provisional trajectory values: elevation can move in
// physical mode after homing, including a dry vertical sweep, but pump is blocked.
#ifndef TURRET_AIM_ONLY
#define TURRET_AIM_ONLY true // scan testing: pump locked off. Set false (and run Pi with --allow-pump) to pump
#endif
constexpr bool AIM_ONLY=TURRET_AIM_ONLY;
constexpr uint32_t DEMO_MOTION_MS=1000, DEMO_FRAME_MS=100;
// Explicit MOCK_START is accepted ONLY in DEMO_MODE and never writes wheel GPIO.
// Wheel diameter is confirmed; track width/counts are simulation examples only.
constexpr float MOCK_WHEEL_DIAMETER_M=0.080f;
constexpr float MOCK_TRACK_WIDTH_M=0.200f, MOCK_COUNTS_PER_WHEEL_REV=360.0f;
constexpr float MOCK_MAX_TURN_DEG_S=30.0f, BASE_TOLERANCE_DEG=3.0f;
constexpr uint32_t BASE_SETTLE_MS=500, BASE_TIMEOUT_MS=15000;
// Starting values for VISUAL feedback, not calibrated wheel speed/RPM.
// Tank turns rotate roughly twice as fast as the former one-wheel pulses at the
// same PWM/duration; reduce TURN_MAX_PWM or pulse lengths if the base hunts.
constexpr uint32_t TRACK_FRESH_MS=500, TURN_PAUSE_MS=300, TURN_SETTLE_MS=600;
constexpr uint32_t TURN_MIN_PULSE_MS=100, TURN_MAX_PULSE_MS=200;
constexpr uint32_t TURN_RETAIN_BEARING_MS=200; // permit ONE pulse through a short dropout
constexpr uint32_t TARGET_MEMORY_MS=3000; // remember presence, not a fresh bearing
constexpr int TURN_MIN_PWM=45, TURN_MAX_PWM=65;

// 360-DEGREE SEARCH SCAN (FireTurretScan only). After homing and the park move,
// while no fire is visible, the base pivots in small steps. After each step it
// stops and waits for several still camera frames so YOLO sees sharp images.
// The first fire detected ends the scan: Characterize -> Align base -> aim/shoot.
constexpr bool SCAN_ENABLED=true;
// BASE-ONLY TEST: skip turret homing and all elevation aiming. START goes
// straight to Search (stepper stays disabled, limit switch ignored), the base
// scans, aligns on the first fire, then holds it centred in Hold aim.
// Set false for the full sequence (homing, park, aim, sweep, pump).
#ifndef TURRET_BASE_ONLY_TEST
#define TURRET_BASE_ONLY_TEST true
#endif
constexpr bool BASE_ONLY_TEST=TURRET_BASE_ONLY_TEST;
constexpr int SCAN_PWM=45;                 // tank-turn duty per step (min that moved the base)
constexpr uint32_t SCAN_PULSE_MS=100;      // drive time per step
constexpr uint32_t SCAN_SETTLE_MS=300;     // coast time before frames count as "still"
constexpr uint32_t SCAN_DWELL_MS=800;      // minimum stop time per step (>= settle)
constexpr uint32_t SCAN_MIN_FRAMES=3;      // still camera frames required per step
constexpr float SCAN_TOTAL_DEG=360;        // one full revolution, then stop scanning
// Rotation is estimated from the LEFT encoder (x4, owner-measured 2520 counts/rev).
// SCAN_TRACK_WIDTH_M: distance between the two wheels' centre lines, measured
// 224 mm (2026-11-30). Wheel slip can make the real turn differ: if a "360"
// scan stops short of a full turn, increase this; if it goes past, decrease it.
constexpr float SCAN_TRACK_WIDTH_M=0.224f;
constexpr float SCAN_WHEEL_DIAMETER_M=0.080f, SCAN_LEFT_COUNTS_PER_REV=2520.0f;
constexpr float SCAN_DEG_PER_LEFT_COUNT=
  360.0f*SCAN_WHEEL_DIAMETER_M/(SCAN_LEFT_COUNTS_PER_REV*SCAN_TRACK_WIDTH_M);
constexpr uint32_t SCAN_MAX_MS=180000;     // safety cap: stop scanning after 3 minutes
constexpr int SCAN_STALL_STEPS=5;          // this many steps in a row with...
constexpr long SCAN_STALL_COUNTS=10;       // ...fewer encoder counts = wheels not moving
constexpr int SCAN_DEFAULT_DIR=1;          // +1 = pivot left (CCW), -1 = right
constexpr uint32_t SCAN_RECENT_TARGET_MS=10000; // lost a fire recently: turn toward it
static_assert(SCAN_DWELL_MS>=SCAN_SETTLE_MS, "Scan dwell must include the settle time");

constexpr int STEP_PIN=RoverPins::STEP, DIR_PIN=RoverPins::DIR, ENABLE_PIN=RoverPins::STEP_ENABLE;
// Adafruit ESP32 Feather V2: start=14, physical limit=SDA/22. No flame sensor input.
constexpr int START_PIN=RoverPins::START, HOME_PIN=RoverPins::HOME, PUMP_PIN=RoverPins::PUMP_STBY;
// Pump TB6612 channel A is wired fixed-forward; STBY is the on/off control.
// AIN1/PWMA=3.3V, AIN2=GND; unused channel B inputs/PWM=GND.
constexpr bool ALLOW_SERIAL_START=true; // Pi starts homing after its camera/session handshake
constexpr bool HOME_DIR_HIGH=RoverPins::HOME_DIR_HIGH, PUMP_ACTIVE_HIGH=true;

#ifndef TURRET_CALIBRATED
#define TURRET_CALIBRATED true // jet speed is still the 5 m/s placeholder: aim is not a verified hit
#endif
constexpr bool CALIBRATED=TURRET_CALIBRATED;
// Match the actual motor, DRV8825 MODE wiring and motor-revolutions/nozzle-revolution.
// Same full-step setting as StepperHomeTest. Confirm approximately 30 degrees in
// that test before use; MODE0/1/2 must be LOW/unconnected for this setting.
constexpr int MOTOR_FULL_STEPS_PER_REV=200, DRIVER_MICROSTEPS=1;
constexpr float TURRET_GEAR_RATIO=1.0f;
constexpr float STEPS_PER_DEGREE=MOTOR_FULL_STEPS_PER_REV*DRIVER_MICROSTEPS*TURRET_GEAR_RATIO/360.0f;
constexpr float MIN_ANGLE=-30, MAX_ANGLE=85;
constexpr float HOME_SEEK_MAX_DEG=90-MIN_ANGLE+10; // cover full travel plus search margin
// After the first switch contact, keep the driver energized and push this much
// further so the lever is held firmly closed. Releasing the driver at a light
// touch let the lever spring push the nozzle off, repeating contact forever.
// The 90-degree reference (position 0) stays at the contact point.
constexpr float HOME_OVERTRAVEL_DEG=3.6f; // 2 full steps at 200 steps/rev, 1:1
constexpr long HOME_OVERTRAVEL_STEPS=long(HOME_OVERTRAVEL_DEG*STEPS_PER_DEGREE+0.5f)>0?
                                     long(HOME_OVERTRAVEL_DEG*STEPS_PER_DEGREE+0.5f):1;
constexpr uint32_t HOME_HOLD_LOST_MS=100; // switch open this long after overtravel: fault
constexpr float POST_HOME_ELEVATION_DEG=0; // forward, parallel to the ground
static_assert(POST_HOME_ELEVATION_DEG>=MIN_ANGLE && POST_HOME_ELEVATION_DEG<=MAX_ANGLE,
              "Post-home elevation must be inside turret travel limits");
constexpr float MIN_RANGE_M=0.10f, MAX_RANGE_M=2.0f;
constexpr uint32_t AIM_TIMEOUT_MS=3000;

// SOFTWARE TIMER SETTINGS: millis()/micros(), no timer ISR.
constexpr uint32_t STEP_INTERVAL_US=uint32_t(1000000.0f/(STEPS_PER_DEGREE*5.0f)), PULSE_US=5;
constexpr uint32_t VISION_TIMEOUT_MS=1500, HOMING_TIMEOUT_MS=30000;
constexpr uint32_t SHOOT_MS=3000, SETTLE_MS=500, CLEAR_MS=2000;
constexpr uint32_t SWEEP_MAX_MS=15000;
constexpr float SWEEP_MAX_SPAN_DEG=20, SWEEP_MIN_RATE=1, SWEEP_MAX_RATE=10;

enum State { WAIT_START, HOMING, SEARCH, CHARACTERIZE, DRIVE,
             CALCULATE_AIM, SHOOT, FIRE_CHECK, FAULT, ALIGN_BASE, WAIT_RANGE, HOLD_AIM };
State state=WAIT_START;
uint32_t entered=0, lastVision=0, frameId=0, checkFrame=0;
uint32_t nextStep=0, pulseStarted=0, switchChanged=0, clearSince=0;
bool pulseHigh=false, homed=false, fire=false, haveVision=false;
bool stepperEnabled=false, homeReleasing=false, homeContact=false;
long homeTravel=0, homeOvertravel=0;
bool rangeKnown=false;
bool switchRaw=false, switchStable=false;
bool startRaw=false, startStable=false, previousStart=false;
uint32_t startChanged=0;
bool releasedBeforeStart=false, checkSawFrame=false, aimSet=false;
long position=0, target=0;
float distanceM=0, confidence=0;
uint32_t aimRequestId=0, aimRequestedAt=0;
bool aimPending=false;
bool sweepPlanReady=false, sweepActive=false;
float sweepStartDeg=0, sweepEndDeg=0, sweepRateDegS=5;
uint32_t sweepIntervalUs=0, sweepTimeoutMs=0;
float aimDistanceM=0;
uint32_t lastVisionReport=0;
bool demoCamera=false, demoFire=false;
float demoDistanceM=0.8f;
uint32_t demoLastFrame=0, demoMotionStarted=0;
char input[96]; size_t inputLength=0; bool dropping=false;
bool mockRun=false, haveBearing=false, mockAligned=false;
uint32_t targetSequence=0, baseUpdatedAt=0, baseReportedAt=0;
uint32_t alignedSince=0, alignedFrames=0, baseCheckedFrame=0;
float baseHeadingDeg=0, bearingDeg=0, bearingHeadingDeg=0;
float mockLeftM=0, mockRightM=0, mockLeftSpeed=0, mockRightSpeed=0;
bool trackingSession=false, physicalAligned=false, wheelPulseActive=false, wheelWaitAfterPulse=false;
bool practiceAim=false; // explicit session, wheels/pump disabled, elevation still real
uint32_t physicalCenteredSince=0, physicalCenteredFrames=0, physicalCheckedFrame=0;
uint32_t wheelPulseStarted=0, wheelPulseDuration=0, wheelLastStop=0, wheelCommandFrame=0;
uint32_t lastMeasuredTarget=0;
uint32_t measuredTargetFrame=0;
uint32_t lastBaseWaitAt=0;
const char *lastBaseWaitReason="";
int wheelLeftDuty=0, wheelRightDuty=0, pulseYawSign=0;
// 360 scan state; reset every time Search is entered.
bool scanStarted=false, scanDone=false, scanMoving=false, scanMarked=false;
int scanDir=SCAN_DEFAULT_DIR, scanSteps=0, scanStallSteps=0;
uint32_t scanStartedAt=0, scanStoppedAt=0, scanFrameMark=0;
int32_t scanStartCount=0, scanStepCount=0;
uint32_t scanStartBad=0;
void resetScan() {
  scanStarted=scanDone=scanMoving=scanMarked=false;
  scanSteps=scanStallSteps=0;
}
// Every start/re-home request goes through here. BASE_ONLY_TEST skips homing.
void beginHoming();

float baseErrorDeg() { return bearingDeg-(baseHeadingDeg-bearingHeadingDeg); }
bool practiceMeasurementReady() {
  return haveBearing && rangeKnown && millis()-lastMeasuredTarget<TRACK_FRESH_MS;
}
bool baseAligned() {
  if(trackingSession) return rangeKnown && haveBearing && physicalAligned && targetVisible() &&
    millis()-lastVision<TRACK_FRESH_MS && fabsf(bearingDeg)<=BASE_TOLERANCE_DEG;
  return mockRun && rangeKnown && haveBearing && mockAligned && targetVisible() &&
         fabsf(baseErrorDeg())<=BASE_TOLERANCE_DEG;
}

// MOTOR CONTROL: wheels and pump.
// SERVICE: coast both wheels. Never writes motor outputs in DEMO_MODE.
void stopBase() {
  if(wheelPulseActive) wheelLastStop=millis();
  wheelPulseActive=false; wheelLeftDuty=wheelRightDuty=0;
  if(DEMO_MODE) return;
  MixedEncoders::setRightCommand(0);
  digitalWrite(RoverPins::WHEEL_STBY,LOW);
  analogWrite(RoverPins::LEFT_PWM,0); analogWrite(RoverPins::RIGHT_PWM,0);
  digitalWrite(RoverPins::LEFT_IN1,LOW); digitalWrite(RoverPins::LEFT_IN2,LOW);
  digitalWrite(RoverPins::RIGHT_IN1,LOW); digitalWrite(RoverPins::RIGHT_IN2,LOW);
}

// SERVICE FUNCTION: Turn the water pump on or off.
void pump(bool on) {
  if(DEMO_MODE) return;
  if(AIM_ONLY || practiceAim) on=false;
  if(trackingSession && !baseAligned()) on=false;
  digitalWrite(PUMP_PIN, (on==PUMP_ACTIVE_HIGH)?HIGH:LOW);
}

// SERVICE FUNCTION: Stop the turret from moving.
// The post-home park move must finish even if vision changes state meanwhile
// (e.g. RANGE_UNKNOWN -> Wait for valid distance). Fault/Homing still cancel it.
bool parking=false;
void stopMotion() { if(!parking) target=position; }

long elevationSteps(float angle) {
  long steps=lroundf((90.0f-angle)*STEPS_PER_DEGREE);
  long minimumSteps=long(ceilf((90.0f-MAX_ANGLE)*STEPS_PER_DEGREE));
  long maximumSteps=long(floorf((90.0f-MIN_ANGLE)*STEPS_PER_DEGREE));
  if(steps<minimumSteps) steps=minimumSteps;
  if(steps>maximumSteps) steps=maximumSteps;
  return steps;
}

// SERVICE FUNCTION: Change the state and turn the pump off.
// STATE TRANSITIONS.
void transition(State next) {
  if(sweepActive && next!=SHOOT) Serial.println("SWEEP_STOP,PUMP_OFF");
  if(next!=SHOOT) { sweepActive=false; sweepPlanReady=false; }
  if(next==FAULT || next==HOMING) parking=false;
  pump(false); stopMotion(); stopBase(); state=next; entered=millis(); aimSet=false; aimPending=false;
  mockLeftSpeed=mockRightSpeed=0; baseUpdatedAt=millis();
  if(next==ALIGN_BASE) {
    mockAligned=false; alignedFrames=0; alignedSince=0; baseCheckedFrame=frameId;
    physicalAligned=false; physicalCenteredFrames=0; physicalCenteredSince=0;
    // Keep any cooldown from an ACTUAL previous pulse, but don't add a new
    // 300ms wait merely because a short detection entered ALIGN_BASE.
    physicalCheckedFrame=frameId;
  }
  if(next==HOMING) {
    homed=false; homeTravel=0; homeContact=false; homeOvertravel=0;
    homeReleasing=digitalRead(HOME_PIN)==LOW;
    switchRaw=switchStable=homeReleasing; switchChanged=millis();
  }
  if(next==FIRE_CHECK) { checkFrame=frameId; checkSawFrame=false; clearSince=0; }
  if(next==SEARCH) resetScan(); // each visit to Search gets a fresh 360-degree scan
  if(next==FAULT && !DEMO_MODE) {
    digitalWrite(ENABLE_PIN,HIGH); digitalWrite(STEP_PIN,LOW);
    stepperEnabled=false; pulseHigh=false; homed=false;
  }
  Serial.printf("STATE,%d\n",int(next));
  if(DEMO_MODE) {
    const char *names[]={"Wait for start","Homing","Search","Characterize","Drive",
                         "Calculate & aim","Shoot","Fire check","Fault","Align base (mock)",
                         "Wait for valid distance","Hold aim (pump disabled)"};
    Serial.printf("DEMO STATE: %s\n",names[int(next)]);
    if(next==HOMING) Serial.println("DEMO ACTION: motor disabled; press the real home switch.");
    if(next==DRIVE) Serial.println("DEMO ACTION: driving is not implemented.");
    if(next==SHOOT) Serial.println("DEMO ACTION: pump ON simulated; physical pump stays OFF.");
    else Serial.println("DEMO ACTION: pump OFF; actuator outputs disabled.");
  }
}

// STATE TRANSITION helper: start (or restart) a run.
void beginHoming() {
  if(!BASE_ONLY_TEST) { transition(HOMING); return; }
  // No turret homing: the stepper is never enabled (homed stays false), so the
  // nozzle does not move. Go straight to Search and scan with the base.
  transition(SEARCH);
  Serial.println("BASE_ONLY_TEST,TURRET_HOMING_SKIPPED,STEPPER_DISABLED");
}

// EVENT CHECKER: Read the start button and filter out bouncing.
void checkStartButton() {
  bool pressed=digitalRead(START_PIN)==LOW || digitalRead(RoverPins::HOME_REQUEST)==LOW;
  if(pressed!=startRaw) { startRaw=pressed; startChanged=millis(); }
  if(millis()-startChanged>=30) startStable=startRaw;
}

// EVENT CHECKER: Check if the start button was pressed again.
bool startButtonPressed() {
  return releasedBeforeStart && startStable && !previousStart;
}

// EVENT CHECKER: Check if the turret reached the 90-degree limit switch.
void checkLimitSwitch() {
  bool pressed=digitalRead(HOME_PIN)==LOW;
  if(pressed!=switchRaw) { switchRaw=pressed; switchChanged=millis(); }
  if(millis()-switchChanged>=30) switchStable=switchRaw;
}

// EVENT CHECKER: Read a camera message or a start/stop command.
void acceptLine(char *line) {
  if(!strcmp(line,"CAPS")) {
    Serial.println("CAPS,FIRE,AIM_REQUEST,AIM_RESULT,AIM_ERROR,STOP,RANGE_WAIT_V1");
    if(AIM_ONLY || DEMO_MODE) Serial.println("CAPS,SAFE_AIM_V1");
    if(!AIM_ONLY && CALIBRATED && !DEMO_MODE) Serial.println("CAPS,CALIBRATED_WET_V1");
    Serial.println("CAPS,BASE_ALIGN_V1,TRACK,TRACK_START");
    Serial.println("CAPS,VERTICAL_SWEEP_V1");
    if(SCAN_ENABLED) Serial.println("CAPS,SEARCH_SCAN_V1");
    if(ALLOW_SERIAL_START && !DEMO_MODE) Serial.println("CAPS,PHYSICAL_START_V1");
    if(AIM_ONLY && !DEMO_MODE) Serial.println("CAPS,PRACTICE_AIM_V1");
    if(DEMO_MODE) Serial.println("CAPS,MOCK_BASE_V1,TARGET,MOCK_START");
    return;
  }
  if(!strcmp(line,"PRACTICE_AIM_START")) {
    if(DEMO_MODE || !AIM_ONLY || state!=WAIT_START || trackingSession || mockRun || practiceAim) {
      Serial.println("ERR,PRACTICE_AIM_START,NOT_ALLOWED"); return;
    }
    practiceAim=true; targetSequence=0; haveVision=fire=rangeKnown=haveBearing=false;
    physicalAligned=false; stopBase(); pump(false);
    Serial.println("PRACTICE_READY,WHEELS_OFF,PUMP_OFF"); return;
  }
  if(!strcmp(line,"TRACK_START")) {
    if(state!=WAIT_START || mockRun || practiceAim) { Serial.println("ERR,TRACK_START,NOT_ALLOWED"); return; }
    trackingSession=true; haveBearing=physicalAligned=false; targetSequence=0;
    haveVision=fire=rangeKnown=false; stopBase();
    Serial.println("TRACK_READY,BASE_ALIGN_V1"); return; // does not start/home
  }
  if(!strcmp(line,"MOCK_START")) {
    if(!DEMO_MODE || state!=WAIT_START || trackingSession) {
      Serial.println("ERR,MOCK_START,NOT_ALLOWED"); return;
    }
    mockRun=true; demoCamera=false; homed=true; position=target=0;
    haveBearing=haveVision=fire=mockAligned=rangeKnown=false; targetSequence=0;
    baseHeadingDeg=mockLeftM=mockRightM=0;
    Serial.println("MOCK_READY,80MM_WHEELS,TRACK_200MM_EXAMPLE,COUNTS_360_EXAMPLE");
    Serial.println("MOCK: homing simulated; camera-only fire confirmation; all actuator GPIO disabled");
    transition(SEARCH); return;
  }
  if(!strcmp(line,"RANGE_UNKNOWN")) {
    // Fire is present, but distance is invalid. Do not reuse old range or
    // interpret this as a clear-fire frame. Normal start/homing/FAULT stay latched.
    demoCamera=false; fire=true; rangeKnown=false; distanceM=0;
    haveBearing=mockAligned=physicalAligned=false;
    physicalCenteredFrames=0; stopBase();
    haveVision=true; lastVision=millis(); ++frameId;
    if(state!=WAIT_START && state!=HOMING && state!=FAULT && state!=WAIT_RANGE)
      transition(WAIT_RANGE); // Pump off, stop motion, cancel pending aim.
    return;
  }
  if(!strncmp(line,"TRACK,",6)) {
    if((!trackingSession && !practiceAim) || mockRun) { Serial.println("ERR,TRACK,SESSION_REQUIRED"); return; }
    unsigned long sequence=0; int detected=-1, used=0;
    float d=0,c=0,yaw=0;
    if(sscanf(line,"TRACK,%lu,%d,%f,%f,%f%n",&sequence,&detected,&d,&c,&yaw,&used)!=5 ||
       line[used] || sequence==0 || sequence<=targetSequence || (detected!=0 && detected!=1) ||
       !isfinite(d) || !isfinite(c) || !isfinite(yaw) || fabsf(yaw)>180 || c<0 || c>1 ||
       (detected && (d<=0 || c<=0.40f))) {
      Serial.println("ERR,TRACK,INVALID_OR_OLD"); return;
    }
    // A gap must break settling even if the newly arrived frame is centred.
    if(!haveVision || millis()-lastVision>=TRACK_FRESH_MS) {
      physicalAligned=false; physicalCenteredFrames=0;
    }
    targetSequence=sequence;
    haveVision=true; lastVision=millis(); ++frameId;
    if(!detected) {
      bool remembered=fire && millis()-lastMeasuredTarget<TARGET_MEMORY_MS;
      if(haveBearing && remembered) Serial.println("TARGET_MEMORY,BRIEF_BEARING_HOLD,ONE_PULSE_MAX");
      haveBearing=false; physicalAligned=false; physicalCenteredFrames=0;
      // A recent measured bearing can support one bounded turn pulse. Don't
      // refresh its age/ID with empty frames; depth loss and STOP still abort.
      // In Search the wheels only move for the scan, which manages its own
      // steps; a no-fire frame is expected there and must not cut a step short.
      if((!remembered || !rangeKnown) && state!=SEARCH) stopBase();
      if(!remembered) { fire=rangeKnown=false; distanceM=confidence=0; }
      return;
    }
    fire=rangeKnown=haveBearing=true; lastMeasuredTarget=millis(); measuredTargetFrame=frameId;
    distanceM=d; confidence=c; bearingDeg=yaw;
    if(!fire || fabsf(yaw)>BASE_TOLERANCE_DEG) {
      physicalAligned=false; physicalCenteredFrames=0;
    }
    if(!fire || fabsf(yaw)<=BASE_TOLERANCE_DEG ||
       (wheelPulseActive && (yaw>0?1:-1)!=pulseYawSign)) stopBase();
    return;
  }
  if(!strncmp(line,"TARGET,",7)) {
    if(!DEMO_MODE || !mockRun) { Serial.println("ERR,TARGET,MOCK_NOT_STARTED"); return; }
    unsigned long sequence=0; int detected=-1, used=0;
    float d=0,c=0,yaw=0;
    if(sscanf(line,"TARGET,%lu,%d,%f,%f,%f%n",&sequence,&detected,&d,&c,&yaw,&used)!=5 ||
       line[used] || sequence==0 || sequence<=targetSequence ||
       (detected!=0 && detected!=1) || !isfinite(d) || !isfinite(c) ||
       !isfinite(yaw) || c<0 || c>1 || fabsf(yaw)>180 ||
       (detected && (d<=0 || c<=0.40f))) {
      Serial.println("ERR,TARGET,INVALID_OR_OLD"); return;
    }
    targetSequence=sequence; fire=detected; rangeKnown=detected; distanceM=d; confidence=c;
    haveVision=haveBearing=true; lastVision=millis(); ++frameId;
    bearingDeg=yaw; bearingHeadingDeg=baseHeadingDeg;
    if(!fire || fabsf(yaw)>BASE_TOLERANCE_DEG) mockAligned=false;
    return;
  }
  // The merged reference sketch acknowledged these without executing motion.
  // Reject them explicitly until the corresponding hardware services exist.
  const char *unsupported[]={"HOME","AIM_SET","YAW","CAM","DRIVE","GOTO",
                             "TRAJ_BEGIN","LEG","TRAJ_RUN"};
  for(const char *command:unsupported) {
    size_t length=strlen(command);
    if(!strncmp(line,command,length) && (line[length]==0 || line[length]==',')) {
      Serial.printf("ERR,%s,NOT_IMPLEMENTED\n",command);
      return;
    }
  }
  if(!strcmp(line,"STOP")) { transition(FAULT); return; }
  if(!strcmp(line,"START")) {
    if(!ALLOW_SERIAL_START || DEMO_MODE) { Serial.println("ERR,START,DISABLED_OR_DEMO"); return; }
    if(state!=WAIT_START || mockRun) { Serial.println("ERR,START,NOT_ALLOWED"); return; }
    // The Pi bridge waits for this exact acknowledgement, so keep it even when
    // BASE_ONLY_TEST skips homing (beginHoming prints that separately).
    Serial.println("STARTED,HOMING");
    beginHoming();
    return;
  }
  if(DEMO_MODE && (!strcmp(line,"SIM_NEAR") || !strcmp(line,"SIM_FAR") ||
                   !strcmp(line,"SIM_CLEAR") || !strcmp(line,"SIM_OFF"))) {
    if(mockRun) { Serial.println("ERR,SIM,USE_TARGET_IN_MOCK"); return; }
    demoCamera=strcmp(line,"SIM_OFF")!=0;
    demoFire=strcmp(line,"SIM_CLEAR")!=0;
    demoDistanceM=!strcmp(line,"SIM_FAR")?3.0f:0.8f;
    Serial.printf("DEMO CAMERA: %s (simulated input)\n",line);
    return;
  }
  unsigned long replyId=0; float angle=0; int used=0;
  if(sscanf(line,"AIM_ERROR,%lu%n",&replyId,&used)==1 && !line[used]) {
    if(state==CALCULATE_AIM && aimPending && replyId==aimRequestId) {
      if(trackingSession && !targetVisible()) transition(SEARCH);
      else if(trackingSession && !rangeKnown) transition(WAIT_RANGE);
      else if(trackingSession && !baseAligned()) transition(ALIGN_BASE);
      else if(trackingSession && fabsf(distanceM-aimDistanceM)>0.05f) transition(CHARACTERIZE);
      else transition(FAULT);
    }
    return;
  }
  float planStart=0,planEnd=0,planRate=0; bool hasSweep=false,gotAim=false;
  used=0;
  if(!strncmp(line,"AIM_SWEEP_RESULT,",17)) {
    gotAim=sscanf(line,"AIM_SWEEP_RESULT,%lu,%f,%f,%f,%f%n",&replyId,&angle,
                  &planStart,&planEnd,&planRate,&used)==5 && !line[used];
    hasSweep=true;
    if(!gotAim) { Serial.println("ERR,VERTICAL_SWEEP,MALFORMED"); return; }
  } else gotAim=sscanf(line,"AIM_RESULT,%lu,%f%n",&replyId,&angle,&used)==2 && !line[used];
  if(gotAim) {
    if(state!=CALCULATE_AIM || !aimPending || replyId!=aimRequestId) return;
    if(millis()-aimRequestedAt>=AIM_TIMEOUT_MS || !isfinite(angle) ||
       angle<MIN_ANGLE || angle>MAX_ANGLE) { transition(FAULT); return; }
    if(practiceAim && !practiceMeasurementReady()) { transition(WAIT_RANGE); return; }
    if(!targetVisible() || !targetInRange() || ((mockRun || trackingSession) && !baseAligned()) ||
       fabsf(distanceM-aimDistanceM)>0.05f) { transition(CHARACTERIZE); return; }
    if(hasSweep) {
      bool valid=isfinite(planStart) && isfinite(planEnd) && isfinite(planRate) &&
                 planStart>=MIN_ANGLE && planEnd<=MAX_ANGLE &&
                 planStart<=angle && angle<=planEnd && planStart<planEnd &&
                 planEnd-planStart<=SWEEP_MAX_SPAN_DEG+0.001f &&
                 planRate>=SWEEP_MIN_RATE && planRate<=SWEEP_MAX_RATE;
      long spanSteps=valid?elevationSteps(planStart)-elevationSteps(planEnd):0;
      float duration=valid?spanSteps*1000.0f/(STEPS_PER_DEGREE*planRate):0;
      if(!valid || spanSteps<=0 || duration>SWEEP_MAX_MS) {
        Serial.println("ERR,VERTICAL_SWEEP,LIMITS_RATE_OR_RESOLUTION"); transition(FAULT); return;
      }
      sweepStartDeg=planStart; sweepEndDeg=planEnd; sweepRateDegS=planRate;
      sweepIntervalUs=uint32_t(1000000.0f/(STEPS_PER_DEGREE*planRate));
      sweepTimeoutMs=uint32_t(ceilf(duration))+1000;
      Serial.printf("SWEEP_PLAN,%.4f_TO_%.4f_DEG,%.3f_DEG_S\n",planStart,planEnd,planRate);
    }
    sweepPlanReady=hasSweep;
    aimPending=false; aimAt(hasSweep?planStart:angle); aimSet=true;
    return;
  }
  int detected=-1, consumed=0; float d=0,c=0;
  if(sscanf(line,"FIRE,%d,%f,%f%n",&detected,&d,&c,&consumed)!=3 || line[consumed]) return;
  if(mockRun) { Serial.println("ERR,FIRE,USE_TARGET_IN_MOCK"); return; }
  if(trackingSession || practiceAim) { Serial.println("ERR,FIRE,USE_TRACK"); return; }
  if((detected!=0 && detected!=1) || !isfinite(d) || !isfinite(c) || c<0 || c>1) return;
  if(detected && (d<=0 || c<=0.40f)) return;
  demoCamera=false;
  fire=detected; rangeKnown=detected; distanceM=d; confidence=c;
  haveVision=true; lastVision=millis(); ++frameId;
}

// EVENT CHECKER: Check for new messages from the Raspberry Pi.
void checkSerial() {

  for(int n=0;n<128 && Serial.available();++n) {
    char ch=Serial.read();
    if(ch=='\r') continue;
    if(ch=='\n') {
      if(!dropping) { input[inputLength]=0; acceptLine(input); }
      inputLength=0; dropping=false;
      return; // run the controller between observations, not after draining a burst
    } else if(!dropping) {
      if(inputLength<sizeof(input)-1) input[inputLength++]=ch;
      else dropping=true;
    }
  }
}

// SERVICE FUNCTION: Send simulated camera frames only when demo commands enable them.
void serviceDemoCamera() {
  if(!DEMO_MODE || !demoCamera || millis()-demoLastFrame<DEMO_FRAME_MS) return;
  demoLastFrame=millis();
  fire=demoFire; rangeKnown=demoFire; distanceM=demoDistanceM; confidence=demoFire?0.9f:0.0f;
  haveVision=true; lastVision=millis(); ++frameId;
}

// EVENT CHECKER: Check if the camera data is recent.
bool visionFresh() { return haveVision && millis()-lastVision<VISION_TIMEOUT_MS; }

// EVENT CHECKER: Check if the camera detects fire.
bool targetVisible() { return visionFresh() && fire; }

// EVENT CHECKER: Check if the fire is within shooting range.
bool targetInRange() { return rangeKnown && distanceM>=MIN_RANGE_M && distanceM<=MAX_RANGE_M; }

// SERVICE FUNCTION: Report camera detection/range/freshness; no analog sensor remains.
void reportVision() {
  if(millis()-lastVisionReport<500) return;
  lastVisionReport=millis();
  Serial.printf("VISION,%d,%d,%d\n",int(fire),int(rangeKnown),int(visionFresh()));
  if(!DEMO_MODE && MixedEncoders::enabled) {
    auto values=MixedEncoders::snapshot();
    Serial.printf("ENCODER,L_X4_%ld,L_BAD_%lu,R_B_X1_%lu,R_CMD_EST_%lld,R_UNKNOWN_DIR_%lu\n",
      (long)values.left,(unsigned long)values.leftBad,(unsigned long)values.rightRaw,
      (long long)values.rightEstimate,(unsigned long)values.rightUnknown);
  }
}

// EVENT CHECKER: Check if all requested motor steps are finished.
bool motionDone() { return position==target && !pulseHigh; }

// EVENT CHECKER: Check if the timer has finished.
bool elapsed(uint32_t ms) { return millis()-entered>=ms; }

// SERVICE FUNCTION: Send step pulses to move the turret motor.
// MOTOR CONTROL: stepper STEP/DIR/EN.
void serviceStepper() {
  if(DEMO_MODE) {
    pulseHigh=false;
    if(homed && state!=HOMING && state!=FAULT && millis()-demoMotionStarted>=DEMO_MOTION_MS)
      position=target;
    return;
  }
  uint32_t now=micros();
  if(pulseHigh) {
    if(uint32_t(now-pulseStarted)>=PULSE_US) { digitalWrite(STEP_PIN,LOW); pulseHigh=false; }
    return;
  }
  bool home=state==HOMING;
  if(home && homeReleasing && !switchRaw && !switchStable) {
    homeReleasing=false; homeTravel=0;
  }
  // First raw contact while seeking latches. From then on the driver stays
  // energized: push the short overtravel, then hold while the switch debounces.
  if(home && !homeReleasing && switchRaw) homeContact=true;
  bool pushing=home && homeContact && homeOvertravel<HOME_OVERTRAVEL_STEPS;
  if(home && homeContact && !pushing) {
    if(!stepperEnabled) { digitalWrite(ENABLE_PIN,LOW); stepperEnabled=true; }
    return;
  }
  bool moving=home? (homeReleasing || !homeContact || pushing):
                       (homed && position!=target && state!=FAULT);
  if(!moving) {
    digitalWrite(ENABLE_PIN,HIGH); stepperEnabled=false;
    return;
  }
  if(home && homeTravel>=lroundf((homeReleasing?8.0f:HOME_SEEK_MAX_DEG)*STEPS_PER_DEGREE)) {
    Serial.printf("ERR,HOME_TRAVEL_OR_SWITCH,%s,PULSES_%ld,RAW_%d,STABLE_%d\n",
                  homeReleasing?"RELEASE":"SEEK",homeTravel,int(switchRaw),int(switchStable));
    transition(FAULT); return;
  }
  if(!stepperEnabled) {
    digitalWrite(ENABLE_PIN,LOW); stepperEnabled=true;
    nextStep=now+2000; return; // driver wake before the first pulse
  }
  if(int32_t(now-nextStep)<0) return;
  bool towardHome=home? !homeReleasing:target<position;

  if(!home && towardHome && switchRaw) { transition(FAULT); return; }
  if(!home && !towardHome && switchRaw && position>=long(ceilf(8*STEPS_PER_DEGREE))) {
    Serial.println("ERR,HOME_SWITCH_DID_NOT_RELEASE"); transition(FAULT); return;
  }
  digitalWrite(DIR_PIN,(towardHome==HOME_DIR_HIGH)?HIGH:LOW);
  delayMicroseconds(3);
  digitalWrite(STEP_PIN,HIGH); pulseHigh=true; pulseStarted=micros();
  nextStep=pulseStarted+((state==SHOOT && sweepActive)?sweepIntervalUs:STEP_INTERVAL_US);
  if(home) { ++homeTravel; if(homeContact) ++homeOvertravel; }
  else position+=towardHome?-1:1;
}

// SERVICE FUNCTION: Set the angle the nozzle should point to.
void aimAt(float angle) {
  long requestedSteps=lroundf((90.0f-angle)*STEPS_PER_DEGREE);
  parking=false; // a new aim replaces the park move and is cancellable as usual
  target=elevationSteps(angle);
  Serial.printf("AIM_TARGET,%.4f,%ld_STEPS_FROM_90_DEG_HOME\n",angle,target);
  if(target!=requestedSteps)
    Serial.printf("AIM_LIMIT_QUANTIZED,%.4f_DEG_COMMAND\n",90.0f-target/STEPS_PER_DEGREE);
  if(DEMO_MODE) {
    demoMotionStarted=millis();
    Serial.printf("DEMO ACTION: simulate nozzle aiming to %.1f degrees for 1 second.\n",angle);
  }
}

void beginVerticalSweep() {
  transition(SHOOT); // pump/base off before the elevation movement starts
  sweepActive=true;
  Serial.printf("SWEEP_BEGIN,VERTICAL_ONLY,%s\n",(AIM_ONLY || practiceAim)?"DRY_PUMP_OFF":"WET");
  aimAt(sweepEndDeg);
  pump(true); // AIM_ONLY and practice sessions always interlock this OFF
}

// SERVICE FUNCTION: Calculate the nozzle angle needed to reach the fire.
bool calculateAngle(float range,float &degrees) {
  if(DEMO_MODE) {
    degrees=45.0f;
    Serial.println("DEMO ACTION: use simulated 45-degree aim; trajectory calibration bypassed.");
    return range>0 && degrees>=MIN_ANGLE && degrees<=MAX_ANGLE;
  }
  return false; // Physical trajectories are calculated by the Pi solver.
}

// SERVICE FUNCTION: Leave driving blank until the drive system is added.
void serviceDrive() {   }

// SERVICE: visual-servo tank (pivot) turns. No forward approach or odometry.
void reportBaseWait(const char *reason) {
  if(state!=ALIGN_BASE) return;
  if(strcmp(reason,lastBaseWaitReason) || millis()-lastBaseWaitAt>=1000) {
    lastBaseWaitReason=reason; lastBaseWaitAt=millis();
    Serial.printf("BASE_WAIT,%s,FIRE_%d,RANGE_%d,BEARING_%d,MEASUREMENT_AGE_%lu_MS\n",
                  reason,int(fire),int(rangeKnown),int(haveBearing),
                  (unsigned long)(millis()-lastMeasuredTarget));
  }
}

// MOTOR CONTROL: start a tank (pivot) turn. yawSign +1 = left, -1 = right.
// The caller sets wheelPulseStarted/Duration/Active; servicePhysicalBase ends it.
void driveBaseTurn(int yawSign,int duty) {
  BaseDemand demand=baseDemand(yawSign>0?BaseMotion::Left:BaseMotion::Right,duty);
  wheelLeftDuty=demand.left*RoverPins::LEFT_FORWARD_SIGN;
  wheelRightDuty=demand.right*RoverPins::RIGHT_FORWARD_SIGN;
  if(DEMO_MODE) return;
  digitalWrite(RoverPins::WHEEL_STBY,LOW);
  digitalWrite(RoverPins::LEFT_IN1,wheelLeftDuty>0?HIGH:LOW);
  digitalWrite(RoverPins::LEFT_IN2,wheelLeftDuty<0?HIGH:LOW);
  digitalWrite(RoverPins::RIGHT_IN1,wheelRightDuty>0?HIGH:LOW);
  digitalWrite(RoverPins::RIGHT_IN2,wheelRightDuty<0?HIGH:LOW);
  MixedEncoders::setRightCommand(wheelRightDuty*RoverPins::RIGHT_FORWARD_SIGN);
  // Tank turns drive both channels. A zero-duty channel (Forward mapping only)
  // would get both inputs LOW and PWM HIGH: unpowered/coasting.
  analogWrite(RoverPins::LEFT_PWM,wheelLeftDuty?abs(wheelLeftDuty):255);
  analogWrite(RoverPins::RIGHT_PWM,wheelRightDuty?abs(wheelRightDuty):255);
  digitalWrite(RoverPins::WHEEL_STBY,HIGH);
}

// SERVICE: 360-degree search scan (step-and-look). Runs only in Search, in a
// physical --align-base session, after homing and the park move have finished.
// One short pivot step, coast, then wait for still frames before the next step.
// Any fire frame stops it at once (Search -> Characterize turns the wheels off).
void serviceScan() {
  if(!SCAN_ENABLED || DEMO_MODE || scanDone) return;
  if((!homed && !BASE_ONLY_TEST) || parking || !motionDone() || targetVisible()) {
    if(wheelPulseActive) stopBase();
    return;
  }
  uint32_t now=millis();
  auto enc=MixedEncoders::snapshot();
  if(!scanStarted) {
    scanStarted=true; scanStartedAt=scanStoppedAt=now; scanMarked=false;
    scanStartCount=scanStepCount=enc.left; scanStartBad=enc.leftBad;
    // A fire lost moments ago is most likely on the side it was last seen.
    bool recent=measuredTargetFrame && now-lastMeasuredTarget<SCAN_RECENT_TARGET_MS;
    scanDir=recent?(bearingDeg>=0?1:-1):SCAN_DEFAULT_DIR;
    Serial.printf("SCAN_START,%s,%.0f_DEG,TRACK_WIDTH_%.3f_M\n",
                  scanDir>0?"LEFT":"RIGHT",SCAN_TOTAL_DEG,SCAN_TRACK_WIDTH_M);
  }
  if(wheelPulseActive) return;                          // step in progress
  if(scanMoving) { scanMoving=false; scanStoppedAt=now; scanMarked=false; } // step just ended
  float turned=fabsf(float(enc.left-scanStartCount))*SCAN_DEG_PER_LEFT_COUNT;
  if(turned>=SCAN_TOTAL_DEG) {
    scanDone=true;
    Serial.printf("SCAN_COMPLETE,NO_FIRE,EST_%.1f_DEG,%d_STEPS,L_BAD_%lu; press START/SCL to home and rescan\n",
                  turned,scanSteps,(unsigned long)(enc.leftBad-scanStartBad));
    return;
  }
  if(now-scanStartedAt>=SCAN_MAX_MS) {
    scanDone=true;
    Serial.printf("SCAN_STOPPED,TIME_LIMIT,EST_%.1f_DEG,%d_STEPS\n",turned,scanSteps);
    return;
  }
  // Look: let the base coast to a stop, then count frames received after that.
  if(now-scanStoppedAt<SCAN_SETTLE_MS) return;
  if(!scanMarked) { scanMarked=true; scanFrameMark=frameId; }
  if(now-scanStoppedAt<SCAN_DWELL_MS || frameId-scanFrameMark<SCAN_MIN_FRAMES) return;
  // Still frames seen and no fire: check the last step actually moved, then step.
  if(scanSteps>0) {
    long moved=labs(long(enc.left-scanStepCount));
    scanStallSteps=moved<SCAN_STALL_COUNTS?scanStallSteps+1:0;
    if(scanStallSteps>=SCAN_STALL_STEPS) {
      scanDone=true;
      Serial.printf("SCAN_STOPPED,NO_WHEEL_MOTION,%d_STEPS; raise SCAN_PWM/SCAN_PULSE_MS or check left encoder\n",
                    SCAN_STALL_STEPS);
      return;
    }
    Serial.printf("SCAN_STEP,%d,LAST_%.1f_DEG,TOTAL_%.1f_DEG\n",scanSteps,
                  moved*SCAN_DEG_PER_LEFT_COUNT,turned);
  }
  ++scanSteps; scanStepCount=enc.left;
  pulseYawSign=scanDir; wheelPulseStarted=now; wheelPulseDuration=SCAN_PULSE_MS;
  wheelPulseActive=true; wheelWaitAfterPulse=true; scanMoving=true;
  driveBaseTurn(scanDir,SCAN_PWM);
}

void servicePhysicalBase() {
  if(practiceAim) { stopBase(); return; }
  if(!trackingSession || mockRun) return;
  uint32_t now=millis();
  if(wheelPulseActive && now-wheelPulseStarted>=wheelPulseDuration) stopBase();
  if(state==SEARCH) { serviceScan(); return; } // wheels move only for the scan here
  uint32_t age=now-lastMeasuredTarget;
  bool currentBearing=haveBearing && age<TRACK_FRESH_MS;
  bool retainedBearing=measuredTargetFrame && age<TURN_RETAIN_BEARING_MS;
  bool finishingPulse=wheelPulseActive && age<TRACK_FRESH_MS;
  bool fresh=targetVisible() && rangeKnown && (currentBearing || retainedBearing || finishingPulse);
  if(!fresh) {
    reportBaseWait(!targetVisible()?"NO_VISIBLE_TARGET":!rangeKnown?"NO_VALID_RANGE":
                  !haveBearing?"NO_FRESH_BEARING":"STALE_OBSERVATION");
    physicalAligned=false; physicalCenteredFrames=0; stopBase(); return;
  }
  if(state!=ALIGN_BASE) { stopBase(); return; }
  float error=bearingDeg;
  if(fabsf(error)<=BASE_TOLERANCE_DEG) {
    if(!haveBearing) { reportBaseWait("CENTRE_NEEDS_FRESH_BEARING"); stopBase(); return; }
    reportBaseWait("ALREADY_CENTRED");
    stopBase();
    if(frameId!=physicalCheckedFrame) {
      if(physicalCenteredFrames==0) physicalCenteredSince=now;
      ++physicalCenteredFrames;
      if(physicalCenteredFrames>=3 && now-physicalCenteredSince>=TURN_SETTLE_MS)
        physicalAligned=true;
    }
    physicalCheckedFrame=frameId; return;
  }
  physicalAligned=false; physicalCenteredFrames=0; physicalCheckedFrame=frameId;
  if(wheelPulseActive) return;
  if(measuredTargetFrame==wheelCommandFrame) { reportBaseWait("NEED_NEW_OBSERVATION"); return; }
  // One bounded pulse per new observation, then wait for an observation received
  // after the coast/settle interval. Never repeatedly pulse from one stale image.
  if(wheelWaitAfterPulse && (now-wheelLastStop<TURN_PAUSE_MS ||
      int32_t(lastMeasuredTarget-wheelLastStop)<int32_t(TURN_PAUSE_MS))) {
    reportBaseWait("SETTLING_AFTER_PULSE"); return;
  }
  int duty=int(fminf(TURN_MAX_PWM,TURN_MIN_PWM+0.7f*fabsf(error)));
  pulseYawSign=error>0?1:-1;
  wheelPulseDuration=uint32_t(fmaxf(TURN_MIN_PULSE_MS,fminf(TURN_MAX_PULSE_MS,10*fabsf(error))));
  wheelPulseStarted=now; wheelPulseActive=true; wheelWaitAfterPulse=true; wheelCommandFrame=measuredTargetFrame;
  driveBaseTurn(pulseYawSign,duty);
  Serial.printf("BASE_TURN,%.3f,%d,%d,%lu_MS\n",error,wheelLeftDuty,wheelRightDuty,
                (unsigned long)wheelPulseDuration);
  lastBaseWaitReason="";
}

// SERVICE FUNCTION: Differential-base simulation; never writes wheel GPIOs.
void serviceMockBase() {
  if(!DEMO_MODE || !mockRun) return;
  uint32_t now=millis();
  float dt=fminf((now-baseUpdatedAt)/1000.0f,0.1f); baseUpdatedAt=now;
  mockLeftSpeed=mockRightSpeed=0;
  if(state==ALIGN_BASE && targetVisible() && haveBearing) {
    float error=baseErrorDeg();
    if(fabsf(error)>BASE_TOLERANCE_DEG) {
      alignedFrames=0; alignedSince=0; mockAligned=false;
      float rate=fmaxf(-MOCK_MAX_TURN_DEG_S,fminf(MOCK_MAX_TURN_DEG_S,2.0f*error));
      float delta=rate*dt;
      if(fabsf(delta)>fabsf(error)) delta=error;
      baseHeadingDeg+=delta;
      // Ideal arc about the idle wheel; real coasting/slip needs camera feedback.
      float travel=fabsf(delta)*(PI/180.0f)*MOCK_TRACK_WIDTH_M;
      if(delta>0) {
        mockRightM+=travel;
        if(dt>0) mockRightSpeed=travel/dt;
      } else {
        mockLeftM+=travel;
        if(dt>0) mockLeftSpeed=travel/dt;
      }
    } else if(frameId!=baseCheckedFrame) {
      if(alignedFrames==0) alignedSince=now;
      ++alignedFrames;
      if(alignedFrames>=2 && now-alignedSince>=BASE_SETTLE_MS) mockAligned=true;
    }
    baseCheckedFrame=frameId;
  }
  if(now-baseReportedAt>=200) {
    baseReportedAt=now;
    float ticksPerM=MOCK_COUNTS_PER_WHEEL_REV/(PI*MOCK_WHEEL_DIAMETER_M);
    Serial.printf("BASE_MOCK,%.3f,%.2f,%.2f,%.4f,%.4f\n",baseHeadingDeg,
      mockLeftM*ticksPerM,mockRightM*ticksPerM,mockLeftSpeed,mockRightSpeed);
  }
}

// SERVICE FUNCTION: Search scanning drives the wheels, so it runs in
// serviceScan() via servicePhysicalBase(); nothing else to do here.
void serviceSearch() {   }

// SERVICE FUNCTION: Run the current state and decide which state comes next.
void serviceStateMachine() {
  if(!startRaw && !startStable) releasedBeforeStart=true;
  if(parking && motionDone()) { parking=false; Serial.println("POST_HOME,PARKED"); }
  // STATE MACHINE: switch-case dispatch.
  switch(state) {

    case WAIT_START:

      if(startButtonPressed()) beginHoming();
      break;

    case HOMING: {
      // Physical: contact latched, overtravel pushed, driver still holding.
      bool homeReady=DEMO_MODE? !homeReleasing :
        (homeContact && homeOvertravel>=HOME_OVERTRAVEL_STEPS && !pulseHigh);
      if(homeReady && switchRaw && switchStable) {
        // Reference 0 = contact point; the nozzle is pressed slightly beyond it.
        position=target=DEMO_MODE?0:-homeOvertravel; homed=true;
        Serial.printf("HOME_CONTACT,OVERTRAVEL_%ld_STEPS\n",homeOvertravel);
        transition(SEARCH);
        aimAt(POST_HOME_ELEVATION_DEG);
        parking=true; // finish this move even if vision changes state
        Serial.println("POST_HOME,LOWERING_TO_FORWARD_HORIZONTAL; wait for movement to finish");
      } else if(!DEMO_MODE && homeReady && !switchRaw && millis()-switchChanged>=HOME_HOLD_LOST_MS) {
        // Pushed and held, yet the switch opened: lever/mount problem, don't loop.
        Serial.println("ERR,HOME_SWITCH_NOT_HELD_AFTER_OVERTRAVEL"); transition(FAULT);
      } else if(elapsed(HOMING_TIMEOUT_MS)) transition(FAULT);
      break;
    }

    case SEARCH:

      if(!mockRun && startButtonPressed()) { beginHoming(); break; }

      serviceSearch();
      // Not homed in BASE_ONLY_TEST, so the nozzle may rest on the limit switch.
      if(!mockRun && !BASE_ONLY_TEST && motionDone() && switchStable) { transition(FAULT); break; }
      if(motionDone() && targetVisible()) transition(CHARACTERIZE);
      break;

    case CHARACTERIZE:

      if(!targetVisible()) transition(SEARCH);
      else if(!rangeKnown) transition(WAIT_RANGE);
      else if(practiceAim && !practiceMeasurementReady()) transition(WAIT_RANGE);
      else if((mockRun || trackingSession) && !baseAligned()) transition(ALIGN_BASE);
      else if(BASE_ONLY_TEST) {
        // Centred on the fire: hold here instead of aiming the (unhomed) turret.
        transition(HOLD_AIM); aimDistanceM=distanceM;
        Serial.printf("BASE_ALIGNED,TEST_HOLD,RANGE_%.3f_M,BEARING_%.2f_DEG\n",distanceM,bearingDeg);
      }
      else transition(targetInRange()?CALCULATE_AIM:DRIVE);
      break;

    case WAIT_RANGE:
      // Stay idle even if camera data goes stale. Only a fresh, valid range can
      // resume characterization/alignment. An explicit no-fire frame can search.
      pump(false); stopMotion();
      if(visionFresh() && !fire) transition(SEARCH);
      // Don't start alignment/aiming until the post-home park move has finished.
      else if(!parking && targetVisible() && rangeKnown && (!practiceAim || practiceMeasurementReady())) transition(CHARACTERIZE);
      break;

    case ALIGN_BASE:
      if(!targetVisible()) transition(SEARCH);
      else if(elapsed(BASE_TIMEOUT_MS)) transition(FAULT);
      else if(baseAligned()) transition(CHARACTERIZE);
      break;

    case DRIVE:

      serviceDrive();
      if(!targetVisible()) transition(SEARCH);
      else if(targetInRange()) transition(CHARACTERIZE);
      break;

    case CALCULATE_AIM:

      if(!targetVisible()) { transition(SEARCH); break; }
      if(!rangeKnown) { transition(WAIT_RANGE); break; }
      if(practiceAim && !practiceMeasurementReady()) { transition(WAIT_RANGE); break; }
      if((mockRun || trackingSession) && !baseAligned()) { transition(ALIGN_BASE); break; }
      if(!targetInRange()) { transition(DRIVE); break; }
      if((!DEMO_MODE || mockRun) && (aimPending || aimSet) && fabsf(distanceM-aimDistanceM)>0.05f) {
        transition(CHARACTERIZE); break;
      }
      if(!aimSet && !aimPending) {
        if(DEMO_MODE && !mockRun && !AIM_ONLY) {
          float angle;
          if(!calculateAngle(distanceM,angle)) { transition(FAULT); break; }
          aimAt(angle); aimSet=true;
        } else {
          if(!CALIBRATED && !mockRun && !AIM_ONLY) { transition(FAULT); break; }
          ++aimRequestId; aimDistanceM=distanceM; aimRequestedAt=millis(); aimPending=true;
          Serial.printf("AIM_REQUEST,%lu,%.4f,%.2f,%.2f\n",
                        (unsigned long)aimRequestId,aimDistanceM,MIN_ANGLE,MAX_ANGLE);
        }
      }
      if(aimPending && millis()-aimRequestedAt>=AIM_TIMEOUT_MS) { transition(FAULT); break; }
      if(aimSet && motionDone()) {
        if(sweepPlanReady) { beginVerticalSweep(); break; }
        // Explicit motor-free mock sessions retain the full simulated shot test.
        if(AIM_ONLY && !mockRun) {
          transition(HOLD_AIM); Serial.println("AIM_COMPLETE,PUMP_DISABLED");
        } else { transition(SHOOT); pump(true); }
      }
      break;

    case HOLD_AIM:
      pump(false);
      if(startButtonPressed()) { beginHoming(); break; }
      if(!targetVisible()) transition(SEARCH);
      else if(!rangeKnown) transition(WAIT_RANGE);
      else if(practiceAim && !practiceMeasurementReady()) transition(WAIT_RANGE);
      else if(trackingSession && !baseAligned()) transition(ALIGN_BASE);
      else if(fabsf(distanceM-aimDistanceM)>0.05f) transition(CHARACTERIZE);
      break;

    case SHOOT:
      if(sweepActive) {
        stopBase(); // no horizontal motion during spraying or dry practice
        if(!visionFresh() || !targetVisible()) { transition(SEARCH); break; }
        if(!rangeKnown) { transition(WAIT_RANGE); break; }
        if(practiceAim && !practiceMeasurementReady()) { transition(WAIT_RANGE); break; }
        if((trackingSession || mockRun) && !baseAligned()) { transition(ALIGN_BASE); break; }
        if(!targetInRange() || fabsf(distanceM-aimDistanceM)>0.05f) { transition(CHARACTERIZE); break; }
        if(elapsed(sweepTimeoutMs)) {
          Serial.println("ERR,VERTICAL_SWEEP,TIMEOUT"); transition(FAULT); break;
        }
        if(motionDone()) {
          pump(false); sweepActive=false;
          if(AIM_ONLY || practiceAim) {
            transition(HOLD_AIM);
            Serial.println("SWEEP_COMPLETE,PUMP_DISABLED");
            Serial.println("AIM_COMPLETE,PUMP_DISABLED");
          } else {
            transition(FIRE_CHECK); Serial.println("SWEEP_COMPLETE,PUMP_OFF");
          }
        }
        break;
      }
      if(!visionFresh() || !fire || !targetInRange() || ((mockRun || trackingSession) && !baseAligned())) transition(FIRE_CHECK);
      else if(elapsed(SHOOT_MS)) transition(FIRE_CHECK);
      break;

    case FIRE_CHECK:

      if(!visionFresh()) { transition(FAULT); break; }
      if(!elapsed(SETTLE_MS)) { checkFrame=frameId; break; }

      if(frameId!=checkFrame) {
        checkFrame=frameId;
        if(fire) { transition(CHARACTERIZE); break; }
        if(!checkSawFrame) { checkSawFrame=true; clearSince=millis(); }
        if(millis()-clearSince>=CLEAR_MS) transition(SEARCH);
      }
      break;

    case FAULT: pump(false); break;
  }
  previousStart=startStable;
}

// SERVICE FUNCTION: Set up the pins and serial connection when the ESP32 starts.
void setup() {
  if(!DEMO_MODE) {
    // Disable before Serial/delay. External EN pull-up still covers reset time.
    pinMode(ENABLE_PIN,INPUT_PULLUP);
    digitalWrite(ENABLE_PIN,HIGH); pinMode(ENABLE_PIN,OUTPUT);
    digitalWrite(ENABLE_PIN,HIGH);
    digitalWrite(RoverPins::WHEEL_STBY,LOW); pinMode(RoverPins::WHEEL_STBY,OUTPUT);
    digitalWrite(PUMP_PIN,LOW); pinMode(PUMP_PIN,OUTPUT);
  }
  Serial.begin(115200);
  delay(1000);
  Serial.println("BOOT CHECK 1: setup started"); Serial.flush();
  if(!DEMO_MODE) {
    // Configure base outputs in standby. TRACK_START still requires Pi opt-in.
    digitalWrite(RoverPins::WHEEL_STBY,LOW); pinMode(RoverPins::WHEEL_STBY,OUTPUT);
    const int wheelPins[]={RoverPins::LEFT_IN1,RoverPins::LEFT_IN2,RoverPins::LEFT_PWM,
                          RoverPins::RIGHT_IN1,RoverPins::RIGHT_IN2,RoverPins::RIGHT_PWM};
    for(int pin:wheelPins) { digitalWrite(pin,LOW); pinMode(pin,OUTPUT); }
    stopBase();
    pinMode(PUMP_PIN,OUTPUT); pump(false);
    pinMode(STEP_PIN,OUTPUT); digitalWrite(STEP_PIN,LOW);
    pinMode(DIR_PIN,OUTPUT); pinMode(ENABLE_PIN,OUTPUT);
    digitalWrite(ENABLE_PIN,HIGH); // WAIT_START never energizes the stepper
    // EXTERNAL INTERRUPT INITIALIZATION: encoder GPIOs.
    MixedEncoders::begin();
    Serial.println("ENCODERS,L_X4_AB_GPIO34_39,R_X1_B_GPIO37; right direction is commanded, GPIO36 ignored");
  }
  Serial.println(DEMO_MODE?"BOOT CHECK 2: actuator setup skipped in demo":
                          "BOOT CHECK 2: PASTED pins; wheel/pump OFF; stepper disabled"); Serial.flush();
  pinMode(HOME_PIN,INPUT_PULLUP);
  Serial.println("BOOT CHECK 3: home input ready"); Serial.flush();
  pinMode(START_PIN,INPUT_PULLUP);
  pinMode(RoverPins::HOME_REQUEST,INPUT_PULLUP);
  Serial.println("BOOT CHECK 4: start input ready"); Serial.flush();
  Serial.println("BOOT CHECK 5: camera-only detection; no analog flame input"); Serial.flush();
  startRaw=startStable=previousStart=(digitalRead(START_PIN)==LOW || digitalRead(RoverPins::HOME_REQUEST)==LOW);
  releasedBeforeStart=!startRaw; startChanged=millis();
  // SOFTWARE TIMER INITIALIZATION.
  entered=millis();
  if(DEMO_MODE) {
    Serial.println("DEMO MODE - actuator outputs disabled. Fire confirmation uses Pi vision.");
    Serial.println("DEMO COMMANDS: SIM_NEAR, SIM_FAR, SIM_CLEAR, SIM_OFF, STOP");
    Serial.println("DEMO STATE: Wait for start");
  }
  else {
    Serial.printf("PHYSICAL AIM TEST; START14/HOME20 LIMIT22 STEP27 DIR33 EN32; MICROSTEPS_%d\n",DRIVER_MICROSTEPS);
    Serial.println(AIM_ONLY?"Pump blocked by AIM_ONLY.":
                   CALIBRATED?"PUMP ENABLED: runs during the upward sweep when Pi uses --allow-pump.":
                   "Pump enabled but CALIBRATED=false: aiming will Fault.");
    Serial.println("Stepper releases between moves; do not move turret by hand after homing.");
  }
  Serial.println("WAIT_START: Pi --align-base starts homing after handshake; physical start button also supported.");
  Serial.printf("FIRETURRET_SCAN: after parking, pivots %s in steps (PWM %d, %lu ms, look %lu ms) up to %.0f deg until fire is seen\n",
                SCAN_DEFAULT_DIR>0?"LEFT":"RIGHT",SCAN_PWM,(unsigned long)SCAN_PULSE_MS,
                (unsigned long)SCAN_DWELL_MS,SCAN_TOTAL_DEG);
  if(BASE_ONLY_TEST)
    Serial.println("BASE_ONLY_TEST: no turret homing or aiming; START -> scan -> align -> hold centred");
}

// SERVICE FUNCTION: Keep checking inputs and running the state machine and motor.
void loop() {
  servicePhysicalBase(); checkSerial(); serviceDemoCamera(); checkStartButton(); checkLimitSwitch(); serviceStateMachine(); serviceMockBase(); servicePhysicalBase(); serviceStepper(); reportVision();
  delay(1);
}
