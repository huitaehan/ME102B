#pragma once
#include <Arduino.h>
#include <stdint.h>
#if defined(ARDUINO_ARCH_ESP32)
#include <soc/soc.h>
#include <soc/gpio_reg.h>
#endif
#ifndef IRAM_ATTR
#define IRAM_ATTR
#endif
#ifndef DRAM_ATTR
#define DRAM_ATTR
#endif

// Kept identical in FireTurret and WheelEncoderTest for standalone Arduino upload.
// Left: A34/B39 x4. Right: B37 rising edges only; GPIO36 is NOT an interrupt input.
// Right signed estimate follows the current motor command, not sensed direction.
// After command removal, raw pulses still count, but their direction is UNKNOWN.
namespace MixedEncoders {
constexpr int LEFT_A=34, LEFT_B=39, RIGHT_A_UNUSED=36, RIGHT_B=37;
DRAM_ATTR static const int8_t transitions[16]={0,1,-1,0,-1,0,0,1,1,0,0,-1,0,-1,1,0};
static volatile int32_t counts[2]={0,0};
static volatile uint32_t badEdges[2]={0,0};
static volatile uint8_t previous[2]={0,0};
static volatile uint32_t rightPulses=0, rightUncommanded=0;
static volatile int64_t rightCommandEstimate=0;
static volatile int8_t rightSign=0;
static bool enabled=false;
#if defined(ARDUINO_ARCH_ESP32)
static portMUX_TYPE mux=portMUX_INITIALIZER_UNLOCKED;
#endif

// Internal, non-inline IRAM functions keep Xtensa literal pools with their code.
// External-linkage inline IRAM functions can emit COMDAT literals into flash
// on ESP32 core 3.x, producing "dangerous relocation: l32r" at link time.
static uint8_t IRAM_ATTR readPair(int a,int b) {
#if defined(ARDUINO_ARCH_ESP32)
  uint32_t levels=REG_READ(GPIO_IN1_REG);
  return uint8_t((((levels>>(a-32))&1)<<1)|((levels>>(b-32))&1));
#else
  return (digitalRead(a)==HIGH?2:0)|(digitalRead(b)==HIGH?1:0);
#endif
}
static void IRAM_ATTR leftISR() {
#if defined(ARDUINO_ARCH_ESP32)
  portENTER_CRITICAL_ISR(&mux);
#endif
  uint8_t state=readPair(LEFT_A,LEFT_B), old=previous[0];
  counts[0]=int32_t(uint32_t(counts[0])+transitions[(old<<2)|state]);
  if((old^state)==3) ++badEdges[0];
  previous[0]=state;
#if defined(ARDUINO_ARCH_ESP32)
  portEXIT_CRITICAL_ISR(&mux);
#endif
}
static void IRAM_ATTR rightISR() {
#if defined(ARDUINO_ARCH_ESP32)
  portENTER_CRITICAL_ISR(&mux);
  bool high=(REG_READ(GPIO_IN1_REG)>>(RIGHT_B-32))&1;
#else
  bool high=digitalRead(RIGHT_B)==HIGH;
#endif
  if(high && !previous[1]) {
    ++rightPulses; counts[1]=int32_t(rightPulses); // legacy bench raw-count view
    if(rightSign) rightCommandEstimate+=rightSign;
    else ++rightUncommanded;
  }
  previous[1]=high?1:0;
#if defined(ARDUINO_ARCH_ESP32)
  portEXIT_CRITICAL_ISR(&mux);
#endif
}
static inline void setRightCommand(int sign) {
#if defined(ARDUINO_ARCH_ESP32)
  portENTER_CRITICAL(&mux);
#endif
  rightSign=sign>0?1:sign<0?-1:0;
#if defined(ARDUINO_ARCH_ESP32)
  portEXIT_CRITICAL(&mux);
#endif
}
struct Snapshot {
  int32_t left;
  uint32_t leftBad, rightRaw, rightUnknown;
  int64_t rightEstimate;
  int rightDirection;
};
static inline Snapshot snapshot() {
#if defined(ARDUINO_ARCH_ESP32)
  portENTER_CRITICAL(&mux);
#endif
  Snapshot result={counts[0],badEdges[0],rightPulses,rightUncommanded,rightCommandEstimate,rightSign};
#if defined(ARDUINO_ARCH_ESP32)
  portEXIT_CRITICAL(&mux);
#endif
  return result;
}
static inline void reset() {
#if defined(ARDUINO_ARCH_ESP32)
  portENTER_CRITICAL(&mux);
#endif
  counts[0]=counts[1]=0; badEdges[0]=badEdges[1]=0;
  rightPulses=rightUncommanded=0; rightCommandEstimate=0; rightSign=0;
  previous[0]=readPair(LEFT_A,LEFT_B);
  previous[1]=(readPair(RIGHT_B,RIGHT_B)&1);
#if defined(ARDUINO_ARCH_ESP32)
  portEXIT_CRITICAL(&mux);
#endif
}
static inline void begin() {
  if(enabled) return;
  pinMode(LEFT_A,INPUT); pinMode(LEFT_B,INPUT); pinMode(RIGHT_B,INPUT);
  reset();
#if defined(ARDUINO_ARCH_ESP32)
  attachInterrupt(digitalPinToInterrupt(LEFT_A),leftISR,CHANGE);
  attachInterrupt(digitalPinToInterrupt(LEFT_B),leftISR,CHANGE);
  attachInterrupt(digitalPinToInterrupt(RIGHT_B),rightISR,CHANGE);
#endif
  enabled=true;
}
}
