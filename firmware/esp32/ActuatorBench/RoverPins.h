#pragma once

// Adafruit ESP32 Feather V2 only. Numbers are ESP32 GPIO numbers, not header order.
// Matches the user's tested PASTED wiring. GPIO7/8 require Feather V2.
namespace RoverPins {
constexpr int START=14, HOME=22; // HOME is the physical LIMIT on SDA
constexpr int HOME_REQUEST=20; // SCL button: same start/re-home request as START
constexpr int STEP=27, DIR=33, STEP_ENABLE=32; // active-low DRV8825 enable
constexpr bool HOME_DIR_HIGH=true;
constexpr int LEFT_IN1=19, LEFT_IN2=21, LEFT_PWM=7;
constexpr int RIGHT_IN1=8, RIGHT_IN2=4, RIGHT_PWM=26;
constexpr int WHEEL_STBY=25;
// Set to +1/-1 after the individual wheel bench tests identify chassis-forward.
// Both -1 (2026-11-29): right reversed in the raised-wheel test; left reversed
// because tank turns then drove both wheels the same way (fwd-left / back-right).
constexpr int LEFT_FORWARD_SIGN=-1, RIGHT_FORWARD_SIGN=-1;
static_assert((LEFT_FORWARD_SIGN==1 || LEFT_FORWARD_SIGN==-1) &&
              (RIGHT_FORWARD_SIGN==1 || RIGHT_FORWARD_SIGN==-1), "Wheel signs must be +1 or -1");
// Pump TB6612: AIN1=3.3V, AIN2=GND, PWMA=3.3V. STBY controls on/off.
// External 10k pull-downs on both TB6612 STBY nets; EN has 10k pull-up to 3.3V.
constexpr int PUMP_STBY=13; // also onboard red LED
constexpr int LEFT_ENC_A=34, LEFT_ENC_B=39;
constexpr int RIGHT_ENC_A=36, RIGHT_ENC_B=37;
constexpr int OUTPUTS[]={STEP,DIR,STEP_ENABLE,LEFT_IN1,LEFT_IN2,LEFT_PWM,
                         RIGHT_IN1,RIGHT_IN2,RIGHT_PWM,WHEEL_STBY,PUMP_STBY};
constexpr int INPUTS[]={START,HOME_REQUEST,HOME,LEFT_ENC_A,LEFT_ENC_B,RIGHT_ENC_A,RIGHT_ENC_B};
}
