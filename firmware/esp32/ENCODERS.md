# Mixed wheel encoder mode (current wiring)

Left uses A=GPIO34/A2 and B=GPIO39/A3 with x4 quadrature decoding. Right uses
only B=GPIO37: one count per LOW-to-HIGH transition, or x1 pulses per cycle.
The broken right A=GPIO36/A4 is not attached to an interrupt and does not enter
the right decoder. Its raw level is still available in the bench WATCH diagnostic.
Do not move encoder wiring with USB or motor power connected.

MixedEncoders.h is kept identical inside FireTurret and WheelEncoderTest, so
each sketch uploads independently in Arduino IDE. Both use atomic snapshots
and ESP32 critical sections. The left ISR samples both A/B pins at once; the
right ISR reads only GPIO37. Both RB changes are observed to recognize a rising
edge and suppress duplicate callbacks; falling edges are not counted.

The IRAM interrupt functions use internal linkage and are not declared inline.
With ESP32 core 3.3.11, external-linkage inline IRAM functions produced misplaced
literal pools and the linker error "dangerous relocation: l32r: literal placed
after use". Both standalone headers contain the fix. The real ESP32 compiler/ELF
linker was checked against installed core 3.3.11 and cached Arduino core objects:
WheelEncoderTest and FireTurret both linked, and an isolated old-inline-header
regression reproduced the original failure. No firmware was uploaded by that check.
The reusable checker is tests/check_esp32_encoder_link.py; it creates outputs in
an isolated temporary directory and leaves the IDE build files untouched.

Right feedback has two separate values:

- Raw pulse count: includes powered rotation, hand movement and coasting. It is
  unsigned travel information, not independent measurement of direction.
- Command-direction estimate: adds/subtracts pulses only while a right motor
  command is active. Direction is inferred from that command, not from the shaft.
  When the command ends, further pulses are counted as unknown-direction pulses.

No single-channel signal can verify backward motion, reversal, missed edges,
chatter or slip. BAD_R is not a quadrature health check in this mode. Left bad
A/B transitions still stop normal left-wheel bench tests. The right bench test
still has timeout/no-progress limits, but cannot detect an invalid A/B transition.

## Calibrate the new right count scale

The old right x4 count value is NOT usable. Right CPR defaults to zero/unmeasured.
Left keeps its approximate owner-measured 2520 x4 counts/revolution. No theoretical
right CPR is substituted. Leave stepper/pump power off and raise the wheels.
Upload WheelEncoderTest/WheelEncoderTest.ino using Adafruit Feather ESP32 V2.
Reconnect ESP32 to Pi, then in Pi SSH:

```bash
cd ~/ME102B
.venv/bin/python -m serial.tools.miniterm /dev/ttyACM0 115200 --eol LF --echo
```

Press ESP32 Reset and confirm WHEEL ENCODER TEST V6. Send individually:

```text
ENCODERS
CAL,R
```

Mark the tyre. Now turn the RIGHT wheel exactly one full revolution by hand,
continuously in one direction, then stop and send:

```text
READ
CAL_DONE
```

Do not send CAL_DONE until the physical revolution is complete. Reversing during
hand calibration adds pulses in both directions and invalidates the one-revolution
measurement. Repeat the measurement to check consistency. CPR_MEASURED,R,..._X1_B
is the new right count scale. Calibration is RAM-only; retain the reported value
and re-enter CPR,R,<measured_value> after a reset, or update the bench default only
after verifying it. Hand pulses do not acquire a guessed sign.

After valid calibration, send ARM,R then REV,R,1 to try one powered wheel turn,
or ARM,R then JOG,R,1,50 for a short encoder-monitored test. Wait for DONE and
SETTLED before further commands. STOP or ! disables outputs. A finite pulse path
does not guarantee exact wheel angle after coasting.

## Main firmware

Re-upload FireTurret to return to camera operation; uploading the wheel test
replaces it. FireTurret now starts mixed encoder monitoring in physical mode and
prints ENCODER,L_X4_...,L_BAD_...,R_B_X1_...,R_CMD_EST_...,R_UNKNOWN_DIR_....
Its right command estimate uses chassis-forward signs from RoverPins.h. Bench
signs refer to the selected electrical direction until chassis polarity is verified.

Normal base alignment remains camera-guided pulses. These readings do not enable
encoder-based speed regulation, odometry or forward approach. Main firmware has
no calibrated right distance conversion yet; the new CPR must be measured first.
