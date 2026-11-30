# Hardware configuration

Confirmed by the project owner:

- Controller: Adafruit ESP32 Feather V2 (ESP32-PICO-MINI-02).
- Vision computer: Raspberry Pi 5 with Raspberry Pi AI Camera (IMX500).
- RealSense D435i is connected to Pi for measured depth. Preferred design uses
  IMX500 accelerator detections plus D435i depth-only capture. The owner has
  verified IMX500 fire detection and D435i manual depth streaming on Pi, including
  normal-user USB access. Stereo calibration was generated on Pi (AI RMS 0.028,
  RGB RMS 0.066, stereo RMS 0.119 pixels); verify association across working distances.
- Camera arrangement confirmed 2026-11-24: D435i above AI Camera, with 29.9 mm
  (0.0299 m) physically measured centre-to-centre between the D435i RGB lens and
  AI Camera lens. Cameras are reported to point parallel; the D435i browser-view
  centreline was used as an alignment check. Horizontal/fore-aft offsets and final
  mount rigidity remain unmeasured/unconfirmed. Use this as a calibration sanity
  check, not a complete transform. Do not directly substitute it for
  `t_depth_to_ai_m`: D435i RGB and depth origins differ.
- Turret mounting measured 2026-11-29: elevation pivot 140 mm above and 105 mm
  behind the camera; nozzle 84 mm from pivot to exit. RealSense centre is about
  275 mm above ground; target height 300 mm. Entered in
  vision/turret_angle_config.json (offsets assumed measured from the RealSense centre).
- An optional D435i-RGB CPU detector is an alternative, not the preferred pipeline.
  IMU data is not used by the current code.
- NEMA17 controls nozzle elevation. Robot drive motors provide horizontal aiming.
- Turret stepper driver: DRV8825 (STEP/DIR interface).
- Drive: two JGA25-370 brushed geared DC motors, controlled by one TB6612FNG
  module (channel A left, channel B right). This supersedes the earlier DRV8871
  description. A second TB6612FNG module drives the pump in one direction,
  using a single channel; the other channel is unused. Pump rated voltage is
  confirmed as 12 V; rated/starting/stall current remains unknown.
- Wheels: Pololu multi-hub 80 x 10 mm (80 mm nominal diameter), with inserts
  for 3/4 mm shafts. Motor voltage/gear ratio/shaft fit still need confirmation.
- Chassis confirmed by owner: two independently driven DC wheels with a passive
  rear caster for support. Base alignment uses tank turns: both wheels at equal
  PWM in opposite directions per pulse. Both wheel polarities are reversed
  (LEFT_FORWARD_SIGN=RIGHT_FORWARD_SIGN=-1), per the 2026-11-29 turn tests.
  Track width measured 2026-11-30: 224 mm between the wheels' centre lines
  (used by the FireTurretScan 360-degree scan as SCAN_TRACK_WIDTH_M).
- Each drive motor has encoder A/B signals (quadrature). Supply voltage/signal
  levels were initially unknown; owner now confirms 3.3 V compatible A/B levels
  and 12 V wheel motors. Owner specifies 11 pulses/motor revolution and 40:1 gear
  ratio. Assuming full channel cycles, expected x4 decoding is 1760 counts per
  wheel revolution; validate the PPR convention and actual ratio with a marked
  hand-turned wheel. Encoder logic supply rating is separate from motor voltage.
  Owner subsequently measured 2515 and 2522 counts on left marked hand turns;
  WheelEncoderTest V2 defaults left to 2520 and leaves right uncalibrated. Powered
  left test produced an invalid A/B transition; noise/missed-edge cause is not yet
  identified. Do not treat the reported angle from that faulty run as accurate.
  Encoder A/B are feedback inputs to ESP32, separate from TB6612 motor outputs.
- Current decoder: left GPIO34/39 remains x4; failed right A36 is ignored and
  right B37 uses x1 rising-edge counting. Right sign is inferred only during
  commanded movement; manual/coasting pulse direction is unknown. Recalibrate
  right pulses/revolution before using it for distance. See firmware/esp32/ENCODERS.md.
- Start switch: GPIO14 to GND; SCL/GPIO20 is also a start/re-home request.
- Physical turret limit switch: SDA/GPIO22 to NO, GND to COM.
- Flame sensors removed: fire confirmation comes from Pi vision. GPIO34 is now
  reserved for the left encoder A signal, not analog fire sensing.

Upload `firmware/esp32/FireTurret/FireTurret.ino` for integrated control.
Its pin map now matches the user's PASTED hardware test wiring;
see the map below. Integrated physical operation is still to be tested. Demo mode remains enabled
and calibration flags remain off. Upload ActuatorBench for manual physical tests.

Assigned for Adafruit ESP32 Feather V2 (GPIO numbers):

| Function | GPIO |
|---|---|
| Start / home request / physical limit switches | 14 / 20 / 22 |
| DRV8825 STEP / DIR / active-low EN | 27 / 33 / 32 |
| Left wheel AIN1 / AIN2 / PWMA | 19 / 21 / 7 |
| Right wheel BIN1 / BIN2 / PWMB | 8 / 4 / 26 |
| Wheel TB6612 STBY | 25 |
| Pump TB6612 STBY | 13 |
| Left encoder A / B | 34 / 39 |
| Right encoder A / B | 36 / 37 |

Pump module AIN1 and PWMA are tied to 3.3 V, AIN2 to GND; unused channel B
inputs/PWM to GND. Pump control moves from old GPIO32 to GPIO13 (also red LED).
Use external 10k pull-downs on both TB6612 STBY nets, plus a 10k pull-up to 3.3 V
on DRV8825 EN. GPIO7/8 are specific to the Feather V2/PICO module; select that
board when uploading. Encoder signal levels are owner-confirmed as 3.3 V compatible,
but intermittent/missing edges are still under diagnosis; alignment uses vision.
Full-step is the current test setting, matching StepperHomeTest. Check its actual
30-degree movement before integration. EN is HIGH at boot and idle and LOW only
during movement. Owner reports the released turret stays put but can be moved by
hand: never move it after homing without re-homing; no absolute angle sensor exists.
The complete wiring/test procedure is in firmware/esp32/README.md. Identical
RoverPins.h copies are kept in FireTurret and ActuatorBench for standalone upload.
Visual base alignment is implemented with explicit Pi `--align-base` opt-in;
DEMO mode still suppresses outputs. LEFT_FORWARD_SIGN/RIGHT_FORWARD_SIGN must
match the bench-tested wheel directions. Encoder speed control and forward
approach are not implemented; pulse PWM is not a measured speed limit.

The Pi bridge defaults to CPU inference. An optional `--imx500-model` backend
runs the packaged network on the AI Camera. See `vision/raspberry_pi/AI_CAMERA.md`.
The supplied conversion archive has four NMS tensors; model identity, box layout,
and detection accuracy must be verified on the physical camera before use.

Still needed for physical implementation:

- DRV8825 STEP/DIR/enable wiring, microstepping, gearing, direction,
  home angle and mechanical travel limits.
- TB6612FNG IN1/IN2/PWM/STBY wiring, exact JGA25-370 voltage/gear ratio and
  stall current (check against the selected module), encoder specifications,
  measured track width and effective loaded wheel diameter. Confirm whether an
  IMU is available for heading. Nominal wheel diameter is 80 mm.
- Pump model, actual supply and starting/stall current; verify TB6612FNG fixed
  direction and STBY wiring. FireTurret now uses the assigned pump STBY interface.
- Whether the camera is fixed to the chassis or moves with nozzle elevation.
- Nozzle geometry, measured jet speed, and verification of camera depth association.

There is no independent yaw motor or confirmed camera-tilt motor. Do not adopt the
experimental sketch's extra axes or pin map. Future YAW commands must control the
base heading, while elevation aims the nozzle. Heading zero and feedback still
need a defined implementation.
