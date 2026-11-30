# ESP32 rover and turret

## Owner's original hardware menu comparison

`HardwareMenuComparison/HardwareMenuComparison.ino` contains the complete first
sketch from the latest owner attachment. The duplicated, truncated second copy
was removed; startup now disables EN32 and both driver standbys before other
GPIO setup. Other menu behavior is retained for a controlled comparison. Select
Adafruit Feather ESP32 V2; use only the pasted pin map, not older RoverPins.
This copy has not been compiled for the physical board in this workspace.

Upload, open serial at 115200, then select **7** for hand-turn encoder readings.
Turn one wheel slowly at a time; any typed key exits the test. No motor test is
started by option 7. Counts use channel A CHANGE only (x2), so do not compare
them directly with WheelEncoderTest's x4 CPR. With healthy signals left should
roughly match half the x4 measurement (~1260 per wheel revolution), but the
right channel B issue must be resolved before interpreting right CPR.

For independent right B reading, enter **p**, wait for the submenu prompt, then
**18** (ENC_R_B, GPIO37). Slowly turn the right wheel and observe LOW/HIGH.
Any key exits this reading; **b** returns to the main menu. Repeated LOW during
a full slow rotation agrees with WATCH,R finding no right B transitions.
The 250ms menu polling can miss edges; stop at several wheel positions to inspect
states. Prefer WATCH for totals. Timed wheel menu options do not stop on invalid
quadrature feedback or command one measured revolution; apparent motor success
with the old menu does not establish accurate encoder positioning.

## One wheel revolution with encoder feedback

**Current V6 mode:** left GPIO34/39 uses x4 quadrature; right GPIO37 B uses x1
rising-edge counting because right A36 is faulty. Recalibrate right CPR with
CAL,R / one continuous hand revolution / CAL_DONE. Do not reuse right x4 CPR.
Raw right pulses are separate from the command-signed estimate; coasting/hand
direction is unknown. See [current mixed encoder instructions](ENCODERS.md).
The older x4-on-both-wheels diagnostic history below is not the V6 right decoder.

### No-meter input monitor (V5)

For zero counts after a claimed right hand-turn, V5 adds an independent raw GPIO
monitor. Upload V5, then send ENCODERS, ZERO and WATCH,R. Slowly turn the right
wheel continuously by hand during the next ten seconds. The sketch samples both
A/B pairs using digitalRead and reports transitions/state masks separately from
interrupt count deltas. Motors, pump and NEMA17 remain disabled. New motion/ARM
commands are blocked while monitoring. STOP or ! cancels it.

Paste the final WATCH_END line. Right A/B transition totals greater than zero
show the selected pins receive changing levels; totals staying zero indicate
no observed signal at those pins (check supply, wiring or whether the motor shaft
actually turns). A nonzero interrupt delta also shows the counter receives edges.
Raw transitions with zero net interrupt delta can be back-and-forth movement or
an interrupt/sampling issue; turn continuously in one direction to distinguish
them. Changes only on the left channel indicate the wheel/channel labels need
checking. State mask 0xF means all four A/B combinations were observed, not proof
of correct electrical levels or glitch-free feedback. Poll totals are diagnostic,
not accurate CPR, because polling/printing may miss edges. No photo or multimeter
is required for this check, but it cannot prove supply voltages or signal quality.

### Fixed-PWM comparison (V4)

The left motor-only pulse at PWM50/200ms visibly moved the wheel with 261 net
counts and BAD_L=0. Ramped REV subsequently stopped at 31 counts with one invalid
transition. This does not establish causation, but motivates a controlled
comparison. Upload V4 and use ARM,L then JOG,L,1,50 for an 800ms fixed-duty jog.
If its feedback is clean, use ZERO, ARM,L, REV,L,1,50 for a one-revolution target.
The optional fourth field selects fixed PWM30..60 instead of ramp/taper. Unlike
MOTOR, every encoder check, progress watchdog, count target and timeout remains
active. Fixed duty is not fixed RPM; inertia can cause overshoot, so inspect the
marked tyre and SETTLED report. A repeated fault still requires signal/wiring
diagnosis, not disabling feedback checks. Legacy three-field commands retain
their original ramp behavior. STOP or ! aborts all modes.

### Independent motor-only diagnostic (V3)

If powered encoder faults stop a jog before movement is visible, use this bounded
test to separate motor drive from feedback. It needs no photo or multimeter.
Upload the current WheelEncoderTest (startup must say V3). Use the pasted wiring
below; NEMA17 EN32 stays HIGH, pump STBY13 stays LOW. Lift the wheels and put a
visible mark/tape on the tyre. Keep motor power disconnected during upload.
Restore the verified motor supply only for the test. In serial monitor, send
one line at a time:

```text
ARM_MOTOR,L
MOTOR,L,50,200
```

This is an explicitly motor-only pulse at 50/255 duty (~20%) for 200 ms, not a
wheel-position test. It intentionally does not stop on invalid/missing encoder
feedback, allowing the motor path to be observed independently. It cannot exceed
60/255 duty or 200 ms, requires matching ARM_MOTOR before each run, and always
coasts/disarms at completion. STOP or ! stops it sooner. It does not override the
normal JOG/REV protections, cannot run both wheels at once and makes no angle claim.
It works even without ENCODERS enabled; if enabled, raw counts/errors are printed
only as diagnostics. Do not infer successful movement from the raw count alone.

Wait for DONE and SETTLED. Watch the tyre mark rather than relying on sound:
visible movement indicates the motor path works at that duty; a hum without
movement can be insufficient starting torque, a stall or a drive/power fault;
silence/no movement can also be a supply/control fault. A low-duty failed start
does not prove the motor is faulty. If it hums, stalls or the driver heats,
stop and disconnect power; do not repeatedly pulse or raise duty blindly.
No motor-only test can establish electrical voltages/current without instruments.
Use ARM_MOTOR,R and MOTOR,R,50,200 to test the right wheel separately later.

Upload `WheelEncoderTest/WheelEncoderTest.ino` with **Adafruit ESP32 Feather V2**
selected. This standalone sketch uses the owner's PASTED pin map (left
IN1/IN2/PWM=19/21/7, right=8/4/26, wheel STBY=25, pump STBY=13 and stepper
EN=32). GPIO7/8 usage is specific to this Feather/PICO package; do not use this
map on a generic ESP32 board. It holds pump OFF and NEMA17 EN HIGH at boot and
through wheel tests. A 10k external stepper EN pull-up is still needed at reset.

Owner confirms wheel motors use 12 V and A/B levels are suitable for 3.3 V ESP32
inputs. Encoder A/B connections are left=34/39 and right=36/37, with common GND.
Encoder supply must follow its specification, not the 12 V motor supply. These
input-only pins have no internal pull-ups; use external 3.3 V pull-ups only if
the encoder's output circuit requires them. Verify motor stall current against
the TB6612 carrier and lift wheels before any powered run.

The owner specifies 11 pulses per motor revolution and a 40:1 gearbox. Assuming
11 means full cycles per channel, there are 11*40=440 cycles per wheel revolution.
This sketch interrupts on both edges of A AND B (x4), so its starting target is
**1760 counts per wheel revolution**, not 440 or the old A-only-CHANGE 880 count.
That nominal value disagreed with the owner's two left hand-turn readings of
2515 and 2522. Version V2 therefore starts left CPR at **2520** (measured
approximation) and right at **0**, blocking right REV until independently
calibrated. READ, DONE and SETTLED show the active CPR. V2 samples A/B from one
GPIO input-register snapshot rather than separate digitalRead calls. It still
stops on any invalid transition; after such a fault it reports no valid angle
estimate, rather than treating corrupted counts as an accurate wheel position.
Verify the PPR convention and approximate gearbox ratio with a marked tyre:

```text
ENCODERS
ZERO
```

With motor power OFF but encoder logic powered correctly, turn the left marked
wheel exactly one revolution by hand, then send READ. Current measured left
expectation is about L_2520 or L_-2520, with BAD_L_0; the right count should remain near zero. Repeat
ZERO and the same check for the right wheel. Increasing counts in one direction
and decreasing counts on reversal checks the A/B decoder. Zero counts or invalid
transitions must be fixed before motor tests. If the measured count differs,
send CAL,L, rotate exactly one marked revolution, then CAL_DONE; repeat CAL,R.
These commands learn absolute counts per actual wheel revolution without guessing
whether the manufacturer's PPR is x1, x2 or x4. Calibration lasts until reset.

After checking feedback, enable the verified 12 V motor supply. From Arduino
Serial Monitor (115200, Newline) or Pi miniterm, send one test at a time:

```text
ARM,L
REV,L,1
```

Wait for both DONE and SETTLED, then test the right wheel:

```text
ARM,R
REV,R,1
```

REV selects ONE full wheel revolution, not a 360-degree rover turn. A final -1
instead of 1 reverses electrical motor direction. Optional JOG,L,1 is an 800 ms
short test, not a full revolution. PWM ramps from 30/255 up to at most 60/255,
then reduces near the target. This is reduced duty, not a calibrated RPM limit.
Clean hand-turn counts followed by powered-run invalid transitions can indicate
electrical noise, a missing edge or weak signal levels; it is not proof of a
particular fault. Check common ground, separate encoder wiring from motor leads,
and motor/logic decoupling. Encoder output type determines whether external
3.3 V pull-ups are needed; do not guess or connect pull-ups to 12 V. Brushed-motor
noise suppression guidance is available from
[Pololu](https://www.pololu.com/docs/0j15/9). Fix feedback and try a short JOG
before another REV. Negative counts alone are valid direction information.
It stops/disarms on reaching the encoder target, invalid edges, missing progress
for 1 s, a 25 s timeout, STOP, ! or invalid commands. Coasting can cause overshoot;
SETTLED reports counts and estimated angle/error 500 ms after disabling outputs.
Do not interpret DONE as proof that the tyre stopped at exactly 360 degrees.
Motor power stays off during hand calibration; pump and NEMA17 remain disabled.

Close the camera bridge and other serial owners before using Pi miniterm:

```sh
.venv/bin/python -m serial.tools.miniterm /dev/ttyACM0 115200 --eol LF --echo
```

This sketch runs directly on ESP32 after upload; transferring files with Git does
not upload firmware. STOP + Enter disables all outputs; ! aborts immediately
(press Enter afterwards). Ctrl+] exits miniterm. The integrated rover controller
still uses visual alignment, not this test's encoder position loop.

## Focused NEMA17 home then 30-degree test

Upload `StepperHomeTest/StepperHomeTest.ino` for this test. It is a standalone
sketch with no camera or Pi solver. Version V2 drives EN HIGH at the start of
setup, before serial, and keeps it HIGH whenever not executing a motion phase.
The pasted hardware menu uses a different pin map from FireTurret/ActuatorBench;
do not mix those maps. Its pasted second copy is truncated/duplicated and must
not be appended to another sketch. Its old stepper menu runs a revolution each
way without checking a reference switch; it does not perform this homing test.

The owner's HOME control requests homing/idle, while LIMIT detects the physical
reference. This serial test uses LIMIT, not the HOME request button. The default
startup profile is pasted wiring, confirmed by `PINS,PASTED`: STEP=27, DIR=33, active-low EN=32, reference
LIMIT=22 (SDA); wheel STBY=25 and pump STBY=13 stay LOW. The separate HOME
request control on SCL/20 is not needed here. If actually still using the earlier
wiring, change `USE_EARLIER_PIN_MAP=true` in the sketch and re-upload before
supplying motor power: STEP=25, DIR=27, EN=22, LIMIT=33, wheel STBY=4,
pump STBY=13. PINS,EARLIER then confirms that profile. Runtime profile changes
are rejected so an unconfigured EN is never left floating while waiting for input.
Main rover sketches retain
the earlier mapping pending confirmation of the complete rewiring.

Connect the reference switch COM to GND, NO to the selected LIMIT GPIO. Verify
DRV8825 RESET/SLEEP, power/decoupling and current limit. Set MICROSTEPS and
GEAR_RATIO at the top of the sketch to match the hardware; default is 200 full
steps/revolution, full-step MODE wiring, 1:1 drive. Verify HOME_DIR_HIGH makes
the first approach move toward the switch; STOP or ! aborts if direction is wrong.
With all power disconnected, add a 10k resistor from DRV8825 EN/ENBL to ESP32
3.3 V. Keep GPIO32 connected to EN for the pasted profile and connect common GND;
EN must not be tied to GND. This external pull-up is necessary while ESP32 resets
or has not booted. Firmware cannot guarantee that interval. Use external STBY
pull-downs on wheel/pump drivers too. See the
[DRV8825 enable defaults](https://www.pololu.com/product/2133).
After STOP, measure at the actual driver EN pin to GND: it should be approximately
3.3 V with ESP32 USB powered and motor power disconnected. Continued shaft locking
after STOP indicates a wiring/driver issue; do not rely on reflashing to fix it.
Wheel/pump power can remain unplugged.

After upload, open Arduino Serial Monitor at 115200 baud, Newline, or Pi miniterm
with the vision program closed. Send individually:

```text
PINS,PASTED
ARM
STATUS
```

Manually press/release LIMIT and confirm SWITCH,PRESSED/RELEASED before motion.
Then send `HOME30`. It releases an initially pressed switch, seeks home, backs
off, approaches slowly for a second contact, establishes the 90-degree reference,
then commands 30 degrees AWAY from home (about 60-degree absolute elevation).
This is not an absolute 30-degree elevation command. Approach stops immediately
on raw contact while stable-contact debounce completes. Phase travel/time limits
catch never-pressed and stuck switches. The final move also requires switch release.

At full step the request rounds to 17 pulses = 30.6 degrees, ending at 59.4-degree
elevation. At 1/16 microstepping it rounds to 267 pulses = 30.0375 degrees. Gear
ratio changes these counts. DONE reports commanded movement, not encoder-measured
position. Version V2 disables the driver immediately at completion, invalidates
the open-loop home reference, and prints DRIVER_DISABLED rather than HOLDING.
ARM alone also leaves the driver disabled. Support the mechanism if it can fall
when torque is removed. Re-home every test; a released stepper has no verified
position. Motion phases still energize the coils and need a properly set current limit.
No automatic motion occurs at reset and no wheel/pump test is started.

Send `STOP` + Enter (or `!` for an immediate serial abort) to stop. Re-ARM before
another run. The board only follows the scripted home and pulse counts: verify
physical direction, switch operation and actual angle with the mechanism.

Use `ActuatorBench/ActuatorBench.ino` for the first physical wheel, pump and
stepper tests. Use `FireTurret/FireTurret.ino` for vision integration afterwards.
Select **Adafruit ESP32 Feather V2** in Arduino IDE, not the older HUZZAH32.
The sketches include identical local `RoverPins.h` files so each Arduino sketch
folder can be copied/uploaded independently. Keep those two headers synchronized.

FireTurret has no analog flame verification, thresholds or ADC reads. Fire input
comes from Pi vision. `SensorDemo`, `DEMO.md` and the root `ESP32 State Machine.ino`
are historical references with different pin maps; do not upload them for this test.
FireTurret still defaults to DEMO_MODE=true.
FireTurret also defaults to AIM_ONLY=true: physical-mode elevation may move after
homing, but pump output is interlocked off and aiming ends in Hold aim (11).
With the new VERTICAL_SWEEP_V1 protocol, it prepositions to a lower elevation
with pump off, then executes an upward NEMA pass in state 6 before Hold aim.
The default is +/-5 degrees around the solved elevation at 5 degrees/second,
clipped to -30..85 degrees. Wheels stay stopped throughout the sweep; AIM_ONLY
and practice mode run it dry. See [vertical sweep integration](../../vision/VERTICAL_SWEEP.md)
for protocol, configuration and wet-run interlocks.
Pi --align-base now automatically starts physical homing after its camera and
tracking setup, using PHYSICAL_START_V1 and an acknowledged START command. The
removed home-request button is not needed; --wait-for-start restores manual mode.
The GPIO22 physical limit switch remains required. Reset ESP32 between runs.
The new calculator is selected on Pi with `--turret-config vision/turret_angle_config.json`.
Keep this mode for the provisional example geometry. Match DRIVER_MICROSTEPS
to DRV8825 MODE wiring before setting TURRET_DEMO_MODE=false for real step pulses.
ActuatorBench is a separate manual
physical-output sketch: boot is disarmed, and every test needs an explicit ARM.
It never homes, searches or fires automatically. No camera image is needed.

## Assigned wiring

These are GPIO numbers, not header positions. FireTurret and ActuatorBench now
match the user's PASTED hardware-menu and StepperHomeTest wiring.
[Adafruit pinout](https://learn.adafruit.com/adafruit-esp32-feather-v2/pinouts).

| Device signal | ESP32 GPIO | Feather label / note |
|---|---:|---|
| Start switch to GND | 14 | D14 |
| Additional start/re-home request to GND | 20 | SCL; FireTurret only |
| Physical limit NO to GPIO, COM to GND | 22 | SDA |
| DRV8825 STEP | 27 | D27 |
| DRV8825 DIR | 33 | D33 |
| DRV8825 EN (active low) | 32 | D32; 10k pull-up to 3.3 V |
| Wheel TB6612 AIN1 | 19 | MO |
| Wheel TB6612 AIN2 | 21 | MI |
| Wheel TB6612 PWMA | 7 | RX |
| Wheel TB6612 BIN1 | 8 | TX |
| Wheel TB6612 BIN2 | 4 | A5 |
| Wheel TB6612 PWMB | 26 | A0 |
| Wheel TB6612 STBY | 25 | A1; add 10k pull-down to GND |
| Pump TB6612 STBY | 13 | D13; add 10k pull-down to GND; shares red LED |
| Left encoder A / B | 34 / 39 | A2 / A3; reserved inputs |
| Right encoder A / B | 36 / 37 | A4 / D37; reserved inputs |

Input-only pins are used for encoder feedback, freeing output pins for actuators.
GPIO7/8 require the Feather V2/PICO pin map. Direction inputs can change during boot, so both
TB6612 STBY lines must remain low until commanded. Add an external 10k pull-up
from DRV8825 EN to 3.3 V to keep the stepper disabled during reset. Check driver
module jumpers/pull-ups; a module tying STBY high must be changed before using
this map. Do not use onboard NeoPixel, flash, USB serial or battery-sense pins.

### Wheel driver: TB6612 #1

Connect left motor power leads to AO1/AO2; right motor leads to BO1/BO2.
Use the seven control connections above. VCC is 3.3 V logic; VM is the separate
wheel-motor supply at the motor's rated voltage. Grounds must be common.
Positive/negative test commands are electrical direction only; establish each
wheel's actual chassis-forward direction with its wheels lifted.

Encoder A/B are NOT the motor power wires and do not connect to the TB6612
outputs. Leave encoders disconnected for these first tests. Their supply/output
voltage must be confirmed before connection to 3.3 V ESP32 inputs. Input-only
GPIO34/39/36/37 have no internal pull-ups; use external 3.3 V pull-ups only if the
encoder output type requires them. Counts/gear ratio are still uncalibrated.

### Pump driver: TB6612 #2

The pump is rated 12 V. Connect it to AO1/AO2, VM to the appropriate 12 V supply,
VCC to 3.3 V and common GND. Fixed-forward wiring saves three ESP32 pins:

| Pump-module input | Connection |
|---|---|
| AIN1 | 3.3 V |
| AIN2 | GND |
| PWMA | 3.3 V |
| STBY | GPIO13 with external 10k pull-down |
| BIN1 / BIN2 / PWMB | GND; channel B unused |

GPIO13 HIGH runs the pump at full supplied voltage; LOW disables it. There is no
pump reversal or speed control. FireTurret's pump service now uses this same STBY
interface. Do not reuse its old GPIO32 connection. Confirm pump starting/stall
current and wheel motor voltage/stall current before applying actuator power;
the TB6612's advertised 3.2 A is a brief peak, not sustained capability.
[Toshiba datasheet](https://toshiba.semicon-storage.com/info/datasheet_en_20141001.pdf?did=10660).
Use the pump's required fluid/priming conditions; do not assume dry running is OK.

### Stepper driver: DRV8825

STEP/DIR/EN use the table above. Connect each identified motor coil pair to its
own A or B output pair. Set driver current limit for the actual motor and carrier
sense resistors before testing. Connect RESET and SLEEP to 3.3 V; set MODE0/1/2
all LOW for a full-step bench test. VMOT uses a suitable separate motor supply,
with common GND and the carrier's required decoupling. Never rewire a powered
stepper. Verify the actual module pin labels/orientation.
[Pololu driver guide](https://www.pololu.com/product/2133).

Initially uncouple the stepper from the turret linkage or ensure clear mechanical
travel. The bench sends pulse counts, not calibrated angles, and does not home.
It stops/rejects movement if the home switch reads pressed, in either direction;
release the switch before another test. Start switch is not needed in bench mode.

## Run the manual actuator bench

1. Wire with motor power off; verify the power and current requirements above.
2. Upload `ActuatorBench/ActuatorBench.ino` from laptop Arduino IDE. If the ESP32
   is attached to Pi, either temporarily attach it to the laptop to upload and
   return it to Pi, or use your already configured Pi upload method. Git transfers
   files but does not flash the ESP32. Keep both `.ino` and `RoverPins.h` together.
3. Lift the wheels. Power/test one actuator supply at a time initially. Stop the
   Pi bridge and close other serial clients, then run this in the **Pi SSH shell**:

```sh
cd ~/ME102B
.venv/bin/python -m serial.tools.miniterm /dev/ttyACM0 115200 --eol LF --echo
```

Type the following **inside miniterm** (or Arduino Serial Monitor at 115200 baud,
Newline). Wait for DONE after each test; completion automatically disarms:

```text
CAPS
STATUS
ARM,L
TEST,L,60,500
ARM,L
TEST,L,-60,500
ARM,R
TEST,R,60,500
ARM,R
TEST,R,-60,500
ARM,PUMP
PUMP,300
ARM,STEPPER
STEP,20
ARM,STEPPER
STEP,-20
STOP
```

Run these individually, observing each result; do not paste the whole sequence
before checking wiring/direction. `DONE,L,COAST,DISARMED` means the timed command
finished, not that an encoder confirmed rotation. `DONE,STEPPER,STEPS_SENT,DISARMED`
means pulses were emitted, not that the motor reached a measured angle.

Wheel PWM is limited to magnitude 80/255; wheel/pump pulses are limited to 1000 ms.
Stepper commands are limited to 50 pulses at a nominal 5 ms interval, 5 us high,
with a one-second timeout. Busy commands cannot extend the active test. STOP or
an invalid command disables all actuators and disarms. TB6612 standby coasts;
it does not actively brake wheels. During wheel PWM, the driven channel uses
short-brake PWM and the idle channel is configured high impedance.

Exit miniterm with **Ctrl+]**, not Ctrl+C. No camera program should be running
for this test. `WheelBench` is an older wheel-only configurable test; prefer
ActuatorBench for this pin map and all three actuator types.

After direction tests, connect verified encoder signals, measure counts per wheel
revolution and track width, implement measured turns, then return to vision.
Physical visual turning is available with Pi `--align-base` (see root README).
Set the header's LEFT_FORWARD_SIGN and RIGHT_FORWARD_SIGN after bench direction
tests. Turning is a tank (pivot) turn: a left turn drives the right wheel forward
and the left wheel backward at equal PWM, and a right turn the reverse, ideally
spinning in place. The forward mapping requests equal logical PWM
on both wheels, but automatic forward approach remains disabled.
Turning uses 45-65/255 PWM in 100-200 ms pulses separated by fresh visual
feedback and at least 300 ms coast; PWM is not encoder-controlled speed. Freshness
is 500 ms; +/-3-degree alignment must hold across three frames spanning 600 ms.
Forward approach and encoder speed control remain unimplemented. The nominal
wheel diameter is 80 mm; mock track width/counts remain examples.

## Before automatic operation

Confirm actual pin assignments, pump polarity, HOME_DIR_HIGH, STEPS_PER_DEGREE
(including microstepping/gearing), MIN_ANGLE/MAX_ANGLE and usable distance range.
Home is 90 degrees above horizontal. The start button begins homing toward the
limit switch, with a 15-second timeout, then back-off to MAX_ANGLE (default 85).
A start button held at boot must be released and pressed again. A new press in
Search starts re-homing; the home switch itself cannot start operation.
Serial START is disabled unless ALLOW_SERIAL_START is explicitly enabled.
Motion completion uses commanded steps; acceleration and stepper feedback are
not implemented. Verify travel and missed-step behavior on hardware.

Measure water-jet speed and nozzle/pivot/target geometry for the Pi solver;
set CALIBRATED=true only after controlled calibration. Physical aiming requests
an angle from Pi and waits up to three seconds for a matching valid response.
The ideal projectile model does not account for breakup, pressure changes or drag.
Horizontal aiming can use the opt-in physical visual alignment service; it still
needs wheel polarity/PWM testing on hardware. Do not enable physical outputs
merely to run a mock test. The rear caster is passive and has no control signal.

## Camera bridge

The Pi owns both cameras and serial. Use the integrated `main.py` command and
calibration described in the root README and
[AI_CAMERA.md](../../vision/raspberry_pi/AI_CAMERA.md).
The preferred pipeline is IMX500 accelerator detection plus calibrated D435i
depth; legacy CPU YOLO / assumed-flame-height modes are optional alternatives.
Close all other camera and serial clients first.

`FIRE` carries detection, horizontal distance in metres and confidence.
Mock `TARGET` additionally carries sequence number and relative bearing.
`CAPS` advertises `RANGE_WAIT_V1`: depth-enabled bridges require this capability.
`RANGE_UNKNOWN` means fire exists but range is unavailable. It cancels pending
aiming, invalidates the old range/bearing, stops motion and turns the pump off.
Active operation enters Wait for valid distance (10). It cannot bypass Wait for
start, Homing or Fault. Fresh valid range resumes Characterize; fresh no-fire
returns to Search. Camera silence while waiting leaves outputs stopped.
Actual capture/serial failure and STOP still latch Fault; reset before restarting.

Status now prints every 500 ms as:

```text
VISION,<fire 0/1>,<range-known 0/1>,<camera-fresh 0/1>
```

It replaces the removed analog `FLAME` report. Stale values do not authorize
shooting. The controller does not persistently identify a particular flame.

## FireTurretScan: 360-degree search scan

`FireTurretScan/FireTurretScan.ino` is FireTurret plus a search scan; the Pi
command is unchanged (`main.py ... --align-base`). Upload one sketch or the other.
After homing and the park move, while no fire is visible in Search, the base
pivots (tank turn) in steps: 45/255 PWM for 100 ms, then it stops, coasts 300 ms
and waits for at least 3 still camera frames and 800 ms in total before the next
step. The first fire frame stops the scan; the rest of the sequence (Characterize,
Align base, aim, sweep) is unchanged. Each new visit to Search starts a new scan,
turning toward the side a fire was last seen if that was within 10 s (default left).

Rotation is estimated from the left encoder (2520 x4 counts/wheel revolution,
80 mm wheel) and `SCAN_TRACK_WIDTH_M` = 0.224 m, the measured distance between the
two wheels' centre lines (about 7056 left counts per base revolution). If a "360"
scan stops short of a full turn because of slip, increase it; if it goes past,
decrease it. The scan stops, staying
in Search with wheels off, after an estimated 360 degrees (`SCAN_COMPLETE,NO_FIRE`),
after 3 minutes, or if 5 steps in a row move the encoder under 10 counts
(`SCAN_STOPPED,NO_WHEEL_MOTION`). Press START/SCL to home and scan again. Serial
lines: `SCAN_START`, `SCAN_STEP,n,LAST_x_DEG,TOTAL_y_DEG`. If steps are too large for
reliable detection, reduce `SCAN_PULSE_MS`; if the base does not move, raise
`SCAN_PWM`. RoverPins.h, BaseDrive.h and MixedEncoders.h are copies of FireTurret's;
keep them identical. Host tests: `tests/search_scan_test.cpp`, `tests/base_only_scan_test.cpp`.

**Base-only test mode** (`TURRET_BASE_ONLY_TEST true`, the current default in this
sketch; `TURRET_AIM_ONLY true` too): START skips turret homing and goes straight
to Search; the stepper is never enabled and the limit switch is ignored. The base
scans, aligns on the first fire, then prints `BASE_ALIGNED,TEST_HOLD,...` and holds
in Hold aim (state 11): it re-aligns if the fire moves and scans again if it is
lost. No aim request is sent. The Pi still sees `STARTED,HOMING` (the bridge needs
that acknowledgement) followed by `BASE_ONLY_TEST,TURRET_HOMING_SKIPPED`. Set
`TURRET_BASE_ONLY_TEST false` for the full sequence.

## State descriptions

| Number | State | Behavior |
|---|---|---|
| 0 | Wait for start | Outputs stopped; wait for a new start press or explicit mock start. |
| 1 | Homing | Seek the limit switch. On first contact the driver stays energized, pushes HOME_OVERTRAVEL_DEG (3.6 deg = 2 full steps) further and holds while the switch debounces; the contact point is the 90-degree reference. A switch that opens again after overtravel, or a timeout, enters Fault. |
| 2 | Search | Complete back-off and monitor fresh camera fire; no physical scan. |
| 3 | Characterize | Fresh fire and valid range advance to aiming or Drive; mock operation first requires base alignment. |
| 4 | Drive | Pump off; physical drive service remains a placeholder. An in-range observation resumes Characterize. |
| 5 | Calculate & aim | Request/validate trajectory and move elevation. Invalid calibration, trajectory or reply timeout enters Fault. |
| 6 | Shoot | Vertical-only upward sweep, wheels stopped. Pump follows wet/dry interlocks and turns off at endpoint or interruption. Legacy point/mock shots retain the three-second timer. |
| 7 | Fire check | Pump off; settle 500 ms. Fresh fire returns to Characterize; fresh no-fire frames spanning two seconds return to Search. Stale camera enters Fault. |
| 8 | Fault | Pump off; stepper disabled. Reset is required. |
| 9 | Align base | Mock simulation or opt-in real visual turning: bounded tank-turn pulses, fresh bearing, then settle; timeout enters Fault. |
| 10 | Wait for valid distance | Outputs stopped; wait for fresh valid range or explicit no-fire. |
| 11 | Hold aim | AIM_ONLY session: pump off, hold the commanded elevation. Changed range returns to Characterize; target loss returns to Search; unknown depth pauses. |

Camera observations become stale after 1.5 seconds. No analog flame reading,
threshold calibration or infrared confirmation is required in any state.
An unexpected home-switch contact while moving toward home outside Homing
also enters Fault. Physical power removal is outside the software state machine;
a master switch must disconnect relevant actuator supplies. See
[state-diagram.md](state-diagram.md).

## Local validation

The C++ tests use an Arduino stub and are separate executables. On a host with g++:

```sh
g++ -std=c++11 -I firmware/esp32/tests firmware/esp32/tests/mock_base_test.cpp -o /tmp/mock_base_test
/tmp/mock_base_test
g++ -std=c++11 -I firmware/esp32/tests firmware/esp32/tests/wheel_bench_test.cpp -o /tmp/wheel_bench_test
/tmp/wheel_bench_test
g++ -std=c++11 -I firmware/esp32/tests firmware/esp32/tests/wheel_bench_disabled_test.cpp -o /tmp/wheel_bench_disabled_test
/tmp/wheel_bench_disabled_test
```

Also build `physical_aim_test.cpp` and `physical_base_test.cpp` separately with
the same host flags; they use fake Arduino I/O, not real motors.
These check logic only. Compile for the actual ESP32 board and verify driver
wiring, motor direction, encoder scaling, travel and pumping on hardware.
