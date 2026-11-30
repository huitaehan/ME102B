# Physical sequence test, current PASTED wiring

This procedure tests the actual limit switch, cameras, Pi/ESP32 messages, wheels
and turret. The integrated pump remains blocked by AIM_ONLY=true. Forward approach
is not implemented. A successful mock run did not test physical direction or angle.

## 1. Repeat the home-and-30-degree test

Disconnect motor/pump power and USB before changing wiring. Limit switch COM goes
to ESP32 GND and NO to SDA/GPIO22. STEP=27, DIR=33 and EN=32. The driver EN must
not be tied to GND. Retain its external 10k pull-up to 3.3 V for reset-time disable.
Keep wheel/pump power disconnected for this standalone test.

On the laptop, upload StepperHomeTest/StepperHomeTest.ino using board Adafruit
Feather ESP32 V2. Keep USE_EARLIER_PIN_MAP=false and MICROSTEPS=1. That setting
requires DRV8825 MODE0/MODE1/MODE2 LOW or unconnected. If the module has jumpers
that select a different mode, the software must match them. Never change wiring
with power connected. Restore only the stepper supply, reconnect ESP32 to Pi.

In the Pi SSH shell:

```bash
cd ~/ME102B
.venv/bin/python -m serial.tools.miniterm /dev/ttyACM0 115200 --eol LF --echo
```

Press ESP32 Reset, then send these one at a time:

```text
PINS,PASTED
ARM
STATUS
```

Press and release the physical limit by hand. Verify SWITCH,PRESSED and
SWITCH,RELEASED. Then send HOME30. The turret must approach the switch, back off,
re-latch, then move approximately 30 degrees away and release. Full-step rounds
this to 17 pulses, approximately 30.6 degrees for a 200-step motor at 1:1 gearing.
STOP or ! aborts; disconnect actuator power if the driver does not release.
If approach direction is wrong, stop, reverse HOME_DIR_HIGH in the sketch and
re-upload; carry that same setting into FireTurret/RoverPins.h. If travel is much
less than 30 degrees, resolve the MODE setting/gearing before integration.

## 2. Upload the integrated aim test

Exit miniterm using Ctrl+]. Disconnect actuator power, move the ESP32 to the
laptop, and open FireTurret/FireTurret.ino with BaseDrive.h and RoverPins.h present.
Change TURRET_DEMO_MODE to false; retain AIM_ONLY=true, CALIBRATED=false and the
verified DRIVER_MICROSTEPS/gearing/direction. Upload using Feather ESP32 V2.

Current map: START14, SCL/HOME request20, physical limit22; STEP27, DIR33, EN32;
left IN1/IN2/PWM=19/21/7, right=8/4/26; wheel STBY25, pump STBY13.
Check LEFT_FORWARD_SIGN and RIGHT_FORWARD_SIGN against the individual motor tests:
both logical forward commands must propel the chassis forward. Equal logical
PWM is not a guarantee of straight travel. Encoder feedback does not regulate
these alignment pulses.

Reconnect the ESP32 to Pi. Keep the pump supply disconnected. Initially lift
the wheels clear of the bench and support the chassis. Restore the wheel/stepper
supplies. At boot the stepper should be released, wheels stopped, and pump off.
The turret must remain mechanically in place while released; moving it by hand
invalidates the open-loop reference and requires re-homing.

## 3. Start the real camera bridge

In the Pi SSH shell, with no serial monitor or other camera process running:

```bash
cd ~/ME102B
.venv/bin/python main.py --port /dev/ttyACM0 --dual-depth --imx500-model models/imx500/packaged/network.rpk --dual-calibration dual_camera_calibration.json --imx500-box-order xyxy --imx500-box-units pixels --turret-config vision/turret_angle_config.json --align-base --preview-port 8080
```

The bridge automatically starts homing after camera setup and its serial handshake.
Expect STATE,1 and STARTED,HOMING without pressing a button. The turret homes
against GPIO22 (90 degrees upward), then lowers to forward horizontal (0 degrees).
At full-step and 1:1 gearing this sends 50 steps over approximately 18 seconds.
Allow that park move to finish before expecting target characterization or turns.
Clear the whole nozzle sweep before starting; the stepper releases afterward.
Add --wait-for-start only if using a
physical START14 or SCL/HOME20 button. Show
a fire target within the configured working range. A screen/printed fire can test
detection and depth to that surface; it does not validate real-flame depth.

With wheels raised, verify a target on the left drives the right wheel forward
and the left wheel backward (tank turn), and a target on the right the reverse.
Both LEFT_FORWARD_SIGN and RIGHT_FORWARD_SIGN are -1 after the 2026-11-29 tests.
If both wheels ever move the same way during a turn, one sign is wrong. The camera
will not physically turn with raised wheels: manually rotate the whole supported
chassis to follow the commanded turn, or STOP before its 15-second alignment
timeout. Reset/restart for the next run. Use a clear floor test only after verifying
wheel polarity. Tank turns ideally pivot in place; slip and unequal motors can
still translate the base slightly.

Once the camera has three centred observations over at least 600ms within 3 degrees,
expect AIM_REQUEST, Pi -> AIM_RESULT, AIM_TARGET, then AIM_COMPLETE,PUMP_DISABLED
and STATE,11. The turret should move and then release. State 11 is a completed
aim-only test, not an error. No physical forward approach or pumping will occur.

Ctrl+C in the bridge sends STOP; wheels stop being commanded, pump remains off,
and the stepper is disabled. The next bridge start reboots the ESP32 through USB,
so no Reset button press is needed. Coasting
is not an instantaneous mechanical stop. The trajectory configuration still uses
example dimensions and jet speed, so the calculated angle is not a verified hit.

After a valid target disappears, its presence is remembered for three seconds.
One measured bearing may trigger a single 100-200ms pulse through a detection
dropout if that measurement is less than 200ms old. Once started, the pulse can
finish its bounded duration through a brief detection dropout. Empty frames
never refresh its measurement age/ID or authorize repeated pulses; centring and
aiming still require fresh detections. Loss of depth or STOP aborts immediately.
The first off-centre target may trigger one pulse immediately; subsequent pulses
still require the stopped interval and a new measurement. A stationary fire changes bearing
in the camera as the base turns, so indefinite blind turning requires odometry
that the current controller does not have. A homing fault (STATE,8) blocks all
wheel movement even if later camera readings are valid. Reset and resolve the
reported RELEASE/SEEK switch/travel fault before another run; do not bypass it.

Normal aim tries horizontal first within a provisional +/-1cm target-height
tolerance, then solves the low trajectory inside -30..85 degrees. Downward aim
is supported; angles below -30 degrees are rejected rather than replaced by a
high lob. The owner confirms -30-degree travel. Homing seek covers the complete
120-degree span from -30 to the upward +90-degree reference, plus margin.
Full-step targets are clamped inside the mechanical limits after rounding so
the -30-degree boundary cannot accidentally command -30.6 degrees.

Optional preview from a separate laptop PowerShell window (use the working Pi IP
if robot1.local does not resolve):

```powershell
ssh -N -L 8080:127.0.0.1:8080 robot1@robot1.local
```

Open http://localhost:8080 in the laptop browser.

## Pump test comes separately

The user's pump is 12V, but starting/stall current is still unknown. A complete
water-firing run needs compatible driver current, a separate wet pump check and
measured trajectory settings. Do not bypass AIM_ONLY or CALIBRATED merely to
make state 11 advance. ActuatorBench has an explicitly armed, bounded pump test
for that later check; its pump command does not use camera aiming.
