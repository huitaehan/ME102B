# ME102B — Fire detection and water turret

YOLO runs on a computer or Raspberry Pi. A USB serial bridge sends detections
and measured distances to an ESP32, which controls nozzle elevation and the pump.
Fire confirmation now comes from Pi vision; the analog flame sensors have been removed.

## Repository layout

The `esp32_state_machine` branch has been merged into `huitae`. Use
`firmware/esp32/FireTurret/FireTurret.ino` as the integrated controller.
The root `ESP32 State Machine.ino` is a historical alternative with a different
pin map, not a service used by FireTurret. `SensorDemo.ino` is also historical;
use ActuatorBench for current manual tests and upload only one sketch.

`main.py` is now a Pi entry point for the vision bridge and projectile solver:

```sh
python main.py --port /dev/ttyUSB0 --picamera --focal-length-px 490 --jet-speed-m-s 5
```

Replace example calibration with measurements before physical operation.
This entry point owns the serial connection; do not launch other serial clients
against the same port. `CAPS` queries the integrated firmware's supported
interface. Commands for unimplemented axes, driving, and spray trajectories
return `ERR,<command>,NOT_IMPLEMENTED` rather than falsely reporting completion.

| Component | Merged status |
|---|---|
| Vision and projectile solver | Connected through `main.py` / vision bridge |
| Elevation, switches, pump | Integrated FireTurret controller; hardware validation pending |
| Homing helper, search planner, spray planner | Source retained; additional hardware command execution required |
| Camera tilt and yaw | Reference definitions only; physical service not implemented |
| Base turning | TB6612 visual alignment implemented; direction/PWM tuning and hardware validation pending |
| Forward driving and encoders | Approach and encoder speed regulation remain unimplemented |

Completing the remaining components requires the actual ESP32 board, motor-driver
interfaces, pin wiring, encoder specifications, mechanical limits/gearing, and
the yaw mechanism. The reference sketch's pin map must not be assumed compatible
with the integrated controller. GPIO34 is now reserved for encoder feedback.

```text
firmware/esp32/
  FireTurret/FireTurret.ino       Arduino state machine
  README.md                     Wiring, calibration, and state behavior
vision/
  fire_serial_bridge.py          YOLO detections -> ESP32 over USB
  webcam_detection.py            Standalone OpenVINO webcam viewer
  requirements.txt              Python dependencies
  raspberry_pi/
    imx500_detection.py          Original IMX500 camera viewer
    system-packages.txt          Original Pi OS package commands
models/
  best.pt                       Trained YOLO weights used by the bridge
  best_openvino_model/          OpenVINO export used by the webcam viewer
  imx500/packerOut.zip          IMX500 conversion artifacts
assets/
  sample_fire.jpg               Sample image
```

## Sensor-only demo

For a motor-free Pi/ESP32 base-turn and projectile integration test, see
[Mock rover instructions](firmware/esp32/MOCK_ROVER.md). Upload FireTurret in
DEMO_MODE and run `python vision/mock_rover_demo.py --port /dev/ttyUSB0`.
This explicitly simulates homing, wheel encoders, elevation and pumping;
the projectile angle is calculated by the actual Pi solver. Wheel diameter is
80 mm; mock track width and encoder resolution are illustrative placeholders.
Physical YAW/DRIVE execution remains unimplemented.

The historical three-input test is `firmware/esp32/SensorDemo/SensorDemo.ino`.
It assigns only the start switch (GPIO21), home switch (GPIO33), and analog flame
sensor (GPIO34), with no actuator GPIOs. Its aiming/pumping actions are simulations.


The sketch defaults to `DEMO_MODE=true`: physical motor and pump outputs are disabled,
while real buttons still operate. FireTurret uses camera confirmation only.
Set `DEMO_MODE=false` and finish calibration for actual actuation.
For independent physical wheel, pump and stepper tests, use the separate
`ActuatorBench` sketch; see [actuator bench setup](firmware/esp32/README.md#run-the-manual-actuator-bench).

## ESP32 firmware

Open [FireTurret.ino](firmware/esp32/FireTurret/FireTurret.ino) in Arduino IDE.
Install the Espressif ESP32 board package and select your board and serial port.
Read the [hardware and calibration instructions](firmware/esp32/README.md) before
uploading. Pin assignments are examples; automatic shooting remains disabled
until mechanical limits and measured water-jet calibration are configured.
No analog flame sensor is required. Fresh camera fire, valid distance, and the
existing alignment, homing and trajectory checks govern aiming/shooting.
Forward approach and automatic search scanning are not implemented. Opt-in
visual base alignment is available through `--align-base` below.

Start operation by pressing the separate button on GPIO21. During homing, the
NEMA17 moves the turret toward 90 degrees above the ground until the limit switch
on GPIO33 is pressed. This establishes the absolute home reference; it does not
command a relative 90-degree turn from an unknown starting position. The turret
then backs off to 85 degrees and searches incoming camera observations.
The home limit switch never starts the machine. Serial `START` is disabled by
default. See the [numbered state descriptions](firmware/esp32/README.md#state-descriptions)
for the event conditions and services.

## Vision and serial bridge

### AI Camera detection with D435i depth (preferred)

Use the IMX500 accelerator for fire detection and D435i for depth only. The Pi
maps D435i points into AI-camera coordinates using a measured stereo calibration;
it does not run YOLO on the CPU in this mode. Rigid mounting and calibration must
precede operation. See [AI Camera and dual-depth setup](vision/raspberry_pi/AI_CAMERA.md).
`dual_fire_preview.py` provides headless preview; the integrated bridge uses
`--imx500-model ... --dual-depth --dual-calibration ...`. A compiled fire-model
RPK is required. The old `best.pt` preview was CPU inference.

### Alternative: D435i RGB detection on CPU

The D435i RGB image can now feed YOLO while its aligned depth supplies range.
No assumed flame height or manually supplied focal length is used in this mode.
It requires a Raspberry Pi-compatible `pyrealsense2`/librealsense installation.
Check USB and Python SDK access from the Pi first:

```sh
lsusb
lsusb -t
.venv/bin/python -c "import pyrealsense2 as rs; print('RealSense devices:', len(rs.context().query_devices()))"
```

Use a USB 3 data cable/port and adequate Pi power. Do not blindly install the
latest ARM PyPI wheel: current wheels target Jetson/CUDA, not generic Pi OS.
See the [official Python wrapper](https://github.com/realsenseai/librealsense/tree/master/wrappers/python)
and [Pi installation guidance](https://github.com/realsenseai/librealsense/blob/master/doc/installation_raspbian.md).
The latter is an older Pi guide; adapt the build to this Pi OS/Python version.
A source build should use CPU/libusb (`FORCE_RSUSB_BACKEND=ON`, `BUILD_WITH_CUDA=OFF`)
and Python bindings for this project's `.venv` interpreter. Install the SDK's
udev rules as instructed by its Linux setup guide. Package-install instructions
for Ubuntu/Jetson must not be assumed valid for Raspberry Pi OS.

Headless preview (no ESP32 required):

```sh
.venv/bin/python vision/raspberry_pi/realsense_fire_preview.py --list-devices
.venv/bin/python vision/raspberry_pi/realsense_fire_preview.py
```

Keep the existing laptop SSH tunnel to port 8080, then open localhost:8080.
Stop other camera preview/bridge processes first. The cyan patch shows which
surface is sampled. `--depth-anchor center` samples the box centre; default
`bottom` samples a patch inside the lower part of the detection. Flame gas may
yield background depth or no depth. Verify the patch measures the burning object
at known distances before accepting it as the target distance. A valid smooth
depth return alone does not prove target association.

The preview shows surface depth Z and horizontal ground-plane distance separately.
The code deprojects using SDK intrinsics and projects onto the ground plane for
the existing projectile solver. Mount the camera with zero roll; use
`--camera-pitch-deg` for upward mounting pitch and `--camera-yaw-deg` for leftward
mounting yaw. Camera/nozzle offsets and target height remain separate calibrations.
The D435i IMU is not automatically used for orientation or rover heading.

ESP32 demo integration, after validating preview measurements:

```sh
.venv/bin/python main.py --port /dev/ttyUSB0 --realsense --mock-base --jet-speed-m-s 5 --nozzle-length-m 0.1 --base-height-m 0.2 --target-height-m 0.2
```

These jet/geometry numbers are mock examples. Existing physical mode still needs
all hardware calibrations; omit `--mock-base` for normal FIRE messages. Physical
base turning remains unimplemented. In RealSense/dual-depth mode, detected fire
with invalid/sparse/mixed depth sends RANGE_UNKNOWN and keeps the bridge running.
ESP32 enters Wait for valid distance (state 10), cancels aiming, stops motion and
keeps the pump off. Fresh valid range resumes characterization and alignment;
no cached range or false no-fire observation is sent. Depth modes require the
RANGE_WAIT_V1 capability: upload the updated FireTurret sketch before using them.
Capture/serial errors and Ctrl+C still stop the bridge and send STOP, which latches
ESP32 Fault; the next bridge start reboots the ESP32 automatically. RGB/depth frame acquisition, accuracy,
fire association and full hardware operation have not been validated remotely.

From the repository root, create a Python environment and install dependencies:

```sh
python -m venv .venv
# Linux / macOS
source .venv/bin/activate
# Windows PowerShell instead: .venv\Scripts\Activate.ps1
python -m pip install -r vision/requirements.txt
```

Run YOLO and send detections to the connected ESP32 (replace the serial port):

```sh
python vision/fire_serial_bridge.py --port /dev/ttyUSB0 --focal-length-px 600
```

Use `COM5` or your actual port on Windows. Close Arduino Serial Monitor first.
Start the bridge before pressing the physical start button. Opening the serial
port may reset the ESP32. Do not use `--start` for normal operation; that option
only works when firmware `ALLOW_SERIAL_START` is enabled for bench tests.
The bridge defaults to `models/best.pt`; `--model` accepts another model path.
Distance uses assumed flame height and calibrated focal length, so calibrate for
your camera resolution and target. Ctrl+C sends STOP; firmware latches FAULT
until reset. Each bridge start reboots the ESP32 through the USB DTR/RTS reset
lines (no button press), then homes again. `--no-esp32-reset` disables this.

To run only the original webcam visualization:

```sh
python vision/webcam_detection.py
```

For Raspberry Pi camera input, install Picamera2 using your Raspberry Pi OS
packages and make it available to your Python environment, then use:

```sh
python vision/fire_serial_bridge.py --port /dev/ttyUSB0 --picamera --focal-length-px 490
```

The bridge runs Ultralytics inference, not the IMX500 accelerator. The separate
`vision/raspberry_pi/imx500_detection.py` viewer requires Picamera2/IMX500 support
and `models/imx500/fire_network.rpk`. That runtime model is not included;
`packerOut.zip` contains conversion artifacts rather than an RPK. Its output
decoding also needs verification against the actual camera/model.

## Validation status

### Pi trajectory solver integration

The separate [turret angle calculator](vision/turret_angle_calculator.py) accepts
horizontal camera range and target bearing, then applies explicit camera-to-pivot
offsets and rotating nozzle length. Its editable settings are in
[turret_angle_config.json](vision/turret_angle_config.json). Unknown measurements
are `null` and prevent calculation; zero is accepted only when explicitly entered.
All lengths/heights are metres, speed is m/s and angles are degrees.

Measured mounting geometry (owner, 2026-11-29): the elevation pivot is 105 mm
behind and 140 mm above the camera (`camera_to_pivot_forward_m=-0.105`,
`camera_to_pivot_up_m=0.140`), and the nozzle is 84 mm from pivot to exit
(`pivot_to_nozzle_exit_m=0.084`). The exit therefore moves with elevation:
it sits at pivot + 0.084*(cos(theta), sin(theta)). Target height is 0.30 m and
the RealSense centre is about 0.275 m above ground (`camera_height_m=0.275`), so
the pivot is 0.415 m above ground. The pivot offsets are taken from that same
RealSense centre. Remaining provisional assumptions are zero sideways offset and
jet speed 5 m/s; limits are -30..85 degrees.

- `target_height_m`: desired water impact point above ground, currently a constant.
- `camera_height_m`: camera origin above the same ground datum.
- `camera_to_pivot_forward_m`, `camera_to_pivot_left_m`,
  `camera_to_pivot_up_m`: pivot position relative to camera; signed in chassis
  forward/left/up axes. Measure from the AI Camera optical origin in dual mode.
- `pivot_to_nozzle_exit_m`: nozzle length from pivot along the jet direction.
  The camera-to-exit offset changes with elevation; do not enter it as the pivot offset.
- `jet_speed_m_s`: measured water exit speed with the actual pump/nozzle/supply.
- `min_elevation_deg`, `max_elevation_deg`: usable mechanical elevation limits.

Once all settings have been measured and filled in, run on Pi:

```sh
.venv/bin/python vision/turret_angle_calculator.py --distance-m 1.0 --bearing-deg 0
```

This example describes a target one metre horizontally from the camera, centered
on chassis forward. It is an input example, not a calibration. The JSON result
contains `elevation_deg`, `base_yaw_error_deg` (positive left), pivot range/height
and flight time. Recalculate from fresh camera measurements after physically
aligning the base; the result is not permission to shoot or proof of alignment.
The module reuses the reviewed projectile math core without camera/serial imports.
It can run standalone or supply the bridge's angle replies with
`--turret-config vision/turret_angle_config.json`. This replaces the legacy
trajectory CLI geometry for that run and requires firmware advertising
`SAFE_AIM_V1` (pump interlocked off, or motor-free demo firmware). The bridge uses
fresh target bearing and range, intersects firmware/config angle limits and
rejects a reply if the target needs a base turn beyond the alignment deadband.

For the connected AI Camera + D435i on Pi:

```sh
.venv/bin/python main.py --port /dev/ttyACM0 --dual-depth --imx500-model models/imx500/packaged/network.rpk --dual-calibration dual_camera_calibration.json --imx500-box-order xyxy --imx500-box-units pixels --turret-config vision/turret_angle_config.json --preview-port 8080
```

For live homing/depth/elevation practice without wheel rotation, use
[`practice_aim.py`](practice_aim.py) and the [practice instructions](vision/PRACTICE_AIM.md).
The same FireTurret firmware enforces wheel/pump disable for that explicit session.
Normal and practice runs with --turret-config now include a
[vertical-only sweep](vision/VERTICAL_SWEEP.md): pump-off positioning to the
lower angle, then an upward NEMA pass with wheels stopped. Defaults are +/-5
degrees around the calculated angle at 5 degrees/second. AIM_ONLY keeps the
sweep dry; no hardware pump activation has been performed. --point-aim-only
retains the previous single-angle dry test.

Upload current FireTurret first. Its default `AIM_ONLY=true` blocks pump output
even in physical mode, uses the Pi angle calculation, and holds at state 11 after
the commanded steps finish. `DEMO_MODE` remains true by default. For a physical
elevation test only, verify switch direction, limits/current, motor steps/gearing
and DRV8825 microstepping first, then set `TURRET_DEMO_MODE` to false at the top
of the sketch, leaving `AIM_ONLY=true`. If retaining the full-step bench MODE
wiring, retain `DRIVER_MICROSTEPS=1`, now the default shared with StepperHomeTest.
Confirm approximately 30 degrees of movement in that standalone test first.
With `--align-base`, the Pi automatically sends START after camera setup and the
tracking handshake; firmware must advertise PHYSICAL_START_V1 and acknowledge
STARTED,HOMING. No button is required. Use `--wait-for-start` with `--align-base`
to retain manual START14/SCL20 operation. The physical limit remains SDA/GPIO22.
No serial angle bypasses home. The driver releases between moves: the owner
reports the turret stays put without current. Do not move it manually after homing;
position remains an open-loop estimate and external movement requires re-homing.
After establishing the upward 90-degree reference, the controller now parks at
forward horizontal (POST_HOME_ELEVATION_DEG=0), not 85 degrees. This is 50 full
steps at 1:1 gearing and takes about 18 seconds at the current 5 degrees/second.
Target processing into alignment waits for that movement to finish. The limit
must release within the initial move away or a fault stops the turret.
Without `--align-base`, centre the target manually. Opt-in visual alignment is
described below; it is implemented but still needs hardware direction/PWM testing.
The example 7.3209-degree elevation corresponds to 735 microsteps from 90-degree
home for a 200-step motor at 1/16 mode, or 46 full steps at full-step mode, both
assuming 1:1 gearing. These counts are commands, not measured position feedback.
Stop the bridge with Ctrl+C to send STOP; the next bridge start reboots the ESP32 itself.

To align the two-wheel/rear-caster base automatically, add `--align-base` to that
command. Upload the current FireTurret first, verify each wheel's chassis-forward
polarity and set `LEFT_FORWARD_SIGN`/`RIGHT_FORWARD_SIGN` in both RoverPins.h
copies to +1 or -1 accordingly. Test with the wheels raised before floor tests;
confirm motor voltage/current compatibility before applying motor power.
`TURRET_DEMO_MODE=true` still suppresses every actuator output. Set it false only
after the independent actuator checks; retain `AIM_ONLY=true` to keep the pump off.

The Pi requires `BASE_ALIGN_V1`, sends `TRACK_START` once (does not itself home),
then starts homing through the separate acknowledged START command by default,
then sends atomic `TRACK,sequence,detected,camera_range_m,confidence,base_yaw_error_deg`
observations. The yaw error includes the configured camera-to-pivot mounting
offsets, positive left; with zero lateral offset this centres the target on the
camera/nozzle heading. No-fire TRACK and RANGE_UNKNOWN retain distinct meanings.
Older/invalid sequence numbers do not refresh the control lease.

In Align base, ESP32 makes tank (pivot) turns: for a left turn the right wheel
drives forward and the left wheel backward at equal PWM; a right turn is the
reverse. The base ideally pivots about the axle midpoint; slip and unequal motors
still cause drift, corrected using fresh camera observations. Both wheel
polarities are -1 (LEFT/RIGHT_FORWARD_SIGN), from the 2026-11-29 turn tests. The shared forward
mapping requests equal logical PWM on both wheels; automatic forward approach
remains disabled, and equal PWM does not guarantee straight travel.
Starting settings are 45-65/255 PWM, 100-200 ms pulses, at least 300 ms coast
between pulses, and a fresh observation received after that pause before another
pulse. One image cannot cause repeated pulses. Speed is NOT regulated in RPM;
motor gearing, load and battery determine actual speed, so tune on the real rover.
Fresh tracking expires at 500 ms. A measured bearing can authorize one pulse
through a detection dropout up to 200ms old; empty frames never refresh that
measurement or authorize repeated pulses. An active pulse can finish its bounded
duration through a brief detection dropout. New pulses need new measurements,
and centring/aiming always need fresh detections. Loss of depth, STOP, faults or
leaving Align base stop wheel commands; pulses expire locally without a Pi response.
Short-brake PWM is used on both driven channels during a pulse. Both
channels enter standby/coast between pulses, per the
[TB6612 truth table](https://toshiba.semicon-storage.com/info/datasheet_en_20141001.pdf?did=10660).
Coasting does not guarantee instantaneous mechanical stopping.

At least three distinct centred observations spanning 600 ms within +/-3 degrees
are required before aiming. Moving off-centre while aiming/holding restarts
alignment. The current protocol fixes this deadband at 3 degrees. No encoder
signals are read yet: camera observations close the bearing loop. Forward DRIVE
remains stopped; no obstacle detection, collision avoidance or thermal standoff
controller is implemented. Validate a fixed water-hit distance before adding
approach; camera range alone does not show that the path to a fire is clear.

In physical mode, `FireTurret.ino` now requests an elevation from the Pi in
Calculate & aim. The bridge calls `Calcs and Shooting/Projectile Motion Calculation.py`;
the ESP32 retains the state machine, sensor checks, motor control, and pump timing.
The serpentine spray generator is not integrated; current hardware controls elevation only.

Supply measured calibration when starting the bridge, for example:

```sh
python vision/fire_serial_bridge.py --port /dev/ttyUSB0 --picamera --focal-length-px 490 --jet-speed-m-s 5 --nozzle-length-m 0.10 --base-height-m 0.20 --target-height-m 0.20
```

These numbers are illustrative, not calibrated settings. All lengths are metres.
The solver receives camera distance as `x_f`, so it must represent horizontal
distance to the target, not slant range. `--turret-x-m` is the pivot horizontal
offset from that distance reference. Pivot elevation is `--base-height-m` plus
`--turret-y-m`; `--target-height-m` uses the same vertical datum.
`--nozzle-length-m` is the pivot-to-exit length, and `--jet-speed-m-s` is measured
exit speed. The ideal projectile model still requires experimental verification.

For a candidate elevation `theta`, the solver computes the rotating nozzle exit
as `(x_t + L*cos(theta), y_0 + y_t + L*sin(theta))`, the flight time as
`t = (x_f - x_t - L*cos(theta)) / (u*cos(theta))`, and the hit height as
`y_0 + y_t + L*sin(theta) + u*sin(theta)*t - 0.5*9.81*t*t`.
It finds the lowest angle inside the requested limits whose hit height equals
`y_f`. This assumes the pivot-to-exit vector and jet direction are collinear.
The root finder splits at the maximum reachable height, then bisects on each
side; it does not rely on a 0.1-degree grid. It includes tangent/endpoint roots
and intentionally rejects targets within the full nozzle-length envelope.

Depth mode supplies horizontal distance, but the bridge still takes target
height from `--target-height-m`; it does not infer aim-point height from depth.
Specify the height of the intended burning surface, not necessarily the flame
tip. Heights must use one datum (for example, the floor). Cross-camera checkerboard
calibration does not determine camera-to-turret offsets, ground pitch, jet speed
or target height. Measure those separately. The one-dimensional pivot horizontal
offset assumes base alignment and negligible/unmodeled lateral camera offset.

ESP32 interprets the answer as elevation above horizontal, with a 90-degree home
reference: `target_steps = round((90-angle)*STEPS_PER_DEGREE)`. Set
`MOTOR_FULL_STEPS_PER_REV`, `DRIVER_MICROSTEPS` and `TURRET_GEAR_RATIO` to match
the motor/driver/gearing. FireTurret now defaults to 200 steps/revolution,
full-step operation and 1:1 gearing, matching the standalone homing test.
Keep DEMO_MODE=true and CALIBRATED=false until these measurements and controlled
water-hit tests are complete. Air drag, jet breakup and pump-pressure variation
are not modeled by this gravity-only calculation.
The new turret calculator selects the requested low/high trajectory before
applying mechanical limits. An unavailable low trajectory is rejected rather
than silently replaced by a high lob. For normal low-arc aiming it first tries
0 degrees, but only accepts it when predicted water height at the target falls
within target_height_tolerance_m (provisionally +/-1cm). Otherwise it solves
the low trajectory. Configured limits are now -30..85 degrees in both real and
practice modes, matching the owner's confirmed downward travel. With the measured
mounting geometry and remaining provisional values, a 38.13cm camera range is
0.486 m from the pivot; a horizontal shot there passes about 8.3cm above the
0.30 m target, outside the +/-1cm tolerance, so the low trajectory is solved:
about -9.6 degrees (downward), within the -30 degree limit. (The earlier
placeholder geometry needed about -6.40 degrees at that range.) Jet speed still
needs measurement.

Protocol at 115200 baud, newline terminated:

```text
Pi -> ESP32: FIRE,1,0.8000,0.9200
ESP32 -> Pi: AIM_REQUEST,1,0.8000,5.00,85.00
Pi -> ESP32: AIM_RESULT,1,12.3456
or:         AIM_ERROR,1
```

The request contains ID, distance, minimum angle, and maximum angle. A response
must match the pending ID and arrive within three seconds. Invalid angles,
solver errors, and request timeout enter Fault. A distance change over 5 cm
during calculation or aiming cancels the aim and returns to Characterize.
Shooting starts only after aiming completes and the existing target/sensor checks pass.
Inference and serial handling share one loop: slow inference can still exceed
the existing 1.5-second camera freshness limit. There is no automatic reconnect.

`DEMO_MODE=true` retains the simulated 45-degree aim and does not request the
solver. For physical operation, set `DEMO_MODE=false`, complete mechanical and
flame calibration, and set both calibration flags. Missing Pi jet speed produces
`AIM_ERROR`. SensorDemo remains a separate simulation sketch.

This integration has not yet been compiled or exercised with physical hardware.

Firmware host logic checks covered pump timing, fire checking, vision timeout,
homing timeout, and STOP. Python syntax and bridge distance formatting were
checked. Compilation with the ESP32 board package, camera inference, motor
travel, pumping, and physical calibration still require the actual setup.
