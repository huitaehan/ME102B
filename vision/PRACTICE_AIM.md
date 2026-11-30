# Live elevation aiming practice

## Transfer the update through Git

From laptop PowerShell in C:\Users\Huitae\ME102B:

```powershell
git add -- practice_aim.py "Calcs and Shooting/Shooting Calculations.py" vision/fire_serial_bridge.py vision/turret_angle_calculator.py vision/turret_angle_config.json vision/PRACTICE_AIM.md vision/VERTICAL_SWEEP.md vision/test_mock_protocol.py vision/test_realsense_backend.py vision/test_vertical_sweep.py firmware/esp32/FireTurret firmware/esp32/tests/practice_aim_test.cpp firmware/esp32/tests/vertical_sweep_test.cpp firmware/esp32/tests/vertical_sweep_wet_test.cpp
git commit -m "Add live elevation-only aiming practice"
git push origin huitae
```

After push succeeds, in Pi SSH:

```bash
cd ~/ME102B
git pull --ff-only origin huitae
```

Git updates files, not the ESP32 firmware: upload the sketch separately as below.
If push or pull fails, resolve that error before continuing; do not force it.

## Run practice

`practice_aim.py` uses the same camera, depth, trajectory solver, preview and serial
bridge as `main.py`. It skips horizontal alignment. Homing and elevation movement
are real, not simulated. Wheel outputs and pump output are interlocked OFF by
the ESP32 for the entire practice session. Firmware refuses a practice session
unless AIM_ONLY=true and DEMO_MODE=false. Reboot to change operating modes.

1. Stop any camera/bridge process with Ctrl+C. Keep wheel and pump supplies off.
2. Disconnect actuator power and upload the updated FireTurret sketch using
   Adafruit Feather ESP32 V2, TURRET_DEMO_MODE=false and AIM_ONLY=true. The sketch
   must include the new PRACTICE_AIM_V1 capability; old firmware will be rejected.
3. Reconnect ESP32 to Pi and restore only the verified stepper supply. Clear the
   full nozzle sweep and leave the turret alone after homing. EN releases between
   moves, so a turret moved externally must be homed again.
4. Update Pi files via Git, reset ESP32, then run from the Pi SSH shell:

```bash
cd ~/ME102B
.venv/bin/python practice_aim.py --port /dev/ttyACM0 --dual-depth --imx500-model models/imx500/packaged/network.rpk --dual-calibration dual_camera_calibration.json --imx500-box-order xyxy --imx500-box-units pixels --turret-config vision/turret_angle_config.json --preview-port 8080
```

Do not add --align-base or --mock-base. The new entry point enables practice mode
itself. It is also available as `main.py --practice-aim` with the same arguments.

Expect PRACTICE_READY,WHEELS_OFF,PUMP_OFF, then automatic homing, a move down to
forward horizontal (about 18 seconds at the current full-step settings), detection
with valid depth, AIM_REQUEST, AIM_SWEEP_RESULT, lower-angle positioning and
SWEEP_BEGIN,VERTICAL_ONLY,DRY_PUMP_OFF. NEMA sweeps upward with the pump off,
then prints SWEEP_COMPLETE,PUMP_DISABLED and AIM_COMPLETE,PUMP_DISABLED (state 11).
There should be no BASE_TURN commands. Default coverage is +/-5 degrees around
the calculated angle at 5 degrees/second, clipped to the mechanical limits.
Use --point-aim-only if a single-elevation test is desired. Full details are in
VERTICAL_SWEEP.md. The same planner is used by the normal aligned rover mode.
Moving the target far enough in range causes recalculation. Lost/invalid depth
pauses aiming. Homing faults and STOP still disable the stepper.

Place a stable target directly in front of the nozzle, initially around 1m from
the camera. Off-centre detections no longer block elevation practice, but a nozzle
with no horizontal correction cannot hit an off-axis target. The angle still uses
the same provisional dimensions, height, speed, horizontal-first tolerance and
mechanical limits (-30 to +85 degrees). Downward angles are allowed, including
the earlier approximately -3.8-degree close target. A required angle below -30
degrees is rejected. Home stays at +90 degrees and parking stays at 0 degrees.
This is an elevation-motion test, not verification of water hitting a fire.

Preview uses the same SSH tunnel as normal operation. In a second laptop shell:

```powershell
ssh -N -L 8080:127.0.0.1:8080 robot1@robot1.local
```

Use the current Pi IP if needed; open http://localhost:8080. Do not run a separate
camera preview at the same time. Ctrl+C in the Pi bridge sends STOP. The next
start reboots the ESP32 through USB; no Reset button press is needed.
