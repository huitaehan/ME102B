# Vertical-only shooting integration

The Pi reuses `vertical_sweep_plan()` in `Calcs and Shooting/Shooting Calculations.py`.
The existing serpentine generator is preserved but is not sent to the rover.
There are no yaw legs during shooting.

Normal `main.py --align-base` aligns the chassis first. `practice_aim.py` skips
that alignment and interlocks both wheels and pump off. Both now perform:

1. Home at +90 degrees and park forward horizontal (0 degrees).
2. Detect fire, obtain measured depth, and solve the low projectile angle.
3. Plan a lower/upper elevation around that angle, clipped to -30..+85 degrees.
4. Position NEMA at the lower angle with the pump OFF.
5. Enter SHOOT (state 6): wheels stay OFF and NEMA makes one upward pass.
6. Stop the pump at the endpoint. A dry run ends in HOLD_AIM (state 11); a wet
   run enters FIRE_CHECK (state 7) and can remeasure/retry if fire remains.

Default settings in `vision/turret_angle_config.json`:

```json
"sweep_half_span_deg": 5.0,
"sweep_pitch_rate_deg_s": 5.0
```

For a calculated -3.8-degree aim, the requested sweep is approximately -8.8 to
+1.2 degrees. These are provisional coverage angles, not inferred fire boundaries.
The full requested span is 10 degrees at 5 degrees/second (about two seconds),
with actual endpoints/duration rounded to motor steps. The pump is OFF during
the move to -8.8. At full-step, each step is 1.8 degrees; step endpoints stay
inside mechanical limits after rounding. Sweep span is limited to 20 degrees,
rate to 1..10 degrees/second and nominal movement to 15 seconds. Prepositioning
uses the ordinary 5-degree/second motion speed. The old fixed 3-second SHOOT timer
is retained only for legacy point-aim messages, not the new sweep.

## Install and dry-test

Upload the updated FireTurret sketch with defaults TURRET_AIM_ONLY=true and
TURRET_CALIBRATED=false, and physical TURRET_DEMO_MODE=false. Keep pump power
disconnected for the initial test. Transfer updated Pi files through Git, including
`Calcs and Shooting/Shooting Calculations.py`, the bridge, calculator and JSON.
No new command flag is required: your existing normal/practice command enables
the vertical sweep whenever --turret-config is supplied. --point-aim-only opts
out for a single-elevation dry test.

The bridge requires VERTICAL_SWEEP_V1 before sending the new atomic reply:

```text
AIM_SWEEP_RESULT,request_id,calculated_angle,start_angle,end_angle,rate_deg_s
```

ESP32 checks the ID, target/range/alignment, every bound, rate, duration and step
resolution before moving. Old firmware is rejected during the startup handshake.
Expected logs:

```text
SWEEP_PLAN,...
AIM_TARGET,...             (lower angle, pump off)
STATE,6
SWEEP_BEGIN,VERTICAL_ONLY,DRY_PUMP_OFF
AIM_TARGET,...             (upper angle)
SWEEP_COMPLETE,PUMP_DISABLED
AIM_COMPLETE,PUMP_DISABLED
```

Stable camera/depth observations must remain available during preposition/sweep.
STOP, faults, lost tracking/depth/alignment or a significant range change cancels
the sweep and turns the pump OFF. A timeout faults. Aborted plans are discarded;
they cannot resume from an old request. The driver releases after motion, following
the owner's mechanical-hold assumption. Each bridge start reboots the ESP32 via USB.

## Actual water operation

The integration contains the wet phase, but default tests do not energize the pump.
A calibrated normal run requires all three explicit choices: firmware
TURRET_AIM_ONLY=false, firmware TURRET_CALIBRATED=true, and Pi --allow-pump with
--align-base and --turret-config. The bridge then requires CALIBRATED_WET_V1.
Practice mode and --point-aim-only reject --allow-pump. Provisional dimensions
and jet speed are not verified calibration; pump/trajectory checks remain pending.
The intended wet timing is pump ON only for the upward pass, then OFF before
camera fire checking or any base realignment.

Python tests exercise planner and protocol behavior. C++ dry/wet fake-I/O sweep
tests are included for a native host build; local AVR syntax checks do not execute
them or validate physical pump timing.
