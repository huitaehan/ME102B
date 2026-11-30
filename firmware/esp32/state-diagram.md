# ESP32 state machine (FireTurret.ino)

Derived line-by-line from `serviceStateMachine()`, `acceptLine()` and
`serviceStepper()` in `FireTurret/FireTurret.ino` (2026-11-30). Numbers are the
`State` enum values the ESP32 prints as `STATE,n`. The diagram shows the real
rover run (`main.py --align-base --turret-config`), dry (`AIM_ONLY=true`, the
default) and wet (`AIM_ONLY=false`, `CALIBRATED=true`, Pi `--allow-pump`).
Events that apply to almost every state are listed under the diagram.

```mermaid
stateDiagram-v2
    [*] --> Wait: power-on or ESP32 reset

    state "0 Wait for start" as Wait
    state "1 Homing" as Home
    state "2 Search" as Search
    state "3 Characterize (instant decision)" as Char
    state "9 Align base" as Align
    state "4 Drive (placeholder, no motion)" as Drive
    state "5 Calculate and aim" as Aim
    state "6 Shoot (vertical sweep)" as Shoot
    state "7 Fire check" as Check
    state "11 Hold aim (dry)" as Hold
    state "10 Wait for valid distance" as Range
    state "8 Fault" as Fault

    Wait --> Home: Pi START after TRACK_START handshake, or new START14 / SCL20 press

    Home --> Search: switch contact, 2-step push, held 30 ms / 90 deg ref, park to 0 deg
    Home --> Fault: switch opens after push, travel limit, or 30 s timeout

    Search --> Char: park finished and fresh fire
    Search --> Home: new START14 / SCL20 press
    Search --> Fault: parked but limit switch still pressed

    Char --> Search: no fresh fire
    Char --> Range: fire but no valid range
    Char --> Align: base not aligned
    Char --> Aim: aligned, range 0.10 to 2.00 m
    Char --> Drive: aligned, range outside 0.10 to 2.00 m

    Align --> Char: 3 centred frames within 3 deg over 600 ms
    Align --> Search: fire lost
    Align --> Fault: not aligned within 15 s

    Drive --> Char: range back inside 0.10 to 2.00 m
    Drive --> Search: fire lost

    Aim --> Shoot: nozzle at sweep start angle / pump ON if wet
    Aim --> Hold: point-aim-only, dry, angle reached
    Aim --> Char: range moved over 5 cm
    Aim --> Align: base drifted off centre
    Aim --> Drive: range outside 0.10 to 2.00 m
    Aim --> Search: fire lost
    Aim --> Fault: no reply in 3 s, invalid angle or sweep, unrecoverable AIM_ERROR, wet firmware not calibrated

    Shoot --> Hold: dry sweep reached top / pump OFF
    Shoot --> Check: wet sweep reached top / pump OFF
    Shoot --> Char: range moved over 5 cm or out of range / pump OFF
    Shoot --> Align: base drifted off centre / pump OFF
    Shoot --> Search: fire lost or vision stale / pump OFF
    Shoot --> Fault: sweep overran planned time + 1 s

    Check --> Char: fire still seen after 0.5 s settle
    Check --> Search: no-fire frames span 2 s
    Check --> Fault: vision stale for 1.5 s

    Hold --> Char: range moved over 5 cm
    Hold --> Align: base drifted off centre
    Hold --> Search: fire lost
    Hold --> Home: new START14 / SCL20 press

    Range --> Char: park finished and fresh valid range
    Range --> Search: fresh no-fire frame

    Fault --> Wait: ESP32 reset (bridge reboots it at next start)
```

## Events that apply to (almost) every state

| Event | From | To | Notes |
|---|---|---|---|
| `STOP` from Pi (Ctrl+C, bridge error) | any state | 8 Fault | Pump off, wheels coast, stepper driver disabled. |
| `RANGE_UNKNOWN` from Pi (fire seen, depth invalid) | 2, 3, 4, 5, 6, 7, 9, 11 | 10 Wait for valid distance | Pump off, base stops, pending aim cancelled. Ignored in 0, 1, 8. The post-home park move is **not** cancelled. |
| Limit switch hit while moving toward home | any state except 1 | 8 Fault | Unexpected contact. |
| Limit switch still pressed 5 full steps (9 deg) below the 90 deg reference | any state except 1 | 8 Fault | `ERR,HOME_SWITCH_DID_NOT_RELEASE`. |

"Fire lost" means no fresh fire: the last observation is older than 1.5 s or
reports no detection. A fire seen in the last 3 s is remembered through brief
detection dropouts.

## What each state does

| # | State | Actions while in it | Pump | Wheels | Stepper |
|---|---|---|---|---|---|
| 0 | Wait for start | Wait for Pi `START` or a new button press. Pi sends `TRACK_START` first. | off | off | disabled |
| 1 | Homing | If the switch is already pressed, back off up to 8 deg first. Seek up toward the switch (max 130 deg). On first contact keep the driver on, push 2 more full steps (3.6 deg), hold until the switch reads pressed for 30 ms. Contact point = 90 deg. | off | off | on |
| 2 | Search | Lower nozzle to 0 deg (horizontal), about 19 s. This park move always finishes. No scanning: wait for the camera. | off | off | on until parked, then released |
| 3 | Characterize | Decides immediately; never stays. | off | off | stopped, released |
| 9 | Align base | Tank-turn pulses: 45-65/255 PWM, 100-200 ms, one per fresh camera measurement, at least 300 ms coast between pulses. | off | pulsed | released |
| 4 | Drive | Placeholder: forward approach is not implemented; just waits. | off | off | released |
| 5 | Calculate and aim | Send `AIM_REQUEST,id,distance,-30,85`. Pi replies `AIM_SWEEP_RESULT` (calculated angle plus sweep start/end/rate). Move nozzle to the sweep start. | off | off | moving |
| 6 | Shoot | One upward pass from sweep start to end (default calculated angle -5 to +5 deg at 5 deg/s, about 2 s). | **on** only if wet and base aligned | off | moving |
| 7 | Fire check | Wait 0.5 s for spray to settle, then watch the camera. | off | off | released |
| 10 | Wait for valid distance | Idle until depth is valid again or the Pi reports no fire. Never times out. | off | off | stopped (except post-home park) |
| 11 | Hold aim | Dry run finished: hold the elevation; re-aim if the target moves. | off | off | released |
| 8 | Fault | Everything off. Only a reset leaves this state. | off | off | disabled |

The stepper driver is released between moves; the nozzle is expected to stay
put mechanically. Moving it by hand invalidates the homed position.

## Mode differences (not in the diagram)

- **Without `--align-base`** (no tracking session): Characterize skips Align
  base; the Pi sends `FIRE` instead of `TRACK` observations.
- **Practice mode** (`practice_aim.py`): wheels and pump are forced off,
  Align base is never entered, and aiming also needs a bearing measured in the
  last 0.5 s (otherwise Wait for valid distance).
- **`--point-aim-only`**: no sweep plan. Dry firmware goes Calculate and aim
  -> Hold aim; wet firmware shoots 3 s at the fixed angle, then Fire check.
- **FireTurretScan sketch**: same states and transitions. In Search, after the
  park move, the base pivots in step-and-look steps until the first fire frame
  (then Search -> Characterize as above), or until an estimated 360 deg, 3 minutes
  or no wheel motion, after which it waits in Search with wheels off.
- **Demo/mock firmware** (`TURRET_DEMO_MODE=true`): `MOCK_START` goes
  Wait for start -> Search with simulated homing; all actuator outputs are off.
