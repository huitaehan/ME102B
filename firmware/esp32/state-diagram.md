# ESP32 state machine

Fire confirmation comes from Pi vision only; the flame sensors were removed.
Power removal is a physical condition outside the firmware enum.

```mermaid
stateDiagram-v2
    [*] --> Wait
    state "0 Wait for start" as Wait
    state "1 Homing" as Home
    state "2 Search" as Search
    state "3 Characterize" as Characterize
    state "4 Drive (placeholder)" as Drive
    state "5 Calculate and aim" as Aim
    state "6 Shoot" as Shoot
    state "7 Fire check" as Check
    state "8 Fault" as Fault
    state "9 Align base" as Align
    state "10 Wait for valid distance" as Range
    state "11 Hold aim (pump disabled)" as Hold

    Wait --> Home: Pi START after handshake or new button press
    Home --> Search: Limit establishes 90 deg, then park forward horizontal
    Home --> Fault: 30-second timeout or switch/travel fault
    Search --> Home: New start-button press
    Search --> Characterize: Back-off complete and fresh camera fire
    Characterize --> Align: Tracked target needs horizontal alignment
    Align --> Characterize: Fresh bearing aligned and settled
    Align --> Search: Fire or bearing lost
    Align --> Fault: Alignment timeout
    Characterize --> Aim: Fresh fire and valid in-range distance
    Characterize --> Drive: Valid out-of-range target
    Characterize --> Search: Fire absent or stale
    Drive --> Characterize: Fresh target now in range
    Drive --> Search: Fire absent or stale
    Aim --> Shoot: Lower sweep angle reached, or legacy full/mock shot
    Aim --> Hold: Point-only AIM_ONLY and elevation complete
    Hold --> Characterize: Fresh target range changed
    Hold --> Search: Fire absent or stale
    Hold --> Range: Fire depth unknown
    Hold --> Align: Target no longer centred
    Aim --> Fault: Calibration missing, invalid solution or reply timeout
    Aim --> Align: Mock bearing no longer aligned
    Aim --> Characterize: Range changes during aiming
    Aim --> Drive: Target out of range
    Aim --> Search: Fire absent or stale
    Shoot --> Check: Wet sweep endpoint or legacy shot complete / pump OFF
    Shoot --> Hold: Dry vertical sweep endpoint / pump OFF
    Shoot --> Align: Wet/real aligned session loses alignment / pump OFF
    Shoot --> Search: Vertical sweep loses target / pump OFF
    Check --> Characterize: Fresh fire after 500 ms settling
    Check --> Search: Fresh no-fire frames span two seconds
    Check --> Fault: Camera stale
    Characterize --> Range: Fire detected but depth unknown
    Aim --> Range: Depth unknown / cancel aiming and stop outputs
    Shoot --> Range: Depth unknown / pump OFF
    Range --> Characterize: Fresh valid range
    Range --> Search: Fresh explicit no-fire
    Fault --> Wait: ESP32 reset
```

- `RANGE_UNKNOWN` also pauses other active states (Search, Drive, Align, Fire
  check); the diagram shows representative paths. Wait for start, Homing and
  Fault retain their start/home/reset gates. Silence in Wait for valid distance
  keeps outputs stopped; it does not reuse the previous range.
- Global `STOP` enters Fault. Every exit from Shoot turns the pump off.
- Start GPIO21 and home GPIO33 use debounced switches to GND. A held start
  button must be released before it can start; the home switch never starts.
- Freshness expires after 1.5 seconds. Example usable range is 0.10-2.00 m.
- Align base can simulate in a mock session or drive TB6612 wheels with explicit
  Pi --align-base opt-in. Physical turns use short pulses with fresh visual
  feedback and a centred settling interval. Forward approach, scanning and
  encoder speed regulation are not implemented. Rear caster is passive.
- Physical firing still requires measured jet calibration and mechanical limits.
  Stepper completion counts commanded steps, not encoder feedback.
- Physical power-off requires switching relevant supplies. A reset starts in
  Wait for start. Pump control must remain inactive during reset/unpowered MCU.
