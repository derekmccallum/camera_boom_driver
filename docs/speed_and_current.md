# Speed, acceleration and current parameters

All speeds are in **microsteps per second (Hz)** and accelerations in **microsteps per second squared**. The sketches use 16 microsteps on a 200-step motor, so **3200 steps = 1 motor revolution**. Every setting lives in the sketch's `config.h`.

Figures marked *estimate* depend on the **estimated 142.2 steps per degree** (from the designed ~16:1 ratio, 3200 x 16 / 360). That value has not been calibrated on the real arm, so every boom-side figure (degrees, degrees per second, move times) scales with the real ratio. Motor-side figures (rpm, steps) do not.

## Driver settings (all sketches 05 to 09)

| Setting | Value | Notes |
|---|---|---|
| Microsteps | 16 | Set over UART. `MICROSTEPS` in `config.h`. The read-back must match exactly |
| Motor current (RMS) | see the table below | Set over UART (the pot is ignored, `I_scale_analog(false)`). The read-back must be within 10 % of the setting, or the motor is never enabled |
| Chopper mode | StealthChop (`en_spreadCycle(false)`), `pwm_autoscale(true)`, `toff(5)` | Quiet. Not changed for speed (see the risks below) |
| `R_SENSE` | 0.05 ohm (sketches 04 to 09; 04 to 08 changed from 0.11 on 2026-11-20) | **Confirmed** from Adafruit's Eagle schematic (R1 and R2, 0.05 ohm, on BRA and BRB; checked 2026-11-20). The board marking "50" agrees. The real current scales with `(R_SENSE + 0.02)`, so a wrong value gives a proportionally wrong current |
| Driver class | `TMC2208Stepper` | Drives the TMC2209 (user-confirmed, chip version 0x21). Not yet changed to the TMC2209 class |
| Peak current | RMS x 1.41 | 800 mA RMS is about 1.13 A peak |

Motor (HANPOSE 17HS4401S): listings say about 1.5 to 1.7 A per phase, so 800 mA RMS is about half of the lower rating. The Adafruit board is rated to 2 A and has no heatsink.

## Parameters by sketch

| Parameter | 05 (tested) | 06 (tested) | 07 (tested) | 08 (tested) | 09 (untested) |
|---|---|---|---|---|---|
| `MOTOR_RMS_CURRENT_MA` | 740 | 740 | 740 | 740 | **800** |
| Seek / measure speed | n/a | 400 Hz | 400 Hz | 400 Hz | **2000 Hz** |
| Run speed | 800 Hz start, 200 to 3200 Hz by `+` / `-` in 200 Hz steps | 400 Hz (`LEG_SPEED_HZ`) | slider 100 to 1600 Hz, default 400 | slider 100 to 1600 Hz, default 400 | slider about 4571 to 12189 Hz, default 4571 (see below) |
| Acceleration | 1600 (`ACCEL`) | 1600 (`ACCEL_STEPS_S2`) | 1600 | 1600 | speed / `RAMP_TIME_S`, i.e. about 5000 at seek, 11427 to 30472 on runs |
| Pause at each end | 1 s between test moves | 1 s | 1 s | 1 s | none: one leg per START |
| `MAX_SEEK_STEPS` | n/a | 64000 | 64000 | 30000 | 36000 |
| `END_MARGIN_STEPS` | n/a | n/a | n/a | 100 | 100 |

In sketch 06 you raised the leg speed to 4000 Hz on the bearing, unloaded. That value is not recorded in the repo, which still shows 400 Hz.

## Sketch 09 in detail

### Seek speed
`SEEK_SPEED_HZ = 2000` is used to find both sensors during calibration and for the first move to home. Acceleration at that speed is 5000 steps/s2.

### Run speed range (set as move time)
The slider range comes from the time to travel `SWEEP_DEG` (180 degrees, ramps included):

| Setting | Value |
|---|---|
| `SWEEP_DEG` | 180 |
| `SWEEP_TIME_FASTEST_S` | 2.5 s (slider maximum) |
| `SWEEP_TIME_SLOWEST_S` | 6.0 s (slider minimum and the default) |
| `RAMP_TIME_S` | 0.4 s (every move ramps up and down over this time, whatever the speed) |

Derived (the formulas are in `config.h`: speed = `SWEEP_DEG` x steps per degree / (time - ramp)):

| | Slowest (default) | Fastest | Seek |
|---|---|---|---|
| Speed | 4571 Hz | 12189 Hz | 2000 Hz |
| Acceleration (speed / 0.4 s) | 11,427 | 30,472 | 5,000 |
| Motor speed | about 86 rpm | about 229 rpm | 37.5 rpm |
| Boom speed (estimate) | about 32 deg/s | about 86 deg/s | about 14 deg/s |
| Distance to ramp down (estimate) | about 914 steps, 6.4 deg | about 2438 steps, 17.1 deg | about 400 steps, 2.8 deg |

Time for a move of D steps is D / speed + `RAMP_TIME_S`. With the estimated ratio a 120 degree move takes about 4.1 s at the slowest and 1.8 s at the fastest. The page shows the estimated time for the current slider position. If the real ratio differs from 142.2, the real times and angular speeds scale with it.

A STOP, a HOME, a STOP & DISABLE and a speed change all use the same ramp rule (acceleration = speed / `RAMP_TIME_S`).

### Working area and margins
- `END_MARGIN_STEPS = 100` (about 0.7 degree): normal moves end this far inside each sensor, so a sensor only trips on lost steps or after a sensor has been moved.
- `MAX_SEEK_STEPS = 36000`: calibration faults if a sensor is not found within this many steps (about 250 degrees at the estimated ratio). At 2000 Hz that is at most 18 s per leg.
- `MIN_TRAVEL_STEPS = 800`, `LEAVE_MAX_STEPS = 2 x 3200`, `ERROR_REZERO_STEPS = 50`, `HALT_TIMEOUT_MS = 3000` as in sketch 08.

## Sketch 11: handheld feel (UNTESTED on hardware; compiles)

Sketch 11 is sketch 10 plus a web slider, **Handheld feel**, 0 to 100 % in steps of 5, default 0 = off. At 0 nothing extra is sent to the stepper, so a move is identical to sketch 10. Above 0, during RUN moves only (not HOME, calibration or back-off), the cruise speed command becomes `base x (1 + depth x env x m(t))`, where `base` is the speed slider, `depth` = `SHAKE_DEPTH_MAX` x slider / 100, `env` is a smooth 0 to 1 envelope and `m(t)` is a random signal in [-1, 1] with zero mean. Everything is in `config.h` (block "Handheld feel") and `shake.h`; `tools/shake_sim` tests it on the host.

| Parameter (`config.h`) | Value | Meaning |
|---|---|---|
| `SHAKE_DEPTH_MAX` | 0.35 | Peak variation at 100 %, +/-35 % of the base speed. My simulation gives an SD of about 11 % of the base speed at 100 %, not the 15 % you guessed: raise it if you want more |
| `SHAKE_UPDATE_MS` | 50 | Speed command update interval (loop() only). Between updates the stepper is not touched |
| `SHAKE_SLOW_*` | weight 0.8, new target every 0.8 to 2.0 s, tau 0.5 s, sd 0.5 | The slow wander. Targets are clipped Gaussian values (clip +/-1), followed through a first-order low-pass |
| `SHAKE_FAST_*` | weight 0.2, new target every 0.15 to 0.40 s, tau 0.1 s, sd 0.5 | The quicker unsteadiness. The sd of 0.5 is my choice; the brief gave none |
| `SHAKE_DEPTH_CHANGE_TIME_S` | 1.0 | The depth follows the slider no faster than `SHAKE_DEPTH_MAX` per second |
| `SHAKE_SLEW_FRACTION` | 0.5 | The command changes by at most 0.5 x acceleration x dt per update |
| `SHAKE_BRAKE_SAFETY` | 0.9 | The command never exceeds 0.9 x sqrt(2 x accel x remaining steps) |
| `SHAKE_FLOOR_FRACTION`, `SHAKE_FLOOR_MIN_HZ` | 0.3, 500 | The command never goes below max(30 % of base, 500 Hz) |
| `SHAKE_MIN_MOVE_RAMPS` | 2.0 | A move shorter than 2 ramp distances (ramp distance = base^2 / (2 x accel) = base x ramp time / 2) has no full trapezoid and is not shaken |
| `SHAKE_END_FADE_NEAR_RAMPS`, `_FAR_RAMPS` | 1.3, 3.0 | `env` falls from 1 (3 ramp distances from the target) to 0 (1.3 ramp distances), so the last stretch is the same as with no shake. `env` also rises from 0 to 1 over the first ramp distance, so a start looks the same as in sketch 10 |

### What I found in FastAccelStepper 2.0.1 (read from the installed source)

- **The acceleration setting is never touched by the shake.** Only `setSpeedInHz()` and `applySpeedAcceleration()` are called. `setSpeedInHz()` changes only the cruise speed target; it does not move the target position or the ramp state.
- **moveTo() braking is planned from the speed the motor is actually at, not from the speed target.** The ramp generator keeps `performed_ramp_up_steps` (the steps needed to stop at the current speed, v = sqrt(2 a s)) and compares it with the remaining steps (`RampControl.cpp`, `_getNextCommand`). Remaining equal to it: DECELERATE (the final brake, at the acceleration setting, whatever the speed target says). Remaining greater: accelerate, coast or decelerate towards the target speed. Remaining smaller: REVERSE, i.e. decelerate to rest past the target and come back.
- **A speed change mid-move is followed at the acceleration setting** (up: ACCELERATE along the ramp curve; down: DECELERATE along it). While it follows the ramp curve, remaining minus braking steps never goes negative: acceleration is clipped near the end (half of the remaining margin when it is under 512 steps), and coasting is cut short so the final brake starts exactly on the equality. So a speed command that rises near the end cannot make the move overshoot, as long as the acceleration setting stays the same.
- **The only ways to reach the REVERSE (overshoot) branch** are changing the acceleration mid-move (`recalc_ramp_steps` recomputes the braking steps from the current speed with the new acceleration; a lower acceleration gives more braking steps) or `forceStop()`. The shake never changes the acceleration. **This already applies to sketch 10: moving the speed or ramp slider to a lower speed, or a longer ramp, within the last one or two ramp distances of a RUN or HOME move can make the stepper overshoot the target and come back. The target is only END_MARGIN_STEPS (100) from a sensor, so a sensor can trip. Not new in sketch 11 and not changed there.**
- `getCurrentPosition()` leads the step pin and the queue can hold up to 32 commands; `getPositionAfterCommandsCompleted()` is the ramp generator's own view and is what the sketch uses for the distance to the target. A speed command reaches the pins after the queued commands (not measured; probably tens of milliseconds at high speed). The host simulation has no such pipeline.

### The invariants and how they are met

1. The acceleration setting stays `accelFor(base, ramp)` all move long (only the speed is sent). The speed or ramp slider still changes it exactly as in sketch 10.
2. The command is slew-limited to 0.5 x acceleration. **Exception, found while writing this: the braking ceiling (3) has priority.** Riding a ceiling of 0.9 x sqrt(2 a r) needs the command to fall at up to 0.81 a, which is more than 0.5 a, so both cannot hold in the last stretch. I let the ceiling win, because the stepper already brakes at 1.0 a at the end of every sketch 10 move. Holding 0.5 a there would start the slowdown about twice as far from the end (ceiling sqrt(a r)) and add roughly 0.4 ramp times to every shaken move. In the simulation the ceiling cuts only within about 1.2 ramp distances of the target, and the largest command drop it forces is 0.91 a x dt. Everywhere else the slew limit holds.
3. The command never exceeds the braking ceiling at the distance left (floor wins where the ceiling is lower, which only happens in the last few steps, when the stepper is already in its final brake). The ceiling cuts the command from about 1.23 ramp distances out, even at 5 %, so the last stretch of a shaken move is a little gentler and longer than sketch 10's. The mean slowdown is +1.0 % at 5 %.
4. `env` is 0 at the start and fades in over the first ramp distance.
5. The shake runs only while the state is MOVING with purpose RUN. STOP, STOP & DISABLE, HOME, a sensor trip, a new move and arrival all switch it off (`shakeMove.end()`), and `startMoveTo()` always sets the plain base speed first.
6. Moves under 2 ramp distances are not shaken.
7. `applyMotionParams()` keeps the speed slider's value (`appliedBaseHz`) and the speed command sent to the stepper (`appliedCmdHz`) apart. While the shake is active a slider change only updates the acceleration there; `shakeUpdate()` then slews the command to the new base.
8. At 0 % the generator never asks to send a speed (checked in the simulation: zero commands, same move time to the millisecond).

### Simulation results (`tools/shake_sim`, 3000 random cases per level, base 4571 to 12189 Hz, ramp 0.4 to 2.0 s)

| Slider | SD of speed / base (mid-move) | Mean move time vs no shake | 95th percentile | Worst | Fastest |
|---|---|---|---|---|---|
| 5 % | 0.6 % | +1.0 % | +2.2 % | +2.6 % | -0.7 % |
| 25 % | 2.8 % | +1.0 % | +2.4 % | +4.0 % | -3.4 % |
| 50 % | 5.6 % | +1.1 % | +3.8 % | +8.4 % | -6.7 % |
| 75 % | 8.4 % | +1.2 % | +5.5 % | +13.1 % | -10.1 % |
| 100 % | 11.1 % | +1.3 % | +7.4 % | +18.1 % | -13.3 % |

(Full 180 degree sweeps, estimated 142.2 steps/degree.) The mean slowdown is about +1.0 % at any level, from the braking ceiling shaping the last stretch, plus about +0.3 % at 100 %. I think that extra comes from clamping the upward excursions at `LEG_SPEED_MAX_HZ` at the fast end of the speed slider (+1.7 % mean in the fast third of the speed range at 100 %, +0.9 % in the slow third), but I did not isolate it. Individual moves vary a lot more than the mean: at 100 % one move in twenty is more than 7 % slower and the fastest is 13 % faster, which is the intended take-to-take variation. The model is a trapezoid with braking, not the real stepper.

### Risks (sketch 11)

- **Not run on hardware.** The sketch compiles for the ESP32 (core 3.3.12, 2026-12-02) and `shake.h` is host-tested, but nothing has run on the real stepper.
- **The feel is a first guess.** The numbers were not tuned by eye. At 100 % the SD of the speed is about 11 % of the base, below the +/-15 % you expected.
- **Torque and speed headroom.** Speed excursions of up to +35 % at the fast end of the speed slider are clamped at `LEG_SPEED_MAX_HZ` (12189 Hz, estimated 229 rpm), which is itself untested loaded on a 12 V supply (see Risks above). The acceleration is the base's, so the motor never sees more than the sketch 10 acceleration, but the commanded speed in the middle of a move is higher than base for about half the time.
- **The ramp slider also limits the feel.** The slew limit per update is 2.5 % of the base speed divided by the ramp time in seconds: 6 % at 0.4 s, 1.25 % at 2 s. A typical slow-wander slope at 100 % is about 1.7 % per update, so with long ramps the wander is visibly flattened. Long ramps with fast speeds also leave less of a sweep for the shake (the fades use the ramp distance, base x ramp time / 2); at 2 s and 12189 Hz a full sweep is only just long enough to be shaken.
- **Mid-move slider changes can still overshoot** (see the finding above): a sketch 10 behaviour that shake does not make better or worse.
- **Pipeline lag and rounding are not modelled.** The ceiling is evaluated from the ramp generator's position, but a speed command reaches the pins after the queued commands. If the real stepper behaves differently near the end of a move, watch the end positions and the sensors first.
- **Web STOP still needs WiFi** (not an e-stop), as in sketch 10.

## Sketch 12: handheld feel presets (UNTESTED on hardware; compiles)

Sketch 12 is sketch 11 with the Handheld feel slider replaced by four buttons. Nothing else changed: the shake algorithm, the invariants listed above (acceleration never touched, slew limit, braking ceiling, fade-in, STOP and sensor trips switch it off, short moves not shaken, Off identical to sketch 10), calibration, STOP, STOP & DISABLE, HOME, OTA and the speed and ramp sliders all behave as in sketch 11. The one change in `shake.h` is that the generator takes the **depth directly** (a fraction of the base speed) instead of a percentage of a maximum; it clamps whatever it is given to 0 to `SHAKE_DEPTH_LIMIT`.

### The presets

The percentage on a button is the **peak speed variation**: the speed command is at most `base x (1 + depth)` and at least `base x (1 - depth)` (before the clamps at `LEG_SPEED_MAX_HZ` and the floor). It is no longer a percentage of a maximum. Subtle (0.35) equals sketch 11's slider at 100 %.

| Preset | Index (`/shake?level=N`) | Depth (peak) | SD of speed / base, mid-move (simulation) | Extremes seen in 3000 sweeps, speed / base | Mean move time vs no shake | 95th percentile | Slowest / fastest move |
|---|---|---|---|---|---|---|---|
| Off | 0 | 0 | none: nothing is sent to the stepper | 1.00 | 0 | 0 | 0 / 0 |
| Subtle | 1 | 0.35 | 11.1 % | 0.66 to 1.33 | +1.3 % | +7.4 % | +18.1 % / -13.3 % |
| Natural | 2 | 0.50 | 15.5 % | 0.51 to 1.48 | +1.7 % | +10.8 % | +27.6 % / -18.4 % |
| Shaky | 3 | 0.60 | 18.3 % | 0.42 to 1.57 | +1.9 % | +13.3 % | +34.7 % / -21.7 % |

(`tools/shake_sim`, 3000 full 180 degree sweeps per preset, base speed 4571 to 12189 Hz, ramp 0.4 to 2.0 s, estimated 142.2 steps/degree.) The **typical swing** (one standard deviation of the speed over the middle of a move) is about a third of the peak at every preset, so Natural wanders by about +/-16 % most of the time and touches +/-50 % rarely. The model is a trapezoid with braking, not the real stepper. All presets slow a move on average by 1 to 2 %; individual takes differ much more (a Shaky take can be a third slower or a fifth faster than a plain one), which is the intended take-to-take variation but is a lot at Shaky.

### Where to change them

`config.h`, block "Handheld feel": the two arrays `SHAKE_PRESET_DEPTH` and `SHAKE_PRESET_NAMES`. They are the only place the names and numbers exist: the page builds its buttons from the status JSON (`shake`, `shakeNames`, `shakePct`), and the serial output reads the same table. Change a depth or a name and nothing else. Adding or removing a line in **both** arrays changes the number of buttons (`SHAKE_PRESET_COUNT` follows by itself; 1 to 8 presets). `SHAKE_PRESET_DEFAULT` (0 = Off) is the preset after boot; the choice is not saved.

Compile-time checks (`shake.h`; I tried bad tables on the host and each is rejected): the first depth is 0, the depths never decrease, none is above 0.6, the two arrays have the same length, names are 1 to 16 printable ASCII characters without a quote or backslash (they go into JSON), the default is a valid index, and `SHAKE_FLOOR_FRACTION` stays below `1 - SHAKE_DEPTH_LIMIT` (the largest depth, computed). With the present table the lowest modulated speed is 0.4 x base against the 0.3 floor.

| Parameter (`config.h`) | Value | Meaning |
|---|---|---|
| `SHAKE_PRESET_DEPTH` | 0, 0.35, 0.50, 0.60 | Peak variation of each preset |
| `SHAKE_PRESET_NAMES` | Off, Subtle, Natural, Shaky | Button names (the page adds the peak percentage) |
| `SHAKE_PRESET_DEFAULT` | 0 | Preset after boot |
| `SHAKE_DEPTH_LIMIT` | 0.60 (computed) | Largest preset depth, used by the asserts and as a clamp in the generator |
| `SHAKE_DEPTH_RATE_PER_S` | 0.35 | The depth follows the chosen preset no faster than this: sketch 11's 0.35 per second in absolute terms |

### Switching preset mid-move

The depth eases at 0.35 per second, so the change takes |new - old| / 0.35 s: Off to Subtle 1.0 s, Off to Natural 1.4 s, Off to Shaky 1.7 s, Shaky to Subtle 0.7 s, Natural to Subtle 0.4 s. The simulation checks this (Off to Shaky, Shaky to Off, Shaky to Subtle, Natural to Subtle at 2 s into a full sweep): the depth moves by at most 0.0175 per 50 ms update, the slew limit and the braking ceiling hold throughout, there is no overshoot, and after Shaky to Off the shake switches itself off before the end of a slow sweep (when the move is short, the depth may still be easing when the move ends; the shake then ends with the move). Choosing Off on a move that was never shaken sends nothing.

### Web page

A row of buttons at least 48 px high, labelled from the board ("Off", "Subtle 35 %", "Natural 50 %", "Shaky 60 %"), the active one highlighted and the row disabled while the state is DISABLED. A press highlights the button at once. The highlight stays on the pressed preset until a status poll shows the board has it (or 3 s have passed), so a poll that was already in flight cannot flip it back; only the reply to the latest press counts, and a reply showing another preset means the board refused the press. `/shake?level=N` clamps N to 0 to `SHAKE_PRESET_COUNT - 1` and is ignored while DISABLED, like `/speed` and `/ramp`; a missing `level` gives 400 and a value that is not a number counts as 0 (Off). `/shake?pct=...` no longer exists.

### Risks (sketch 12)

- **Not run on hardware.** It compiles (esp32 core 3.3.12, 2026-12-02), the simulation passes and the page logic was tested against a stubbed DOM, but nothing has run on the stepper or in a real browser or tablet.
- **The preset values are guesses**, chosen by you from sketch 11's slider, not tuned on footage.
- **The upper excursions are clamped at the fast end of the speed slider.** The command never exceeds `LEG_SPEED_MAX_HZ` (12189 Hz), so the variation is one-sided when the base speed is above `LEG_SPEED_MAX_HZ / (1 + depth)`: above about 9029 Hz for Subtle, 8126 Hz for Natural and 7618 Hz for Shaky. That is the upper 41 %, 53 % and 60 % of the speed slider's range (a 180 degree sweep faster than about 3.2 s, 3.5 s and 3.7 s). The peak speed the motor sees is up to 1.57 x the slider at Shaky, up to the same untested-loaded 12189 Hz as before.
- **Take-to-take timing varies a lot at Shaky:** in the simulation a Shaky sweep was up to 35 % slower and 22 % faster than the plain move (the 95th percentile is +13 %). A shot that has to land on a mark at a given time will not do so at Natural or Shaky.
- **A deep dip is slow:** the speed can fall to 0.4 x base (the floor is 0.3 x base), which is under 2000 Hz at the slowest speed setting, and the slew limit and the braking ceiling still apply unchanged. All the sketch 11 risks (slider overshoot, the ramp slider flattening the wander, no pipeline model, web STOP is not an e-stop) apply unchanged.
- **Presets are not saved.** After a reboot the preset is Off.
- **Sketch 11's `/shake?pct=N` is gone.** A tablet showing a cached sketch 11 page would get a 400 from the new firmware until it reloads.

## Sketch 13: combined current budget (UNTESTED)

Sketch 13 adds the carriage axis. Both drivers are set from the sketch and run from the same 12 V supply, whose voltage, current rating and polarity are NOT confirmed (its label has not been read).

| Axis | Setting | About this much real current (RMS) |
|---|---|---|
| Arc | `MOTOR_RMS_CURRENT_MA` = 800 | about 800 mA |
| Carriage | `CARRIAGE_RMS_CURRENT_MA` = 500 | about 500 mA (assumes 0.05 ohm on the second board, not checked) |
| Total | | about 1.3 A RMS, if both motors are enabled and holding |

- This is motor RMS current, not supply current. At 12 V the supply draws less than the motor current while holding (a chopper driver converts voltage down), but the peak draw while both motors accelerate is higher and depends on speed. I have not measured it. Check the brick's label before running both axes hard, and keep the 3 A fuse plan in mind.
- With `CONCURRENT_AXES_ALLOWED` false (the default) only one axis accelerates at a time, but both stay enabled and holding between moves, so the holding current of both is always there. `CONCURRENT_AXES_ALLOWED` true is untested: both move at once and the peaks add.
- Sketch 13: the carriage speeds (5 to 80 mm/s, default 30; 80 steps/mm with the old 20-tooth pulley gives 400 to 6400 steps/s) and the ramp (0.5 s) are first guesses. 80 mm/s is only 2 motor revolutions per second (120 rpm). A rough calculation from the 17HS4023's listed 4.0 ohm and 3.2 mH (not a datasheet torque curve) puts the voltage it needs at 0.7 A and 120 rpm at about 5 V, well inside 12 V, so torque loss with speed should not limit it at these speeds. Still check `CARRIAGE_SPEED_MAX` loaded before relying on it.
- **Sketch 14 (2026-12-18): 30-tooth carriage pulley and faster limits.** The pulley is now 30-tooth (user): 60 mm per motor revolution, **53.33 steps/mm** (CALCULATED, was 80). The speed range is 5 to **200 mm/s** (`CARRIAGE_SPEED_MAX`, the user's choice, was 80; default 30 and seek 20 mm/s unchanged), which is 267 to **10,667 steps/s** (default 1600, seek 1067). 200 mm/s is **3.33 motor revolutions per second (200 rpm)**. The same rough method (listed 4.0 ohm and 3.2 mH plus an estimated back-EMF from the listed holding torque, not a datasheet torque curve) gives very roughly 6 to 9 V needed at 0.7 A and 200 rpm: still under 12 V, but with less margin than at 120 rpm, so torque may begin to fall near the top speed. Not verified on the loaded carriage: check that manual moves at 200 mm/s with the camera fitted lose no steps (Calibrate radius should measure the same travel afterwards). Sketch 13 is unchanged (20-tooth, 80 steps/mm, 5 to 80 mm/s) and must not be flashed on the carriage as now built until its steps/mm is changed.
- Do not raise `CARRIAGE_RMS_CURRENT_MA` above 700: the motor is a Usongshine 17HS4023 pancake (model from its label, user 2026-12-15), listed at 0.7 A per phase (one listing says 1.0 A). 500 mA gives very roughly 9 to 10 N.cm holding (torque scales with current, an estimate), against an estimated 1 to 2 N.cm needed to accelerate about 1 kg at the planned ramps and to hold it against the centrifugal pull of a fast arc swing. With the 30-tooth pulley (sketch 14) the motor needs 1.5 times the torque for the same carriage force (pitch radius about 9.5 mm instead of 6.4 mm), so roughly 1.5 to 3 N.cm, still well below the estimated 9 to 10 N.cm; `CARRIAGE_RMS_CURRENT_MA` stays 500.

## Sketch 14: radius profile (UNTESTED on hardware; compiles)

During a boom RUN move the carriage follows a curve of the boom's progress p (0 to 1 = the fraction of the RUN move's distance done, from the boom's actual step position). It moves only between p0 = `PROFILE_START_FRAC` and p1 = `PROFILE_END_FRAC`; u = (p - p0) / (p1 - p0), clamped to 0..1. Since 2026-12-18 **p0 = 0 and p1 = 1** (they were 0.10 and 0.90): the curve spans the whole RUN move, so u = p and the arm starts and finishes with the boom. The curves are flat at both ends and follow the boom's position, so the arm also slows with the boom's own ramps. Radii are in mm from the IN sensor. The code is in `profile.h`, host-tested by `tools/profile_sim`.

| Mode | r(u) | Start | End | Peak dr/du | Peak d2r/du2 |
|---|---|---|---|---|---|
| In then back out | Outer - span (1 - cos 2 pi u) / 2 | Outer | Outer (Inner at mid-travel) | pi span | 2 pi^2 span |
| Start out, go in | Outer - span (1 - cos pi u) / 2 | Outer | Inner | pi span / 2 | pi^2 span / 2 |
| Start in, go out | Inner + span (1 - cos pi u) / 2 | Inner | Outer | pi span / 2 | pi^2 span / 2 |

span = Outer - Inner, at least `PROFILE_MIN_SPAN_MM` (5 mm). Both are clamped to the carriage working range.

### Feasibility check (before every profile START)

T_active = (p1 - p0) x distance / v_peak (now 1.0 x distance / v_peak), with v_peak = min(base speed x (1 + preset depth), `LEG_SPEED_MAX_HZ`): the handheld feel's worst case, capped at the boom's top speed. This is a LOWER bound on the time from p0 to p1: with the whole move as the window the boom's ramps are inside it and the real time is longer. The checks below stay upper bounds at every p, ramps included: the carriage speed is dr/dp x p', and p' = boom speed / distance is never above v_peak / distance (during a ramp it is lower); the acceleration is r''(p) p'^2 + r'(p) p'', with |p''| never above a_boom / distance. Each term is bounded by its own peak, so the sum is conservative.

- Peak carriage speed = k1 x span / T_active (k1 = pi for the dip, pi/2 one-way).
- Peak carriage acceleration = k2 x span / T_active^2 (k2 = 2 pi^2 for the dip, pi^2/2 one-way), **plus** k1 x span x a_boom / ((p1 - p0) x distance) whenever the boom can change speed inside the window (its start or end ramp reaches into the window, or a handheld feel preset is on; with p0 = 0 and p1 = 1 a ramp is always inside, so this term now always applies). The second term is my addition to the brief's formula: the carriage's acceleration is r''(u) u'^2 + r'(u) u'', and u'' is not zero while the boom accelerates. a_boom is the boom's acceleration setting (speed / ramp), an upper bound because FastAccelStepper never exceeds it. It makes the check stricter, never looser.
- `tools/profile_sim` checks this against a brute-force simulation of 2052 trapezoidal and triangular boom moves with p0 = 0, p1 = 1 (distances 1500 to 25,600 steps, every speed from the slowest to the fastest, ramps 0.4 to 2.0 s, and sine and square-wave handheld-feel worst cases at every preset): the simulated peak never exceeds the bound; it reaches 100 % of the speed bound on long moves and at most 86 % of the acceleration bound.
- Limits (since 2026-12-18): `PROFILE_SPEED_MARGIN` (0.8) x `CARRIAGE_SPEED_MAX` (200 mm/s) = **160 mm/s**, and 0.8 x `CARRIAGE_FOLLOW_ACCEL_MAX` (400 mm/s^2) = **320 mm/s^2** (they were 64 mm/s and 160 mm/s^2). The other 20 % is headroom for the position correction.
- Both needs scale with the span, so the refusal message gives the largest span that would pass: span x min(160 / needed speed, 320 / needed acceleration).
- The check uses the distance of THIS move (from where the boom is now to the end START goes to). After a STOP mid-leg, the next START has a shorter move, so the same span may be refused.
- The check is made at START (and again just before the boom starts, after positioning the arm). Raising the speed or ramp slider during a profile run is NOT re-checked: the carriage then falls behind (it is capped at 200 mm/s and 400 mm/s^2) and the larger tracking error is recorded. The same holds for choosing a stronger handheld-feel preset mid-run.

Examples from `tools/profile_sim` (15,600 steps of travel, about 110 degrees at the estimated 142.2 steps/degree; ramp 0.4 s; no handheld feel; whole-move window, 160 mm/s and 320 mm/s^2 limits, 2026-12-18):

| Boom speed | Largest dip (In then back out) | Largest one-way |
|---|---|---|
| 4571 Hz (slowest, 6 s for 180 degrees) | 80.1 mm | 203.3 mm |
| 12189 Hz (fastest, 2.5 s for 180 degrees) | 17.6 mm | 52.6 mm |

(With the 10 % to 90 % window and the old 64 mm/s and 160 mm/s^2 these were 55.6 / 111.2 mm and 6.0 / 18.7 mm.) With the old travel (up to 250 mm) the largest one-way span at the slow speed was close to the working range. With the travel now about 400 mm (user, 2026-12-27; working range about 390 mm) it is only about half of it, so a full-range profile exceeds the default limits even at the slowest boom speed (sketch 15 on Warn runs it and the arm lags). At fast boom speeds only a small profile is possible: the acceleration term limits it. With Shaky (60 %) the slow case is limited further, because v_peak is 1.6 x the base and the boom-acceleration term applies.

### Following

Every `PROFILE_UPDATE_MS` (20 ms) loop() reads the boom's position and speed, computes the profile point r and its rate (the shape's slope x the boom's speed / distance, a feed-forward), and sends the carriage `setSpeedInHz(|v|)` + `moveTo(r + lead)`, where v = feed-forward + `PROFILE_TRACK_GAIN_PER_S` (3 /s) x position error, capped at `CARRIAGE_SPEED_MAX`, and lead = 1.5 x the braking distance at that speed (`PROFILE_LEAD_BRAKING_FACTOR`), so the speed command sets the pace and the carriage does not brake between updates. The target is clamped to Inner..Outer. The acceleration is set once to `CARRIAGE_FOLLOW_ACCEL_MAX` when the follow begins and never changed during it. In the simplified model in `tools/profile_sim` the largest error is 0.1 to 0.4 mm for feasible settings, including the largest span the check allows at the fastest boom; the real figure must be measured.

End of the run: with p1 = 1 the arm finishes with the boom, so the tracking lag can leave the carriage a few mm short of the end radius when the boom arrives (in the model it is under 0.01 mm, but the model has no command queue). The firmware then sends the carriage to the end radius at the manual carriage speed (settle), it holds for 300 ms and parks. A START pressed while the arm is still settling is refused with "START refused: the arm is still finishing the radius profile (moving to its end radius). Wait a moment, then press START again", whatever `CONCURRENT_AXES_ALLOWED` or the profile mode says. The distance from the end radius when the boom stopped is shown on the page and with `?`.

`CARRIAGE_FOLLOW_ACCEL_MAX` = 400 mm/s^2 (21,333 steps/s^2 at 53.33 steps/mm; the user's choice 2026-12-18, was 200) is about 0.04 g; the profile may use up to 320 mm/s^2 (0.8 x). A normal carriage move at full speed accelerates at 200 mm/s over 0.5 s = 400 mm/s^2 too. My rough estimate is that the 17HS4023 at 500 mA (very roughly 9 N.cm, so about 9.4 N at the 9.5 mm pitch radius of the 30-tooth pulley; it was about 14 N on the 20-tooth pulley) could accelerate a 1 kg carriage (a guess) at about 9 m/s^2 before friction and the fall of torque with speed, some 23 times harder than 400 mm/s^2, so torque is not the limit. The drop arm and camera swinging like a pendulum is: a camera hanging on the drop arm tilts by roughly acceleration / g while the carriage accelerates, about 2 degrees at 320 mm/s^2 (atan(0.32 / 9.81) = 1.9 degrees), and may then sway. If the camera sways on footage, lower `CARRIAGE_FOLLOW_ACCEL_MAX` (the largest allowed spans fall with it). Not yet verified on the loaded carriage.

### Combined current with both motors moving at once (UNTESTED)

The profile is the first time both motors accelerate and move together (whatever `CONCURRENT_AXES_ALLOWED` says). The motor RMS currents are the same as in sketch 13: about 800 mA (arc) + 500 mA (carriage) = 1.3 A RMS of motor current. My rough estimate of the draw from the 12 V supply: coil losses of about 3.2 W (arc, 2 coils x 0.8^2 x 2.5 ohm measured) + 2 W (carriage, 2 x 0.5^2 x 4.0 ohm listed), plus the mechanical power (a few W for the arc at the fast end, well under 1 W for the carriage) and the driver losses, so roughly 6 to 10 W, under 1 A at 12 V on average, with higher short peaks while both accelerate. Not measured. The 12 V brick's voltage, current rating and polarity are still NOT confirmed (its label has not been read). Measure the supply current with both motors running a profile at the fastest feasible settings before relying on it, and keep the 3 A fuse plan.

## Tuning sketch (sketch 15, UNTESTED on hardware; compiles)

Sketch 15 is sketch 14 with nine performance limits made live settings (page section "Tuning", `/tune?key=K&value=V`, serial `t`). The hard range of each is a compile-time `TUNE_<NAME>_MIN / _MAX` in `config.h`; every range is a FIRST GUESS, deliberately wide so the user can run above what the hardware can do and tune down. A value inside a range is not known to be safe. The defaults are sketch 14's constants (same names in `config.h`).

| Setting (`/tune` key) | Range | Default | Applied | What limits it physically |
|---|---|---|---|---|
| Carriage max speed (`cspeedmax`) | 5 to 400 mm/s, step 5 | 200 mm/s (`CARRIAGE_SPEED_MAX`) | at the start of the next manual move; the follower's at the start of the next profile run; the manual speed slider's top follows it | Pancake motor torque falling with speed on 12 V. 400 mm/s is 21,333 steps/s, 6.7 motor rev/s (400 rpm). My rough estimate from the listed 4.0 ohm and 3.2 mH: about 5.5 V of resistive and inductive drop at 0.7 A and 400 rpm before back-EMF, so the usable top speed has to be found on the bench |
| Carriage manual-move acceleration (`caccel`) | 50 to 5000 mm/s^2, step 50 | 400 mm/s^2 (new `CARRIAGE_MOVE_ACCEL_MMPS2`; 200 mm/s / 0.5 s in sketch 14) | at the start of the next GO / IN / MID / OUT move and the profile's move to its start radius. Calibration and Check carriage steps keep 20 mm/s and 0.5 s (40 mm/s^2) | Motor torque, lost steps, and the camera swinging on the drop arm (below) |
| Profile follower acceleration (`faccel`) | 50 to 5000 mm/s^2, step 50 | 400 mm/s^2 (`CARRIAGE_FOLLOW_ACCEL_MAX`) | once, when the follow starts | As above. Too low a value makes the arm lag the curve |
| Carriage motor current (`ccurrent`) | 300 to 700 mA RMS, step 50 | 500 mA (`CARRIAGE_RMS_CURRENT_MA`) | written over UART when both motors are at rest, then read back (steps of about 57 mA with 0.05 ohm, so the read-back differs a little) | Motor heat: the 17HS4023 is listed at 0.7 A per phase; 0.7 A in 2 coils of 4.0 ohm is about 3.9 W in the motor. Driver heat |
| Arc motor current (`acurrent`) | 400 to 1500 mA RMS, step 50 | 800 mA (`MOTOR_RMS_CURRENT_MA`) | written over UART when both motors are at rest, then read back | Motor heat (listed 1.5 to 1.7 A; 1.5 A in 2 coils of about 2.5 ohm measured is about 11 W) and driver heat: the Adafruit TMC2209 has NO heatsink. Watch the driver temperature flags (otpw, t120 and up) |
| Arc fastest 180 degree sweep (`sweep`) | 1.0 to 6.0 s, step 0.1 | 2.5 s (`SWEEP_TIME_FASTEST_S`) | sets the arc speed slider's top end at once; a move under way keeps the top end it started with; the slider value is capped at the next move | Motor torque at speed on 12 V. 1.0 s is 42,660 steps/s at the ESTIMATED 142.2 steps/degree (800 motor rpm). My rough estimate: at 1.5 A and 800 rpm the inductance of the 17HS4401S alone (2.8 to 3.8 mH listed) needs more than 12 V, so the motor will very likely stall long before 1.0 s. Below the 50,000 steps/s cap (`TUNE_STEP_RATE_CAP_HZ`) and FastAccelStepper's 200,000 steps/s per stepper on the ESP32 |
| Profile tracking gain (`gain`) | 0.5 to 10 per s, step 0.1 | 3 per s (`PROFILE_TRACK_GAIN_PER_S`) | when the follow starts | Too high may hunt or oscillate around the curve on the real stepper (the simplified model does not show it) |
| Profile feasibility check (`feas`) | Refuse / Warn / Off | Warn (new `PROFILE_FEASIBILITY_MODE` = 1) | at the next profile START | Refuse = sketch 14. Warn = START goes on and the need, the limits and "the arm may lag the curve" are shown. Off = no check |
| Profile margin (`margin`) | 0.5 to 1.0, step 0.01 | 0.8 (`PROFILE_SPEED_MARGIN`) | at the next profile START | The headroom left for the position correction |

**Carriage travel (2026-12-27).** The travel between the IN and OUT sensors is now about 400 mm (user). In sketch 15 `CARRIAGE_MAX_TRAVEL_MM` is 420 (was 270) and `CARRIAGE_MAX_SEEK_MM` 450 (was 300). Seeks have no time limit, only this distance: 450 mm at 20 mm/s (`CARRIAGE_SEEK_SPEED_MMPS`) takes about 23 s, so Calibrate radius can take about 45 s in all (400 mm each way). The working range, sliders and profile limits follow the measured travel. Sketches 13 and 14 still use 270 and 300 mm and will fault on calibration with the longer travel.

**Camera sway.** The camera on the drop arm tilts by roughly atan(acceleration / g) while the carriage accelerates: about 3 degrees at 500 mm/s^2, 9 degrees at 1500 mm/s^2, 17 degrees at 3000 mm/s^2 and 27 degrees at 5000 mm/s^2, and it swings back when the acceleration stops. This, not the motor, is likely to set the acceleration limits for footage. Check on camera.

**Lost steps.** A stalled or slipping motor gives no error until a sensor trips. Run "Check carriage steps" after each change: it reports the difference between where the IN sensor stops the carriage and position 0 (more than 0.5 mm = steps lost). There is no equivalent for the arc yet: a RESET re-measures its travel (compare the step count with the earlier one).

**What does not change.** Speed and acceleration are only ever set when a move starts (the repo found that changing the FastAccelStepper acceleration mid-move can overshoot). The follower always caps its speed command at the run's max speed, its acceleration is the run's setting, and its targets stay inside Inner..Outer and the working range. New in sketch 15: a **brake ceiling** caps the follower's speed at 0.9 x sqrt(2 x acceleration x distance to the band edge it is heading for), less the distance covered in 50 ms (`PROFILE_BRAKE_SAFETY`, `PROFILE_FOLLOW_LATENCY_S`, first guesses), because with Warn or Off a profile far beyond the limits makes the arm reverse late, and FastAccelStepper answers a target behind the carriage by decelerating past it (by up to speed^2 / (2 acceleration): 1.6 m at 400 mm/s and 50 mm/s^2). In the simplified model (`tools/profile_sim`) the arm then stays inside Inner..Outer at every TUNE minimum and maximum. The carriage STOP timeout now scales with each move's own speed / acceleration (+ 2.5 s, at least 3 s); sketch 14 used the fixed 0.5 s ramp. The arc's is unchanged (ramp + 2.5 s).

**Driver flags.** Each driver's IOIN, GSTAT and DRV_STATUS are read over UART at most once per second per driver (`TUNE_DRIVER_POLL_MS`), only while both motors are at rest (a read blocks loop() for a few ms, up to about 15 ms per register with no reply). They show otpw (pre-warning), ot (overtemperature), the highest threshold flag (t120, t143, t150, t157), shorts, cs_actual and GSTAT. A temperature flag DURING a move is not seen until the motors stop; DIAG still stops an axis at once on a driver error.

**Persistence.** "Save settings" writes the nine values and a layout version (`TUNE_LAYOUT_VERSION`, written last) to NVS namespace `boomtune`; "Restore defaults" clears it. Both are done by loop() only while both motors are at rest (no calibration, move, stop, carriage hold or profile run, no OTA), because a flash write stalls the cache on both cores and would disturb the step timing. At boot the stored values are loaded and clamped; a missing or different layout version means defaults. When the right values are found, "Settings for config.h" prints them as `constexpr` lines to paste over the lines with the same names in a later sketch's `config.h`.

## How to change them

- **Slower or faster runs:** change `SWEEP_TIME_SLOWEST_S` / `SWEEP_TIME_FASTEST_S` (both must be longer than `RAMP_TIME_S`). A longer slowest time lowers the slider minimum, for example 30 s gives about 865 Hz.
- **Gentler or sharper ramps:** change `RAMP_TIME_S`. It applies to every move, including STOP and STOP & DISABLE. A longer ramp is gentler but needs a higher cruise speed for the same move time.
- **Seek speed:** `SEEK_SPEED_HZ`. Each sensor stop is abrupt, so overshoot past the sensor grows with it.
- **Current:** `MOTOR_RMS_CURRENT_MA`. The driver reads it back at boot (look for "Configured: ... OK").
- **Handheld feel presets (sketch 12):** the `SHAKE_PRESET_DEPTH` and `SHAKE_PRESET_NAMES` tables in `config.h` (see above).

## Risks and open questions

- **Torque:** my rough estimate is that the fastest ramp needs about 12 N.cm at the motor for a 2 kg camera at 0.5 m, against about 10 N.cm at 400 mA real (about 20 N.cm at 800 mA, as torque scales roughly with current) even at standstill, falling with speed. The arm's real inertia is unknown and the boom is currently unloaded. Expect stalls at the fast end when it is loaded. Raise the current in steps (800, then 1000 mA) with a heatsink, and check the driver temperature and the `?` status flags.
- **`R_SENSE`:** 0.05 ohm is confirmed from Adafruit's schematic. The real current is the setting times (R_SENSE assumed + 0.02) / (real R + 0.02). On the Adafruit board, sketch 08 (0.11 in the code) therefore ran at about 1.9 times its 400 mA setting, about 740 mA real. Sketches 04 to 07 passed earlier on the BTT TMC2208 at about 400 mA real, if 0.11 was right for that board (never verified). Sketches 04 to 08 now use 0.05 with a 740 mA setting, which gives the same driver register value (CS 12) that sketch 08 passed with, so 04 to 07 now run at that current on the Adafruit board without having been tested at it. Sketch 09 at 800 mA set with 0.05 is about 800 mA real. If sketch 09 had been left at 0.11 it would have delivered about 1.5 A RMS (about 2.1 A peak) on a board with no heatsink. The 0.05 value itself is settled.
- **StealthChop at speed:** StealthChop gives less torque at high step rates than SpreadCycle. If the motor loses steps at the fast end, switching to SpreadCycle (`en_spreadCycle(true)`) may help. This is untested and not a setting in `config.h`.
- **Power:** 12 V limits the usable speed (back-EMF). I have not confirmed the supply's voltage or current rating from its label.
- **Lost steps:** a stalled move ends short of its target without any error until a sensor trips. An unexpected trip calls `forceStop` at run speed, and the boom's inertia then carries it on. Fit hard stops before running fast. Their distance is still to be decided.
- **Speed above anything tested:** the sketch 09 slowest speed (4571 Hz) is above the fastest speed tested on the boom (1600 Hz in sketches 07 and 08), and above the 4000 Hz run in sketch 06.
