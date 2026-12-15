# Outstanding work

Status as of 2026-12-15 (sketch 13 carriage start-up items updated; sketch 11 and 12 items added 2026-12-02; the rest was last reviewed 2026-11-20). Nothing here is verified on hardware unless it says so. Items are grouped by kind; the order inside a group is roughly the order to do them.

## Firmware and testing

- [ ] **Bench-test sketch 13 (the carriage axis). Nothing about it has run on hardware.** It compiles, `carriage.h` is host-tested (`tools/carriage_sim`) and the page script passes a syntax check and a stubbed-DOM test. Wire the second driver and sensors per [wiring.md](wiring.md) first (the pins are a PLAN). Check, in order: (1) boot with the carriage sensors UNWIRED (GPIO 36/39 floating): the arc calibrates, the carriage stays IDLE with its motor off and raises no fault, `?` shows the raw levels; (2) the driver scan at boot (which UART address answered, chip version 0x21; with no driver the carriage shows DRIVER_FAIL, the arc still works, and Calibrate radius scans again); (3) the sensors' raw levels with `?` once wired; (4) Calibrate radius (confirm dialog, refused while the arc moves; seek OUT, measure to IN, move to IN + 5 mm) and the park after it (EN2 goes HIGH about 300 ms after the move, the page shows "parked (motor off)"); (5) IN / MID / OUT / GO from parked: the motor re-enables WITHOUT A JUMP or click, the move lands where expected, and it parks again after each move; before calibration they are greyed out and refused with "Radius axis is off: press Calibrate radius"; (6) STOP during a carriage move (decelerates, then parks, still calibrated) and a sensor trip during a move (re-sync, then park); (7) a carriage fault (for example a sensor unplugged during Calibrate radius) stops only the carriage: the arc keeps working and keeps its calibration, and Calibrate radius retries; (8) RESET returns the carriage to uncalibrated IDLE (motor off) and recalibrates the arc only; STOP & DISABLE disables both and the carriage forgets its calibration; (9) OTA refused while the carriage motor is enabled (also during the 300 ms hold), accepted when parked; (10) an arc fault still disables both until board reset.
- [ ] **Bench-check that the carriage keeps its microstep position while disabled (ASSUMPTION in sketch 13).** The firmware assumes the TMC2209 keeps its microstep position while EN is HIGH, so re-enabling a parked carriage does not move the motor as long as nothing turned it meanwhile. Check: calibrate, let it park, then send a move and watch and listen for a jump at the moment it enables; repeat 20 or more park/move cycles between IN and OUT and compare where a sensor trips (or a mark on the belt) with the first cycle.
- [ ] **Check that a parked carriage does not creep along the arm.** Parked, it is held only by the unpowered pancake motor's detent torque, and arc moves push it along the arm (centripetal force, very roughly 1 N for 1 kg at 1.5 rad/s and 0.5 m; my estimate, not measured), as does any tilt of the arm. Run fast arc sweeps with the carriage parked at OUT and check its position afterwards. If it creeps, the carriage must stay enabled while the arc moves (a firmware change) or the carriage needs more friction.
- [ ] **Calibrate `CARRIAGE_STEPS_PER_MM`** (80 is calculated from a 20-tooth, 2 mm GT2 pulley at 16 microsteps): move a measured distance and compare with the travel the page reports.
- [ ] **Confirm the carriage sensor polarity and `CARRIAGE_IN_IS_DIR_HIGH`.** The polarity constants default to active-HIGH only because the arc sensors measured that; the DIR level is unknown (a wrong value gives a "wrong limit" fault with a hint).
- [ ] **Measure `RADIUS_AT_IN_END_MM`:** the distance from the pole axis to the camera with the carriage at its IN sensor. It is 0 on purpose, so the page's radius equals the position until it is set.
- [ ] **Tune the carriage current and speed limits** (`CARRIAGE_RMS_CURRENT_MA` 500, `CARRIAGE_SPEED_MIN/MAX/DEFAULT` 5/80/30 mm/s, `CARRIAGE_RAMP_TIME_S` 0.5): all first guesses. Check the second board's sense resistor marking ("50"). The motor is a Usongshine 17HS4023 (label, user 2026-12-15) listed at 0.7 A: do not exceed 700 mA.
- [ ] **Check the pancake motor's torque at `CARRIAGE_SPEED_MAX` on 12 V** with the real load; a pancake motor loses torque quickly with speed. Lower the maximum if it stalls.
- [ ] **Measure the carriage motor's coil pairs before wiring.** Usongshine lists black/green and red/blue as the coils, unlike the arc motor's harness (red/green, blue/black); about 3.5 to 4 ohm across a pair. Check that the motor-end connector (JST-PH 2.0 on most 17HS4023 listings) takes the harness wire, since silicone insulation is thick.
- [ ] **Check how the moved camera mass changes the boom's balance, inertia and bearing moment load.** The bearing load was tested only for the arm as built (user, 2026-11-20); the carriage moves the camera's mass along the arm, so the balance and the load at the OUT end are different.
- [ ] **Test concurrent moves** (`CONCURRENT_AXES_ALLOWED` true): untested, the currents and the 12 V supply peak add up. The default is false.
- [ ] **Test each `ENABLE_*` switch on hardware:** `ENABLE_ARC_AXIS` false (arc driver stays disabled with GPIO 27 held HIGH, the page hides the arc section) and `ENABLE_CARRIAGE_AXIS` false (behaves as sketch 12). Both compile, but neither has run.
- [ ] **Carriage hardware to fit:** hard stops beyond the sensors and long enough sensor flags, a 470 uF capacitor at the second driver, an e-stop that cuts both drivers, and (recommended) a 10k pull-up from EN2 to 3V3.
- [ ] **Bench-test sketch 12 on the boom.** It compiles for the ESP32 (core 3.3.12) and `shake.h` is host-tested (`tools/shake_sim`, every invariant at every preset, live preset switching), and the page script passes `node --check` and a stubbed-DOM test, but nothing has run on hardware or in a real browser. Check on the tablet: the four buttons and their labels (built from `/status`), the highlight moving at once on a press and not flipping back, the row disabled in DISABLED, `/shake?level=N`, the serial `?` line and the `SHAKE:` line showing the preset name and peak, Off identical to sketch 10, and switching preset mid-move (the depth should ease over about 1 to 1.7 s). Sketch 11's items below still apply to the shake itself.
- [ ] **Tune the preset values on camera footage.** `SHAKE_PRESET_DEPTH` / `SHAKE_PRESET_NAMES` in sketch 12's `config.h` (0.35 / 0.50 / 0.60 are first guesses; the simulation gives an SD of speed of about 11 %, 16 % and 18 % of the base). Decide whether the names and the number of presets are right, and whether `SHAKE_DEPTH_RATE_PER_S` (0.35 per second) feels right when switching.
- [ ] **Loaded test at Natural and Shaky.** Peaks of +50 % and +60 % are clamped at 12189 Hz, which has not been run loaded on 12 V (above about 8100 Hz and 7600 Hz of base speed the upper excursions are clamped); watch for lost steps. In the simulation a Shaky sweep is up to 35 % slower and 22 % faster than a plain one, so check that this is acceptable for the shots.
- [ ] **Bench-test sketch 11 on the boom.** It compiles for the ESP32 (core 3.3.12, checked 2026-12-02) and `shake.h` is host-tested (`tools/shake_sim`), but nothing has run on hardware. Check: the Handheld feel slider and `/shake`, the `SHAKE:` seed line at each RUN start, 0 % identical to sketch 10, STOP / STOP & DISABLE / HOME during a shaken move, the page's `+/- N %` label.
- [ ] **Tune the handheld feel on camera footage.** `SHAKE_DEPTH_MAX` (0.35; the simulation gives an SD of only about 11 % of the base at 100 %, so 0.45 is closer to a typical +/-15 %), the slow and fast time constants and weights, the fast part's sd (0.5, my choice), the end fade (1.3 to 3.0 ramp distances) and `SHAKE_UPDATE_MS`. Look at whether the end of a shaken move (the braking ceiling reshapes the last 1.2 ramp distances) looks the same as a plain move.
- [ ] **Loaded test of the handheld feel at high depth and fast speed.** Excursions of +35 % are clamped at 12189 Hz, which has not been run loaded on 12 V; watch for lost steps, and check that a real FastAccelStepper move ends on the exact target with the speed commands arriving every 50 ms (the simulation has no command pipeline or library rounding).
- [ ] **Mid-move speed or ramp slider changes can overshoot the target** (FastAccelStepper recomputes its braking steps from the new acceleration; found while reading its source for sketch 11, applies to sketch 10 too). Consider ignoring or deferring slider changes within the last two ramp distances of a move. Not done.
- [ ] **Compile sketch 09.** It has only been syntax-checked against stub headers (no Arduino toolchain on the dev machine).
- [ ] **Bench-test sketch 09:** the 800 mA current, the 2000 Hz boundary seek, the eased run speeds, and STOP & DISABLE MOTOR (deceleration, then only RESET accepted).
- [ ] **Sketches 05 to 07 at 740 mA:** they passed on the old TMC2208 at about 400 mA. Only sketch 08 has passed at the current they now use on the Adafruit board.
- [ ] **Confirm the sweep angle.** The README says up to 120 degrees; sketch 09 is configured for 180 (`SWEEP_DEG`). The belt allows about 320 degrees of mechanical travel (user-measured), so either fits.
- [ ] **Calibrate `STEPS_PER_DEGREE`** (142.2 is an estimate from an assumed 16:1 ratio): record the measured travel steps for a known sensor spacing. Verify 3200 steps per motor revolution (200 full steps x 16 microsteps) at the same time.
- [ ] **Loaded test with belt and boom,** with a heatsink on the driver. Start at the slow end, raise `MOTOR_RMS_CURRENT_MA` in steps, time a real 180 degree move. If the fast end loses steps, try SpreadCycle (`en_spreadCycle(true)`, untested).
- [ ] **Hard stops.** Distance still to be decided. The belt's own limit (about 320 degrees) is beyond the working sweep, so it does not count as one. Needed before running fast: a sensor stop from run speed is abrupt and the boom's inertia carries it on.
- [ ] **Access point fallback** (used when the home network cannot be joined) is unconfirmed in sketches 03, 07, 08 and 09.

## Safety

- [ ] **Fuse and normally-closed e-stop on the motor supply.** Not wired yet. The ESP32 will be on its own adapter supply, so the e-stop leaves it running; the supplies need a common ground.
- [ ] **Firmware e-stop sensing** (so the firmware knows power was cut) and a re-home afterwards.
- [ ] **Connection-loss watchdog:** a jog or move must stop if the client disappears. A web STOP is not an e-stop.
- [ ] **Web access control** (a PIN or POST-only commands). The endpoints (`/start`, `/stop`, `/home`, `/reset`, `/disable`, `/speed`, `/ramp`, `/shake`) are unauthenticated GETs.
- [ ] **Sensor fail-safe.** Both sensors are active-HIGH and fail clear: a lost sensor supply or a fallen-off wire reads "clear".
- [ ] **Chrome on Android shows ERR_TOO_MANY_RETRIES** while Samsung Internet and the desktop work. Unresolved; my unconfirmed guess is the single-connection web server meeting Chrome's speculative connections.

## Hardware and records to check

- [ ] **12 V supply:** read the label (voltage, current, polarity).
- [ ] **Adafruit TMC2209 settings to record:** the pot setting (ignored while UART sets the current) and the MS1/MS2 state (they also set the UART address, which matters before adding a second axis on the same UART).
- [ ] **UART resistor:** the 1 kohm in the TX line was assumed unchanged after the driver switch, not re-confirmed.
- [ ] **ESP32 supply:** fit the separate adapter or block supply for the ESP32 shield's DC jack and check the common ground with the motor supply. The shield's DC input is 6.5 to 16 V (user-confirmed), so a 12 V adapter fits. Centre positive (user). Still to check: the plug's centre-pin size (the outer diameter is 5.5 mm, user-confirmed; 2.1 mm and 2.5 mm pins are easy to confuse) and the adapter's current rating. Do not use a laptop supply: most are 18 to 20 V, above the 16 V limit.
- [ ] **Fit the arm** to the 2040 on the underside of the bearing; the loaded tests and calibration depend on it.
- [ ] **Optional:** switch the sketches from the `TMC2208Stepper` class to `TMC2209Stepper`. Not needed for anything that has passed so far.

## Features not built yet

- [ ] Absolute moves in degrees from home (go to angle), with an eased sweep over a set duration (planned as sketch 10).
- [ ] The two physical buttons (go to 0, go to 120).
- [ ] The rest of the web UI: presets, jog, home offset.
- [ ] A second (tilt) axis, possibly.

## Housekeeping

- [ ] Comments in sketches 05 and 06 still say "TMC2208".
- [ ] Uncommitted files to commit: `AGENTS.md`, `README.md`, `docs/`, `sketches/04` to `09`.

## Recently resolved

- **Capacitor:** 470 uF, 35 V is fitted (user-confirmed 2026-11-20). The 100 uF in the old TMC2208 wiring table was wrong and has been corrected.
- **Bearing moment load:** tested, fine (user, 2026-11-20).
- **Belt travel limit:** about 320 degrees (user, 2026-11-20).

- **R_SENSE:** 0.05 ohm, confirmed from Adafruit's Eagle schematic (R1 and R2 on BRA and BRB) and the "50" marking on the board. Sketches 04 to 09 use it (2026-11-20).
