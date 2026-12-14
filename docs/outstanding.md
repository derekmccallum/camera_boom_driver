# Outstanding work

Status as of 2026-12-02 (sketch 11 and 12 items added; the rest was last reviewed 2026-11-20). Nothing here is verified on hardware unless it says so. Items are grouped by kind; the order inside a group is roughly the order to do them.

## Firmware and testing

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
