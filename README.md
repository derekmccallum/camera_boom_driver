# camera_boom_driver

A motorised, ceiling-mounted camera boom.

ESP32 firmware to motorise a high-mounted camera boom. The boom swings horizontally around a vertical pole through up to 270 degrees, driven by a stepper motor and GT2 belt on a 200 mm lazy-susan bearing. Control is by a web UI served by the ESP32 over its own WiFi network. A second (tilt) axis may be added later.

Design decisions, safety requirements and working rules live in [AGENTS.md](AGENTS.md). Wiring and bring-up are in [docs/wiring.md](docs/wiring.md). Serial monitor commands for each sketch are in [docs/serial_commands.md](docs/serial_commands.md). Speed, acceleration and current settings are in [docs/speed_and_current.md](docs/speed_and_current.md). What is still to do is in [docs/outstanding.md](docs/outstanding.md).

## The built controller

Photos taken 2026-11-20. The arm is not fitted yet.

![Top view of the boom controller](docs/boom_controller_top_view.jpg)

*Top view: the NEMA 17 (left), the ESP32 on its breakout shield and the Adafruit driver on the ply, the 2040 across the inner ring, and the belt anchor with its tensioner screw (right).*

![Angled view from the motor end](docs/boom_controller_angled_view.jpg)

*Angled view from the motor end: the ESP32 shield, the Adafruit TMC2209 with its green motor terminal block, and the 470 uF capacitor, all on the ply on top of the 2040.*

![Side view of the boom controller](docs/boom_controller_side_view.jpg)

*Side view: the electronics on top of the 2040, an optical sensor on a ply strip under it, the belt on the ring's rim and the anchor screw at the left.*

![The belt drive](docs/boom_belt_drive_view.jpg)

*The drive: 20-tooth motor pulley, two idlers and the belt on the outer ring, with the two optical sensors on ply strips inside the ring.*

![Motor side view](docs/boom_motor_side_view.jpg)

*The motor side (HANPOSE 17HS4401S label), with the pulley and belt and a sensor strip inside the ring, resting on the bench.*

Layout (from you, 2026-11-20, unless marked otherwise):

- **Mounting:** the motor, the optical sensors and the ESP32 are mounted on the top surface of the inner ring. The whole controller will be mounted from the top-side 2040, right next to the ply that holds the ESP32.
- **Arm:** not connected yet. It will attach to the length of 2040 on the underside of the bearing.
- **Drive:** a 20-tooth GT2 pulley on a 200 mm ring. A 20-tooth, 2 mm pitch pulley has a pitch diameter of about 12.7 mm, so the ratio is about 16:1 (200 / 12.7 is about 15.7). That is calculated, not measured, and still needs calibrating.
- **Belt travel:** the open belt sets a real mechanical limit of about 320 degrees. The working sweep is much smaller (120 degrees in the design, 180 in sketch 09), so this is not a substitute for hard stops inside the working range.
- **Bearing:** the moment load from the arm has been tested and is fine (how it was tested is not recorded).
- **Power:** the capacitor is 470 uF, 35 V. The ESP32 shield has its own DC jack (6.5 to 16 V input); the plan is to power the ESP32 from a separate adapter or block supply. The e-stop on the motor supply will then leave the ESP32 running, and the two supplies need a common ground.

## Hardware components

![Aluminium lazy-susan bearing, 200 mm (8 inch)](docs/lazy_susan_bearing.png)

*The 200 mm aluminium lazy-susan bearing the boom turns on. The inner ring is fixed to the hanging structure; the outer ring rotates with the boom and carries the belt.*

| Part | Details | Status |
|---|---|---|
| Bearing | 200 mm (8 inch) aluminium lazy-susan ball bearing, small amount of drag | Owned. Moment load from the arm tested, fine (user) |
| Frame | 2020/2040 aluminium extrusion hanging structure; the boom is balanced, about 50 cm from the pole axis. The controller is built on the top 2040; the arm will attach to the 2040 on the underside of the bearing | Controller built (photos above). Arm not fitted yet |
| Belt drive | 6 mm GT2 open belt around the outer ring, ends anchored on the far side, screw tensioner (no springs, so the drive is not elastic); 20-tooth GT2 motor pulley and two smooth idlers on a fixed plate | Built. 20-tooth pulley and 200 mm ring confirmed (user). Belt limits travel to about 320 degrees (user). Ratio about 16:1 and about 17,000 microsteps per 120 degrees at 16 microsteps are calculated, not measured, until calibrated |
| Motor | HANPOSE 17HS4401S, NEMA 17, 40 mm, 1.8 degree, 5 mm D shaft. Listings disagree on current (1.5 to 1.7 A) and resistance; about 2.5 ohm per coil measured | Tested, runs smoothly and quietly |
| Carriage motor (sketches 13 to 15) | Usongshine 17HS4023 NEMA 17 pancake, 42 x 42 x 23 mm, 1.8 degree, 5 mm D shaft, **30-tooth GT2 pulley** (user, 2026-12-18; was 20-tooth): 60 mm of belt per motor revolution, **53.33 steps/mm calculated** (3200 / 60; was 80). Carriage travel between the IN and OUT sensors: **about 400 mm** (user, 2026-12-27; was up to 250 mm). Listings give 0.7 A per phase, 4.0 ohm, 3.2 mH, 13 to 14 N.cm (one also says 1.0 A, 3.5 ohm) | Owned (model from its label, user). 30-tooth pulley fitted (user, 2026-12-18); steps/mm calculated, not calibrated. Its driver's DIAG wire is fitted (user, 2026-12-18); the rest of the carriage wiring is not recorded as confirmed. Sketches 13 and 14 untested on it, and sketch 13 still assumes the 20-tooth pulley; only sketch 15 allows the 400 mm travel (see the notes under the sketch table) |
| Driver | Adafruit TMC2209 breakout (ADA6121): 5 to 29 V, up to 2 A set by the pot, single UART pin; run at about 740 mA for bench tests (800 mA in sketch 09). It replaced the BIGTREETECH TMC2208 V3.0 (details in [docs/wiring.md](docs/wiring.md)) | Motor runs on it (user-confirmed). Sense resistors 0.05 ohm (Adafruit schematic) |
| Controller | ESP32 30-pin dev board (CH340, ESP32-D0WD-V3), 3.3 V logic. Classic ESP32 only | Tested |
| Limit sensors | Two BIQU optical endstop boards (TCST2103), 3.3 V, active-HIGH, on GPIO 34 (CW) and GPIO 35 (CCW) | Tested |
| Power | 12 V supply and a 470 uF, 35 V capacitor across the driver supply. The ESP32 shield has its own DC jack and is planned to run from a separate adapter supply. Planned: about 3 A fuse and a normally closed e-stop that cuts the motor supply only | Supply label (voltage, current, polarity) not confirmed. Fuse and e-stop not wired. Separate ESP32 supply not yet fitted |
| Hard stops | Mechanical stops on the fixed structure beyond each sensor | Planned. Distance to be decided |
| Controls | Two physical buttons (go to 0, go to 120) and a tablet web UI | Buttons not written. Web UI started in sketch 07, calibration and HOME/RESET in sketch 08 |

Figures marked as estimates, and anything not confirmed, still need checking on the real hardware. The sense resistor on the Adafruit TMC2209 board is 0.05 ohm (Adafruit's schematic; the board marking "50" agrees). All sketches 04 to 09 now use 0.05 (04 to 08 were changed from 0.11 on 2026-11-20 and their current raised from 400 to 740 mA, which is the real current sketch 08 passed at on this board).

## Wiring diagram

![Complete wiring diagram](docs/camera_boom_wiring.svg)

Solid lines are built; the fuse and e-stop are drawn dashed because they are planned. The 12 V brick's label, the Adafruit board's pin order and the TX resistor value are not confirmed, so go by the silkscreen on each module.

## Sketches

Built up in small steps, so each hardware or software unknown is proven on its own. Arduino needs one sketch per folder.

| Sketch | Purpose | State |
|---|---|---|
| `01_blink_button` | Toolchain, upload, serial, input reading | Tested on hardware: passed |
| `02_opto_endstop` | Optical limit sensor (active-HIGH as wired) | Tested on hardware: passed (active-HIGH) |
| `03_wifi_ap_test` | Joins home WiFi (DHCP), serves test page; falls back to own access point | Station mode tested on hardware (joins home WiFi, DHCP). AP fallback untested |
| `04_tmc2208_uart_test` | TMC2208 UART read/write check, no motion | Tested on hardware: PASS |
| `05_first_motor_move` | First motor motion: unloaded, 740 mA, slow, serial-commanded finite moves, idle auto-disable | Tested on hardware: turns smoothly, no driver faults (3200 steps/rev assumed) |
| `06_limit_shuttle` | Unloaded, 740 mA. Auto-starts after a 5 s countdown: seeks the CW sensor, measures travel to the CCW sensor, then shuttles between them forever, logging the position error at each hit | Tested on hardware: passed. Sensors measured active-HIGH on the bench (conflicts with the active-LOW note for sketch 02) |
| `07_web_shuttle` | Sketch 06's ping-pong shuttle driven from a web page: joins home WiFi (DHCP, AP fallback), START/STOP button and a live speed slider. Waits for START (no auto-start); STOP decelerates and holds, START resumes | Tested on the boom: all features passed (START/STOP, resume, live speed slider). AP fallback path not confirmed. Needs its own `secrets.h` |
| `08_web_boundaries` | Self-calibrating web shuttle: after boot it seeks both optical sensors to learn the working area (sensors can be moved between sessions), goes home at the end chosen by `HOME_AT_CW_END` in `config.h`, then the page offers START/STOP (a run sweeps between the ends), a live speed slider, RESET (seek the boundaries again) and HOME. Starts moving by itself after a 5 s countdown (`AUTO_CALIBRATE_ON_BOOT`) | Tested on the boom with the Adafruit TMC2209: homed and responded correctly to all commands. AP fallback path not confirmed. Needs its own `secrets.h` |
| `09_boom_v1` | First production version, built from sketch 08. Seek speed 2000 Hz. Run speed range set as the time for a 180 degree move (fastest 2.5 s, slowest 6 s, default slowest), acceleration proportional to speed (`RAMP_TIME_S`). START sends the boom one leg in the current direction to the far boundary and stops there with the motor holding, then flips the direction flag; the next START goes back. STOP decelerates and holds, and START then resumes to the same end. HOME and RESET as in 08. STOP & DISABLE MOTOR button: decelerates on the ramp, then switches the driver off so the boom can be moved by hand; afterwards the page accepts only RESET (it forgets the boundaries and seeks both sensors again) | UNTESTED on hardware, only syntax-checked. The speeds are far above anything tested before; the current is set to 800 mA for the unloaded boom (untested). Needs its own `secrets.h` |
| `10_boom_ramp` | Built from sketch 09 with a live ramp up/down timespan slider directly below the speed slider (`RAMP_TIME_MIN_S` = 0.4 s up to `RAMP_TIME_MAX_S` = 2.0 s, applied live via `/ramp?ms=...` and reflected in the estimated move time). Calibration stays at the minimum 0.4 s ramp, and STOP halt timeout scales with the active ramp. Adds over-the-air firmware updates with ElegantOTA at `/update` (HTTP Basic Auth with `OTA_USER` / `OTA_PASSWORD`, refused unless the motor is stopped and disabled; see [Firmware updates (OTA) and recovery](#firmware-updates-ota-and-recovery)), and a footer on the page listing the build date and library versions | Compiles with the Arduino toolchain (esp32 core 3.3.12). OTA enabled on the board with real credentials (user-confirmed 2026-11-30); a full upload is not yet recorded as tested. The ramp slider works well (user-confirmed 2026-12-02; the rest of the motion code is otherwise untested). Needs its own `secrets.h` (now including `OTA_USER` and `OTA_PASSWORD`) |
| `11_boom_shake` | Built from sketch 10 with a **Handheld feel** slider directly below the ramp slider: random, human-like variation of the cruise speed during RUN moves, like someone panning a phone by hand over the same subject take after take (0 to 100 %, step 5, default 0 = off = identical to sketch 10; live via `/shake?pct=...`). A slow wander (new random target every 0.8 to 2 s, low-passed at 0.5 s) plus a small quicker unsteadiness, never stops or reverses, same target and roughly the same move time. Peak variation is `SHAKE_DEPTH_MAX` (0.35) times the slider. Only the speed command changes, every 50 ms: the acceleration setting is not touched, the command is slew-limited to half of it, kept below the speed that can still be braked in the remaining distance, faded in over the start ramp and out before the end ramp, and not applied to HOME, calibration, back-off or moves too short for a full trapezoid. The generator is in `shake.h` (pure C++, all constants in `config.h`); the random seed is printed at each RUN start | Tested on the boom: passed (user-confirmed 2026-12-02; which checks were run and the observed behaviour are not recorded). Compiles for the ESP32 (esp32 core 3.3.12, arduino-cli from the Arduino IDE app). `shake.h` is also checked on the host by `tools/shake_sim` (see below). The depth, timing constants and the feel itself are still first guesses, not tuned on camera footage. Needs its own `secrets.h` |
| `12_boom_presets` | Built from sketch 11 with the **Handheld feel** slider replaced by four preset buttons directly below the ramp slider: **Off / Subtle 35 % / Natural 50 % / Shaky 60 %** (default Off = identical to sketch 10; live via `/shake?level=N`, N = 0 to 3). The percentage is the **peak speed variation** (+/- N % of the speed slider's value), used directly as the depth; Subtle equals sketch 11's slider at 100 %. The preset names and depths live only in the table in `config.h` (`SHAKE_PRESET_NAMES`, `SHAKE_PRESET_DEPTH`): the page builds its buttons from `/status`, so changing a name or a depth there changes nothing else. Choosing another preset mid-move eases the depth at 0.35 per second (`SHAKE_DEPTH_RATE_PER_S`: about 1 s for Subtle, 1.7 s for Shaky). The shake algorithm and all its invariants are exactly sketch 11's (`shake.h` now takes the depth directly). Everything else (calibration, STOP, STOP & DISABLE, HOME, OTA, speed and ramp sliders) is sketch 11's | UNTESTED on hardware. Compiles for the ESP32 (esp32 core 3.3.12, arduino-cli from the Arduino IDE app, 81 % of flash). `shake.h` is host-tested by `tools/shake_sim` (every invariant at every preset, live preset switching) and the page script passes `node --check` and a stubbed-DOM test of the button highlight. The preset values and the feel itself are first guesses, not tuned on camera footage. Needs its own `secrets.h` |
| `13_boom_radius` | Sketch 12 plus a **second axis: a carriage (gantry)** that slides along the boom arm on a GT2 belt (Usongshine 17HS4023 NEMA 17 pancake, 20-tooth pulley, 80 steps/mm calculated, travel up to 250 mm between two optical sensors). The drop arm and camera hang from it, so moving it changes the camera's distance (radius) from the pole. Second Adafruit TMC2209 on its own UART (Serial1, address found by a scan of 0 to 3 at boot), pins planned in [docs/wiring.md](docs/wiring.md) (STEP2 18, DIR2 19, EN2 21, UART 22/23, sensors 36 and 39). The radius axis is **off until asked for**: at boot only the arc calibrates; the carriage motor stays disabled and its sensors are ignored (they may be unwired), while the UART driver scan still runs. **Calibrate radius** (page button with a confirm, `/c/calibrate`, serial `c`; refused while the arc moves, is disabled or has faulted) seeks OUT, measures to IN and moves 5 mm inside IN. The carriage then takes absolute moves in mm (`/c/goto?mm=`, `/c/in`, `/c/mid`, `/c/out`, speed `/c/speed?mmps=`, 5 to 80 mm/s, applied at the start of a move only; greyed out and refused with "Radius axis is off" until calibrated). After calibration and after **every** move it holds for 300 ms and then disables its motor (**parked**: still calibrated, step position kept); a move from parked enables the driver and waits 20 ms before the first step. New "Radius (carriage)" section on the page. STOP acts on both axes (the carriage decelerates, then parks). STOP & DISABLE disables both and the carriage forgets its calibration. **RESET recalibrates the arc only** and returns the carriage to off (uncalibrated). **A carriage fault stops only the carriage** (the arc keeps working; Calibrate radius retries); an arc fault still disables both until board reset. OTA needs both motors stopped and disabled (parked counts), and `CONCURRENT_AXES_ALLOWED` (false) makes one axis refuse commands while the other moves. `ENABLE_ARC_AXIS` / `ENABLE_CARRIAGE_AXIS` in `config.h` allow bench-testing either axis alone. The pure maths is in `carriage.h` | UNTESTED on hardware (nothing is wired), including the new off-until-calibrated start-up, parking after each move, Calibrate radius, the RESET change and carriage-only faults (2026-12-15). Compiles for the ESP32 (esp32:esp32:esp32, core 3.3.12, arduino-cli, 83 % of flash, 1095475 bytes of 1310720; also compiles with `ENABLE_ARC_AXIS` false and with `ENABLE_CARRIAGE_AXIS` false). `carriage.h` (maths and the carriage state rules) is host-tested by `tools/carriage_sim`; the page script passes `node --check` and a stubbed-DOM test. ASSUMED, not verified: the TMC2209 keeps its microstep position while disabled, and a parked carriage does not creep (see [docs/outstanding.md](docs/outstanding.md)). Every carriage value is calculated, assumed or a first guess (steps/mm, current, speeds, sensor polarity, DIR level, `RADIUS_AT_IN_END_MM` still to measure). **DIAG fault inputs** (both drivers): arc driver DIAG on GPIO 32, carriage driver DIAG on GPIO 33 (10k pull-down to GND on each, at the ESP32 end; internal pull-downs also on), ignored until `ARC_DIAG_WIRED` / `CARRIAGE_DIAG_WIRED` is set true in `config.h` (both false: nothing is wired). While a driver is enabled (from 50 ms after EN goes low, `DIAG_ARM_MS`), including while holding at rest, a DIAG high for 1 ms (`DIAG_CONFIRM_US`) stops that axis at once with no ramp: **arc DIAG = an arc fault** (both motors off, arc calibration lost, until board reset), **carriage DIAG = a carriage-only fault** (the arc keeps working; Calibrate radius first reads the driver and refuses while it still reports overtemperature or a short). The driver's GSTAT / DRV_STATUS flags are then reported on Serial, the page and `/status`; the page also has a bench readout of the raw GPIO 32 / 33 levels. StallGuard is not configured, so DIAG is taken to mean a driver error; which other conditions raise it is unverified. DIAG is not an e-stop and does not detect a missing motor, a broken motor wire or a cut 12 V. DIAG status: UNTESTED on hardware (compiles; timing host-tested in `tools/carriage_sim`). Needs its own `secrets.h` |
| `14_boom_radius_profile` | Sketch 13 (unchanged in behaviour with the profile Off) plus a **Radius profile**: during a boom RUN move (START) the carriage moves **at the same time**, following a smooth curve of the boom's progress (the fraction of the RUN move's distance done, read from the boom's actual step position, so the speed, ramp and handheld feel settings cannot put the two axes out of step). Modes **Off / In then back out / Start out, go in / Start in, go out** (cosine shapes) and **Outer / Inner** sliders in mm from the IN sensor, in a new "Radius profile" block on the page (`/profile?mode=N`, `/profile?outer=MM`, `/profile?inner=MM`, serial `p` = next mode, `q` = Off; not saved, Off after boot). **The profile spans the whole boom RUN move** (`PROFILE_START_FRAC` 0, `PROFILE_END_FRAC` 1, since 2026-12-18; was 10 % to 90 %): the arm starts and finishes with the boom, and because the curves are flat at both ends and follow the boom's position it slows with the boom's own ramps. START with a profile is refused until the carriage is calibrated, and refused (with the largest span that would work) when the profile's peak carriage speed or acceleration would exceed 80 % of `CARRIAGE_SPEED_MAX` (200 mm/s, so 160 mm/s) or of `CARRIAGE_FOLLOW_ACCEL_MAX` (400 mm/s^2, so 320 mm/s^2) at this boom speed, counting the boom's ramps inside the window and the handheld feel's worst case (an upper bound, checked against a brute-force simulation). Otherwise the carriage first moves to the start radius ("positioning arm"), then the boom starts and the carriage follows: every 20 ms a `moveTo()` with a feed-forward speed (profile slope x boom speed, plus a position correction), the acceleration fixed for the whole follow. The largest tracking error of each run is shown (page, `/status`, `?`). At the end the carriage settles on the end radius (its last few mm of tracking lag, if any) and parks; START is refused with "the arm is still finishing the radius profile" until it has. STOP stops both (the carriage parks where it stopped); a carriage fault or sensor trip mid-profile stops only the carriage and the boom finishes its move. The profile ignores `CONCURRENT_AXES_ALLOWED`; manual carriage commands are still refused while the boom moves. The maths is in `profile.h`. Changes of 2026-12-18 against sketch 13's values: **30-tooth carriage pulley** (`CARRIAGE_PULLEY_TEETH` 30, `CARRIAGE_STEPS_PER_MM` 53.333 calculated, was 80; distances stay in mm), **carriage limits** `CARRIAGE_SPEED_MAX` 200 mm/s (was 80; the manual speed slider now goes 5 to 200 mm/s) and `CARRIAGE_FOLLOW_ACCEL_MAX` 400 mm/s^2 (was 200), and **DIAG enabled on both drivers** (`ARC_DIAG_WIRED` and `CARRIAGE_DIAG_WIRED` true: both DIAG wires fitted with their 10k pull-downs, user 2026-12-18) | written, UNTESTED on hardware (2026-12-17; the 2026-12-18 changes are untested too: the 30-tooth steps/mm is not calibrated, 200 mm/s and 400 mm/s^2 have not been run on the loaded carriage, and the DIAG bench test has not been run). Compiles for the ESP32 (esp32:esp32:esp32, core 3.3.12, arduino-cli 1.6.0, 85 % of flash, 1123199 bytes of 1310720, no warnings from the sketch's own files with `--warnings all`, 2026-12-18); also compiles with `ENABLE_CARRIAGE_AXIS` false (82 %, 1084879 bytes, the profile code is not compiled and the page hides the block) and with `ENABLE_ARC_AXIS` false (83 %, 1094675 bytes, same). `profile.h` is host-tested by `tools/profile_sim` (shapes, continuity, feasibility against a brute-force derivative over a grid of trapezoidal boom moves, clamping, and tracking on a SIMPLIFIED stepper model); `carriage_sim` (now built against sketch 14) and `shake_sim` pass against its headers. The page script passed `node --check` and a stubbed-DOM test on 2026-12-17; after the 2026-12-18 text changes it was not re-run. Every `PROFILE_` value is a first guess; the carriage limits are the user's choice, not yet verified. Everything untested in sketch 13 is untested here too. Needs its own `secrets.h` |
| `15_boom_tuning` | **Tuning build:** sketch 14 with nine of its fixed performance limits made **live settings**, each with a slider (value, units and the sketch 14 default shown) in a new **Tuning** section at the bottom of the page (grouped Carriage / Radius profile / Arc, greyed out while a move runs) and `/tune?key=K&value=V` (HTTP 400 when the value is out of range or not a number, 409 during OTA). Ranges (compile-time `TUNE_*_MIN/MAX` in `config.h`, all first guesses): carriage max speed 5 to 400 mm/s (default 200; caps manual moves and the profile follower, and the manual speed slider follows it), carriage manual-move acceleration 50 to 5000 mm/s^2 (default 400; GO / IN / MID / OUT and the profile's move to its start radius; seeks keep 20 mm/s and 0.5 s), profile follower acceleration 50 to 5000 mm/s^2 (default 400), carriage motor current 300 to 700 mA (default 500; the motor is listed at 0.7 A), arc motor current 400 to 1500 mA (default 800; listed 1.5 to 1.7 A, the Adafruit board has no heatsink), arc fastest 180 degree sweep 1.0 to 6.0 s (default 2.5 s; sets the arc speed slider's top end, up to 42,660 steps/s at 1.0 s with the ESTIMATED 142.2 steps/degree, below the 50,000 steps/s cap and FastAccelStepper's 200,000), profile tracking gain 0.5 to 10 per s (default 3), profile feasibility check **Refuse / Warn / Off** (default **Warn**: START is allowed and the need, the limits and "the arm may lag the curve" are shown) and profile margin 0.5 to 1.0 (default 0.8). Speed and acceleration settings apply at the start of the next move (the follower's at the start of a profile run), never mid-move; the motor currents are written over UART and read back only while both motors are at rest. The follower always clamps to the live speed limit, its acceleration is the live setting, its targets stay inside Inner..Outer and the working range, and a new **brake ceiling** keeps its speed low enough to stop inside Inner..Outer, so an over-limit profile only lags. **Persistence:** Save settings (NVS) and Restore defaults (with a confirm; clears NVS), both refused unless both motors are at rest; loaded and clamped at boot with a layout version key. **Settings for config.h** (page box, `/tune/config`, serial `t`) prints the values as `constexpr` lines with sketch 14's names. **Readouts** (page, `/status`, `?`): per carriage move and profile run the peak speed, the peak speed command, the acceleration setting and an estimated peak acceleration, and the profile's largest tracking error; **Check carriage steps** (page, `/c/check`, serial `k`): a slow seek to the IN sensor that reports the difference from position 0 in mm and steps (over 0.5 mm = steps lost), then parks inside the IN end; each driver's temperature flags (otpw, ot, t120 to t157) and fault flags, read at most once per second per driver and only while both motors are at rest. Every safety mechanism is sketch 14's (sensors and trips, working-range clamps, latched faults, DIAG, STOP, STOP & DISABLE, OTA guard, refusals while the other axis moves); the carriage STOP timeout now scales with the move's own speed and acceleration. **Carriage travel (2026-12-27):** about 400 mm between the sensors (user), so `CARRIAGE_MAX_TRAVEL_MM` is 420 (was 270) and `CARRIAGE_MAX_SEEK_MM` 450 (was 300); a full 450 mm seek at 20 mm/s takes about 23 s | written, UNTESTED on hardware (2026-12-20). Compiles for the ESP32 (esp32:esp32:esp32, core 3.3.12, arduino-cli 1.6.0 from the Arduino IDE app, **88 % of flash**, 1156607 bytes of 1310720, no warnings from the sketch's own files with `--warnings all`); also compiles with `ENABLE_CARRIAGE_AXIS` false (85 %, 1119955 bytes). Host tests: new `tools/tune_sim` (clamping and parsing of every setting, NVS load, the config.h text against `config.h`, the rest rules, the follower within the live limits and the brake ceiling), `tools/profile_sim` (also runs the follower at the TUNE minima and maxima against sketch 15), `tools/carriage_sim` and `tools/shake_sim` all pass against its headers. The page script passes `node --check` and a stubbed-DOM smoke test of the Tuning section. The ranges are first guesses and nothing has run on the boom. Needs its own `secrets.h` |

The driver was switched to the Adafruit TMC2209 on 2026-11-19 and the motor runs. Sketches 04 to 15 still use the `TMC2208Stepper` class for the arc driver (the carriage driver of sketches 13 to 15 uses `TMC2209Stepper`). All of them use 0.05 ohm, the real sense resistor value of the new board (04 to 08 changed from 0.11 on 2026-11-20). Sketches 01 to 08 and 11 have passed on hardware (08 and 11 on the Adafruit TMC2209); 10's ramp slider works (user-confirmed), 09 and 12 are untested. Only the access point fallback path in 03, 07 and 08 (used when the home network cannot be joined) is not confirmed.

**Sketch 13 and the 30-tooth carriage pulley:** sketch 13 still assumes the old 20-tooth carriage pulley (`CARRIAGE_STEPS_PER_MM` 80). The carriage is now built with a 30-tooth pulley (53.33 steps/mm), so **do not flash sketch 13 on the carriage as now built** until its `CARRIAGE_PULLEY_TEETH` / `CARRIAGE_STEPS_PER_MM` are changed: every commanded distance and speed would be 1.5 times the value on the page (a 100 mm move would travel 150 mm, the 5 mm end margins would be 7.5 mm, the seek limit and the 80 mm/s top speed would be 1.5 times larger), and measured distances would read 1.5 times short (a 250 mm travel would show as about 167 mm). Sketch 14 has the new value.

**Sketches 13 and 14 and the longer carriage travel:** the carriage now travels about 400 mm between its sensors (user, 2026-12-27). Only sketch 15 allows that (`CARRIAGE_MAX_TRAVEL_MM` 420, `CARRIAGE_MAX_SEEK_MM` 450). Sketches 13 and 14 still have 270 and 300 mm, so Calibrate radius will fault on them.

Not yet written: absolute moves in degrees (go to angle, eased sweep over a set duration), the two physical buttons, the rest of the web UI (go to angle, presets, jog) and a hardware e-stop with firmware support. Sketches 06 and 07 already home to the CW limit and shuttle between the sensors.

### Host test for the handheld feel

`tools/shake_sim/shake_sim.cpp` compiles `sketches/12_boom_presets/shake.h` and `config.h` on the computer (no Arduino toolchain needed) and simulates tens of thousands of RUN moves on a simple trapezoid-with-braking model of the stepper, at every preset in the `config.h` table. It asserts the invariants (acceleration untouched, slew limit, braking ceiling, fade-in, same target with no overshoot, Off sends nothing and matches the plain move, short moves not shaken), checks live preset switching mid-move (Off to Shaky, Shaky to Off, Shaky to Subtle, Natural to Subtle: the depth eases at `SHAKE_DEPTH_RATE_PER_S`), and prints speed and move-time statistics per preset. Run from the repository root (about 10 s):

```
g++ -std=c++17 -O2 -Wall -Wextra -Isketches/12_boom_presets \
    tools/shake_sim/shake_sim.cpp -o tools/shake_sim/shake_sim && tools/shake_sim/shake_sim
```

From sketch 12 the simulation tests sketch 12's `shake.h` (it takes a depth, not a percentage), so it no longer builds against sketch 11's.

Exit status 0 and `ALL CHECKS PASSED` mean every assertion held. The model has no command pipeline and no library rounding, so it does not replace a test on the boom.

### Host test for the carriage maths

`tools/carriage_sim/carriage_sim.cpp` compiles `sketches/14_boom_radius_profile/carriage.h` and `config.h` on the computer (since 2026-12-18; its expected numbers are for the 30-tooth pulley, 53.333 steps/mm, and the 5 to 200 mm/s speed range, so it no longer passes against sketch 13's `config.h`, which still has 80 steps/mm): mm/step conversions, working-range clamping, speed and acceleration, move time, the web-parameter parsers (bad, non-numeric and out-of-range values rejected), and the carriage state rules (motor on/off per state, when the sensors are evaluated, which states accept Calibrate radius and moves, RESET and STOP outcomes, OTA safety), and `diag.h` (the DIAG confirm and arm timing, when a DIAG pin is watched or latched for the bench readout, and the decoding of the driver's fault flags). The compile-time sanity checks (`static_assert`) in `carriage.h` also run when it is built. From the repository root:

```
g++ -std=c++17 -O2 -Wall -Wextra -Isketches/14_boom_radius_profile \
    tools/carriage_sim/carriage_sim.cpp -o tools/carriage_sim/carriage_sim && tools/carriage_sim/carriage_sim
```

Exit status 0 and `ALL CHECKS PASSED` mean every check held. It does not touch the stepper or the state machine, so it does not replace a test on the boom.

### Host test for the radius profile

`tools/profile_sim/profile_sim.cpp` compiles `sketches/14_boom_radius_profile/profile.h` and `config.h` on the computer: the three shapes hit their start, mid and end radii, span the whole move (u = p with `config.h`'s 0 and 1) and are flat and continuous at both ends, their slopes match a numeric derivative, the feasibility numbers match a brute-force numeric derivative of the radius over a simulated boom move (exactly for a boom at constant speed through a 10 % to 90 % window, and as an upper bound over 2052 simulated trapezoidal and triangular boom moves with the whole-move window: every distance, speed and ramp combination tested, with and without sine and square-wave handheld-feel worst cases at every preset; the brute force reaches 100 % of the speed bound and at most 86 % of the acceleration bound), the largest-span figure is exactly at the limit, Outer / Inner clamping keeps every rule, and the follower tracks the profile on a SIMPLIFIED model of a FastAccelStepper `moveTo()` (in the model: 0.1 to 0.4 mm largest error for feasible settings, including the largest span the check allows at the fastest boom; the carriage never leaves Inner..Outer and the settle move brings it to the end radius). From the repository root:

```
g++ -std=c++17 -O2 -Wall -Wextra -Isketches/14_boom_radius_profile \
    tools/profile_sim/profile_sim.cpp -o tools/profile_sim/profile_sim && tools/profile_sim/profile_sim
```

Exit status 0 means every check held. The stepper model is not the library (no command queue, no step rounding), so the real tracking error must be measured on the bench (the page shows it).

### Host test for the tuning settings (sketch 15)

`tools/tune_sim/tune_sim.cpp` compiles `sketches/15_boom_tuning/tune.h` (with that sketch's `carriage.h`, `profile.h` and `config.h`) on the computer: every setting's default is sketch 14's value; clamping to each `TUNE_` range and slider step (below, above, on and between steps, idempotent); the `/tune` value parser (in range, out of range, not a number, not whole); the layout-versioned load from NVS (no version, another version, out-of-range stored values, partial); the arc top speed derived from the sweep time (equal to `LEG_SPEED_MAX_HZ` at the default, never above the 50,000 steps/s cap); the "Settings for config.h" text (and, given the path, that every line's type, name and default match `config.h`); when flash writes and driver UART traffic are allowed; the 0.5 mm lost-steps threshold; and the follower's command against the live speed limit, the band and the brake ceiling at the TUNE minima, defaults and maxima. From the repository root:

```
g++ -std=c++17 -O2 -Wall -Wextra -Isketches/15_boom_tuning \
    tools/tune_sim/tune_sim.cpp -o tools/tune_sim/tune_sim && tools/tune_sim/tune_sim sketches/15_boom_tuning/config.h
```

`carriage_sim`, `profile_sim` and `shake_sim` also build against sketch 15 (`-Isketches/15_boom_tuning`); built that way, `profile_sim` also runs the follower on its simplified stepper model at the TUNE minima and maxima with a profile far beyond them and checks that the arm never exceeds the live speed limit or leaves Inner..Outer.

### Coding toolset

- **Sketches 01 to 09:** OpenCode with Claude-Sonnet5.5
- **Sketch 10:** Google Antigravity with Gemini 4 (High)
- **Sketch 11:** OpenCode with Claude-Sonnet5.5
- **Sketch 12:** OpenCode with Claude-Sonnet5.5
- **Sketch 13:** OpenCode with Claude-Sonnet5.5

## Setup

- Arduino IDE 2.x with the **esp32 by Espressif Systems** board package. Pin the core version once a combination works; libraries lag behind new cores.
- Board: **ESP32 Dev Module** (classic ESP32, not S3 or C3).
- **Upload speed: 115200.** Uploads failed at 921600 on this CH340 board.
- Libraries (Library Manager): **TMCStepper** now; **FastAccelStepper** when motion is added.
- If the upload hangs on "Connecting...", hold the BOOT button until it starts.

## WiFi credentials

Your network name and passwords are not committed. Before building sketch 03 (and likewise 07, 08, 09, 10, 11, 12, 13 and 14):

```
cd sketches/03_wifi_ap_test
cp secrets.example.h secrets.h     # then edit secrets.h
```

`secrets.h` holds `WIFI_SSID`, `WIFI_PASSWORD` and `AP_PASSWORD` (for the fallback access point) and is gitignored. The ESP32 only joins 2.4 GHz networks. The serial monitor prints the DHCP address it received; `http://boom.local` also works where mDNS is supported.

## Firmware updates (OTA) and recovery

Sketches `10_boom_ramp`, `11_boom_shake`, `12_boom_presets`, `13_boom_radius` and `14_boom_radius_profile` (the OTA code is identical; the file names in this section are sketch 10's) can take new firmware over WiFi from a browser, using ElegantOTA on the same web server as the control page (port 80). Sketches 01 to 09 have no OTA. Status (sketch 10; sketches 11 and 12 carry the same code; 12 is untested. Sketches 13 and 14 carry it too, but OTA is refused unless BOTH motors are stopped and disabled): OTA was enabled on the board with real credentials (user-confirmed 2026-11-30). A complete firmware upload, the 401 for a wrong password and the 409 refusal below are not yet recorded as tested on hardware.

**Safety first.** Read [Reboot and auto-calibration](#reboot-and-auto-calibration) before the first update: with the default `AUTO_CALIBRATE_ON_BOOT = true` the boom starts moving by itself shortly after the board reboots.

### Requirements

- The first copy of sketch 10 must go on **over USB**; OTA cannot install itself.
- `secrets.h` (copied from `secrets.example.h`, gitignored) needs `OTA_USER` and `OTA_PASSWORD` as well as `WIFI_SSID`, `WIFI_PASSWORD` and `AP_PASSWORD`. OTA is **switched off** (nothing is registered, `/update` answers `404 Not found: /update`, and the serial monitor prints `WARNING: OTA is DISABLED...`) when `OTA_USER` or `OTA_PASSWORD` is empty or `OTA_PASSWORD` is still the placeholder from `secrets.example.h`. The username is not checked against a placeholder. If either macro is missing from `secrets.h` the sketch does not compile. After fixing `secrets.h`, re-flash over USB.
- Libraries (Library Manager): TMCStepper, FastAccelStepper and **ElegantOTA** in its standard synchronous WebServer mode. Do not define `ELEGANTOTA_USE_ASYNC_WEBSERVER` (the default is 0). Last compiled against esp32 core 3.3.12, ElegantOTA 4.0.0, TMCStepper 0.7.3 and FastAccelStepper 2.0.1; other versions are untested. (The comment at the top of `10_boom_ramp.ino` still says ElegantOTA v3.x.)
- Partition scheme with **two OTA app slots**: the Arduino IDE default for ESP32 Dev Module, "Default 4MB with spiffs (1.2MB APP/1.5MB SPIFFS)", has two 1.25 MB slots. The sketch was about 1.05 MB (80% of a slot) when last built. Schemes without a second app slot (for example "No OTA") cannot take an OTA update.
- The board and your computer or tablet on the same network. The board first tries to join your home WiFi (`WIFI_SSID`, 15 s timeout). If it cannot, and `ENABLE_AP_FALLBACK` is true, it starts its own access point named `BoomCtrl` (WPA2, password `AP_PASSWORD`, at least 8 characters) and the address is normally `192.168.4.1`. The AP fallback has not been confirmed on hardware.

### Update steps

1. Build the app binary: Arduino IDE 2.x, **Sketch > Export Compiled Binary**. The files appear in a `build/<board>/` folder inside the sketch folder, normally `sketches/10_boom_ramp/build/esp32.esp32.esp32/` (`build/` is gitignored; check the IDE output pane if yours differs). Upload `10_boom_ramp.ino.bin`. Do **not** upload the `.merged.bin`, `.bootloader.bin` or `.partitions.bin` files: those are for USB recovery only.
2. Get the board into an OTA-safe state (see [When an update is refused](#when-an-update-is-refused)). On the control page press **STOP & DISABLE MOTOR**.
3. Find the address: the serial monitor (115200 baud) prints `Connected. DHCP address: http://...` at boot, or try `http://boom.local` (fine on macOS and iOS, often not on Android). On the fallback access point use `http://192.168.4.1`.
4. Open `http://<board-ip>/update` and log in with `OTA_USER` / `OTA_PASSWORD` when the browser asks.
5. Leave the mode on **Firmware** (there is no filesystem image), choose the `10_boom_ramp.ino.bin` file and upload. Keep the page open until it reports success.
6. The board reboots by itself about 2 s after a successful upload. Wait for it to reappear on the network.

### When an update is refused

Every request to `/update` and `/ota/*` (any method, including the upload itself) is checked in this order:

1. **HTTP Basic Auth** with `OTA_USER` / `OTA_PASSWORD`. If it fails the board answers **401** and the browser shows a login prompt. This applies whatever the motor is doing.
2. **Motor-safety check.** If the motor is not stopped and disabled the board answers **409** with `OTA refused: motor is moving or enabled (state: <STATE>). Press STOP & DISABLE MOTOR on the main page first.`

OTA is allowed only in these states, and only while the stepper is not running:

| State | How you get there |
|---|---|
| `DISABLED` | Press **STOP & DISABLE MOTOR** on the web page (it decelerates on the ramp first, then switches the driver off) |
| `IDLE` | Press **STOP** during the 5 s boot countdown (or boot with `AUTO_CALIBRATE_ON_BOOT = false`): motor disabled, not calibrated |
| `STOPPED` | Serial monitor `d` (hard stop and disable) |
| `FAULT`, `DRIVER_FAIL` | Latched faults; the motor is disabled |

Refused states: `BOOT_WAIT` (the countdown), `CAL_FAR`, `CAL_MEASURE`, `MOVING`, `STOPPING`, `HALTING`, `READY` and `HALTED` (the last two hold the motor enabled). When the update starts, the firmware also disables the driver and ignores START, HOME, RESET and STOP until the update has ended.

### Reboot and auto-calibration

> **WARNING: the boom moves by itself after an OTA update.** ElegantOTA reboots the board about 2 s after a successful upload. Nothing in the sketch skips start-up after an OTA reboot, so it behaves exactly like a power-up: it connects to WiFi (up to 15 s), then, because `AUTO_CALIBRATE_ON_BOOT` is `true` in `config.h`, counts down `BOOT_CALIBRATE_DELAY_MS` (5 s) and **starts moving without any button press**: it seeks the far sensor, measures the travel to the home sensor at `SEEK_SPEED_HZ` (2000 Hz) and goes home. The previous calibration is lost. Keep the boom area clear and the e-stop in reach before you press upload. To cancel, press **STOP** on the page (or send `s`) during the countdown. Set `AUTO_CALIBRATE_ON_BOOT = false` in `config.h` before building if you want the board to wait for RESET instead (that is a source change, made over USB or in the next build).

### Troubleshooting

| Symptom | Likely cause and fix |
|---|---|
| `/update` shows `Not found: /update` | OTA is disabled. Check the boot log for the `WARNING: OTA is DISABLED` line; set real `OTA_USER` / `OTA_PASSWORD` in `secrets.h` and re-flash over USB |
| Browser keeps asking for a login | Wrong `OTA_USER` / `OTA_PASSWORD` (the board answers 401). Use the values in the `secrets.h` the running firmware was built with |
| `409 OTA refused: motor is moving or enabled` | Press **STOP & DISABLE MOTOR** and retry; see the state table above |
| Cannot reach the board | Check the address in the serial monitor; try `http://boom.local`; check you are on the same 2.4 GHz network, or join `BoomCtrl` and use `http://192.168.4.1` |
| Upload fails straight away | Check the partition scheme has two OTA slots, and that you chose the app `10_boom_ramp.ino.bin`, not a merged or bootloader file |
| Upload stops half-way (WiFi drop) | Retry. An update writes to the spare app slot, so a failed upload leaves the running firmware in place |
| Boom starts moving after an upload | Expected: see [Reboot and auto-calibration](#reboot-and-auto-calibration) |
| Board does not boot, or OTA is no longer reachable | Recover over USB (below) |
| esptool cannot write, or flashing fails although the chip connects | See [Flash write protection](#flash-write-protection) |

### USB recovery

Use USB whenever OTA is disabled, the new firmware does not boot, or the board is unreachable. Close the serial monitor first. If the upload hangs on `Connecting...`, hold the BOOT button until it starts.

**Arduino IDE route.** Board **ESP32 Dev Module**, partition scheme **Default 4MB with spiffs**, upload speed **115200** (921600 failed on this CH340 board), pick the port (macOS `/dev/cu.usbserial-8410` here; on Linux and ChromeOS usually `/dev/ttyUSB0`), then **Upload**. `secrets.h` must exist in the sketch folder.

**Manual esptool route.** Export the binaries as above, then run esptool from the folder holding them. The esptool that the esp32 core installs is version 5.x (5.3.1 with core 3.3.12), whose commands use hyphens. Its location differs by system:

```
# macOS
ESPTOOL=~/Library/Arduino15/packages/esp32/tools/esptool_py/5.3.1/esptool
CORE=~/Library/Arduino15/packages/esp32/hardware/esp32/3.3.12
PORT=/dev/cu.usbserial-8410

# Linux and ChromeOS (Linux container; share the USB serial device with it first)
ESPTOOL=~/.arduino15/packages/esp32/tools/esptool_py/5.3.1/esptool
CORE=~/.arduino15/packages/esp32/hardware/esp32/3.3.12
PORT=/dev/ttyUSB0
```

The simplest recovery is the single merged image, which contains the bootloader, partition table, `boot_app0` and the app, written at offset 0x0:

```
"$ESPTOOL" --chip esp32 --port "$PORT" --baud 115200 write-flash \
  --flash-mode dio --flash-freq 80m --flash-size 4MB \
  0x0 10_boom_ramp.ino.merged.bin
```

Or write the parts separately, at the offsets of the default partition table (the same offsets the IDE uses):

```
"$ESPTOOL" --chip esp32 --port "$PORT" --baud 115200 write-flash \
  --flash-mode dio --flash-freq 80m --flash-size 4MB \
  0x1000  10_boom_ramp.ino.bootloader.bin \
  0x8000  10_boom_ramp.ino.partitions.bin \
  0xe000  "$CORE/tools/partitions/boot_app0.bin" \
  0x10000 10_boom_ramp.ino.bin
```

`boot_app0.bin` comes from the esp32 core, not from the export folder. Writing these regions does not touch the `nvs` partition (0x9000); `"$ESPTOOL" --chip esp32 --port "$PORT" erase-flash` wipes everything, so use it only if you mean to.

### Flash write protection

If the whole flash chip is write-protected, writes fail even though the board connects and responds. Read the flash status register:

```
"$ESPTOOL" --chip esp32 --port "$PORT" read-flash-status --bytes 2
```

A value of **0x4200** means the whole flash is protected (the 0x4000 bit in the upper status byte is the flash's complement-protect bit; 0x0200 is the quad-enable bit; this layout can differ between flash chips). Clear the protection and keep quad-enable:

```
"$ESPTOOL" --chip esp32 --port "$PORT" write-flash-status --bytes 2 --non-volatile 0x0200
```

Then **power-cycle** the board (unplug USB and the supply, plug them back in) and read the status again to confirm it now reads **0x0200**. `--non-volatile` writes bits that persist across power cycles, so do not change the value. Then repeat the flash.

### Security notes

- The login is HTTP Basic Auth over plain HTTP: the username and password cross the network unencrypted, so anyone on the same WiFi (or listening on the access point) can read them. Use a password you use nowhere else, and treat the home network as trusted.
- There is no limit on wrong-password attempts, and uploaded firmware is not signed or verified. Anyone who knows the password can replace the firmware on a controller that drives a motor at head height.
- `OTA_USER`, `OTA_PASSWORD`, `WIFI_PASSWORD` and `AP_PASSWORD` are compiled into the firmware as plain text. Do not share or publish the exported `.bin` or `.merged.bin` files, and never commit `secrets.h`.
- The guard checks the login itself, before the motor check, on `/update` and on every `/ota/*` route including the upload. ElegantOTA's own login is also left on as a second layer.
- OTA, like the rest of the web page, needs a working WiFi link. Neither is an emergency stop: keep the hardware e-stop (see Safety).

## Safety

The boom swings at head height. A hardware e-stop that cuts the motor supply must work independently of the firmware and WiFi. Never connect or disconnect the motor while the driver is powered. Treat all ratio, torque and current figures as estimates until calibrated on the real arm.
