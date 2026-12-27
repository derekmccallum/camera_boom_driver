// config.h - pins and tunables for sketch 15, the TUNING build (sketch 14: arc axis plus a carriage that
// slides along the boom arm and changes the camera's distance from the pole, plus the "Radius profile").
// UNTESTED on hardware. Sketch 15 turns nine of sketch 14's fixed PERFORMANCE limits into live settings
// (web sliders, saved in NVS on request): see "Live tuning settings" at the end. The constants those
// settings replace keep their sketch 14 names and values below and are now only the DEFAULTS of the live
// settings (the page's "Settings for config.h" output prints lines with the same names, ready to paste).
// Every SAFETY value (sensors, margins, seek limits, timeouts, DIAG) is sketch 14's, unchanged, except the
// carriage travel and seek limits (CARRIAGE_MAX_TRAVEL_MM, CARRIAGE_MAX_SEEK_MM), raised 2026-12-27 for the longer arm travel.
// Every CARRIAGE_ value is marked calculated, assumed or measured: nothing for the carriage is measured yet.
// Network name and passwords live in secrets.h (gitignored).
#pragma once
#include <stdint.h>

// ---- Axis switches (for bench-testing one axis alone) ----
// ENABLE_ARC_AXIS false: the arc axis is not configured, calibrated or shown on the page, and its
// driver stays disabled (GPIO 27 = EN is driven HIGH at the very start of setup()).
// ENABLE_CARRIAGE_AXIS false: no carriage pin is configured and the page hides the carriage
// section; the sketch then behaves as sketch 12.
// At least one must be true.
#define ENABLE_ARC_AXIS      true
#define ENABLE_CARRIAGE_AXIS true
#if !(ENABLE_ARC_AXIS) && !(ENABLE_CARRIAGE_AXIS)
#error "Set at least one of ENABLE_ARC_AXIS and ENABLE_CARRIAGE_AXIS to true in config.h"
#endif

// While one axis is moving, commands for the other axis are refused (with a message on the page).
// true = both may move at once. UNTESTED: the combined current and the shared 12 V supply have
// not been checked (see docs/speed_and_current.md).
constexpr bool CONCURRENT_AXES_ALLOWED = false;

// ---- Motor driver pins (same as sketches 04 to 09) ----
constexpr int PIN_STEP = 25;
constexpr int PIN_DIR  = 26;
constexpr int PIN_EN   = 27;   // active LOW (HIGH = motor disabled)

// ---- TMC2208 single-wire UART (Serial2) ----
constexpr int PIN_UART_RX = 16;
constexpr int PIN_UART_TX = 17;
constexpr unsigned long UART_BAUD = 115200;

// Sense resistors on the Adafruit TMC2209 breakout: R1 and R2 are 0.05 ohm (Adafruit's Eagle
// schematic, checked 2026-11-20; the board marking "50" agrees).
constexpr float R_SENSE = 0.05f;

// ---- Motor / driver settings ----
// Sketch 15: the DEFAULT of the live "Arc motor current" setting (range TUNE_ARC_CURRENT_MIN/MAX below).
constexpr uint16_t MOTOR_RMS_CURRENT_MA = 800;   // UNTESTED. With R_SENSE 0.05 this is about 800 mA real; sketch 08 passed at about 740 mA real. Raise further only after loading it, with a heatsink
constexpr uint16_t MICROSTEPS           = 16;
constexpr uint16_t MOTOR_FULL_STEPS_REV = 200;   // 1.8 degree motor
constexpr int32_t  STEPS_PER_REV = (int32_t)MOTOR_FULL_STEPS_REV * MICROSTEPS;  // 3200

// ESTIMATE ONLY, from the designed ~16:1 ratio: 3200 * 16 / 360. Used for DISPLAY
// ONLY (degrees on the web page). Every move is in steps, so a wrong value here
// cannot make the boom move further than it should. Calibrate on the real arm:
// measure the end-to-end angle the page reports against a real protractor reading.
constexpr float STEPS_PER_DEGREE = 142.2f;

// ---- Limit sensors (BIQU optical endstops, 3.3 V, input-only pins, no pull-up) ----
// CW limit = the end reached by turning clockwise, viewed from above.
constexpr int PIN_LIMIT_CW  = 34;
constexpr int PIN_LIMIT_CCW = 35;

// Bench-measured with sketch 06's '?' command: with this wiring BOTH sensors read
// HIGH when the beam is blocked and LOW when it is clear (active-HIGH), and the
// sensor LED is lit when blocked. Check with '?' (raw levels) if a sensor is ever
// swapped or rewired.
constexpr bool CW_BLOCKED_IS_HIGH  = true;
constexpr bool CCW_BLOCKED_IS_HIGH = true;

// ---- Direction ----
// Clockwise is viewed from above, looking down at the boom's pivot. Which DIR
// level turns the boom clockwise depends on how the motor is mounted (tested on
// the boom as built). If it is ever wrong, the boom reaches the other sensor first
// and the sketch stops with "wrong limit".
constexpr bool CW_IS_DIR_HIGH = true;

// ---- HOME END ----
// Which end of the working area is HOME. true = the clockwise (CW) end,
// false = the counter-clockwise (CCW) end. Position 0 is the home sensor; the
// position counts up towards the far end. This also decides which way START
// sweeps first (away from home) and where the HOME button sends the boom.
constexpr bool HOME_AT_CW_END = true;

// ---- Working area ----
// The two optical sensors define the boundaries of the area. The boom never runs
// into a sensor during normal moves: the working area is the sensor-to-sensor
// travel minus this margin at EACH end, so every move ends with a smooth ramp
// and the sensors stay a safety trip. Home is END_MARGIN_STEPS from the home
// sensor. At the estimated 142 steps/degree, 100 steps is about 0.7 degree, so
// sensors set 110 degrees apart give about 108.6 degrees of working area.
// It must cover the sensor-edge position error from the calibration (a few steps
// at the slow seek speed). Too small and the boom can false-trip at the ends.
constexpr int32_t END_MARGIN_STEPS = 100;

// ---- Start-up ----
// ARC AXIS ONLY: the carriage never calibrates at boot (see "Carriage start-up and parking").
// Seek both ends automatically after boot (after WiFi has connected) and wait
// BOOT_CALIBRATE_DELAY_MS first, so you can press STOP on the page or send 's' to
// cancel. THE BOOM MOVES BY ITSELF WHEN THIS IS true. If false, nothing moves
// until RESET is pressed on the page (or 'r' is sent on the serial monitor).
constexpr bool AUTO_CALIBRATE_ON_BOOT = true;
constexpr unsigned long BOOT_CALIBRATE_DELAY_MS = 5000;

// ---- Motion (units: microsteps/s and microsteps/s^2) ----
// Speed for seeking the two ends during calibration, and for the first move to
// home (not adjustable). Each sensor stop is abrupt, so overshoot grows with this.
constexpr uint32_t SEEK_SPEED_HZ = 2000;

// Run speed range, set as the time to travel SWEEP_DEG degrees (start of the move
// to the end of the move, ramps included at RAMP_TIME_MIN_S). The slider limits in
// steps/s are derived from these and STEPS_PER_DEGREE, which is an ESTIMATE, so
// the real times scale with the real ratio. Time a real 180 degree move once the
// arm is calibrated. HOME uses the same speed and ramp as a run.
constexpr float SWEEP_DEG            = 180.0f;
// Sketch 15: SWEEP_TIME_FASTEST_S is the DEFAULT of the live "Arc fastest 180 degree sweep" setting
// (range TUNE_SWEEP_TIME_FASTEST_MIN/MAX below), and LEG_SPEED_MAX_HZ is the speed slider's top end
// at that default. The firmware computes the live top end from the live setting (tune.h).
constexpr float SWEEP_TIME_FASTEST_S = 2.5f;   // slider maximum (default)
constexpr float SWEEP_TIME_SLOWEST_S = 6.0f;   // slider minimum, also the default

// Ramp up / down timespan range in seconds (live-adjustable from the web slider).
// Acceleration = speed / ramp_time. A STOP also decelerates at the active ramp.
// Minimum is sketch 09's fixed ramp time (0.4 s); longer ramps give gentler starts
// and stops without raising the peak motor speed.
constexpr float RAMP_TIME_MIN_S     = 0.4f;    // slider minimum, also the default (and calibration ramp)
constexpr float RAMP_TIME_MAX_S     = 2.0f;    // slider maximum
constexpr float RAMP_TIME_DEFAULT_S = RAMP_TIME_MIN_S;
constexpr uint32_t RAMP_TIME_MIN_MS     = (uint32_t)(RAMP_TIME_MIN_S * 1000.0f + 0.5f);
constexpr uint32_t RAMP_TIME_MAX_MS     = (uint32_t)(RAMP_TIME_MAX_S * 1000.0f + 0.5f);
constexpr uint32_t RAMP_TIME_DEFAULT_MS = (uint32_t)(RAMP_TIME_DEFAULT_S * 1000.0f + 0.5f);
constexpr uint32_t RAMP_STEP_MS         = 100; // 0.1 s slider steps

// Time for a move of D steps at cruise speed v is D / v + RAMP_TIME_MIN_S, so:
constexpr uint32_t LEG_SPEED_MAX_HZ =
    (uint32_t)(SWEEP_DEG * STEPS_PER_DEGREE / (SWEEP_TIME_FASTEST_S - RAMP_TIME_MIN_S) + 0.5f);
constexpr uint32_t LEG_SPEED_MIN_HZ =
    (uint32_t)(SWEEP_DEG * STEPS_PER_DEGREE / (SWEEP_TIME_SLOWEST_S - RAMP_TIME_MIN_S) + 0.5f);
constexpr uint32_t LEG_SPEED_DEFAULT_HZ = LEG_SPEED_MIN_HZ;   // start slow
static_assert(SWEEP_TIME_FASTEST_S > RAMP_TIME_MIN_S && SWEEP_TIME_SLOWEST_S > SWEEP_TIME_FASTEST_S,
              "need RAMP_TIME_MIN_S < SWEEP_TIME_FASTEST_S < SWEEP_TIME_SLOWEST_S");
static_assert(RAMP_TIME_MAX_MS >= RAMP_TIME_MIN_MS && RAMP_TIME_MIN_MS > 0,
              "need 0 < RAMP_TIME_MIN_MS <= RAMP_TIME_MAX_MS");

// ---- Handheld feel ("shake"): random, human-like variation of the RUN cruise speed ----
// speed command = base * (1 + depth * env * m(t)), where base = the speed slider,
// depth = the peak variation of the chosen preset (below), env fades the effect in
// over the start ramp and out before the end ramp, and m(t) is in [-1, 1] with zero mean.
// RUN moves only (not HOME, calibration or back-off). Preset 0 (depth 0) sends nothing extra
// to the stepper, so the move is identical to sketch 10. The checks are in shake.h
// (static_asserts) and tools/shake_sim. All values below are starting guesses to be tuned by
// eye on footage.

// The presets: one web button each, in this order. THIS TABLE IS THE ONLY PLACE the names and
// numbers live: the page builds its buttons from it (through the status JSON), and the serial
// output reads it. Change a name or a depth here and nothing else. Add or remove a line in
// BOTH arrays to change the number of buttons (SHAKE_PRESET_COUNT follows by itself).
// A depth is the PEAK speed variation as a fraction of the base speed: 0.35 = the speed
// command wanders by up to +/-35 % of the speed slider's value (typical swing is about a
// third of that, see docs/speed_and_current.md). Rules, all checked at compile time: the
// first depth is 0 (off), the depths never decrease, none is above 0.6, there are 1 to 8
// presets, and a name is 1 to 16 printable ASCII characters with no quote or backslash.
constexpr float SHAKE_PRESET_DEPTH[] = { 0.0f, 0.35f, 0.50f, 0.60f };
constexpr const char *const SHAKE_PRESET_NAMES[] = { "Off", "Subtle", "Natural", "Shaky" };
constexpr int SHAKE_PRESET_COUNT = (int)(sizeof(SHAKE_PRESET_DEPTH) / sizeof(SHAKE_PRESET_DEPTH[0]));
constexpr uint32_t SHAKE_PRESET_DEFAULT = 0;   // the preset after boot (0 = Off). Not persisted

// The largest preset depth (computed). shake.h checks it against the floor and the 0.6 cap,
// and the generator never uses a depth above it.
constexpr float shakeDepthLimit() {
  float m = 0.0f;
  for (int i = 0; i < SHAKE_PRESET_COUNT; i++) if (SHAKE_PRESET_DEPTH[i] > m) m = SHAKE_PRESET_DEPTH[i];
  return m;
}
constexpr float SHAKE_DEPTH_LIMIT = shakeDepthLimit();

// How often the speed command is updated (loop() only). The stepper is not touched
// between updates.
constexpr uint32_t SHAKE_UPDATE_MS = 50;
// Measured update interval is clamped to this, so one slow loop() cannot make a big step.
constexpr float SHAKE_DT_MAX_S = 0.25f;

// m(t) = SLOW_WEIGHT * slow + FAST_WEIGHT * fast. Each part: a new random target is drawn
// every HOLD_MIN..HOLD_MAX seconds (random interval) from a Gaussian (sd = SD, clipped to
// +/-TARGET_CLIP), and the part follows its target through a first-order low-pass (TAU).
constexpr float SHAKE_SLOW_WEIGHT = 0.8f;
constexpr float SHAKE_FAST_WEIGHT = 0.2f;
constexpr float SHAKE_SLOW_HOLD_MIN_S = 0.8f;
constexpr float SHAKE_SLOW_HOLD_MAX_S = 2.0f;
constexpr float SHAKE_SLOW_TAU_S      = 0.5f;
constexpr float SHAKE_SLOW_SD         = 0.5f;
constexpr float SHAKE_FAST_HOLD_MIN_S = 0.15f;
constexpr float SHAKE_FAST_HOLD_MAX_S = 0.40f;
constexpr float SHAKE_FAST_TAU_S      = 0.1f;
constexpr float SHAKE_FAST_SD         = 0.5f;   // not specified by the brief: same as the slow part
constexpr float SHAKE_TARGET_CLIP     = 1.0f;   // 2 sd at sd 0.5

// Choosing another preset mid-move moves the depth no faster than this many depth units per
// second (0.35 per second, as in sketch 11 where 100 % was 0.35 over 1 s). Off to Shaky (0.60)
// eases over about 1.7 s, Off to Subtle (0.35) over about 1.0 s.
constexpr float SHAKE_DEPTH_RATE_PER_S = 0.35f;

// The commanded speed changes by at most this fraction of the acceleration setting
// (accel = speed / ramp time), so the motor only ever sees gentle speed changes.
constexpr float SHAKE_SLEW_FRACTION = 0.5f;

// The commanded speed never exceeds BRAKE_SAFETY * sqrt(2 * accel * remaining steps), the
// speed that can still be braked to a stop at the acceleration setting. It has priority over
// the slew limit (riding it needs up to about 0.81 of the acceleration, and every move
// already brakes at 1.0 of it at the end). It only bites in the last ~1.2 ramp distances.
constexpr float SHAKE_BRAKE_SAFETY = 0.9f;

// Never below max(FLOOR_FRACTION * base, FLOOR_MIN_HZ): the boom never stops or reverses
// during a run. The floor wins over the braking ceiling.
constexpr float SHAKE_FLOOR_FRACTION = 0.3f;
constexpr float SHAKE_FLOOR_MIN_HZ   = 500.0f;

// "Ramp distance" = steps needed to reach the base speed = base^2 / (2 * accel).
// Moves shorter than SHAKE_MIN_MOVE_RAMPS ramp distances have no full trapezoid: no shake.
constexpr float SHAKE_MIN_MOVE_RAMPS = 2.0f;
// env: 0 at the start, smoothly 1 after one ramp distance (the start ramp). Towards the end
// it falls from 1 (at FAR ramp distances from the target) to 0 (at NEAR), so the final
// approach is the same as with no shake.
constexpr float SHAKE_END_FADE_NEAR_RAMPS = 1.3f;
constexpr float SHAKE_END_FADE_FAR_RAMPS  = 3.0f;

// ---- Sensor debounce ----
// A sensor changes state only after DEBOUNCE_COUNT consecutive samples that
// agree, taken at least SENSOR_SAMPLE_US apart. 3 x 1000 us = at least 2 ms
// between the first and the last sample. (Sensors are read on every loop();
// only reads that are SENSOR_SAMPLE_US apart count towards the streak.)
constexpr uint8_t  DEBOUNCE_COUNT   = 3;
constexpr unsigned long SENSOR_SAMPLE_US = 1000;

// ---- Safety limits ----
// The far sensor (first seek) and then the home sensor (measure) must be reached
// within this many steps. 180 degrees is about 25,600 steps at the estimated ratio,
// so 36,000 is about 250 degrees: room for an estimate that is up to 40 % low.
constexpr int32_t MAX_SEEK_STEPS = 36000;
// Measured travel below this is a fault (a sensor is probably stuck or mis-wired).
constexpr int32_t MIN_TRAVEL_STEPS = 800;
static_assert(MIN_TRAVEL_STEPS > 2 * END_MARGIN_STEPS,
              "MIN_TRAVEL_STEPS must leave a working area after the two end margins");
// When a move starts with the sensor we are leaving still blocked, it must clear
// within this many steps. Otherwise the motor is probably going the wrong way.
constexpr int32_t LEAVE_MAX_STEPS = 2 * STEPS_PER_REV;

// If the position at an unexpected sensor trip differs from the sensor's known
// position by more than this, the position is re-zeroed to that known position.
// Smaller errors are only logged.
constexpr int32_t ERROR_REZERO_STEPS = 50;

// A user STOP must bring the motor to rest within max(HALT_TIMEOUT_MS, ramp + margin),
// or it is a fault. Scaling with the active ramp prevents false faults on slow ramps.
constexpr unsigned long HALT_TIMEOUT_MS = 3000;
constexpr unsigned long HALT_TIMEOUT_MARGIN_MS = 2500;

// ================= Second axis: the carriage (gantry) on the boom arm =================
// Everything below is for the carriage. Nothing is measured yet, and apart from the DIAG wire (user,
// 2026-12-18, see the DIAG block) no carriage wiring is recorded as confirmed: the pins are a PLAN
// (docs/wiring.md) and every value is marked calculated, assumed or a first guess.

// ---- Carriage pins (PLAN, chosen from the free pins) ----
constexpr int PIN_STEP2 = 18;
constexpr int PIN_DIR2  = 19;
constexpr int PIN_EN2   = 21;   // active LOW (HIGH = driver off). Recommended: 10k pull-up to 3V3 on the board
// Driver UART on its own port (Serial1): RX direct to the driver's single UART pin, TX through 1k to the same pin.
constexpr int PIN_UART2_RX = 22;
constexpr int PIN_UART2_TX = 23;
// Optical sensors (BIQU TCST2103, 3.3 V). Input-only pins: no internal pull-up.
constexpr int PIN_LIMIT_IN  = 36;   // the sensor nearest the pole (smaller radius)
constexpr int PIN_LIMIT_OUT = 39;   // the sensor farthest from the pole

// ---- Carriage driver: a second Adafruit TMC2209 (ADA6121), ASSUMED to be the same board as the first ----
// ASSUMED 0.05 ohm. CHECK the "50" marking on this board's sense resistors.
constexpr float CARRIAGE_R_SENSE = 0.05f;
// First guess for a light load (about 1 kg, a guess). With 0.05 ohm the current steps are about 57 mA.
// Motor: Usongshine 17HS4023 NEMA 17 pancake (model read from its label, user 2026-12-15). Listings give
// 0.7 A per phase, 4.0 ohm, 3.2 mH, 13 to 14 N.cm holding; one Usongshine listing also says 1.0 A, 3.5 ohm.
// Do NOT raise this above 700 (the lower, 0.7 A rating) without watching the motor's temperature.
// The 30-tooth pulley (was 20) needs 1.5 times the motor torque for the same carriage force. Kept at
// 500 mA: the estimated need is still well below this motor's torque (see CARRIAGE_FOLLOW_ACCEL_MAX).
// Sketch 15: the DEFAULT of the live "Carriage motor current" setting (300 to 700 mA, TUNE_ below).
constexpr uint16_t CARRIAGE_RMS_CURRENT_MA = 500;
constexpr uint16_t CARRIAGE_MICROSTEPS = 16;
constexpr uint16_t CARRIAGE_FULL_STEPS_REV = 200;    // 1.8 degree motor (17HS4023 listings)
// The driver's UART address is set by its MS1/MS2 pins, which are not recorded: the sketch scans
// 0 to 3 at boot and uses the first that answers with this chip version.
constexpr uint8_t CARRIAGE_UART_ADDR_MAX = 3;
constexpr uint8_t CARRIAGE_CHIP_VERSION = 0x21;

// ---- Carriage mechanics ----
// CALCULATED: 30-tooth GT2 pulley (user, 2026-12-18; was 20-tooth), 2 mm pitch = 60 mm of belt per motor
// revolution; both belt ends are fixed to the gantry, so the gantry moves as far as the belt.
// 3200 / 60 = 53.333 steps per mm (was 80). Not a whole number: it is a float, and every mm -> steps
// conversion rounds to the nearest step (carriage.h). Distances below stay in mm and keep their meaning.
// Calibrate on the real carriage (move a measured distance, compare).
constexpr int CARRIAGE_PULLEY_TEETH = 30;
constexpr float CARRIAGE_BELT_PITCH_MM = 2.0f;
constexpr float CARRIAGE_MM_PER_REV = CARRIAGE_PULLEY_TEETH * CARRIAGE_BELT_PITCH_MM;   // 60
constexpr float CARRIAGE_STEPS_PER_MM =
    (float)CARRIAGE_FULL_STEPS_REV * CARRIAGE_MICROSTEPS / CARRIAGE_MM_PER_REV;       // 53.333

// Direction. IN end = the sensor nearest the pole; OUT end = the farthest. Position 0 = the IN
// sensor, counting up towards OUT.
// UNKNOWN until bench-tested: the DIR level that moves the carriage towards the IN end. If it is
// wrong the carriage runs towards the IN sensor while seeking OUT and the sketch stops with
// "wrong limit"; then flip this value.
constexpr bool CARRIAGE_IN_IS_DIR_HIGH = true;

// Sensor polarity, one constant per sensor. Active-HIGH is only what the ARC axis sensors measured
// (pin HIGH when the beam is blocked). NOT measured for these two: confirm with the '?' command.
constexpr bool CARRIAGE_IN_BLOCKED_IS_HIGH  = true;
constexpr bool CARRIAGE_OUT_BLOCKED_IS_HIGH = true;

// TBD, user to measure: the distance from the pole axis to the camera when the carriage is at its
// IN sensor (position 0). The page shows radius = RADIUS_AT_IN_END_MM + position. Left at 0 on purpose.
constexpr float RADIUS_AT_IN_END_MM = 0.0f;

// ---- Carriage motion (mm/s). All FIRST GUESSES, untested ----
constexpr float CARRIAGE_SEEK_SPEED_MMPS = 20.0f;   // calibration seek, and the first move off the IN sensor
constexpr uint32_t CARRIAGE_SPEED_MIN     = 5;      // slider limits in mm/s
// The user's choice (2026-12-18; was 80), NOT yet verified on the loaded carriage. The manual speed
// slider's maximum follows it; the default and the seek speed are unchanged. With the 30-tooth pulley,
// 200 mm/s is about 3.3 motor revolutions per second and about 10,700 steps/s (10,667).
// The radius profile may use up to PROFILE_SPEED_MARGIN x this (160 mm/s).
// Sketch 15: the DEFAULT of the live "Carriage max speed" setting (TUNE_CARRIAGE_SPEED_MAX_MIN/MAX).
constexpr uint32_t CARRIAGE_SPEED_MAX     = 200;
constexpr uint32_t CARRIAGE_SPEED_DEFAULT = 30;
// Sketch 14: acceleration = speed / ramp time for every carriage move. Sketch 15: only the SEEKS use this
// (calibration, the back-off to the IN end, and "Check carriage steps"): 20 mm/s / 0.5 s = 40 mm/s^2.
// Speed and acceleration are set when a move starts and never changed during it (changing the
// acceleration mid-move can overshoot in FastAccelStepper).
constexpr float CARRIAGE_RAMP_TIME_S = 0.5f;
// Sketch 15: the DEFAULT of the live "Carriage manual-move acceleration" setting (mm/s^2), used for the
// manual GO / IN / MID / OUT moves and the radius profile's move to its start radius. 400 = what sketch 14
// gave at full speed (200 mm/s / 0.5 s). Range TUNE_CARRIAGE_MOVE_ACCEL_MIN/MAX below.
constexpr float CARRIAGE_MOVE_ACCEL_MMPS2 = 400.0f;

// ---- Carriage start-up and parking ----
// The radius axis is used rarely, so it stays OFF until asked for: it does not calibrate at boot,
// its motor stays disabled until "Calibrate radius" (page) or 'c' (serial), and it is disabled
// again after every move ("parked": still calibrated, step position kept).
// Time the motor keeps holding after a move (or a STOP) before it is disabled. FIRST GUESS: long
// enough for the carriage to settle at rest.
constexpr uint32_t CARRIAGE_HOLD_AFTER_MOVE_MS = 300;
// Time from enabling the driver (EN2 LOW) to the first step pulse. FIRST GUESS: the TMC2209 needs
// a moment to switch its power stage on; no step pulse is ever sent while EN2 is HIGH.
constexpr uint32_t CARRIAGE_ENABLE_SETTLE_MS = 20;

// ---- Carriage working area and safety limits ----
// The working range is the measured sensor-to-sensor travel minus this margin at EACH end, so
// normal moves never touch a sensor (the sensors are only a safety trip). 5 mm = 267 steps at 53.333 steps/mm.
constexpr float CARRIAGE_END_MARGIN_MM = 5.0f;
// A seek longer than CARRIAGE_MAX_SEEK_MM is a fault (was 300). There is no time limit on a seek, only this distance:
// 450 mm at CARRIAGE_SEEK_SPEED_MMPS (20 mm/s) takes about 23 s.
constexpr float CARRIAGE_MAX_SEEK_MM   = 450.0f;
constexpr float CARRIAGE_MIN_TRAVEL_MM = 20.0f;    // measured travel outside min..max is a fault
// The user extended the travel (IN to OUT sensor) to about 400 mm (2026-12-27); 420 = that plus 20 mm. Was 270.
constexpr float CARRIAGE_MAX_TRAVEL_MM = 420.0f;
// ASSUMED: a sensor we are leaving must clear within this distance, or the direction is wrong.
constexpr float CARRIAGE_LEAVE_MAX_MM = 10.0f;
// At an unexpected sensor trip the position is re-zeroed to the sensor's known position if it
// differs by more than this (smaller errors are only logged). About 32 steps at 53.333 steps/mm (was 48 at 80).
constexpr float CARRIAGE_ERROR_REZERO_MM = 0.6f;

// ================= Radius profile (sketch 14): the carriage follows a boom RUN move =================
// During a boom RUN move (START) the carriage follows a smooth curve of the BOOM's progress p (0 to 1 =
// fraction of the RUN move's distance done, from the boom's actual step position), so the speed, ramp
// and handheld feel settings cannot put the two axes out of step. Formulas and checks: profile.h
// (host-tested by tools/profile_sim). The profile needs both axes (PROFILE_ENABLED). The mode and the
// two radii are set on the page and are NOT persisted (default Off). Every value below is a FIRST GUESS.
#define PROFILE_ENABLED (ENABLE_ARC_AXIS && ENABLE_CARRIAGE_AXIS)

// The carriage moves only between these fractions of the boom move: before START_FRAC it holds the
// start radius, after END_FRAC it holds the end radius. 0 and 1 (2026-12-18; was 0.10 and 0.90): the
// curve spans the whole RUN move, so the arm starts and finishes with the boom. The curves are flat at
// both ends and follow the boom's position, so the arm also slows with the boom's own ramps. The
// feasibility check counts the boom's ramps inside the window (profile.h). Because of the tracking lag
// the carriage may still have a few mm to go when the boom arrives: it then settles on the end radius
// and parks, and START is refused until it has finished.
// Rules (profile.h static_asserts): 0 <= START < END <= 1, END - START >= 0.2.
constexpr float PROFILE_START_FRAC = 0.0f;
constexpr float PROFILE_END_FRAC   = 1.0f;
// Outer must be at least this far above Inner (mm).
constexpr float PROFILE_MIN_SPAN_MM = 5.0f;
// How often loop() updates the carriage target while following (ms).
constexpr uint32_t PROFILE_UPDATE_MS = 20;
// START is refused unless the profile's peak carriage speed and acceleration stay within this fraction
// of CARRIAGE_SPEED_MAX and CARRIAGE_FOLLOW_ACCEL_MAX. The rest is headroom for the error correction.
// Sketch 15: the DEFAULT of the live "Profile margin" setting (0.5 to 1.0), and the check itself is
// the live three-way setting PROFILE_FEASIBILITY_MODE (below).
constexpr float PROFILE_SPEED_MARGIN = 0.8f;
// Sketch 15: what START does when the profile needs more than PROFILE_SPEED_MARGIN x the limits.
// 0 = Refuse (sketch 14's behaviour), 1 = Warn (START is allowed; the need, the limits and "the arm may lag
// the curve" are shown), 2 = Off (no check). DEFAULT of the live setting: 1 = Warn. Whatever the mode, the
// follower clamps its commands to the live speed and acceleration limits and the working range, so a
// profile that needs more only makes the arm lag the curve.
constexpr int PROFILE_FEASIBILITY_MODE = 1;
// Acceleration of the carriage while it follows (mm/s^2). Set once when the follow begins and never
// changed during it. The user's choice (2026-12-18; was 200), NOT yet verified on the loaded carriage.
// With PROFILE_SPEED_MARGIN 0.8 the profile may ask for up to 320 mm/s^2 (about 0.033 g). A normal
// carriage move at full speed accelerates at 200 mm/s / 0.5 s = 400 mm/s^2 too. Torque: the 17HS4023
// at 500 mA on the 30-tooth pulley could push a 1 kg (guessed) carriage roughly 23 times harder than
// 400 mm/s^2 (my estimate, same method as before: about 9 N.cm, before friction and the fall of torque
// with speed; it was about 70 times at 200 mm/s^2 on the 20-tooth pulley). The limit that matters is the
// drop arm and camera swinging like a pendulum: the camera tilts by roughly acceleration / g, about
// 2 degrees at 320 mm/s^2. Lower this if the camera sways on footage.
// Sketch 15: the DEFAULT of the live "Profile follower acceleration" setting (TUNE_FOLLOW_ACCEL_MIN/MAX).
constexpr float CARRIAGE_FOLLOW_ACCEL_MAX = 400.0f;
// Following (see profile.h, followCommand). FIRST GUESSES, check the tracking error on the bench:
// speed command = profile slope (feed-forward) + GAIN x position error, clamped to MIN..CARRIAGE_SPEED_MAX.
// Sketch 15: the gain is the DEFAULT of the live "Profile tracking gain" setting (0.5 to 10 per second).
constexpr float PROFILE_TRACK_GAIN_PER_S   = 3.0f;    // 1 mm behind = 3 mm/s faster
constexpr float PROFILE_FOLLOW_MIN_MMPS    = 0.5f;    // below this the target is the profile point itself
// The moveTo() target is put this many braking distances (speed^2 / (2 accel)) beyond the profile point,
// so the speed command, not the target, sets the pace. 1.5 = 50 % more than the braking distance.
constexpr float PROFILE_LEAD_BRAKING_FACTOR = 1.5f;
// Sketch 15 (new): the follower's brake ceiling (profile.h, followCommand). The speed command never exceeds
// PROFILE_BRAKE_SAFETY x sqrt(2 x follow acceleration x distance to the band edge it is heading for), less the
// distance covered in PROFILE_FOLLOW_LATENCY_S, so a late reversal (an over-limit profile let through by Warn
// or Off) cannot carry the carriage past Inner / Outer. FIRST GUESSES: the latency is the 20 ms update plus
// an ASSUMED 30 ms of steps already queued in FastAccelStepper.
constexpr float PROFILE_BRAKE_SAFETY = 0.9f;
constexpr float PROFILE_FOLLOW_LATENCY_S = 0.05f;
// Outer / Inner after boot (mm from the IN sensor). Clamped to the measured working range at use.
constexpr float PROFILE_OUTER_DEFAULT_MM = 100.0f;
constexpr float PROFILE_INNER_DEFAULT_MM = 50.0f;

// ================= TMC2209 DIAG fault inputs (both drivers). BOTH WIRED (user, 2026-12-18) =================
// Each Adafruit TMC2209 (ADA6121) DIAG output goes to its own ESP32 input. The module documentation
// describes DIAG as going HIGH on a driver error (overtemperature shutdown or short circuit) or on a
// stall, and as cleared by EN going HIGH. StallGuard is NOT configured (TCOOLTHRS stays 0, SGTHRS is
// not set), so DIAG is taken to mean a driver error. UNVERIFIED: which other conditions raise DIAG.
// DIAG is NOT an e-stop and does not detect a missing motor, a broken motor wire or the 12 V being cut.
// DIAG is 3.3 V logic: each driver's VDD is on the ESP32's 3V3.
// WIRED (user, 2026-12-18): both DIAG wires are fitted, arc driver DIAG to GPIO 32 and carriage driver
// DIAG to GPIO 33, each with its 10k pull-down from the GPIO to GND at the ESP32 end, as planned (so a
// disconnected wire reads LOW). The internal pull-downs on GPIO 32/33 are also switched on.
// NOT yet bench-tested (docs/outstanding.md: touch each pin to 3.3 V through 1k with that driver enabled).
constexpr int PIN_DIAG_ARC      = 32;   // arc driver DIAG (wired, user 2026-12-18)
constexpr int PIN_DIAG_CARRIAGE = 33;   // carriage driver DIAG (wired, user 2026-12-18)
// A pin is ignored completely (no fault can come from it) while its flag is false. Set a flag false
// again if that DIAG wire or its 10k pull-down is ever removed.
// If ENABLE_ARC_AXIS / ENABLE_CARRIAGE_AXIS is false, that axis's DIAG is ignored too.
constexpr bool ARC_DIAG_WIRED      = true;
constexpr bool CARRIAGE_DIAG_WIRED = true;
// FIRST GUESSES, from the Can-Roller (FAULT_CONFIRM_US / FAULT_ARM_MS there), not tuned on this rig:
constexpr uint32_t DIAG_CONFIRM_US = 1000;   // DIAG must stay HIGH this long before it counts as a fault
constexpr uint32_t DIAG_ARM_MS     = 50;     // DIAG is ignored for this long after that driver's EN goes LOW

// ================= Live tuning settings (sketch 15) =================
// Nine PERFORMANCE limits are live settings: a slider each on the page (the "Tuning" section), /tune?key=K&value=V,
// saved in NVS only when "Save settings" is pressed. Their DEFAULTS are the sketch 14 constants above (same names).
// The table, the clamping and the "Settings for config.h" text are in tune.h (host-tested by tools/tune_sim).
// Speed and acceleration settings take effect at the start of the next move, never mid-move; the two motor
// currents are written to the drivers over UART only while both motors are at rest.
// The hard range of each slider is below. ALL RANGES ARE FIRST GUESSES for a light camera (under 1 kg, probably
// much less), chosen so the user can go past what the hardware can do and tune DOWN. A value inside a range
// is NOT known to be safe for the motors, the drivers or the camera: see docs/speed_and_current.md.

// Carriage max speed (mm/s): caps manual carriage moves and the profile follower; the manual speed slider's top.
// 400 mm/s = 21,333 steps/s at the calculated 53.333 steps/mm, about 6.7 motor revolutions per second.
constexpr uint32_t TUNE_CARRIAGE_SPEED_MAX_MIN  = 5;
constexpr uint32_t TUNE_CARRIAGE_SPEED_MAX_MAX  = 400;
constexpr uint32_t TUNE_CARRIAGE_SPEED_MAX_STEP = 5;
// Carriage manual-move acceleration (mm/s^2): GO / IN / MID / OUT and the profile's move to its start radius.
// Seeks (calibration, Check carriage steps) keep CARRIAGE_SEEK_SPEED_MMPS / CARRIAGE_RAMP_TIME_S.
constexpr uint32_t TUNE_CARRIAGE_MOVE_ACCEL_MIN  = 50;
constexpr uint32_t TUNE_CARRIAGE_MOVE_ACCEL_MAX  = 5000;
constexpr uint32_t TUNE_CARRIAGE_MOVE_ACCEL_STEP = 50;
// Profile follower acceleration (mm/s^2), set once when a follow begins.
constexpr uint32_t TUNE_FOLLOW_ACCEL_MIN  = 50;
constexpr uint32_t TUNE_FOLLOW_ACCEL_MAX  = 5000;
constexpr uint32_t TUNE_FOLLOW_ACCEL_STEP = 50;
// Carriage motor current (mA RMS). Ceiling 700: the 17HS4023 is listed at 0.7 A per phase (one listing says 1.0 A).
// With 0.05 ohm sense resistors the driver's current steps are about 57 mA, so the read-back value differs a little.
constexpr uint32_t TUNE_CARRIAGE_CURRENT_MIN  = 300;
constexpr uint32_t TUNE_CARRIAGE_CURRENT_MAX  = 700;
constexpr uint32_t TUNE_CARRIAGE_CURRENT_STEP = 50;
// Arc motor current (mA RMS). The HANPOSE 17HS4401S listings give 1.5 to 1.7 A per phase. The Adafruit
// TMC2209 board has NO heatsink: watch the driver temperature flags (otpw, t120...) and fit a heatsink
// before running near the top of this range for long.
constexpr uint32_t TUNE_ARC_CURRENT_MIN  = 400;
constexpr uint32_t TUNE_ARC_CURRENT_MAX  = 1500;
constexpr uint32_t TUNE_ARC_CURRENT_STEP = 50;
// Arc fastest 180 degree sweep (s, ramps included at RAMP_TIME_MIN_S): sets the arc speed slider's top end.
// 1.0 s gives 42,660 steps/s at the ESTIMATED 142.2 steps/degree (about 800 motor rpm): far beyond what the
// motor can be expected to do on 12 V; it is there to be tuned down from.
constexpr float TUNE_SWEEP_TIME_FASTEST_MIN  = 1.0f;
constexpr float TUNE_SWEEP_TIME_FASTEST_MAX  = 6.0f;
constexpr float TUNE_SWEEP_TIME_FASTEST_STEP = 0.1f;
// Profile tracking gain (per second).
constexpr float TUNE_TRACK_GAIN_MIN  = 0.5f;
constexpr float TUNE_TRACK_GAIN_MAX  = 10.0f;
constexpr float TUNE_TRACK_GAIN_STEP = 0.1f;
// Profile margin (fraction of the speed and acceleration limits the feasibility check allows).
constexpr float TUNE_PROFILE_MARGIN_MIN  = 0.5f;
constexpr float TUNE_PROFILE_MARGIN_MAX  = 1.0f;
constexpr float TUNE_PROFILE_MARGIN_STEP = 0.01f;

// Highest step rate either axis may be commanded (steps/s). FastAccelStepper 2.0.x on the ESP32 allows
// up to 200,000 steps/s per stepper (esp32_queue.h: 80 ticks at 16 MHz, read from the installed source);
// this is a deliberately lower cap. The firmware also never commands more than the stepper's own
// getMaxSpeedInHz(). Both TUNE maxima above stay below it (checked in tune.h).
constexpr uint32_t TUNE_STEP_RATE_CAP_HZ = 50000;

// ---- Persistence (Preferences / NVS) ----
// Saved only by "Save settings" and only while both motors are at rest (a flash write stalls both ESP32
// cores' cache and would disturb the step timing). Change TUNE_LAYOUT_VERSION whenever the set of keys
// or their storage units change: stored values with another version are ignored (defaults are used).
constexpr char TUNE_NVS_NAMESPACE[] = "boomtune";
constexpr uint32_t TUNE_LAYOUT_VERSION = 1;

// ---- Tuning readouts ----
// Each driver's DRV_STATUS / GSTAT is read over UART at most once per TUNE_DRIVER_POLL_MS, and only while
// BOTH motors are at rest (a UART read blocks loop() for a few ms, up to about 15 ms per register with no reply).
constexpr uint32_t TUNE_DRIVER_POLL_MS = 1000;
// The carriage's peak acceleration is ESTIMATED from its ramp-generator speed sampled this often (ms).
constexpr uint32_t TUNE_ACCEL_SAMPLE_MS = 20;
// "Check carriage steps": the carriage seeks the IN sensor at CARRIAGE_SEEK_SPEED_MMPS. If the sensor is not
// reached within this distance past where the firmware expects it (position 0), more steps than that were
// lost (or the sensor moved): carriage fault. A FIRST GUESS.
constexpr float CARRIAGE_STEP_CHECK_OVERTRAVEL_MM = 10.0f;
// A difference above this is reported as lost steps (about 27 steps at 53.333 steps/mm).
constexpr float CARRIAGE_STEP_CHECK_WARN_MM = 0.5f;

// ---- WiFi / web ----
// Station mode: join the home network and take a DHCP address.
constexpr char HOSTNAME[] = "boom";   // DHCP hostname; also http://boom.local via mDNS
constexpr unsigned long WIFI_CONNECT_TIMEOUT_MS = 15000;

// If the home network is not found (e.g. on location), start our own access
// point instead so the tablet can still connect. Set false to disable.
constexpr bool ENABLE_AP_FALLBACK = true;
constexpr char AP_SSID[] = "BoomCtrl";
