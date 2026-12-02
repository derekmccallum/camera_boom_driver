// config.h - pins and tunables for sketch 11 (sketch 10 + "handheld feel" speed variation).
// UNTESTED on hardware. Built from sketch 10. R_SENSE below is confirmed from
// Adafruit's schematic, and the speed/ramp/shake settings below are NOT tested loaded.
// Sensor polarity was measured on the bench: both active-HIGH (see below).
// Network name and passwords live in secrets.h (gitignored).
#pragma once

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
constexpr float SWEEP_TIME_FASTEST_S = 2.5f;   // slider maximum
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
// depth = SHAKE_DEPTH_MAX * pct / 100 (pct = the web slider), env fades the effect in
// over the start ramp and out before the end ramp, and m(t) is in [-1, 1] with zero mean.
// RUN moves only (not HOME, calibration or back-off). pct = 0 sends nothing extra to the
// stepper, so the move is identical to sketch 10. The checks are in shake.h (static_asserts)
// and tools/shake_sim. All values below are starting guesses to be tuned by eye on footage.

// Peak speed variation at 100 %: +/-35 % of the base speed (typical about +/-15 %).
constexpr float SHAKE_DEPTH_MAX = 0.35f;
constexpr uint32_t SHAKE_PCT_STEP    = 5;     // slider step, %
constexpr uint32_t SHAKE_PCT_DEFAULT = 0;     // 0 = off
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

// Changing the slider moves the depth no faster than SHAKE_DEPTH_MAX per this many seconds.
constexpr float SHAKE_DEPTH_CHANGE_TIME_S = 1.0f;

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

// ---- WiFi / web ----
// Station mode: join the home network and take a DHCP address.
constexpr char HOSTNAME[] = "boom";   // DHCP hostname; also http://boom.local via mDNS
constexpr unsigned long WIFI_CONNECT_TIMEOUT_MS = 15000;

// If the home network is not found (e.g. on location), start our own access
// point instead so the tablet can still connect. Set false to disable.
constexpr bool ENABLE_AP_FALLBACK = true;
constexpr char AP_SSID[] = "BoomCtrl";
