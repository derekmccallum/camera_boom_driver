// 12_boom_presets
// Built from sketch 11 (sketch 10 + handheld feel) with the "Handheld feel" slider
// replaced by a row of preset buttons just below the ramp slider (Off / Subtle 35 % /
// Natural 50 % / Shaky 60 %): random, human-like variation of the cruise speed
// during RUN moves, like someone panning a phone by hand over the same subject
// take after take. Off = identical to sketch 10. The percentage on a button is the
// PEAK speed variation (+/- N % of the speed slider's value), taken directly as the
// depth. The names and depths live only in config.h (SHAKE_PRESET_NAMES /
// SHAKE_PRESET_DEPTH); the page builds its buttons from /status. Nothing else
// differs from sketch 11. See shake.h and the "Handheld feel" block in config.h.
// On start-up the boom seeks BOTH optical sensors to learn its working area, then
// goes HOME at the end chosen in config.h. The web page has:
//   - START / STOP. START sends the boom in the CURRENT DIRECTION to the far
//     boundary of the working area and stops there with the motor holding; the
//     direction flag then flips, so the next START travels back the other way.
//     STOP decelerates and holds wherever the boom is; the direction flag is kept,
//     so START resumes the same journey to the same end.
//   - a speed slider (live). The range is set in config.h as the time for a 180
//     degree move at the minimum ramp: fastest 2.5 s, slowest 6 s (default).
//   - a ramp slider (live) just below the speed slider. Adjusts the ramp up/down
//     timespan from RAMP_TIME_MIN_S (0.4 s, sketch 09's fixed ramp) up to
//     RAMP_TIME_MAX_S (2.0 s). Acceleration = speed / ramp_time.
//   - Handheld feel preset buttons (live) just below the ramp slider, default Off.
//     /shake?level=N picks a preset (0 = Off). During a RUN move (not HOME, calibration
//     or back-off) the speed command wanders by up to +/- the preset's peak depth
//     around the speed slider's value: slowly (1 to 2 s) with a small quicker
//     unsteadiness on top. Choosing another preset mid-move eases the depth over
//     about a second (SHAKE_DEPTH_RATE_PER_S).
//     The acceleration setting is not touched, the command is slew-limited to half
//     of it, and it never exceeds the speed that can still be braked in the remaining
//     distance, so the move ends at the same target. A move too short for a full
//     trapezoid is not shaken. The random seed is printed at each RUN start.
//   - STOP & DISABLE: decelerates the motor on the active ramp, then DISABLES it
//     (the driver is switched off, so the boom can be moved by hand). The
//     boundaries are forgotten and from then on the page accepts only RESET,
//     which seeks both sensors again (the motor is enabled again at that point).
//   - RESET: seek both sensors again and set a new working area
//   - HOME: send the boom to the home position (also works during a move); the
//     next START then travels away from home
//
// Behaviour:
//   - Boot: configures the driver, joins WiFi (AP fallback), then (if
//     AUTO_CALIBRATE_ON_BOOT) counts down BOOT_CALIBRATE_DELAY_MS and starts the
//     calibration BY ITSELF. STOP on the page, or 's' on the serial monitor,
//     cancels the countdown; RESET (or 'r') then starts the calibration.
//   - Calibration (SEEK_SPEED_HZ, 2000 by default, fixed RAMP_TIME_MIN_MS ramp):
//     seek the FAR sensor, then measure the travel to the HOME sensor, then move
//     to the home position, END_MARGIN_STEPS inside the home sensor. START and
//     HOME are disabled until this completes.
//   - Working area = sensor-to-sensor travel minus END_MARGIN_STEPS at each end.
//     Normal moves end with a smooth ramp inside it and never touch a sensor.
//   - Every run/home move ramps up and down over the selected ramp timespan
//     (acceleration = speed / ramp_time), so slow sweeps are gentle and fast
//     ones are not harsher than needed.
//   - A sensor that trips during a normal move is UNEXPECTED (lost steps, or a
//     sensor moved after calibration): the motor stops at once, the position is
//     re-synced to that sensor, and the boom waits. The direction flag is set to
//     travel back away from the tripped sensor. Press RESET after moving a sensor.
//   - Position 0 is the home sensor; the position counts up towards the far end.
//     HOME_AT_CW_END in config.h picks which end is home; nothing else changes.
//
// THIS MOVES THE MOTOR BY ITSELF A FEW SECONDS AFTER BOOT. Keep the e-stop / power
// switch in reach, keep the boom area clear, and keep a physical stop in place.
// STOP and everything else on the web page needs a working WiFi link, so it is NOT
// an emergency stop.
// Serial monitor (115200 baud): 'g' = START, 's' = STOP, 'h' = HOME, 'r' = RESET
// (seek the boundaries again), 'd' = hard stop and disable (reset the board to
// restart), '?' = status.
//
// STATUS: UNTESTED on hardware. shake.h is host-tested by tools/shake_sim.
//
// SETUP: copy secrets.example.h to secrets.h and fill in your network details.
//   cp secrets.example.h secrets.h
// The ESP32 supports 2.4 GHz WiFi only. The serial monitor prints the IP address.
// Open that address, or http://boom.local (mDNS: fine on macOS/iOS, often not
// on Android).
//
// Libraries: TMCStepper, FastAccelStepper, ElegantOTA v3.x (standard WebServer
// mode: leave ELEGANTOTA_USE_ASYNC_WEBSERVER at 0) (Arduino Library Manager).
// WiFi, WebServer, ESPmDNS and Update ship with the ESP32 core.

#include <atomic>
#include <math.h>
#include <WiFi.h>
#include <WebServer.h>
#include <ESPmDNS.h>
#include <Update.h>
#include <esp_random.h>
#include <ElegantOTA.h>
#include <TMCStepper.h>
#include <FastAccelStepper.h>
#include "config.h"
#include "shake.h"
#include "secrets.h"

// OTA web update credentials (/update) live in secrets.h (gitignored; placeholders
// are in secrets.example.h).
constexpr char OTA_AUTH_USER[] = OTA_USER;
constexpr char OTA_AUTH_PASS[] = OTA_PASSWORD;

// Placeholder password from secrets.example.h. OTA stays OFF while either
// credential is empty or the password is still the placeholder. The username
// ("admin" is fine) is not a secret, so it is not checked against a placeholder.
constexpr char OTA_PLACEHOLDER_PASS[] = "change-ota-password";
static bool otaEnabled = false;  // set once in setup()

TMC2208Stepper driver(&Serial2, R_SENSE);
FastAccelStepperEngine engine;
FastAccelStepper *stepper = nullptr;
WebServer server(80);

// Directions are relative to the home end, not to CW/CCW. The position counts UP
// when moving AWAY from home. (HOME_AT_CW_END maps this onto the real direction.)
enum Dir { TOWARD_HOME, AWAY_FROM_HOME };

// DIR pin level that makes the position count up (= moving away from home).
// Away from home is CCW when home is the CW end, and CW when home is the CCW end.
constexpr bool COUNT_UP_IS_DIR_HIGH = HOME_AT_CW_END ? !CW_IS_DIR_HIGH : CW_IS_DIR_HIGH;

enum State {
  S_DRIVER_FAIL,   // driver read-back failed at boot: motor never enabled
  S_BOOT_WAIT,     // countdown to the automatic calibration, motor disabled
  S_IDLE,          // not calibrated, motor disabled: waiting for RESET
  S_CAL_FAR,       // calibration, slow: towards the far sensor
  S_CAL_MEASURE,   // calibration, slow: far sensor to home sensor
  S_MOVING,        // a move to a target inside the working area (see `purpose`)
  S_STOPPING,      // forceStop issued at a sensor, waiting for the step queue to drain
  S_HALTING,       // user STOP: decelerating
  S_READY,         // calibrated, arrived at an end, motor enabled (holding), waiting for a command
  S_HALTED,        // user STOP (or unexpected sensor trip): at rest, holding, waiting
  S_STOPPED,       // hard stop from serial 'd', disabled
  S_FAULT,         // fault, disabled
  S_DISABLED       // web STOP & DISABLE: motor disabled, only RESET is accepted
};
static const char *STATE_NAMES[] = {
  "DRIVER_FAIL", "BOOT_WAIT", "IDLE", "CAL_FAR", "CAL_MEASURE", "MOVING",
  "STOPPING", "HALTING", "READY", "HALTED", "STOPPED", "FAULT", "DISABLED"
};

// Why the current S_MOVING move is happening.
enum MovePurpose { P_NONE, P_BACKOFF, P_HOME, P_RUN };
static const char *PURPOSE_NAMES[] = { "none", "backoff", "home", "run" };

// What to do once the motor has really stopped on a sensor.
enum AfterStop { AS_NONE, AS_FAR_FOUND, AS_HOME_FOUND, AS_TRIP };

// What to do once a user STOP has brought the motor to rest.
enum AfterHalt { AH_NONE, AH_HOME, AH_CALIBRATE, AH_DISABLE };

// Debounced optical limit sensor.
struct Limit {
  const char *name;
  int pin;
  bool blockedIsHigh;
  bool blocked;                 // debounced state
  uint8_t streak;               // consecutive differing samples seen so far
  unsigned long lastSampleUs;
};
Limit cwLimit  = { "CW",  PIN_LIMIT_CW,  CW_BLOCKED_IS_HIGH,  false, 0, 0 };
Limit ccwLimit = { "CCW", PIN_LIMIT_CCW, CCW_BLOCKED_IS_HIGH, false, 0, 0 };
Limit &homeLimit = HOME_AT_CW_END ? cwLimit : ccwLimit;
Limit &farLimit  = HOME_AT_CW_END ? ccwLimit : cwLimit;

// Shared with the web task (written by one side, read by the other).
volatile State state = S_IDLE;
volatile MovePurpose purpose = P_NONE;
volatile bool calibrated = false;
volatile int32_t travelSteps = 0;        // measured home sensor to far sensor
volatile unsigned long bootWaitStartMs = 0;
const char *volatile faultReason = "";   // always points at a string literal
const char *volatile notice = "";        // ditto; shown on the page, no quotes in it
std::atomic<bool> startRequested(false);
std::atomic<bool> stopRequested(false);
std::atomic<bool> homeRequested(false);
std::atomic<bool> resetRequested(false);
std::atomic<bool> disableRequested(false);
std::atomic<uint32_t> legSpeedHz(LEG_SPEED_DEFAULT_HZ);
std::atomic<uint32_t> rampTimeMs(RAMP_TIME_DEFAULT_MS);
std::atomic<uint32_t> shakeLevel(SHAKE_PRESET_DEFAULT);   // handheld feel preset, 0..SHAKE_PRESET_COUNT-1
std::atomic<bool> otaActive(false);

// Motion state machine, only touched by loop().
AfterStop afterStop = AS_NONE;
AfterHalt afterHalt = AH_NONE;
Dir moveDir = AWAY_FROM_HOME;   // direction of the current move
// Direction flag: the direction of the current run leg, or of the next one if the
// boom is at rest at an end. Kept across a STOP so START resumes. Read by the web task.
volatile Dir runDir = AWAY_FROM_HOME;
int32_t legStartPos = 0;        // position when this move began (leave check)
bool otherCleared = false;      // the sensor we are leaving has read clear
bool haltForced = false;        // a sensor tripped during the STOP deceleration
// The slider values the running move was last given, and the speed command actually sent
// to the stepper. They differ only while the handheld feel is modulating the speed.
uint32_t appliedBaseHz = 0;     // the speed slider's value (sets the acceleration)
uint32_t appliedCmdHz = 0;      // speed last sent to setSpeedInHz() (the base speed unless shaking)
uint32_t appliedRampMs = RAMP_TIME_DEFAULT_MS; // ramp time the running move was last given
shake::Move shakeMove;          // handheld feel for the current RUN move (loop() only)
unsigned long moveStartMs = 0;
unsigned long stopStartMs = 0;
unsigned long haltStartMs = 0;

static Dir opposite(Dir d) { return d == TOWARD_HOME ? AWAY_FROM_HOME : TOWARD_HOME; }
static Limit &limitFor(Dir d) { return d == TOWARD_HOME ? homeLimit : farLimit; }
static int32_t absI(int32_t v) { return v < 0 ? -v : v; }

// The chosen handheld feel preset (always a valid index) and its peak depth.
static uint32_t shakeLevelNow() {
  uint32_t l = shakeLevel.load();
  return l < (uint32_t)SHAKE_PRESET_COUNT ? l : (uint32_t)SHAKE_PRESET_COUNT - 1;
}
static float shakeDepthNow() { return SHAKE_PRESET_DEPTH[shakeLevelNow()]; }

// Acceleration for a move with cruise speed hz and ramp timespan rampMs:
// it ramps up (and down) in rampMs milliseconds.
static uint32_t accelFor(uint32_t hz, uint32_t rampMs) {
  float rampS = (float)rampMs / 1000.0f;
  uint32_t a = (uint32_t)((float)hz / rampS);
  return a < 1 ? 1 : a;
}

// Time in seconds for a move of `steps` at cruise speed hz and ramp rampMs,
// ramps included (trapezoidal when steps >= hz * rampS, triangular otherwise).
static float moveSeconds(float steps, uint32_t hz, uint32_t rampMs) {
  float rampS = (float)rampMs / 1000.0f;
  float v = (float)hz;
  if (steps >= v * rampS) return steps / v + rampS;
  return 2.0f * sqrtf(steps * rampS / v);
}

// Real-world name of the sensor in direction d ("CW" or "CCW").
static const char *endName(Dir d) {
  bool cw = (d == TOWARD_HOME) == HOME_AT_CW_END;
  return cw ? "CW" : "CCW";
}
static const char *dirText(Dir d) { return d == TOWARD_HOME ? "towards home" : "away from home"; }

// Working area, in steps from the home sensor. Home is END_MARGIN_STEPS inside it.
static int32_t homePos() { return END_MARGIN_STEPS; }
static int32_t farPos()  { return travelSteps - END_MARGIN_STEPS; }
static int32_t edgePos(Dir d) { return d == AWAY_FROM_HOME ? travelSteps : 0; }

// ---- Sensors ----

static bool rawBlocked(const Limit &l) {
  return (digitalRead(l.pin) == HIGH) == l.blockedIsHigh;
}

// Called on every loop(). A change is accepted only after DEBOUNCE_COUNT
// consecutive differing samples, SENSOR_SAMPLE_US apart. Any read that agrees
// with the debounced state restarts the count.
static void updateLimit(Limit &l) {
  bool raw = rawBlocked(l);
  if (raw == l.blocked) {
    l.streak = 0;
    return;
  }
  unsigned long now = micros();
  if (l.streak == 0) {
    l.streak = 1;
    l.lastSampleUs = now;
    return;
  }
  if (now - l.lastSampleUs < SENSOR_SAMPLE_US) return;
  l.lastSampleUs = now;
  if (++l.streak >= DEBOUNCE_COUNT) {
    l.blocked = raw;
    l.streak = 0;
  }
}

static void printSensorLine(const Limit &l, const char *role) {
  bool high = digitalRead(l.pin) == HIGH;
  Serial.printf("  %-3s (GPIO %d, %s): raw %s -> %s   debounced: %s   (blocked = %s)\n",
                l.name, l.pin, role, high ? "HIGH" : "LOW",
                (high == l.blockedIsHigh) ? "BLOCKED" : "clear",
                l.blocked ? "BLOCKED" : "clear",
                l.blockedIsHigh ? "HIGH" : "LOW");
}

// ---- Help / status ----

static void printHelp() {
  Serial.println();
  Serial.println("Commands:");
  Serial.println("  g  START: travel to the end in the current direction (same as the START button)");
  Serial.println("  s  STOP: decelerate and hold (same as the STOP button)");
  Serial.println("  h  HOME: go to the home position (same as the HOME button)");
  Serial.println("  r  RESET: seek both sensors again (same as the RESET button)");
  Serial.println("  d  hard stop and disable the motor (reset the board to restart)");
  Serial.println("  ?  state, position, sensors and driver diagnostics");
}

static void printStatus() {
  uint32_t spd = legSpeedHz.load();
  uint32_t rmp = rampTimeMs.load();
  Serial.println();
  Serial.printf("state: %s  purpose: %s  calibrated: %s  position: %ld steps  moving: %s  speed: %lu Hz  ramp: %.1f s (%lu ms)\n",
                STATE_NAMES[state], PURPOSE_NAMES[purpose], calibrated ? "yes" : "no",
                (long)stepper->getCurrentPosition(), stepper->isRunning() ? "yes" : "no",
                (unsigned long)spd, rmp / 1000.0f, (unsigned long)rmp);
  Serial.printf("handheld feel: %s (peak +/- %.0f %%, preset %lu)  active on this move: %s  speed command: %lu Hz (slider %lu Hz)\n",
                SHAKE_PRESET_NAMES[shakeLevelNow()], SHAKE_PRESET_DEPTH[shakeLevelNow()] * 100.0f,
                (unsigned long)shakeLevelNow(),
                (state == S_MOVING && purpose == P_RUN && shakeMove.engaged()) ? "yes" : "no",
                (unsigned long)appliedCmdHz,
                (unsigned long)appliedBaseHz);
  Serial.printf("next START travels %s (%s end)\n", dirText(runDir), endName(runDir));
  if (calibrated) {
    Serial.printf("travel (sensor to sensor): %ld steps (~%.1f deg, estimate)  working area: %ld to %ld steps (~%.1f deg)\n",
                  (long)travelSteps, travelSteps / STEPS_PER_DEGREE,
                  (long)homePos(), (long)farPos(), (farPos() - homePos()) / STEPS_PER_DEGREE);
  }
  Serial.println("sensors:");
  printSensorLine(homeLimit, "home");
  printSensorLine(farLimit, "far");

  uint32_t drv = driver.DRV_STATUS();
  if (drv == 0 || drv == 0xFFFFFFFF) {
    Serial.println("driver: no valid UART reply (check wiring / 12 V)");
    return;
  }
  Serial.printf("driver: rms_current %u mA, microsteps %u, cs_actual %u\n",
                driver.rms_current(), driver.microsteps(), driver.cs_actual());
  Serial.printf("  over-temp: %u  pre-warn: %u\n", driver.ot(), driver.otpw());
  Serial.printf("  short to GND  A:%u B:%u   short to supply  A:%u B:%u\n",
                driver.s2ga(), driver.s2gb(), driver.s2vsa(), driver.s2vsb());
  Serial.printf("  open load     A:%u B:%u (only meaningful while stationary/enabled; 1 = coil not connected)\n",
                driver.ola(), driver.olb());
  Serial.printf("  GSTAT: reset %u  drv_err %u  uv_cp %u\n",
                driver.reset(), driver.drv_err(), driver.uv_cp());
}

// ---- Driver ----

static bool configureDriver() {
  Serial2.begin(UART_BAUD, SERIAL_8N1, PIN_UART_RX, PIN_UART_TX);
  driver.begin();
  delay(100);

  uint32_t ioin = driver.IOIN();
  uint8_t version = (ioin >> 24) & 0xFF;
  if (ioin == 0 || ioin == 0xFFFFFFFF) {
    Serial.println("ERROR: no UART reply from TMC2208. Check 12 V (on BEFORE the ESP32 boots) and wiring.");
    return false;
  }
  Serial.printf("TMC2208 replied, chip version 0x%02X\n", version);

  driver.pdn_disable(true);        // use UART, not the PDN pin
  driver.I_scale_analog(false);    // current from UART, not VREF pot
  driver.mstep_reg_select(true);   // microsteps from UART, not MS1/MS2
  driver.toff(5);
  driver.microsteps(MICROSTEPS);
  driver.rms_current(MOTOR_RMS_CURRENT_MA);
  driver.en_spreadCycle(false);    // StealthChop: quiet
  driver.pwm_autoscale(true);

  // Read back: microsteps must match exactly; current is quantised by the
  // driver (sketch 05 read back 397 mA for 400), so allow 10 %.
  int currentErr = absI((int32_t)driver.rms_current() - (int32_t)MOTOR_RMS_CURRENT_MA);
  bool ok = driver.microsteps() == MICROSTEPS &&
            currentErr <= (int)(MOTOR_RMS_CURRENT_MA / 10);
  Serial.printf("Configured: %u mA, %u microsteps -> %s\n",
                driver.rms_current(), driver.microsteps(), ok ? "OK" : "READBACK MISMATCH");
  return ok;
}

// ---- Motor control ----

static void haltAndDisable() {
  shakeMove.end();
  stepper->forceStop();
  stepper->disableOutputs();
  digitalWrite(PIN_EN, HIGH);      // belt and braces: EN HIGH = driver off
}

// Fault: stop, disable, print the reason, stay stopped until reset.
static void fault(const char *reason) {
  haltAndDisable();
  faultReason = reason;
  state = S_FAULT;
  Serial.println();
  Serial.printf("FAULT: %s\n", reason);
  Serial.printf("Motor DISABLED. Position %ld, travelSteps %ld. Reset the board to restart.\n",
                (long)stepper->getCurrentPosition(), (long)travelSteps);
}

// Web STOP & DISABLE, final step: the motor is at rest (or was already). Switch the
// driver off so the boom can be moved by hand, forget the boundaries (the boom may be
// moved), and from now on accept only RESET.
static void disableNow() {
  haltAndDisable();
  purpose = P_NONE;
  afterStop = AS_NONE;
  afterHalt = AH_NONE;
  haltForced = false;
  calibrated = false;
  notice = "Motor disabled. Move the boom by hand if needed, then press RESET to seek the sensors again.";
  state = S_DISABLED;
  Serial.println("STOP & DISABLE: motor DISABLED. Only RESET (web page, or 'r') is accepted now.");
}

// Serial 'd': hard stop and disable, terminal until reset.
static void hardDisable() {
  if (state == S_FAULT) {
    Serial.println("Already in FAULT: motor disabled. Reset the board to restart.");
    return;
  }
  haltAndDisable();
  if (state != S_DRIVER_FAIL) state = S_STOPPED;
  Serial.println("Disable: motor DISABLED. Reset the board to restart.");
}

// Start an absolute move with the ramp. The ramp parameters are set on every
// move, so every move accelerates and decelerates.
static bool startMoveTo(int32_t target, uint32_t hz, uint32_t rampMs) {
  shakeMove.end();   // every new move starts with the handheld feel off; startRunLeg() re-arms it
  appliedBaseHz = hz;
  appliedCmdHz = hz;
  appliedRampMs = rampMs;
  stepper->setSpeedInHz(hz);
  stepper->setAcceleration(accelFor(hz, rampMs));
  MoveResultCode r = stepper->moveTo(target);
  moveStartMs = millis();
  if (r != MOVE_OK) {
    fault("moveTo() was rejected by FastAccelStepper");
    return false;
  }
  return true;
}

// isRunning() may not have gone true yet in the first loop after moveTo(), so
// a move only counts as finished after a short grace time.
static bool moveFinished() {
  return !stepper->isRunning() && (millis() - moveStartMs > 30);
}

// Record the start of a move in direction d.
static void beginLeg(Dir d) {
  moveDir = d;
  legStartPos = stepper->getCurrentPosition();
  // The sensor we are leaving may still be blocked; it must clear, and must not
  // trip again once it has.
  otherCleared = !limitFor(opposite(d)).blocked;
}

// Move to an absolute target inside the working area. The target is finite and
// always inside the sensors, so the move ends by itself on the ramp.
static void startGoto(int32_t target, uint32_t hz, uint32_t rampMs, MovePurpose p) {
  Dir d = target >= stepper->getCurrentPosition() ? AWAY_FROM_HOME : TOWARD_HOME;
  beginLeg(d);
  purpose = p;
  if (startMoveTo(target, hz, rampMs)) state = S_MOVING;
}

// Handheld feel, start of a RUN move (moveTo() has just been accepted; the motor is at rest).
static void shakeBegin(int32_t target) {
  uint32_t seed = esp_random();
  uint32_t level = shakeLevelNow();
  float depth = SHAKE_PRESET_DEPTH[level];
  shakeMove.begin(seed, millis(), stepper->getPositionAfterCommandsCompleted(), target,
                  (float)appliedBaseHz, (float)accelFor(appliedBaseHz, appliedRampMs), depth);
  Serial.printf("SHAKE: seed 0x%08lX, handheld feel %s (peak +/- %.0f %%), %s\n",
                (unsigned long)seed, SHAKE_PRESET_NAMES[level], depth * 100.0f,
                shakeMove.eligible() ? "move long enough" : "move too short for a full trapezoid: not shaken");
}

static void startRunLeg(Dir d) {
  runDir = d;
  uint32_t hz = legSpeedHz.load();
  uint32_t rmp = rampTimeMs.load();
  int32_t target = (d == AWAY_FROM_HOME) ? farPos() : homePos();
  Serial.printf("RUN: %s (%s sensor side) at %lu Hz, ramp %.1f s, to position %ld (about %.1f s for the full working area)\n",
                dirText(d), endName(d), (unsigned long)hz, rmp / 1000.0f, (long)target,
                moveSeconds((float)(farPos() - homePos()), hz, rmp));
  startGoto(target, hz, rmp, P_RUN);
  if (state == S_MOVING) shakeBegin(target);
}

static void startHome() {
  runDir = AWAY_FROM_HOME;   // the next START travels away from home
  uint32_t hz = legSpeedHz.load();
  uint32_t rmp = rampTimeMs.load();
  Serial.printf("HOME: to position %ld at %lu Hz, ramp %.1f s\n",
                (long)homePos(), (unsigned long)hz, rmp / 1000.0f);
  startGoto(homePos(), hz, rmp, P_HOME);
}

// Calibration step 2: from the far sensor towards the home sensor, slowly.
static void startMeasure() {
  beginLeg(TOWARD_HOME);
  Serial.printf("MEASURE: %s at %lu Hz to the home (%s) sensor (max %ld steps)\n",
                dirText(TOWARD_HOME), (unsigned long)SEEK_SPEED_HZ, endName(TOWARD_HOME),
                (long)MAX_SEEK_STEPS);
  if (startMoveTo(stepper->getCurrentPosition() - MAX_SEEK_STEPS, SEEK_SPEED_HZ, RAMP_TIME_MIN_MS)) {
    state = S_CAL_MEASURE;
  }
}

// Calibration step 1: seek the far sensor, slowly. Position is set to 0 here, as
// a temporary origin; it is zeroed again at the home sensor.
static void startCalibration() {
  calibrated = false;
  purpose = P_NONE;
  travelSteps = 0;
  notice = "";
  afterHalt = AH_NONE;
  stepper->enableOutputs();
  stepper->setCurrentPosition(0);
  Serial.println();
  Serial.println("CALIBRATE: Motor ENABLED. Seeking both sensors to find the working area.");
  if (farLimit.blocked) {
    Serial.printf("  far (%s) sensor already blocked, treating it as found.\n", endName(AWAY_FROM_HOME));
    startMeasure();
    return;
  }
  beginLeg(AWAY_FROM_HOME);
  Serial.printf("SEEK: %s at %lu Hz to the far (%s) sensor (max %ld steps)\n",
                dirText(AWAY_FROM_HOME), (unsigned long)SEEK_SPEED_HZ, endName(AWAY_FROM_HOME),
                (long)MAX_SEEK_STEPS);
  if (startMoveTo(MAX_SEEK_STEPS, SEEK_SPEED_HZ, RAMP_TIME_MIN_MS)) state = S_CAL_FAR;
}

// Slider moved while a run or home move is going: apply speed and ramp on the fly.
// The speed slider's value (appliedBaseHz) and the speed command sent to the stepper
// (appliedCmdHz) are tracked separately. While the handheld feel is modulating, the
// speed command belongs to shakeUpdate(): a speed or ramp slider change only updates the
// acceleration here, and shakeUpdate() slews the command to the new base. Otherwise
// this behaves exactly as in sketch 10.
static void applyMotionParams() {
  if (purpose != P_RUN && purpose != P_HOME) return;
  uint32_t wantHz = legSpeedHz.load();
  uint32_t wantRampMs = rampTimeMs.load();
  if (wantHz == appliedBaseHz && wantRampMs == appliedRampMs) return;
  appliedBaseHz = wantHz;
  appliedRampMs = wantRampMs;
  if (purpose == P_RUN && shakeMove.engaged()) {
    stepper->setAcceleration(accelFor(wantHz, wantRampMs));   // the speed slider / ramp changed it (as in sketch 10)
  } else {
    appliedCmdHz = wantHz;
    shakeMove.syncBase(wantHz);
    stepper->setSpeedInHz(wantHz);
    stepper->setAcceleration(accelFor(wantHz, wantRampMs));
  }
  stepper->applySpeedAcceleration();
  Serial.printf("Motion changed: %lu Hz, ramp %.1f s\n",
                (unsigned long)wantHz, wantRampMs / 1000.0f);
}

// Called from loop() on every pass while MOVING. Updates the speed command every
// SHAKE_UPDATE_MS during a RUN move. Only the speed is changed: the acceleration setting
// stays accelFor(base, ramp) (invariant 1). The depth is read from the preset on every update.
static void shakeUpdate() {
  if (state != S_MOVING || purpose != P_RUN) return;   // shake is off outside a RUN move
  shake::Update u = shakeMove.update(millis(), stepper->getPositionAfterCommandsCompleted(),
                                     appliedBaseHz, accelFor(appliedBaseHz, appliedRampMs),
                                     shakeDepthNow(), (float)LEG_SPEED_MAX_HZ);
  if (!u.send) return;
  appliedCmdHz = u.hz;
  stepper->setSpeedInHz(u.hz);
  stepper->applySpeedAcceleration();
}

// A sensor tripped: stop abruptly, then handle it once the queue drains.
static void stopAtLimit(AfterStop what) {
  shakeMove.end();
  stepper->forceStop();
  afterStop = what;
  stopStartMs = millis();
  state = S_STOPPING;
}

// The motor stopped on a sensor during a normal move: set the position to that
// sensor's known position if it is off by more than ERROR_REZERO_STEPS.
static void resyncToEdge(Dir d, int32_t pos) {
  int32_t expected = edgePos(d);
  int32_t err = pos - expected;
  Serial.printf("  %s sensor at %ld steps (expected %ld, error %ld)\n",
                endName(d), (long)pos, (long)expected, (long)err);
  if (absI(err) > ERROR_REZERO_STEPS) {
    stepper->setCurrentPosition(expected);
    Serial.printf("  error above %ld: position re-zeroed to %ld\n",
                  (long)ERROR_REZERO_STEPS, (long)expected);
  }
}

// Motor has really stopped on a sensor (position is valid now).
static void handleStopped() {
  int32_t pos = stepper->getCurrentPosition();
  AfterStop what = afterStop;
  afterStop = AS_NONE;
  switch (what) {
    case AS_FAR_FOUND:
      stepper->setCurrentPosition(0);
      Serial.printf("Far (%s) sensor found. Temporary origin set.\n", endName(AWAY_FROM_HOME));
      startMeasure();
      break;

    case AS_HOME_FOUND: {
      int32_t travel = -pos;    // moved towards home, so the position went negative
      Serial.printf("Home (%s) sensor found. Travel = %ld steps (%.2f rev of the bare motor, ~%.1f deg at the estimated ratio)\n",
                    endName(TOWARD_HOME), (long)travel, (float)travel / STEPS_PER_REV,
                    travel / STEPS_PER_DEGREE);
      if (travel < MIN_TRAVEL_STEPS) {
        fault("measured travel is below MIN_TRAVEL_STEPS: check sensors and wiring");
        return;
      }
      stepper->setCurrentPosition(0);   // 0 = the home sensor
      travelSteps = travel;
      calibrated = true;
      runDir = AWAY_FROM_HOME;
      Serial.printf("Working area: %ld to %ld steps (~%.1f deg). Moving to home.\n",
                    (long)homePos(), (long)farPos(), (farPos() - homePos()) / STEPS_PER_DEGREE);
      startGoto(homePos(), SEEK_SPEED_HZ, RAMP_TIME_MIN_MS, P_BACKOFF);
      break;
    }

    case AS_TRIP:
      Serial.printf("UNEXPECTED: the %s sensor tripped during a move %s. Stopped.\n",
                    endName(moveDir), dirText(moveDir));
      resyncToEdge(moveDir, pos);
      purpose = P_NONE;
      runDir = opposite(moveDir);
      notice = "A sensor tripped inside the working area (lost steps, or a sensor was moved). Position re-synced. Press RESET if you moved a sensor.";
      state = S_HALTED;
      break;

    default:
      fault("internal error: stopped with nothing to do");
      break;
  }
}

// A normal move reached its target.
static void arrived() {
  shakeMove.end();
  MovePurpose p = purpose;
  purpose = P_NONE;
  Serial.printf("Arrived at %ld steps.\n", (long)stepper->getCurrentPosition());
  switch (p) {
    case P_BACKOFF:
      Serial.println("Calibration complete. At home. Motor holding. START travels away from home, HOME returns here.");
      state = S_READY;
      break;
    case P_HOME:
      Serial.println("At home. Motor holding.");
      state = S_READY;
      break;
    case P_RUN:
      runDir = opposite(moveDir);   // flip the direction flag: the next START goes back
      Serial.printf("At the %s end. Motor holding. START travels %s.\n",
                    endName(moveDir), dirText(runDir));
      state = S_READY;
      break;
    default:
      fault("internal error: arrived with no purpose");
      break;
  }
}

// Checks for the moving states. Sensors have already been updated.
static void checkMotion() {
  Limit &ahead = limitFor(moveDir);
  Limit &behind = limitFor(opposite(moveDir));

  if (!behind.blocked) {
    otherCleared = true;
  } else if (otherCleared || absI(stepper->getCurrentPosition() - legStartPos) > LEAVE_MAX_STEPS) {
    fault("wrong limit: check direction or sensor wiring");
    return;
  }

  if (ahead.blocked) {
    switch (state) {
      case S_CAL_FAR:     stopAtLimit(AS_FAR_FOUND);  break;
      case S_CAL_MEASURE: stopAtLimit(AS_HOME_FOUND); break;
      case S_MOVING:      stopAtLimit(AS_TRIP);       break;
      default:            break;
    }
    return;
  }

  if (moveFinished()) {
    switch (state) {
      case S_MOVING:
        arrived();
        break;
      case S_CAL_FAR:
        fault("far sensor not reached within MAX_SEEK_STEPS");
        break;
      case S_CAL_MEASURE:
        fault("home sensor not reached within MAX_SEEK_STEPS");
        break;
      default:
        break;
    }
  }
}

// ---- User commands (requests come from the web task or the serial monitor) ----

// STOP while moving: decelerate on the ramp, then hold.
static void beginHalt() {
  shakeMove.end();
  haltForced = false;
  haltStartMs = millis();
  stepper->stopMove();
  state = S_HALTING;
  Serial.println("STOP: decelerating");
}

// While decelerating after a STOP. A sensor tripping on the way stops the motor at once.
static void checkHalting() {
  if (!haltForced && limitFor(moveDir).blocked) {
    stepper->forceStop();
    haltForced = true;
    Serial.printf("%s sensor tripped while stopping: forced stop\n", endName(moveDir));
  }
  unsigned long haltTimeoutMs = (unsigned long)appliedRampMs + HALT_TIMEOUT_MARGIN_MS;
  if (haltTimeoutMs < HALT_TIMEOUT_MS) haltTimeoutMs = HALT_TIMEOUT_MS;

  // Same grace time as moveFinished(): isRunning() can lag just after a move starts.
  if (!stepper->isRunning() && millis() - haltStartMs > 30) {
    // A forced stop during a normal move means the position may be off.
    if (haltForced && calibrated && purpose != P_NONE) {
      resyncToEdge(moveDir, stepper->getCurrentPosition());
      runDir = opposite(moveDir);   // the next START must lead away from the tripped sensor
      notice = "A sensor tripped inside the working area (lost steps, or a sensor was moved). Position re-synced. Press RESET if you moved a sensor.";
    }
    purpose = P_NONE;
    state = S_HALTED;
    Serial.printf("STOPPED at %ld steps. Motor still enabled (holding). Waiting for a command.\n",
                  (long)stepper->getCurrentPosition());

    AfterHalt next = afterHalt;
    afterHalt = AH_NONE;
    if (next == AH_CALIBRATE) {
      startCalibration();
    } else if (next == AH_HOME && calibrated) {
      startHome();
    } else if (next == AH_DISABLE) {
      disableNow();
    }
  } else if (millis() - haltStartMs > haltTimeoutMs) {
    fault("motor did not come to rest after STOP");
  }
}

static bool isMovingState() {
  return state == S_CAL_FAR || state == S_CAL_MEASURE || state == S_MOVING;
}

static bool isStationaryState() {
  return state == S_READY || state == S_HALTED;
}

static void doStop() {
  if (state == S_BOOT_WAIT) {
    state = S_IDLE;
    Serial.println("STOP: automatic calibration cancelled. Press RESET to calibrate.");
  } else if (isMovingState()) {
    afterHalt = AH_NONE;
    beginHalt();
  } else if (state == S_HALTING) {
    if (afterHalt != AH_DISABLE) afterHalt = AH_NONE;   // a second STOP cancels a queued HOME / RESET, never a queued DISABLE
  }
}

static void doReset() {
  if (state == S_BOOT_WAIT || state == S_IDLE || state == S_DISABLED || isStationaryState()) {
    startCalibration();
  } else if (isMovingState()) {
    afterHalt = AH_CALIBRATE;
    beginHalt();
  } else if (state == S_HALTING) {
    if (afterHalt != AH_DISABLE) afterHalt = AH_CALIBRATE;   // a queued DISABLE wins
  }
}

static void doHome() {
  if (!calibrated) {
    Serial.println("HOME ignored: boundaries not known yet. Use RESET.");
    return;
  }
  if (isStationaryState()) {
    startHome();
  } else if (state == S_MOVING && purpose == P_RUN) {
    afterHalt = AH_HOME;
    beginHalt();
  } else if (state == S_HALTING) {
    if (afterHalt != AH_DISABLE) afterHalt = AH_HOME;   // a queued DISABLE wins
  }
  // Anything else (already homing, calibrating): nothing to do.
}

static void doStart() {
  if (!calibrated) {
    Serial.println("START ignored: boundaries not known yet. Use RESET.");
    return;
  }
  if (isStationaryState()) {
    notice = "";
    startRunLeg(runDir);   // one leg in the current direction, then wait at the end
  }
  // Any other state (including a run already under way): START means nothing and
  // is dropped.
}

// STOP & DISABLE: decelerate on the normal ramp (so the boom is not jerked), then switch
// the driver off so the boom can be moved by hand. The boundaries are forgotten (the
// boom may be moved), and only RESET is accepted afterwards. If the boom is already at
// rest, or a sensor trip has already stopped it, the motor is disabled at once. Pressing
// the button again while it is still decelerating disables at once.
static void doDisable() {
  if (state == S_DRIVER_FAIL || state == S_FAULT || state == S_STOPPED || state == S_DISABLED) return;
  if (isMovingState()) {
    afterHalt = AH_DISABLE;
    beginHalt();
    Serial.println("STOP & DISABLE: decelerating, then the motor will be disabled.");
  } else if (state == S_HALTING && afterHalt != AH_DISABLE) {
    afterHalt = AH_DISABLE;   // already decelerating from a STOP / HOME / RESET: disable at rest
    Serial.println("STOP & DISABLE: the motor will be disabled once it is at rest.");
  } else {
    disableNow();   // at rest, waiting, trip already stopped, or a second press while decelerating
  }
}

static void processRequests() {
  // STOP & DISABLE acts at once, in any state (even while a sensor trip is being handled).
  if (disableRequested.exchange(false)) doDisable();
  // Refuse all motion/calibration commands while an OTA update is in progress.
  if (otaActive.load()) {
    stopRequested.store(false);
    homeRequested.store(false);
    startRequested.store(false);
    resetRequested.store(false);
    return;
  }
  // Disabled: only RESET is accepted. Everything else is dropped.
  if (state == S_DISABLED) {
    stopRequested.store(false);
    homeRequested.store(false);
    startRequested.store(false);
    if (resetRequested.exchange(false)) doReset();
    return;
  }
  // While a sensor trip is being handled, requests stay pending until it is done.
  if (state == S_STOPPING) return;
  // STOP is handled first, so it always wins over anything that arrived with it.
  if (stopRequested.exchange(false))  doStop();
  if (resetRequested.exchange(false)) doReset();
  if (homeRequested.exchange(false))  doHome();
  if (startRequested.exchange(false)) doStart();
}

// ---- Web ----

const char PAGE[] PROGMEM = R"rawliteral(
<!DOCTYPE html><html><head>
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>Boom (12)</title>
<style>
  body { font-family: sans-serif; text-align: center; margin: 1.5em; }
  button { border: 0; border-radius: 0.3em; color: #fff; background: #888; }
  button:disabled { background: #bbb; }
  #go { font-size: 3em; width: 100%; max-width: 480px; padding: 1em 0.5em; }
  #go.start { background: #2a8a2a; }
  #go.stop  { background: #c62828; }
  #row { margin: 1em auto; max-width: 480px; display: flex; gap: 1em; }
  #row button { flex: 1; font-size: 1.6em; padding: 0.8em 0.2em; }
  #home { background: #1565c0; }
  #reset { background: #ef6c00; }
  #disable { display: block; width: 100%; max-width: 480px; margin: 0.5em auto 0; font-size: 1.6em; padding: 0.8em 0.2em; background: #212121; }
  .sliderbox { margin: 1.5em auto; max-width: 480px; }
  .sliderbox input { width: 100%; height: 3em; }
  #speedval, #rampval { font-size: 2em; }
  #shakebox { margin: 1.5em auto; max-width: 480px; }
  #shakerow { display: flex; gap: 0.5em; margin-top: 0.5em; }
  #shakerow button { flex: 1 1 0; min-height: 48px; font-size: 1.2em; padding: 0.8em 0.1em; touch-action: manipulation; }
  #shakerow button.on { background: #00796b; outline: 4px solid #004d40; font-weight: bold; }
  #shakerow button.on:disabled { background: #6a9a94; outline-color: #9bb5b1; }
  #msg { font-size: 1.3em; margin: 1em 0; min-height: 2.6em; }
  #notice { color: #b71c1c; margin: 0.5em 0; }
  #info { color: #555; line-height: 1.5; }
  #ver { color: #777; font-size: 0.8em; line-height: 1.5; margin-top: 2em; white-space: pre-line; }
</style></head><body>
<h1>Boom (12)</h1>
<div id="msg">Connecting...</div>
<button id="go" disabled>...</button>
<div id="row">
  <button id="home" disabled>HOME</button>
  <button id="reset" disabled>RESET</button>
</div>
<button id="disable" disabled>STOP &amp; DISABLE MOTOR</button>
<div class="sliderbox" id="speedbox">
  <div>Speed: <span id="speedval">-</span> steps/s <span id="degs"></span></div>
  <input id="speed" type="range" min="0" max="1" step="1" value="0">
</div>
<div class="sliderbox" id="rampbox">
  <div>Ramp: <span id="rampval">-</span> s</div>
  <input id="ramp" type="range" min="400" max="2000" step="100" value="400">
</div>
<div id="shakebox">
  <div>Handheld feel <small>(peak speed variation)</small></div>
  <div id="shakerow"></div>
</div>
<div id="notice"></div>
<div id="info"></div>
<div id="ver"></div>
<script>
var st = null, draggingSpeed = false, draggingRamp = false;
var shakeRow = document.getElementById('shakerow'), shakeBtns = [], shakeKey = '';
var pendingLevel = null, pendingUntil = 0, pressId = 0;   // a pressed preset, shown at once until the board confirms it
var go = document.getElementById('go'), msg = document.getElementById('msg');
var homeBtn = document.getElementById('home'), resetBtn = document.getElementById('reset');
var speed = document.getElementById('speed'), sv = document.getElementById('speedval');
var ramp = document.getElementById('ramp'), rv = document.getElementById('rampval');
var degs = document.getElementById('degs');
var disableBtn = document.getElementById('disable');
var RUNNING = ['BOOT_WAIT', 'CAL_FAR', 'CAL_MEASURE', 'MOVING', 'STOPPING'];
var CAN_HOME = ['READY', 'HALTED', 'MOVING'];
var DEAD = ['FAULT', 'STOPPED', 'DRIVER_FAIL'];
var TEXT = {
  IDLE: 'Boundaries not known. Press RESET to seek both sensors.',
  HALTING: 'Stopping...',
  READY: 'At rest, holding.',
  HALTED: 'Stopped (motor holding).',
  STOPPING: 'A sensor tripped, stopping...',
  STOPPED: 'Hard-stopped from serial. Reset the board.',
  FAULT: 'FAULT. Motor disabled. Reset the board.',
  DRIVER_FAIL: 'Driver check failed. Motor never enabled. Fix and reset the board.',
  DISABLED: 'Motor DISABLED. The boom can be moved by hand. Only RESET is accepted: it seeks both sensors again.'
};
function deg(steps, s) { return (steps / s.spd).toFixed(1); }
// Time for the reference sweep (s.sweep degrees) at hz and rampS, ramps included.
function secs(hz, rampS, s) {
  var d = s.sweep * s.spd;
  var t = d >= hz * rampS ? d / hz + rampS : 2 * Math.sqrt(d * rampS / hz);
  return t.toFixed(1);
}
function updateSweepLabel(s) {
  degs.textContent = '(' + s.sweep + ' deg in ' + secs(Number(speed.value), Number(ramp.value) / 1000, s) + ' s)';
}
// Handheld feel buttons. The names and peak percentages come from the board (config.h).
function shakeLabel(name, peak) { return Number(peak) === 0 ? name : name + ' ' + peak + '\u00a0%'; }
function buildShake(s) {
  var key = JSON.stringify([s.shakeNames, s.shakePct]);
  if (key === shakeKey) return;
  shakeKey = key;
  shakeRow.textContent = '';
  shakeBtns = [];
  s.shakeNames.forEach(function (n, i) {
    var b = document.createElement('button');
    b.textContent = shakeLabel(n, s.shakePct[i]);
    b.onclick = function () { pressShake(i); };
    shakeRow.appendChild(b);
    shakeBtns.push(b);
  });
}
// Which preset to highlight. A pressed preset stays highlighted until a status poll shows the
// board has it (or 3 s pass), so a poll that was already in flight when the button was pressed
// cannot flip the highlight back. A reply to the press itself is authoritative: if it shows
// another preset, the board refused the press (for example it is disabled).
function shownLevel(s, fromPoll) {
  if (pendingLevel !== null) {
    if (Date.now() > pendingUntil) pendingLevel = null;
    else if (s.shake === pendingLevel) { if (fromPoll) pendingLevel = null; }
    else if (!fromPoll) pendingLevel = null;
  }
  return pendingLevel !== null ? pendingLevel : s.shake;
}
function paintShake(level, s) {
  for (var i = 0; i < shakeBtns.length; i++) {
    shakeBtns[i].className = i === level ? 'on' : '';
    shakeBtns[i].setAttribute('aria-pressed', i === level ? 'true' : 'false');
    shakeBtns[i].disabled = s.state === 'DISABLED';
  }
}
function pressShake(i) {
  if (!st || st.state === 'DISABLED') return;
  var id = ++pressId;   // only the reply to the latest press counts
  pendingLevel = i; pendingUntil = Date.now() + 3000;
  paintShake(i, st);
  fetch('/shake?level=' + i).then(function (r) { return r.json(); })
    .then(function (s) { if (id === pressId) render(s, false); })
    .catch(function () { if (id === pressId) { pendingLevel = null; poll(); } });
}
function text(s) {
  if (s.state === 'BOOT_WAIT') return 'Calibrating by itself in ' + s.count + ' s. STOP cancels.';
  if (s.state === 'CAL_FAR') return 'Calibrating: seeking the far (' + s.far + ') sensor...';
  if (s.state === 'CAL_MEASURE') return 'Calibrating: measuring to the home (' + s.home + ') sensor...';
  if (s.state === 'MOVING') {
    if (s.purpose === 'run') return 'Travelling to the ' + s.next + ' end';
    if (s.purpose === 'home') return 'Going home';
    return 'Moving to home';
  }
  var t = TEXT[s.state] || s.state;
  if (s.cal && (s.state === 'READY' || s.state === 'HALTED')) t += ' START travels to the ' + s.next + ' end. HOME returns home.';
  if (s.state === 'FAULT' && s.fault) t += ' ' + s.fault;
  return t;
}
function render(s, fromPoll) {
  st = s;
  var running = RUNNING.indexOf(s.state) >= 0;
  var dead = DEAD.indexOf(s.state) >= 0;
  var at = s.state === 'READY' || s.state === 'HALTED';
  go.className = '';
  go.disabled = false;
  if (running) { go.textContent = 'STOP'; go.className = 'stop'; }
  else if (at && s.cal) { go.textContent = 'START'; go.className = 'start'; }
  else { go.textContent = s.state === 'HALTING' ? 'STOPPING...' : 'START'; go.disabled = true; }
  homeBtn.disabled = !(s.cal && CAN_HOME.indexOf(s.state) >= 0);
  resetBtn.disabled = dead;
  disableBtn.disabled = dead || s.state === 'DISABLED' || s.state === 'IDLE';
  speed.disabled = s.state === 'DISABLED';
  ramp.disabled = s.state === 'DISABLED';
  msg.textContent = text(s);
  speed.min = s.min; speed.max = s.max;
  if (!draggingSpeed) { speed.value = s.speed; sv.textContent = s.speed; }
  ramp.min = s.rampMin; ramp.max = s.rampMax; ramp.step = s.rampStep;
  if (!draggingRamp) { ramp.value = s.rampMs; rv.textContent = (s.rampMs / 1000).toFixed(1); }
  buildShake(s);
  paintShake(shownLevel(s, fromPoll), s);
  updateSweepLabel(s);
  document.getElementById('notice').textContent = s.notice;
  var info = 'Home: ' + s.home + ' end | up ' + s.up + ' s';
  if (s.cal) {
    info = 'Working area ' + s.span + ' steps (about ' + deg(s.span, s) + ' deg), sensor to sensor ' +
      s.travel + ' steps (about ' + deg(s.travel, s) + ' deg)<br>' +
      'Position from home: ' + s.pos + ' steps (about ' + deg(s.pos, s) + ' deg)<br>' + info;
  }
  document.getElementById('info').innerHTML = info +
    '<br><small>Degrees use an ESTIMATED steps-per-degree, not yet calibrated.</small>';
}
function poll() {
  fetch('/status').then(function (r) { return r.json(); }).then(function (s) { render(s, true); })
    .catch(function () {
      msg.textContent = 'No connection to the boom...';
      go.disabled = true; homeBtn.disabled = true; resetBtn.disabled = true; disableBtn.disabled = true;
    });
}
function cmd(url) {
  go.disabled = true; homeBtn.disabled = true; resetBtn.disabled = true; disableBtn.disabled = true;
  fetch(url).then(poll, poll);
}
go.onclick = function () {
  if (!st) return;
  cmd(RUNNING.indexOf(st.state) >= 0 ? '/stop' : '/start');
};
homeBtn.onclick = function () { cmd('/home'); };
disableBtn.onclick = function () { cmd('/disable'); };
resetBtn.onclick = function () {
  if (confirm('RESET: the boom will move slowly to both ends to find its boundaries again. Continue?')) cmd('/reset');
};
speed.addEventListener('pointerdown', function () { draggingSpeed = true; });
speed.addEventListener('input', function () {
  draggingSpeed = true; sv.textContent = speed.value;
  if (st) updateSweepLabel(st);
});
speed.addEventListener('change', function () {
  fetch('/speed?hz=' + speed.value).then(function () { draggingSpeed = false; poll(); },
                                         function () { draggingSpeed = false; });
});
ramp.addEventListener('pointerdown', function () { draggingRamp = true; });
ramp.addEventListener('input', function () {
  draggingRamp = true; rv.textContent = (Number(ramp.value) / 1000).toFixed(1);
  if (st) updateSweepLabel(st);
});
ramp.addEventListener('change', function () {
  fetch('/ramp?ms=' + ramp.value).then(function () { draggingRamp = false; poll(); },
                                       function () { draggingRamp = false; });
});
function loadVersions() {
  fetch('/version').then(function (r) { return r.text(); })
    .then(function (t) { document.getElementById('ver').textContent = t; })
    .catch(function () { setTimeout(loadVersions, 3000); });
}
loadVersions();
setInterval(poll, 500);
poll();
</script></body></html>
)rawliteral";

static void sendStatus() {
  int32_t pos = stepper->getCurrentPosition();
  bool cal = calibrated;
  uint32_t rmp = rampTimeMs.load();
  long countdown = 0;
  if (state == S_BOOT_WAIT) {
    unsigned long elapsed = millis() - bootWaitStartMs;
    countdown = elapsed >= BOOT_CALIBRATE_DELAY_MS ? 0 : (long)((BOOT_CALIBRATE_DELAY_MS - elapsed) / 1000 + 1);
  }
  // The preset names and peak percentages, from the table in config.h (names are checked
  // at compile time to be printable ASCII without quote or backslash, so they are JSON-safe).
  char shakeNames[SHAKE_PRESET_COUNT * 20 + 4];
  char shakePcts[SHAKE_PRESET_COUNT * 10 + 4];
  size_t nn = 0, np = 0;
  for (int i = 0; i < SHAKE_PRESET_COUNT; i++) {
    nn += snprintf(shakeNames + nn, sizeof(shakeNames) - nn, "%s\"%s\"", i ? "," : "", SHAKE_PRESET_NAMES[i]);
    np += snprintf(shakePcts + np, sizeof(shakePcts) - np, "%s%.1f", i ? "," : "", (double)(SHAKE_PRESET_DEPTH[i] * 100.0f));
  }
  char buf[1400];
  int len = snprintf(buf, sizeof(buf),
           "{\"state\":\"%s\",\"purpose\":\"%s\",\"cal\":%d,\"pos\":%ld,\"travel\":%ld,\"span\":%ld,"
           "\"speed\":%lu,\"min\":%lu,\"max\":%lu,\"spd\":%.2f,\"sweep\":%.0f,"
           "\"ramp\":%.2f,\"rampMs\":%lu,\"rampMin\":%lu,\"rampMax\":%lu,\"rampStep\":%lu,"
           "\"shake\":%lu,\"shakeNames\":[%s],\"shakePct\":[%s],"
           "\"home\":\"%s\",\"far\":\"%s\",\"next\":\"%s\","
           "\"count\":%ld,\"up\":%lu,\"fault\":\"%s\",\"notice\":\"%s\"}",
           STATE_NAMES[state], PURPOSE_NAMES[purpose], cal ? 1 : 0,
           (long)(pos - homePos()), (long)travelSteps, cal ? (long)(farPos() - homePos()) : 0L,
           (unsigned long)legSpeedHz.load(), (unsigned long)LEG_SPEED_MIN_HZ,
           (unsigned long)LEG_SPEED_MAX_HZ, (double)STEPS_PER_DEGREE,
           (double)SWEEP_DEG, (double)(rmp / 1000.0), (unsigned long)rmp,
           (unsigned long)RAMP_TIME_MIN_MS, (unsigned long)RAMP_TIME_MAX_MS, (unsigned long)RAMP_STEP_MS,
           (unsigned long)shakeLevelNow(), shakeNames, shakePcts,
           endName(TOWARD_HOME), endName(AWAY_FROM_HOME), endName(runDir),
           countdown, millis() / 1000, (const char *)faultReason, (const char *)notice);
  server.sendHeader("Cache-Control", "no-store");
  if (len < 0 || (size_t)len >= sizeof(buf)) {   // would be cut off, which is not valid JSON
    server.send(500, "text/plain", "status too long");
    return;
  }
  server.send(200, "application/json", buf);
}

static void handleRoot()  { server.send_P(200, "text/html", PAGE); }

// Versions shown at the bottom of the page (fetched once from /version).
// The ESP32 core and TMCStepper versions come from the libraries' own macros.
// ElegantOTA and FastAccelStepper define no version macro: these two strings are
// typed by hand, so update them when the installed library changes.
constexpr char SKETCH_NUMBER[]          = "12";
constexpr char ELEGANTOTA_VERSION_STR[] = "4.0.0";
constexpr char FASTACCEL_VERSION_STR[]  = "2.0.1";

static void handleVersion() {
  char buf[512];
  snprintf(buf, sizeof(buf),
           "Sketch %s, built %s %s\n"
           "esp32 core %s, ESP-IDF %s, %s rev %d\n"
           "ElegantOTA %s, TMCStepper %d.%d.%d, FastAccelStepper %s",
           SKETCH_NUMBER, __DATE__, __TIME__,
           ESP_ARDUINO_VERSION_STR, ESP.getSdkVersion(), ESP.getChipModel(), (int)ESP.getChipRevision(),
           ELEGANTOTA_VERSION_STR,
           (TMCSTEPPER_VERSION >> 16) & 0xFF, (TMCSTEPPER_VERSION >> 8) & 0xFF, TMCSTEPPER_VERSION & 0xFF,
           FASTACCEL_VERSION_STR);
  server.sendHeader("Cache-Control", "no-store");
  server.send(200, "text/plain", buf);
}
static void handleStart() { startRequested.store(true); sendStatus(); }
static void handleStop()  { stopRequested.store(true);  sendStatus(); }
static void handleHome()  { homeRequested.store(true);  sendStatus(); }
static void handleReset() { resetRequested.store(true); sendStatus(); }
static void handleDisable() { disableRequested.store(true); sendStatus(); }
static void handleSpeed() {
  if (!server.hasArg("hz")) {
    server.send(400, "text/plain", "missing hz");
    return;
  }
  if (state == S_DISABLED) {   // disabled: only RESET is accepted
    sendStatus();
    return;
  }
  long hz = server.arg("hz").toInt();
  if (hz < (long)LEG_SPEED_MIN_HZ) hz = LEG_SPEED_MIN_HZ;
  if (hz > (long)LEG_SPEED_MAX_HZ) hz = LEG_SPEED_MAX_HZ;
  legSpeedHz.store((uint32_t)hz);
  sendStatus();
}
static void handleRamp() {
  if (!server.hasArg("ms")) {
    server.send(400, "text/plain", "missing ms");
    return;
  }
  if (state == S_DISABLED) {   // disabled: only RESET is accepted
    sendStatus();
    return;
  }
  long ms = server.arg("ms").toInt();
  if (ms < (long)RAMP_TIME_MIN_MS) ms = RAMP_TIME_MIN_MS;
  if (ms > (long)RAMP_TIME_MAX_MS) ms = RAMP_TIME_MAX_MS;
  rampTimeMs.store((uint32_t)ms);
  sendStatus();
}
static void handleShake() {
  if (!server.hasArg("level")) {
    server.send(400, "text/plain", "missing level");
    return;
  }
  if (state == S_DISABLED) {   // disabled: only RESET is accepted
    sendStatus();
    return;
  }
  long level = server.arg("level").toInt();   // not a number gives 0 = Off, the safe end
  if (level < 0) level = 0;
  if (level > SHAKE_PRESET_COUNT - 1) level = SHAKE_PRESET_COUNT - 1;
  shakeLevel.store((uint32_t)level);
  sendStatus();
}

// ---- OTA ----

// (Defined here, not next to the constants at the top: the Arduino preprocessor
// inserts function prototypes before the first function, which must come after
// the enum types.)
static bool otaCredentialsValid() {
  if (OTA_AUTH_USER[0] == '\0' || OTA_AUTH_PASS[0] == '\0') return false;
  if (strcmp(OTA_AUTH_PASS, OTA_PLACEHOLDER_PASS) == 0) return false;
  return true;
}

// OTA is permitted only when the motor is stopped and disabled (not moving,
// not holding/enabled, and not counting down to auto-calibration).
static bool isMotorSafeForOta() {
  State s = state;
  bool safeState = (s == S_IDLE || s == S_DISABLED || s == S_STOPPED ||
                    s == S_FAULT || s == S_DRIVER_FAIL);
  if (!safeState) return false;
  if (stepper && stepper->isRunning()) return false;
  return true;
}

// Gatekeeper for /update and /ota/*. It claims EVERY such request (the WebServer
// picks one handler per request, before the request headers are read, so the
// credentials can only be checked inside handle()/upload()). Per request:
//   1. HTTP Basic Auth (OTA_AUTH_USER / OTA_AUTH_PASS), independent of
//      ElegantOTA's own auth: 401 + login prompt on failure.
//   2. Motor-safety check: 409 if the motor is moving, enabled or counting down.
//   3. Otherwise forward to the next handler in the chain that accepts the
//      request, i.e. ElegantOTA's own route (registered after this handler).
// Uploads are dropped (and the request then answered 401/409 by handle()) unless
// both checks pass.
class OtaGuardHandler : public RequestHandler {
  static bool isOtaUri(const String &uri) {
    return uri == "/update" || uri.startsWith("/ota/");
  }

public:
  bool canHandle(HTTPMethod method, const String &uri) override {
    (void)method;
    return isOtaUri(uri);
  }
  bool canHandle(WebServer &srv, HTTPMethod method, const String &uri) override {
    (void)srv;
    return canHandle(method, uri);
  }
  bool canUpload(const String &uri) override {
    return isOtaUri(uri);
  }
  bool canUpload(WebServer &srv, const String &uri) override {
    (void)srv;
    return canUpload(uri);
  }
  bool handle(WebServer &srv, HTTPMethod requestMethod, const String &requestUri) override {
    if (!srv.authenticate(OTA_AUTH_USER, OTA_AUTH_PASS)) {
      srv.requestAuthentication();
      return true;
    }
    if (!isMotorSafeForOta()) {
      srv.send(409, "text/plain",
               "OTA refused: motor is moving or enabled (state: " +
               String(STATE_NAMES[state]) +
               "). Press STOP & DISABLE MOTOR on the main page first.");
      return true;
    }
    for (RequestHandler *h = next(); h; h = h->next()) {
      if (h->canHandle(srv, requestMethod, requestUri)) {
        return h->process(srv, requestMethod, requestUri);
      }
    }
    return false;  // no such OTA route: the server answers 404
  }
  void upload(WebServer &srv, const String &requestUri, HTTPUpload &up) override {
    // Unauthenticated or unsafe: discard the data; handle() sends the 401/409.
    if (!srv.authenticate(OTA_AUTH_USER, OTA_AUTH_PASS)) return;
    if (!isMotorSafeForOta()) return;
    for (RequestHandler *h = next(); h; h = h->next()) {
      if (h->canUpload(srv, requestUri)) {
        h->upload(srv, requestUri, up);
        return;
      }
    }
  }
};
static OtaGuardHandler otaGuardHandler;

static void onOtaStart() {
  if (!isMotorSafeForOta()) {
    Serial.println("OTA refused in onStart: motor is moving or enabled.");
    Update.abort();
    otaActive.store(false);
    return;
  }
  otaActive.store(true);
  if (stepper) stepper->disableOutputs();
  digitalWrite(PIN_EN, HIGH);
  Serial.println("OTA update started (motor disabled).");
}

static void onOtaEnd(bool success) {
  otaActive.store(false);
  if (success) {
    Serial.println("OTA update finished successfully. Rebooting...");
  } else {
    Serial.println("OTA update failed or aborted.");
  }
}

// The web server lives in its own task so that serving a page never delays the
// limit sensor checks in loop(). It is the only code that touches `server` and
// `ElegantOTA`.
static void webTask(void *) {
  for (;;) {
    server.handleClient();
    if (otaEnabled) ElegantOTA.loop();
    vTaskDelay(1);
  }
}

// Join the home network and wait for a DHCP lease. Returns true on success.
static bool startStation() {
  WiFi.mode(WIFI_STA);
  WiFi.setHostname(HOSTNAME);
  WiFi.setAutoReconnect(true);
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);

  Serial.printf("Connecting to '%s'", WIFI_SSID);
  unsigned long start = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - start < WIFI_CONNECT_TIMEOUT_MS) {
    delay(500);
    Serial.print('.');
  }
  Serial.println();

  if (WiFi.status() != WL_CONNECTED) {
    Serial.printf("Could not join '%s' (status %d).\n", WIFI_SSID, (int)WiFi.status());
    return false;
  }
  Serial.print("Connected. DHCP address: http://");
  Serial.println(WiFi.localIP());
  Serial.printf("Signal: %d dBm\n", WiFi.RSSI());
  return true;
}

static void startAccessPoint() {
  WiFi.disconnect(true);
  WiFi.mode(WIFI_AP);
  WiFi.softAP(AP_SSID, AP_PASSWORD);
  Serial.printf("Fallback AP started. Join '%s' and browse to http://", AP_SSID);
  Serial.println(WiFi.softAPIP());   // normally 192.168.4.1
}

// ---- Serial ----

static void handleChar(char c) {
  switch (c) {
    case 'g': startRequested.store(true); break;
    case 's': stopRequested.store(true); break;
    case 'h': homeRequested.store(true); break;
    case 'r': resetRequested.store(true); break;
    case 'd': hardDisable(); break;
    case '?': printStatus(); break;
    case '\r':
    case '\n':
    case ' ':
      break;
    default:
      Serial.printf("Unknown command '%c'\n", c);
      printHelp();
      break;
  }
}

// ---- Arduino entry points ----

void setup() {
  // Keep the driver disabled from the very first moment.
  pinMode(PIN_EN, OUTPUT);
  digitalWrite(PIN_EN, HIGH);
  pinMode(PIN_STEP, OUTPUT);
  digitalWrite(PIN_STEP, LOW);
  pinMode(PIN_DIR, OUTPUT);
  digitalWrite(PIN_DIR, LOW);

  // Input-only pins: no internal pull-up exists, the sensor boards drive them.
  pinMode(PIN_LIMIT_CW, INPUT);
  pinMode(PIN_LIMIT_CCW, INPUT);

  Serial.begin(115200);
  delay(500);
  Serial.println();
  Serial.println("=== 12 boom presets (self-calibrating web boom + ramp slider + handheld feel presets) ===");

  bool driverOk = configureDriver();

  engine.init();
  stepper = engine.stepperConnectToPin(PIN_STEP);
  if (!stepper) {
    Serial.println("ERROR: could not attach stepper to STEP pin. Halting.");
    while (true) delay(1000);
  }
  // Position counts UP when moving away from home (see COUNT_UP_IS_DIR_HIGH).
  stepper->setDirectionPin(PIN_DIR, COUNT_UP_IS_DIR_HIGH);
  stepper->setEnablePin(PIN_EN);      // active low by default
  stepper->setAutoEnable(false);      // we enable/disable explicitly
  stepper->disableOutputs();
  stepper->setCurrentPosition(0);

  Serial.printf("Motor %u mA, %u microsteps, %ld steps/rev, ~%.1f steps/degree (ESTIMATE, display only)\n",
                MOTOR_RMS_CURRENT_MA, MICROSTEPS, (long)STEPS_PER_REV, STEPS_PER_DEGREE);
  Serial.printf("Clockwise = DIR %s (CW_IS_DIR_HIGH). Home end: %s (%s sensor, GPIO %d), far end: %s (GPIO %d)\n",
                CW_IS_DIR_HIGH ? "HIGH" : "LOW", HOME_AT_CW_END ? "CW" : "CCW",
                homeLimit.name, homeLimit.pin, farLimit.name, farLimit.pin);
  Serial.printf("Seek %lu Hz, run speed %lu Hz (slider %lu to %lu Hz = %.1f s to %.1f s for %.0f deg), ramp %.2f s (slider %.2f to %.2f s)\n",
                (unsigned long)SEEK_SPEED_HZ, (unsigned long)LEG_SPEED_DEFAULT_HZ,
                (unsigned long)LEG_SPEED_MIN_HZ, (unsigned long)LEG_SPEED_MAX_HZ,
                SWEEP_TIME_SLOWEST_S, SWEEP_TIME_FASTEST_S, SWEEP_DEG,
                RAMP_TIME_DEFAULT_S, RAMP_TIME_MIN_S, RAMP_TIME_MAX_S);
  Serial.printf("Handheld feel: default %s, update every %lu ms, presets (peak +/- %% of the base speed):",
                SHAKE_PRESET_NAMES[SHAKE_PRESET_DEFAULT], (unsigned long)SHAKE_UPDATE_MS);
  for (int i = 0; i < SHAKE_PRESET_COUNT; i++) {
    Serial.printf(" %s %.0f", SHAKE_PRESET_NAMES[i], SHAKE_PRESET_DEPTH[i] * 100.0f);
  }
  Serial.println();
  Serial.printf("End margin %ld steps, seek cap %ld steps, min travel %ld, rezero above %ld\n",
                (long)END_MARGIN_STEPS, (long)MAX_SEEK_STEPS,
                (long)MIN_TRAVEL_STEPS, (long)ERROR_REZERO_STEPS);
  Serial.println("Sensors (raw state at boot):");
  printSensorLine(homeLimit, "home");
  printSensorLine(farLimit, "far");
  printHelp();

  if (!driverOk) {
    state = S_DRIVER_FAIL;
    Serial.println();
    Serial.println("Driver read-back FAILED: the motor will NOT be enabled. Fix the driver and reset.");
  }

  // WiFi last, so the motor hardware is already safe while it connects.
  Serial.println();
  if (!startStation()) {
    if (ENABLE_AP_FALLBACK) {
      startAccessPoint();
    } else {
      Serial.println("No network and AP fallback disabled. The web page is unreachable.");
    }
  }
  if (MDNS.begin(HOSTNAME)) {
    Serial.printf("Also try http://%s.local\n", HOSTNAME);
  }

  server.on("/", handleRoot);
  server.on("/status", sendStatus);
  server.on("/version", handleVersion);
  server.on("/start", handleStart);
  server.on("/stop", handleStop);
  server.on("/home", handleHome);
  server.on("/reset", handleReset);
  server.on("/disable", handleDisable);
  server.on("/speed", handleSpeed);
  server.on("/ramp", handleRamp);
  server.on("/shake", handleShake);
  if (otaCredentialsValid()) {
    // The guard must be added BEFORE ElegantOTA.begin(): it forwards to the
    // handlers registered after it.
    server.addHandler(&otaGuardHandler);
    ElegantOTA.setAuth(OTA_AUTH_USER, OTA_AUTH_PASS);  // second layer; the guard does not rely on it
    ElegantOTA.begin(&server);
    ElegantOTA.onStart(onOtaStart);
    ElegantOTA.onEnd(onOtaEnd);
    otaEnabled = true;
    Serial.println("OTA enabled at /update (HTTP Basic Auth required).");
  } else {
    Serial.println("WARNING: OTA is DISABLED. OTA_USER / OTA_PASSWORD in secrets.h are");
    Serial.println("empty, or the password is still the secrets.example.h placeholder. Set real values and re-flash by USB.");
  }
  server.begin();
  xTaskCreatePinnedToCore(webTask, "web", 12288, nullptr, 1, nullptr, 0);

  if (state != S_DRIVER_FAIL) {
    Serial.println();
    if (AUTO_CALIBRATE_ON_BOOT) {
      bootWaitStartMs = millis();
      state = S_BOOT_WAIT;
      Serial.printf("The boom will START MOVING BY ITSELF in %lu s to seek both sensors. "
                    "Press STOP on the page (or send 's') to cancel.\n",
                    BOOT_CALIBRATE_DELAY_MS / 1000);
    } else {
      state = S_IDLE;
      Serial.println("Ready. Motor disabled. Press RESET on the web page (or send 'r') to seek the sensors.");
    }
  }
}

void loop() {
  while (Serial.available()) handleChar((char)Serial.read());

  updateLimit(cwLimit);
  updateLimit(ccwLimit);

  switch (state) {
    case S_DRIVER_FAIL:
    case S_STOPPED:
    case S_FAULT:
      return;
    default:
      break;
  }

  // Both beams blocked at once can only be a wiring/polarity problem.
  if (state != S_DISABLED && cwLimit.blocked && ccwLimit.blocked) {
    fault("wrong limit: check direction or sensor wiring (both sensors blocked at once)");
    return;
  }

  processRequests();

  switch (state) {
    case S_BOOT_WAIT:
      if (!otaActive.load() && millis() - bootWaitStartMs >= BOOT_CALIBRATE_DELAY_MS) startCalibration();
      break;

    case S_MOVING:
      applyMotionParams();
      shakeUpdate();
      checkMotion();
      break;

    case S_CAL_FAR:
    case S_CAL_MEASURE:
      checkMotion();
      break;

    case S_STOPPING:
      if (!stepper->isRunning()) {
        handleStopped();
      } else if (millis() - stopStartMs > 1000) {
        fault("motor did not stop after forceStop()");
      }
      break;

    case S_HALTING:
      checkHalting();
      break;

    default:   // S_IDLE, S_READY, S_HALTED: nothing moves
      break;
  }
}
