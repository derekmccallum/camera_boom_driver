// 15_boom_tuning
// THE TUNING BUILD: sketch 14 (below) with nine of its fixed PERFORMANCE limits turned into live settings,
// so the user can run the boom at what the hardware can do and tune down. Every SAFETY mechanism is sketch
// 14's: the limit sensors and their trips, the working-range clamps, latched faults, DIAG fault handling,
// STOP and STOP & DISABLE, the OTA motor guard and the refusals while the other axis moves.
//   - Settings (tune.h has the table; ranges TUNE_* in config.h, defaults = sketch 14's constants): carriage
//     max speed, carriage manual-move acceleration, profile follower acceleration, carriage and arc motor
//     currents, arc fastest 180 degree sweep (the arc speed slider's top end), profile tracking gain, profile
//     feasibility check (Refuse / Warn / Off, default Warn) and profile margin. Page section "Tuning",
//     /tune?key=K&value=V (HTTP 400 when out of range or not a number), serial 't' prints them.
//   - Speed and acceleration settings are read when a move STARTS (the follower's when a profile run starts),
//     never mid-move. The motor currents are written over UART, then read back, only while both motors are
//     at rest. Settings changes are refused while an OTA update runs.
//   - Persistence: "Save settings" (/tune/save) writes them to NVS and "Restore defaults" (/tune/restore)
//     clears NVS, both ONLY while both motors are at rest (a flash write stalls both cores). Loaded and
//     clamped at boot (layout version key). "Settings for config.h" (/tune/config, serial 't').
//   - Readouts: per carriage move and profile run, the peak speed and acceleration commanded (and the
//     tracking error); "Check carriage steps" (/c/check, serial 'k'): a slow seek to the IN sensor that
//     reports the position difference (lost steps); each driver's temperature and fault flags, read over
//     UART at most once per second per driver and only while both motors are at rest.
//   - The profile follower has a brake ceiling (profile.h), so with Warn / Off an over-limit profile only
//     makes the arm lag: it can still always stop inside Inner..Outer.
// STATUS: UNTESTED on hardware.
//
// Sketch 14's description, still true except where the block above says otherwise:
// 14_boom_radius_profile
// Sketch 13 (below, unchanged in behaviour) PLUS a "Radius profile": during a boom RUN move (START)
// the carriage moves AT THE SAME TIME, following a smooth curve of the boom's progress p (0..1 =
// fraction of the RUN move's distance done, from the boom's actual step position). Section "Radius
// profile" below; the maths is in profile.h (host-tested by tools/profile_sim).
//   - Page block "Radius profile" (under the carriage section): modes Off / In then back out / Start
//     out, go in / Start in, go out, and Outer / Inner sliders (mm from the IN sensor). Not persisted,
//     default Off. /profile?mode=N, /profile?outer=MM, /profile?inner=MM. Serial 'p' = next mode,
//     'q' = profile Off.
//   - START with a mode other than Off: refused unless the carriage is calibrated and at rest, and
//     unless the profile's peak carriage speed and acceleration fit the limits at this boom speed
//     (the message gives the largest span that would fit). Then the carriage first moves to the
//     start radius ("positioning arm"), and only then does the boom start.
//   - Following: every PROFILE_UPDATE_MS loop() reads the boom position, computes the carriage target
//     and sends moveTo() with a feed-forward speed (profile.h, followCommand). The acceleration is set
//     once when the follow begins and never changed during it. The largest tracking error is recorded.
//   - When the boom arrives, the carriage finishes at the end radius and parks (as in sketch 13).
//     STOP: both axes decelerate, the carriage parks where it stopped. A carriage fault or carriage
//     sensor trip during the profile stops only the carriage; the boom finishes its move without it.
//   - The profile is the only case where both axes move together; it ignores CONCURRENT_AXES_ALLOWED.
//     Manual carriage commands stay refused while the boom moves, as in sketch 13.
//   - With the profile Off, the sketch behaves as sketch 13. Needs both axes (PROFILE_ENABLED in
//     config.h): with either axis switched off the profile code is not compiled and the page hides it.
// STATUS: UNTESTED on hardware.
//
// Sketch 13's description, still true:
// Sketch 12 (arc axis: ramp slider, handheld feel presets, OTA, web UI) PLUS a second motor
// axis: a CARRIAGE (gantry) that slides along the boom arm on a GT2 belt. The drop arm and
// camera hang from the carriage, so moving it changes the camera's distance (radius) from
// the pole. The page gets a "Radius (carriage)" section: state, position, radius, a radius
// target slider with GO, IN / MID / OUT buttons and a carriage speed slider (mm/s).
//
// TOP RULE: with the carriage off, parked or switched off, the arc axis behaves exactly as in
// sketch 12. The carriage has its own driver, stepper, sensors and state machine (the section
// "Carriage axis" below). The arc code differs from sketch 12 only in: START / HOME refused while
// the carriage is busy (switching on, calibrating, moving or stopping), RESET refused while the
// carriage is busy, STOP / STOP & DISABLE / RESET / serial 'd' also sent to the carriage, the loop()
// split into arcLoop() + carriageLoop(), OTA also requiring the carriage to be stopped and disabled,
// the status JSON and '?' output extended, and setup() guarded by ENABLE_ARC_AXIS.
//
//   - Compile-time switches in config.h: ENABLE_ARC_AXIS and ENABLE_CARRIAGE_AXIS (both true) let you
//     bench-test one axis alone. With the arc off, GPIO 27 (arc EN) is driven HIGH first thing.
//   - The radius axis is OFF until asked for. At boot only the arc calibrates; the carriage motor
//     stays disabled (state IDLE) and its sensors are ignored (they may be unwired). "Calibrate
//     radius" (page, /c/calibrate, serial 'c') enables it, seeks OUT, measures the travel to IN and
//     moves 5 mm inside IN. After calibration and after EVERY carriage move it holds for
//     CARRIAGE_HOLD_AFTER_MOVE_MS and then disables the motor (PARKED: still calibrated, position
//     kept). A move from PARKED enables the driver and waits CARRIAGE_ENABLE_SETTLE_MS first.
//   - STOP stops BOTH axes (the carriage decelerates, then parks). STOP & DISABLE stops and disables
//     both (the carriage forgets its calibration). RESET recalibrates the arc only and switches the
//     carriage off (uncalibrated). HOME stays arc-only. A carriage fault stops and disables only the
//     carriage (Calibrate radius retries); an arc fault stops and disables both until the board is
//     reset. Web STOP needs WiFi: it is NOT an emergency stop.
//   - CONCURRENT_AXES_ALLOWED (config.h, false): while one axis moves, commands for the other are refused.
//     Carriage calibration is always sequential (refused while the arc is busy).
//   - DIAG fault inputs (section "DIAG fault inputs"): arc driver DIAG on GPIO 32, carriage driver DIAG
//     on GPIO 33, both wired with their 10k pull-downs (user, 2026-12-18; ARC_DIAG_WIRED and
//     CARRIAGE_DIAG_WIRED are true in config.h). While a driver is enabled (after DIAG_ARM_MS), a DIAG
//     HIGH for DIAG_CONFIRM_US stops that axis at once: arc = an arc fault (both motors off until board
//     reset), carriage = a carriage-only fault. The driver's GSTAT / DRV_STATUS flags are then reported.
//     DIAG is NOT an e-stop. UNTESTED on hardware (the DIAG bench test has not been run).
//
// Everything below this block up to "Behaviour" is sketch 12's description, still true for the arc.
//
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
// restart), '?' = status. Carriage: 'c' = Calibrate radius, 'i' / 'm' / 'o' = IN / MID / OUT.
// Sketch 15: 'k' = Check carriage steps, 't' = tuning settings, readouts and the config.h lines.
//
// STATUS: UNTESTED on hardware. shake.h is host-tested by tools/shake_sim, carriage.h by tools/carriage_sim.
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
#include <Preferences.h>
#include "config.h"
#include "shake.h"
#include "carriage.h"
#include "diag.h"
#include "profile.h"
#include "tune.h"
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

// ---- Carriage axis types (the types must come before the first function: Arduino prototypes) ----
// The CState enum is in carriage.h (its state rules are host-tested there). Names in the same order.
static const char *CSTATE_NAMES[] = {
  "DRIVER_FAIL", "IDLE", "ENABLING", "CAL_OUT", "CAL_MEASURE", "MOVING",
  "STOPPING", "HALTING", "HOLDING", "PARKED", "STOPPED", "FAULT"
};
static_assert(sizeof(CSTATE_NAMES) / sizeof(CSTATE_NAMES[0]) == (size_t)C_FAULT + 1,
              "CSTATE_NAMES must list every CState in order");
// CP_PREPOS and CP_FOLLOW are the radius profile's (sketch 14): the move to the start radius before the
// boom starts, and following the boom.
// CP_CHECK and CP_CHECKBACK are sketch 15's "Check carriage steps": the slow seek to the IN sensor, and the
// slow move back to the usual position inside the IN end.
enum CPurpose { CP_NONE, CP_BACKOFF, CP_GOTO, CP_PREPOS, CP_FOLLOW, CP_CHECK, CP_CHECKBACK };
static const char *CPURPOSE_NAMES[] = { "none", "backoff", "goto", "prepos", "follow", "check", "checkback" };
// Radius profile phase (sketch 14). idle = no profile run under way.
enum PPhase { PP_IDLE, PP_POSITIONING, PP_FOLLOWING, PP_SETTLING };
static const char *PPHASE_NAMES[] = { "idle", "positioning", "following", "settling" };
enum CAfterStop { CAS_NONE, CAS_OUT_FOUND, CAS_IN_FOUND, CAS_TRIP, CAS_CHECK_FOUND };   // CAS_CHECK_FOUND: sketch 15
enum CDir { C_TOWARD_IN, C_TOWARD_OUT };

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
// Carriage sensors (used only when ENABLE_CARRIAGE_AXIS).
Limit inLimit  = { "IN",  PIN_LIMIT_IN,  CARRIAGE_IN_BLOCKED_IS_HIGH,  false, 0, 0 };
Limit outLimit = { "OUT", PIN_LIMIT_OUT, CARRIAGE_OUT_BLOCKED_IS_HIGH, false, 0, 0 };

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
// Sketch 15: the live tuning settings, in tune.h's stored units (set from NVS or the defaults in setup(),
// before the web task starts; written by the web task's /tune and by loop()'s Restore defaults).
std::atomic<int32_t> tuneVal[tune::KEY_COUNT];
static int32_t tv(tune::Key k) { return tuneVal[k].load(); }
// The arc speed slider's top end set for the current move (sketch 14: always LEG_SPEED_MAX_HZ). loop() only.
uint32_t appliedMaxHz = LEG_SPEED_MAX_HZ;
// Sketch 15: the motor currents last written to each driver (mA, -1 = never) and what the driver then
// reported (TMCStepper's rms_current(): IRUN as written, VSENSE read back from CHOPCONF), and whether the
// write reached the driver (its IFCNT write counter moved). Written by loop() only.
volatile int32_t arcCurrentWritten = -1, arcCurrentRead = -1;
volatile int32_t cCurrentWritten = -1, cCurrentRead = -1;
volatile bool arcCurrentAck = true, cCurrentAck = true;
// The arc driver is enabled (EN LOW), and when that last began (for DIAG_ARM_MS). Set only in
// startCalibration(), cleared in haltAndDisable() and onOtaStart().
volatile bool arcMotorEnabled = false;
volatile uint32_t arcEnabledAtMs = 0;

// Carriage state shared with the web task (written by one side, read by the other).
volatile CState cState = C_IDLE;
volatile CPurpose cPurpose = CP_NONE;
volatile bool cCalibrated = false;
volatile int32_t cTravelSteps = 0;       // measured IN sensor to OUT sensor
volatile bool cMotorEnabled = false;     // the carriage driver is enabled (EN2 LOW). Set only by cMotorOn()/cHaltAndDisable()
volatile uint32_t cEnabledAtMs = 0;      // when EN2 last went LOW (for DIAG_ARM_MS)
volatile int cDriverAddr = -1;           // UART address the carriage driver answered on (-1 = none)
const char *volatile cFaultReason = "";  // always points at a string literal
const char *volatile cNotice = "";       // ditto; shown on the page, no quotes in it
// Carriage requests. A move request is a target in 1/100 mm from the IN sensor, or one of the codes below.
constexpr int32_t C_REQ_NONE = INT32_MIN, C_REQ_IN = -1, C_REQ_MID = -2, C_REQ_OUT = -3;
std::atomic<int32_t> cMoveReq(C_REQ_NONE);
std::atomic<bool> cStopRequested(false);
std::atomic<bool> cResetRequested(false);
std::atomic<bool> cCalibrateRequested(false);
std::atomic<bool> cDisableRequested(false);
std::atomic<uint32_t> cSpeedMmps(CARRIAGE_SPEED_DEFAULT);   // read when a move STARTS, never mid-move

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

// Arc notices set when the carriage blocks a command (cleared by the carriage code once it no longer blocks).
static const char ARC_NOTICE_RESET_REFUSED[] = "RESET refused: the carriage is moving. Press STOP first.";
static const char ARC_NOTICE_HOME_REFUSED[]  = "HOME refused: the carriage is moving. Press STOP or wait.";
static const char ARC_NOTICE_START_REFUSED[] = "START refused: the carriage is moving. Press STOP or wait.";
// Sketch 14: the boom has finished a RUN with the radius profile but the arm is still moving its last few mm
// to the end radius (tracking lag). START waits for it whatever CONCURRENT_AXES_ALLOWED or the profile mode says.
static const char ARC_NOTICE_START_ARM_FINISHING[] =
    "START refused: the arm is still finishing the radius profile (moving to its end radius). Wait a moment, then press START again.";

// Carriage hooks used by the arc code below (defined in the carriage section).
static bool carriageMoving();       // the carriage is calibrating, moving, stopping or decelerating
static bool carriageBlocksArc();    // the arc must not start a RUN or HOME move now
// DIAG hook used by the carriage code (defined in the DIAG section, after the carriage section).
static bool cDiagAllowsCalibrate(); // false (and the refusal shown) while a carriage DIAG fault is still reported
#if PROFILE_ENABLED
// Radius profile hooks used by doStart() (defined in the radius profile section, after the DIAG section).
static bool profileWanted();        // a profile mode other than Off is chosen
static void profileRequestStart();  // START with the profile: checks, then positions the arm, then starts the boom
static bool profileArmFinishing();  // the boom has arrived and the carriage is still settling on the end radius
#endif

static Dir opposite(Dir d) { return d == TOWARD_HOME ? AWAY_FROM_HOME : TOWARD_HOME; }
static Limit &limitFor(Dir d) { return d == TOWARD_HOME ? homeLimit : farLimit; }
static int32_t absI(int32_t v) { return v < 0 ? -v : v; }

// The chosen handheld feel preset (always a valid index) and its peak depth.
static uint32_t shakeLevelNow() {
  uint32_t l = shakeLevel.load();
  return l < (uint32_t)SHAKE_PRESET_COUNT ? l : (uint32_t)SHAKE_PRESET_COUNT - 1;
}
static float shakeDepthNow() { return SHAKE_PRESET_DEPTH[shakeLevelNow()]; }

// Sketch 15: the arc speed slider's top end from the live "fastest 180 degree sweep" setting (tune.h), and
// never above what FastAccelStepper allows on this stepper. Sketch 14 used the constant LEG_SPEED_MAX_HZ.
static uint32_t arcMaxHzLive() {
  uint32_t hz = tune::legSpeedMaxHz(tv(tune::SWEEP_FASTEST));
  if (stepper) {
    uint32_t lib = stepper->getMaxSpeedInHz();
    if (lib > 0 && hz > lib) hz = lib;
  }
  return hz;
}
// The arc speed for the next move: the slider's value, but never above the live top end.
static uint32_t arcSpeedForMove() {
  uint32_t hz = legSpeedHz.load(), mx = arcMaxHzLive();
  return hz > mx ? mx : hz;
}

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
  Serial.println("  s  STOP: decelerate and hold, BOTH axes (same as the STOP button)");
  Serial.println("  h  HOME: go to the home position (arc axis only; same as the HOME button)");
  Serial.println("  r  RESET: seek the arc sensors again; the carriage is switched off, uncalibrated (same as the RESET button)");
  Serial.println("  d  hard stop and disable BOTH motors (reset the board to restart)");
  Serial.println("  c  Calibrate radius: switch the carriage on and seek both its sensors (same as the page button)");
  Serial.println("  i  carriage to the IN end   m  carriage to the middle   o  carriage to the OUT end");
#if PROFILE_ENABLED
  Serial.println("  p  radius profile: next mode (Off -> In then back out -> Start out, go in -> Start in, go out -> Off)");
  Serial.println("  q  radius profile: Off");
#endif
  Serial.println("  k  Check carriage steps: slow seek to the IN sensor, report the difference (lost steps), park (sketch 15)");
  Serial.println("  t  tuning: the live settings, the readouts and the 'Settings for config.h' lines (sketch 15)");
  Serial.println("  ?  state, position, sensors and driver diagnostics (and the tuning readouts)");
}

static void printArcStatus() {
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
  uint16_t mA = (uint16_t)tv(tune::ARC_CURRENT);   // sketch 15: the live setting (default MOTOR_RMS_CURRENT_MA)
  driver.rms_current(mA);
  driver.en_spreadCycle(false);    // StealthChop: quiet
  driver.pwm_autoscale(true);

  // Read back: microsteps must match exactly; current is quantised by the
  // driver (sketch 05 read back 397 mA for 400), so allow 10 %.
  int currentErr = absI((int32_t)driver.rms_current() - (int32_t)mA);
  bool ok = driver.microsteps() == MICROSTEPS &&
            currentErr <= (int)(mA / 10);
  arcCurrentWritten = mA;
  arcCurrentRead = driver.rms_current();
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
  arcMotorEnabled = false;         // DIAG is no longer watched (EN HIGH clears it)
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
  appliedMaxHz = arcMaxHzLive();   // sketch 15: the top end for this move (the handheld feel's cap), fixed until it ends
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
  uint32_t hz = arcSpeedForMove();   // sketch 15: capped at the live top end (was legSpeedHz.load())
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
  uint32_t hz = arcSpeedForMove();   // sketch 15: capped at the live top end (was legSpeedHz.load())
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
  if (!arcMotorEnabled) arcEnabledAtMs = millis();   // DIAG is ignored for DIAG_ARM_MS from here
  stepper->enableOutputs();
  arcMotorEnabled = true;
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
  if (wantHz > appliedMaxHz) wantHz = appliedMaxHz;   // sketch 15: never above the top end this move started with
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
                                     shakeDepthNow(), (float)appliedMaxHz);   // sketch 15: was LEG_SPEED_MAX_HZ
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
  if (carriageMoving()) {   // sequential calibration: never while the carriage moves
    notice = ARC_NOTICE_RESET_REFUSED;
    Serial.println("RESET refused: the carriage is moving. Press STOP first.");
    return;
  }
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
  if (carriageBlocksArc()) {
    notice = ARC_NOTICE_HOME_REFUSED;
    Serial.println("HOME refused: the carriage is moving.");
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
#if PROFILE_ENABLED
  if (profileArmFinishing()) {
    notice = ARC_NOTICE_START_ARM_FINISHING;
    Serial.println(ARC_NOTICE_START_ARM_FINISHING);
    return;
  }
#endif
  if (carriageBlocksArc()) {
    notice = ARC_NOTICE_START_REFUSED;
    Serial.println("START refused: the carriage is moving.");
    return;
  }
  if (isStationaryState()) {
    notice = "";
#if PROFILE_ENABLED
    if (profileWanted()) {   // sketch 14: never taken with the profile Off
      profileRequestStart(); // checks, positions the arm, then starts this same run leg
      return;
    }
#endif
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

// ======================= Carriage axis =======================
// The carriage (gantry) that slides along the boom arm, with its own driver (a second TMC2209 on
// Serial1), stepper, two sensors and its own state machine. Position 0 = the IN sensor (nearest
// the pole), counting up towards the OUT sensor. It reads the arc state (it refuses to start while
// the arc is busy, and stops with an arc fault) but never changes the arc state machine.
//
// The radius axis is OFF until asked for (it is used rarely):
//   boot             -> IDLE (motor disabled, uncalibrated, sensors ignored), or DRIVER_FAIL
//   Calibrate radius -> (DRIVER_FAIL: re-scan the driver first) ENABLING -> CAL_OUT -> CAL_MEASURE
//                       -> MOVING (to IN + margin) -> HOLDING -> PARKED
//   GO/IN/MID/OUT    -> from PARKED: ENABLING -> MOVING -> HOLDING -> PARKED
//                       from HOLDING (motor still on): MOVING -> HOLDING -> PARKED
//   STOP             -> HALTING -> HOLDING -> PARKED (during calibration: -> IDLE)
//   sensor trip      -> STOPPING -> re-sync to that sensor -> HOLDING -> PARKED
//   carriage fault   -> FAULT (carriage motor disabled; the arc keeps working). Calibrate radius retries
//   arc fault        -> FAULT (both motors disabled until board reset)
//   RESET            -> IDLE (and the arc recalibrates). STOP & DISABLE -> IDLE.
// The motor is disabled (EN2 HIGH) in IDLE, PARKED, FAULT, DRIVER_FAIL and STOPPED; the carriage
// sensors are evaluated only in CAL_OUT, CAL_MEASURE, MOVING, STOPPING and HALTING (carriage.h).
// Enable and disable are explicit (setAutoEnable(false)), so the state always says whether EN2 is LOW.

FastAccelStepper *stepper2 = nullptr;
// One driver object per possible UART address (0 to 3), all on Serial1. The address scan keeps the
// one that answers in driver2. (They are never deleted: the library class has no virtual destructor.)
TMC2209Stepper carriageDrivers[4] = {
  TMC2209Stepper(&Serial1, CARRIAGE_R_SENSE, 0), TMC2209Stepper(&Serial1, CARRIAGE_R_SENSE, 1),
  TMC2209Stepper(&Serial1, CARRIAGE_R_SENSE, 2), TMC2209Stepper(&Serial1, CARRIAGE_R_SENSE, 3)
};
TMC2209Stepper *driver2 = nullptr;

CAfterStop cAfterStop = CAS_NONE;
bool cAfterHaltDisable = false;      // a STOP & DISABLE is waiting for the deceleration to finish
CDir cMoveDir = C_TOWARD_OUT;        // direction of the current move
int32_t cLegStartPos = 0;            // position when this move began (leave check)
bool cOtherCleared = false;          // the sensor we are leaving has read clear
bool cHaltForced = false;            // a sensor tripped during the STOP deceleration
// What C_ENABLING does once the driver has settled: calibrate, or move to cPendingTarget at cPendingHz.
bool cPendingCalibrate = false;
int32_t cPendingTarget = 0;
uint32_t cPendingHz = 0;
CPurpose cPendingPurpose = CP_GOTO;  // CP_GOTO, or CP_PREPOS (set by the radius profile after cEnableThen())
unsigned long cMoveStartMs = 0;
unsigned long cStopStartMs = 0;
unsigned long cHaltStartMs = 0;
unsigned long cEnableStartMs = 0;
unsigned long cHoldStartMs = 0;
bool cPreposArrived = false;         // radius profile: the move to the start radius has just arrived (cArrived)
// Sketch 15: the speed (steps/s) and acceleration (steps/s^2) the current carriage move was started with, for
// the STOP timeout (decelerating from hz at accel takes hz / accel s; sketch 14 used CARRIAGE_RAMP_TIME_S).
uint32_t cMoveHz = 1, cMoveAccel = 1;

// Sketch 15: tuning readouts for a carriage move. peakHz = the ramp generator's speed (sampled every
// TUNE_ACCEL_SAMPLE_MS), peakCmdHz = the largest speed command sent, accelSet = the acceleration setting
// (FastAccelStepper never accelerates harder), peakAccelEst = the largest change of the sampled speed per
// second (an ESTIMATE). Units steps/s and steps/s^2. `cur` is written by loop() only; `last` is copied from
// it when the carriage stops being busy and is read by the web task (two buffers, as for the notices).
struct CStat {
  const char *kind = "";   // string literal: "manual move", "profile run", "seek", "step check"
  float peakHz = 0, peakCmdHz = 0, accelSet = 0, peakAccelEst = 0;
  float maxErrMm = -1;     // profile runs only (-1 = n/a)
};
CStat cStatCur;
CStat cStatLast[2];
volatile int cStatLastIdx = 0;
volatile bool cStatHaveLast = false;
volatile bool cStatRunning = false;
bool cStatWasBusy = false;
uint32_t cStatSampleMs = 0;
float cStatPrevHz = 0;

// Sketch 15: "Check carriage steps" result (written by loop(), read by the web task).
enum CkState { CK_NONE, CK_RUNNING, CK_DONE, CK_CANCELLED, CK_FAILED };
static const char *CK_NAMES[] = { "none", "running", "done", "cancelled", "failed" };
volatile CkState ckState = CK_NONE;
volatile int32_t ckDiffSteps = 0;    // where the IN sensor stopped the carriage minus 0 (the expected sensor position)
volatile int32_t ckTripSteps = 0;    // position when the sensor was first seen blocked (before the stop)
std::atomic<bool> cCheckRequested(false);

static CDir cOpposite(CDir d) { return d == C_TOWARD_IN ? C_TOWARD_OUT : C_TOWARD_IN; }
static Limit &cLimitFor(CDir d) { return d == C_TOWARD_IN ? inLimit : outLimit; }
static const char *cEndName(CDir d) { return d == C_TOWARD_IN ? "IN" : "OUT"; }
static int32_t cEdgePos(CDir d) { return d == C_TOWARD_OUT ? (int32_t)cTravelSteps : 0; }
static uint32_t cSeekHz() { return carriage::speedHz(CARRIAGE_SEEK_SPEED_MMPS); }
static int32_t cMaxSeekSteps() { return carriage::mmToSteps(CARRIAGE_MAX_SEEK_MM); }

// Switching on, calibrating, moving, stopping at a sensor or decelerating.
static bool cMovingState() { return carriage::busy(cState); }
static bool cDead() { CState s = cState; return s == C_DRIVER_FAIL || s == C_FAULT || s == C_STOPPED; }

static bool carriageMoving() { return ENABLE_CARRIAGE_AXIS && cMovingState(); }
// The arc may not start a move or a calibration while the carriage is switching on, calibrating,
// stopping or decelerating; and, unless CONCURRENT_AXES_ALLOWED, not while it moves either.
static bool carriageBlocksArc() {
  if (!ENABLE_CARRIAGE_AXIS) return false;
  CState s = cState;
  if (s == C_ENABLING || s == C_CAL_OUT || s == C_CAL_MEASURE || s == C_STOPPING || s == C_HALTING) return true;
  return !CONCURRENT_AXES_ALLOWED && s == C_MOVING;
}
static bool arcMoving() {
  if (!ENABLE_ARC_AXIS) return false;
  return isMovingState() || state == S_HALTING || state == S_STOPPING;
}
static bool arcDead() { return ENABLE_ARC_AXIS && (state == S_FAULT || state == S_DRIVER_FAIL); }
// For carriage commands: the arc is busy (moving, or counting down to its boot calibration, which
// starts without checking the carriage), or off (STOP & DISABLE, fault, hard stop, no driver).
static bool arcBusyForCarriage() { return ENABLE_ARC_AXIS && (arcMoving() || state == S_BOOT_WAIT); }
static bool arcOffForCarriage() {
  if (!ENABLE_ARC_AXIS) return false;
  State s = state;
  return s == S_DISABLED || s == S_FAULT || s == S_DRIVER_FAIL || s == S_STOPPED;
}

// ---- Driver ----

static bool configureCarriageDriver() {
  driver2 = nullptr;
  cDriverAddr = -1;
  Serial1.begin(UART_BAUD, SERIAL_8N1, PIN_UART2_RX, PIN_UART2_TX);
  Serial.println("Carriage driver: scanning UART addresses 0 to 3 (MS1/MS2 state is not recorded)...");
  for (uint8_t a = 0; a <= CARRIAGE_UART_ADDR_MAX; a++) {
    TMC2209Stepper *d = &carriageDrivers[a];
    d->begin();
    delay(50);
    uint32_t ioin = d->IOIN();
    uint8_t version = (ioin >> 24) & 0xFF;
    if (ioin == 0 || ioin == 0xFFFFFFFF) {
      Serial.printf("  address %u: no reply\n", a);
      continue;
    }
    Serial.printf("  address %u: replied, chip version 0x%02X\n", a, version);
    if (version != CARRIAGE_CHIP_VERSION) {
      Serial.printf("  address %u: wrong chip version (need 0x%02X), ignored\n", a, CARRIAGE_CHIP_VERSION);
      continue;
    }
    driver2 = d;
    cDriverAddr = a;
    break;
  }
  if (!driver2) {
    Serial.println("ERROR: no TMC2209 answered for the carriage. Check: the UART wiring (GPIO 22 direct, GPIO 23 through the 1k");
    Serial.println("  resistor, both to the driver's single UART pin), that VM (12 V) is present (the driver does not answer");
    Serial.println("  without it), and the MS1/MS2 pins (they set the UART address).");
    return false;
  }
  Serial.printf("Carriage driver answered on UART address %d.\n", cDriverAddr);

  driver2->pdn_disable(true);        // use UART, not the PDN pin
  driver2->I_scale_analog(false);    // current from UART, not VREF pot
  driver2->mstep_reg_select(true);   // microsteps from UART, not MS1/MS2
  driver2->toff(5);
  driver2->microsteps(CARRIAGE_MICROSTEPS);
  uint16_t mA = (uint16_t)tv(tune::CAR_CURRENT);   // sketch 15: the live setting (default CARRIAGE_RMS_CURRENT_MA)
  driver2->rms_current(mA);
  driver2->en_spreadCycle(false);    // StealthChop: quiet
  driver2->pwm_autoscale(true);

  // Read back, as for the arc driver: microsteps exactly, current within 10 % (it is quantised).
  int currentErr = absI((int32_t)driver2->rms_current() - (int32_t)mA);
  bool ok = driver2->microsteps() == CARRIAGE_MICROSTEPS &&
            currentErr <= (int)(mA / 10);
  cCurrentWritten = mA;
  cCurrentRead = driver2->rms_current();
  Serial.printf("Carriage configured: %u mA, %u microsteps -> %s\n",
                driver2->rms_current(), driver2->microsteps(), ok ? "OK" : "READBACK MISMATCH");
  return ok;
}

// ---- Motor control ----

static void cMotorOn() {
  if (!cMotorEnabled) cEnabledAtMs = millis();   // DIAG is ignored for DIAG_ARM_MS from here
  stepper2->enableOutputs();       // EN2 LOW
  cMotorEnabled = true;
}

static void cHaltAndDisable() {
  if (stepper2) {
    stepper2->forceStop();
    stepper2->disableOutputs();
  }
  digitalWrite(PIN_EN2, HIGH);     // belt and braces: EN HIGH = driver off
  cMotorEnabled = false;
}

// Carriage fault: stop and disable the CARRIAGE only, forget its calibration and latch C_FAULT.
// The arc keeps working and keeps its calibration. Calibrate radius clears it (unless the arc is off).
static void cFault(const char *reason) {
  cHaltAndDisable();
  if (ckState == CK_RUNNING) ckState = CK_FAILED;   // sketch 15
  cPurpose = CP_NONE;
  cAfterStop = CAS_NONE;
  cAfterHaltDisable = false;
  cCalibrated = false;
  cFaultReason = reason;
  cState = C_FAULT;
  Serial.println();
  Serial.printf("CARRIAGE FAULT: %s\n", reason);
  Serial.printf("Carriage motor DISABLED. Position %ld, travel %ld steps. %s\n",
                stepper2 ? (long)stepper2->getCurrentPosition() : 0L, (long)cTravelSteps,
                arcDead() ? "The arc axis has faulted too: reset the board to restart."
                          : "The arc axis is not affected. Press Calibrate radius (or send 'c') to retry.");
}

// Back to IDLE (the radius axis is off: not calibrated, motor disabled).
static void cGoIdle(const char *why) {
  cHaltAndDisable();
  if (ckState == CK_RUNNING) ckState = CK_CANCELLED;   // sketch 15
  cCalibrated = false;
  cPurpose = CP_NONE;
  cAfterStop = CAS_NONE;
  cAfterHaltDisable = false;
  cHaltForced = false;
  cState = C_IDLE;
  cNotice = why;
  Serial.printf("Carriage: %s\n", why);
}

static void cDisableNow() {
  cGoIdle("Carriage motor disabled (STOP & DISABLE), calibration forgotten. Press Calibrate radius to use it again.");
}

// Serial 'd': hard stop and disable, terminal until reset.
static void cHardDisable() {
  if (cState == C_FAULT && arcDead()) return;
  cHaltAndDisable();
  if (cState != C_DRIVER_FAIL) cState = C_STOPPED;
  Serial.println("Disable: carriage motor DISABLED. Reset the board to restart.");
}

// At rest after a move, a STOP or a sensor trip, still calibrated: keep holding for
// CARRIAGE_HOLD_AFTER_MOVE_MS, then park (carriageLoop()).
static void cEnterHold() {
  cPurpose = CP_NONE;
  cHoldStartMs = millis();
  cState = C_HOLDING;
}

// Disable the motor and keep the calibration and the step position. ASSUMPTION (not verified on
// the bench): the TMC2209 keeps its microstep position while EN is HIGH, so re-enabling does not
// move the motor as long as nothing turned it while it was disabled.
static void cPark() {
  stepper2->disableOutputs();
  digitalWrite(PIN_EN2, HIGH);
  cMotorEnabled = false;
  cState = C_PARKED;
  Serial.printf("Carriage parked at %ld steps (%.1f mm from IN): motor disabled, position kept.\n",
                (long)stepper2->getCurrentPosition(), (double)carriage::stepsToMm(stepper2->getCurrentPosition()));
}

// Enable the driver, then wait CARRIAGE_ENABLE_SETTLE_MS (C_ENABLING) before the first step pulse.
static void cEnableThen(bool calibrate, int32_t target, uint32_t hz) {
  cPendingCalibrate = calibrate;
  cPendingTarget = target;
  cPendingHz = hz;
  cPendingPurpose = CP_GOTO;
  cMotorOn();
  cEnableStartMs = millis();
  cState = C_ENABLING;
}

// Sketch 15: a carriage speed never above the step-rate cap or what FastAccelStepper allows on this stepper.
static uint32_t cCapHz(uint32_t hz) {
  if (hz > TUNE_STEP_RATE_CAP_HZ) hz = TUNE_STEP_RATE_CAP_HZ;
  if (stepper2) {
    uint32_t lib = stepper2->getMaxSpeedInHz();
    if (lib > 0 && hz > lib) hz = lib;
  }
  return hz < 1 ? 1 : hz;
}
// Sketch 15: the manual carriage speed (mm/s) for the next move: the slider's value, never above the live max.
static uint32_t cSpeedForMoveMmps() {
  return carriage::speedMmpsClampTo((long)cSpeedMmps.load(), (uint32_t)tv(tune::CAR_SPEED_MAX));
}
// Sketch 15: start the tuning readout of a new carriage move.
static void cStatBegin(const char *kind, uint32_t hz, uint32_t accel) {
  cStatCur = CStat();
  cStatCur.kind = kind;
  cStatCur.peakCmdHz = (float)hz;
  cStatCur.accelSet = (float)accel;
  cStatSampleMs = millis();
  cStatPrevHz = 0;
  cStatRunning = true;
}

// Start an absolute move. Speed and acceleration are set here, once, and are NEVER changed during
// the move (changing the acceleration mid-move can make FastAccelStepper overshoot).
// Sketch 15: the acceleration (steps/s^2) is passed in: the live manual-move setting for GO / IN / MID / OUT
// and the profile's move to its start radius, the fixed seek ramp for calibration and Check carriage steps.
static bool cStartMoveTo(int32_t target, uint32_t hz, uint32_t accel, const char *statKind) {
  if (!cMotorEnabled) {   // never step with EN2 HIGH (the state machine should make this impossible)
    cFault("internal error: a carriage move was started with the motor disabled");
    return false;
  }
  hz = cCapHz(hz);
  cMoveHz = hz;
  cMoveAccel = accel < 1 ? 1 : accel;
  cStatBegin(statKind, hz, cMoveAccel);
  stepper2->setSpeedInHz(hz);
  stepper2->setAcceleration(cMoveAccel);
  MoveResultCode r = stepper2->moveTo(target);
  cMoveStartMs = millis();
  if (r != MOVE_OK) {
    cFault("carriage moveTo() was rejected by FastAccelStepper");
    return false;
  }
  return true;
}

// isRunning() may not have gone true yet in the first loop after moveTo(): grace time, as for the arc.
static bool cMoveFinished() {
  return !stepper2->isRunning() && (millis() - cMoveStartMs > 30);
}

static void cBeginLeg(CDir d) {
  cMoveDir = d;
  cLegStartPos = stepper2->getCurrentPosition();
  cOtherCleared = !cLimitFor(cOpposite(d)).blocked;
}

// Sketch 15: GO / IN / MID / OUT (CP_GOTO) and the profile's move to its start radius (CP_PREPOS) use the live
// manual-move acceleration; the back-off after calibration and the step check's moves use the seek ramp.
static void cStartGoto(int32_t target, uint32_t hz, CPurpose p) {
  CDir d = target >= stepper2->getCurrentPosition() ? C_TOWARD_OUT : C_TOWARD_IN;
  cBeginLeg(d);
  cPurpose = p;
  bool manual = p == CP_GOTO || p == CP_PREPOS;
  uint32_t accel = manual ? carriage::accelStepsFor((float)tv(tune::CAR_MOVE_ACCEL)) : carriage::accelFor(hz);
  const char *kind = p == CP_PREPOS ? "profile: move to the start radius" : manual ? "manual move"
                   : (p == CP_CHECK || p == CP_CHECKBACK) ? "step check" : "seek";
  if (cStartMoveTo(target, hz, accel, kind)) cState = C_MOVING;
}

// Calibration step 2: from the OUT sensor towards the IN sensor, slowly.
static void cStartMeasure() {
  cBeginLeg(C_TOWARD_IN);
  Serial.printf("CARRIAGE MEASURE: towards the IN sensor at %.0f mm/s (max %ld steps)\n",
                (double)CARRIAGE_SEEK_SPEED_MMPS, (long)cMaxSeekSteps());
  if (cStartMoveTo(stepper2->getCurrentPosition() - cMaxSeekSteps(), cSeekHz(), carriage::accelFor(cSeekHz()), "seek")) cState = C_CAL_MEASURE;
}

// Calibration step 1 (the motor is already enabled and settled): seek the OUT sensor, slowly.
// Position is set to 0 here as a temporary origin.
static void cStartCalibration() {
  cCalibrated = false;
  cPurpose = CP_NONE;
  cTravelSteps = 0;
  cAfterHaltDisable = false;
  stepper2->setCurrentPosition(0);
  Serial.println("CARRIAGE CALIBRATE: motor enabled. Seeking both sensors to find the travel.");
  if (outLimit.blocked) {
    Serial.println("  OUT sensor already blocked, treating it as found.");
    cStartMeasure();
    return;
  }
  cBeginLeg(C_TOWARD_OUT);
  Serial.printf("CARRIAGE SEEK: towards the OUT sensor at %.0f mm/s (max %ld steps)\n",
                (double)CARRIAGE_SEEK_SPEED_MMPS, (long)cMaxSeekSteps());
  if (cStartMoveTo(cMaxSeekSteps(), cSeekHz(), carriage::accelFor(cSeekHz()), "seek")) cState = C_CAL_OUT;
}

// C_ENABLING has waited CARRIAGE_ENABLE_SETTLE_MS: send the first step pulses now.
static void cAfterEnable() {
  if (cPendingCalibrate) cStartCalibration();
  else cStartGoto(cPendingTarget, cPendingHz, cPendingPurpose);   // CP_GOTO unless the radius profile set CP_PREPOS
}

// A sensor tripped: stop abruptly, then handle it once the queue drains.
static void cStopAtLimit(CAfterStop what) {
  stepper2->forceStop();
  cAfterStop = what;
  cStopStartMs = millis();
  cState = C_STOPPING;
}

static void cResyncToEdge(CDir d, int32_t pos) {
  int32_t expected = cEdgePos(d);
  int32_t err = pos - expected;
  Serial.printf("  carriage %s sensor at %ld steps (expected %ld, error %ld)\n",
                cEndName(d), (long)pos, (long)expected, (long)err);
  if (absI(err) > carriage::mmToSteps(CARRIAGE_ERROR_REZERO_MM)) {
    stepper2->setCurrentPosition(expected);
    Serial.printf("  error above %ld steps: carriage position re-zeroed to %ld\n",
                  (long)carriage::mmToSteps(CARRIAGE_ERROR_REZERO_MM), (long)expected);
  }
}

static const char C_NOTICE_TRIP[] = "A carriage sensor tripped inside the working range (lost steps, or a sensor was moved). Position re-synced. Press Calibrate radius if you moved a sensor.";

// The carriage has really stopped on a sensor (position is valid now).
static void cHandleStopped() {
  int32_t pos = stepper2->getCurrentPosition();
  CAfterStop what = cAfterStop;
  cAfterStop = CAS_NONE;
  switch (what) {
    case CAS_OUT_FOUND:
      stepper2->setCurrentPosition(0);
      Serial.println("OUT sensor found. Temporary origin set.");
      cStartMeasure();
      break;

    case CAS_IN_FOUND: {
      int32_t travel = -pos;    // moved towards IN, so the position went negative
      Serial.printf("IN sensor found. Carriage travel = %ld steps = %.1f mm (at the calculated %.3f steps/mm)\n",
                    (long)travel, (double)carriage::stepsToMm(travel), (double)CARRIAGE_STEPS_PER_MM);
      if (travel < carriage::mmToSteps(CARRIAGE_MIN_TRAVEL_MM)) {
        cFault("carriage travel is below CARRIAGE_MIN_TRAVEL_MM: check the sensors and wiring");
        return;
      }
      if (travel > carriage::mmToSteps(CARRIAGE_MAX_TRAVEL_MM)) {
        cFault("carriage travel is above CARRIAGE_MAX_TRAVEL_MM: check the sensors, or CARRIAGE_STEPS_PER_MM");
        return;
      }
      stepper2->setCurrentPosition(0);   // 0 = the IN sensor
      cTravelSteps = travel;
      cCalibrated = true;
      Serial.printf("Carriage working range: %ld to %ld steps (%.1f to %.1f mm from the IN sensor). Moving to the IN end.\n",
                    (long)carriage::inPos(), (long)carriage::outPos(travel),
                    (double)carriage::stepsToMm(carriage::inPos()), (double)carriage::stepsToMm(carriage::outPos(travel)));
      cStartGoto(carriage::inPos(), cSeekHz(), CP_BACKOFF);
      break;
    }

    case CAS_CHECK_FOUND: {   // sketch 15: Check carriage steps
      // pos is where the IN sensor stopped the carriage at the seek speed, as in calibration (which set 0 there).
      ckDiffSteps = pos;
      bool lost = tune::stepsLost(pos);
      Serial.printf("CHECK CARRIAGE STEPS: the IN sensor stopped the carriage at %ld steps (%.2f mm); expected 0. "
                    "First seen blocked at %ld steps (%.2f mm). Difference %ld steps = %.2f mm: %s\n",
                    (long)pos, (double)carriage::stepsToMm(pos), (long)ckTripSteps, (double)carriage::stepsToMm(ckTripSteps),
                    (long)pos, (double)carriage::stepsToMm(pos),
                    lost ? "MORE than 0.5 mm, steps were LOST (or the IN sensor moved)" : "within 0.5 mm, no steps lost");
      ckState = CK_DONE;
      cResyncToEdge(C_TOWARD_IN, pos);   // re-zeroed if above CARRIAGE_ERROR_REZERO_MM, as for any trip
      Serial.println("  Moving back to the IN end at the seek speed, then parking.");
      cStartGoto(carriage::inPos(), cSeekHz(), CP_CHECKBACK);
      break;
    }

    case CAS_TRIP:
      Serial.printf("UNEXPECTED: the carriage %s sensor tripped during a move towards it. Stopped.\n", cEndName(cMoveDir));
      cResyncToEdge(cMoveDir, pos);
      cNotice = C_NOTICE_TRIP;
      cEnterHold();   // then park, still calibrated
      break;

    default:
      cFault("internal error: the carriage stopped with nothing to do");
      break;
  }
}

// A normal carriage move reached its target: hold briefly, then park.
static void cArrived() {
  CPurpose p = cPurpose;
  Serial.printf("Carriage arrived at %ld steps (%.1f mm from the IN sensor).\n",
                (long)stepper2->getCurrentPosition(), (double)carriage::stepsToMm(stepper2->getCurrentPosition()));
  switch (p) {
    case CP_BACKOFF:
      Serial.printf("Carriage calibration complete. At the IN end. Parking (motor off) in %lu ms.\n",
                    (unsigned long)CARRIAGE_HOLD_AFTER_MOVE_MS);
      cEnterHold();
      break;
    case CP_GOTO:
      cEnterHold();
      break;
    case CP_PREPOS:   // radius profile: at the start radius. Hold (motor on); profileLoop() starts the boom
      cEnterHold();
      cPreposArrived = true;
      break;
    case CP_CHECK:    // sketch 15: the seek ended without the IN sensor
      ckState = CK_FAILED;
      cFault("Check carriage steps: the IN sensor was not reached within CARRIAGE_STEP_CHECK_OVERTRAVEL_MM past where it "
             "was expected. More steps than that were lost, or the sensor moved or failed. Press Calibrate radius");
      break;
    case CP_CHECKBACK:   // sketch 15: back inside the IN end after the step check
      Serial.println("Check carriage steps: back at the IN end. Parking.");
      cEnterHold();
      break;
    default:
      cFault("internal error: the carriage arrived with no purpose");
      break;
  }
}

// Checks for the moving states. Sensors have already been updated.
static void cCheckMotion() {
  Limit &ahead = cLimitFor(cMoveDir);
  Limit &behind = cLimitFor(cOpposite(cMoveDir));

  if (!behind.blocked) {
    cOtherCleared = true;
  } else if (cOtherCleared ||
             absI(stepper2->getCurrentPosition() - cLegStartPos) > carriage::mmToSteps(CARRIAGE_LEAVE_MAX_MM)) {
    if (cState == C_CAL_OUT) {
      cFault("wrong limit: the IN sensor is blocked while seeking OUT. Flip CARRIAGE_IN_IS_DIR_HIGH in config.h "
             "(or check the sensor wiring and polarity)");
    } else {
      cFault("wrong limit: a carriage sensor behind the carriage is blocked. Check CARRIAGE_IN_IS_DIR_HIGH, "
             "the sensor wiring and the polarity");
    }
    return;
  }

  if (ahead.blocked) {
    switch (cState) {
      case C_CAL_OUT:     cStopAtLimit(CAS_OUT_FOUND); break;
      case C_CAL_MEASURE: cStopAtLimit(CAS_IN_FOUND);  break;
      case C_MOVING:
        if (cPurpose == CP_CHECK) {   // sketch 15: the step check found the IN sensor (expected, not a trip)
          ckTripSteps = stepper2->getCurrentPosition();
          cStopAtLimit(CAS_CHECK_FOUND);
        } else {
          cStopAtLimit(CAS_TRIP);
        }
        break;
      default:            break;
    }
    return;
  }

  // Radius profile: the carriage is at rest between targets now and then (before p0, at a reversal);
  // that is not an arrival. profileLoop() ends the follow.
  if (cPurpose == CP_FOLLOW) return;

  if (cMoveFinished()) {
    switch (cState) {
      case C_MOVING:
        cArrived();
        break;
      case C_CAL_OUT:
        cFault("the carriage OUT sensor was not reached within CARRIAGE_MAX_SEEK_MM");
        break;
      case C_CAL_MEASURE:
        cFault("the carriage IN sensor was not reached within CARRIAGE_MAX_SEEK_MM");
        break;
      default:
        break;
    }
  }
}

// ---- Carriage user commands ----

static void cBeginHalt() {
  cHaltForced = false;
  cHaltStartMs = millis();
  stepper2->stopMove();
  cState = C_HALTING;
  Serial.println("STOP: carriage decelerating");
}

// While decelerating after a STOP. A sensor tripping on the way stops the motor at once.
static void cCheckHalting() {
  if (!cHaltForced && cLimitFor(cMoveDir).blocked) {
    stepper2->forceStop();
    cHaltForced = true;
    Serial.printf("Carriage %s sensor tripped while stopping: forced stop\n", cEndName(cMoveDir));
  }
  // Sketch 15: the deceleration time of THIS move (speed / acceleration it was started with); sketch 14 used
  // CARRIAGE_RAMP_TIME_S, which no longer bounds it once the acceleration is a live setting.
  unsigned long haltTimeoutMs = (unsigned long)(1000.0f * (float)cMoveHz / (float)cMoveAccel) + HALT_TIMEOUT_MARGIN_MS;
  if (haltTimeoutMs < HALT_TIMEOUT_MS) haltTimeoutMs = HALT_TIMEOUT_MS;

  if (!stepper2->isRunning() && millis() - cHaltStartMs > 30) {
    if (cHaltForced && cCalibrated && cPurpose != CP_NONE) {
      cResyncToEdge(cMoveDir, stepper2->getCurrentPosition());
      cNotice = C_NOTICE_TRIP;
    }
    Serial.printf("Carriage STOPPED at %ld steps.\n", (long)stepper2->getCurrentPosition());
    if (ckState == CK_RUNNING) ckState = CK_CANCELLED;   // sketch 15: STOP during Check carriage steps
    bool disableQueued = cAfterHaltDisable;
    cAfterHaltDisable = false;
    switch (carriage::stateAfterHalt(disableQueued, cCalibrated)) {
      case C_HOLDING:
        Serial.printf("Carriage still calibrated: parking (motor off) in %lu ms.\n", (unsigned long)CARRIAGE_HOLD_AFTER_MOVE_MS);
        cEnterHold();
        break;
      default:   // C_IDLE
        if (disableQueued) cDisableNow();
        else cGoIdle("Carriage calibration stopped before it finished (motor disabled). Press Calibrate radius to try again.");
        break;
    }
  } else if (millis() - cHaltStartMs > haltTimeoutMs) {
    cFault("the carriage motor did not come to rest after STOP");
  }
}

static const char C_NOTICE_ARC_MOVING[] = "Refused: the arc axis is moving (CONCURRENT_AXES_ALLOWED is false). Press STOP or wait.";
static const char C_NOTICE_ARC_BUSY_CAL[] = "Calibrate radius refused: the arc axis is moving or about to calibrate. Press STOP or wait.";
static const char C_NOTICE_ARC_OFF[] = "Refused: the arc axis is disabled or faulted. Press RESET first (a fault needs a board reset).";
static const char C_NOTICE_OFF[] = "Radius axis is off: press Calibrate radius";

// Clear the "refused because the other axis is busy" notices once that is no longer true.
static void clearStaleRefusals() {
  const char *n = notice;
  if ((n == ARC_NOTICE_RESET_REFUSED && !carriageMoving()) ||
      ((n == ARC_NOTICE_HOME_REFUSED || n == ARC_NOTICE_START_REFUSED) && !carriageBlocksArc())) {
    notice = "";
  }
#if PROFILE_ENABLED
  if (n == ARC_NOTICE_START_ARM_FINISHING && !profileArmFinishing()) notice = "";
#endif
  const char *cn = cNotice;
  if ((cn == C_NOTICE_ARC_MOVING || cn == C_NOTICE_ARC_BUSY_CAL) && !arcBusyForCarriage()) cNotice = "";
  if (cn == C_NOTICE_ARC_OFF && !arcOffForCarriage()) cNotice = "";
}

static void cRefuse(const char *why) {
  cNotice = why;
  Serial.printf("Carriage command refused: %s\n", why);
}

static void cDoStop() {
  CState s = cState;
  if (s == C_ENABLING) {   // no step sent yet: switch the motor off again
    if (cPendingCalibrate) {
      cGoIdle("Carriage calibration cancelled (motor disabled). Press Calibrate radius to try again.");
    } else {
      Serial.println("STOP: carriage move cancelled before it started.");
      if (ckState == CK_RUNNING) ckState = CK_CANCELLED;   // sketch 15
      cPark();
    }
  } else if (s == C_CAL_OUT || s == C_CAL_MEASURE || s == C_MOVING) {
    cAfterHaltDisable = false;
    cBeginHalt();
  }
  // C_HALTING: already stopping. Nothing else is queued except a DISABLE, which a STOP never cancels.
  // C_HOLDING: at rest, parks by itself.
}

// RESET (the arc recalibrates): the carriage goes back to IDLE (uncalibrated, disabled), which also
// clears a carriage fault. Refused while the carriage is busy.
static void cDoReset() {
  CState s = cState;
  if (arcDead()) return;   // the arc faulted: both stay latched until board reset
  if (carriage::resetRefused(s)) {
    cRefuse("RESET refused: the carriage is moving. Press STOP first.");
    return;
  }
  CState next = carriage::stateAfterReset(s);
  if (next == C_IDLE) {
    cFaultReason = "";
    cGoIdle("RESET: radius axis switched off (motor disabled, calibration forgotten). Press Calibrate radius to use it.");
  } else {
    Serial.printf("RESET: the carriage stays %s (%s).\n", CSTATE_NAMES[s],
                  s == C_STOPPED ? "reset the board to restart" : "press Calibrate radius to retry the driver scan");
  }
}

// STOP & DISABLE: decelerate on the ramp, then switch the driver off and forget the calibration.
// At rest it is immediate.
static void cDoDisable() {
  if (cDead()) return;
  CState s = cState;
  if (s == C_CAL_OUT || s == C_CAL_MEASURE || s == C_MOVING) {
    cAfterHaltDisable = true;
    cBeginHalt();
    Serial.println("STOP & DISABLE: carriage decelerating, then the motor will be disabled.");
  } else if (s == C_HALTING && !cAfterHaltDisable) {
    cAfterHaltDisable = true;
  } else {
    cDisableNow();
  }
}

// "Calibrate radius" (page button, /c/calibrate, serial 'c').
static void cDoCalibrate() {
  switch (carriage::calibrateAnswer(cState, arcBusyForCarriage(), arcOffForCarriage())) {
    case carriage::CalAnswer::RefuseStopped:
      cRefuse("Calibrate radius refused: hard-stopped from serial. Reset the board.");
      return;
    case carriage::CalAnswer::RefuseArcOff:
      cRefuse(C_NOTICE_ARC_OFF);
      return;
    case carriage::CalAnswer::RefuseBusy:
      cRefuse("Calibrate radius refused: the carriage is busy. Press STOP first.");
      return;
    case carriage::CalAnswer::RefuseArcBusy:
      cRefuse(C_NOTICE_ARC_BUSY_CAL);
      return;
    case carriage::CalAnswer::RescanThenStart:
      Serial.println();
      Serial.println("CALIBRATE RADIUS: no carriage driver yet, scanning again.");
      if (!configureCarriageDriver()) {
        cFaultReason = "the carriage driver did not answer or failed its read-back: check the wiring, the 1k resistor, VM power and MS1/MS2";
        cState = C_DRIVER_FAIL;
        cRefuse("The carriage driver still does not answer. Check it, then press Calibrate radius again.");
        return;
      }
      break;
    case carriage::CalAnswer::Start:
      break;
  }
  if (!cDiagAllowsCalibrate()) return;   // after a carriage DIAG fault: refused while the driver still reports it
  cFaultReason = "";
  cNotice = "";
  cCalibrated = false;
  cPurpose = CP_NONE;
  cAfterStop = CAS_NONE;
  Serial.println();
  Serial.printf("CALIBRATE RADIUS: enabling the carriage motor, first step in %lu ms.\n",
                (unsigned long)CARRIAGE_ENABLE_SETTLE_MS);
  cEnableThen(true, 0, 0);
}

// IN / MID / OUT / go to a position. req is a target in 1/100 mm from the IN sensor, or a C_REQ_ code.
static void cDoMove(int32_t req) {
  CState s = cState;
  carriage::MoveAnswer a = carriage::moveAnswer(s, cCalibrated, arcBusyForCarriage(), arcOffForCarriage(),
                                                CONCURRENT_AXES_ALLOWED);
  switch (a) {
    case carriage::MoveAnswer::RefuseArcOff:  cRefuse(C_NOTICE_ARC_OFF); return;
    case carriage::MoveAnswer::RefuseBusy:    cRefuse("The carriage is busy: press STOP first."); return;
    case carriage::MoveAnswer::RefuseOff:     cRefuse(C_NOTICE_OFF); return;
    case carriage::MoveAnswer::RefuseArcBusy: cRefuse(C_NOTICE_ARC_MOVING); return;
    default: break;
  }
  int32_t travel = cTravelSteps;
  int32_t target;
  if (req == C_REQ_IN) target = carriage::inPos();
  else if (req == C_REQ_MID) target = carriage::midPos(travel);
  else if (req == C_REQ_OUT) target = carriage::outPos(travel);
  else target = carriage::clampTarget(carriage::mmToSteps((float)req / 100.0f), travel);
  // Sketch 15: read once, at the start of the move, and capped at the live max speed (was cSpeedMmps as set).
  uint32_t mmps = cSpeedForMoveMmps();
  uint32_t hz = cCapHz(carriage::speedHz((float)mmps));
  uint32_t accel = carriage::accelStepsFor((float)tv(tune::CAR_MOVE_ACCEL));
  cNotice = "";
  Serial.printf("CARRIAGE GOTO: %ld steps (%.1f mm from IN, radius %.1f mm) at %lu mm/s = %lu Hz, %ld mm/s2, about %.1f s%s\n",
                (long)target, (double)carriage::stepsToMm(target), (double)carriage::radiusMm(carriage::stepsToMm(target)),
                (unsigned long)mmps, (unsigned long)hz, (long)tv(tune::CAR_MOVE_ACCEL),
                (double)carriage::moveSecondsAccel((float)absI(target - stepper2->getCurrentPosition()), hz, accel),
                a == carriage::MoveAnswer::EnableThenMove ? " (enabling the motor first)" : "");
  if (a == carriage::MoveAnswer::EnableThenMove) cEnableThen(false, target, hz);
  else cStartGoto(target, hz, CP_GOTO);   // HOLDING: the motor is still enabled
}

// Sketch 15: "Check carriage steps" (page button, /c/check, serial 'k'). From PARKED or HOLDING, calibrated,
// with the arc at rest (whatever CONCURRENT_AXES_ALLOWED says) and no radius profile run: seek the IN sensor
// at the slow seek speed (CARRIAGE_SEEK_SPEED_MMPS, the calibration ramp) up to CARRIAGE_STEP_CHECK_OVERTRAVEL_MM
// past position 0, report where it stopped against 0, re-sync as for any sensor trip, then move back to the
// usual position inside the IN end at the seek speed and park. Like calibration, this seek's target lies past
// the sensor: the sensor stops it (the working-range clamp is for normal moves).
static bool profileIdleForCarriage();   // defined in the radius profile section (true when it is not compiled)
static void cDoCheck() {
  CState s = cState;
  carriage::MoveAnswer a = carriage::moveAnswer(s, cCalibrated, arcBusyForCarriage(), arcOffForCarriage(), false);
  switch (a) {
    case carriage::MoveAnswer::RefuseArcOff:  cRefuse(C_NOTICE_ARC_OFF); return;
    case carriage::MoveAnswer::RefuseBusy:    cRefuse("Check carriage steps refused: the carriage is busy. Press STOP or wait."); return;
    case carriage::MoveAnswer::RefuseOff:     cRefuse(C_NOTICE_OFF); return;
    case carriage::MoveAnswer::RefuseArcBusy: cRefuse("Check carriage steps refused: the arc is moving. Wait until both axes are at rest."); return;
    default: break;
  }
  if (!profileIdleForCarriage()) {
    cRefuse("Check carriage steps refused: a radius profile run is under way.");
    return;
  }
  int32_t target = -carriage::mmToSteps(CARRIAGE_STEP_CHECK_OVERTRAVEL_MM);
  cNotice = "";
  ckState = CK_RUNNING;
  ckDiffSteps = 0;
  ckTripSteps = 0;
  Serial.printf("CHECK CARRIAGE STEPS: from %ld steps (%.1f mm) to the IN sensor at %.0f mm/s (at most %.0f mm past position 0)%s\n",
                (long)stepper2->getCurrentPosition(), (double)carriage::stepsToMm(stepper2->getCurrentPosition()),
                (double)CARRIAGE_SEEK_SPEED_MMPS, (double)CARRIAGE_STEP_CHECK_OVERTRAVEL_MM,
                a == carriage::MoveAnswer::EnableThenMove ? " (enabling the motor first)" : "");
  if (a == carriage::MoveAnswer::EnableThenMove) {
    cEnableThen(false, target, cSeekHz());
    cPendingPurpose = CP_CHECK;
  } else {
    cStartGoto(target, cSeekHz(), CP_CHECK);   // HOLDING: the motor is still enabled
  }
}

static void cProcessRequests() {
  if (cDisableRequested.exchange(false)) cDoDisable();   // acts at once, in any state
  if (otaActive.load()) {
    cStopRequested.store(false);
    cResetRequested.store(false);
    cCalibrateRequested.store(false);
    cCheckRequested.store(false);
    cMoveReq.store(C_REQ_NONE);
    return;
  }
  if (cState == C_STOPPING) return;   // a sensor trip is being handled: requests stay pending
  if (cStopRequested.exchange(false))  cDoStop();   // STOP first, so it wins over anything that arrived with it
  if (cResetRequested.exchange(false)) cDoReset();
  if (cCalibrateRequested.exchange(false)) cDoCalibrate();
  int32_t req = cMoveReq.exchange(C_REQ_NONE);
  if (req != C_REQ_NONE) cDoMove(req);   // refused while the arc is DISABLED or faulted (only RESET is accepted then)
  if (cCheckRequested.exchange(false)) cDoCheck();   // sketch 15
}

// Sketch 15: tuning readouts. Every TUNE_ACCEL_SAMPLE_MS while the carriage is busy: sample the ramp
// generator's speed (peak speed, and the change per second = an ESTIMATE of the acceleration). When the
// carriage stops being busy (arrived, stopped, tripped, faulted, disabled), the move's figures become the "last".
static void cStatService() {
  bool busyNow = carriage::busy(cState);
  // Not while stopping at a sensor: that forced stop is not a commanded acceleration.
  if (busyNow && cState != C_STOPPING && cStatRunning && stepper2) {
    uint32_t now = millis();
    uint32_t dt = now - cStatSampleMs;
    if (dt >= TUNE_ACCEL_SAMPLE_MS) {
      float hz = fabsf((float)stepper2->getCurrentSpeedInMilliHz(false) / 1000.0f);
      if (hz > cStatCur.peakHz) cStatCur.peakHz = hz;
      float acc = fabsf(hz - cStatPrevHz) * 1000.0f / (float)dt;
      if (acc > cStatCur.peakAccelEst) cStatCur.peakAccelEst = acc;
      cStatPrevHz = hz;
      cStatSampleMs = now;
    }
  }
  if (cStatWasBusy && !busyNow && cStatRunning) {
    int k = cStatLastIdx ^ 1;
    cStatLast[k] = cStatCur;
    cStatLastIdx = k;
    cStatHaveLast = true;
    cStatRunning = false;
  }
  cStatWasBusy = busyNow;
}

// The carriage's part of loop(). Never blocks (except the driver re-scan of Calibrate radius in C_DRIVER_FAIL).
static void carriageLoop() {
  // The arc faulted (or its driver failed): the carriage stops and disables too.
  if (arcDead() && !cDead()) {
    cFault("the arc axis faulted (or its driver failed): both motors are disabled. Reset the board");
  }
  if (cState == C_STOPPED) return;   // serial 'd': terminal until board reset

  // Both beams blocked at once can only be a wiring/polarity problem. Checked only while the motor
  // drives the carriage: with the motor off the sensors may be unwired and float.
  if (carriage::sensorsWatched(cState) && inLimit.blocked && outLimit.blocked) {
    cFault("wrong limit: both carriage sensors blocked at once. Check the sensor wiring and polarity");
    return;
  }

  cProcessRequests();
  clearStaleRefusals();

  switch (cState) {
    case C_ENABLING:
      if (millis() - cEnableStartMs >= CARRIAGE_ENABLE_SETTLE_MS) cAfterEnable();
      break;

    case C_MOVING:
    case C_CAL_OUT:
    case C_CAL_MEASURE:
      cCheckMotion();
      break;

    case C_STOPPING:
      if (!stepper2->isRunning()) {
        cHandleStopped();
      } else if (millis() - cStopStartMs > 1000) {
        cFault("the carriage motor did not stop after forceStop()");
      }
      break;

    case C_HALTING:
      cCheckHalting();
      break;

    case C_HOLDING:
      if (millis() - cHoldStartMs >= CARRIAGE_HOLD_AFTER_MOVE_MS) cPark();
      break;

    default:   // C_IDLE, C_PARKED, C_FAULT, C_DRIVER_FAIL: motor disabled, sensors ignored
      break;
  }
  cStatService();   // sketch 15
}

// OTA is permitted only when the carriage motor is stopped and disabled (PARKED counts, HOLDING does not).
static bool carriageSafeForOta() {
  if (!ENABLE_CARRIAGE_AXIS) return true;
  if (!carriage::otaSafe(cState) || cMotorEnabled) return false;
  if (stepper2 && stepper2->isRunning()) return false;
  return true;
}

static void printCarriageStatus() {
  Serial.println();
  Serial.printf("CARRIAGE state: %s  purpose: %s  calibrated: %s  motor: %s  position: %ld steps  moving: %s  speed: %lu mm/s\n",
                CSTATE_NAMES[cState], CPURPOSE_NAMES[cPurpose], cCalibrated ? "yes" : "no",
                cMotorEnabled ? "ENABLED" : "disabled",
                (long)stepper2->getCurrentPosition(), stepper2->isRunning() ? "yes" : "no",
                (unsigned long)cSpeedMmps.load());
  float posMm = carriage::stepsToMm(stepper2->getCurrentPosition());
  Serial.printf("  position %.1f mm from the IN sensor, radius %.1f mm (RADIUS_AT_IN_END_MM = %.1f, TBD: user to measure)\n",
                (double)posMm, (double)carriage::radiusMm(posMm), (double)RADIUS_AT_IN_END_MM);
  if (cCalibrated) {
    int32_t t = cTravelSteps;
    Serial.printf("  travel (sensor to sensor): %ld steps = %.1f mm (at the CALCULATED %.3f steps/mm)  working range: %.1f to %.1f mm\n",
                  (long)t, (double)carriage::stepsToMm(t), (double)CARRIAGE_STEPS_PER_MM,
                  (double)carriage::stepsToMm(carriage::inPos()), (double)carriage::stepsToMm(carriage::outPos(t)));
  }
  Serial.printf("  carriage sensors (confirm the polarity here; %s):\n",
                carriage::sensorsWatched(cState) ? "evaluated now" : "IGNORED in this state, they may be unwired");
  printSensorLine(inLimit, "IN end");
  printSensorLine(outLimit, "OUT end");
  if (!driver2) {
    Serial.println("  carriage driver: none answered (Calibrate radius scans again)");
    return;
  }
  uint32_t drv = driver2->DRV_STATUS();
  if (drv == 0 || drv == 0xFFFFFFFF) {
    Serial.println("  carriage driver: no valid UART reply (check wiring / 12 V)");
    return;
  }
  Serial.printf("  carriage driver (UART address %d): rms_current %u mA, microsteps %u, cs_actual %u\n",
                cDriverAddr, driver2->rms_current(), driver2->microsteps(), driver2->cs_actual());
  Serial.printf("    over-temp: %u  pre-warn: %u   short to GND A:%u B:%u   short to supply A:%u B:%u   open load A:%u B:%u\n",
                driver2->ot(), driver2->otpw(), driver2->s2ga(), driver2->s2gb(), driver2->s2vsa(), driver2->s2vsb(),
                driver2->ola(), driver2->olb());
}

// The carriage fields of the status JSON (a fragment that starts with a comma, no closing brace).
// cin / cout are the RAW sensor levels as blocked / clear (shown, not acted on, while the motor is off).
static int carriageJson(char *buf, size_t n) {
  if (!ENABLE_CARRIAGE_AXIS) {
    if (n > 0) buf[0] = '\0';
    return 0;
  }
  bool cal = cCalibrated;
  int32_t t = cTravelSteps;
  int32_t pos = stepper2 ? stepper2->getCurrentPosition() : 0;
  float posMm = carriage::stepsToMm(pos);
  return snprintf(buf, n,
           ",\"cstate\":\"%s\",\"cpurpose\":\"%s\",\"ccal\":%d,\"cen\":%d,\"cpos\":%.2f,\"cradius\":%.2f,"
           "\"clo\":%.2f,\"chi\":%.2f,\"ctravel\":%.2f,\"cspeed\":%lu,\"cmin\":%lu,\"cmax\":%lu,"
           "\"cr0\":%.1f,\"cconc\":%d,\"cspm\":%.3f,\"caddr\":%d,\"cinraw\":%d,\"coutraw\":%d,"
           "\"cfault\":\"%s\",\"cnotice\":\"%s\"",
           CSTATE_NAMES[cState], CPURPOSE_NAMES[cPurpose], cal ? 1 : 0, cMotorEnabled ? 1 : 0, (double)posMm,
           (double)carriage::radiusMm(posMm),
           cal ? (double)carriage::stepsToMm(carriage::inPos()) : 0.0,
           cal ? (double)carriage::stepsToMm(carriage::outPos(t)) : 0.0,
           cal ? (double)carriage::stepsToMm(t) : 0.0,
           (unsigned long)cSpeedForMoveMmps(), (unsigned long)CARRIAGE_SPEED_MIN, (unsigned long)tv(tune::CAR_SPEED_MAX),   // sketch 15: live max
           (double)RADIUS_AT_IN_END_MM, CONCURRENT_AXES_ALLOWED ? 1 : 0, (double)CARRIAGE_STEPS_PER_MM,
           cDriverAddr, rawBlocked(inLimit) ? 1 : 0, rawBlocked(outLimit) ? 1 : 0,
           (const char *)cFaultReason, (const char *)cNotice);
}

// Carriage hardware and state at boot. Called from setup() after engine.init(). The carriage does
// NOT calibrate at boot: its motor stays disabled until Calibrate radius.
static void carriageSetup() {
  bool driverOk = configureCarriageDriver();   // UART only: the motor does not move
  stepper2 = engine.stepperConnectToPin(PIN_STEP2);
  if (!stepper2) {
    Serial.println("ERROR: could not attach the carriage stepper to the STEP2 pin. Halting.");
    while (true) delay(1000);
  }
  // Position counts UP towards the OUT end, which is the DIR level opposite to "towards IN".
  stepper2->setDirectionPin(PIN_DIR2, !CARRIAGE_IN_IS_DIR_HIGH);
  stepper2->setEnablePin(PIN_EN2);     // active low by default
  stepper2->setAutoEnable(false);      // we enable/disable explicitly (cMotorOn / cHaltAndDisable / cPark)
  stepper2->disableOutputs();
  cMotorEnabled = false;
  stepper2->setCurrentPosition(0);

  Serial.printf("Carriage: %ld mA (live setting), %u microsteps, %.3f steps/mm (CALCULATED, not calibrated), travel limit %.0f mm, "
                "seek %.0f mm/s (ramp %.2f s), speed %lu to %ld mm/s (live max; default %lu), manual-move acceleration %ld mm/s2 (live)\n",
                (long)tv(tune::CAR_CURRENT), CARRIAGE_MICROSTEPS, (double)CARRIAGE_STEPS_PER_MM,
                (double)CARRIAGE_MAX_TRAVEL_MM, (double)CARRIAGE_SEEK_SPEED_MMPS, (double)CARRIAGE_RAMP_TIME_S,
                (unsigned long)CARRIAGE_SPEED_MIN, (long)tv(tune::CAR_SPEED_MAX), (unsigned long)CARRIAGE_SPEED_DEFAULT,
                (long)tv(tune::CAR_MOVE_ACCEL));
  Serial.printf("Carriage DIR: towards IN = DIR %s (CARRIAGE_IN_IS_DIR_HIGH, unverified). Concurrent axes: %s\n",
                CARRIAGE_IN_IS_DIR_HIGH ? "HIGH" : "LOW", CONCURRENT_AXES_ALLOWED ? "ALLOWED (untested)" : "no");
  Serial.printf("Carriage parking: hold %lu ms after each move, then disable; %lu ms from enable to the first step\n",
                (unsigned long)CARRIAGE_HOLD_AFTER_MOVE_MS, (unsigned long)CARRIAGE_ENABLE_SETTLE_MS);
  Serial.println("Carriage sensors (raw state at boot; polarity NOT confirmed; ignored while the carriage motor is off):");
  printSensorLine(inLimit, "IN end");
  printSensorLine(outLimit, "OUT end");

  if (!driverOk) {
    cState = C_DRIVER_FAIL;
    cFaultReason = "the carriage driver did not answer or failed its read-back: check the wiring, the 1k resistor, VM power and MS1/MS2";
    Serial.println();
    Serial.println("Carriage driver FAILED: the carriage motor stays disabled. The arc axis is not affected.");
    Serial.println("Fix the driver, then press Calibrate radius (or send 'c') to scan again.");
    return;
  }
  cState = C_IDLE;
  Serial.println("Radius axis OFF (motor disabled, not calibrated). Press Calibrate radius on the page (or send 'c') to use it.");
}

// ======================= DIAG fault inputs (both drivers) =======================
// Each TMC2209's DIAG output on its own GPIO (PIN_DIAG_ARC 32, PIN_DIAG_CARRIAGE 33), as on the
// Can-Roller. A driver that raises DIAG has already cut its outputs, so that axis stops at once
// (forceStop, no ramp) and its position is no longer trusted. diagLoop() reads both pins on every
// loop() pass. A pin is WATCHED only while its *_DIAG_WIRED flag is true, its axis is compiled in,
// that driver is enabled (EN LOW) for at least DIAG_ARM_MS and no OTA runs: during calibration, moves,
// stopping AND holding at rest. Never while that driver is disabled (EN HIGH clears DIAG; the carriage
// is parked disabled most of the time). A HIGH lasting DIAG_CONFIRM_US is a fault:
//   arc      -> the normal arc fault path: both motors disabled, arc calibration lost, latched until reset
//   carriage -> a carriage-only fault (C_FAULT); the arc keeps working and keeps its calibration
// Then GSTAT and DRV_STATUS are read once over UART (after disabling) and the flags reported.
// The timing rules are in diag.h (host-tested in tools/carriage_sim).
// DIAG is NOT an e-stop and does not detect a missing motor, a broken motor wire or the 12 V being cut.

diag::Monitor arcDiag, carDiag;                 // loop() only
volatile bool diagSeenHigh[2] = { false, false };   // bench latch: [0] = GPIO 32 (arc), [1] = GPIO 33 (carriage)
volatile bool arcDiagFaulted = false;           // latched until board reset, like every arc fault
volatile bool cDiagFaulted = false;             // cleared when Calibrate radius finds no fault flag
bool cDiagReadPending = false;                  // the carriage flags are read once the arc is not moving
// Decoded flags (JSON-safe text). Written by loop() only, then the Ready flag is set; read by the web task.
// The last byte is never written, so the text is always terminated.
char arcDiagFlags[200] = "";
char cDiagFlags[200] = "";
std::atomic<bool> arcDiagFlagsReady(false);
std::atomic<bool> cDiagFlagsReady(false);

static const char ARC_DIAG_REASON[] = "arc driver DIAG: driver error (overtemperature or short)";
static const char CAR_DIAG_REASON[] = "carriage driver DIAG: driver error (overtemperature or short)";
static const char C_NOTICE_DIAG_STILL[] = "carriage driver still reports a fault: let it cool / check the motor wiring";
static const char C_NOTICE_DIAG_UNREAD[] = "Calibrate radius refused: after its DIAG fault the carriage driver status could not be read over UART. Check the 12 V and the UART wiring, then try again.";

// Read IOIN (link check: chip version 0x20 or 0x21), GSTAT and DRV_STATUS. False if any read failed.
// Blocking UART reads (a few ms, up to about 15 ms per register with no reply): only called with
// the motors that matter at rest. TMC2209Stepper derives from TMC2208Stepper (same registers).
static bool readDriverFlags(TMC2208Stepper &d, uint8_t &gstat, uint32_t &drv) {
  uint32_t ioin = d.IOIN();
  if (d.CRCerror || ioin == 0 || ioin == 0xFFFFFFFF) return false;
  uint8_t version = (ioin >> 24) & 0xFF;
  if (version != 0x20 && version != 0x21) return false;
  gstat = d.GSTAT();
  if (d.CRCerror) return false;
  drv = d.DRV_STATUS();
  if (d.CRCerror) return false;
  return true;
}

static void printDiagFlagNote() {
  Serial.println("  Note: the TMC2209 datasheet says the short flags (s2g*, s2vs*) clear when the driver is disabled, and the");
  Serial.println("  flags here are read AFTER disabling: drv_err with no ot and no short flag may still mean a short (unverified).");
}

// Arc DIAG confirmed. The arc fault path disables both motors; the carriage is stopped here too
// (before the slow UART read) instead of on the carriageLoop() pass that follows.
static void arcDiagFault() {
  arcDiagFaulted = true;
  fault(ARC_DIAG_REASON);
  if (ENABLE_CARRIAGE_AXIS && !cDead()) {
    cFault("the arc axis faulted (or its driver failed): both motors are disabled. Reset the board");
  }
  uint8_t g = 0;
  uint32_t d = 0;
  bool ok = readDriverFlags(driver, g, d);
  diag::describe(ok, g, d, arcDiagFlags, sizeof(arcDiagFlags) - 1);
  arcDiagFlagsReady.store(true);
  Serial.printf("Arc driver flags (read after disabling): %s\n", arcDiagFlags);
  printDiagFlagNote();
}

// Carriage DIAG confirmed: a carriage-only fault. The flags are read by serviceCarriageDiagRead().
static void carriageDiagFault() {
  cDiagFaulted = true;
  cDiagFlagsReady.store(false);
  cFault(CAR_DIAG_REASON);
  cDiagReadPending = true;
}

// The carriage flags are read on the first loop() pass on which the arc is not moving, so the arc's
// sensor checks are never delayed by the UART read during an arc move (CONCURRENT_AXES_ALLOWED).
static void serviceCarriageDiagRead() {
  if (!cDiagReadPending || arcMoving()) return;
  cDiagReadPending = false;
  uint8_t g = 0;
  uint32_t d = 0;
  bool ok = driver2 && readDriverFlags(*driver2, g, d);
  diag::describe(ok, g, d, cDiagFlags, sizeof(cDiagFlags) - 1);
  cDiagFlagsReady.store(true);
  Serial.printf("Carriage driver flags (read after disabling): %s\n", cDiagFlags);
  printDiagFlagNote();
}

// Calibrate radius after a carriage DIAG fault: refuse while DRV_STATUS still reports overtemperature
// or a short (or cannot be read). Without a DIAG fault this does nothing and returns true.
static bool cDiagAllowsCalibrate() {
  if (!cDiagFaulted) return true;
  uint8_t g = 0;
  uint32_t d = 0;
  bool ok = driver2 && readDriverFlags(*driver2, g, d);
  cDiagReadPending = false;
  cDiagFlagsReady.store(false);
  diag::describe(ok, g, d, cDiagFlags, sizeof(cDiagFlags) - 1);
  cDiagFlagsReady.store(true);
  Serial.printf("Carriage driver flags now: %s\n", cDiagFlags);
  if (!ok) {
    cRefuse(C_NOTICE_DIAG_UNREAD);
    return false;
  }
  if (diag::stillFaulted(d)) {
    cRefuse(C_NOTICE_DIAG_STILL);
    return false;
  }
  cDiagFaulted = false;
  Serial.println("Carriage driver reports no overtemperature or short now: DIAG fault cleared.");
  return true;
}

// Every loop() pass: both DIAG pins. Two GPIO reads; nothing blocks unless a fault was just confirmed.
static void diagLoop() {
  uint32_t nowMs = millis();
  uint32_t nowUs = micros();
  bool ota = otaActive.load();

  bool aEn = ENABLE_ARC_AXIS && arcMotorEnabled;
  bool aHigh = digitalRead(PIN_DIAG_ARC) == HIGH;
  if (aHigh && diag::benchLatch(ENABLE_ARC_AXIS, ARC_DIAG_WIRED, aEn)) diagSeenHigh[0] = true;
  if (diag::watch(arcDiag, diag::watched(ENABLE_ARC_AXIS, ARC_DIAG_WIRED, aEn, ota),
                  nowMs - arcEnabledAtMs, aHigh, nowUs)) {
    arcDiagFault();
  }

  bool cEn = ENABLE_CARRIAGE_AXIS && cMotorEnabled;
  bool cHigh = digitalRead(PIN_DIAG_CARRIAGE) == HIGH;
  if (cHigh && diag::benchLatch(ENABLE_CARRIAGE_AXIS, CARRIAGE_DIAG_WIRED, cEn)) diagSeenHigh[1] = true;
  if (diag::watch(carDiag, diag::watched(ENABLE_CARRIAGE_AXIS, CARRIAGE_DIAG_WIRED, cEn, ota),
                  nowMs - cEnabledAtMs, cHigh, nowUs)) {
    carriageDiagFault();
  }

  if (ENABLE_CARRIAGE_AXIS) serviceCarriageDiagRead();
}

// "not wired" (flag false), "ok", "FAULT", or "axis off" (ENABLE_*_AXIS false).
static const char *diagStateText(bool axisOn, bool wired, bool faulted) {
  if (!axisOn) return "axis off";
  if (faulted) return "FAULT";
  if (!wired) return "not wired";
  return "ok";
}
static const char *arcDiagStateText() { return diagStateText(ENABLE_ARC_AXIS, ARC_DIAG_WIRED, arcDiagFaulted); }
static const char *cDiagStateText() { return diagStateText(ENABLE_CARRIAGE_AXIS, CARRIAGE_DIAG_WIRED, cDiagFaulted); }
static const char *arcDiagFlagsText() {
  if (!arcDiagFaulted) return "";
  return arcDiagFlagsReady.load() ? arcDiagFlags : "reading the driver flags...";
}
static const char *cDiagFlagsText() {
  if (!cDiagFaulted) return "";
  return cDiagFlagsReady.load() ? cDiagFlags : "the driver flags are read once the arc is at rest...";
}

static void printDiagStatus() {
  Serial.println();
  Serial.printf("DIAG: arc (GPIO %d): %s%s%s   carriage (GPIO %d): %s%s%s\n",
                PIN_DIAG_ARC, arcDiagStateText(), arcDiagFaulted ? ", " : "", arcDiagFlagsText(),
                PIN_DIAG_CARRIAGE, cDiagStateText(), cDiagFaulted ? ", " : "", cDiagFlagsText());
  Serial.printf("  flags: ARC_DIAG_WIRED %s, CARRIAGE_DIAG_WIRED %s; confirm %lu us, arm %lu ms\n",
                ARC_DIAG_WIRED ? "true" : "false", CARRIAGE_DIAG_WIRED ? "true" : "false",
                (unsigned long)DIAG_CONFIRM_US, (unsigned long)DIAG_ARM_MS);
  Serial.printf("  bench: GPIO %d now %s, seen HIGH since boot: %s   GPIO %d now %s, seen HIGH since boot: %s\n",
                PIN_DIAG_ARC, digitalRead(PIN_DIAG_ARC) == HIGH ? "HIGH" : "LOW", diagSeenHigh[0] ? "yes" : "no",
                PIN_DIAG_CARRIAGE, digitalRead(PIN_DIAG_CARRIAGE) == HIGH ? "HIGH" : "LOW", diagSeenHigh[1] ? "yes" : "no");
  Serial.println("  (seen HIGH is latched only while that driver is disabled or its DIAG flag is false)");
}

// The DIAG fields of the status JSON (a fragment that starts with a comma, no closing brace).
static int diagJson(char *buf, size_t n) {
  return snprintf(buf, n,
           ",\"adiag\":\"%s\",\"adiagflags\":\"%s\",\"cdiag\":\"%s\",\"cdiagflags\":\"%s\","
           "\"darcpin\":%d,\"darcraw\":%d,\"darcseen\":%d,\"dcarpin\":%d,\"dcarraw\":%d,\"dcarseen\":%d",
           arcDiagStateText(), arcDiagFlagsText(), cDiagStateText(), cDiagFlagsText(),
           PIN_DIAG_ARC, digitalRead(PIN_DIAG_ARC) == HIGH ? 1 : 0, diagSeenHigh[0] ? 1 : 0,
           PIN_DIAG_CARRIAGE, digitalRead(PIN_DIAG_CARRIAGE) == HIGH ? 1 : 0, diagSeenHigh[1] ? 1 : 0);
}

// ======================= Radius profile (sketch 14) =======================
// The carriage follows a curve of the boom's progress during a boom RUN move (profile.h has the maths).
// profileLoop() runs after arcLoop() and carriageLoop() on every loop() pass and is the only code that
// starts a boom RUN on the profile's behalf. It never blocks.
//   START (doStart, mode not Off) -> profileRequestStart(): checks, then a carriage move to the start
//       radius (CP_PREPOS; from PARKED via C_ENABLING)                          phase POSITIONING
//   the carriage arrives (cArrived sets cPreposArrived) -> checks again, startRunLeg(), the carriage
//       switches to CP_FOLLOW (C_MOVING, follow acceleration)                   phase FOLLOWING
//   every PROFILE_UPDATE_MS: boom position -> p -> profile point -> moveTo() with a feed-forward speed
//   the boom arrives (S_READY) -> moveTo(end radius) as a normal CP_GOTO move   phase SETTLING
//       -> cArrived -> HOLDING -> PARKED (sketch 13)                            phase IDLE
// Anything else ends the run: the boom stops or leaves the RUN (the carriage decelerates and parks),
// or the carriage stops (STOP, sensor trip, fault: the boom carries on without the profile).
// Why moveTo() and not speed control (runForward/runBackward): every target sent is a POSITION inside
// Inner..Outer, so if loop() ever stalled the carriage would stop at most at the band edge, never at a
// sensor. The target is put beyond the braking distance at the commanded speed, so the speed command
// (feed-forward from the profile's slope x the boom's speed, plus a correction for the position error)
// sets the pace and the carriage does not stop-and-go between ticks. FastAccelStepper 2.0.1 re-plans a
// running move on each moveTo() and reverses (decelerate, then back) if the new target is behind
// (RampControl.cpp, RAMP_STATE_REVERSE). Only the speed is changed during the follow, never the
// acceleration (repo rule, sketches 11/12): it is set once, to CARRIAGE_FOLLOW_ACCEL_MAX, at the start.
// Sketch 15: to the live "Profile follower acceleration" (and the max speed and gain are the live settings),
// snapshotted when the follow starts; plus the brake ceiling (profile.h).
#if PROFILE_ENABLED

static const char PROFILE_NOTICE_CAL[] = "Radius profile: press Calibrate radius first, or set the profile to Off";
static const char PROFILE_NOTICE_BUSY[] = "Radius profile: the carriage is moving. Wait for it to park, or set the profile to Off";
static const char PROFILE_NOTICE_RANGE[] = "Radius profile: the carriage working range is too short for the profile";

// Settings from the page (not persisted). Radii in 1/100 mm from the IN sensor, as set (clamped to the
// working range when it is known; clamped again at START).
std::atomic<uint32_t> profileMode((uint32_t)profile::OFF);
std::atomic<int32_t> profileOuterC((int32_t)(PROFILE_OUTER_DEFAULT_MM * 100.0f + 0.5f));
std::atomic<int32_t> profileInnerC((int32_t)(PROFILE_INNER_DEFAULT_MM * 100.0f + 0.5f));

volatile PPhase pPhase = PP_IDLE;
// The run under way (written by loop() only; read by the web task for display).
profile::Mode pRunMode = profile::OFF;
float pRunOuter = 0.0f, pRunInner = 0.0f;
int32_t pBoomStart = 0, pBoomTarget = 0;
profile::Feasibility pRunFeas;
// Sketch 15: the live limits snapshotted when the follow begins (never changed during a run).
float pRunVMax = (float)CARRIAGE_SPEED_MAX;          // mm/s
float pRunAccel = CARRIAGE_FOLLOW_ACCEL_MAX;         // mm/s^2
float pRunGain = PROFILE_TRACK_GAIN_PER_S;           // per s
uint32_t pLastTickMs = 0;
volatile float pMaxErrMm = 0.0f;         // largest tracking error of the run under way
volatile float pLastMaxErrMm = -1.0f;    // of the last run (-1 = none yet)
volatile float pLastEndErrMm = -1.0f;    // carriage distance from the end radius when the boom stopped (-1 = n/a)
const char *volatile pLastOutcome = "";  // always a string literal, no quotes
// START refusals with numbers in them: two buffers, so the web task never reads one while it is written.
char pNoticeBuf[2][320];
int pNoticeIdx = 0;

static profile::Mode profileModeNow() {
  uint32_t m = profileMode.load();
  return profile::validMode((long)m) ? (profile::Mode)m : profile::OFF;
}
static bool profileWanted() { return profileModeNow() != profile::OFF; }
static bool profileIdleForCarriage() { return pPhase == PP_IDLE; }   // sketch 15
// Sketch 15: the live limits the feasibility check compares against (margin x max speed, margin x follow accel).
static float profileLimitSpeed() { return tune::toValue(tune::MARGIN, tv(tune::MARGIN)) * (float)tv(tune::CAR_SPEED_MAX); }
static float profileLimitAccel() { return tune::toValue(tune::MARGIN, tv(tune::MARGIN)) * (float)tv(tune::FOLLOW_ACCEL); }
static bool profileArmFinishing() { return pPhase == PP_SETTLING; }

// The carriage working range in mm (only meaningful while calibrated).
static float pRangeLo() { return carriage::stepsToMm(carriage::inPos()); }
static float pRangeHi() { return carriage::stepsToMm(carriage::outPos(cTravelSteps)); }
// Outer / Inner as they will be used: clamped to the working range (or as set, while not calibrated).
static profile::Pair profilePairNow() {
  float o = profileOuterC.load() / 100.0f, i = profileInnerC.load() / 100.0f;
  if (!cCalibrated) return profile::Pair{ o, i, true };
  return profile::clampPair(o, i, pRangeLo(), pRangeHi(), PROFILE_MIN_SPAN_MM);
}

static int32_t runTargetFor(Dir d) { return d == AWAY_FROM_HOME ? farPos() : homePos(); }   // as in startRunLeg()

// Feasibility of the NEXT START from where the boom is now, with the current speed, ramp and preset.
// Sketch 15: with the live limits and margin, and the boom speed START will really use (capped at the live top end).
static profile::Feasibility profileFeasNext(profile::Mode m, float spanMm) {
  int32_t pos = stepper->getCurrentPosition();
  int32_t target = runTargetFor(runDir);
  uint32_t hz = arcSpeedForMove(), rmp = rampTimeMs.load();
  return profile::feasibility(m, spanMm, (float)absI(target - pos), (float)hz, (float)accelFor(hz, rmp),
                              shakeDepthNow(), (float)arcMaxHzLive(), PROFILE_START_FRAC, PROFILE_END_FRAC,
                              profileLimitSpeed(), profileLimitAccel());
}

static void profileNotice(const char *fmt, float a, float b, float c, float d, float e, float f) {
  int k = pNoticeIdx ^ 1;
  snprintf(pNoticeBuf[k], sizeof(pNoticeBuf[k]), fmt, (double)a, (double)b, (double)c, (double)d, (double)e, (double)f);
  pNoticeIdx = k;
  notice = pNoticeBuf[k];
  Serial.printf("START refused: %s\n", pNoticeBuf[k]);
}
static void profileRefuse(const char *why) {
  notice = why;
  Serial.printf("START refused: %s\n", why);
}

// Sketch 15: Warn: START goes on, with the need, the limits and "the arm may lag the curve" on the page and serial.
static void profileWarn(const profile::Feasibility &f, float span, bool print) {
  int k = pNoticeIdx ^ 1;
  snprintf(pNoticeBuf[k], sizeof(pNoticeBuf[k]),
           "Radius profile WARNING: it needs %.0f mm/s and %.0f mm/s2 of the carriage, the limits are %.0f mm/s and %.0f mm/s2 "
           "(margin x the live settings). Started anyway (feasibility check: Warn): the arm may lag the curve. Largest span "
           "within the limits at this boom speed: %.1f mm (now %.1f mm).",
           (double)f.needSpeedMmps, (double)f.needAccelMmps2, (double)f.limitSpeedMmps, (double)f.limitAccelMmps2,
           (double)f.maxSpanMm, (double)span);
  pNoticeIdx = k;
  notice = pNoticeBuf[k];
  if (print) Serial.println(pNoticeBuf[k]);
}

// Checks for a profile START (also repeated just before the boom starts, with repeat = true). True = go.
// Sketch 15: the feasibility result is used according to the live "Profile feasibility check" setting
// (Refuse = sketch 14, Warn = go with a warning, Off = not checked).
static bool profileChecks(profile::Mode m, profile::Pair &pair, profile::Feasibility &f, bool repeat) {
  if (!cCalibrated) { profileRefuse(PROFILE_NOTICE_CAL); return false; }
  if (cState != C_PARKED && cState != C_HOLDING) { profileRefuse(PROFILE_NOTICE_BUSY); return false; }
  pair = profilePairNow();
  if (!pair.ok) { profileRefuse(PROFILE_NOTICE_RANGE); return false; }
  f = profileFeasNext(m, pair.outer - pair.inner);
  if (!f.valid) {
    profileRefuse("Radius profile: the boom is already at the end this START travels to. Press HOME, or set the profile to Off");
    return false;
  }
  profile::StartAnswer ans = profile::startAnswer((int)tv(tune::FEAS_MODE), f);
  if (ans == profile::StartAnswer::GoWarn) {
    profileWarn(f, pair.outer - pair.inner, !repeat);
    return true;
  }
  if (ans == profile::StartAnswer::Refuse) {
    profileNotice("Radius profile refused: it needs %.0f mm/s and %.0f mm/s2 of the carriage, the limits are %.0f mm/s and "
                  "%.0f mm/s2. At this boom speed the largest span is %.1f mm (now %.1f mm). Reduce the span or the boom "
                  "speed, choose a calmer handheld feel, or set the profile to Off",
                  f.needSpeedMmps, f.needAccelMmps2, f.limitSpeedMmps, f.limitAccelMmps2, f.maxSpanMm, pair.outer - pair.inner);
    return false;
  }
  return true;
}

static void profileEnd(const char *outcome) {
  if (pPhase == PP_FOLLOWING || pPhase == PP_SETTLING) pLastMaxErrMm = pMaxErrMm;
  pLastOutcome = outcome;
  pPhase = PP_IDLE;
  cPreposArrived = false;
  Serial.printf("RADIUS PROFILE: %s. Largest tracking error %.2f mm.\n", outcome, (double)pMaxErrMm);
}

// doStart() with a mode other than Off: the arc is calibrated, at rest (READY or HALTED) and not blocked by
// the carriage. Check, then move the carriage to the start radius; profileLoop() starts the boom.
static void profileRequestStart() {
  profile::Mode m = profileModeNow();
  profile::Pair pair;
  profile::Feasibility f;
  if (!profileChecks(m, pair, f, false)) return;
  pRunMode = m;
  pRunOuter = pair.outer;
  pRunInner = pair.inner;
  pRunFeas = f;
  pMaxErrMm = 0.0f;
  pLastEndErrMm = -1.0f;
  cPreposArrived = false;
  int32_t target = carriage::clampTarget(carriage::mmToSteps(profile::startRadius(m, pair.outer, pair.inner)), cTravelSteps);
  uint32_t hz = carriage::speedHz((float)cSpeedForMoveMmps());   // sketch 15: capped at the live max speed
  Serial.printf("RADIUS PROFILE: %s, Outer %.1f mm, Inner %.1f mm (from IN). Needs %.1f mm/s, %.0f mm/s2 (limits %.0f, %.0f); "
                "T_active %.2f s. Positioning the arm at %.1f mm first.\n",
                profile::MODE_NAMES[m], (double)pair.outer, (double)pair.inner, (double)f.needSpeedMmps,
                (double)f.needAccelMmps2, (double)f.limitSpeedMmps, (double)f.limitAccelMmps2, (double)f.tActiveS,
                (double)carriage::stepsToMm(target));
  cNotice = "";
  if (cState == C_PARKED) {
    cEnableThen(false, target, hz);
    cPendingPurpose = CP_PREPOS;
  } else {   // C_HOLDING: the motor is still on
    cStartGoto(target, hz, CP_PREPOS);
  }
  pPhase = PP_POSITIONING;
}

// The arm is at the start radius: check again (settings may have changed), then start the boom and the follow.
static void profileStartBoom() {
  if (!calibrated || !isStationaryState()) { profileEnd("not started: the boom is no longer at rest"); return; }
  profile::Pair pair;
  profile::Feasibility f;
  if (!profileChecks(pRunMode, pair, f, true)) { profileEnd("not started: the checks failed after positioning (see the message)"); return; }
  pRunFeas = f;   // the outer / inner snapshot from START is kept
  pBoomStart = stepper->getCurrentPosition();
  pBoomTarget = runTargetFor(runDir);
  startRunLeg(runDir);
  if (state != S_MOVING) { profileEnd("not started: the boom move was rejected"); return; }
  // The carriage is in C_HOLDING with its motor on and at rest: set the follow acceleration now (never again
  // during the follow), then follow.
  // Sketch 15: the live max speed, follow acceleration and gain, snapshotted here for the whole run.
  pRunVMax = carriage::stepsToMm((int32_t)cCapHz(tune::carriageMaxHz(tv(tune::CAR_SPEED_MAX))));
  if (pRunVMax > (float)tv(tune::CAR_SPEED_MAX)) pRunVMax = (float)tv(tune::CAR_SPEED_MAX);
  pRunAccel = (float)tv(tune::FOLLOW_ACCEL);
  pRunGain = tune::toValue(tune::TRACK_GAIN, tv(tune::TRACK_GAIN));
  cMoveAccel = carriage::accelStepsFor(pRunAccel);
  cMoveHz = carriage::speedHz(pRunVMax);
  cStatBegin("profile run", carriage::speedHz(PROFILE_FOLLOW_MIN_MMPS), cMoveAccel);
  cStatCur.maxErrMm = 0.0f;
  stepper2->setAcceleration(cMoveAccel);   // was CARRIAGE_FOLLOW_ACCEL_MAX x steps/mm
  stepper2->setSpeedInHz(carriage::speedHz(PROFILE_FOLLOW_MIN_MMPS));
  cBeginLeg(pRunMode == profile::IN_OUT ? C_TOWARD_OUT : C_TOWARD_IN);   // the first way it will move
  cPurpose = CP_FOLLOW;
  cMoveStartMs = millis();
  cState = C_MOVING;
  pMaxErrMm = 0.0f;
  pLastTickMs = millis() - PROFILE_UPDATE_MS;   // first update on this pass
  pPhase = PP_FOLLOWING;
  Serial.printf("RADIUS PROFILE: following, boom %ld -> %ld steps, carriage active from %.0f %% to %.0f %% of the move. "
                "Limits for this run: %.0f mm/s, %.0f mm/s2, gain %.1f per s.\n",
                (long)pBoomStart, (long)pBoomTarget, PROFILE_START_FRAC * 100.0, PROFILE_END_FRAC * 100.0,
                (double)pRunVMax, (double)pRunAccel, (double)pRunGain);
}

// One follow update.
static void profileFollowTick() {
  int32_t bpos = stepper->getCurrentPosition();
  float p = profile::progress(bpos, pBoomStart, pBoomTarget);
  float rDes = profile::radiusAt(pRunMode, pRunOuter, pRunInner, p);
  float dist = (float)(pBoomTarget - pBoomStart);
  float boomHz = (float)stepper->getCurrentSpeedInMilliHz(false) / 1000.0f;   // signed, from the ramp generator
  float dpdt = dist != 0.0f ? boomHz / dist : 0.0f;
  float vff = profile::slopeAt(pRunMode, pRunOuter, pRunInner, p) * dpdt;
  int32_t cpos = stepper2->getCurrentPosition();
  float posMm = carriage::stepsToMm(cpos);
  float err = fabsf(rDes - posMm);
  if (err > pMaxErrMm) pMaxErrMm = err;
  cStatCur.maxErrMm = pMaxErrMm;   // sketch 15
  // Sketch 15: the run's snapshot of the live limits (was the config.h constants), and the brake ceiling fed with
  // the carriage's current speed, so an over-limit profile (Warn / Off) can still always stop inside the band.
  float vNowMmps = carriage::stepsToMm(1) * (float)stepper2->getCurrentSpeedInMilliHz(false) / 1000.0f;
  profile::FollowCmd c = profile::followCommand(rDes, vff, posMm, pRunInner, pRunOuter, pRunGain,
                                                PROFILE_FOLLOW_MIN_MMPS, pRunVMax,
                                                pRunAccel, PROFILE_LEAD_BRAKING_FACTOR, vNowMmps, PROFILE_FOLLOW_LATENCY_S);
  int32_t target = carriage::clampTarget(carriage::mmToSteps(c.targetMm), cTravelSteps);
  if (target != cpos) {
    CDir d = target > cpos ? C_TOWARD_OUT : C_TOWARD_IN;
    if (d != cMoveDir) cBeginLeg(d);   // the sensor checks follow the direction of travel
  }
  uint32_t cmdHz = carriage::speedHz(c.speedMmps);
  if ((float)cmdHz > cStatCur.peakCmdHz) cStatCur.peakCmdHz = (float)cmdHz;   // sketch 15
  stepper2->setSpeedInHz(cmdHz);   // speed only: the acceleration is never changed here
  if (stepper2->moveTo(target) != MOVE_OK) {
    cFault("carriage moveTo() was rejected by FastAccelStepper during the radius profile");
  }
}

// The boom has arrived: send the carriage to the end radius as a normal move, then it holds and parks.
static void profileSettle() {
  float endR = profile::endRadius(pRunMode, pRunOuter, pRunInner);
  int32_t cpos = stepper2->getCurrentPosition();
  pLastEndErrMm = fabsf(endR - carriage::stepsToMm(cpos));
  int32_t target = carriage::clampTarget(carriage::mmToSteps(endR), cTravelSteps);
  if (target != cpos) cBeginLeg(target > cpos ? C_TOWARD_OUT : C_TOWARD_IN);
  // Speed only (acceleration unchanged). Sketch 15: the manual speed capped at this run's max speed.
  float settleMmps = (float)cSpeedForMoveMmps();
  if (settleMmps > pRunVMax) settleMmps = pRunVMax;
  uint32_t settleHz = carriage::speedHz(settleMmps);
  if ((float)settleHz > cStatCur.peakCmdHz) cStatCur.peakCmdHz = (float)settleHz;
  stepper2->setSpeedInHz(settleHz);
  if (stepper2->moveTo(target) != MOVE_OK) {
    cFault("carriage moveTo() was rejected by FastAccelStepper at the end of the radius profile");
    return;
  }
  cMoveStartMs = millis();
  cPurpose = CP_GOTO;   // cCheckMotion() -> cArrived() -> HOLDING -> PARKED, as in sketch 13
  pPhase = PP_SETTLING;
  Serial.printf("RADIUS PROFILE: the boom has arrived; the carriage was %.2f mm from the end radius %.1f mm. Settling.\n",
                (double)pLastEndErrMm, (double)endR);
}

// Why the carriage left the follow (it is no longer C_MOVING with CP_FOLLOW).
static const char *profileCarriageStopReason() {
  switch (cState) {
    case C_FAULT:    return "ended: carriage fault (the boom finished without the profile)";
    case C_STOPPING: return "ended: a carriage sensor tripped (the boom finished without the profile)";
    case C_HALTING:  return "ended: STOP (the carriage parks where it stopped)";
    case C_IDLE:     return "ended: STOP and DISABLE or RESET";
    case C_STOPPED:  return "ended: hard stop from serial";
    default:         return "ended: the carriage stopped following";
  }
}

static void profileLoop() {
  switch (pPhase) {
    case PP_POSITIONING:
      if (cPreposArrived && cState == C_HOLDING) {
        cPreposArrived = false;
        profileStartBoom();
      } else if (!(cState == C_ENABLING || (cState == C_MOVING && cPurpose == CP_PREPOS))) {
        profileEnd(cState == C_HALTING || cState == C_PARKED ? "cancelled while positioning the arm (STOP)"
                                                             : "cancelled while positioning the arm (carriage fault, trip or disable)");
      }
      break;

    case PP_FOLLOWING:
      if (!(cState == C_MOVING && cPurpose == CP_FOLLOW)) {   // STOP, trip or fault: the boom carries on
        profileEnd(profileCarriageStopReason());
        break;
      }
      if (!(state == S_MOVING && purpose == P_RUN)) {
        if (state == S_READY) {
          profileSettle();   // the boom arrived at the end of its RUN
        } else {             // the boom stopped (STOP, sensor trip, HOME, fault): the carriage stops too
          cBeginHalt();
          profileEnd("ended: the boom stopped before the end of its move (the carriage parks where it stopped)");
        }
        break;
      }
      if (millis() - pLastTickMs >= PROFILE_UPDATE_MS) {
        pLastTickMs = millis();
        profileFollowTick();
      }
      break;

    case PP_SETTLING:
      if (cState == C_MOVING && cPurpose == CP_GOTO) break;   // still settling
      profileEnd(cState == C_HOLDING || cState == C_PARKED ? "completed" : profileCarriageStopReason());
      break;

    default:
      break;
  }
}

// Status JSON fragment.
static int profileJson(char *buf, size_t n) {
  profile::Mode m = profileModeNow();
  profile::Pair pair = profilePairNow();
  PPhase ph = pPhase;
  profile::Feasibility f;
  bool haveF = false;
  if (ph != PP_IDLE) { f = pRunFeas; haveF = true; }
  else if (m != profile::OFF && cCalibrated && calibrated) { f = profileFeasNext(m, pair.outer - pair.inner); haveF = true; }
  char names[100];
  size_t nn = 0;
  for (int i = 0; i < profile::MODE_COUNT; i++) {
    nn += snprintf(names + nn, sizeof(names) - nn, "%s\"%s\"", i ? "," : "", profile::MODE_NAMES[i]);
  }
  bool cal = cCalibrated;
  return snprintf(buf, n,
           ",\"prof\":1,\"pmode\":%d,\"pmodes\":[%s],\"pouter\":%.1f,\"pinner\":%.1f,\"plo\":%.1f,\"phi\":%.1f,"
           "\"pminspan\":%.1f,\"pp0\":%.0f,\"pp1\":%.0f,\"pphase\":\"%s\",\"pfv\":%d,\"pok\":%d,\"pneedv\":%.1f,\"plimv\":%.1f,\"pneeda\":%.0f,"
           "\"plima\":%.0f,\"pmaxspan\":%.1f,\"prun\":%d,\"perr\":%.2f,\"plasterr\":%.2f,\"plastend\":%.2f,\"poutcome\":\"%s\"",
           (int)m, names, (double)pair.outer, (double)pair.inner,
           cal ? (double)pRangeLo() : 0.0, cal ? (double)pRangeHi() : (double)CARRIAGE_MAX_TRAVEL_MM,
           (double)PROFILE_MIN_SPAN_MM, (double)(PROFILE_START_FRAC * 100.0f), (double)(PROFILE_END_FRAC * 100.0f), PPHASE_NAMES[ph],
           haveF && f.valid ? 1 : 0, haveF && f.ok ? 1 : 0, haveF ? (double)f.needSpeedMmps : 0.0,
           (double)(haveF ? f.limitSpeedMmps : profileLimitSpeed()), haveF ? (double)f.needAccelMmps2 : 0.0,
           (double)(haveF ? f.limitAccelMmps2 : profileLimitAccel()), haveF ? (double)(f.maxSpanMm > 9999.0f ? 9999.0f : f.maxSpanMm) : 0.0,
           ph != PP_IDLE ? 1 : 0, (double)pMaxErrMm, (double)pLastMaxErrMm, (double)pLastEndErrMm, (const char *)pLastOutcome);
}

static void printProfileStatus() {
  profile::Mode m = profileModeNow();
  profile::Pair pair = profilePairNow();
  Serial.println();
  Serial.printf("RADIUS PROFILE: mode %s (%d)  Outer %.1f mm  Inner %.1f mm (from IN%s)  phase %s\n",
                profile::MODE_NAMES[m], (int)m, (double)pair.outer, (double)pair.inner,
                cCalibrated ? ", clamped to the working range" : ", carriage not calibrated", PPHASE_NAMES[pPhase]);
  if (m != profile::OFF && cCalibrated && calibrated && pPhase == PP_IDLE) {
    profile::Feasibility f = profileFeasNext(m, pair.outer - pair.inner);
    Serial.printf("  next START: needs %.1f mm/s (limit %.0f) and %.0f mm/s2 (limit %.0f), T_active %.2f s, boom acceleration in the window: %s -> %s, largest span %.1f mm\n",
                  (double)f.needSpeedMmps, (double)f.limitSpeedMmps, (double)f.needAccelMmps2, (double)f.limitAccelMmps2,
                  (double)f.tActiveS, f.boomAccelInWindow ? "yes" : "no", !f.valid ? "no move" : (f.ok ? "OK" : "REFUSED"),
                  (double)f.maxSpanMm);
  }
  Serial.printf("  tracking error: this run %.2f mm; last run %.2f mm (-1 = none), %.2f mm from the end radius when the boom stopped (-1 = n/a); outcome: %s\n",
                (double)pMaxErrMm, (double)pLastMaxErrMm, (double)pLastEndErrMm, (const char *)pLastOutcome);
}

// Serial 'p' (next mode) and 'q' (Off). The mode applies at the next START.
static void profileSerialMode(bool off) {
  uint32_t m = off ? 0 : (profileModeNow() + 1) % profile::MODE_COUNT;
  profileMode.store(m);
  Serial.printf("Radius profile: %s (applies at the next START)\n", profile::MODE_NAMES[m]);
}

#else
static bool profileIdleForCarriage() { return true; }   // sketch 15: no profile compiled
#endif  // PROFILE_ENABLED

// ======================= Live tuning (sketch 15) =======================
// The settings live in tuneVal[] (tune.h stored units). The web task validates and stores new values; loop()
// does everything that touches hardware or flash, and only while both motors are at rest:
//   - Save settings / Restore defaults (NVS): requested by the web task, done (or refused) by tuneLoop(), so a
//     flash write can never overlap a move that loop() starts.
//   - Motor currents: written over UART when the live value differs from the one last written, then read back.
//   - Driver flags: each driver's IOIN / GSTAT / DRV_STATUS read at most once per TUNE_DRIVER_POLL_MS.
// At most one UART job per loop() pass. Never while either motor moves, a radius profile runs or OTA runs.

Preferences prefs;
std::atomic<bool> tuneSaveRequested(false);
std::atomic<bool> tuneRestoreRequested(false);
std::atomic<int32_t> tuneSaved[tune::KEY_COUNT];   // what NVS holds (the defaults when nothing is stored)
volatile bool tuneStored = false;                  // NVS holds values with the current layout version
const char *volatile tuneMsg = "";                 // a string literal or one of tuneMsgBuf (no quotes in it)
// Two buffers for loop() ([0], [1]) and two for the web task ([2], [3]), so neither writes one the other may be reading.
char tuneMsgBuf[4][240];
int tuneMsgIdxLoop = 0, tuneMsgIdxWeb = 2;
// Driver flags readout: [0] = arc, [1] = carriage. Written by loop() only; text double-buffered.
volatile bool dfHave[2] = { false, false };
volatile bool dfOk[2] = { false, false };
volatile uint8_t dfGstat[2] = { 0, 0 };
volatile uint32_t dfDrv[2] = { 0, 0 };
volatile uint32_t dfAtMs[2] = { 0, 0 };
char dfText[2][2][200];
volatile int dfTextIdx[2] = { 0, 0 };
uint32_t tunePollMs = 0;
int tunePollNext = 0;

// fromLoop: true when called by loop() (the message is also printed), false from the web task.
static void tuneSetMsg(bool fromLoop, const char *fmt, ...) {
  int &idx = fromLoop ? tuneMsgIdxLoop : tuneMsgIdxWeb;
  int k = idx ^ 1;
  va_list ap;
  va_start(ap, fmt);
  vsnprintf(tuneMsgBuf[k], sizeof(tuneMsgBuf[k]), fmt, ap);
  va_end(ap);
  for (char *p = tuneMsgBuf[k]; *p; p++) if (*p == '"' || *p == '\\') *p = '\'';   // JSON-safe
  idx = k;
  tuneMsg = tuneMsgBuf[k];
  if (fromLoop) Serial.printf("TUNING: %s\n", tuneMsgBuf[k]);
}

// Both motors at rest, for flash writes (tune.h has the rule; axes switched off count as at rest).
static bool arcAtRestForTune() {
  if (!ENABLE_ARC_AXIS) return true;
  return !arcMoving() && !(stepper && stepper->isRunning());
}
static tune::Rest tuneRest() {
  return tune::flashWriteAnswer(otaActive.load(), arcAtRestForTune(), ENABLE_CARRIAGE_AXIS ? (CState)cState : C_IDLE,
                                ENABLE_CARRIAGE_AXIS && stepper2 && stepper2->isRunning(), profileIdleForCarriage());
}
static bool tuneUartOk() {
  return tune::uartAllowed(otaActive.load(), arcAtRestForTune(), ENABLE_CARRIAGE_AXIS ? (CState)cState : C_IDLE,
                           ENABLE_CARRIAGE_AXIS && stepper2 && stepper2->isRunning(), profileIdleForCarriage());
}
static bool tuneUnsaved() {
  for (int k = 0; k < tune::KEY_COUNT; k++) if (tuneVal[k].load() != tuneSaved[k].load()) return true;
  return false;
}

// At boot, before the drivers are configured (they use the current settings). Reading NVS is not a write.
static void tuneLoadAtBoot() {
  int32_t raw[tune::KEY_COUNT];
  bool have[tune::KEY_COUNT];
  bool haveVer = false;
  uint32_t ver = 0;
  for (int k = 0; k < tune::KEY_COUNT; k++) { raw[k] = 0; have[k] = false; }
  if (prefs.begin(TUNE_NVS_NAMESPACE, true)) {   // read-only; fails if the namespace was never written
    haveVer = prefs.isKey("ver");
    if (haveVer) ver = prefs.getUInt("ver", 0);
    for (int k = 0; k < tune::KEY_COUNT; k++) {
      have[k] = prefs.isKey(tune::DEFS[k].key);
      if (have[k]) raw[k] = prefs.getInt(tune::DEFS[k].key, 0);
    }
    prefs.end();
  }
  tune::Settings s;
  tune::LoadResult r = tune::load(haveVer, ver, raw, have, s);
  for (int k = 0; k < tune::KEY_COUNT; k++) { tuneVal[k].store(s.v[k]); tuneSaved[k].store(s.v[k]); }
  tuneStored = r.versionOk && r.used > 0;
  if (!haveVer) Serial.println("Tuning: no saved settings in NVS: sketch 14 defaults.");
  else if (!r.versionOk) Serial.printf("Tuning: saved settings have layout version %lu, not %lu: IGNORED, sketch 14 defaults.\n",
                                       (unsigned long)ver, (unsigned long)TUNE_LAYOUT_VERSION);
  else Serial.printf("Tuning: %d saved settings loaded from NVS (%d clamped to their TUNE ranges).\n", r.used, r.clamped);
}

static void tuneSaveNow() {
  tune::Rest r = tuneRest();
  if (r != tune::Rest::Ok) {
    tuneSetMsg(true, "Save refused: %s. Wait until both motors are at rest, then press Save settings again.", tune::restText(r));
    return;
  }
  bool ok = prefs.begin(TUNE_NVS_NAMESPACE, false);
  if (ok) {
    for (int k = 0; k < tune::KEY_COUNT; k++) ok = prefs.putInt(tune::DEFS[k].key, tuneVal[k].load()) == sizeof(int32_t) && ok;
    ok = prefs.putUInt("ver", TUNE_LAYOUT_VERSION) == sizeof(uint32_t) && ok;   // the version last: a cut-off save stays unused
    prefs.end();
  }
  if (!ok) {
    tuneSetMsg(true, "Save FAILED: NVS write error. The live settings are unchanged; the stored ones may be incomplete.");
    return;
  }
  for (int k = 0; k < tune::KEY_COUNT; k++) tuneSaved[k].store(tuneVal[k].load());
  tuneStored = true;
  tuneSetMsg(true, "Settings saved (they are loaded at the next boot).");
}

static void tuneRestoreNow() {
  tune::Rest r = tuneRest();
  if (r != tune::Rest::Ok) {
    tuneSetMsg(true, "Restore defaults refused: %s. Wait until both motors are at rest, then try again.", tune::restText(r));
    return;
  }
  bool ok = prefs.begin(TUNE_NVS_NAMESPACE, false);
  if (ok) {
    ok = prefs.clear();
    prefs.end();
  }
  for (int k = 0; k < tune::KEY_COUNT; k++) { tuneVal[k].store(tune::DEFS[k].def); tuneSaved[k].store(tune::DEFS[k].def); }
  tuneStored = false;
  if (cSpeedMmps.load() > (uint32_t)tv(tune::CAR_SPEED_MAX)) cSpeedMmps.store((uint32_t)tv(tune::CAR_SPEED_MAX));
  tuneSetMsg(true, ok ? "Defaults restored (sketch 14 values) and the stored settings cleared."
                      : "Defaults restored for now, but clearing NVS FAILED: the old values may load at the next boot.");
}

// Write a motor current over UART and read it back. True if the driver acknowledged the write (its IFCNT
// write counter moved, and the reads had no CRC error). Blocks for a few ms.
static bool tuneWriteCurrent(TMC2208Stepper &d, uint16_t mA, int32_t &readBack) {
  uint8_t before = d.IFCNT();
  bool okBefore = !d.CRCerror;
  d.rms_current(mA);
  uint8_t after = d.IFCNT();
  bool okAfter = !d.CRCerror;
  readBack = d.rms_current();
  return okBefore && okAfter && after != before;
}

// One UART job: a pending current first (arc, then carriage), else the next driver's flags if it is due.
static void tuneUartService() {
  if (!tuneUartOk()) return;
  if (ENABLE_ARC_AXIS && state != S_DRIVER_FAIL && tv(tune::ARC_CURRENT) != arcCurrentWritten) {
    int32_t want = tv(tune::ARC_CURRENT), rb = -1;
    bool ack = tuneWriteCurrent(driver, (uint16_t)want, rb);
    arcCurrentWritten = want;
    arcCurrentRead = rb;
    arcCurrentAck = ack;
    tuneSetMsg(true, "Arc motor current written: %ld mA, the driver reports %ld mA%s.", (long)want, (long)rb,
               ack ? "" : " (NO write acknowledged: check the UART)");
    return;
  }
  if (ENABLE_CARRIAGE_AXIS && driver2 && tv(tune::CAR_CURRENT) != cCurrentWritten) {
    int32_t want = tv(tune::CAR_CURRENT), rb = -1;
    bool ack = tuneWriteCurrent(*driver2, (uint16_t)want, rb);
    cCurrentWritten = want;
    cCurrentRead = rb;
    cCurrentAck = ack;
    tuneSetMsg(true, "Carriage motor current written: %ld mA, the driver reports %ld mA%s.", (long)want, (long)rb,
               ack ? "" : " (NO write acknowledged: check the UART)");
    return;
  }
  // Each driver at most once per TUNE_DRIVER_POLL_MS: alternate, one every half period.
  uint32_t now = millis();
  if (now - tunePollMs < TUNE_DRIVER_POLL_MS / 2) return;
  tunePollMs = now;
  int i = tunePollNext;
  tunePollNext ^= 1;
  TMC2208Stepper *d = nullptr;
  if (i == 0 && ENABLE_ARC_AXIS && state != S_DRIVER_FAIL) d = &driver;
  if (i == 1 && ENABLE_CARRIAGE_AXIS && driver2) d = driver2;
  if (!d) return;
  uint8_t g = 0;
  uint32_t v = 0;
  bool ok = readDriverFlags(*d, g, v);
  int k = dfTextIdx[i] ^ 1;
  diag::describe(ok, g, v, dfText[i][k], sizeof(dfText[i][k]) - 1);
  dfTextIdx[i] = k;
  dfOk[i] = ok;
  dfGstat[i] = g;
  dfDrv[i] = v;
  dfAtMs[i] = now;
  dfHave[i] = true;
}

// Keep the speed sliders inside the live top ends, but only between moves (loop() reads them when a move
// starts; changing legSpeedHz during an arc move would be a live speed change).
static void tuneClampSliders() {
  if (ENABLE_ARC_AXIS && arcAtRestForTune()) {
    uint32_t mx = arcMaxHzLive();
    if (legSpeedHz.load() > mx) legSpeedHz.store(mx);
  }
  uint32_t cmx = (uint32_t)tv(tune::CAR_SPEED_MAX);
  if (cSpeedMmps.load() > cmx) cSpeedMmps.store(cmx);   // read only when a carriage move starts
}

static void tuneLoop() {
  if (tuneSaveRequested.exchange(false)) tuneSaveNow();
  if (tuneRestoreRequested.exchange(false)) tuneRestoreNow();
  tuneClampSliders();
  tuneUartService();
}

// Highest temperature threshold the driver reports (0, 120, 143, 150 or 157 degrees C).
static int dfThreshold(uint32_t v) {
  if (v & diag::DRV_T157) return 157;
  if (v & diag::DRV_T150) return 150;
  if (v & diag::DRV_T143) return 143;
  if (v & diag::DRV_T120) return 120;
  return 0;
}
static const char *dfTextNow(int i) { return dfHave[i] ? dfText[i][dfTextIdx[i]] : ""; }

// Status JSON fragment (starts with a comma, no closing brace).
static int tuneJson(char *buf, size_t n) {
  size_t len = 0;
  int w = snprintf(buf, n, ",\"tv\":[");
  if (w < 0 || (size_t)w >= n) return -1;
  len = (size_t)w;
  for (int k = 0; k < tune::KEY_COUNT; k++) {
    w = snprintf(buf + len, n - len, "%s%ld", k ? "," : "", (long)tuneVal[k].load());
    if (w < 0 || (size_t)w >= n - len) return -1;
    len += (size_t)w;
  }
  tune::Rest r = tuneRest();
  bool cRun = cStatRunning;
  int li = cStatLastIdx;
  const CStat &L = cStatLast[li];
  const CStat &C = cStatCur;
  float spm = CARRIAGE_STEPS_PER_MM;
  uint32_t now = millis();
  w = snprintf(buf + len, n - len,
      "],\"tunsaved\":%d,\"tstored\":%d,\"tmsg\":\"%s\",\"trest\":%d,\"trestwhy\":\"%s\",\"tota\":%d,"
      "\"tamax\":%lu,\"talib\":%lu,\"tcmaxhz\":%lu,\"tclib\":%lu,"
      "\"tacw\":%ld,\"tacr\":%ld,\"taca\":%d,\"tccw\":%ld,\"tccr\":%ld,\"tcca\":%d,"
      "\"tdah\":%d,\"tdaok\":%d,\"tdaage\":%lu,\"tdaotpw\":%d,\"tdaot\":%d,\"tdat\":%d,\"tdacs\":%lu,\"tdatxt\":\"%s\","
      "\"tdch\":%d,\"tdcok\":%d,\"tdcage\":%lu,\"tdcotpw\":%d,\"tdcot\":%d,\"tdct\":%d,\"tdccs\":%lu,\"tdctxt\":\"%s\","
      "\"tsh\":%d,\"tsk\":\"%s\",\"tspk\":%.1f,\"tscmd\":%.1f,\"tsacc\":%.0f,\"tsacce\":%.0f,\"tserr\":%.2f,"
      "\"trn\":%d,\"trk\":\"%s\",\"trpk\":%.1f,\"trcmd\":%.1f,\"tracc\":%.0f,\"tracce\":%.0f,\"trerr\":%.2f,"
      "\"tck\":\"%s\",\"tckd\":%.2f,\"tckds\":%ld,\"tckt\":%.2f,\"tckl\":%d,\"tckw\":%.2f",
      tuneUnsaved() ? 1 : 0, tuneStored ? 1 : 0, (const char *)tuneMsg, r == tune::Rest::Ok ? 1 : 0, tune::restText(r),
      otaActive.load() ? 1 : 0,
      (unsigned long)arcMaxHzLive(), stepper ? (unsigned long)stepper->getMaxSpeedInHz() : 0UL,
      (unsigned long)tune::carriageMaxHz(tv(tune::CAR_SPEED_MAX)), stepper2 ? (unsigned long)stepper2->getMaxSpeedInHz() : 0UL,
      (long)arcCurrentWritten, (long)arcCurrentRead, arcCurrentAck ? 1 : 0,
      (long)cCurrentWritten, (long)cCurrentRead, cCurrentAck ? 1 : 0,
      dfHave[0] ? 1 : 0, dfOk[0] ? 1 : 0, dfHave[0] ? (unsigned long)((now - dfAtMs[0]) / 1000) : 0UL,
      (dfDrv[0] & diag::DRV_OTPW) ? 1 : 0, (dfDrv[0] & diag::DRV_OT) ? 1 : 0, dfThreshold(dfDrv[0]),
      (unsigned long)((dfDrv[0] >> 16) & 0x1F), dfTextNow(0),
      dfHave[1] ? 1 : 0, dfOk[1] ? 1 : 0, dfHave[1] ? (unsigned long)((now - dfAtMs[1]) / 1000) : 0UL,
      (dfDrv[1] & diag::DRV_OTPW) ? 1 : 0, (dfDrv[1] & diag::DRV_OT) ? 1 : 0, dfThreshold(dfDrv[1]),
      (unsigned long)((dfDrv[1] >> 16) & 0x1F), dfTextNow(1),
      cStatHaveLast ? 1 : 0, L.kind, (double)(L.peakHz / spm), (double)(L.peakCmdHz / spm), (double)(L.accelSet / spm),
      (double)(L.peakAccelEst / spm), (double)L.maxErrMm,
      cRun ? 1 : 0, cRun ? C.kind : "", (double)(C.peakHz / spm), (double)(C.peakCmdHz / spm), (double)(C.accelSet / spm),
      (double)(C.peakAccelEst / spm), (double)C.maxErrMm,
      CK_NAMES[ckState], (double)carriage::stepsToMm(ckDiffSteps), (long)ckDiffSteps, (double)carriage::stepsToMm(ckTripSteps),
      tune::stepsLost(ckDiffSteps) ? 1 : 0, (double)CARRIAGE_STEP_CHECK_WARN_MM);
  if (w < 0 || (size_t)w >= n - len) return -1;
  return (int)(len + (size_t)w);
}

static void printDriverFlagsLine(int i, const char *name) {
  if (!dfHave[i]) {
    Serial.printf("  %s driver flags: not read yet (read only while both motors are at rest)\n", name);
    return;
  }
  uint32_t v = dfDrv[i];
  Serial.printf("  %s driver flags (%lu s ago): %s  otpw %d, ot %d, highest threshold %d C, cs_actual %lu\n", name,
                (unsigned long)((millis() - dfAtMs[i]) / 1000), dfTextNow(i), (v & diag::DRV_OTPW) ? 1 : 0,
                (v & diag::DRV_OT) ? 1 : 0, dfThreshold(v), (unsigned long)((v >> 16) & 0x1F));
}

// '?' (readouts) and 't' (settings, readouts and the config.h lines).
static void printTuning(bool full) {
  Serial.println();
  Serial.printf("TUNING (sketch 15): %s%s\n", tuneStored ? "settings stored in NVS" : "nothing stored in NVS (defaults at boot)",
                tuneUnsaved() ? ", live settings NOT saved" : "");
  if (full) {
    for (int k = 0; k < tune::KEY_COUNT; k++) {
      const tune::Def &d = tune::DEFS[k];
      if (k == tune::FEAS_MODE) {
        Serial.printf("  %-34s %s   (default %s)\n", d.label, tune::FEAS_NAMES[tv(tune::FEAS_MODE)], tune::FEAS_NAMES[d.def]);
      } else {
        int dec = d.scale == 1 ? 0 : (d.scale == 100 ? 2 : 1);
        Serial.printf("  %-34s %.*f %s   (default %.*f, range %.*f to %.*f)\n", d.label, dec, (double)tune::toValue(k, tuneVal[k].load()),
                      d.unit, dec, (double)tune::toValue(k, d.def), dec, (double)tune::toValue(k, d.min), dec, (double)tune::toValue(k, d.max));
      }
    }
    Serial.printf("  arc speed slider top end %lu steps/s (FastAccelStepper allows %lu), carriage max %lu steps/s\n",
                  (unsigned long)arcMaxHzLive(), stepper ? (unsigned long)stepper->getMaxSpeedInHz() : 0UL,
                  (unsigned long)tune::carriageMaxHz(tv(tune::CAR_SPEED_MAX)));
  }
  Serial.printf("  currents: arc set %ld mA, written %ld, driver reports %ld%s; carriage set %ld mA, written %ld, driver reports %ld%s\n",
                (long)tv(tune::ARC_CURRENT), (long)arcCurrentWritten, (long)arcCurrentRead,
                tv(tune::ARC_CURRENT) != arcCurrentWritten ? " (PENDING: written when both motors are at rest)" : (arcCurrentAck ? "" : " (write NOT acknowledged)"),
                (long)tv(tune::CAR_CURRENT), (long)cCurrentWritten, (long)cCurrentRead,
                tv(tune::CAR_CURRENT) != cCurrentWritten ? " (PENDING)" : (cCurrentAck ? "" : " (write NOT acknowledged)"));
  if (ENABLE_ARC_AXIS) printDriverFlagsLine(0, "arc");
  if (ENABLE_CARRIAGE_AXIS) printDriverFlagsLine(1, "carriage");
  if (cStatHaveLast) {
    const CStat &L = cStatLast[cStatLastIdx];
    float spm = CARRIAGE_STEPS_PER_MM;
    Serial.printf("  last carriage move (%s): peak speed %.1f mm/s (sampled), peak speed command %.1f mm/s, acceleration setting %.0f mm/s2, "
                  "peak acceleration %.0f mm/s2 (estimated)", L.kind, (double)(L.peakHz / spm), (double)(L.peakCmdHz / spm),
                  (double)(L.accelSet / spm), (double)(L.peakAccelEst / spm));
    if (L.maxErrMm >= 0.0f) Serial.printf(", largest tracking error %.2f mm", (double)L.maxErrMm);
    Serial.println();
  }
  if (ckState != CK_NONE) {
    Serial.printf("  check carriage steps: %s", CK_NAMES[ckState]);
    if (ckState == CK_DONE) Serial.printf(", difference %ld steps = %.2f mm (%s)", (long)ckDiffSteps, (double)carriage::stepsToMm(ckDiffSteps),
                                          tune::stepsLost(ckDiffSteps) ? "STEPS LOST" : "no steps lost");
    Serial.println();
  }
  if (*(const char *)tuneMsg) Serial.printf("  last message: %s\n", (const char *)tuneMsg);
  if (full) {
    tune::Settings s;
    for (int k = 0; k < tune::KEY_COUNT; k++) s.v[k] = tuneVal[k].load();
    char buf[1400];
    if (tune::configText(s, buf, sizeof(buf)) > 0) {
      Serial.println("Settings for config.h:");
      Serial.print(buf);
    }
  }
}

// ---- Web ----

const char PAGE[] PROGMEM = R"rawliteral(
<!DOCTYPE html><html><head>
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>Boom (15)</title>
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
  .sec { margin: 2em auto 0; max-width: 480px; border-top: 3px solid #bbb; padding-top: 1em; }
  #cstop { display: block; width: 100%; font-size: 2.2em; padding: 0.8em 0.2em; background: #c62828; margin: 0.5em 0; }
  #ccal { display: block; width: 100%; font-size: 1.6em; padding: 0.7em 0.2em; background: #ef6c00; margin: 0.5em 0; }
  #cgo { display: block; width: 100%; font-size: 2em; padding: 0.7em 0.2em; background: #2a8a2a; }
  #crow, #cxtra { margin: 1em auto; display: flex; gap: 1em; }
  #crow button, #cxtra button { flex: 1; font-size: 1.6em; padding: 0.8em 0.2em; touch-action: manipulation; }
  #crow button { background: #1565c0; }
  #cres { background: #ef6c00; }
  #cdis { background: #212121; }
  #crval, #csval { font-size: 2em; }
  #cmsg { font-size: 1.3em; margin: 0.8em 0; min-height: 2.6em; }
  #cnotice { color: #b71c1c; margin: 0.5em 0; min-height: 1.4em; }
  #cinfo { color: #555; line-height: 1.5; }
  #dinfo { color: #555; line-height: 1.5; }
  #prow { display: flex; flex-wrap: wrap; gap: 0.5em; margin-top: 0.5em; }
  #prow button { flex: 1 1 40%; min-height: 56px; font-size: 1.2em; padding: 0.8em 0.1em; touch-action: manipulation; }
  #prow button.on { background: #6a1b9a; outline: 4px solid #38006b; font-weight: bold; }
  #prow button.on:disabled { background: #a58bb1; outline-color: #c3b3cb; }
  #poval, #pival { font-size: 2em; }
  #pnote { color: #b71c1c; margin: 0.5em 0; min-height: 1.4em; }
  #pfeas, #perr { margin: 0.6em 0; line-height: 1.5; }
  .pbad { color: #b71c1c; font-weight: bold; }
  .dfault { color: #b71c1c; font-weight: bold; }
  #ver { color: #777; font-size: 0.8em; line-height: 1.5; margin-top: 2em; white-space: pre-line; }
  #tunesec h3 { margin: 1.2em 0 0.2em; text-align: left; border-bottom: 1px solid #ddd; }
  .tval { font-size: 1.6em; }
  .tdef { color: #777; }
  .tinfo { color: #555; line-height: 1.5; margin: 0.4em 0; text-align: left; }
  .tfeas { display: flex; gap: 0.5em; margin-top: 0.5em; }
  .tfeas button { flex: 1; min-height: 56px; font-size: 1.2em; padding: 0.7em 0.1em; touch-action: manipulation; }
  .tfeas button.on { background: #37474f; outline: 4px solid #102027; font-weight: bold; }
  .tbig { display: block; width: 100%; font-size: 1.5em; padding: 0.8em 0.2em; margin: 0.5em 0; touch-action: manipulation; }
  #tcheck { background: #00796b; }
  #tsave { background: #2a8a2a; }
  #trestore { background: #ef6c00; }
  #tcfg { background: #455a64; }
  #trow { display: flex; gap: 1em; }
  #trow button { flex: 1; }
  #tnote { color: #555; margin: 0.5em 0; }
  #tmsg { color: #0d47a1; margin: 0.5em 0; min-height: 1.4em; }
  #tcfgtxt { width: 100%; font-family: monospace; font-size: 0.8em; display: none; }
  .tbad { color: #b71c1c; font-weight: bold; }
</style></head><body>
<h1>Boom (15, tuning)</h1>
<div id="arcsec">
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
</div>
<div id="carsec" class="sec" style="display:none">
  <h2>Radius (carriage)</h2>
  <div id="cmsg"></div>
  <button id="ccal" disabled>Calibrate radius</button>
  <button id="cstop">STOP (both axes)</button>
  <div class="sliderbox">
    <div>Radius target: <span id="crval">-</span> mm</div>
    <input id="cr" type="range" min="0" max="1" step="1" value="0" disabled>
  </div>
  <button id="cgo" disabled>GO</button>
  <div id="crow">
    <button id="cin" disabled>IN</button>
    <button id="cmid" disabled>MID</button>
    <button id="cout" disabled>OUT</button>
  </div>
  <div class="sliderbox">
    <div>Carriage speed: <span id="csval">-</span> mm/s</div>
    <input id="cs" type="range" min="1" max="2" step="1" value="1">
    <small>A speed change applies to the next move, not the one under way.</small>
  </div>
  <div id="cxtra" style="display:none">
    <button id="cres" disabled>RESET</button>
    <button id="cdis" disabled>STOP &amp; DISABLE</button>
  </div>
  <div id="cnotice"></div>
  <div id="cinfo"></div>
</div>
<div id="profsec" class="sec" style="display:none">
  <h2>Radius profile</h2>
  <div id="pnote"></div>
  <div id="prow"></div>
  <div class="sliderbox">
    <div>Outer: <span id="poval">-</span> mm from IN</div>
    <input id="po" type="range" min="0" max="1" step="1" value="0" disabled>
  </div>
  <div class="sliderbox">
    <div>Inner: <span id="pival">-</span> mm from IN</div>
    <input id="pin" type="range" min="0" max="1" step="1" value="0" disabled>
  </div>
  <div id="pfeas"></div>
  <div id="perr"></div>
  <small>During START moves only, the arm follows the boom's progress: it moves between <span id="pp0">-</span> % and <span id="pp1">-</span> % of the move,
  slowing with the boom's ramps, and finishes its last few mm just after the boom stops (START waits for it). Changes apply at the next START. Not saved: Off after a restart.</small>
</div>
<div id="diagsec" class="sec">
  <h2>Drivers (DIAG)</h2>
  <div id="dinfo">-</div>
</div>
<div id="tunesec" class="sec">
  <h2>Tuning</h2>
  <div id="tnote">Speed and acceleration settings take effect at the start of the next move, never during one.
  Motor currents are written to the drivers only when both motors are at rest. Greyed out while a move is running.
  Start low, raise one setting at a time, and run Check carriage steps after each change.</div>
  <div id="tmsg"></div>
  <h3>Carriage</h3>
  <div id="tg0"></div>
  <div id="tcinfo" class="tinfo"></div>
  <button id="tcheck" class="tbig" disabled>Check carriage steps</button>
  <div id="tckres" class="tinfo"></div>
  <h3>Radius profile</h3>
  <div id="tg1"></div>
  <div id="tpinfo" class="tinfo"></div>
  <h3>Arc</h3>
  <div id="tg2"></div>
  <div id="tainfo" class="tinfo"></div>
  <h3>Driver temperature and fault flags</h3>
  <div id="tdinfo" class="tinfo">-</div>
  <div id="trow">
    <button id="tsave" class="tbig" disabled>Save settings</button>
    <button id="trestore" class="tbig" disabled>Restore defaults</button>
  </div>
  <button id="tcfg" class="tbig">Settings for config.h</button>
  <textarea id="tcfgtxt" readonly rows="12"></textarea>
</div>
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
// Sketch 14: while the radius profile positions the arm before a START, the boom is still at rest
// but the START button is a STOP.
function positioning(s) { return s.prof === 1 && s.pphase === 'positioning'; }
function arcRunning(s) { return RUNNING.indexOf(s.state) >= 0 || positioning(s); }
function text(s) {
  if (positioning(s)) return 'Positioning the arm for the radius profile, then the boom starts. STOP cancels.';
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
  var running = arcRunning(s);
  var dead = DEAD.indexOf(s.state) >= 0;
  var at = s.state === 'READY' || s.state === 'HALTED';
  go.className = '';
  go.disabled = false;
  if (running) { go.textContent = 'STOP'; go.className = 'stop'; }
  else if (at && s.cal) { go.textContent = 'START'; go.className = 'start'; }
  else { go.textContent = s.state === 'HALTING' ? 'STOPPING...' : 'START'; go.disabled = true; }
  homeBtn.disabled = !(s.cal && CAN_HOME.indexOf(s.state) >= 0);
  resetBtn.disabled = dead;
  // Also usable while the arc is DISABLED or IDLE if the carriage motor is enabled or the carriage is parked.
  var carOn = s.car && (s.cen === 1 || s.cstate === 'PARKED');
  disableBtn.disabled = dead || ((s.state === 'DISABLED' || s.state === 'IDLE') && !carOn);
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
  renderCar(s);
  renderProf(s, fromPoll);
  renderDiag(s);
  renderTune(s);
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
      cmsg.textContent = 'No connection to the boom...';
      go.disabled = true; homeBtn.disabled = true; resetBtn.disabled = true; disableBtn.disabled = true;
      cgo.disabled = cin.disabled = cmid.disabled = cout.disabled = cres.disabled = cdis.disabled = ccal.disabled = true;
      profBtns.forEach(function (b) { b.disabled = true; });
      po.disabled = pin.disabled = true;
    });
}
function cmd(url) {
  go.disabled = true; homeBtn.disabled = true; resetBtn.disabled = true; disableBtn.disabled = true;
  fetch(url).then(poll, poll);
}
go.onclick = function () {
  if (!st) return;
  cmd(arcRunning(st) ? '/stop' : '/start');
};
homeBtn.onclick = function () { cmd('/home'); };
disableBtn.onclick = function () { cmd('/disable'); };
resetBtn.onclick = function () {
  var extra = st && st.car ? ' The radius axis is switched off and must be calibrated again (Calibrate radius).' : '';
  if (confirm('RESET: the boom will move slowly to both ends to find the boundaries again.' + extra + ' Continue?')) cmd('/reset');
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
// ---- Carriage section ----
var arcsec = document.getElementById('arcsec'), carsec = document.getElementById('carsec');
var cmsg = document.getElementById('cmsg'), cinfo = document.getElementById('cinfo');
var cr = document.getElementById('cr'), crv = document.getElementById('crval');
var cs = document.getElementById('cs'), csv = document.getElementById('csval');
var cgo = document.getElementById('cgo'), cin = document.getElementById('cin');
var cmid = document.getElementById('cmid'), cout = document.getElementById('cout');
var cstop = document.getElementById('cstop'), cres = document.getElementById('cres'), cdis = document.getElementById('cdis');
var ccal = document.getElementById('ccal');
var draggingCS = false, crTouched = false, cst = null;
var CDEAD = ['FAULT', 'STOPPED', 'DRIVER_FAIL'];
var CAN_CAL = ['IDLE', 'PARKED', 'HOLDING', 'FAULT', 'DRIVER_FAIL'];
var ARC_OFF = ['DISABLED', 'FAULT', 'DRIVER_FAIL', 'STOPPED'];
var ARC_BUSY = ['BOOT_WAIT', 'CAL_FAR', 'CAL_MEASURE', 'MOVING', 'STOPPING', 'HALTING'];
var CTEXT = {
  IDLE: 'Radius axis is off (motor disabled, not calibrated). Press Calibrate radius to use it.',
  ENABLING: 'Switching the motor on...',
  HALTING: 'Stopping...',
  HOLDING: 'At rest, holding briefly, then parking.',
  PARKED: 'Radius axis parked (motor off). Position kept.',
  STOPPING: 'A sensor tripped, stopping...',
  STOPPED: 'Hard-stopped from serial. Reset the board.',
  FAULT: 'Carriage FAULT. Carriage motor disabled.',
  DRIVER_FAIL: 'Carriage driver not answering. Carriage motor disabled.',
  CAL_OUT: 'Calibrating: seeking the OUT sensor...',
  CAL_MEASURE: 'Calibrating: measuring to the IN sensor...',
  MOVING: 'Moving...'
};
function ctext(s) {
  var t = CTEXT[s.cstate] || s.cstate;
  if (s.cstate === 'MOVING' && s.cpurpose === 'prepos') t = 'Positioning the arm for the radius profile...';
  if (s.cstate === 'MOVING' && s.cpurpose === 'follow') t = 'Following the boom (radius profile)...';
  if ((s.cstate === 'FAULT' || s.cstate === 'DRIVER_FAIL') && s.cfault) t += ' ' + s.cfault + '.';
  if (s.arc && (s.state === 'FAULT' || s.state === 'DRIVER_FAIL')) t += ' The arc axis has faulted: reset the board.';
  else if (s.cstate === 'FAULT' || s.cstate === 'DRIVER_FAIL') t += ' Press Calibrate radius to retry. The arc axis is not affected.';
  return t;
}
function renderCar(s) {
  arcsec.style.display = s.arc ? '' : 'none';
  carsec.style.display = s.car ? '' : 'none';
  if (!s.car) return;
  cst = s;
  var arcOff = s.arc && ARC_OFF.indexOf(s.state) >= 0;
  var arcBusy = s.arc && ARC_BUSY.indexOf(s.state) >= 0;
  var ready = s.ccal && (s.cstate === 'PARKED' || s.cstate === 'HOLDING') && !arcOff && (s.cconc || !arcBusy);
  var dead = CDEAD.indexOf(s.cstate) >= 0;
  cmsg.textContent = ctext(s);
  cgo.disabled = cin.disabled = cmid.disabled = cout.disabled = !ready;
  ccal.disabled = CAN_CAL.indexOf(s.cstate) < 0 || arcOff || arcBusy;
  cstop.disabled = s.cstate === 'STOPPED';
  cx.style.display = s.arc ? 'none' : 'flex';
  cres.disabled = s.cstate === 'STOPPED';
  cdis.disabled = dead || s.cstate === 'IDLE';
  var lo = Math.ceil(s.cr0 + s.clo), hi = Math.floor(s.cr0 + s.chi);
  cr.disabled = !(s.ccal && hi > lo);
  if (s.ccal && hi > lo) { cr.min = lo; cr.max = hi; }
  if (!crTouched && s.ccal) { cr.value = Math.round(s.cradius); crv.textContent = cr.value; }
  if (!s.ccal) crv.textContent = '-';
  cs.min = s.cmin; cs.max = s.cmax;
  if (!draggingCS) { cs.value = s.cspeed; csv.textContent = s.cspeed; }
  document.getElementById('cnotice').textContent = s.cnotice;
  var t = 'Position ' + s.cpos.toFixed(1) + ' mm from the IN sensor, radius ' + s.cradius.toFixed(1) + ' mm';
  if (s.ccal) t += '<br>Working range ' + s.clo.toFixed(1) + ' to ' + s.chi.toFixed(1) + ' mm from IN (radius ' +
    (s.cr0 + s.clo).toFixed(1) + ' to ' + (s.cr0 + s.chi).toFixed(1) + ' mm), measured travel ' + s.ctravel.toFixed(1) + ' mm';
  t += '<br>radius = ' + s.cr0.toFixed(1) + ' mm + position' +
    (s.cr0 === 0 ? ' (the offset RADIUS_AT_IN_END_MM is not measured yet, so the radius shown is just the position)' : '');
  t += '<br>Motor ' + (s.cen ? 'ENABLED' : 'off') + '. Sensors (raw): IN ' + (s.cinraw ? 'blocked' : 'clear') +
    ', OUT ' + (s.coutraw ? 'blocked' : 'clear') + (s.cen ? '' : ' (ignored while the motor is off)');
  if (!s.cconc) t += '<br>While one axis moves, commands for the other are refused.';
  t += '<br><small>Distances use a CALCULATED ' + s.cspm.toFixed(2) + ' steps/mm, not yet calibrated. Driver UART address ' + (s.caddr < 0 ? 'none' : s.caddr) + '.</small>';
  cinfo.innerHTML = t;
}
// ---- DIAG section: per driver "not wired" / "ok" / "FAULT" + flags, and the bench readout ----
function dline(name, pin, state, flags) {
  var d = document.createElement('div');
  d.appendChild(document.createTextNode(name + ' driver DIAG (GPIO ' + pin + '): '));
  var b = document.createElement('span');
  b.textContent = state;
  if (state === 'FAULT') b.className = 'dfault';
  d.appendChild(b);
  if (flags) d.appendChild(document.createTextNode(' - ' + flags));
  return d;
}
function renderDiag(s) {
  var el = document.getElementById('dinfo');
  el.textContent = '';
  el.appendChild(dline('Arc', s.darcpin, s.adiag, s.adiagflags));
  el.appendChild(dline('Carriage', s.dcarpin, s.cdiag, s.cdiagflags));
  var b = document.createElement('small');
  b.textContent = 'Bench: GPIO ' + s.darcpin + ' now ' + (s.darcraw ? 'HIGH' : 'LOW') + ', seen HIGH since boot: ' +
    (s.darcseen ? 'yes' : 'no') + ' | GPIO ' + s.dcarpin + ' now ' + (s.dcarraw ? 'HIGH' : 'LOW') +
    ', seen HIGH since boot: ' + (s.dcarseen ? 'yes' : 'no') +
    ' (latched only while that driver is disabled or its DIAG is not wired). DIAG is not an emergency stop.';
  var w = document.createElement('div');
  w.appendChild(b);
  el.appendChild(w);
}
var cx = document.getElementById('cxtra');
function ccmd(url) { fetch(url).then(poll, poll); }
cstop.onclick = function () { ccmd('/stop'); };
cin.onclick = function () { ccmd('/c/in'); };
cmid.onclick = function () { ccmd('/c/mid'); };
cout.onclick = function () { ccmd('/c/out'); };
cgo.onclick = function () {
  if (!cst) return;
  var mm = Math.round((Number(cr.value) - cst.cr0) * 10) / 10;
  crTouched = false;
  ccmd('/c/goto?mm=' + mm);
};
cres.onclick = function () {
  if (confirm('RESET: the radius axis is switched off and forgets its calibration (it does not move). Continue?')) ccmd('/reset');
};
ccal.onclick = function () {
  if (confirm('Calibrate radius: The camera will move to both ends of its travel. Continue?')) ccmd('/c/calibrate');
};
cdis.onclick = function () { ccmd('/disable'); };
cr.addEventListener('input', function () { crTouched = true; crv.textContent = cr.value; });
cs.addEventListener('pointerdown', function () { draggingCS = true; });
cs.addEventListener('input', function () { draggingCS = true; csv.textContent = cs.value; });
cs.addEventListener('change', function () {
  fetch('/c/speed?mmps=' + cs.value).then(function () { draggingCS = false; poll(); },
                                          function () { draggingCS = false; });
});
// ---- Radius profile (sketch 14) ----
var profsec = document.getElementById('profsec'), profRow = document.getElementById('prow');
var po = document.getElementById('po'), pov = document.getElementById('poval');
var pin = document.getElementById('pin'), piv = document.getElementById('pival');
var profBtns = [], profKey = '', pPending = null, pPendingUntil = 0, pPressId = 0;
var draggingPO = false, draggingPI = false;
function buildProf(s) {
  var key = JSON.stringify(s.pmodes);
  if (key === profKey) return;
  profKey = key;
  profRow.textContent = '';
  profBtns = [];
  s.pmodes.forEach(function (n, i) {
    var b = document.createElement('button');
    b.textContent = n;
    b.onclick = function () { pressProf(i); };
    profRow.appendChild(b);
    profBtns.push(b);
  });
}
// As for the handheld feel buttons: a pressed mode stays highlighted until the board confirms it (or 3 s).
function shownMode(s, fromPoll) {
  if (pPending !== null) {
    if (Date.now() > pPendingUntil) pPending = null;
    else if (s.pmode === pPending) { if (fromPoll) pPending = null; }
    else if (!fromPoll) pPending = null;
  }
  return pPending !== null ? pPending : s.pmode;
}
function paintProf(mode, s) {
  var off = !s.ccal;
  for (var i = 0; i < profBtns.length; i++) {
    profBtns[i].className = i === mode ? 'on' : '';
    profBtns[i].setAttribute('aria-pressed', i === mode ? 'true' : 'false');
    profBtns[i].disabled = off;
  }
}
function pressProf(i) {
  if (!st || !st.prof || !st.ccal) return;
  var id = ++pPressId;
  pPending = i; pPendingUntil = Date.now() + 3000;
  paintProf(i, st);
  fetch('/profile?mode=' + i).then(function (r) { return r.json(); })
    .then(function (s) { if (id === pPressId) render(s, false); })
    .catch(function () { if (id === pPressId) { pPending = null; poll(); } });
}
function renderProf(s, fromPoll) {
  profsec.style.display = s.prof ? '' : 'none';
  if (!s.prof) return;
  buildProf(s);
  paintProf(shownMode(s, fromPoll), s);
  document.getElementById('pp0').textContent = s.pp0;
  document.getElementById('pp1').textContent = s.pp1;
  var off = !s.ccal;
  // A START refused by the profile is shown here too (it is also the boom's notice, at the top).
  var refused = s.notice && s.notice.indexOf('Radius profile') === 0 ? s.notice : '';
  document.getElementById('pnote').textContent = off ?
    'Greyed out until the carriage is calibrated: press Calibrate radius first.' + (refused ? ' ' + refused : '') : refused;
  po.disabled = pin.disabled = off;
  po.min = pin.min = Math.ceil(s.plo); po.max = pin.max = Math.floor(s.phi);
  if (!draggingPO) { po.value = Math.round(s.pouter); pov.textContent = s.pouter.toFixed(1); }
  if (!draggingPI) { pin.value = Math.round(s.pinner); piv.textContent = s.pinner.toFixed(1); }
  var span = (s.pouter - s.pinner).toFixed(1);
  var f = document.getElementById('pfeas');
  var forWhat = s.prun ? 'this run' : 'the next START at the current speed, ramp and handheld feel';
  if (s.pmode === 0) f.textContent = 'Profile Off: START moves the boom only.';
  else if (off) f.textContent = 'Needed carriage speed: - (calibrate the carriage first).';
  else if (!s.pfv) f.textContent = 'Needed carriage speed: - (no boom move to check: the boom must be calibrated and not already at the end START goes to).';
  else {
    f.textContent = '';
    var a = document.createElement('div');
    a.textContent = 'Span ' + span + ' mm needs a peak carriage speed of ' + s.pneedv.toFixed(1) + ' mm/s (margin x live limit ' +
      s.plimv.toFixed(0) + ') and ' + s.pneeda + ' mm/s² (limit ' + s.plima + ') for ' + forWhat + '.';
    var b = document.createElement('div');
    var fm = feasMode(s);   // sketch 15: 0 Refuse, 1 Warn, 2 Off
    var big = ' Largest span within the limits at this boom speed: ' + s.pmaxspan.toFixed(1) + ' mm.';
    if (s.pok) b.textContent = 'OK.' + big;
    else if (fm === 0) { b.textContent = 'TOO FAST: START will be refused (feasibility check: Refuse).' + big; b.className = 'pbad'; }
    else { b.textContent = 'Over the limits: START is allowed (feasibility check: ' + (fm === 1 ? 'Warn' : 'Off') + '), the arm may lag the curve.' + big; b.className = 'pbad'; }
    f.appendChild(a); f.appendChild(b);
  }
  var e = document.getElementById('perr');
  var t;
  if (s.pphase === 'positioning') t = 'Positioning the arm...';
  else if (s.pphase === 'following' || s.pphase === 'settling') t = 'Largest tracking error so far: ' + s.perr.toFixed(2) + ' mm.';
  else if (s.plasterr < 0) t = 'Largest tracking error: no profile run yet.';
  else t = 'Last run: largest tracking error ' + s.plasterr.toFixed(2) + ' mm' +
    (s.plastend >= 0 ? ', ' + s.plastend.toFixed(2) + ' mm from the end radius when the boom stopped' : '') + '.';
  if (s.poutcome && s.pphase === 'idle') t += ' ' + s.poutcome.charAt(0).toUpperCase() + s.poutcome.slice(1) + '.';
  e.textContent = t;
}
po.addEventListener('pointerdown', function () { draggingPO = true; });
po.addEventListener('input', function () { draggingPO = true; pov.textContent = po.value; });
po.addEventListener('change', function () {
  fetch('/profile?outer=' + po.value).then(function () { draggingPO = false; poll(); }, function () { draggingPO = false; });
});
pin.addEventListener('pointerdown', function () { draggingPI = true; });
pin.addEventListener('input', function () { draggingPI = true; piv.textContent = pin.value; });
pin.addEventListener('change', function () {
  fetch('/profile?inner=' + pin.value).then(function () { draggingPI = false; poll(); }, function () { draggingPI = false; });
});
// ---- Tuning (sketch 15) ----
var tinfo = null, tRows = [], tFeasBtns = [], tDrag = {};
var tcheck = document.getElementById('tcheck'), tsave = document.getElementById('tsave');
var trestore = document.getElementById('trestore'), tcfg = document.getElementById('tcfg');
var tcfgtxt = document.getElementById('tcfgtxt'), tmsgEl = document.getElementById('tmsg');
var CBUSY = ['ENABLING', 'CAL_OUT', 'CAL_MEASURE', 'MOVING', 'STOPPING', 'HALTING'];
function tKey(name) {
  if (!tinfo) return -1;
  for (var i = 0; i < tinfo.keys.length; i++) if (tinfo.keys[i].k === name) return i;
  return -1;
}
function feasMode(s) { var i = tKey('feas'); return (i >= 0 && s.tv) ? s.tv[i] : 0; }
function tFmt(i, stored) {
  var d = tinfo.keys[i], v = stored / d.s;
  return d.s === 1 ? String(v) : v.toFixed(d.s === 100 ? 2 : 1);
}
function tSend(i, stored) {
  var d = tinfo.keys[i];
  fetch('/tune?key=' + d.k + '&value=' + (stored / d.s)).then(function (r) {
    if (r.ok) return r.json().then(function (s) { tDrag[i] = false; render(s, false); });
    return r.text().then(function (t) { tDrag[i] = false; tmsgEl.textContent = t; poll(); });
  }, function () { tDrag[i] = false; });
}
function buildTune() {
  fetch('/tune/info').then(function (r) { return r.json(); }).then(function (inf) {
    tinfo = inf;
    inf.keys.forEach(function (d, i) {
      var box = document.createElement('div');
      box.className = 'sliderbox';
      var lab = document.createElement('div');
      var val = document.createElement('span');
      val.className = 'tval';
      val.textContent = '-';
      var def = document.createElement('span');
      def.className = 'tdef';
      lab.appendChild(document.createTextNode(d.l + ': '));
      lab.appendChild(val);
      if (d.k === 'feas') {
        def.textContent = ' (sketch 14 default: ' + inf.feas[d.d] + ')';
        lab.appendChild(def);
        box.appendChild(lab);
        var row = document.createElement('div');
        row.className = 'tfeas';
        inf.feas.forEach(function (n, m) {
          var b = document.createElement('button');
          b.textContent = n;
          b.onclick = function () { tSend(i, m); };
          row.appendChild(b);
          tFeasBtns.push(b);
        });
        box.appendChild(row);
        tRows.push({ val: val, inp: null });
      } else {
        lab.appendChild(document.createTextNode(' ' + d.u + ' '));
        def.textContent = '(sketch 14 default ' + tFmt(i, d.d) + ')';
        lab.appendChild(def);
        var inp = document.createElement('input');
        inp.type = 'range'; inp.min = d.min; inp.max = d.max; inp.step = d.st; inp.value = d.d;
        inp.addEventListener('pointerdown', function () { tDrag[i] = true; });
        inp.addEventListener('input', function () { tDrag[i] = true; val.textContent = tFmt(i, Number(inp.value)); });
        inp.addEventListener('change', function () { tSend(i, Number(inp.value)); });
        var rng = document.createElement('small');
        rng.textContent = 'Range ' + tFmt(i, d.min) + ' to ' + tFmt(i, d.max) + ' ' + d.u + ' (first guesses).';
        box.appendChild(lab);
        box.appendChild(inp);
        box.appendChild(rng);
        tRows.push({ val: val, inp: inp });
      }
      document.getElementById('tg' + d.g).appendChild(box);
    });
    poll();
  }).catch(function () { setTimeout(buildTune, 3000); });
}
function cBusy(s) { return s.car && CBUSY.indexOf(s.cstate) >= 0; }
function mmps(x) { return x.toFixed(1) + ' mm/s'; }
function statText(k, pk, cmd, acc, acce, err) {
  var t = k + ': peak speed ' + mmps(pk) + ' (sampled), peak speed command ' + mmps(cmd) + ', acceleration setting ' +
    acc.toFixed(0) + ' mm/s², peak acceleration about ' + acce.toFixed(0) + ' mm/s² (estimated from the sampled speed)';
  if (err >= 0) t += ', largest tracking error ' + err.toFixed(2) + ' mm';
  return t + '.';
}
function curText(set, w, r, ack, axis) {
  var t = axis + ' current: set ' + set + ' mA';
  if (w !== set) t += ', PENDING (written when both motors are at rest; now ' + (w < 0 ? 'not written' : w + ' mA') + ')';
  else t += ', driver reports ' + r + ' mA' + (ack ? '' : ' (write NOT acknowledged: check the UART)');
  return t + '.';
}
function drvLine(name, h, ok, age, otpw, ot, thr, cs, txt) {
  var d = document.createElement('div');
  if (!h) { d.textContent = name + ': not read yet (read only while both motors are at rest, at most once a second).'; return d; }
  var warn = otpw || ot || thr > 0;
  var b = document.createElement('span');
  b.textContent = !ok ? 'UART read failed' : (ot ? 'OVERTEMPERATURE' : otpw ? 'pre-warning (otpw)' : thr ? 'above ' + thr + ' C' : 'cool (no temperature flag)');
  if (!ok || warn) b.className = 'tbad';
  d.appendChild(document.createTextNode(name + ' (' + age + ' s ago): '));
  d.appendChild(b);
  d.appendChild(document.createTextNode(ok ? '. cs_actual ' + cs + '. ' + txt : ''));
  return d;
}
function renderTune(s) {
  if (!tinfo || !s.tv) return;
  var busy = arcRunning(s) || cBusy(s) || (s.prof && s.pphase !== 'idle') || s.tota === 1;
  for (var i = 0; i < tRows.length; i++) {
    var r = tRows[i];
    if (r.inp) {
      r.inp.disabled = busy;
      if (!tDrag[i]) { r.inp.value = s.tv[i]; r.val.textContent = tFmt(i, s.tv[i]); }
    } else {
      r.val.textContent = tinfo.feas[s.tv[i]];
    }
  }
  var fm = feasMode(s);
  for (var j = 0; j < tFeasBtns.length; j++) { tFeasBtns[j].className = j === fm ? 'on' : ''; tFeasBtns[j].disabled = busy; }
  tmsgEl.textContent = s.tmsg;
  var spm = s.cspm || 1;
  var c = 'Max speed ' + s.tv[tKey('cspeedmax')] + ' mm/s = ' + s.tcmaxhz + ' steps/s (FastAccelStepper allows ' + s.tclib +
    '); the manual speed slider stops there. Seeks (calibration, Check carriage steps) stay at their fixed slow speed.<br>' +
    curText(s.tv[tKey('ccurrent')], s.tccw, s.tccr, s.tcca, 'Carriage') + '<br>';
  if (s.trn) c += 'This move: ' + statText(s.trk, s.trpk, s.trcmd, s.tracc, s.tracce, s.trerr) + '<br>';
  if (s.tsh) c += 'Last move: ' + statText(s.tsk, s.tspk, s.tscmd, s.tsacc, s.tsacce, s.tserr);
  else c += 'Last move: none yet.';
  document.getElementById('tcinfo').innerHTML = c;
  var ckOk = s.car && s.ccal && (s.cstate === 'PARKED' || s.cstate === 'HOLDING') && !(s.arc && (ARC_BUSY.indexOf(s.state) >= 0 || ARC_OFF.indexOf(s.state) >= 0)) &&
    !(s.prof && s.pphase !== 'idle') && !s.tota;
  tcheck.disabled = !ckOk;
  tcheck.style.display = s.car ? '' : 'none';
  var ck = document.getElementById('tckres');
  ck.textContent = '';
  if (s.tck === 'none') ck.textContent = 'Slow move to the IN sensor; reports how far the sensor was from where the firmware thought (position 0). More than ' + s.tckw + ' mm means steps were lost. Ends parked at the IN end.';
  else if (s.tck === 'running') ck.textContent = 'Checking: moving slowly to the IN sensor...';
  else if (s.tck === 'done') {
    var e = document.createElement('span');
    e.textContent = 'Difference ' + s.tckd.toFixed(2) + ' mm (' + s.tckds + ' steps): ' + (s.tckl ? 'STEPS LOST (more than ' + s.tckw + ' mm), or the IN sensor moved.' : 'no steps lost (within ' + s.tckw + ' mm).');
    if (s.tckl) e.className = 'tbad';
    ck.appendChild(e);
    ck.appendChild(document.createTextNode(' Sensor first seen at ' + s.tckt.toFixed(2) + ' mm.'));
  } else if (s.tck === 'cancelled') ck.textContent = 'Last check cancelled (STOP).';
  else ck.textContent = 'Last check FAILED: see the carriage message.';
  var p = 'The follower always keeps to the max speed and follower acceleration above and to Inner..Outer; a profile that needs more only makes the arm lag. ';
  p += s.plasterr < 0 ? 'No profile run yet.' : 'Last run: largest tracking error ' + s.plasterr.toFixed(2) + ' mm.';
  document.getElementById('tpinfo').textContent = s.prof ? p : 'The radius profile is not compiled (it needs both axes).';
  var sw = s.tv[tKey('sweep')] / 1000;
  document.getElementById('tainfo').innerHTML = 'Speed slider top end: ' + s.tamax + ' steps/s (180 deg in ' + sw.toFixed(1) +
    ' s at the shortest ramp, at the ESTIMATED steps/degree; FastAccelStepper allows ' + s.talib + ').<br>' +
    curText(s.tv[tKey('acurrent')], s.tacw, s.tacr, s.taca, 'Arc') + ' The arc driver has no heatsink.';
  var dd = document.getElementById('tdinfo');
  dd.textContent = '';
  if (s.arc) dd.appendChild(drvLine('Arc driver', s.tdah, s.tdaok, s.tdaage, s.tdaotpw, s.tdaot, s.tdat, s.tdacs, s.tdatxt));
  if (s.car) dd.appendChild(drvLine('Carriage driver', s.tdch, s.tdcok, s.tdcage, s.tdcotpw, s.tdcot, s.tdct, s.tdccs, s.tdctxt));
  tsave.disabled = !s.trest;
  tsave.textContent = s.tunsaved ? 'Save settings (unsaved changes)' : 'Save settings';
  trestore.disabled = !s.trest;
  if (!s.trest && s.trestwhy) tsave.title = trestore.title = 'Only with both motors at rest: ' + s.trestwhy;
}
function tFlash(url) {
  fetch(url).then(function (r) {
    if (r.ok) return r.json().then(function (s) { render(s, false); });
    return r.text().then(function (t) { tmsgEl.textContent = t; });
  }, function () {});
}
tsave.onclick = function () { tFlash('/tune/save'); };
trestore.onclick = function () {
  if (confirm('Restore defaults: every tuning setting goes back to the sketch 14 value and the saved settings are cleared. Continue?')) tFlash('/tune/restore');
};
tcheck.onclick = function () {
  if (confirm('Check carriage steps: the camera moves slowly to the IN end of its travel, then parks there. Continue?')) ccmd('/c/check');
};
tcfg.onclick = function () {
  fetch('/tune/config').then(function (r) { return r.text(); }).then(function (t) {
    tcfgtxt.style.display = 'block'; tcfgtxt.value = t; tcfgtxt.focus(); tcfgtxt.select();
  });
};
buildTune();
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
  int32_t pos = stepper ? stepper->getCurrentPosition() : 0;   // no arc stepper when ENABLE_ARC_AXIS is false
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
  // Sketch 15: static (only the web task calls this) and larger: the tuning fields were added (was 4000 on the stack).
  static char buf[7000];
  int len = snprintf(buf, sizeof(buf),
           "{\"state\":\"%s\",\"purpose\":\"%s\",\"cal\":%d,\"pos\":%ld,\"travel\":%ld,\"span\":%ld,"
           "\"speed\":%lu,\"min\":%lu,\"max\":%lu,\"spd\":%.2f,\"sweep\":%.0f,"
           "\"ramp\":%.2f,\"rampMs\":%lu,\"rampMin\":%lu,\"rampMax\":%lu,\"rampStep\":%lu,"
           "\"shake\":%lu,\"shakeNames\":[%s],\"shakePct\":[%s],"
           "\"home\":\"%s\",\"far\":\"%s\",\"next\":\"%s\","
           "\"count\":%ld,\"up\":%lu,\"fault\":\"%s\",\"notice\":\"%s\",\"arc\":%d,\"car\":%d",
           STATE_NAMES[state], PURPOSE_NAMES[purpose], cal ? 1 : 0,
           (long)(pos - homePos()), (long)travelSteps, cal ? (long)(farPos() - homePos()) : 0L,
           (unsigned long)arcSpeedForMove(), (unsigned long)LEG_SPEED_MIN_HZ,   // sketch 15: live top end (was LEG_SPEED_MAX_HZ)
           (unsigned long)arcMaxHzLive(), (double)STEPS_PER_DEGREE,
           (double)SWEEP_DEG, (double)(rmp / 1000.0), (unsigned long)rmp,
           (unsigned long)RAMP_TIME_MIN_MS, (unsigned long)RAMP_TIME_MAX_MS, (unsigned long)RAMP_STEP_MS,
           (unsigned long)shakeLevelNow(), shakeNames, shakePcts,
           endName(TOWARD_HOME), endName(AWAY_FROM_HOME), endName(runDir),
           countdown, millis() / 1000, (const char *)faultReason, (const char *)notice,
           ENABLE_ARC_AXIS ? 1 : 0, ENABLE_CARRIAGE_AXIS ? 1 : 0);
  if (len > 0 && (size_t)len < sizeof(buf)) {
    int more = carriageJson(buf + len, sizeof(buf) - len);   // empty when the carriage is switched off
    if (more < 0 || (size_t)more >= sizeof(buf) - len) len = -1; else len += more;
  }
  if (len > 0 && (size_t)len < sizeof(buf)) {
    int more = diagJson(buf + len, sizeof(buf) - len);   // both drivers' DIAG, always present
    if (more < 0 || (size_t)more >= sizeof(buf) - len) len = -1; else len += more;
  }
  if (len > 0 && (size_t)len < sizeof(buf)) {   // sketch 14: the radius profile ("prof":0 when it is not compiled)
#if PROFILE_ENABLED
    int more = profileJson(buf + len, sizeof(buf) - len);
#else
    int more = snprintf(buf + len, sizeof(buf) - len, ",\"prof\":0");
#endif
    if (more < 0 || (size_t)more >= sizeof(buf) - len) len = -1; else len += more;
  }
  if (len > 0 && (size_t)len < sizeof(buf)) {   // sketch 15: tuning settings and readouts
    int more = tuneJson(buf + len, sizeof(buf) - len);
    if (more < 0 || (size_t)more >= sizeof(buf) - len) len = -1; else len += more;
  }
  if (len > 0 && (size_t)len < sizeof(buf) - 1) {
    buf[len++] = '}';
    buf[len] = '\0';
  } else {
    len = -1;
  }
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
constexpr char SKETCH_NUMBER[]          = "15";
constexpr char ELEGANTOTA_VERSION_STR[] = "4.0.0";
constexpr char FASTACCEL_VERSION_STR[]  = "2.0.2";   // sketch 15: library.properties of the installed copy says 2.0.2 (2026-12-20)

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
static void handleStop()  { stopRequested.store(true); cStopRequested.store(true); sendStatus(); }   // both axes
static void handleHome()  { homeRequested.store(true);  sendStatus(); }
static void handleReset() { resetRequested.store(true); cResetRequested.store(true); sendStatus(); }
static void handleDisable() { disableRequested.store(true); cDisableRequested.store(true); sendStatus(); }   // both axes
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
  long mx = (long)arcMaxHzLive();   // sketch 15: the live top end (was LEG_SPEED_MAX_HZ)
  if (hz < (long)LEG_SPEED_MIN_HZ) hz = LEG_SPEED_MIN_HZ;
  if (hz > mx) hz = mx;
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
// ---- Carriage web handlers. Every parameter is validated: a bad one is an HTTP 400. ----
// GO / IN / MID / OUT while the radius axis is off (not calibrated, and not calibrating): answer
// 409 with the message, and show it on the page. Returns true if the request was refused.
static bool refuseCarriageMoveWhileOff() {
  if (cCalibrated || cMovingState()) return false;   // calibrated, or busy (the loop refuses that with its own message)
  cNotice = C_NOTICE_OFF;
  server.sendHeader("Cache-Control", "no-store");
  server.send(409, "text/plain", C_NOTICE_OFF);
  return true;
}
static void handleCarriageGoto() {   // /c/goto?mm=  position in mm from the IN sensor (the page converts radius to this)
  if (!server.hasArg("mm")) {
    server.send(400, "text/plain", "missing mm");
    return;
  }
  double mm;
  if (!carriage::parsePositionMm(server.arg("mm").c_str(), mm)) {
    server.send(400, "text/plain", "bad mm: a number from 0 to the carriage travel limit");
    return;
  }
  if (refuseCarriageMoveWhileOff()) return;
  cMoveReq.store((int32_t)(mm * 100.0 + 0.5));
  sendStatus();
}
static void handleCarriageSpeed() {   // /c/speed?mmps=  whole mm/s; applies to the NEXT move
  if (!server.hasArg("mmps")) {
    server.send(400, "text/plain", "missing mmps");
    return;
  }
  long v;
  if (!carriage::parseIntInRange(server.arg("mmps").c_str(), (long)CARRIAGE_SPEED_MIN, (long)tv(tune::CAR_SPEED_MAX), v)) {   // sketch 15: live max
    server.send(400, "text/plain", "bad mmps: a whole number within the slider range");
    return;
  }
  cSpeedMmps.store((uint32_t)v);
  sendStatus();
}
static void handleCarriageIn()  { if (!refuseCarriageMoveWhileOff()) { cMoveReq.store(C_REQ_IN);  sendStatus(); } }
static void handleCarriageMid() { if (!refuseCarriageMoveWhileOff()) { cMoveReq.store(C_REQ_MID); sendStatus(); } }
static void handleCarriageOut() { if (!refuseCarriageMoveWhileOff()) { cMoveReq.store(C_REQ_OUT); sendStatus(); } }
static void handleCarriageCalibrate() { cCalibrateRequested.store(true); sendStatus(); }   // /c/calibrate
static void handleCarriageCheck() { if (!refuseCarriageMoveWhileOff()) { cCheckRequested.store(true); sendStatus(); } }   // /c/check (sketch 15)

// ---- Sketch 15: tuning web handlers ----
static const char TUNE_OTA_REFUSED[] = "Settings changes are refused while an OTA update is in progress.";

// /tune?key=K&value=V  (V in display units: mm/s, mm/s2, mA, s, per s, 0/1/2, fraction). 400 if the key is unknown,
// or V is missing, not a number or out of range; 409 during OTA. A valid V is snapped to the slider step.
static void handleTune() {
  server.sendHeader("Cache-Control", "no-store");
  if (otaActive.load()) {
    server.send(409, "text/plain", TUNE_OTA_REFUSED);
    return;
  }
  if (!server.hasArg("key") || !server.hasArg("value")) {
    server.send(400, "text/plain", "missing key or value");
    return;
  }
  int k = tune::keyIndex(server.arg("key").c_str());
  if (k < 0) {
    server.send(400, "text/plain", "unknown key");
    return;
  }
  const tune::Def &d = tune::DEFS[k];
  int32_t v = 0;
  tune::Parse r = tune::parseValue(k, server.arg("value").c_str(), v);
  if (r != tune::Parse::Ok) {
    char msg[200];
    if (r == tune::Parse::NotNumber) snprintf(msg, sizeof msg, "bad value for %s: not a number", d.key);
    else if (r == tune::Parse::NotWhole) snprintf(msg, sizeof msg, "bad value for %s: a whole number (0 Refuse, 1 Warn, 2 Off)", d.key);
    else snprintf(msg, sizeof msg, "bad value for %s: out of range (%g to %g %s)", d.key, (double)tune::toValue(k, d.min),
                  (double)tune::toValue(k, d.max), d.unit);
    server.send(400, "text/plain", msg);
    return;
  }
  tuneVal[k].store(v);
  if (k == tune::CAR_SPEED_MAX && cSpeedMmps.load() > (uint32_t)v) cSpeedMmps.store((uint32_t)v);   // read only when a move starts
  const char *when = (k == tune::CAR_CURRENT || k == tune::ARC_CURRENT) ? "written to the driver when both motors are at rest"
                   : (k == tune::TRACK_GAIN || k == tune::FOLLOW_ACCEL || k == tune::FEAS_MODE || k == tune::MARGIN) ? "applies at the next START with a radius profile"
                   : "applies at the start of the next move";
  if (k == tune::FEAS_MODE) tuneSetMsg(false, "%s: %s (%s).", d.label, tune::FEAS_NAMES[v], when);
  else tuneSetMsg(false, "%s: %g %s (%s).", d.label, (double)tune::toValue(k, v), d.unit, when);
  sendStatus();
}
static void handleTuneInfo() {   // /tune/info: the table (fetched once by the page)
  static char buf[1400];
  int len = tune::infoJson(buf, sizeof(buf));
  server.sendHeader("Cache-Control", "no-store");
  if (len < 0) { server.send(500, "text/plain", "tune info too long"); return; }
  server.send(200, "application/json", buf);
}
static void handleTuneConfig() {   // /tune/config: "Settings for config.h"
  static char buf[1400];
  tune::Settings s;
  for (int k = 0; k < tune::KEY_COUNT; k++) s.v[k] = tuneVal[k].load();
  int len = tune::configText(s, buf, sizeof(buf));
  server.sendHeader("Cache-Control", "no-store");
  if (len < 0) { server.send(500, "text/plain", "config text too long"); return; }
  server.send(200, "text/plain", buf);
}
// Save / Restore: refused at once (409, with the reason) unless both motors are at rest; loop() checks again
// before it writes (it is the only code that starts moves, so the write cannot overlap one).
static bool tuneRefuseFlashNow(const char *what) {
  server.sendHeader("Cache-Control", "no-store");
  if (otaActive.load()) {
    server.send(409, "text/plain", TUNE_OTA_REFUSED);
    return true;
  }
  tune::Rest r = tuneRest();
  if (r == tune::Rest::Ok) return false;
  tuneSetMsg(false, "%s refused: %s. Wait until both motors are at rest.", what, tune::restText(r));
  server.send(409, "text/plain", (const char *)tuneMsg);
  return true;
}
static void handleTuneSave()    { if (!tuneRefuseFlashNow("Save")) { tuneSaveRequested.store(true); sendStatus(); } }
static void handleTuneRestore() { if (!tuneRefuseFlashNow("Restore defaults")) { tuneRestoreRequested.store(true); sendStatus(); } }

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

#if PROFILE_ENABLED
// /profile?mode=N (0 Off, 1 In then back out, 2 Start out go in, 3 Start in go out), /profile?outer=MM,
// /profile?inner=MM (mm from the IN sensor). Any combination in one request; all are validated first and
// nothing is changed if one is bad (HTTP 400). Applies at the next START, never to a run under way.
// Outer and Inner are clamped to the working range (when it is known) with Inner at least
// PROFILE_MIN_SPAN_MM below Outer: setting one pushes the other if needed.
static void handleProfile() {
  bool hasMode = server.hasArg("mode"), hasOuter = server.hasArg("outer"), hasInner = server.hasArg("inner");
  if (!hasMode && !hasOuter && !hasInner) {
    server.send(400, "text/plain", "missing mode, outer or inner");
    return;
  }
  long mode = 0;
  double outer = 0.0, inner = 0.0;
  if (hasMode && !carriage::parseIntInRange(server.arg("mode").c_str(), 0, profile::MODE_COUNT - 1, mode)) {
    server.send(400, "text/plain", "bad mode: a whole number from 0 to 3");
    return;
  }
  if (hasOuter && !carriage::parsePositionMm(server.arg("outer").c_str(), outer)) {
    server.send(400, "text/plain", "bad outer: a number in mm from 0 to the carriage travel limit");
    return;
  }
  if (hasInner && !carriage::parsePositionMm(server.arg("inner").c_str(), inner)) {
    server.send(400, "text/plain", "bad inner: a number in mm from 0 to the carriage travel limit");
    return;
  }
  if (hasMode) profileMode.store((uint32_t)mode);
  float lo = 0.0f, hi = CARRIAGE_MAX_TRAVEL_MM;
  if (cCalibrated) { lo = pRangeLo(); hi = pRangeHi(); }
  float o = profileOuterC.load() / 100.0f, i = profileInnerC.load() / 100.0f;
  if (hasOuter) {
    profile::Pair p = profile::setOuter((float)outer, i, lo, hi, PROFILE_MIN_SPAN_MM);
    o = p.outer; i = p.inner;
  }
  if (hasInner) {
    profile::Pair p = profile::setInner((float)inner, o, lo, hi, PROFILE_MIN_SPAN_MM);
    o = p.outer; i = p.inner;
  }
  if (hasOuter || hasInner) {
    profileOuterC.store((int32_t)lroundf(o * 100.0f));
    profileInnerC.store((int32_t)lroundf(i * 100.0f));
  }
  sendStatus();
}
#endif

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
  if (ENABLE_ARC_AXIS) {
    if (!safeState) return false;
    if (stepper && stepper->isRunning()) return false;
  }
  return carriageSafeForOta();   // BOTH motors must be stopped and disabled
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
               "OTA refused: a motor is moving or enabled (arc state: " +
               String(STATE_NAMES[state]) + ", carriage state: " + String(CSTATE_NAMES[cState]) +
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
  arcMotorEnabled = false;   // already false: OTA is only accepted with both motors disabled
  if (stepper2) stepper2->disableOutputs();
  if (ENABLE_CARRIAGE_AXIS) digitalWrite(PIN_EN2, HIGH);
  Serial.println("OTA update started (motors disabled).");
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

// '?' on the serial monitor: both axes.
static void printStatus() {
  if (ENABLE_ARC_AXIS) printArcStatus();
  if (ENABLE_CARRIAGE_AXIS) printCarriageStatus();
#if PROFILE_ENABLED
  printProfileStatus();
#endif
  printDiagStatus();
  printTuning(false);   // sketch 15: tuning readouts
}

// ---- Serial ----

static void handleChar(char c) {
  switch (c) {
    case 'g': startRequested.store(true); break;
    case 's': stopRequested.store(true); cStopRequested.store(true); break;   // STOP stops both axes
    case 'h': homeRequested.store(true); break;                                // arc only
    case 'r': resetRequested.store(true); cResetRequested.store(true); break;  // arc recalibrates, carriage -> off
    case 'c': if (ENABLE_CARRIAGE_AXIS) cCalibrateRequested.store(true); break; // Calibrate radius
    case 'd':
      if (ENABLE_ARC_AXIS) hardDisable();
      if (ENABLE_CARRIAGE_AXIS) cHardDisable();
      break;
    case 'i': cMoveReq.store(C_REQ_IN); break;
    case 'm': cMoveReq.store(C_REQ_MID); break;
    case 'o': cMoveReq.store(C_REQ_OUT); break;
#if PROFILE_ENABLED
    case 'p': profileSerialMode(false); break;   // radius profile: next mode (applies at the next START)
    case 'q': profileSerialMode(true); break;    // radius profile: Off
#endif
    case 'k': if (ENABLE_CARRIAGE_AXIS) cCheckRequested.store(true); break;   // sketch 15: Check carriage steps
    case 't': printTuning(true); break;                                       // sketch 15: settings + config.h lines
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
  // Keep the driver disabled from the very first moment. With ENABLE_ARC_AXIS false this also
  // keeps the arc driver disabled for good: EN is the only arc pin that is configured.
  pinMode(PIN_EN, OUTPUT);
  digitalWrite(PIN_EN, HIGH);
  // DIAG inputs: internal pull-downs on (the external 10k to GND is still required). Configured
  // whatever the flags say, for the bench readout; they act only once *_DIAG_WIRED is true.
  pinMode(PIN_DIAG_ARC, INPUT_PULLDOWN);
  pinMode(PIN_DIAG_CARRIAGE, INPUT_PULLDOWN);
  if (ENABLE_CARRIAGE_AXIS) {
    pinMode(PIN_EN2, OUTPUT);
    digitalWrite(PIN_EN2, HIGH);
    pinMode(PIN_STEP2, OUTPUT);
    digitalWrite(PIN_STEP2, LOW);
    pinMode(PIN_DIR2, OUTPUT);
    digitalWrite(PIN_DIR2, LOW);
    // Input-only pins: no internal pull-up exists, the sensor boards drive them.
    pinMode(PIN_LIMIT_IN, INPUT);
    pinMode(PIN_LIMIT_OUT, INPUT);
  }
  if (ENABLE_ARC_AXIS) {
    pinMode(PIN_STEP, OUTPUT);
    digitalWrite(PIN_STEP, LOW);
    pinMode(PIN_DIR, OUTPUT);
    digitalWrite(PIN_DIR, LOW);

    // Input-only pins: no internal pull-up exists, the sensor boards drive them.
    pinMode(PIN_LIMIT_CW, INPUT);
    pinMode(PIN_LIMIT_CCW, INPUT);
  }

  Serial.begin(115200);
  delay(500);
  Serial.println();
  Serial.println("=== 15 boom tuning (sketch 14 + live tuning settings: arc axis + carriage axis, radius profile, web boom) ===");
  tuneLoadAtBoot();   // sketch 15: before the drivers are configured (they use the live currents)

  bool driverOk = true;
  if (ENABLE_ARC_AXIS) driverOk = configureDriver();

  engine.init();   // once, for both axes
  if (!ENABLE_ARC_AXIS) {
    Serial.println("Arc axis DISABLED in config.h (ENABLE_ARC_AXIS false): its driver is held disabled (EN HIGH).");
  } else {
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

    Serial.printf("Motor %ld mA (live setting), %u microsteps, %ld steps/rev, ~%.1f steps/degree (ESTIMATE, display only)\n",
                  (long)tv(tune::ARC_CURRENT), MICROSTEPS, (long)STEPS_PER_REV, STEPS_PER_DEGREE);
    Serial.printf("Clockwise = DIR %s (CW_IS_DIR_HIGH). Home end: %s (%s sensor, GPIO %d), far end: %s (GPIO %d)\n",
                  CW_IS_DIR_HIGH ? "HIGH" : "LOW", HOME_AT_CW_END ? "CW" : "CCW",
                  homeLimit.name, homeLimit.pin, farLimit.name, farLimit.pin);
    Serial.printf("Seek %lu Hz, run speed %lu Hz (slider %lu to %lu Hz = %.1f s to %.1f s for %.0f deg), ramp %.2f s (slider %.2f to %.2f s)\n",
                  (unsigned long)SEEK_SPEED_HZ, (unsigned long)LEG_SPEED_DEFAULT_HZ,
                  (unsigned long)LEG_SPEED_MIN_HZ, (unsigned long)arcMaxHzLive(),
                  SWEEP_TIME_SLOWEST_S, tune::toValue(tune::SWEEP_FASTEST, tv(tune::SWEEP_FASTEST)), SWEEP_DEG,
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
  }
  printHelp();

  if (ENABLE_ARC_AXIS && !driverOk) {
    state = S_DRIVER_FAIL;
    Serial.println();
    Serial.println("Driver read-back FAILED: the motor will NOT be enabled. Fix the driver and reset.");
  }

  if (ENABLE_CARRIAGE_AXIS) carriageSetup();

  Serial.println();
  Serial.printf("DIAG inputs: arc GPIO %d (%s), carriage GPIO %d (%s). Confirm %lu us, arm %lu ms after enable.\n",
                PIN_DIAG_ARC, !ENABLE_ARC_AXIS ? "axis off: ignored" : ARC_DIAG_WIRED ? "WATCHED while enabled" : "not wired: ignored",
                PIN_DIAG_CARRIAGE, !ENABLE_CARRIAGE_AXIS ? "axis off: ignored" : CARRIAGE_DIAG_WIRED ? "WATCHED while enabled" : "not wired: ignored",
                (unsigned long)DIAG_CONFIRM_US, (unsigned long)DIAG_ARM_MS);
  Serial.printf("  raw levels now: GPIO %d %s, GPIO %d %s. DIAG is not an e-stop.\n",
                PIN_DIAG_ARC, digitalRead(PIN_DIAG_ARC) == HIGH ? "HIGH" : "LOW",
                PIN_DIAG_CARRIAGE, digitalRead(PIN_DIAG_CARRIAGE) == HIGH ? "HIGH" : "LOW");

#if PROFILE_ENABLED
  Serial.println();
  Serial.printf("Radius profile: Off after boot (not saved). Active from %.0f %% to %.0f %% of a RUN move, update every %lu ms, "
                "limits %.0f %% of %ld mm/s and of %ld mm/s2 (follow acceleration), feasibility check %s, min span %.0f mm "
                "(live settings, see 't').\n",
                PROFILE_START_FRAC * 100.0, PROFILE_END_FRAC * 100.0, (unsigned long)PROFILE_UPDATE_MS,
                (double)tv(tune::MARGIN), (long)tv(tune::CAR_SPEED_MAX), (long)tv(tune::FOLLOW_ACCEL),
                tune::FEAS_NAMES[tv(tune::FEAS_MODE)], (double)PROFILE_MIN_SPAN_MM);
#else
  Serial.println("Radius profile: not compiled (it needs both ENABLE_ARC_AXIS and ENABLE_CARRIAGE_AXIS).");
#endif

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
  if (ENABLE_CARRIAGE_AXIS) {
    server.on("/c/goto", handleCarriageGoto);
    server.on("/c/speed", handleCarriageSpeed);
    server.on("/c/in", handleCarriageIn);
    server.on("/c/mid", handleCarriageMid);
    server.on("/c/out", handleCarriageOut);
    server.on("/c/calibrate", handleCarriageCalibrate);
    server.on("/c/check", handleCarriageCheck);   // sketch 15
  }
  // Sketch 15: tuning
  server.on("/tune", handleTune);
  server.on("/tune/info", handleTuneInfo);
  server.on("/tune/config", handleTuneConfig);
  server.on("/tune/save", handleTuneSave);
  server.on("/tune/restore", handleTuneRestore);
#if PROFILE_ENABLED
  server.on("/profile", handleProfile);
#endif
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

  if (ENABLE_ARC_AXIS && state != S_DRIVER_FAIL) {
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

// The arc axis' part of loop(): sketch 12's loop() body, unchanged.
static void arcLoop() {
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

void loop() {
  while (Serial.available()) handleChar((char)Serial.read());

  // The limit sensors of BOTH axes are read on every pass, and nothing below blocks.
  if (ENABLE_ARC_AXIS) {
    updateLimit(cwLimit);
    updateLimit(ccwLimit);
  }
  if (ENABLE_CARRIAGE_AXIS) {
    updateLimit(inLimit);
    updateLimit(outLimit);
  }
  // Both DIAG pins, every pass (a confirmed fault stops that axis before its state machine runs).
  diagLoop();

  if (ENABLE_ARC_AXIS) arcLoop();
  if (ENABLE_CARRIAGE_AXIS) carriageLoop();
#if PROFILE_ENABLED
  profileLoop();   // sketch 14: does nothing unless a radius profile run is under way
#endif
  tuneLoop();      // sketch 15: save / restore, pending currents, driver flags (only with both motors at rest)
}
