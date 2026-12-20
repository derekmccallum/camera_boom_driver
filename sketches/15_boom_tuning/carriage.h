// carriage.h - pure maths for the carriage axis (mm and step conversions, clamping, speed and
// acceleration, input parsing) and compile-time sanity checks on the CARRIAGE_ values in config.h.
//
// Pure C++, no Arduino calls, so tools/carriage_sim can compile and test it on the host.
// UNTESTED on hardware. The values it works on are calculated or assumed, see config.h.
#pragma once
#include <stdint.h>
#include <stdlib.h>
#include <math.h>
#include "config.h"

// Carriage states. Defined here (not in the sketch) so tools/carriage_sim can test the state rules
// below. The carriage motor is switched on only for calibration and moves: it is DISABLED (EN2 HIGH)
// in C_DRIVER_FAIL, C_IDLE, C_PARKED, C_STOPPED and C_FAULT.
enum CState {
  C_DRIVER_FAIL,   // no driver answered (or read-back failed): motor disabled. Calibrate radius re-scans
  C_IDLE,          // the radius axis is off: not calibrated, motor disabled (the state after boot)
  C_ENABLING,      // driver just enabled: waiting CARRIAGE_ENABLE_SETTLE_MS before the first step
  C_CAL_OUT,       // calibration, slow: towards the OUT sensor
  C_CAL_MEASURE,   // calibration, slow: OUT sensor to IN sensor
  C_MOVING,        // a move to a target inside the working range (see cPurpose)
  C_STOPPING,      // forceStop issued at a sensor, waiting for the step queue to drain
  C_HALTING,       // user STOP: decelerating
  C_HOLDING,       // calibrated, at rest, motor enabled for CARRIAGE_HOLD_AFTER_MOVE_MS, then parks
  C_PARKED,        // calibrated, at rest, motor DISABLED, step position kept
  C_STOPPED,       // hard stop from serial 'd', disabled, terminal until board reset
  C_FAULT          // carriage fault, motor disabled. Calibrate radius clears it
};

namespace carriage {

// ---- State rules (pure, host-tested) ----
// The firmware has the carriage driver enabled in exactly these states.
inline bool motorOnState(CState s) {
  return s == C_ENABLING || s == C_CAL_OUT || s == C_CAL_MEASURE || s == C_MOVING ||
         s == C_STOPPING || s == C_HALTING || s == C_HOLDING;
}
// The carriage sensors are evaluated (trips, wrong limit, both blocked) only while the motor is
// driving the carriage. In every other state they may be unwired and float, so they are ignored.
inline bool sensorsWatched(CState s) {
  return s == C_CAL_OUT || s == C_CAL_MEASURE || s == C_MOVING || s == C_STOPPING || s == C_HALTING;
}
// Busy: about to step, calibrating, moving or stopping. Blocks arc moves, arc RESET and carriage commands.
inline bool busy(CState s) { return s == C_ENABLING || sensorsWatched(s); }
// OTA needs the carriage motor stopped and disabled (C_HOLDING is still enabled, so it does not count).
inline bool otaSafe(CState s) {
  return s == C_IDLE || s == C_PARKED || s == C_STOPPED || s == C_FAULT || s == C_DRIVER_FAIL;
}

// "Calibrate radius". arcBusy = the arc is calibrating, moving, stopping or counting down to its boot
// calibration; arcOff = the arc is DISABLED (STOP & DISABLE), FAULTED, hard-stopped or its driver failed.
enum class CalAnswer { Start, RescanThenStart, RefuseBusy, RefuseArcBusy, RefuseArcOff, RefuseStopped };
inline CalAnswer calibrateAnswer(CState s, bool arcBusy, bool arcOff) {
  if (s == C_STOPPED) return CalAnswer::RefuseStopped;
  if (arcOff) return CalAnswer::RefuseArcOff;
  if (busy(s)) return CalAnswer::RefuseBusy;
  if (arcBusy) return CalAnswer::RefuseArcBusy;   // calibration is always sequential, whatever CONCURRENT_AXES_ALLOWED
  if (s == C_DRIVER_FAIL) return CalAnswer::RescanThenStart;
  return CalAnswer::Start;   // C_IDLE, C_PARKED, C_HOLDING, C_FAULT
}

// GO / IN / MID / OUT.
enum class MoveAnswer { EnableThenMove, MoveNow, RefuseOff, RefuseBusy, RefuseArcBusy, RefuseArcOff };
inline MoveAnswer moveAnswer(CState s, bool calibrated, bool arcBusy, bool arcOff, bool concurrentAllowed) {
  if (arcOff) return MoveAnswer::RefuseArcOff;
  if (busy(s)) return MoveAnswer::RefuseBusy;
  if (!calibrated || (s != C_PARKED && s != C_HOLDING)) return MoveAnswer::RefuseOff;
  if (!concurrentAllowed && arcBusy) return MoveAnswer::RefuseArcBusy;
  return s == C_PARKED ? MoveAnswer::EnableThenMove : MoveAnswer::MoveNow;   // HOLDING: still enabled
}

// RESET (arc recalibration): refused while the carriage is busy; otherwise the carriage goes back to
// C_IDLE (uncalibrated, disabled), which also clears a carriage fault. No driver / hard stop stay as they are.
inline bool resetRefused(CState s) { return busy(s); }
inline CState stateAfterReset(CState s) {
  if (s == C_DRIVER_FAIL || s == C_STOPPED) return s;
  return C_IDLE;
}

// The carriage came to rest after a user STOP: STOP & DISABLE queued -> IDLE; calibrated -> hold, then
// park; a STOP during calibration (not yet calibrated) -> IDLE.
inline CState stateAfterHalt(bool disableQueued, bool calibrated) {
  if (disableQueued || !calibrated) return C_IDLE;
  return C_HOLDING;
}

// ---- Checks on the config.h values (compile-time) ----
constexpr int32_t kStepsPerRev = (int32_t)CARRIAGE_FULL_STEPS_REV * CARRIAGE_MICROSTEPS;
constexpr float kStepsPerMmCheck = (float)kStepsPerRev / (CARRIAGE_PULLEY_TEETH * CARRIAGE_BELT_PITCH_MM);

static_assert(CARRIAGE_STEPS_PER_MM > 1.0f && CARRIAGE_STEPS_PER_MM < 1000.0f, "CARRIAGE_STEPS_PER_MM looks wrong");
static_assert(CARRIAGE_STEPS_PER_MM == kStepsPerMmCheck, "CARRIAGE_STEPS_PER_MM no longer matches pulley, pitch and microsteps");
static_assert(CARRIAGE_SPEED_MIN >= 1 && CARRIAGE_SPEED_MIN <= CARRIAGE_SPEED_DEFAULT &&
              CARRIAGE_SPEED_DEFAULT <= CARRIAGE_SPEED_MAX,
              "need 1 <= CARRIAGE_SPEED_MIN <= CARRIAGE_SPEED_DEFAULT <= CARRIAGE_SPEED_MAX");
static_assert(CARRIAGE_SEEK_SPEED_MMPS >= 1.0f && CARRIAGE_SEEK_SPEED_MMPS <= (float)CARRIAGE_SPEED_MAX,
              "CARRIAGE_SEEK_SPEED_MMPS must be between 1 mm/s and CARRIAGE_SPEED_MAX");
// Sketch 15: was "CARRIAGE_SPEED_MAX x steps/mm < 20 kHz". The live max speed can go up to
// TUNE_CARRIAGE_SPEED_MAX_MAX, so that is what must stay below the step-rate cap.
static_assert(TUNE_CARRIAGE_SPEED_MAX_MAX * CARRIAGE_STEPS_PER_MM < (float)TUNE_STEP_RATE_CAP_HZ,
              "the top of the carriage max speed range would exceed TUNE_STEP_RATE_CAP_HZ");
static_assert(CARRIAGE_SPEED_MAX >= TUNE_CARRIAGE_SPEED_MAX_MIN && CARRIAGE_SPEED_MAX <= TUNE_CARRIAGE_SPEED_MAX_MAX,
              "the default CARRIAGE_SPEED_MAX must lie inside its TUNE range");
static_assert(CARRIAGE_SEEK_SPEED_MMPS <= (float)TUNE_CARRIAGE_SPEED_MAX_MAX, "the seek speed must fit the step-rate cap");
static_assert(CARRIAGE_STEP_CHECK_OVERTRAVEL_MM > 0.0f && CARRIAGE_STEP_CHECK_OVERTRAVEL_MM < CARRIAGE_MIN_TRAVEL_MM,
              "CARRIAGE_STEP_CHECK_OVERTRAVEL_MM must be positive and shorter than the minimum travel");
static_assert(CARRIAGE_STEP_CHECK_WARN_MM > 0.0f && CARRIAGE_STEP_CHECK_WARN_MM < CARRIAGE_STEP_CHECK_OVERTRAVEL_MM,
              "CARRIAGE_STEP_CHECK_WARN_MM must be positive and below the overtravel");
static_assert(CARRIAGE_RAMP_TIME_S >= 0.05f && CARRIAGE_RAMP_TIME_S <= 5.0f, "CARRIAGE_RAMP_TIME_S out of range");
static_assert(CARRIAGE_END_MARGIN_MM >= 1.0f, "the end margin must be at least 1 mm");
static_assert(CARRIAGE_MIN_TRAVEL_MM > 2.0f * CARRIAGE_END_MARGIN_MM,
              "CARRIAGE_MIN_TRAVEL_MM must leave a working range after the two end margins");
static_assert(CARRIAGE_MAX_TRAVEL_MM > CARRIAGE_MIN_TRAVEL_MM, "need CARRIAGE_MAX_TRAVEL_MM > CARRIAGE_MIN_TRAVEL_MM");
static_assert(CARRIAGE_MAX_SEEK_MM > CARRIAGE_MAX_TRAVEL_MM, "the seek limit must be longer than the longest allowed travel");
static_assert(CARRIAGE_LEAVE_MAX_MM > 0.0f && CARRIAGE_LEAVE_MAX_MM < CARRIAGE_MIN_TRAVEL_MM,
              "CARRIAGE_LEAVE_MAX_MM must be positive and shorter than the minimum travel");
static_assert(CARRIAGE_RMS_CURRENT_MA >= 100 && CARRIAGE_RMS_CURRENT_MA <= 2000, "CARRIAGE_RMS_CURRENT_MA out of range");
static_assert(CARRIAGE_UART_ADDR_MAX <= 3, "a TMC2209 has 4 UART addresses (0 to 3)");
static_assert(CARRIAGE_HOLD_AFTER_MOVE_MS <= 10000, "CARRIAGE_HOLD_AFTER_MOVE_MS looks wrong (more than 10 s)");
static_assert(CARRIAGE_ENABLE_SETTLE_MS >= 1 && CARRIAGE_ENABLE_SETTLE_MS <= 1000,
              "CARRIAGE_ENABLE_SETTLE_MS must be 1 to 1000 ms");

// ---- Conversions ----
inline int32_t mmToSteps(float mm) {
  float s = mm * CARRIAGE_STEPS_PER_MM;
  return (int32_t)(s >= 0.0f ? s + 0.5f : s - 0.5f);
}
inline float stepsToMm(int32_t steps) { return (float)steps / CARRIAGE_STEPS_PER_MM; }

// Radius from the pole axis for a position (mm from the IN sensor), and back.
inline float radiusMm(float posMm) { return RADIUS_AT_IN_END_MM + posMm; }
inline float positionForRadiusMm(float radius) { return radius - RADIUS_AT_IN_END_MM; }

// ---- Speed and acceleration (steps/s and steps/s^2) ----
inline uint32_t speedMmpsClamp(long v) {
  if (v < (long)CARRIAGE_SPEED_MIN) return CARRIAGE_SPEED_MIN;
  if (v > (long)CARRIAGE_SPEED_MAX) return CARRIAGE_SPEED_MAX;
  return (uint32_t)v;
}
inline uint32_t speedHz(float mmps) {
  uint32_t hz = (uint32_t)(mmps * CARRIAGE_STEPS_PER_MM + 0.5f);
  return hz < 1 ? 1 : hz;
}
// Sketch 15: the live max speed (mm/s) instead of CARRIAGE_SPEED_MAX.
inline uint32_t speedMmpsClampTo(long v, uint32_t maxMmps) {
  if (maxMmps < CARRIAGE_SPEED_MIN) maxMmps = CARRIAGE_SPEED_MIN;
  if (v < (long)CARRIAGE_SPEED_MIN) return CARRIAGE_SPEED_MIN;
  if (v > (long)maxMmps) return maxMmps;
  return (uint32_t)v;
}
// Sketch 15: acceleration in steps/s^2 for an acceleration in mm/s^2 (manual moves and the follower).
inline uint32_t accelStepsFor(float mmps2) {
  float a = mmps2 * CARRIAGE_STEPS_PER_MM + 0.5f;
  return a < 1.0f ? 1 : (uint32_t)a;
}
// Sketch 15: time in seconds for a move of `steps` at cruise speed hz and acceleration accel (steps/s^2).
inline float moveSecondsAccel(float steps, uint32_t hz, uint32_t accel) {
  float v = (float)hz, a = (float)(accel < 1 ? 1 : accel);
  if (steps < 0.0f) steps = -steps;
  if (steps >= v * v / a) return steps / v + v / a;
  return 2.0f * sqrtf(steps / a);
}
// Sketch 15: the peak speed (steps/s) a move of `steps` reaches: the cruise speed, or less if it is too
// short to reach it (triangle).
inline float peakSpeedFor(float steps, uint32_t hz, uint32_t accel) {
  if (steps < 0.0f) steps = -steps;
  float tri = sqrtf(steps * (float)accel);
  return tri < (float)hz ? tri : (float)hz;
}

// Seeks (calibration, the back-off to the IN end, Check carriage steps): acceleration for a move at cruise
// speed hz: it ramps up (and down) in CARRIAGE_RAMP_TIME_S. (Sketch 14 used this for every carriage move.)
inline uint32_t accelFor(uint32_t hz) {
  uint32_t a = (uint32_t)((float)hz / CARRIAGE_RAMP_TIME_S);
  return a < 1 ? 1 : a;
}
// Time in seconds for a move of `steps` at cruise speed hz (trapezoid, or triangle when short).
inline float moveSeconds(float steps, uint32_t hz) {
  float v = (float)hz;
  if (steps < 0.0f) steps = -steps;
  if (steps >= v * CARRIAGE_RAMP_TIME_S) return steps / v + CARRIAGE_RAMP_TIME_S;
  return 2.0f * sqrtf(steps * CARRIAGE_RAMP_TIME_S / v);
}

// ---- Working range, in steps from the IN sensor ----
inline int32_t marginSteps() { return mmToSteps(CARRIAGE_END_MARGIN_MM); }
inline int32_t inPos() { return marginSteps(); }
inline int32_t outPos(int32_t travelSteps) { return travelSteps - marginSteps(); }
inline bool travelOk(int32_t travelSteps) {
  return travelSteps >= mmToSteps(CARRIAGE_MIN_TRAVEL_MM) && travelSteps <= mmToSteps(CARRIAGE_MAX_TRAVEL_MM);
}
inline int32_t clampTarget(int32_t target, int32_t travelSteps) {
  int32_t lo = inPos(), hi = outPos(travelSteps);
  if (target < lo) return lo;
  if (target > hi) return hi;
  return target;
}
inline int32_t midPos(int32_t travelSteps) { return (inPos() + outPos(travelSteps)) / 2; }

// ---- Input parsing (web parameters) ----
// Whole string must be a finite number (leading and trailing spaces allowed). Rejects empty
// strings, "abc", "12abc", "nan" and "inf".
inline bool parseNumber(const char *s, double &out) {
  if (!s) return false;
  while (*s == ' ' || *s == '\t') s++;
  if (*s == '\0') return false;
  char *end = nullptr;
  double v = strtod(s, &end);
  if (end == s) return false;
  while (*end == ' ' || *end == '\t') end++;
  if (*end != '\0') return false;
  if (!(v == v) || v > 1e12 || v < -1e12) return false;   // NaN, infinity or absurd
  out = v;
  return true;
}
// A whole number in [lo, hi]. Rejects a fractional value such as "30.5".
inline bool parseIntInRange(const char *s, long lo, long hi, long &out) {
  double v;
  if (!parseNumber(s, v)) return false;
  if (v != floor(v)) return false;
  if (v < (double)lo || v > (double)hi) return false;
  out = (long)v;
  return true;
}
// A position in mm in [0, CARRIAGE_MAX_TRAVEL_MM]. (Inside that, the sketch clamps to the working range.)
inline bool parsePositionMm(const char *s, double &out) {
  double v;
  if (!parseNumber(s, v)) return false;
  if (v < 0.0 || v > (double)CARRIAGE_MAX_TRAVEL_MM) return false;
  out = v;
  return true;
}

}  // namespace carriage
