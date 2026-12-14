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

namespace carriage {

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
static_assert(CARRIAGE_SPEED_MAX * CARRIAGE_STEPS_PER_MM < 20000.0f,
              "the top carriage speed would exceed 20 kHz of step pulses");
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
// Acceleration for a move at cruise speed hz: it ramps up (and down) in CARRIAGE_RAMP_TIME_S.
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
