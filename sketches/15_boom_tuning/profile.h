// profile.h - "Radius profile": the carriage (arm radius) follows a smooth curve of the boom's progress
// during a boom RUN move. Pure maths: the shapes, their slopes, the feasibility check, the Outer / Inner
// clamping and the follower's per-tick command.
//
// Pure C++, no Arduino calls, so tools/profile_sim can compile and test it on the host.
// UNTESTED on hardware. Every PROFILE_ value in config.h is a first guess.
//
// Units: carriage radii in mm from the IN sensor (the carriage position, the same units as the page's
// radius target while RADIUS_AT_IN_END_MM is 0); boom distances in steps, boom speeds in steps/s.
//
// Shapes, as a function of the boom's progress p (0..1 = fraction of the RUN move's distance done):
//   u = (p - p0) / (p1 - p0), clamped to 0..1, p0 = PROFILE_START_FRAC, p1 = PROFILE_END_FRAC
//   In then back out  (DIP):    r = Outer - (Outer - Inner) * (1 - cos(2 pi u)) / 2
//   Start out, go in  (OUT_IN): r = Outer - (Outer - Inner) * (1 - cos(pi u)) / 2
//   Start in, go out  (IN_OUT): r = Inner + (Outer - Inner) * (1 - cos(pi u)) / 2
// Before p0 the carriage holds the start radius, after p1 the end radius. With config.h's p0 = 0 and
// p1 = 1 (the whole move) u = p and there is no hold: the arm starts and finishes with the boom.
#pragma once
#include <stdint.h>
#include <math.h>
#include "config.h"

namespace profile {

enum Mode : uint8_t { OFF = 0, DIP = 1, OUT_IN = 2, IN_OUT = 3 };
constexpr int MODE_COUNT = 4;
// Page and serial names, in Mode order. JSON-safe (no quote or backslash).
constexpr const char *const MODE_NAMES[MODE_COUNT] = { "Off", "In then back out", "Start out, go in", "Start in, go out" };

constexpr float kPi = 3.14159265358979f;

// ---- Checks on the config.h values (compile-time) ----
// START = 0 and END = 1 are allowed (the whole move); the feasibility check below stays an upper bound
// for any window, including one that contains the boom's ramps.
static_assert(PROFILE_START_FRAC >= 0.0f && PROFILE_START_FRAC < PROFILE_END_FRAC && PROFILE_END_FRAC <= 1.0f,
              "need 0 <= PROFILE_START_FRAC < PROFILE_END_FRAC <= 1");
static_assert(PROFILE_END_FRAC - PROFILE_START_FRAC >= 0.2f, "the active part of the move must be at least 20 % of it");
static_assert(PROFILE_MIN_SPAN_MM >= 1.0f, "PROFILE_MIN_SPAN_MM must be at least 1 mm");
static_assert(PROFILE_MIN_SPAN_MM < CARRIAGE_MIN_TRAVEL_MM - 2.0f * CARRIAGE_END_MARGIN_MM,
              "PROFILE_MIN_SPAN_MM must fit inside the smallest carriage working range");
static_assert(PROFILE_UPDATE_MS >= 5 && PROFILE_UPDATE_MS <= 100, "PROFILE_UPDATE_MS must be 5 to 100 ms");
static_assert(PROFILE_SPEED_MARGIN > 0.1f && PROFILE_SPEED_MARGIN <= 1.0f, "PROFILE_SPEED_MARGIN must be in (0.1, 1]");
static_assert(CARRIAGE_FOLLOW_ACCEL_MAX >= 10.0f && CARRIAGE_FOLLOW_ACCEL_MAX <= 5000.0f,
              "CARRIAGE_FOLLOW_ACCEL_MAX out of range (10 to 5000 mm/s^2)");
static_assert(PROFILE_TRACK_GAIN_PER_S >= 0.0f && PROFILE_TRACK_GAIN_PER_S <= 20.0f, "PROFILE_TRACK_GAIN_PER_S out of range");
static_assert(PROFILE_FOLLOW_MIN_MMPS > 0.0f && PROFILE_FOLLOW_MIN_MMPS < (float)CARRIAGE_SPEED_MIN,
              "PROFILE_FOLLOW_MIN_MMPS must be positive and below CARRIAGE_SPEED_MIN");
static_assert(PROFILE_LEAD_BRAKING_FACTOR >= 1.0f && PROFILE_LEAD_BRAKING_FACTOR <= 5.0f,
              "PROFILE_LEAD_BRAKING_FACTOR must be 1 to 5");
static_assert(PROFILE_BRAKE_SAFETY > 0.0f && PROFILE_BRAKE_SAFETY <= 0.95f, "PROFILE_BRAKE_SAFETY must be in (0, 0.95]");
static_assert(PROFILE_FOLLOW_LATENCY_S >= PROFILE_UPDATE_MS / 1000.0f && PROFILE_FOLLOW_LATENCY_S <= 0.5f,
              "PROFILE_FOLLOW_LATENCY_S must cover at least one update and be at most 0.5 s");
static_assert(PROFILE_OUTER_DEFAULT_MM - PROFILE_INNER_DEFAULT_MM >= PROFILE_MIN_SPAN_MM && PROFILE_INNER_DEFAULT_MM >= 0.0f,
              "the default Outer must be at least PROFILE_MIN_SPAN_MM above the default Inner");

inline bool validMode(long m) { return m >= 0 && m < MODE_COUNT; }

// ---- Progress ----
// Fraction of the move from start to target done at position pos, clamped to 0..1. A zero-length move
// counts as done.
inline float progress(int32_t pos, int32_t start, int32_t target) {
  int32_t d = target - start;
  if (d == 0) return 1.0f;
  float p = (float)(pos - start) / (float)d;
  if (p < 0.0f) return 0.0f;
  if (p > 1.0f) return 1.0f;
  return p;
}
inline float uOf(float p, float p0, float p1) {
  float u = (p - p0) / (p1 - p0);
  if (u < 0.0f) return 0.0f;
  if (u > 1.0f) return 1.0f;
  return u;
}

// ---- Shapes ----
inline float startRadius(Mode m, float outer, float inner) { return m == IN_OUT ? inner : outer; }
inline float endRadius(Mode m, float outer, float inner) {
  if (m == OUT_IN) return inner;
  if (m == IN_OUT) return outer;
  return outer;   // DIP ends where it started; OFF: unused
}
// Radius (mm) at progress p.
inline float radiusAt(Mode m, float outer, float inner, float p, float p0 = PROFILE_START_FRAC, float p1 = PROFILE_END_FRAC) {
  float span = outer - inner;
  float u = uOf(p, p0, p1);
  switch (m) {
    case DIP:    return outer - span * (1.0f - cosf(2.0f * kPi * u)) * 0.5f;
    case OUT_IN: return outer - span * (1.0f - cosf(kPi * u)) * 0.5f;
    case IN_OUT: return inner + span * (1.0f - cosf(kPi * u)) * 0.5f;
    default:     return outer;
  }
}
// dr/dp (mm per unit of progress). Zero outside p0..p1.
inline float slopeAt(Mode m, float outer, float inner, float p, float p0 = PROFILE_START_FRAC, float p1 = PROFILE_END_FRAC) {
  if (p <= p0 || p >= p1) return 0.0f;
  float span = outer - inner;
  float u = (p - p0) / (p1 - p0);
  float k = 1.0f / (p1 - p0);   // du/dp
  switch (m) {
    case DIP:    return -span * kPi * sinf(2.0f * kPi * u) * k;
    case OUT_IN: return -span * 0.5f * kPi * sinf(kPi * u) * k;
    case IN_OUT: return  span * 0.5f * kPi * sinf(kPi * u) * k;
    default:     return 0.0f;
  }
}
// Peak |dr/du| / span and peak |d2r/du2| / span of each shape.
inline float k1(Mode m) { return m == DIP ? kPi : (m == OFF ? 0.0f : kPi * 0.5f); }
inline float k2(Mode m) { return m == DIP ? 2.0f * kPi * kPi : (m == OFF ? 0.0f : kPi * kPi * 0.5f); }

// ---- Feasibility (before the boom starts) ----
// An UPPER BOUND on the carriage speed and acceleration the profile asks for, valid for any window p0..p1,
// including one that contains the boom's start and end ramps (config.h now uses p0 = 0, p1 = 1).
// With D = distance in steps, the boom's progress rate is p' = v / D and p'' = a_boom / D, where
//   0 <= v <= vPeak = min(base * (1 + depth), maxHz)  (the handheld feel's worst case, capped at the top
//        speed; during the ramps v is lower, so the cruise speed is the largest p' at ANY p), and
//   |a_boom| <= aWin = the boom's acceleration setting (FastAccelStepper never accelerates faster).
// The shape has |dr/dp| <= k1 * span / (p1 - p0) and |d2r/dp2| <= k2 * span / (p1 - p0)^2, so
//   dr/dt   = r'(p) p'                  ->  |dr/dt|   <= k1 * span / T_active
//   d2r/dt2 = r''(p) p'^2 + r'(p) p''  ->  |d2r/dt2| <= k2 * span / T_active^2 + k1 * span * aWin / ((p1 - p0) D)
// with T_active = (p1 - p0) * D / vPeak: a LOWER bound on the time from p0 to p1 (the real time is longer
// when a ramp lies inside the window). Each term takes its own peak, so the sum is conservative (the two
// peaks are at different p for these shapes). aWin = 0 only when the boom cannot change speed inside the
// window (no handheld feel and both ramps outside it); with p0 = 0 a ramp is always inside, so aWin is the
// acceleration setting. tools/profile_sim checks the bound against a brute-force simulated trapezoid move.
// Both limits scale with the span, so the largest span that would pass at this boom speed is
// span * min(speedLimit / needSpeed, accelLimit / needAccel).
// NOT covered: a speed / ramp slider or preset change DURING the move (the check uses the settings at START).
struct Feasibility {
  bool valid = false;        // false: no boom move to check (distance or speed zero)
  bool ok = false;           // the profile fits within both limits
  float tActiveS = 0.0f;     // lower bound on the time from p0 to p1 (window distance / peak boom speed)
  float needSpeedMmps = 0.0f, limitSpeedMmps = 0.0f;
  float needAccelMmps2 = 0.0f, limitAccelMmps2 = 0.0f;
  float maxSpanMm = 0.0f;    // largest span (Outer - Inner) that would pass at this boom speed
  bool boomAccelInWindow = false;
};
inline Feasibility feasibility(Mode m, float spanMm, float distSteps, float baseHz, float boomAccel, float depth,
                               float maxHz, float p0, float p1, float speedLimitMmps, float accelLimitMmps2) {
  Feasibility f;
  f.limitSpeedMmps = speedLimitMmps;
  f.limitAccelMmps2 = accelLimitMmps2;
  if (distSteps < 0.0f) distSteps = -distSteps;
  if (m == OFF) { f.valid = true; f.ok = true; f.maxSpanMm = 1e9f; return f; }
  if (distSteps < 1.0f || baseHz <= 0.0f || boomAccel <= 0.0f || p1 <= p0) return f;   // valid = false, ok = false
  float vPeak = baseHz * (1.0f + (depth > 0.0f ? depth : 0.0f));
  float cap = maxHz > baseHz ? maxHz : baseHz;
  if (vPeak > cap) vPeak = cap;
  float activeSteps = (p1 - p0) * distSteps;
  float t = activeSteps / vPeak;
  float rampSteps = baseHz * baseHz / (2.0f * boomAccel);
  float edge = p0 < (1.0f - p1) ? p0 : (1.0f - p1);
  f.boomAccelInWindow = depth > 0.0f || rampSteps > edge * distSteps;
  float aWin = f.boomAccelInWindow ? boomAccel : 0.0f;
  float s = spanMm > 0.0f ? spanMm : 0.0f;
  f.valid = true;
  f.tActiveS = t;
  f.needSpeedMmps = k1(m) * s / t;
  f.needAccelMmps2 = k2(m) * s / (t * t) + k1(m) * s * aWin / activeSteps;
  // Per mm of span (for the largest span).
  float vPerMm = k1(m) / t;
  float aPerMm = k2(m) / (t * t) + k1(m) * aWin / activeSteps;
  float byV = vPerMm > 0.0f ? speedLimitMmps / vPerMm : 1e9f;
  float byA = aPerMm > 0.0f ? accelLimitMmps2 / aPerMm : 1e9f;
  f.maxSpanMm = byV < byA ? byV : byA;
  f.ok = f.needSpeedMmps <= speedLimitMmps && f.needAccelMmps2 <= accelLimitMmps2;
  return f;
}
// With the config.h limits (sketch 15: those are the DEFAULTS of the live settings; the sketch calls
// feasibility() with the live limits and margin, see profileFeasNext()).
inline Feasibility feasibilityCfg(Mode m, float spanMm, float distSteps, float baseHz, float boomAccel, float depth, float maxHz) {
  return feasibility(m, spanMm, distSteps, baseHz, boomAccel, depth, maxHz, PROFILE_START_FRAC, PROFILE_END_FRAC,
                     PROFILE_SPEED_MARGIN * (float)CARRIAGE_SPEED_MAX, PROFILE_SPEED_MARGIN * CARRIAGE_FOLLOW_ACCEL_MAX);
}

// ---- Sketch 15: what START does with the feasibility result (the live "Profile feasibility check") ----
// mode 0 = Refuse (sketch 14), 1 = Warn, 2 = Off (no check). A result that is not valid (no boom move to
// check) is handled by the caller before this, whatever the mode. Any other mode value counts as Refuse.
enum class StartAnswer { Go, GoWarn, Refuse };
inline StartAnswer startAnswer(int feasMode, const Feasibility &f) {
  if (feasMode == 2) return StartAnswer::Go;
  if (f.ok) return StartAnswer::Go;
  return feasMode == 1 ? StartAnswer::GoWarn : StartAnswer::Refuse;
}

// ---- Outer / Inner ----
// The values the page sets are kept as given (validated, then clamped to the working range when known).
// lo..hi is the carriage working range in mm from the IN sensor. Rules: lo <= Inner, Outer <= hi,
// Outer - Inner >= minSpan.
struct Pair { float outer; float inner; bool ok; };
inline float clampF(float v, float lo, float hi) { return v < lo ? lo : (v > hi ? hi : v); }
// The effective pair for a working range. ok = false if the range is narrower than minSpan.
inline Pair clampPair(float outer, float inner, float lo, float hi, float minSpan) {
  Pair r{ outer, inner, hi - lo >= minSpan };
  if (!r.ok) { r.outer = hi; r.inner = lo; return r; }
  r.outer = clampF(outer, lo + minSpan, hi);
  r.inner = clampF(inner, lo, r.outer - minSpan);
  return r;
}
// Setting Outer: Inner is pushed down if needed to keep the span (and Outer up if Inner hits lo).
inline Pair setOuter(float newOuter, float inner, float lo, float hi, float minSpan) {
  if (hi - lo < minSpan) return Pair{ hi, lo, false };
  float o = clampF(newOuter, lo + minSpan, hi);
  float i = inner > o - minSpan ? o - minSpan : inner;
  if (i < lo) i = lo;
  return Pair{ o, i, true };
}
// Setting Inner: Outer is pushed up if needed (and Inner down if Outer hits hi).
inline Pair setInner(float newInner, float outer, float lo, float hi, float minSpan) {
  if (hi - lo < minSpan) return Pair{ hi, lo, false };
  float i = clampF(newInner, lo, hi - minSpan);
  float o = outer < i + minSpan ? i + minSpan : outer;
  if (o > hi) o = hi;
  return Pair{ o, i, true };
}

// ---- Following (every PROFILE_UPDATE_MS) ----
// The carriage is driven with moveTo() at a fixed acceleration (set once when the follow begins), and
// on each tick a new SPEED and TARGET:
//   desired speed vDes = vff + gain * (rDes - pos)    (vff = the profile's slope x the boom's speed)
//   speed command      = |vDes| clamped to vMin..vMax
//   target             = rDes + sign(vDes) * lead, lead = leadFactor * speed^2 / (2 accel)
// The target is always beyond the braking distance at the commanded speed, so the stepper cruises at
// the commanded speed (the feed-forward sets the pace) instead of braking to stop at the target. When
// |vDes| < vMin (profile at rest, or the carriage on the profile point) the target is the profile point
// itself, and the carriage stops there. The target is clamped to the band [bandLo, bandHi] (Inner..Outer
// inside the working range), so even if loop() stalled the carriage could never go past it.
//
// Sketch 15: BRAKE CEILING. With the feasibility check on Warn or Off a profile may need far more than the
// limits, and the arm then lags and reverses late. FastAccelStepper answers a moveTo() target BEHIND the
// carriage by decelerating at the acceleration setting and coming back, so the carriage passes that target
// by up to speed^2 / (2 accel): at a low acceleration setting that could carry it past Inner / Outer (sketch 14
// relied on its Refuse check for that). When vNowMmps (the carriage's current speed, signed, + = towards
// Outer) is given, the speed command is also capped at PROFILE_BRAKE_SAFETY x sqrt(2 accel d), d = the
// distance to the band edge it is heading for, less the distance covered in latencyS (the time until the
// next command takes effect). So the carriage can always stop inside the band. vNowMmps = NAN (the default)
// skips it (sketch 14's behaviour, kept for its host test).
struct FollowCmd { float targetMm; float speedMmps; };
inline FollowCmd followCommand(float rDes, float vff, float pos, float bandLo, float bandHi,
                               float gain, float vMin, float vMax, float accel, float leadFactor,
                               float vNowMmps = NAN, float latencyS = 0.0f) {
  float vDes = vff + gain * (rDes - pos);
  float a = vDes < 0.0f ? -vDes : vDes;
  FollowCmd c;
  if (a < vMin) {
    c.targetMm = clampF(rDes, bandLo, bandHi);
    c.speedMmps = vMin;
    return c;
  }
  float spd = a > vMax ? vMax : a;
  if (vNowMmps == vNowMmps) {   // not NaN: sketch 15's brake ceiling
    float d = vDes > 0.0f ? bandHi - pos : pos - bandLo;
    d -= (vNowMmps < 0.0f ? -vNowMmps : vNowMmps) * latencyS;
    if (d < 0.0f) d = 0.0f;
    float ceil = PROFILE_BRAKE_SAFETY * sqrtf(2.0f * accel * d);
    if (spd > ceil) spd = ceil < vMin ? vMin : ceil;
  }
  float lead = leadFactor * spd * spd / (2.0f * accel);
  c.targetMm = clampF(rDes + (vDes > 0.0f ? lead : -lead), bandLo, bandHi);
  c.speedMmps = spd;
  return c;
}

}  // namespace profile
