// tune.h - sketch 15's live tuning settings: the table (keys, units, ranges, defaults), clamping and
// parsing of web values, the layout-versioned load from NVS, the derived arc top speed, the
// "Settings for config.h" text, and when flash writes and driver UART traffic are allowed.
//
// Pure C++, no Arduino calls, so tools/tune_sim can compile and test it on the host.
// UNTESTED on hardware. Every TUNE_ range in config.h is a first guess.
//
// Storage: each setting is a whole number in "stored units" = value x scale (for example the sweep
// time in ms, the gain in tenths per second, the margin in hundredths). Whole numbers keep the web
// task / loop() hand-over atomic and make the clamping exact.
#pragma once
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <math.h>
#include "config.h"
#include "carriage.h"   // carriage::parseNumber, CState, carriage::otaSafe / busy

namespace tune {

// Page order: Carriage, then Radius profile, then Arc.
enum Key : uint8_t {
  CAR_SPEED_MAX = 0,   // carriage max speed (mm/s)
  CAR_MOVE_ACCEL,      // carriage manual-move acceleration (mm/s^2)
  CAR_CURRENT,         // carriage motor current (mA RMS)
  FOLLOW_ACCEL,        // profile follower acceleration (mm/s^2)
  TRACK_GAIN,          // profile tracking gain (1/s, stored in tenths)
  FEAS_MODE,           // profile feasibility check: 0 Refuse, 1 Warn, 2 Off
  MARGIN,              // profile margin (stored in hundredths)
  ARC_CURRENT,         // arc motor current (mA RMS)
  SWEEP_FASTEST,       // arc fastest 180 degree sweep (stored in ms)
  KEY_COUNT
};
enum Group : uint8_t { G_CARRIAGE = 0, G_PROFILE = 1, G_ARC = 2 };
enum FeasMode : int32_t { FEAS_REFUSE = 0, FEAS_WARN = 1, FEAS_OFF = 2 };
constexpr int FEAS_COUNT = 3;
constexpr const char *const FEAS_NAMES[FEAS_COUNT] = { "Refuse", "Warn", "Off" };

constexpr int32_t toStored(float v, int32_t scale) {
  return (int32_t)(v * (float)scale + (v >= 0.0f ? 0.5f : -0.5f));
}

struct Def {
  const char *key;       // web and NVS key: 1 to 15 lower-case letters, unique
  const char *label;     // page label (JSON-safe)
  const char *unit;      // page unit (JSON-safe)
  Group group;
  int32_t scale;         // stored = value x scale
  int32_t min, max, step, def;   // stored units
  const char *cfgType;   // the constant's type in config.h
  const char *cfgName;   // the constant's name in config.h (the default comes from it)
  int cfgDecimals;       // -1 = a whole number; otherwise a float printed with this many decimals and "f"
};

constexpr Def DEFS[KEY_COUNT] = {
  { "cspeedmax", "Carriage max speed", "mm/s", G_CARRIAGE, 1,
    (int32_t)TUNE_CARRIAGE_SPEED_MAX_MIN, (int32_t)TUNE_CARRIAGE_SPEED_MAX_MAX, (int32_t)TUNE_CARRIAGE_SPEED_MAX_STEP,
    (int32_t)CARRIAGE_SPEED_MAX, "uint32_t", "CARRIAGE_SPEED_MAX", -1 },
  { "caccel", "Carriage manual-move acceleration", "mm/s^2", G_CARRIAGE, 1,
    (int32_t)TUNE_CARRIAGE_MOVE_ACCEL_MIN, (int32_t)TUNE_CARRIAGE_MOVE_ACCEL_MAX, (int32_t)TUNE_CARRIAGE_MOVE_ACCEL_STEP,
    toStored(CARRIAGE_MOVE_ACCEL_MMPS2, 1), "float", "CARRIAGE_MOVE_ACCEL_MMPS2", 1 },
  { "ccurrent", "Carriage motor current", "mA", G_CARRIAGE, 1,
    (int32_t)TUNE_CARRIAGE_CURRENT_MIN, (int32_t)TUNE_CARRIAGE_CURRENT_MAX, (int32_t)TUNE_CARRIAGE_CURRENT_STEP,
    (int32_t)CARRIAGE_RMS_CURRENT_MA, "uint16_t", "CARRIAGE_RMS_CURRENT_MA", -1 },
  { "faccel", "Profile follower acceleration", "mm/s^2", G_PROFILE, 1,
    (int32_t)TUNE_FOLLOW_ACCEL_MIN, (int32_t)TUNE_FOLLOW_ACCEL_MAX, (int32_t)TUNE_FOLLOW_ACCEL_STEP,
    toStored(CARRIAGE_FOLLOW_ACCEL_MAX, 1), "float", "CARRIAGE_FOLLOW_ACCEL_MAX", 1 },
  { "gain", "Profile tracking gain", "per s", G_PROFILE, 10,
    toStored(TUNE_TRACK_GAIN_MIN, 10), toStored(TUNE_TRACK_GAIN_MAX, 10), toStored(TUNE_TRACK_GAIN_STEP, 10),
    toStored(PROFILE_TRACK_GAIN_PER_S, 10), "float", "PROFILE_TRACK_GAIN_PER_S", 1 },
  { "feas", "Profile feasibility check", "", G_PROFILE, 1,
    0, FEAS_COUNT - 1, 1, (int32_t)PROFILE_FEASIBILITY_MODE, "int", "PROFILE_FEASIBILITY_MODE", -1 },
  { "margin", "Profile margin", "x limits", G_PROFILE, 100,
    toStored(TUNE_PROFILE_MARGIN_MIN, 100), toStored(TUNE_PROFILE_MARGIN_MAX, 100), toStored(TUNE_PROFILE_MARGIN_STEP, 100),
    toStored(PROFILE_SPEED_MARGIN, 100), "float", "PROFILE_SPEED_MARGIN", 2 },
  { "acurrent", "Arc motor current", "mA", G_ARC, 1,
    (int32_t)TUNE_ARC_CURRENT_MIN, (int32_t)TUNE_ARC_CURRENT_MAX, (int32_t)TUNE_ARC_CURRENT_STEP,
    (int32_t)MOTOR_RMS_CURRENT_MA, "uint16_t", "MOTOR_RMS_CURRENT_MA", -1 },
  { "sweep", "Arc fastest 180 degree sweep", "s", G_ARC, 1000,
    toStored(TUNE_SWEEP_TIME_FASTEST_MIN, 1000), toStored(TUNE_SWEEP_TIME_FASTEST_MAX, 1000),
    toStored(TUNE_SWEEP_TIME_FASTEST_STEP, 1000), toStored(SWEEP_TIME_FASTEST_S, 1000), "float", "SWEEP_TIME_FASTEST_S", 1 },
};

// ---- Compile-time checks on the table and the TUNE_ ranges ----
constexpr size_t cLen(const char *s) { return *s ? 1 + cLen(s + 1) : 0; }
constexpr bool cEq(const char *a, const char *b) { return *a == *b && (*a == '\0' || cEq(a + 1, b + 1)); }
constexpr bool keyOk(const char *s) {
  for (; *s; s++) if (*s < 'a' || *s > 'z') return false;
  return true;
}
constexpr bool defsOk() {
  for (int k = 0; k < KEY_COUNT; k++) {
    const Def &d = DEFS[k];
    if (d.scale < 1 || d.step < 1 || d.min > d.max) return false;
    if (d.def < d.min || d.def > d.max) return false;
    if ((d.max - d.min) % d.step != 0 || (d.def - d.min) % d.step != 0) return false;
    if (cLen(d.key) < 1 || cLen(d.key) > 15 || !keyOk(d.key)) return false;
    for (int j = 0; j < k; j++) if (cEq(DEFS[j].key, d.key)) return false;
  }
  return true;
}
static_assert(defsOk(), "tune::DEFS: every default must lie inside its range on a slider step, and keys must be unique lower-case words");
static_assert(DEFS[TRACK_GAIN].def == 30 && DEFS[MARGIN].def == 80 && DEFS[SWEEP_FASTEST].def == 2500,
              "stored-unit conversion of the float defaults went wrong");
static_assert(PROFILE_FEASIBILITY_MODE >= 0 && PROFILE_FEASIBILITY_MODE < FEAS_COUNT, "PROFILE_FEASIBILITY_MODE must be 0, 1 or 2");
static_assert(TUNE_SWEEP_TIME_FASTEST_MIN > RAMP_TIME_MIN_S + 0.1f, "the fastest sweep must be longer than the minimum ramp");
static_assert(TUNE_SWEEP_TIME_FASTEST_MAX <= SWEEP_TIME_SLOWEST_S, "the fastest sweep may not be slower than the slowest sweep");
static_assert(SWEEP_DEG * STEPS_PER_DEGREE / (TUNE_SWEEP_TIME_FASTEST_MIN - RAMP_TIME_MIN_S) < (float)TUNE_STEP_RATE_CAP_HZ,
              "the fastest sweep in the TUNE range would exceed TUNE_STEP_RATE_CAP_HZ");
static_assert(TUNE_STEP_RATE_CAP_HZ <= 200000, "FastAccelStepper on the ESP32 allows at most 200,000 steps/s per stepper");
static_assert(TUNE_FOLLOW_ACCEL_MIN >= 10 && TUNE_FOLLOW_ACCEL_MAX <= 5000, "the follower acceleration range must stay within 10 to 5000 mm/s^2");
static_assert(TUNE_TRACK_GAIN_MIN > 0.0f && TUNE_TRACK_GAIN_MAX <= 20.0f, "the gain range must stay within (0, 20] per s");
static_assert(TUNE_PROFILE_MARGIN_MIN > 0.1f && TUNE_PROFILE_MARGIN_MAX <= 1.0f, "the margin range must stay within (0.1, 1]");
static_assert(TUNE_CARRIAGE_CURRENT_MAX <= 700, "the carriage motor is listed at 0.7 A per phase: do not allow more");
static_assert(TUNE_ARC_CURRENT_MAX <= 2000, "the Adafruit TMC2209 is rated up to 2 A");
static_assert(TUNE_DRIVER_POLL_MS >= 1000, "the driver flags must be read at most once per second");
static_assert(TUNE_ACCEL_SAMPLE_MS >= 5 && TUNE_ACCEL_SAMPLE_MS <= 200, "TUNE_ACCEL_SAMPLE_MS must be 5 to 200 ms");
static_assert(sizeof(TUNE_NVS_NAMESPACE) >= 2 && sizeof(TUNE_NVS_NAMESPACE) <= 16, "an NVS namespace is 1 to 15 characters");

// ---- Values ----
// Clamp a stored value to its range and snap it to the nearest slider step (ties go up).
inline int32_t clampStored(int k, int64_t v) {
  const Def &d = DEFS[k];
  if (v < d.min) v = d.min;
  if (v > d.max) v = d.max;
  int64_t n = (v - d.min + d.step / 2) / d.step;
  int64_t r = d.min + n * d.step;
  if (r > d.max) r = d.max;
  return (int32_t)r;
}
inline float toValue(int k, int32_t stored) { return (float)stored / (float)DEFS[k].scale; }
inline int keyIndex(const char *name) {
  if (!name) return -1;
  for (int k = 0; k < KEY_COUNT; k++) if (strcmp(DEFS[k].key, name) == 0) return k;
  return -1;
}

enum class Parse { Ok, NotNumber, OutOfRange, NotWhole };
// A web value in display units (mm/s, mm/s^2, mA, s, per s, mode 0..2, fraction). Out of range or not a
// number is refused (the sketch answers HTTP 400); inside the range it is snapped to the nearest step.
inline Parse parseValue(int k, const char *s, int32_t &out) {
  double v;
  if (k < 0 || k >= KEY_COUNT) return Parse::OutOfRange;
  if (!carriage::parseNumber(s, v)) return Parse::NotNumber;
  if (k == FEAS_MODE && v != floor(v)) return Parse::NotWhole;
  const Def &d = DEFS[k];
  double sv = v * (double)d.scale;
  if (sv < (double)d.min - 1e-6 || sv > (double)d.max + 1e-6) return Parse::OutOfRange;
  out = clampStored(k, (int64_t)llround(sv));
  return Parse::Ok;
}

struct Settings {
  int32_t v[KEY_COUNT];
  void setDefaults() { for (int k = 0; k < KEY_COUNT; k++) v[k] = DEFS[k].def; }
  bool isDefault() const {
    for (int k = 0; k < KEY_COUNT; k++) if (v[k] != DEFS[k].def) return false;
    return true;
  }
};
inline Settings defaults() { Settings s; s.setDefaults(); return s; }

// ---- Loading from NVS ----
// haveVersion / version: the stored layout version key. raw[k] is used only if have[k]. A missing or
// different layout version means nothing stored is used (all defaults). Each used value is clamped.
struct LoadResult { bool versionOk; int used; int clamped; };
inline LoadResult load(bool haveVersion, uint32_t version, const int32_t *raw, const bool *have, Settings &out) {
  out.setDefaults();
  LoadResult r{ haveVersion && version == TUNE_LAYOUT_VERSION, 0, 0 };
  if (!r.versionOk) return r;
  for (int k = 0; k < KEY_COUNT; k++) {
    if (!have[k]) continue;
    int32_t c = clampStored(k, raw[k]);
    if (c != raw[k]) r.clamped++;
    out.v[k] = c;
    r.used++;
  }
  return r;
}

// ---- Derived values ----
// The arc speed slider's top end (steps/s) for a fastest sweep of sweepMs (stored units): the sketch 14
// formula (config.h LEG_SPEED_MAX_HZ), capped at TUNE_STEP_RATE_CAP_HZ and never below LEG_SPEED_MIN_HZ.
inline uint32_t legSpeedMaxHz(int32_t sweepMs) {
  float t = (float)sweepMs / 1000.0f - RAMP_TIME_MIN_S;
  if (t < 0.05f) t = 0.05f;
  float hz = SWEEP_DEG * STEPS_PER_DEGREE / t + 0.5f;
  if (hz > (float)TUNE_STEP_RATE_CAP_HZ) hz = (float)TUNE_STEP_RATE_CAP_HZ;
  uint32_t r = (uint32_t)hz;
  return r < LEG_SPEED_MIN_HZ ? LEG_SPEED_MIN_HZ : r;
}
// The carriage max speed in steps/s, capped at TUNE_STEP_RATE_CAP_HZ.
inline uint32_t carriageMaxHz(int32_t mmps) {
  uint32_t hz = carriage::speedHz((float)mmps);
  return hz > TUNE_STEP_RATE_CAP_HZ ? TUNE_STEP_RATE_CAP_HZ : hz;
}

// ---- "Settings for config.h" ----
// One line per setting, as a constexpr ready to paste over the line with the same name in a later
// sketch's config.h. Returns the snprintf result.
inline int configLine(int k, int32_t stored, char *buf, size_t n) {
  const Def &d = DEFS[k];
  char val[24];
  if (d.cfgDecimals < 0) snprintf(val, sizeof val, "%ld", (long)(stored / d.scale));
  else snprintf(val, sizeof val, "%.*ff", d.cfgDecimals, (double)stored / (double)d.scale);
  if (k == FEAS_MODE) {
    int m = stored >= 0 && stored < FEAS_COUNT ? (int)stored : 0;
    return snprintf(buf, n, "constexpr %s %s = %s;   // tuned: %s (0 Refuse, 1 Warn, 2 Off)", d.cfgType, d.cfgName, val, FEAS_NAMES[m]);
  }
  return snprintf(buf, n, "constexpr %s %s = %s;   // tuned: %s, %s", d.cfgType, d.cfgName, val, d.label, d.unit);
}
// The whole block (header comment, then every line, each ending in a newline). Returns the length, or -1
// if it did not fit.
inline int configText(const Settings &s, char *buf, size_t n) {
  if (n == 0) return -1;
  size_t len = 0;
  int w = snprintf(buf, n, "// Tuned on sketch 15 (paste over the lines with the same names in config.h; check the units)\n");
  if (w < 0 || (size_t)w >= n) return -1;
  len = (size_t)w;
  for (int k = 0; k < KEY_COUNT; k++) {
    w = configLine(k, s.v[k], buf + len, n - len);
    if (w < 0 || (size_t)w + 1 >= n - len) return -1;
    len += (size_t)w;
    buf[len++] = '\n';
    buf[len] = '\0';
  }
  return (int)len;
}

// The static table as JSON (for the page, served once at /tune/info). Returns the length, or -1 if cut.
inline int infoJson(char *buf, size_t n) {
  if (n == 0) return -1;
  size_t len = 0;
  int w = snprintf(buf, n, "{\"keys\":[");
  if (w < 0 || (size_t)w >= n) return -1;
  len = (size_t)w;
  for (int k = 0; k < KEY_COUNT; k++) {
    const Def &d = DEFS[k];
    w = snprintf(buf + len, n - len, "%s{\"k\":\"%s\",\"l\":\"%s\",\"u\":\"%s\",\"g\":%d,\"s\":%ld,\"min\":%ld,\"max\":%ld,\"st\":%ld,\"d\":%ld}",
                 k ? "," : "", d.key, d.label, d.unit, (int)d.group, (long)d.scale, (long)d.min, (long)d.max, (long)d.step, (long)d.def);
    if (w < 0 || (size_t)w >= n - len) return -1;
    len += (size_t)w;
  }
  w = snprintf(buf + len, n - len, "],\"feas\":[\"%s\",\"%s\",\"%s\"],\"cap\":%lu}", FEAS_NAMES[0], FEAS_NAMES[1], FEAS_NAMES[2],
               (unsigned long)TUNE_STEP_RATE_CAP_HZ);
  if (w < 0 || (size_t)w >= n - len) return -1;
  return (int)(len + (size_t)w);
}

// ---- When flash writes and driver UART traffic are allowed ----
// A flash write (Save settings, Restore defaults) stalls the cache on BOTH cores, so it is allowed only with
// both motors at rest: the arc not calibrating, moving or stopping, the carriage not busy and not HOLDING
// (still settling after a move), no step pulses queued on either, no radius profile run, no OTA.
// Axes switched off in config.h count as at rest (pass true / C_IDLE).
enum class Rest { Ok, Ota, ArcMoving, CarriageMoving, CarriageSettling, Profile };
inline Rest flashWriteAnswer(bool ota, bool arcAtRest, CState c, bool carriageRunning, bool profileIdle) {
  if (ota) return Rest::Ota;
  if (!arcAtRest) return Rest::ArcMoving;
  if (carriage::busy(c) || carriageRunning) return Rest::CarriageMoving;
  if (!profileIdle) return Rest::Profile;
  if (c == C_HOLDING) return Rest::CarriageSettling;
  return Rest::Ok;
}
// Driver UART traffic from the tuning code (writing a current, reading the temperature flags) blocks loop()
// for a few ms: the same rule, except that HOLDING (at rest, motor still on) is allowed.
inline bool uartAllowed(bool ota, bool arcAtRest, CState c, bool carriageRunning, bool profileIdle) {
  Rest r = flashWriteAnswer(ota, arcAtRest, c, carriageRunning, profileIdle);
  return r == Rest::Ok || r == Rest::CarriageSettling;
}
inline const char *restText(Rest r) {
  switch (r) {
    case Rest::Ota:              return "an OTA update is in progress";
    case Rest::ArcMoving:        return "the arc is moving (or calibrating or stopping)";
    case Rest::CarriageMoving:   return "the carriage is moving (or calibrating or stopping)";
    case Rest::CarriageSettling: return "the carriage is still settling after a move";
    case Rest::Profile:          return "a radius profile run is under way";
    default:                     return "";
  }
}

// ---- Check carriage steps ----
// Difference between where the IN sensor stopped the carriage and where the firmware expected it
// (position 0), in steps; lost = above CARRIAGE_STEP_CHECK_WARN_MM.
inline bool stepsLost(int32_t diffSteps) {
  int32_t a = diffSteps < 0 ? -diffSteps : diffSteps;
  return carriage::stepsToMm(a) > CARRIAGE_STEP_CHECK_WARN_MM;
}

}  // namespace tune
