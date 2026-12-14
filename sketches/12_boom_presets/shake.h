// shake.h - "handheld feel": random, human-like variation of the RUN cruise speed.
//
// Pure C++, no Arduino calls, so tools/shake_sim can compile and test it on the host.
// UNTESTED on hardware.
//
// What it does: every SHAKE_UPDATE_MS it returns a new speed command
//     base * (1 + depth * env * m(t))
// where m(t) is a slow wander plus a small quick unsteadiness (see config.h), depth is
// the peak variation of the chosen preset (config.h, SHAKE_PRESET_DEPTH) and env fades the
// effect in over the start ramp and out before the end ramp. The command is then
//   1. clamped to [floor, max speed],
//   2. slew-limited to SHAKE_SLEW_FRACTION of the acceleration setting,
//   3. cut to the braking ceiling BRAKE_SAFETY * sqrt(2 * accel * remaining steps)
//      (this has priority over the slew limit; see config.h),
//   4. kept at or above the floor (the floor wins over the ceiling).
// It never changes the acceleration: the caller keeps accelFor(base, ramp) all move long.
//
// The caller (the sketch) owns the stepper. Per RUN move:
//   shake::Move mv;
//   mv.begin(seed, nowMs, startPos, targetPos, baseHz, accel, depth);   // after moveTo()
//   // every loop(), while the state is S_MOVING with purpose P_RUN:
//   shake::Update u = mv.update(nowMs, frontierPos, baseHz, accel, depth, maxHz);
//   if (u.send) { setSpeedInHz(u.hz); applySpeedAcceleration(); }
// depth is the peak variation as a fraction of the base speed (0.35 = +/-35 %), taken
// directly from the preset table; the caller may change it between updates. With depth = 0
// and no earlier shaking, update() never asks to send anything.
#pragma once
#include <stdint.h>
#include <math.h>
#include "config.h"

namespace shake {

// ---- Checks on the config.h values (compile-time) ----
// The preset table (config.h).
constexpr bool presetNameOk(const char *n) {
  int len = 0;
  for (; n[len] != '\0'; len++) {
    if (len >= 16) return false;                                        // at most 16 characters
    if (n[len] == '"' || n[len] == '\\' || n[len] < ' ' || n[len] > '~') return false;   // printable ASCII only: it goes into the status JSON
  }
  return len >= 1;
}
constexpr bool presetNamesOk() {
  for (int i = 0; i < SHAKE_PRESET_COUNT; i++) if (!presetNameOk(SHAKE_PRESET_NAMES[i])) return false;
  return true;
}
constexpr bool presetsSorted() {
  for (int i = 1; i < SHAKE_PRESET_COUNT; i++) if (SHAKE_PRESET_DEPTH[i] < SHAKE_PRESET_DEPTH[i - 1]) return false;
  return true;
}
static_assert(SHAKE_PRESET_COUNT >= 1 && SHAKE_PRESET_COUNT <= 8, "need 1 to 8 handheld feel presets");
static_assert(sizeof(SHAKE_PRESET_NAMES) / sizeof(SHAKE_PRESET_NAMES[0]) == (unsigned)SHAKE_PRESET_COUNT,
              "SHAKE_PRESET_NAMES and SHAKE_PRESET_DEPTH must have the same number of entries");
static_assert(presetNamesOk(), "preset names must be 1 to 16 printable ASCII characters, without quote or backslash");
static_assert(SHAKE_PRESET_DEPTH[0] == 0.0f, "the first preset must have depth 0 (off)");
static_assert(presetsSorted(), "the preset depths must be sorted ascending (never decreasing)");
static_assert(SHAKE_PRESET_DEPTH[SHAKE_PRESET_COUNT - 1] <= 0.6f, "no preset depth may be above 0.6");
static_assert(SHAKE_PRESET_DEFAULT < (uint32_t)SHAKE_PRESET_COUNT, "SHAKE_PRESET_DEFAULT must be a valid preset index");
static_assert(SHAKE_DEPTH_LIMIT >= 0.0f && SHAKE_DEPTH_LIMIT <= 0.6f,
              "SHAKE_DEPTH_LIMIT (the largest preset depth) must be in [0, 0.6]");
static_assert(SHAKE_UPDATE_MS >= 10 && SHAKE_UPDATE_MS <= 200, "SHAKE_UPDATE_MS must be 10..200");
static_assert(SHAKE_DT_MAX_S >= SHAKE_UPDATE_MS / 1000.0f, "SHAKE_DT_MAX_S must be >= the update interval");
static_assert(SHAKE_SLOW_WEIGHT >= 0.0f && SHAKE_FAST_WEIGHT >= 0.0f &&
              SHAKE_SLOW_WEIGHT + SHAKE_FAST_WEIGHT > 0.999f && SHAKE_SLOW_WEIGHT + SHAKE_FAST_WEIGHT < 1.001f,
              "SHAKE_SLOW_WEIGHT + SHAKE_FAST_WEIGHT must be 1 (keeps m(t) in [-1, 1])");
static_assert(SHAKE_SLOW_HOLD_MIN_S > 0.0f && SHAKE_SLOW_HOLD_MIN_S <= SHAKE_SLOW_HOLD_MAX_S,
              "need 0 < SHAKE_SLOW_HOLD_MIN_S <= SHAKE_SLOW_HOLD_MAX_S");
static_assert(SHAKE_FAST_HOLD_MIN_S > 0.0f && SHAKE_FAST_HOLD_MIN_S <= SHAKE_FAST_HOLD_MAX_S,
              "need 0 < SHAKE_FAST_HOLD_MIN_S <= SHAKE_FAST_HOLD_MAX_S");
static_assert(SHAKE_FAST_HOLD_MAX_S < SHAKE_SLOW_HOLD_MIN_S, "the fast part must be quicker than the slow part");
static_assert(SHAKE_SLOW_TAU_S > 0.0f && SHAKE_FAST_TAU_S > 0.0f && SHAKE_FAST_TAU_S < SHAKE_SLOW_TAU_S,
              "need 0 < SHAKE_FAST_TAU_S < SHAKE_SLOW_TAU_S");
static_assert(SHAKE_SLOW_SD > 0.0f && SHAKE_FAST_SD > 0.0f, "the target sd values must be positive");
static_assert(SHAKE_TARGET_CLIP > 0.0f && SHAKE_TARGET_CLIP <= 1.0f, "SHAKE_TARGET_CLIP must be in (0, 1]");
static_assert(SHAKE_DEPTH_RATE_PER_S > 0.0f, "SHAKE_DEPTH_RATE_PER_S must be positive");
static_assert(SHAKE_SLEW_FRACTION > 0.0f && SHAKE_SLEW_FRACTION <= 0.5f,
              "SHAKE_SLEW_FRACTION must be in (0, 0.5]");
static_assert(SHAKE_BRAKE_SAFETY > 0.0f && SHAKE_BRAKE_SAFETY <= 0.9f,
              "SHAKE_BRAKE_SAFETY must be in (0, 0.9]");
static_assert(SHAKE_FLOOR_FRACTION > 0.0f && SHAKE_FLOOR_FRACTION < 1.0f - SHAKE_DEPTH_LIMIT,
              "SHAKE_FLOOR_FRACTION must be below the lowest modulated speed (1 - SHAKE_DEPTH_LIMIT)");
static_assert(SHAKE_FLOOR_MIN_HZ >= 1.0f && SHAKE_FLOOR_MIN_HZ < (float)LEG_SPEED_MIN_HZ,
              "SHAKE_FLOOR_MIN_HZ must be at least 1 Hz and below the slowest run speed");
static_assert(SHAKE_MIN_MOVE_RAMPS >= 2.0f, "SHAKE_MIN_MOVE_RAMPS must be at least 2 (a full trapezoid)");
static_assert(SHAKE_END_FADE_NEAR_RAMPS >= 1.0f && SHAKE_END_FADE_NEAR_RAMPS < SHAKE_END_FADE_FAR_RAMPS,
              "need 1 <= SHAKE_END_FADE_NEAR_RAMPS < SHAKE_END_FADE_FAR_RAMPS");

// ---- Small helpers ----
inline float clampf(float v, float lo, float hi) { return v < lo ? lo : (v > hi ? hi : v); }
inline float smooth01(float x) {   // 0 to 1, zero slope at both ends
  x = clampf(x, 0.0f, 1.0f);
  return x * x * (3.0f - 2.0f * x);
}

// xorshift32. The sketch seeds it from esp_random() at each move start.
class Rng {
 public:
  void seed(uint32_t v) {
    s_ = v ? v : 0x9E3779B9u;
    for (int i = 0; i < 8; i++) next();   // a small seed gives poor first outputs
  }
  uint32_t next() {
    s_ ^= s_ << 13;
    s_ ^= s_ >> 17;
    s_ ^= s_ << 5;
    return s_;
  }
  float uniform() { return (float)(next() >> 8) * (1.0f / 16777216.0f); }   // [0, 1)
  float range(float lo, float hi) { return lo + (hi - lo) * uniform(); }
  float gauss() {                       // sum of 12 uniforms minus 6: mean 0, sd 1, within +/-6
    float t = 0.0f;
    for (int i = 0; i < 12; i++) t += uniform();
    return t - 6.0f;
  }
 private:
  uint32_t s_ = 0x9E3779B9u;
};

// One random wander: a new clipped-Gaussian target every holdMin..holdMax seconds,
// followed through a first-order low-pass. The value is continuous and stays in
// [-clip, clip]; only its slope changes when a new target is drawn.
class Wander {
 public:
  void init(float sd, float holdMin, float holdMax, float tau) {
    sd_ = sd; holdMin_ = holdMin; holdMax_ = holdMax; tau_ = tau;
    value_ = 0.0f; target_ = 0.0f; timeLeft_ = 0.0f;
  }
  float update(float dt, Rng &rng) {
    timeLeft_ -= dt;
    for (int guard = 0; timeLeft_ <= 0.0f && guard < 8; guard++) {
      target_ = clampf(sd_ * rng.gauss(), -SHAKE_TARGET_CLIP, SHAKE_TARGET_CLIP);
      timeLeft_ += rng.range(holdMin_, holdMax_);
    }
    if (timeLeft_ <= 0.0f) timeLeft_ = holdMin_;
    value_ += (target_ - value_) * (1.0f - expf(-dt / tau_));   // exact for any dt
    return value_;
  }
  float value() const { return value_; }
 private:
  float sd_ = 0.5f, holdMin_ = 1.0f, holdMax_ = 1.0f, tau_ = 1.0f;
  float value_ = 0.0f, target_ = 0.0f, timeLeft_ = 0.0f;
};

struct Inputs {
  float dt;               // seconds since the last step
  float baseHz;           // the speed slider (applied value)
  float accel;            // the acceleration setting of the stepper, steps/s^2 (applied value)
  float movedSteps;       // distance from the move start
  float remainingSteps;   // distance to the target
  float depth;            // the chosen preset's peak variation (fraction of base), 0..SHAKE_DEPTH_LIMIT
  float maxHz;            // never above this (LEG_SPEED_MAX_HZ)
};

// The speed-command generator.
class Shaker {
 public:
  // Start a move. depth starts at its target (the preset's value), env is 0 at the start.
  void begin(uint32_t seed, float baseHz, float depth) {
    rng_.seed(seed);
    slow_.init(SHAKE_SLOW_SD, SHAKE_SLOW_HOLD_MIN_S, SHAKE_SLOW_HOLD_MAX_S, SHAKE_SLOW_TAU_S);
    fast_.init(SHAKE_FAST_SD, SHAKE_FAST_HOLD_MIN_S, SHAKE_FAST_HOLD_MAX_S, SHAKE_FAST_TAU_S);
    last_ = baseHz;
    m_ = 0.0f;
    env_ = 0.0f;
    depthTarget_ = depthFor(depth);
    depth_ = depthTarget_;
    engaged_ = depthTarget_ > 0.0f;
    ceilLimited_ = false;
  }

  // The caller set the stepper's speed to baseHz itself (a slider change while idle).
  void syncBase(float baseHz) { last_ = baseHz; }

  float step(const Inputs &in) {
    float dt = clampf(in.dt, 0.0f, SHAKE_DT_MAX_S);
    float base = in.baseHz;

    // m(t): always evolves, so choosing a preset mid-move starts from a running wander.
    float s = slow_.update(dt, rng_);
    float f = fast_.update(dt, rng_);
    m_ = clampf(SHAKE_SLOW_WEIGHT * s + SHAKE_FAST_WEIGHT * f, -1.0f, 1.0f);

    // depth follows the chosen preset, no faster than SHAKE_DEPTH_RATE_PER_S.
    depthTarget_ = depthFor(in.depth);
    float maxChange = SHAKE_DEPTH_RATE_PER_S * dt;
    depth_ += clampf(depthTarget_ - depth_, -maxChange, maxChange);
    if (depthTarget_ > 0.0f) engaged_ = true;

    // env: smooth fade in over the start ramp, smooth fade out before the end ramp.
    float accel = in.accel > 1.0f ? in.accel : 1.0f;
    float rampDist = base * base / (2.0f * accel);
    float envIn = rampDist > 0.0f ? smooth01(in.movedSteps / rampDist) : 1.0f;
    float span = (SHAKE_END_FADE_FAR_RAMPS - SHAKE_END_FADE_NEAR_RAMPS) * rampDist;
    float envOut = span > 0.0f
                       ? smooth01((in.remainingSteps - SHAKE_END_FADE_NEAR_RAMPS * rampDist) / span)
                       : 1.0f;
    env_ = envIn * envOut;

    ceilLimited_ = false;
    if (!engaged_) {          // never shaken (depth 0): the command is exactly the base speed
      last_ = base;
      return base;
    }

    float floorHz = SHAKE_FLOOR_FRACTION * base;
    if (floorHz < SHAKE_FLOOR_MIN_HZ) floorHz = SHAKE_FLOOR_MIN_HZ;
    float want = clampf(base * (1.0f + depth_ * env_ * m_), floorHz, in.maxHz);

    float maxStep = SHAKE_SLEW_FRACTION * accel * dt;
    float c = last_ + clampf(want - last_, -maxStep, maxStep);

    // Braking ceiling (priority over the slew limit).
    float rem = in.remainingSteps > 0.0f ? in.remainingSteps : 0.0f;
    float ceilHz = SHAKE_BRAKE_SAFETY * sqrtf(2.0f * accel * rem);
    if (c > ceilHz) { c = ceilHz; ceilLimited_ = true; }

    // The floor wins over the ceiling (and never pushes the command above its last value).
    float lowest = floorHz < last_ ? floorHz : last_;
    if (c < lowest) c = lowest;
    if (c > in.maxHz) c = in.maxHz;

    // Preset back at depth 0 and the command has converged on the base speed: stop shaking.
    if (depthTarget_ <= 0.0f && depth_ <= 0.0f && fabsf(c - base) < 1.0f) {
      c = base;
      engaged_ = false;
    }
    last_ = c;
    return c;
  }

  bool engaged() const { return engaged_; }
  bool ceilLimited() const { return ceilLimited_; }
  float m() const { return m_; }
  float env() const { return env_; }
  float depth() const { return depth_; }
  float last() const { return last_; }

 private:
  // A depth outside 0..SHAKE_DEPTH_LIMIT cannot get in: the static_asserts above hold for the limit.
  static float depthFor(float depth) { return clampf(depth, 0.0f, SHAKE_DEPTH_LIMIT); }
  Rng rng_;
  Wander slow_, fast_;
  float last_ = 0.0f, m_ = 0.0f, env_ = 0.0f, depth_ = 0.0f, depthTarget_ = 0.0f;
  bool engaged_ = false, ceilLimited_ = false;
};

struct Update {
  bool send;       // call setSpeedInHz(hz) + applySpeedAcceleration()
  uint32_t hz;
};

// Per-move controller: eligibility, the update timer, and what to send.
class Move {
 public:
  // Call right after moveTo() succeeded for a RUN move from rest. startPos and targetPos
  // are the move's end points; baseHz and accel are the values just given to the stepper.
  void begin(uint32_t seed, uint32_t nowMs, int32_t startPos, int32_t targetPos,
             float baseHz, float accel, float depth) {
    shaker_.begin(seed, baseHz, depth);
    startPos_ = startPos;
    targetPos_ = targetPos;
    lastMs_ = nowMs;
    sentHz_ = (uint32_t)(baseHz + 0.5f);
    float a = accel > 1.0f ? accel : 1.0f;
    float rampDist = baseHz * baseHz / (2.0f * a);
    float dist = (float)absDiff(targetPos, startPos);
    eligible_ = dist >= SHAKE_MIN_MOVE_RAMPS * rampDist;   // a full trapezoid exists
  }

  // Shake off: another move started, the move was stopped, or a sensor tripped.
  void end() { eligible_ = false; }

  bool eligible() const { return eligible_; }
  // True while the stepper's speed command is the shaker's (not the slider's).
  bool engaged() const { return eligible_ && shaker_.engaged(); }
  const Shaker &shaker() const { return shaker_; }

  // The speed slider changed while not engaged and the caller applied baseHz itself.
  void syncBase(uint32_t baseHz) {
    shaker_.syncBase((float)baseHz);
    sentHz_ = baseHz;
  }

  // frontierPos: the position after the queued commands complete (the ramp generator's
  // view). baseHz and accel are what is applied to the stepper right now.
  Update update(uint32_t nowMs, int32_t frontierPos, uint32_t baseHz, uint32_t accel,
                float depth, float maxHz) {
    Update u = { false, 0 };
    if (!eligible_) return u;
    uint32_t elapsed = nowMs - lastMs_;
    if (elapsed < SHAKE_UPDATE_MS) return u;
    lastMs_ = nowMs;

    Inputs in;
    in.dt = (float)elapsed / 1000.0f;
    in.baseHz = (float)baseHz;
    in.accel = (float)accel;
    in.movedSteps = (float)absDiff(frontierPos, startPos_);
    in.remainingSteps = (float)absDiff(targetPos_, frontierPos);
    in.depth = depth;
    in.maxHz = maxHz;
    float c = shaker_.step(in);

    uint32_t hz = (uint32_t)(shaker_.engaged() ? c + 0.5f : (float)baseHz);
    if (hz < 1) hz = 1;
    if (hz != sentHz_) {
      sentHz_ = hz;
      u.send = true;
      u.hz = hz;
    }
    return u;
  }

 private:
  static int32_t absDiff(int32_t a, int32_t b) { return a >= b ? a - b : b - a; }
  Shaker shaker_;
  int32_t startPos_ = 0, targetPos_ = 0;
  uint32_t lastMs_ = 0, sentHz_ = 0;
  bool eligible_ = false;
};

}  // namespace shake
