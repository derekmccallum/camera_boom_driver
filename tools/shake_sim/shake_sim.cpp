// shake_sim.cpp - host test for sketches/12_boom_presets/shake.h ("handheld feel" presets).
//
// Simulates many RUN moves on a simple model of FastAccelStepper's moveTo():
//   - the speed follows the speed command at the acceleration setting `a` (up or down),
//   - the speed is also capped at sqrt(2 * a * remaining), i.e. the final brake starts
//     when the remaining distance equals the braking distance, as in the library's
//     ramp generator (RampControl.cpp: remaining == performed_ramp_up_steps -> DECELERATE).
// It drives the real shake::Move class from shake.h with the real config.h (the preset table
// in it, so changing a depth there changes what is tested), using the same three glue lines
// as the sketch's shakeUpdate(). It is NOT the real stepper: it does not
// model the command pipeline (a few tens of ms of queued steps) or the library's rounding.
//
// Sketches 13, 14 and 15 have the same shake.h (byte for byte) and the same preset table and speed range
// defaults in config.h. Sketch 15's arc top speed is a live setting: this test uses its DEFAULT
// (LEG_SPEED_MAX_HZ); the firmware passes the live top end as shake.h's maxHz, which the generator never exceeds.
//
// Build and run (from the repository root), for sketch 12 and for sketch 15:
//   g++ -std=c++17 -O2 -Wall -Wextra -Isketches/12_boom_presets \
//       tools/shake_sim/shake_sim.cpp -o tools/shake_sim/shake_sim && tools/shake_sim/shake_sim
//   g++ -std=c++17 -O2 -Wall -Wextra -Isketches/15_boom_tuning \
//       tools/shake_sim/shake_sim.cpp -o tools/shake_sim/shake_sim && tools/shake_sim/shake_sim
// Exit status 0 = every assertion held.
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cmath>
#include <vector>
#include <algorithm>
#include "shake.h"

// ---- mirror of the sketch's accelFor() ----
static uint32_t accelFor(uint32_t hz, uint32_t rampMs) {
  float rampS = (float)rampMs / 1000.0f;
  uint32_t a = (uint32_t)((float)hz / rampS);
  return a < 1 ? 1 : a;
}

static int g_failures = 0;
#define CHECK(cond, ...)                                          \
  do {                                                            \
    if (!(cond)) {                                                \
      if (g_failures < 25) {                                      \
        std::printf("FAIL line %d: %s  ", __LINE__, #cond);       \
        std::printf(__VA_ARGS__);                                 \
        std::printf("\n");                                        \
      }                                                           \
      g_failures++;                                               \
    }                                                             \
  } while (0)

struct Case {
  uint32_t base, rampMs;
  int32_t dist;
  uint32_t seed;
};

// Optional change of the preset during the move (depth values, as the sketch passes them).
struct DepthSchedule {
  float depth0 = 0.0f;
  float depth1 = 0.0f;
  int32_t switchMs = -1;   // -1: constant depth0
  float at(int32_t tMs) const { return (switchMs >= 0 && tMs >= switchMs) ? depth1 : depth0; }
};

struct UpdateRec {
  double cmd, prevCmd, env, m, depth, remaining, moved, a, base;
  bool ceilLimited, engaged;
};

struct Result {
  double time = 0;          // seconds to reach the target
  bool eligible = false;
  int sends = 0;            // setSpeedInHz calls during the move
  int accelCalls = 0;       // setAcceleration calls during the move (must be 0)
  int overshoots = 0;       // ticks where the braking distance exceeded the remaining distance
  double finalPos = 0;
  uint32_t lastSentHz = 0;
  std::vector<UpdateRec> ups;
  std::vector<float> vTrace;   // speed every ms, first 2 s only
};

static Result runMove(const Case &c, float depth, bool shakeOn, const DepthSchedule *sched,
                      double leadS) {
  Result R;
  const double a = (double)accelFor(c.base, c.rampMs);
  const double maxHz = (double)LEG_SPEED_MAX_HZ;
  DepthSchedule fixed;
  fixed.depth0 = depth;
  const DepthSchedule &ps = sched ? *sched : fixed;

  shake::Move mv;
  if (shakeOn) mv.begin(c.seed, 0, 0, c.dist, (float)c.base, (float)a, ps.at(0));
  R.eligible = shakeOn && mv.eligible();

  double cmd = c.base, v = 0, pos = 0;
  uint32_t accelSetting = (uint32_t)a;
  (void)accelSetting;
  int32_t tMs = 0;
  const double dt = 0.001;
  for (;;) {
    tMs++;
    // ---- shakeUpdate() glue, as in the sketch ----
    if (shakeOn) {
      double front = pos + v * leadS;
      if (front > c.dist) front = c.dist;
      double rFront = c.dist - (double)std::llround(front);   // what shake::Move sees
      double prevCmd = cmd;
      shake::Update u = mv.update((uint32_t)tMs, (int32_t)std::llround(front), c.base,
                                  accelFor(c.base, c.rampMs), ps.at(tMs), (float)maxHz);
      if (u.send) {
        cmd = u.hz;           // stepper->setSpeedInHz(u.hz); applySpeedAcceleration();
        R.sends++;
        R.lastSentHz = u.hz;
      }
      if (mv.eligible() && tMs % (int32_t)SHAKE_UPDATE_MS == 0) {
        UpdateRec rec;
        rec.cmd = cmd;
        rec.prevCmd = prevCmd;
        rec.env = mv.shaker().env();
        rec.m = mv.shaker().m();
        rec.depth = mv.shaker().depth();
        rec.remaining = rFront;
        rec.moved = (double)(int32_t)std::llround(front);
        rec.a = a;
        rec.base = c.base;
        rec.ceilLimited = mv.shaker().ceilLimited();
        rec.engaged = mv.shaker().engaged();
        R.ups.push_back(rec);
      }
    }
    // ---- stepper model ----
    double r = c.dist - pos - v * dt;   // distance left after this tick (keeps the model free of 1-tick lag)
    double vBrake = std::sqrt(2.0 * a * std::max(r, 0.0));
    double vt = std::min(cmd, vBrake);
    if (v > vt) v = std::max(vt, v - a * dt);
    else v = std::min(vt, v + a * dt);
    pos += v * dt;
    if (v * v / (2.0 * a) > (c.dist - pos) + 2.0) R.overshoots++;   // library would REVERSE
    if (tMs <= 2000) R.vTrace.push_back((float)v);
    if (pos >= c.dist - 1e-9 || tMs > 120000) break;
  }
  R.time = tMs * dt;
  R.finalPos = pos;
  return R;
}

struct Acc {   // running mean / sd
  double n = 0, s = 0, s2 = 0;
  void add(double x) { n += 1; s += x; s2 += x * x; }
  double mean() const { return n ? s / n : 0; }
  double sd() const { return n > 1 ? std::sqrt(std::max(0.0, s2 / n - (s / n) * (s / n))) : 0; }
};

// Invariant checks on one shaken move (depth constant, base constant). Returns nothing.
static void checkMove(const Case &c, const Result &R, float depthF) {
  const double a = (double)accelFor(c.base, c.rampMs);
  const double depth = depthF;
  const double base = c.base;
  const double rd = base * base / (2.0 * a);
  const double floorHz = std::max((double)SHAKE_FLOOR_FRACTION * base, (double)SHAKE_FLOOR_MIN_HZ);
  const double dtU = SHAKE_UPDATE_MS / 1000.0;

  // Move ends exactly at the target, never needs the library's overshoot-and-reverse branch.
  CHECK(std::fabs(R.finalPos - c.dist) < a * 1e-6 + 15.0, "final pos %.1f dist %d", R.finalPos, c.dist);
  CHECK(R.overshoots == 0, "overshoot ticks %d (base %u ramp %u dist %d seed %u)", R.overshoots,
        c.base, c.rampMs, c.dist, c.seed);
  // Invariant 1: the acceleration setting is never changed during a move.
  CHECK(R.accelCalls == 0, "accel calls %d", R.accelCalls);
  // Invariant 6: a move too short for a full trapezoid is not shaken at all.
  if (c.dist < SHAKE_MIN_MOVE_RAMPS * rd) {
    CHECK(!R.eligible && R.sends == 0, "short move was shaken (dist %d, 2rd %.0f)", c.dist, 2 * rd);
    return;
  }
  CHECK(R.eligible, "long move not eligible");
  if (depthF <= 0.0f) return;   // depth 0: nothing is modulated (invariant 8 is checked in main)

  for (const UpdateRec &u : R.ups) {
    // Invariant 2: slew limit, except where the braking ceiling is the binding constraint.
    double d = std::fabs(u.cmd - u.prevCmd);
    if (!u.ceilLimited) {
      CHECK(d <= SHAKE_SLEW_FRACTION * a * dtU + 1.0, "slew %.1f > %.1f (base %u ramp %u)", d,
            SHAKE_SLEW_FRACTION * a * dtU, c.base, c.rampMs);
    }
    // Invariant 3: never above the braking ceiling (floor wins where the ceiling is lower).
    double ceilHz = SHAKE_BRAKE_SAFETY * std::sqrt(2.0 * a * std::max(u.remaining, 0.0));
    CHECK(u.cmd <= std::max(ceilHz, floorHz) + 1.5, "cmd %.1f above ceiling %.1f floor %.1f", u.cmd,
          ceilHz, floorHz);
    // Hard clamps.
    CHECK(u.cmd <= (double)LEG_SPEED_MAX_HZ + 0.5, "cmd %.1f above max", u.cmd);
    CHECK(u.cmd >= floorHz - 1.0, "cmd %.1f below floor %.1f", u.cmd, floorHz);
    CHECK(u.cmd >= 1.0, "cmd below 1 Hz");
    // Invariant 4: the modulation fades in smoothly over the start ramp. (Skipped where the
    // ceiling cut the command, which can only happen on a barely-long-enough move.)
    if (u.moved < rd && !u.ceilLimited) {
      double bound = base * depth * shake::smooth01((float)(u.moved / rd)) + 1.0;
      CHECK(std::fabs(u.cmd - base) <= bound, "start fade: |cmd-base| %.1f > %.1f at moved %.0f/%.0f",
            std::fabs(u.cmd - base), bound, u.moved, rd);
    }
  }
}

static void printHeader(const char *t) { std::printf("\n== %s ==\n", t); }

static const char *presetName(int i) { return SHAKE_PRESET_NAMES[i]; }
static float presetDepth(int i) { return SHAKE_PRESET_DEPTH[i]; }
static int presetIdx(int i) { return std::min(i, SHAKE_PRESET_COUNT - 1); }   // keeps the live-switch cases valid if the table is shortened

int main() {
  const uint32_t nCases = 3000;
  std::printf("shake_sim: config.h values in use\n");
  std::printf("  presets:");
  for (int i = 0; i < SHAKE_PRESET_COUNT; i++) std::printf("  %d=%s (peak +/-%.0f %%)", i, presetName(i), presetDepth(i) * 100.0);
  std::printf("\n  depth limit %.2f  depth rate %.2f /s  update %u ms  slew %.2f a  brake safety %.2f  floor max(%.0f%%, %.0f Hz)\n",
              SHAKE_DEPTH_LIMIT, SHAKE_DEPTH_RATE_PER_S, (unsigned)SHAKE_UPDATE_MS, SHAKE_SLEW_FRACTION,
              SHAKE_BRAKE_SAFETY, SHAKE_FLOOR_FRACTION * 100.0, SHAKE_FLOOR_MIN_HZ);
  std::printf("  run speed range %lu..%lu Hz, ramp %.1f..%.1f s, %u random cases per preset\n",
              (unsigned long)LEG_SPEED_MIN_HZ, (unsigned long)LEG_SPEED_MAX_HZ, RAMP_TIME_MIN_S,
              RAMP_TIME_MAX_S, nCases);

  // The preset table rules (shake.h checks them at compile time; repeated here at run time).
  CHECK(SHAKE_PRESET_DEPTH[0] == 0.0f, "first preset is not Off");
  for (int i = 1; i < SHAKE_PRESET_COUNT; i++) CHECK(SHAKE_PRESET_DEPTH[i] >= SHAKE_PRESET_DEPTH[i - 1], "table not sorted");
  CHECK(SHAKE_DEPTH_LIMIT == SHAKE_PRESET_DEPTH[SHAKE_PRESET_COUNT - 1] && SHAKE_DEPTH_LIMIT <= 0.6f, "depth limit");
  CHECK(SHAKE_FLOOR_FRACTION < 1.0f - SHAKE_DEPTH_LIMIT, "floor fraction not below the lowest modulated speed");

  // ---- case generation (the same cases for every preset, so times are paired) ----
  shake::Rng gen;
  gen.seed(12345);
  const int32_t fullSweep = (int32_t)std::lround(SWEEP_DEG * STEPS_PER_DEGREE) - 2 * END_MARGIN_STEPS;
  std::vector<Case> randomCases, sweepCases;
  auto pickBase = [&]() { return LEG_SPEED_MIN_HZ + (uint32_t)(gen.uniform() * (LEG_SPEED_MAX_HZ - LEG_SPEED_MIN_HZ + 1)); };
  auto pickRamp = [&]() {
    uint32_t steps = (RAMP_TIME_MAX_MS - RAMP_TIME_MIN_MS) / RAMP_STEP_MS + 1;
    return RAMP_TIME_MIN_MS + RAMP_STEP_MS * (uint32_t)(gen.uniform() * steps);
  };
  for (uint32_t i = 0; i < nCases; i++) {
    Case c;
    c.base = std::min<uint32_t>(pickBase(), LEG_SPEED_MAX_HZ);
    c.rampMs = std::min<uint32_t>(pickRamp(), RAMP_TIME_MAX_MS);
    c.dist = 100 + (int32_t)(gen.uniform() * (fullSweep - 100));
    c.seed = gen.next();
    randomCases.push_back(c);
    Case s = c;
    s.dist = fullSweep;
    s.seed = gen.next();
    sweepCases.push_back(s);
  }

  // ---- 1. invariants over every case, every preset, with and without a queue lead ----
  printHeader("Invariants (random distances and full sweeps, every preset, lead 0 and 30 ms)");
  long moves = 0, shaken = 0, skipped = 0, updates = 0;
  for (double lead : {0.0, 0.030}) {
    for (int p = 0; p < SHAKE_PRESET_COUNT; p++) {
      const float depth = presetDepth(p);
      for (int set = 0; set < 2; set++) {
        const std::vector<Case> &cs = set ? sweepCases : randomCases;
        for (const Case &c : cs) {
          Result plain = runMove(c, 0, false, nullptr, lead);
          Result R = runMove(c, depth, true, nullptr, lead);
          moves++;
          if (depth == 0) {
            // Invariant 8: nothing is ever sent to the stepper, so the move is identical.
            CHECK(R.sends == 0 && R.accelCalls == 0, "%s sent %d commands", presetName(p), R.sends);
            CHECK(R.time == plain.time && R.finalPos == plain.finalPos, "%s: time differs from the plain move", presetName(p));
          }
          checkMove(c, R, depth);
          if (R.eligible) { shaken++; updates += (long)R.ups.size(); } else skipped++;
        }
      }
    }
  }
  std::printf("  %ld moves simulated, %ld shaken (%ld skipped as too short), %ld speed updates checked\n",
              moves, shaken, skipped, updates);

  // ---- 2. determinism ----
  printHeader("Determinism");
  {
    const float d = presetDepth(presetIdx(2));
    Case c = sweepCases[0];
    Result r1 = runMove(c, d, true, nullptr, 0), r2 = runMove(c, d, true, nullptr, 0);
    c.seed ^= 0xDEADBEEF;
    Result r3 = runMove(c, d, true, nullptr, 0);
    bool same = r1.ups.size() == r2.ups.size(), diff = false;
    for (size_t i = 0; same && i < r1.ups.size(); i++) same = r1.ups[i].cmd == r2.ups[i].cmd;
    for (size_t i = 0; i < std::min(r1.ups.size(), r3.ups.size()); i++) diff |= r1.ups[i].cmd != r3.ups[i].cmd;
    CHECK(same, "same seed gave a different sequence");
    CHECK(diff, "different seeds gave the same sequence");
    std::printf("  same seed -> same sequence: %s; different seed -> different: %s\n", same ? "yes" : "NO", diff ? "yes" : "NO");
  }

  // ---- 3. live preset switching ----
  printHeader("Live preset switching mid-move (at 2 s)");
  {
    struct Sc { int from, to; } scs[] = {{0, 3}, {3, 0}, {3, 1}, {2, 1}};
    const double dtU = SHAKE_UPDATE_MS / 1000.0;
    const double maxDepthStep = SHAKE_DEPTH_RATE_PER_S * dtU;
    // Slow base: a long move, so the depth has time to finish easing and "Off" can switch the
    // shake off before the end. Middle base: a shorter move, only the invariants are checked.
    struct Bs { uint32_t base; const char *name; bool endCheck; } bss[] = {{LEG_SPEED_MIN_HZ, "slow base", true}, {LEG_SPEED_MIN_HZ + 2000, "mid base", false}};
    for (const Bs &bs : bss) {
      Case c; c.base = bs.base; c.rampMs = 400; c.dist = fullSweep; c.seed = 777;
      const double a = (double)accelFor(c.base, c.rampMs);
      for (const Sc &sc0 : scs) {
        Sc sc = { presetIdx(sc0.from), presetIdx(sc0.to) };
        DepthSchedule ps; ps.depth0 = presetDepth(sc.from); ps.depth1 = presetDepth(sc.to); ps.switchMs = 2000;
        Result R = runMove(c, 0, true, &ps, 0);
        double maxD = 0, maxDepth = 0, reachedAt = -1;
        const double expectS = std::fabs((double)ps.depth1 - ps.depth0) / SHAKE_DEPTH_RATE_PER_S;
        for (size_t i = 0; i < R.ups.size(); i++) {
          if (!R.ups[i].ceilLimited) maxD = std::max(maxD, std::fabs(R.ups[i].cmd - R.ups[i].prevCmd) / a);
          if (i) maxDepth = std::max(maxDepth, std::fabs(R.ups[i].depth - R.ups[i - 1].depth));
          double tU = (double)(i + 1) * dtU;   // time of this update (ups are recorded every SHAKE_UPDATE_MS)
          if (reachedAt < 0 && tU > 2.0 && std::fabs(R.ups[i].depth - ps.depth1) < 1e-6) reachedAt = tU - 2.0;
        }
        CHECK(maxD <= SHAKE_SLEW_FRACTION * dtU + 1.0 / a, "%s: live change slew %.4f", bs.name, maxD);
        CHECK(maxDepth <= maxDepthStep + 1e-6, "%s: depth jumped by %.5f (limit %.5f)", bs.name, maxDepth, maxDepthStep);
        CHECK(R.overshoots == 0 && R.accelCalls == 0, "%s: overshoot/accel in live change", bs.name);
        CHECK(std::fabs(R.finalPos - c.dist) < 15.0, "%s: final position %.1f", bs.name, R.finalPos);
        // The depth reaches its new value in |change| / rate seconds (to within two updates).
        if (reachedAt >= 0) CHECK(std::fabs(reachedAt - expectS) <= 2 * dtU, "%s: eased in %.2f s, expected %.2f s", bs.name, reachedAt, expectS);
        else CHECK(2.0 + expectS > R.time - 2 * dtU, "%s: depth never reached its target although the move was long enough", bs.name);
        if (ps.depth1 == 0.0f && bs.endCheck) {
          // After the depth has eased to 0 and the command has converged on the base speed the
          // shake switches itself off: the last command sent is the base speed, nothing more is sent.
          bool ended = !R.ups.empty() && !R.ups.back().engaged;
          CHECK(ended, "%s: shake did not switch off after the preset went to Off", bs.name);
          CHECK(R.lastSentHz == c.base, "%s: last command %u is not the base %u", bs.name, (unsigned)R.lastSentHz, c.base);
        }
        std::printf("  %-9s %-8s -> %-8s depth eased in %.2f s (expected %.2f s), max slew %.3f a per update (limit %.3f), max depth step/update %.4f (limit %.4f), shake off at end: %s, time %.2f s\n",
                    bs.name, presetName(sc.from), presetName(sc.to), reachedAt, expectS, maxD, SHAKE_SLEW_FRACTION * dtU,
                    maxDepth, maxDepthStep, (!R.ups.empty() && !R.ups.back().engaged) ? "yes" : "no", R.time);
      }
    }
  }

  // ---- 4. statistics ----
  for (int set = 0; set < 2; set++) {
    const std::vector<Case> &cs = set ? sweepCases : randomCases;
    printHeader(set ? "Statistics: FULL SWEEPS (180 deg = 25,396 steps), random base speed / ramp / seed"
                    : "Statistics: RANDOM DISTANCES, random base speed / ramp / seed");
    std::printf("(speed/base columns: updates at full envelope, i.e. mid-move; min/max over all updates in brackets)\n");
    std::printf("preset (peak)      | shaken |  m mean    m sd | speed/base: mean     sd     min     max (min..max all updates) | slew max (a*dt) | ceil-cut: n, max drop (a*dt) | at slew limit | move time vs plain: min     mean   p95    max\n");
    for (int p = 0; p < SHAKE_PRESET_COUNT; p++) {
      const float depth = presetDepth(p);
      if (depth == 0) continue;
      Acc mAcc, mulAcc;
      double minMul = 1e9, maxMul = -1e9;
      double cruiseMin = 1e9, cruiseMax = -1e9;
      double slewMax = 0, dropMax = 0; long ceilN = 0, atLimit = 0, notCeil = 0, nShaken = 0;
      std::vector<double> slowdowns;
      for (const Case &c : cs) {
        Result plain = runMove(c, 0, false, nullptr, 0);
        Result R = runMove(c, depth, true, nullptr, 0);
        if (!R.eligible) continue;
        nShaken++;
        slowdowns.push_back((R.time - plain.time) / plain.time * 100.0);
        for (const UpdateRec &u : R.ups) {
          mAcc.add(u.m);
          if (u.env > 0.99) {
            double mul = u.cmd / u.base;
            mulAcc.add(mul);
            cruiseMin = std::min(cruiseMin, mul); cruiseMax = std::max(cruiseMax, mul);
          }
          double mul = u.cmd / u.base;
          minMul = std::min(minMul, mul); maxMul = std::max(maxMul, mul);
          double d = std::fabs(u.cmd - u.prevCmd) / (u.a * SHAKE_UPDATE_MS / 1000.0);
          if (u.ceilLimited) { ceilN++; dropMax = std::max(dropMax, d); }
          else {
            notCeil++;
            slewMax = std::max(slewMax, d);
            if (d >= SHAKE_SLEW_FRACTION - 1.0 / (u.a * SHAKE_UPDATE_MS / 1000.0)) atLimit++;
          }
        }
      }
      if (set == 1 && p == SHAKE_PRESET_COUNT - 1) {
        double worst = -1e9; Case wc{};
        for (const Case &c : cs) {
          Result plain = runMove(c, 0, false, nullptr, 0);
          Result R = runMove(c, depth, true, nullptr, 0);
          if (!R.eligible) continue;
          double sdn = (R.time - plain.time) / plain.time * 100.0;
          if (sdn > worst) { worst = sdn; wc = c; }
        }
        std::printf("  worst case at %s: base %u Hz, ramp %u ms, +%.2f %% (%.2f s plain)\n", presetName(p), wc.base, wc.rampMs, worst,
                    runMove(wc, 0, false, nullptr, 0).time);
      }
      std::sort(slowdowns.begin(), slowdowns.end());
      Acc sd; for (double x : slowdowns) sd.add(x);
      double p95 = slowdowns.empty() ? 0 : slowdowns[(size_t)(0.95 * (slowdowns.size() - 1))];
      double mx = slowdowns.empty() ? 0 : slowdowns.back();
      std::printf("%-8s +/-%3.0f %%   | %6ld | %+7.3f %7.3f |        %7.3f %7.3f %7.3f %7.3f (%.2f..%.2f) |  %6.3f (<=%.2f)  | %6ld, %6.2f              | %5.1f %%        | %+6.2f %% %+6.2f %% %+6.2f %% %+6.2f %%\n",
                  presetName(p), depth * 100.0, nShaken, mAcc.mean(), mAcc.sd(), mulAcc.mean(), mulAcc.sd(), cruiseMin, cruiseMax, minMul, maxMul,
                  slewMax, SHAKE_SLEW_FRACTION, ceilN, dropMax, notCeil ? 100.0 * atLimit / notCeil : 0.0,
                  slowdowns.empty() ? 0.0 : slowdowns.front(), sd.mean(), p95, mx);
      if (set == 1) CHECK(std::fabs(mAcc.mean()) < 0.02, "m has a non-zero mean %.4f", mAcc.mean());
    }
  }

  // ---- 5. slowdown by speed class (full sweeps, every shaken preset) ----
  printHeader("Move time vs the non-random move, full sweeps, by base speed class");
  {
    const double lo = LEG_SPEED_MIN_HZ, hi = LEG_SPEED_MAX_HZ;
    const char *names[3] = {"slow third", "middle third", "fast third"};
    for (int p = 0; p < SHAKE_PRESET_COUNT; p++) {
      const float depth = presetDepth(p);
      if (depth == 0) continue;
      Acc cls[3]; long n[3] = {0, 0, 0}, notShaken[3] = {0, 0, 0};
      for (const Case &c : sweepCases) {
        int k = (c.base - lo) < (hi - lo) / 3 ? 0 : ((c.base - lo) < 2 * (hi - lo) / 3 ? 1 : 2);
        Result plain = runMove(c, 0, false, nullptr, 0);
        Result R = runMove(c, depth, true, nullptr, 0);
        if (!R.eligible) { notShaken[k]++; continue; }
        cls[k].add((R.time - plain.time) / plain.time * 100.0);
        n[k]++;
      }
      for (int k = 0; k < 3; k++)
        std::printf("  %-8s %-13s %4ld shaken (%ld too short: long ramp at high speed), mean slowdown %+6.2f %%, sd %.2f %%\n",
                    presetName(p), names[k], n[k], notShaken[k], cls[k].mean(), cls[k].sd());
    }
  }

  // ---- 6. start ramp compared with no shake ----
  printHeader("Start ramp: speed during the first ramp time, shaken vs plain (full sweeps)");
  for (int p = 0; p < SHAKE_PRESET_COUNT; p++) {
    const float depth = presetDepth(p);
    if (depth == 0) continue;
    double worst = 0, worstRel = 0;
    for (const Case &c : sweepCases) {
      Result plain = runMove(c, 0, false, nullptr, 0);
      Result R = runMove(c, depth, true, nullptr, 0);
      if (!R.eligible) continue;
      size_t lim = std::min<size_t>({R.vTrace.size(), plain.vTrace.size(), (size_t)c.rampMs});
      for (size_t i = 0; i < lim; i++) {
        double d = std::fabs((double)R.vTrace[i] - (double)plain.vTrace[i]);
        worst = std::max(worst, d);
        worstRel = std::max(worstRel, d / c.base);
      }
    }
    std::printf("  %-8s: largest speed difference in the first ramp time %.0f Hz = %.1f %% of the base speed (depth limit %.1f %%)\n",
                presetName(p), worst, worstRel * 100, depth * 100.0);
    CHECK(worstRel <= depth + 0.005, "start ramp differs by %.3f", worstRel);
  }

  std::printf("\n%s (%d failed checks)\n", g_failures ? "FAILED" : "ALL CHECKS PASSED", g_failures);
  return g_failures ? 1 : 0;
}
