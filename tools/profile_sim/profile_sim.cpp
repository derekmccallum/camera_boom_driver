// profile_sim.cpp - host test for sketches/14_boom_radius_profile/profile.h (the radius profile maths).
// Checks: the three shapes hit their start, mid and end radii; continuity at p0 and p1; the slope
// against a numeric derivative; the feasibility numbers against a brute-force numeric derivative of
// r(t) for a simulated boom move; Outer / Inner clamping; the follower against a SIMPLIFIED model of
// a FastAccelStepper moveTo() (accelerate to the speed limit, brake to stop at the target, decelerate
// and reverse when the target is behind). The model is not the library: the bench test decides.
//
// Build and run (from the repository root):
//   g++ -std=c++17 -O2 -Wall -Wextra -Isketches/14_boom_radius_profile \
//       tools/profile_sim/profile_sim.cpp -o tools/profile_sim/profile_sim && tools/profile_sim/profile_sim
// Exit status 0 = every check held.
#include <cstdio>
#include <cmath>
#include <algorithm>
#include <vector>
#include "profile.h"

static int g_fail = 0, g_run = 0;
#define CHECK(cond) do { g_run++; if (!(cond)) { g_fail++; std::printf("FAIL line %d: %s\n", __LINE__, #cond); } } while (0)
static bool near(double a, double b, double tol) { return std::fabs(a - b) <= tol; }

using namespace profile;
static const float P0 = PROFILE_START_FRAC, P1 = PROFILE_END_FRAC;

// ---- A simulated boom move: trapezoid (accel a, cruise v), optionally with a slow speed wander of
// +/- depth (like the handheld feel), its rate of change limited to the acceleration. ----
struct Boom {
  double dist, base, accel, depth, wanderHz;
  double x = 0, v = 0, t = 0;
  double cmdAt(double tt) const { return base * (1.0 + depth * std::sin(2.0 * M_PI * wanderHz * tt)); }
  void step(double dt) {
    double rem = dist - x;
    double cmd = cmdAt(t);
    double brakeV = std::sqrt(std::max(0.0, 2.0 * accel * rem));
    double want = std::min(cmd, brakeV);
    if (v < want) v = std::min(want, v + accel * dt);
    else v = std::max(want, v - accel * dt);
    x += v * dt;
    if (x > dist) { x = dist; v = 0; }
    t += dt;
  }
  bool done() const { return dist - x < 0.5 && v < 1.0; }
};

// Brute-force peak |dr/dt| and |d2r/dt2| of the profile for a boom move (dt = 1 ms, central differences).
static void bruteForce(Mode m, float outer, float inner, Boom b, double &vMax, double &aMax) {
  const double dt = 0.001;
  std::vector<double> r;
  while (!b.done() && b.t < 120) {
    r.push_back(radiusAt(m, outer, inner, (float)(b.x / b.dist)));
    b.step(dt);
  }
  r.push_back(radiusAt(m, outer, inner, 1.0f));
  vMax = aMax = 0;
  for (size_t i = 1; i + 1 < r.size(); i++) {
    vMax = std::max(vMax, std::fabs(r[i + 1] - r[i - 1]) / (2 * dt));
  }
  // Second derivative over a wider stencil (5 ms) so the 1 ms integration steps do not dominate.
  const size_t h = 5;
  for (size_t i = h; i + h < r.size(); i++) {
    aMax = std::max(aMax, std::fabs(r[i + h] - 2 * r[i] + r[i - h]) / ((h * dt) * (h * dt)));
  }
}

// ---- Simplified FastAccelStepper moveTo() model for the carriage (mm units). ----
struct Carriage {
  double x = 0, v = 0;   // mm, mm/s (signed)
  void step(double target, double vLim, double accel, double dt) {
    double d = target - x;
    int dir = d > 1e-9 ? 1 : (d < -1e-9 ? -1 : 0);
    double sp = std::fabs(v);
    int vdir = v > 0 ? 1 : (v < 0 ? -1 : 0);
    if (vdir != 0 && dir != vdir) {                 // target behind (or reached while moving): decelerate, then reverse
      sp = std::max(0.0, sp - accel * dt);
      v = vdir * sp;
    } else if (dir != 0) {
      double brake = sp * sp / (2 * accel);
      if (std::fabs(d) <= brake) sp = std::max(0.0, sp - accel * dt);
      else if (sp < vLim) sp = std::min(vLim, sp + accel * dt);
      else sp = std::max(vLim, sp - accel * dt);
      v = dir * sp;
    }
    double nx = x + v * dt;
    if (dir != 0 && vdir == dir && ((dir > 0 && nx > target) || (dir < 0 && nx < target)) && std::fabs(v) < accel * dt * 2) {
      nx = target; v = 0;                            // arrived
    }
    x = nx;
  }
};

struct TrackResult { double maxErr; double endErr; double maxSpeed; double minPos; double maxPos; double errAtBoomEnd; };

// Run the follower on a simulated boom move; the loop() tick is PROFILE_UPDATE_MS.
static TrackResult track(Mode m, float outer, float inner, Boom b, float accel, float vMax) {
  Carriage c;
  c.x = startRadius(m, outer, inner);
  const double dt = 0.0005;
  double nextTick = 0;
  double target = c.x, speed = PROFILE_FOLLOW_MIN_MMPS;
  TrackResult r{ 0, 0, 0, 1e9, -1e9, 0 };
  float lo = std::min(outer, inner), hi = std::max(outer, inner);
  while (!b.done() && b.t < 120) {
    if (b.t >= nextTick) {
      nextTick += PROFILE_UPDATE_MS / 1000.0;
      float p = (float)(b.x / b.dist);
      float rDes = radiusAt(m, outer, inner, p);
      float vff = slopeAt(m, outer, inner, p) * (float)(b.v / b.dist);
      FollowCmd cmd = followCommand(rDes, vff, (float)c.x, lo, hi, PROFILE_TRACK_GAIN_PER_S,
                                    PROFILE_FOLLOW_MIN_MMPS, vMax, accel, PROFILE_LEAD_BRAKING_FACTOR);
      target = cmd.targetMm; speed = cmd.speedMmps;
      r.maxErr = std::max(r.maxErr, std::fabs(rDes - c.x));   // measured as the firmware does: at each tick
    }
    c.step(target, speed, accel, dt);
    b.step(dt);
    r.maxSpeed = std::max(r.maxSpeed, std::fabs(c.v));
    r.minPos = std::min(r.minPos, c.x);
    r.maxPos = std::max(r.maxPos, c.x);
  }
  r.errAtBoomEnd = std::fabs(endRadius(m, outer, inner) - c.x);
  // Final settle (the firmware sends moveTo(end radius) once the boom has arrived).
  for (int i = 0; i < 20000; i++) c.step(endRadius(m, outer, inner), 30.0, accel, dt);
  r.endErr = std::fabs(endRadius(m, outer, inner) - c.x);
  return r;
}

int main() {
  const float O = 120.0f, I = 70.0f;   // a 50 mm span

  // ---- Start, mid and end radii ----
  CHECK(near(radiusAt(DIP, O, I, 0.0f), O, 1e-4));
  CHECK(near(radiusAt(DIP, O, I, 0.5f), I, 1e-4));
  CHECK(near(radiusAt(DIP, O, I, 1.0f), O, 1e-4));
  CHECK(near(radiusAt(OUT_IN, O, I, 0.0f), O, 1e-4));
  CHECK(near(radiusAt(OUT_IN, O, I, 0.5f), (O + I) / 2, 1e-4));
  CHECK(near(radiusAt(OUT_IN, O, I, 1.0f), I, 1e-4));
  CHECK(near(radiusAt(IN_OUT, O, I, 0.0f), I, 1e-4));
  CHECK(near(radiusAt(IN_OUT, O, I, 0.5f), (O + I) / 2, 1e-4));
  CHECK(near(radiusAt(IN_OUT, O, I, 1.0f), O, 1e-4));
  for (Mode m : { DIP, OUT_IN, IN_OUT }) {
    CHECK(near(radiusAt(m, O, I, 0.0f), startRadius(m, O, I), 1e-4));
    CHECK(near(radiusAt(m, O, I, 1.0f), endRadius(m, O, I), 1e-4));
    // Holds before p0 and after p1.
    for (float p = 0; p <= P0; p += 0.01f) CHECK(near(radiusAt(m, O, I, p), startRadius(m, O, I), 1e-4));
    for (float p = P1; p <= 1.0f; p += 0.01f) CHECK(near(radiusAt(m, O, I, p), endRadius(m, O, I), 1e-3));
    // Continuity at p0 and p1 (value and slope go to zero there: the cosine starts and ends flat).
    CHECK(near(radiusAt(m, O, I, P0 - 1e-5f), radiusAt(m, O, I, P0 + 1e-5f), 1e-3));
    CHECK(near(radiusAt(m, O, I, P1 - 1e-5f), radiusAt(m, O, I, P1 + 1e-5f), 1e-3));
    float peakSlope = k1(m) * (O - I) / (P1 - P0);
    CHECK(std::fabs(slopeAt(m, O, I, P0 + 1e-4f)) < 0.01f * peakSlope);
    CHECK(std::fabs(slopeAt(m, O, I, P1 - 1e-4f)) < 0.01f * peakSlope);
    CHECK(slopeAt(m, O, I, P0) == 0.0f && slopeAt(m, O, I, P1) == 0.0f);
    // Always inside [Inner, Outer].
    for (float p = 0; p <= 1.0f; p += 0.001f) {
      float r = radiusAt(m, O, I, p);
      CHECK(r >= I - 1e-3f && r <= O + 1e-3f);
    }
    // Slope against a numeric derivative.
    double worst = 0;
    for (float p = 0.02f; p < 0.98f; p += 0.003f) {
      double h = 1e-3;
      double num = (radiusAt(m, O, I, (float)(p + h)) - radiusAt(m, O, I, (float)(p - h))) / (2 * h);
      if (std::fabs(p - P0) > 0.01 && std::fabs(p - P1) > 0.01) worst = std::max(worst, std::fabs(num - slopeAt(m, O, I, p)));
    }
    CHECK(worst < 0.5);   // mm per unit p, against peak slopes of 98 to 196
  }
  // Monotonic one-way shapes.
  for (float p = 0; p < 1.0f; p += 0.001f) {
    CHECK(radiusAt(OUT_IN, O, I, p + 0.001f) <= radiusAt(OUT_IN, O, I, p) + 1e-4f);
    CHECK(radiusAt(IN_OUT, O, I, p + 0.001f) >= radiusAt(IN_OUT, O, I, p) - 1e-4f);
  }
  // Progress.
  CHECK(progress(500, 0, 1000) == 0.5f);
  CHECK(progress(500, 1000, 0) == 0.5f);
  CHECK(progress(-10, 0, 1000) == 0.0f);
  CHECK(progress(1100, 0, 1000) == 1.0f);
  CHECK(progress(5, 5, 5) == 1.0f);
  CHECK(!validMode(-1) && validMode(0) && validMode(3) && !validMode(4));

  // ---- Feasibility against brute force ----
  // 1. Boom at constant speed through the whole window (short ramp): the formulas are exact.
  {
    Boom b{ 15600, 4571, 4571 / 0.4, 0, 0 };
    for (Mode m : { DIP, OUT_IN, IN_OUT }) {
      double vB, aB;
      bruteForce(m, O, I, b, vB, aB);
      Feasibility f = feasibility(m, O - I, 15600, 4571, 4571 / 0.4f, 0, 1e9f, P0, P1, 1e9f, 1e9f);
      CHECK(f.valid && !f.boomAccelInWindow);
      std::printf("  constant speed, %-17s: need %.1f mm/s (brute force %.1f), %.1f mm/s^2 (brute force %.1f), T_active %.2f s\n",
                  MODE_NAMES[m], f.needSpeedMmps, vB, f.needAccelMmps2, aB, f.tActiveS);
      CHECK(near(vB, f.needSpeedMmps, 0.01 * f.needSpeedMmps));
      CHECK(near(aB, f.needAccelMmps2, 0.02 * f.needAccelMmps2));
    }
  }
  // 2. Long ramp reaching into the window, and 3. a speed wander (handheld feel): the bound holds.
  {
    Boom ramped{ 15600, 4571, 4571 / 2.0, 0, 0 };
    Boom wander{ 15600, 4571, 4571 / 0.4, 0.35, 0.6 };
    for (int k = 0; k < 2; k++) {
      Boom b = k == 0 ? ramped : wander;
      float depth = k == 0 ? 0.0f : 0.35f;
      for (Mode m : { DIP, OUT_IN, IN_OUT }) {
        double vB, aB;
        bruteForce(m, O, I, b, vB, aB);
        Feasibility f = feasibility(m, O - I, 15600, 4571, (float)b.accel, depth, 1e9f, P0, P1, 1e9f, 1e9f);
        CHECK(f.boomAccelInWindow);
        std::printf("  %s, %-17s: need %.1f mm/s (brute force %.1f), %.1f mm/s^2 (brute force %.1f)\n",
                    k == 0 ? "2.0 s ramp    " : "speed wander  ", MODE_NAMES[m], f.needSpeedMmps, vB, f.needAccelMmps2, aB);
        CHECK(vB <= f.needSpeedMmps * 1.001);
        CHECK(aB <= f.needAccelMmps2 * 1.02);
      }
    }
  }
  // Largest span: exactly at the limit, and linear in the span.
  {
    Feasibility f = feasibilityCfg(DIP, 50, 15600, 4571, 11428, 0, LEG_SPEED_MAX_HZ);
    CHECK(f.valid);
    Feasibility g = feasibilityCfg(DIP, f.maxSpanMm, 15600, 4571, 11428, 0, LEG_SPEED_MAX_HZ);
    CHECK(g.ok);
    CHECK(near(std::max(g.needSpeedMmps / g.limitSpeedMmps, g.needAccelMmps2 / g.limitAccelMmps2), 1.0, 1e-3));
    Feasibility h = feasibilityCfg(DIP, f.maxSpanMm * 1.01f, 15600, 4571, 11428, 0, LEG_SPEED_MAX_HZ);
    CHECK(!h.ok);
    Feasibility d = feasibilityCfg(DIP, 100, 15600, 4571, 11428, 0, LEG_SPEED_MAX_HZ);
    CHECK(near(d.needSpeedMmps, 2 * f.needSpeedMmps, 1e-3) && near(d.maxSpanMm, f.maxSpanMm, 1e-3));
    CHECK(near(f.limitSpeedMmps, PROFILE_SPEED_MARGIN * CARRIAGE_SPEED_MAX, 1e-4));
    CHECK(near(f.limitAccelMmps2, PROFILE_SPEED_MARGIN * CARRIAGE_FOLLOW_ACCEL_MAX, 1e-4));
    // The handheld feel makes the boom up to (1 + depth) faster, capped at its top speed.
    Feasibility s = feasibilityCfg(DIP, 50, 15600, 4571, 11428, 0.35f, LEG_SPEED_MAX_HZ);
    CHECK(near(s.tActiveS, f.tActiveS / 1.35, 1e-3));
    Feasibility c = feasibilityCfg(DIP, 50, 15600, (float)LEG_SPEED_MAX_HZ, 11428, 0.6f, LEG_SPEED_MAX_HZ);
    CHECK(near(c.tActiveS, 0.8 * 15600 / LEG_SPEED_MAX_HZ, 1e-3));
    // Off always passes; no move or no speed is invalid (refused).
    CHECK(feasibilityCfg(OFF, 50, 0, 0, 0, 0, 0).ok);
    CHECK(!feasibilityCfg(DIP, 50, 0, 4571, 11428, 0, 12000).valid && !feasibilityCfg(DIP, 50, 0, 4571, 11428, 0, 12000).ok);
    CHECK(!feasibilityCfg(DIP, 50, 15600, 0, 11428, 0, 12000).ok);
    // A dip needs twice the speed and four times the (constant-speed) acceleration of a one-way move.
    Feasibility one = feasibility(OUT_IN, 50, 15600, 4571, 11428, 0, 1e9f, P0, P1, 1e9f, 1e9f);
    Feasibility dip = feasibility(DIP, 50, 15600, 4571, 11428, 0, 1e9f, P0, P1, 1e9f, 1e9f);
    CHECK(near(dip.needSpeedMmps, 2 * one.needSpeedMmps, 1e-3));
    CHECK(near(dip.needAccelMmps2, 4 * one.needAccelMmps2, 1e-2));
    std::printf("  default slow boom (4571 Hz, 0.4 s ramp, 15600 steps, Off): largest dip %.1f mm, largest one-way %.1f mm\n",
                f.maxSpanMm, feasibilityCfg(OUT_IN, 50, 15600, 4571, 11428, 0, LEG_SPEED_MAX_HZ).maxSpanMm);
    std::printf("  fastest boom (%u Hz, 0.4 s ramp, 15600 steps, Off): largest dip %.1f mm, largest one-way %.1f mm\n",
                (unsigned)LEG_SPEED_MAX_HZ,
                feasibilityCfg(DIP, 50, 15600, (float)LEG_SPEED_MAX_HZ, LEG_SPEED_MAX_HZ / 0.4f, 0, LEG_SPEED_MAX_HZ).maxSpanMm,
                feasibilityCfg(OUT_IN, 50, 15600, (float)LEG_SPEED_MAX_HZ, LEG_SPEED_MAX_HZ / 0.4f, 0, LEG_SPEED_MAX_HZ).maxSpanMm);
  }

  // ---- Clamping ----
  {
    Pair p = clampPair(300, 50, 5, 245, 5);
    CHECK(p.ok && p.outer == 245 && p.inner == 50);
    p = clampPair(100, 0, 5, 245, 5);
    CHECK(p.inner == 5 && p.outer == 100);
    p = clampPair(100, 98, 5, 245, 5);
    CHECK(p.outer == 100 && p.inner == 95);
    p = clampPair(6, 3, 5, 245, 5);
    CHECK(p.outer == 10 && p.inner == 5);
    p = clampPair(100, 50, 5, 8, 5);
    CHECK(!p.ok);
    p = setOuter(60, 58, 5, 245, 5);   // pushes Inner down
    CHECK(p.ok && p.outer == 60 && p.inner == 55);
    p = setOuter(7, 6, 5, 245, 5);     // Outer cannot go below lo + span
    CHECK(p.outer == 10 && p.inner == 5);
    p = setOuter(1000, 50, 5, 245, 5);
    CHECK(p.outer == 245 && p.inner == 50);
    p = setInner(98, 100, 5, 245, 5);  // pushes Outer up
    CHECK(p.inner == 98 && p.outer == 103);
    p = setInner(243, 100, 5, 245, 5); // Inner cannot go above hi - span
    CHECK(p.inner == 240 && p.outer == 245);
    p = setInner(-4, 100, 5, 245, 5);
    CHECK(p.inner == 5 && p.outer == 100);
    // Every result keeps the rules.
    for (float a = -20; a < 280; a += 3.7f)
      for (float b = -20; b < 280; b += 4.3f) {
        Pair q = clampPair(a, b, 5, 245, 5);
        CHECK(q.inner >= 5 && q.outer <= 245 && q.outer - q.inner >= 5 - 1e-4f);
        Pair s = setOuter(a, b, 5, 245, 5);
        CHECK(s.inner >= 5 && s.outer <= 245 && s.outer - s.inner >= 5 - 1e-4f);
        Pair t = setInner(a, b, 5, 245, 5);
        CHECK(t.inner >= 5 && t.outer <= 245 && t.outer - t.inner >= 5 - 1e-4f);
      }
  }

  // ---- followCommand ----
  {
    FollowCmd c = followCommand(100, 20, 100, 50, 150, 3, 0.5f, 80, 200, 1.5f);
    CHECK(near(c.speedMmps, 20, 1e-4) && near(c.targetMm, 100 + 1.5 * 400 / 400.0, 1e-3));
    c = followCommand(100, -20, 100, 50, 150, 3, 0.5f, 80, 200, 1.5f);
    CHECK(c.targetMm < 100);
    c = followCommand(100, 0, 100.05f, 50, 150, 3, 0.5f, 80, 200, 1.5f);   // at rest, on the point
    CHECK(c.targetMm == 100 && c.speedMmps == 0.5f);
    c = followCommand(100, 20, 98, 50, 150, 3, 0.5f, 80, 200, 1.5f);       // behind: faster
    CHECK(near(c.speedMmps, 26, 1e-3));
    c = followCommand(149, 200, 100, 50, 150, 3, 0.5f, 80, 200, 1.5f);     // capped and clamped to the band
    CHECK(c.speedMmps == 80 && c.targetMm == 150);
    c = followCommand(51, -200, 100, 50, 150, 3, 0.5f, 80, 200, 1.5f);
    CHECK(c.targetMm == 50);
  }

  // ---- Tracking with the simplified stepper model ----
  // Feasible settings must track within 1 mm (the firmware records the real figure on the bench).
  {
    struct Case { const char *name; Mode m; float outer, inner; Boom b; float depth; };
    Case cases[] = {
      { "dip 50 mm, slow boom      ", DIP,    120, 70, Boom{ 15600, 4571, 11428, 0, 0 }, 0 },
      { "dip 20 mm, wander 35 %    ", DIP,    120, 100, Boom{ 15600, 4571, 11428, 0.35, 0.6 }, 0.35f },
      { "out->in 100 mm, slow boom ", OUT_IN, 150, 50, Boom{ 15600, 4571, 11428, 0, 0 }, 0 },
      { "in->out 100 mm, 2 s ramp  ", IN_OUT, 150, 50, Boom{ 15600, 4571, 2285, 0, 0 }, 0 },
    };
    for (auto &k : cases) {
      Feasibility f = feasibilityCfg(k.m, k.outer - k.inner, (float)k.b.dist, (float)k.b.base, (float)k.b.accel, k.depth, LEG_SPEED_MAX_HZ);
      TrackResult r = track(k.m, k.outer, k.inner, k.b, CARRIAGE_FOLLOW_ACCEL_MAX, (float)CARRIAGE_SPEED_MAX);
      std::printf("  track %s: feasible %s (need %.0f mm/s, %.0f mm/s^2), max error %.2f mm, error when the boom stops %.2f mm, "
                  "after settle %.3f mm, peak speed %.1f mm/s, range %.2f..%.2f\n",
                  k.name, f.ok ? "yes" : "NO ", f.needSpeedMmps, f.needAccelMmps2, r.maxErr, r.errAtBoomEnd, r.endErr,
                  r.maxSpeed, r.minPos, r.maxPos);
      CHECK(f.ok);
      CHECK(r.maxErr < 1.0);
      CHECK(r.errAtBoomEnd < 0.2);
      CHECK(r.endErr < 0.01);
      CHECK(r.minPos >= k.inner - 1e-3 && r.maxPos <= k.outer + 1e-3);   // never leaves the band
    }
    // An infeasible profile (too fast for the carriage) is refused; the follower would lag (shown, not required).
    Boom fast{ 15600, (double)LEG_SPEED_MAX_HZ, LEG_SPEED_MAX_HZ / 0.4, 0, 0 };
    Feasibility f = feasibilityCfg(DIP, 100, 15600, (float)LEG_SPEED_MAX_HZ, LEG_SPEED_MAX_HZ / 0.4f, 0, LEG_SPEED_MAX_HZ);
    CHECK(!f.ok);
    TrackResult r = track(DIP, 150, 50, fast, CARRIAGE_FOLLOW_ACCEL_MAX, (float)CARRIAGE_SPEED_MAX);
    std::printf("  track dip 100 mm, fastest boom (REFUSED by the check, largest span %.1f mm): max error would be %.1f mm\n",
                f.maxSpanMm, r.maxErr);
  }

  std::printf("%d checks, %d failed\n", g_run, g_fail);
  return g_fail ? 1 : 0;
}
