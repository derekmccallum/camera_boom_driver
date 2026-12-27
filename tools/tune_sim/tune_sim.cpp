// tune_sim.cpp - host test for sketches/15_boom_tuning/tune.h (the live tuning settings) and the
// sketch 15 additions to carriage.h (acceleration-based move helpers) and profile.h (startAnswer).
// Checks: the defaults are sketch 14's values; every setting's clamping to its TUNE range and slider
// step; the web value parser (in range, out of range, not a number, not whole); the layout-versioned
// load from NVS; the derived arc top speed against config.h's LEG_SPEED_MAX_HZ and the step-rate cap;
// the "Settings for config.h" text (and, if config.h's path is given, that each default line matches
// the constant of the same name in that file); when flash writes and UART traffic are allowed; the
// lost-steps threshold; and the follower's command never exceeding the live limits, up to the TUNE maxima.
//
// Build and run (from the repository root):
//   g++ -std=c++17 -O2 -Wall -Wextra -Isketches/15_boom_tuning \
//       tools/tune_sim/tune_sim.cpp -o tools/tune_sim/tune_sim && tools/tune_sim/tune_sim sketches/15_boom_tuning/config.h
// Exit status 0 = every check held.
#include <cstdio>
#include <cstdlib>
#include <cmath>
#include <cstring>
#include <string>
#include <fstream>
#include <sstream>
#include <regex>
#include <algorithm>
#include "tune.h"
#include "profile.h"

static int g_fail = 0, g_run = 0;
#define CHECK(cond) do { g_run++; if (!(cond)) { g_fail++; std::printf("FAIL line %d: %s\n", __LINE__, #cond); } } while (0)
static bool near(double a, double b, double tol) { return std::fabs(a - b) <= tol; }

// Value of "constexpr <type> <name> = <value>;" in a block of text (any spacing), or NAN if absent.
static double findConst(const std::string &text, const std::string &type, const std::string &name) {
  std::smatch m;
  std::regex re("constexpr\\s+" + type + "\\s+" + name + "\\s*=\\s*([-+0-9.eE]+)f?\\s*;");
  if (!std::regex_search(text, m, re)) return NAN;
  return std::strtod(m[1].str().c_str(), nullptr);
}

int main(int argc, char **argv) {
  using namespace tune;

  // ---- Defaults = sketch 14's constants ----
  Settings d = defaults();
  CHECK(d.isDefault());
  CHECK(d.v[CAR_SPEED_MAX] == 200);
  CHECK(d.v[CAR_MOVE_ACCEL] == 400);
  CHECK(d.v[CAR_CURRENT] == 500);
  CHECK(d.v[FOLLOW_ACCEL] == 400);
  CHECK(d.v[TRACK_GAIN] == 30 && near(toValue(TRACK_GAIN, d.v[TRACK_GAIN]), 3.0, 1e-6));
  CHECK(d.v[FEAS_MODE] == FEAS_WARN);
  CHECK(d.v[MARGIN] == 80 && near(toValue(MARGIN, d.v[MARGIN]), 0.8, 1e-6));
  CHECK(d.v[ARC_CURRENT] == 800);
  CHECK(d.v[SWEEP_FASTEST] == 2500);
  // The ranges asked for.
  CHECK(DEFS[CAR_SPEED_MAX].min == 5 && DEFS[CAR_SPEED_MAX].max == 400);
  CHECK(DEFS[CAR_MOVE_ACCEL].min == 50 && DEFS[CAR_MOVE_ACCEL].max == 5000);
  CHECK(DEFS[FOLLOW_ACCEL].min == 50 && DEFS[FOLLOW_ACCEL].max == 5000);
  CHECK(DEFS[CAR_CURRENT].min == 300 && DEFS[CAR_CURRENT].max == 700 && DEFS[CAR_CURRENT].step == 50);
  CHECK(DEFS[ARC_CURRENT].min == 400 && DEFS[ARC_CURRENT].max == 1500 && DEFS[ARC_CURRENT].step == 50);
  CHECK(DEFS[SWEEP_FASTEST].min == 1000 && DEFS[SWEEP_FASTEST].max == 6000);
  CHECK(DEFS[TRACK_GAIN].min == 5 && DEFS[TRACK_GAIN].max == 100);
  CHECK(DEFS[FEAS_MODE].min == 0 && DEFS[FEAS_MODE].max == 2);
  CHECK(DEFS[MARGIN].min == 50 && DEFS[MARGIN].max == 100);

  // ---- Clamping of every setting to its range and step ----
  for (int k = 0; k < KEY_COUNT; k++) {
    const Def &f = DEFS[k];
    CHECK(keyIndex(f.key) == k);
    CHECK(clampStored(k, (int64_t)f.min - 100000) == f.min);
    CHECK(clampStored(k, (int64_t)f.max + 100000) == f.max);
    CHECK(clampStored(k, INT32_MIN) == f.min && clampStored(k, INT32_MAX) == f.max);
    CHECK(clampStored(k, f.def) == f.def);
    int64_t span = (int64_t)f.max - f.min;
    int64_t stride = span / 997 + 1;
    for (int64_t v = (int64_t)f.min - span - 3; v <= (int64_t)f.max + span + 3; v += stride) {
      int32_t c = clampStored(k, v);
      CHECK(c >= f.min && c <= f.max);
      CHECK((c - f.min) % f.step == 0);
      CHECK(clampStored(k, c) == c);                         // idempotent
      if (v >= f.min && v <= f.max) CHECK(std::llabs((int64_t)c - v) <= f.step / 2);   // nearest step
    }
    for (int64_t v = f.min; v <= f.max; v += f.step) CHECK(clampStored(k, v) == v);    // on-step values are kept
  }
  CHECK(keyIndex("nope") == -1 && keyIndex("") == -1 && keyIndex(nullptr) == -1);

  // ---- Web value parser (display units) ----
  int32_t o = 0;
  for (int k = 0; k < KEY_COUNT; k++) {
    const Def &f = DEFS[k];
    char s[32];
    std::snprintf(s, sizeof s, "%.6g", (double)f.min / f.scale);
    CHECK(parseValue(k, s, o) == Parse::Ok && o == f.min);
    std::snprintf(s, sizeof s, "%.6g", (double)f.max / f.scale);
    CHECK(parseValue(k, s, o) == Parse::Ok && o == f.max);
    std::snprintf(s, sizeof s, "%.6g", (double)f.def / f.scale);
    CHECK(parseValue(k, s, o) == Parse::Ok && o == f.def);
    Parse below = k == FEAS_MODE ? Parse::NotWhole : Parse::OutOfRange;   // the mode must be a whole number first
    std::snprintf(s, sizeof s, "%.6g", ((double)f.min - 0.5) / f.scale);
    CHECK(parseValue(k, s, o) == below);
    std::snprintf(s, sizeof s, "%.6g", ((double)f.max + 0.5) / f.scale);
    CHECK(parseValue(k, s, o) == below);
    for (const char *bad : { "", " ", "abc", "12abc", "nan", "inf", "-inf", "1e99", "1,5" }) CHECK(parseValue(k, bad, o) == Parse::NotNumber);
    CHECK(parseValue(k, nullptr, o) == Parse::NotNumber);
    CHECK(parseValue(k, "-1e9", o) == Parse::OutOfRange);
  }
  CHECK(parseValue(-1, "1", o) == Parse::OutOfRange && parseValue(KEY_COUNT, "1", o) == Parse::OutOfRange);
  CHECK(parseValue(CAR_CURRENT, "525", o) == Parse::Ok && o == 550);      // snapped to the 50 mA steps (ties up)
  CHECK(parseValue(CAR_CURRENT, "524", o) == Parse::Ok && o == 500);
  CHECK(parseValue(CAR_CURRENT, "701", o) == Parse::OutOfRange);
  CHECK(parseValue(CAR_CURRENT, "299", o) == Parse::OutOfRange);
  CHECK(parseValue(ARC_CURRENT, "1500", o) == Parse::Ok && o == 1500);
  CHECK(parseValue(ARC_CURRENT, "1550", o) == Parse::OutOfRange);
  CHECK(parseValue(SWEEP_FASTEST, "2.5", o) == Parse::Ok && o == 2500);
  CHECK(parseValue(SWEEP_FASTEST, "0.9", o) == Parse::OutOfRange);
  CHECK(parseValue(SWEEP_FASTEST, "6.01", o) == Parse::OutOfRange);
  CHECK(parseValue(TRACK_GAIN, "2.5", o) == Parse::Ok && o == 25);
  CHECK(parseValue(TRACK_GAIN, "10", o) == Parse::Ok && o == 100);
  CHECK(parseValue(TRACK_GAIN, "0.4", o) == Parse::OutOfRange);
  CHECK(parseValue(MARGIN, "0.8", o) == Parse::Ok && o == 80);
  CHECK(parseValue(MARGIN, "1", o) == Parse::Ok && o == 100);
  CHECK(parseValue(MARGIN, "1.1", o) == Parse::OutOfRange);
  CHECK(parseValue(FEAS_MODE, "0", o) == Parse::Ok && o == 0);
  CHECK(parseValue(FEAS_MODE, "2", o) == Parse::Ok && o == 2);
  CHECK(parseValue(FEAS_MODE, "1.5", o) == Parse::NotWhole);
  CHECK(parseValue(FEAS_MODE, "3", o) == Parse::OutOfRange);
  CHECK(parseValue(CAR_SPEED_MAX, " 400 ", o) == Parse::Ok && o == 400);
  CHECK(parseValue(CAR_SPEED_MAX, "401", o) == Parse::OutOfRange);
  CHECK(parseValue(CAR_SPEED_MAX, "4", o) == Parse::OutOfRange);
  CHECK(parseValue(CAR_MOVE_ACCEL, "5000", o) == Parse::Ok && o == 5000);
  CHECK(parseValue(FOLLOW_ACCEL, "5001", o) == Parse::OutOfRange);
  // Every accepted value is inside the range, whatever the input.
  for (int k = 0; k < KEY_COUNT; k++)
    for (double v = -20000; v <= 20000; v += 3.3) {
      char s[32];
      std::snprintf(s, sizeof s, "%.3f", v / DEFS[k].scale);
      if (parseValue(k, s, o) == Parse::Ok) CHECK(o >= DEFS[k].min && o <= DEFS[k].max && (o - DEFS[k].min) % DEFS[k].step == 0);
    }

  // ---- Load from NVS (layout version) ----
  {
    int32_t raw[KEY_COUNT];
    bool have[KEY_COUNT];
    for (int k = 0; k < KEY_COUNT; k++) { raw[k] = DEFS[k].max + 1000; have[k] = true; }
    Settings s;
    LoadResult r = load(false, 0, raw, have, s);
    CHECK(!r.versionOk && r.used == 0 && s.isDefault());
    r = load(true, TUNE_LAYOUT_VERSION + 1, raw, have, s);
    CHECK(!r.versionOk && r.used == 0 && s.isDefault());
    r = load(true, TUNE_LAYOUT_VERSION, raw, have, s);
    CHECK(r.versionOk && r.used == KEY_COUNT && r.clamped == KEY_COUNT);
    for (int k = 0; k < KEY_COUNT; k++) CHECK(s.v[k] == DEFS[k].max);
    for (int k = 0; k < KEY_COUNT; k++) raw[k] = DEFS[k].min - 1000;
    r = load(true, TUNE_LAYOUT_VERSION, raw, have, s);
    for (int k = 0; k < KEY_COUNT; k++) CHECK(s.v[k] == DEFS[k].min);
    // Partial: only the stored keys change; in-range values are kept.
    for (int k = 0; k < KEY_COUNT; k++) { have[k] = k == CAR_SPEED_MAX || k == MARGIN; }
    raw[CAR_SPEED_MAX] = 250; raw[MARGIN] = 95;
    r = load(true, TUNE_LAYOUT_VERSION, raw, have, s);
    CHECK(r.used == 2 && r.clamped == 0 && s.v[CAR_SPEED_MAX] == 250 && s.v[MARGIN] == 95 && s.v[ARC_CURRENT] == 800);
  }

  // ---- Derived values ----
  CHECK(legSpeedMaxHz(2500) == LEG_SPEED_MAX_HZ);                  // the default gives sketch 14's top speed
  CHECK(legSpeedMaxHz(6000) == LEG_SPEED_MIN_HZ);                  // 6 s: the top end meets the slowest speed
  CHECK(legSpeedMaxHz(1000) == 42660);                             // 1 s: 25,596 steps in 0.6 s
  CHECK(legSpeedMaxHz(1000) <= TUNE_STEP_RATE_CAP_HZ);
  for (int32_t ms = DEFS[SWEEP_FASTEST].min; ms < DEFS[SWEEP_FASTEST].max; ms += 100) {
    CHECK(legSpeedMaxHz(ms) >= legSpeedMaxHz(ms + 100));             // slower sweep, lower top speed
    CHECK(legSpeedMaxHz(ms) >= LEG_SPEED_MIN_HZ && legSpeedMaxHz(ms) <= TUNE_STEP_RATE_CAP_HZ);
  }
  CHECK(legSpeedMaxHz(0) == TUNE_STEP_RATE_CAP_HZ && legSpeedMaxHz(100000) == LEG_SPEED_MIN_HZ);   // garbage stays in bounds
  CHECK(carriageMaxHz(200) == 10667 && carriageMaxHz(400) == 21333);
  CHECK(carriageMaxHz(400) <= TUNE_STEP_RATE_CAP_HZ && carriageMaxHz(100000) == TUNE_STEP_RATE_CAP_HZ);
  std::printf("  arc top speed: %u Hz at 1.0 s, %u Hz at 2.5 s (default), %u Hz at 6.0 s; carriage %u Hz at 400 mm/s\n",
              (unsigned)legSpeedMaxHz(1000), (unsigned)legSpeedMaxHz(2500), (unsigned)legSpeedMaxHz(6000), (unsigned)carriageMaxHz(400));

  // ---- carriage.h additions ----
  {
    using namespace carriage;
    CHECK(accelStepsFor(400.0f) == 21333);
    CHECK(accelStepsFor(5000.0f) == 266667);
    CHECK(accelStepsFor(0.0f) == 1);
    CHECK(speedMmpsClampTo(1000, 250) == 250 && speedMmpsClampTo(1, 250) == CARRIAGE_SPEED_MIN && speedMmpsClampTo(30, 250) == 30);
    CHECK(speedMmpsClampTo(30, 1) == CARRIAGE_SPEED_MIN);
    // The old ramp-time formula and the new acceleration formula agree when accel = hz / ramp.
    for (uint32_t hz : { 1067u, 1600u, 10667u })
      for (float st : { 10.f, 500.f, 5000.f, 13000.f, CARRIAGE_MAX_SEEK_MM * CARRIAGE_STEPS_PER_MM })
        CHECK(near(moveSecondsAccel(st, hz, (uint32_t)(hz / CARRIAGE_RAMP_TIME_S)), moveSeconds(st, hz), 2e-3));
    float edge = 10667.0f * 10667.0f / 21333.0f;
    CHECK(near(moveSecondsAccel(edge, 10667, 21333), moveSecondsAccel(edge - 0.01f, 10667, 21333), 0.01));
    CHECK(near(peakSpeedFor(13000, 10667, 21333), 10667, 1e-3));
    CHECK(peakSpeedFor(100, 10667, 21333) < 10667 && near(peakSpeedFor(100, 10667, 21333), std::sqrt(100.0 * 21333), 0.5));
  }

  // ---- profile.h: what START does with the feasibility result ----
  {
    using profile::StartAnswer;
    profile::Feasibility ok, bad;
    ok.valid = bad.valid = true; ok.ok = true; bad.ok = false;
    CHECK(profile::startAnswer(FEAS_REFUSE, ok) == StartAnswer::Go);
    CHECK(profile::startAnswer(FEAS_REFUSE, bad) == StartAnswer::Refuse);
    CHECK(profile::startAnswer(FEAS_WARN, ok) == StartAnswer::Go);
    CHECK(profile::startAnswer(FEAS_WARN, bad) == StartAnswer::GoWarn);
    CHECK(profile::startAnswer(FEAS_OFF, ok) == StartAnswer::Go);
    CHECK(profile::startAnswer(FEAS_OFF, bad) == StartAnswer::Go);
    CHECK(profile::startAnswer(7, bad) == StartAnswer::Refuse);   // anything unexpected is the safe answer
  }

  // ---- The follower never commands more than the live limits (up to the TUNE maxima) ----
  {
    unsigned seed = 12345;
    auto rnd = [&seed]() { seed = seed * 1103515245u + 12345u; return (double)((seed >> 8) & 0xFFFFFF) / 16777216.0; };
    int n = 0;
    for (int32_t vmax : { DEFS[CAR_SPEED_MAX].min, 50, 200, DEFS[CAR_SPEED_MAX].max })
      for (int32_t acc : { DEFS[FOLLOW_ACCEL].min, 400, DEFS[FOLLOW_ACCEL].max })
        for (int32_t g : { DEFS[TRACK_GAIN].min, 30, DEFS[TRACK_GAIN].max })
          for (int i = 0; i < 400; i++) {
            float lo = 5 + (float)rnd() * 100, hi = lo + 5 + (float)rnd() * (CARRIAGE_MAX_TRAVEL_MM - 115);   // up to 5 mm inside the longest travel
            float rDes = lo + (float)rnd() * (hi - lo), pos = (float)rnd() * CARRIAGE_MAX_TRAVEL_MM;
            float vff = (float)(rnd() * 2 - 1) * 3000.0f;
            profile::FollowCmd c = profile::followCommand(rDes, vff, pos, lo, hi, toValue(TRACK_GAIN, g), PROFILE_FOLLOW_MIN_MMPS,
                                                          (float)vmax, (float)acc, PROFILE_LEAD_BRAKING_FACTOR);
            CHECK(c.speedMmps <= (float)vmax + 1e-3f && c.speedMmps >= PROFILE_FOLLOW_MIN_MMPS - 1e-6f);
            CHECK(c.targetMm >= lo - 1e-4f && c.targetMm <= hi + 1e-4f);
            CHECK(carriage::speedHz(c.speedMmps) <= tune::carriageMaxHz(vmax) + 1);
            n++;
          }
    // With the brake ceiling (the firmware passes the carriage's current speed): never faster than it can still
    // stop inside the band, at any live acceleration.
    for (int32_t acc : { DEFS[FOLLOW_ACCEL].min, 400, DEFS[FOLLOW_ACCEL].max })
      for (int i = 0; i < 3000; i++) {
        float lo = 5 + (float)rnd() * 100, hi = lo + 5 + (float)rnd() * (CARRIAGE_MAX_TRAVEL_MM - 115);   // up to 5 mm inside the longest travel
        float rDes = lo + (float)rnd() * (hi - lo), pos = lo + (float)rnd() * (hi - lo);
        float vff = (float)(rnd() * 2 - 1) * 3000.0f, vNow = (float)(rnd() * 2 - 1) * 400.0f;
        profile::FollowCmd c = profile::followCommand(rDes, vff, pos, lo, hi, 10.0f, PROFILE_FOLLOW_MIN_MMPS, 400.0f, (float)acc,
                                                      PROFILE_LEAD_BRAKING_FACTOR, vNow, PROFILE_FOLLOW_LATENCY_S);
        float vDes = vff + 10.0f * (rDes - pos);
        float d = (vDes > 0 ? hi - pos : pos - lo) - std::fabs(vNow) * PROFILE_FOLLOW_LATENCY_S;
        float ceil = PROFILE_BRAKE_SAFETY * std::sqrt(2.0f * acc * std::max(0.0f, d));
        CHECK(c.speedMmps <= std::max(ceil, PROFILE_FOLLOW_MIN_MMPS) + 1e-3f && c.speedMmps <= 400.0f + 1e-3f);
        CHECK(c.speedMmps * c.speedMmps / (2.0f * acc) <= std::max(0.0f, d) + PROFILE_FOLLOW_MIN_MMPS * PROFILE_FOLLOW_MIN_MMPS / (2.0f * acc) + 1e-3f);
        CHECK(c.targetMm >= lo - 1e-4f && c.targetMm <= hi + 1e-4f);
        n++;
      }
    std::printf("  follower: %d random commands at the TUNE minima, defaults and maxima stayed within the live speed limit, the band and the brake ceiling\n", n);
  }

  // ---- Flash writes and UART traffic: only with both motors at rest ----
  {
    const CState ALL[] = { C_DRIVER_FAIL, C_IDLE, C_ENABLING, C_CAL_OUT, C_CAL_MEASURE, C_MOVING,
                           C_STOPPING, C_HALTING, C_HOLDING, C_PARKED, C_STOPPED, C_FAULT };
    for (CState c : ALL)
      for (int m = 0; m < 16; m++) {
        bool ota = m & 1, arcRest = m & 2, running = m & 4, profIdle = m & 8;
        Rest r = flashWriteAnswer(ota, arcRest, c, running, profIdle);
        bool atRest = !ota && arcRest && !running && profIdle && carriage::otaSafe(c);
        CHECK((r == Rest::Ok) == atRest);
        if (ota) CHECK(r == Rest::Ota);
        if (r == Rest::Ok) CHECK(!carriage::motorOnState(c));   // carriage disabled (parked, idle, ...)
        bool u = uartAllowed(ota, arcRest, c, running, profIdle);
        CHECK(u == (!ota && arcRest && !running && profIdle && !carriage::busy(c)));
        if (u) CHECK(!carriage::sensorsWatched(c) && c != C_ENABLING);
        CHECK(restText(r)[0] != '\0' || r == Rest::Ok);
      }
  }

  // ---- Check carriage steps: the 0.5 mm threshold ----
  CHECK(!stepsLost(0) && !stepsLost(26) && !stepsLost(-26));   // 26 steps = 0.49 mm
  CHECK(stepsLost(27) && stepsLost(-27));                       // 27 steps = 0.51 mm

  // ---- "Settings for config.h" ----
  {
    char buf[1600];
    int len = configText(d, buf, sizeof buf);
    CHECK(len > 0 && (size_t)len < sizeof buf && std::strlen(buf) == (size_t)len);
    std::printf("%s", buf);
    std::string text(buf);
    for (int k = 0; k < KEY_COUNT; k++) {
      double v = findConst(text, DEFS[k].cfgType, DEFS[k].cfgName);
      CHECK(near(v, (double)DEFS[k].def / DEFS[k].scale, 1e-6));
    }
    CHECK(text.find("constexpr float SWEEP_TIME_FASTEST_S = 2.5f;") != std::string::npos);
    CHECK(text.find("constexpr uint32_t CARRIAGE_SPEED_MAX = 200;") != std::string::npos);
    CHECK(text.find("constexpr float PROFILE_SPEED_MARGIN = 0.80f;") != std::string::npos);
    CHECK(text.find("constexpr int PROFILE_FEASIBILITY_MODE = 1;") != std::string::npos);
    CHECK(text.find('"') == std::string::npos && text.find('\\') == std::string::npos);
    // A tuned set prints the tuned values.
    Settings t = d;
    t.v[CAR_SPEED_MAX] = 315; t.v[TRACK_GAIN] = 47; t.v[ARC_CURRENT] = 1150; t.v[SWEEP_FASTEST] = 1700; t.v[FEAS_MODE] = FEAS_OFF;
    len = configText(t, buf, sizeof buf);
    text = buf;
    CHECK(near(findConst(text, "uint32_t", "CARRIAGE_SPEED_MAX"), 315, 1e-9));
    CHECK(near(findConst(text, "float", "PROFILE_TRACK_GAIN_PER_S"), 4.7, 1e-9));
    CHECK(near(findConst(text, "uint16_t", "MOTOR_RMS_CURRENT_MA"), 1150, 1e-9));
    CHECK(near(findConst(text, "float", "SWEEP_TIME_FASTEST_S"), 1.7, 1e-9));
    CHECK(text.find("tuned: Off") != std::string::npos);
    // Every setting at its maximum still fits the sketch's buffer; a small buffer is refused, not cut.
    for (int k = 0; k < KEY_COUNT; k++) t.v[k] = DEFS[k].max;
    CHECK(configText(t, buf, sizeof buf) > 0);
    char tiny[100];
    CHECK(configText(t, tiny, sizeof tiny) == -1);
    // The same names and default values are in config.h (so the output pastes over the right lines).
    if (argc > 1) {
      std::ifstream in(argv[1]);
      std::stringstream ss;
      ss << in.rdbuf();
      std::string cfg = ss.str();
      CHECK(!cfg.empty());
      for (int k = 0; k < KEY_COUNT; k++) {
        double v = findConst(cfg, DEFS[k].cfgType, DEFS[k].cfgName);
        if (!(near(v, (double)DEFS[k].def / DEFS[k].scale, 1e-6)))
          std::printf("  config.h has no line 'constexpr %s %s = %g'\n", DEFS[k].cfgType, DEFS[k].cfgName, (double)DEFS[k].def / DEFS[k].scale);
        CHECK(near(v, (double)DEFS[k].def / DEFS[k].scale, 1e-6));
      }
      std::printf("  config.h (%s): every tuned constant is declared with the same type, name and default\n", argv[1]);
    } else {
      std::printf("  (config.h path not given: the paste check against config.h was skipped)\n");
    }
  }

  // ---- The table as JSON ----
  {
    char buf[1400];
    int len = infoJson(buf, sizeof buf);
    CHECK(len > 0 && (size_t)len < sizeof buf);
    int keys = 0;
    for (const char *p = buf; (p = std::strstr(p, "{\"k\":")) != nullptr; p++) keys++;
    CHECK(keys == KEY_COUNT);
    std::printf("  /tune/info: %d bytes\n", len);
    char tiny[64];
    CHECK(infoJson(tiny, sizeof tiny) == -1);
  }

  std::printf("tune_sim: %d checks, %d failed\n", g_run, g_fail);
  if (g_fail == 0) std::printf("ALL CHECKS PASSED\n");
  return g_fail == 0 ? 0 : 1;
}
