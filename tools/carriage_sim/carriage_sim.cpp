// carriage_sim.cpp - host test for sketches/13_boom_radius/carriage.h (the carriage's pure maths).
// Checks conversions, clamping, speed and acceleration, move time and the web-parameter parsers
// against the real config.h. The static_asserts in carriage.h already ran at compile time.
// Also tests diag.h: the DIAG confirm / arm timing, when a DIAG pin is watched or bench-latched,
// and the decoding of the GSTAT / DRV_STATUS flags.
//
// Build and run (from the repository root):
//   g++ -std=c++17 -O2 -Wall -Wextra -Isketches/13_boom_radius \
//       tools/carriage_sim/carriage_sim.cpp -o tools/carriage_sim/carriage_sim && tools/carriage_sim/carriage_sim
// Exit status 0 = every check held.
#include <cstdio>
#include <cmath>
#include <cstring>
#include "carriage.h"
#include "diag.h"

static int g_fail = 0, g_run = 0;
#define CHECK(cond) do { g_run++; if (!(cond)) { g_fail++; std::printf("FAIL line %d: %s\n", __LINE__, #cond); } } while (0)
static bool near(double a, double b, double tol) { return std::fabs(a - b) <= tol; }

int main() {
  using namespace carriage;

  // Conversions: 80 steps/mm at the calculated mechanics.
  CHECK(near(CARRIAGE_STEPS_PER_MM, 80.0, 1e-6));
  CHECK(mmToSteps(0.0f) == 0);
  CHECK(mmToSteps(1.0f) == 80);
  CHECK(mmToSteps(250.0f) == 20000);
  CHECK(mmToSteps(-5.0f) == -400);
  CHECK(mmToSteps(0.0124f) == 1);
  CHECK(near(stepsToMm(8000), 100.0, 1e-4));
  for (int32_t s = -30000; s <= 30000; s += 7) CHECK(std::abs(mmToSteps(stepsToMm(s)) - s) <= 1);

  // Radius: RADIUS_AT_IN_END_MM is 0 (TBD) so radius == position here; the round trip holds for any value.
  CHECK(near(radiusMm(50.0f), RADIUS_AT_IN_END_MM + 50.0, 1e-6));
  CHECK(near(positionForRadiusMm(radiusMm(123.4f)), 123.4, 1e-3));

  // Speed and acceleration. Default 30 mm/s = 2400 Hz, ramp 0.5 s -> 4800 steps/s^2.
  CHECK(speedHz(30.0f) == 2400);
  CHECK(speedHz(CARRIAGE_SPEED_MAX) == 6400);
  CHECK(speedHz(0.0f) == 1);
  CHECK(accelFor(2400) == 4800);
  CHECK(accelFor(0) == 1);
  CHECK(near((double)accelFor(speedHz(80.0f)), 6400.0 / CARRIAGE_RAMP_TIME_S, 1.0));
  CHECK(speedMmpsClamp(-10) == CARRIAGE_SPEED_MIN);
  CHECK(speedMmpsClamp(1000) == CARRIAGE_SPEED_MAX);
  CHECK(speedMmpsClamp(30) == 30);

  // Move time: long move = d/v + ramp; short move = triangle; continuous at the changeover.
  CHECK(near(moveSeconds(24000, 2400), 10.0 + CARRIAGE_RAMP_TIME_S, 1e-4));
  float edge = 2400 * CARRIAGE_RAMP_TIME_S;
  CHECK(near(moveSeconds(edge, 2400), moveSeconds(edge - 0.01f, 2400), 0.01));
  CHECK(moveSeconds(0, 2400) == 0.0f);
  CHECK(near(moveSeconds(-24000, 2400), moveSeconds(24000, 2400), 1e-6));
  // A move never takes less than the ideal d/v.
  for (float d = 10; d < 20000; d *= 1.7f) CHECK(moveSeconds(d, 2400) >= d / 2400.0f);

  // Working range for a 250 mm travel (20000 steps): 400 .. 19600.
  int32_t travel = mmToSteps(250.0f);
  CHECK(inPos() == 400);
  CHECK(outPos(travel) == 19600);
  CHECK(clampTarget(-100, travel) == 400);
  CHECK(clampTarget(0, travel) == 400);
  CHECK(clampTarget(10000, travel) == 10000);
  CHECK(clampTarget(25000, travel) == 19600);
  CHECK(midPos(travel) == 10000);
  for (int32_t t = -1000; t < 30000; t += 13) {
    int32_t c = clampTarget(t, travel);
    CHECK(c >= inPos() && c <= outPos(travel));
    CHECK(clampTarget(c, travel) == c);   // idempotent
  }
  // Travel limits (20 mm to 270 mm).
  CHECK(!travelOk(mmToSteps(19.9f)));
  CHECK(travelOk(mmToSteps(20.0f)));
  CHECK(travelOk(mmToSteps(250.0f)));
  CHECK(travelOk(mmToSteps(270.0f)));
  CHECK(!travelOk(mmToSteps(270.1f)));
  CHECK(!travelOk(0));
  // Even the shortest allowed travel leaves a working range.
  CHECK(outPos(mmToSteps(CARRIAGE_MIN_TRAVEL_MM)) > inPos());

  // Parsers.
  double d; long l;
  CHECK(parseNumber("12.5", d) && near(d, 12.5, 1e-9));
  CHECK(parseNumber(" 7 ", d) && d == 7.0);
  CHECK(parseNumber("-3", d) && d == -3.0);
  CHECK(!parseNumber("", d));
  CHECK(!parseNumber("   ", d));
  CHECK(!parseNumber("abc", d));
  CHECK(!parseNumber("12abc", d));
  CHECK(!parseNumber("1 2", d));
  CHECK(!parseNumber("nan", d));
  CHECK(!parseNumber("inf", d));
  CHECK(!parseNumber("-inf", d));
  CHECK(!parseNumber("1e99", d));
  CHECK(!parseNumber(nullptr, d));
  CHECK(parseIntInRange("30", 5, 80, l) && l == 30);
  CHECK(parseIntInRange("5", 5, 80, l) && l == 5);
  CHECK(parseIntInRange("80", 5, 80, l) && l == 80);
  CHECK(!parseIntInRange("4", 5, 80, l));
  CHECK(!parseIntInRange("81", 5, 80, l));
  CHECK(!parseIntInRange("30.5", 5, 80, l));
  CHECK(!parseIntInRange("x", 5, 80, l));
  CHECK(parsePositionMm("0", d) && d == 0.0);
  CHECK(parsePositionMm("125.25", d) && near(d, 125.25, 1e-9));
  CHECK(parsePositionMm("270", d));
  CHECK(!parsePositionMm("270.5", d));
  CHECK(!parsePositionMm("-0.5", d));
  CHECK(!parsePositionMm("abc", d));

  // ---- State rules ----
  const CState ALL[] = { C_DRIVER_FAIL, C_IDLE, C_ENABLING, C_CAL_OUT, C_CAL_MEASURE, C_MOVING,
                         C_STOPPING, C_HALTING, C_HOLDING, C_PARKED, C_STOPPED, C_FAULT };
  for (CState s : ALL) {
    // Motor off in exactly the off states; sensors watched only while the motor drives the carriage.
    bool off = s == C_DRIVER_FAIL || s == C_IDLE || s == C_PARKED || s == C_STOPPED || s == C_FAULT;
    CHECK(motorOnState(s) == !off);
    CHECK(otaSafe(s) == off);
    if (sensorsWatched(s)) CHECK(motorOnState(s) && busy(s));
    if (off) CHECK(!sensorsWatched(s) && !busy(s));
    CHECK(!(s == C_ENABLING || s == C_HOLDING) || !sensorsWatched(s));   // no step pulses yet / at rest
    // RESET: refused while busy; otherwise uncalibrated IDLE, except no driver and the hard stop.
    CHECK(resetRefused(s) == busy(s));
    CState r = stateAfterReset(s);
    CHECK(r == ((s == C_DRIVER_FAIL || s == C_STOPPED) ? s : C_IDLE));
    CHECK(!motorOnState(r));
    // Anything with the arc off is refused; nothing ever moves from the hard stop.
    CHECK(calibrateAnswer(s, false, true) == (s == C_STOPPED ? CalAnswer::RefuseStopped : CalAnswer::RefuseArcOff));
    CHECK(moveAnswer(s, true, false, true, false) == MoveAnswer::RefuseArcOff);
    // Calibration with the arc idle.
    CalAnswer c = calibrateAnswer(s, false, false);
    if (s == C_IDLE || s == C_PARKED || s == C_HOLDING || s == C_FAULT) CHECK(c == CalAnswer::Start);
    else if (s == C_DRIVER_FAIL) CHECK(c == CalAnswer::RescanThenStart);
    else if (s == C_STOPPED) CHECK(c == CalAnswer::RefuseStopped);
    else CHECK(c == CalAnswer::RefuseBusy);
    // Calibration is sequential: refused while the arc is busy, even with concurrent axes allowed.
    if (c == CalAnswer::Start || c == CalAnswer::RescanThenStart) CHECK(calibrateAnswer(s, true, false) == CalAnswer::RefuseArcBusy);
    // Moves: only from PARKED (enable, settle, move) or HOLDING (already enabled), and only when calibrated.
    for (int cal = 0; cal <= 1; cal++) {
      MoveAnswer m = moveAnswer(s, cal != 0, false, false, false);
      if (busy(s)) CHECK(m == MoveAnswer::RefuseBusy);
      else if (!cal || (s != C_PARKED && s != C_HOLDING)) CHECK(m == MoveAnswer::RefuseOff);
      else CHECK(m == (s == C_PARKED ? MoveAnswer::EnableThenMove : MoveAnswer::MoveNow));
      if (cal && (s == C_PARKED || s == C_HOLDING)) {
        CHECK(moveAnswer(s, true, true, false, false) == MoveAnswer::RefuseArcBusy);
        CHECK(moveAnswer(s, true, true, false, true) != MoveAnswer::RefuseArcBusy);
      }
    }
  }
  // After a user STOP comes to rest.
  CHECK(stateAfterHalt(false, true) == C_HOLDING);
  CHECK(stateAfterHalt(false, false) == C_IDLE);
  CHECK(stateAfterHalt(true, true) == C_IDLE);
  CHECK(stateAfterHalt(true, false) == C_IDLE);

  // ---- DIAG fault inputs (diag.h) ----
  {
    using namespace diag;
    // Watched only when the axis is on, the wire is fitted, the driver is enabled and no OTA runs.
    for (int m = 0; m < 16; m++) {
      bool ax = m & 1, wi = m & 2, en = m & 4, ota = m & 8;
      CHECK(watched(ax, wi, en, ota) == (ax && wi && en && !ota));
      // The bench latch is exactly "this pin cannot fault now" (OTA aside: the driver is disabled then).
      CHECK(benchLatch(ax, wi, en) == !(ax && wi && en));
    }
    const uint32_t T0 = 1000000;
    // A HIGH that lasts DIAG_CONFIRM_US counts; one microsecond less does not.
    Monitor a;
    CHECK(!watch(a, true, DIAG_ARM_MS, true, T0));
    CHECK(!watch(a, true, DIAG_ARM_MS, true, T0 + DIAG_CONFIRM_US - 1));
    CHECK(watch(a, true, DIAG_ARM_MS, true, T0 + DIAG_CONFIRM_US));
    CHECK(watch(a, true, DIAG_ARM_MS + 5, true, T0 + DIAG_CONFIRM_US + 10));   // stays confirmed while HIGH
    // A LOW reading restarts the timing (a glitch is not a fault).
    Monitor b;
    CHECK(!watch(b, true, 100, true, T0));
    CHECK(!watch(b, true, 100, false, T0 + DIAG_CONFIRM_US / 2));
    CHECK(!watch(b, true, 100, true, T0 + DIAG_CONFIRM_US));
    CHECK(!watch(b, true, 100, true, T0 + DIAG_CONFIRM_US + DIAG_CONFIRM_US / 2));
    CHECK(watch(b, true, 100, true, T0 + 2 * DIAG_CONFIRM_US));
    // Inside the arm time it is ignored, and the timing only starts once armed.
    Monitor c;
    for (uint32_t ms = 0; ms < DIAG_ARM_MS; ms++) CHECK(!watch(c, true, ms, true, T0 + ms * 1000));
    uint32_t armedUs = T0 + DIAG_ARM_MS * 1000;
    CHECK(!watch(c, true, DIAG_ARM_MS, true, armedUs));
    CHECK(!watch(c, true, DIAG_ARM_MS, true, armedUs + DIAG_CONFIRM_US - 1));
    CHECK(watch(c, true, DIAG_ARM_MS + 1, true, armedUs + DIAG_CONFIRM_US));
    // Not watched (unwired, disabled, OTA): never a fault, and the timing restarts.
    Monitor d2;
    for (uint32_t t = 0; t < 100000; t += 500) CHECK(!watch(d2, false, 1000, true, T0 + t));
    CHECK(!watch(d2, true, 1000, true, T0 + 100000));   // first watched pass: timing starts here
    CHECK(watch(d2, true, 1000, true, T0 + 100000 + DIAG_CONFIRM_US));
    // micros() wrap-around.
    Monitor e;
    CHECK(!watch(e, true, 1000, true, 0xFFFFFF00u));
    CHECK(watch(e, true, 1000, true, 0xFFFFFF00u + DIAG_CONFIRM_US));
    // millis() wrap-around in the caller's msSinceEnable (unsigned difference).
    uint32_t enabledAt = 0xFFFFFFF0u, nowMs = enabledAt + DIAG_ARM_MS;   // wraps past 0
    CHECK((uint32_t)(nowMs - enabledAt) == DIAG_ARM_MS);

    // Fault flags that block switching the driver on again.
    CHECK(!stillFaulted(0));
    CHECK(!stillFaulted(DRV_OTPW | DRV_T120 | DRV_T143));
    CHECK(stillFaulted(DRV_OT));
    CHECK(stillFaulted(DRV_S2GA) && stillFaulted(DRV_S2GB) && stillFaulted(DRV_S2VSA) && stillFaulted(DRV_S2VSB));
    CHECK(!stillFaulted(1ul << 6 | 1ul << 7 | 1ul << 31));   // open load and standstill do not block

    // Decoded text.
    char buf[200];
    describe(false, 0, 0, buf, sizeof buf);
    CHECK(std::strstr(buf, "failed") != nullptr);
    describe(true, 0, 0, buf, sizeof buf);
    CHECK(std::strcmp(buf, "GSTAT: none; DRV_STATUS: none") == 0);
    describe(true, GSTAT_DRV_ERR, DRV_OT | DRV_OTPW | DRV_T120 | DRV_T143 | DRV_T150 | DRV_T157, buf, sizeof buf);
    CHECK(std::strstr(buf, "drv_err") && std::strstr(buf, "ot (overtemperature)") && std::strstr(buf, "otpw") &&
          std::strstr(buf, "t157") && std::strstr(buf, "t120"));
    describe(true, GSTAT_DRV_ERR | GSTAT_UV_CP | GSTAT_RESET, DRV_SHORTS, buf, sizeof buf);
    CHECK(std::strstr(buf, "uv_cp") && std::strstr(buf, "reset") && std::strstr(buf, "s2ga") &&
          std::strstr(buf, "s2gb") && std::strstr(buf, "s2vsa") && std::strstr(buf, "s2vsb"));
    CHECK(std::strchr(buf, '"') == nullptr && std::strchr(buf, '\\') == nullptr);   // JSON-safe
    // Everything set: fits the sketch's 200-byte buffer without being cut.
    int need = describe(true, 0x07, 0xFFFFFFFFul, buf, sizeof buf);
    CHECK(need > 0 && (size_t)need < sizeof buf && std::strlen(buf) == (size_t)need);
    // A small buffer is cut, terminated and not overrun.
    char tiny[24];
    std::memset(tiny, 'x', sizeof tiny);
    describe(true, 0x07, 0xFFFFFFFFul, tiny, 16);
    CHECK(std::strlen(tiny) <= 15 && tiny[16] == 'x');
  }

  std::printf("carriage_sim: %d checks, %d failed\n", g_run, g_fail);
  if (g_fail == 0) std::printf("ALL CHECKS PASSED\n");
  return g_fail == 0 ? 0 : 1;
}
