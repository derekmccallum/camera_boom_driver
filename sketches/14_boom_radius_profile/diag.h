// diag.h - TMC2209 DIAG fault inputs: the confirm / arm timing, when a pin is watched or latched
// for the bench readout, and the decoding of the GSTAT and DRV_STATUS flags read after a DIAG fault.
//
// Pure C++, no Arduino calls, so tools/carriage_sim can compile and test it on the host.
// UNTESTED on hardware. Both DIAG wires are fitted (user, 2026-12-18) and ARC_DIAG_WIRED and
// CARRIAGE_DIAG_WIRED are true in config.h; the DIAG bench test has not been run yet.
//
// What DIAG means here: the module documentation describes DIAG as going HIGH on a driver error
// (overtemperature shutdown or short circuit) or on a stall, and as cleared by EN going HIGH.
// StallGuard is NOT configured (TCOOLTHRS stays 0, SGTHRS is not set), so a HIGH DIAG is taken to
// mean a driver error. Which other conditions raise DIAG is NOT verified. DIAG is not an e-stop and
// does not detect a missing motor, a broken motor wire or the 12 V being cut.
#pragma once
#include <stdint.h>
#include <stdio.h>
#include <stddef.h>
#include "config.h"

namespace diag {

static_assert(DIAG_CONFIRM_US >= 100 && DIAG_CONFIRM_US <= 100000, "DIAG_CONFIRM_US looks wrong (0.1 to 100 ms)");
static_assert(DIAG_ARM_MS <= 1000, "DIAG_ARM_MS looks wrong (more than 1 s)");
static_assert(PIN_DIAG_ARC != PIN_DIAG_CARRIAGE, "the two DIAG pins must differ");

// One DIAG input. `high` / `sinceUs` track a HIGH level until it has lasted DIAG_CONFIRM_US.
struct Monitor {
  bool high = false;
  uint32_t sinceUs = 0;
};

// The pin is watched for a fault: the axis is compiled in, the wire is fitted (the *_DIAG_WIRED
// flag), the driver is enabled (EN LOW) and no OTA update is running. The arm time is separate (watch()).
inline bool watched(bool axisEnabled, bool wired, bool motorEnabled, bool otaActive) {
  return axisEnabled && wired && motorEnabled && !otaActive;
}

// The bench readout latches a HIGH level only while the pin cannot cause a fault: the driver is
// disabled, the flag is false or the axis is switched off. Then a brief touch of 3.3 V registers.
inline bool benchLatch(bool axisEnabled, bool wired, bool motorEnabled) {
  return !(axisEnabled && wired && motorEnabled);
}

// Call on every loop() pass. msSinceEnable = time since this driver's EN went LOW (wrap-safe
// unsigned difference). Returns true once the pin has been HIGH on every pass for DIAG_CONFIRM_US,
// and keeps returning true while it stays HIGH. A LOW reading, an unwatched pass or a pass inside
// the arm time restarts the timing.
inline bool watch(Monitor &m, bool isWatched, uint32_t msSinceEnable, bool levelHigh, uint32_t nowUs) {
  if (!isWatched || msSinceEnable < DIAG_ARM_MS || !levelHigh) {
    m.high = false;
    return false;
  }
  if (!m.high) {
    m.high = true;
    m.sinceUs = nowUs;
    return false;
  }
  return (uint32_t)(nowUs - m.sinceUs) >= DIAG_CONFIRM_US;
}

// ---- Register flags (TMC2208 / TMC2209 datasheet bit positions) ----
// GSTAT
constexpr uint8_t GSTAT_RESET   = 1u << 0;
constexpr uint8_t GSTAT_DRV_ERR = 1u << 1;
constexpr uint8_t GSTAT_UV_CP   = 1u << 2;
// DRV_STATUS
constexpr uint32_t DRV_OTPW  = 1ul << 0;
constexpr uint32_t DRV_OT    = 1ul << 1;
constexpr uint32_t DRV_S2GA  = 1ul << 2;
constexpr uint32_t DRV_S2GB  = 1ul << 3;
constexpr uint32_t DRV_S2VSA = 1ul << 4;
constexpr uint32_t DRV_S2VSB = 1ul << 5;
constexpr uint32_t DRV_T120  = 1ul << 8;
constexpr uint32_t DRV_T143  = 1ul << 9;
constexpr uint32_t DRV_T150  = 1ul << 10;
constexpr uint32_t DRV_T157  = 1ul << 11;
constexpr uint32_t DRV_SHORTS = DRV_S2GA | DRV_S2GB | DRV_S2VSA | DRV_S2VSB;

// Overtemperature or a short is still reported: refuse to switch the driver on again.
inline bool stillFaulted(uint32_t drvStatus) { return (drvStatus & (DRV_OT | DRV_SHORTS)) != 0; }

// The flags that explain a driver error, as one line of text (JSON-safe: no quotes or backslashes).
// readOk false: the UART read failed. Returns the snprintf result (the text is cut to fit n).
inline int describe(bool readOk, uint8_t gstat, uint32_t drv, char *buf, size_t n) {
  if (n == 0) return 0;
  buf[0] = '\0';
  if (!readOk) return snprintf(buf, n, "UART read of GSTAT / DRV_STATUS failed: flags unknown");
  struct Flag { uint32_t bit; const char *name; };
  static const Flag gFlags[] = { { GSTAT_DRV_ERR, "drv_err" }, { GSTAT_UV_CP, "uv_cp (charge pump undervoltage)" },
                                 { GSTAT_RESET, "reset" } };
  static const Flag dFlags[] = {
    { DRV_OT, "ot (overtemperature)" }, { DRV_OTPW, "otpw (overtemperature pre-warning)" },
    { DRV_T157, "t157" }, { DRV_T150, "t150" }, { DRV_T143, "t143" }, { DRV_T120, "t120" },
    { DRV_S2GA, "s2ga (short to GND, coil A)" }, { DRV_S2GB, "s2gb (short to GND, coil B)" },
    { DRV_S2VSA, "s2vsa (short to VS, coil A)" }, { DRV_S2VSB, "s2vsb (short to VS, coil B)" } };
  size_t len = 0;
  int w = snprintf(buf, n, "GSTAT:");
  if (w < 0) return w;
  len = (size_t)w < n ? (size_t)w : n - 1;
  bool any = false;
  for (const Flag &f : gFlags) {
    if (gstat & f.bit) {
      w = snprintf(buf + len, n - len, " %s", f.name);
      if (w < 0) return w;
      len += (size_t)w < n - len ? (size_t)w : n - len - 1;
      any = true;
    }
  }
  if (!any) {
    w = snprintf(buf + len, n - len, " none");
    if (w > 0) len += (size_t)w < n - len ? (size_t)w : n - len - 1;
  }
  w = snprintf(buf + len, n - len, "; DRV_STATUS:");
  if (w > 0) len += (size_t)w < n - len ? (size_t)w : n - len - 1;
  any = false;
  for (const Flag &f : dFlags) {
    if (drv & f.bit) {
      w = snprintf(buf + len, n - len, " %s", f.name);
      if (w < 0) return w;
      len += (size_t)w < n - len ? (size_t)w : n - len - 1;
      any = true;
    }
  }
  if (!any) {
    w = snprintf(buf + len, n - len, " none");
    if (w > 0) len += (size_t)w < n - len ? (size_t)w : n - len - 1;
  }
  return (int)len;
}

}  // namespace diag
