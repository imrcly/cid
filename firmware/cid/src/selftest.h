#pragma once
#include <stdint.h>
/*
 * CID survey-verify self-test -- "a way to verify the device at the start of a
 * survey or anytime during it." Runs a fixed checklist over every subsystem and
 * fills a Report the UI renders as a screen. EVERY result is a plain-English
 * sentence, never a code (same rule the rest of CID follows).
 *
 * NOT fail-fast: run() runs ALL checks even after one fails -- a caver wants the
 * whole picture, not the first problem. Overall verdict = worst severity wins.
 *
 * The Report is the primary product. Each item is also mirrored to err::report
 * (INFO/WARN/FAULT), so the same lines land in the message ring + USB CDC.
 *
 * Ownership: the two magnetometers, the IMU and the BLE link are main.cpp static
 * instances, handed in via Context. Laser / power / storage / cal / cal-health /
 * display are namespace singletons, called directly.
 */

class MMC5983MA;  // drivers/mmc5983ma.h  (compass A on Wire, compass B on Wire1)
class ASM330LHHX; // drivers/asm330lhhx.h (tilt sensor on Wire)
class Sap6Link;   // ble/sap6_link.h      (SAP6 BLE link)

namespace selftest {

enum class Severity : uint8_t { OK, WARN, FAIL };

// One checklist line. `sentence` is filled in place (it carries live numbers, so
// it cannot be a static literal); `name` is a static tag ("Compass A", ...).
struct Item {
  const char* name;
  Severity    severity;
  char        sentence[96];
};

// Instruments to test. Everything else is a namespace singleton (included direct).
struct Context {
  MMC5983MA& magA;
  MMC5983MA& magB;
  ASM330LHHX& imu;
  Sap6Link&  link;
};

struct Report {
  static constexpr uint8_t kMaxItems = 13;  // 12 checks today + headroom
  Item        items[kMaxItems];
  uint8_t     count   = 0;
  Severity    worst   = Severity::OK;        // overall verdict severity
  const char* verdict = nullptr;             // overall one-liner (static literal)
};

// Run the full checklist IN ORDER, fill `out`, and mirror each line to the err
// ring + CDC. includeLaserShot=true takes one aimed SLOW laser measurement and
// folds distance + return strength into the laser line (pass true only when the
// user chose the aimed test); false does a quick power-on/off laser POST instead.
// Blocking; ~0.4 s without the aimed shot (see the budget table in selftest.cpp).
void run(Context& ctx, Report& out, bool includeLaserShot);

// Pure aggregation/formatting self-check (no hardware) -- TEST mode.
bool selftest_selfcheck();

}  // namespace selftest
