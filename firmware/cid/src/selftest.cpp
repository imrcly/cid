#include "selftest.h"

#include <Arduino.h>       // delay()
#include <avr/dtostrf.h>   // dtostrf() -- not pulled in by Arduino.h on this core
#include <assert.h>
#include <math.h>          // sqrtf, fabsf
#include <stdio.h>         // snprintf
#include <string.h>        // memcpy, strcmp

#include "board.h"         // VBAT_LOW_WARN_V (single source of truth)
#include "errors.h"
#include "power.h"
#include "core/cal.h"
#include "core/calhealth.h"
#include "storage/storage.h"
#include "ui/display.h"
#include "drivers/mmc5983ma.h"
#include "drivers/asm330lhhx.h"
#include "drivers/m88b_laser.h"
#include "ble/sap6_link.h"

/*
 * Time budget (no aimed laser shot; target < 3 s, actual ~0.35 s):
 *   Storage           < 1 ms   cached boot_id
 *   Compass A         ~25 ms   one RESET+SET-cancelled read
 *   Compass B         ~25 ms
 *   Compass agreement < 1 ms   reuses the two magnitudes just read
 *   Tilt sensor       ~15 ms   8 averaged accel samples, 1 ms apart
 *   Calibration       < 1 ms
 *   Cal-health        < 1 ms   judges the in-RAM window
 *   Laser (POST)     ~250 ms   module power-up + proof-of-life + power-down
 *   Battery           ~10 ms   averaged SAADC
 *   Bluetooth         < 1 ms
 *   Display           < 1 ms
 * includeLaserShot=true swaps the POST for one SLOW measure: ~1 s typical, up to
 * the M88B 5 s SLOW timeout worst case -- which is why the aimed test is opt-in.
 */

namespace selftest {
namespace {

// --- Thresholds -- REUSED from the shot pipeline (core/shot.cpp) so the self-test
//     and a real shot judge magnetics/motion identically; do not diverge. --------
constexpr float    B_MIN_UT       = 20.0f, B_MAX_UT = 70.0f;  // plausible earth field
constexpr float    STEEL_DB_UT    = 2.0f;    // A/B |B| gradiometer gate (metal nearby)
constexpr float    STILLNESS_SD_G = 0.020f;  // hold-still gate (worst-axis accel SD)
constexpr uint16_t LASER_SQ_MAX   = 600;     // laser SQ: LOWER = stronger return
// Coarse |G|~1 g liveness/scale gate. Wide because the accel is read RAW here (no
// cal applied -- items 5/6 cover calibration), so a few-percent uncalibrated bias
// must not read as a fault.
constexpr float    G_SANE_TOL     = 0.15f;

err::Severity toErr(Severity s) {
  return s == Severity::OK   ? err::Severity::INFO
       : s == Severity::WARN ? err::Severity::WARN
                             : err::Severity::FAULT;
}

const char* verdictText(Severity s) {
  return s == Severity::OK   ? "Ready to survey"
       : s == Severity::WARN ? "Usable with warnings - read the list"
                             : "Not ready - fix the failures first";
}

// Worst severity wins; pick the matching verdict sentence. Pure -- the self-check
// exercises exactly this.
void finalize(Report& r) {
  Severity w = Severity::OK;
  for (uint8_t i = 0; i < r.count; i++)
    if ((uint8_t)r.items[i].severity > (uint8_t)w) w = r.items[i].severity;
  r.worst   = w;
  r.verdict = verdictText(w);
}

// Append one line to the Report AND mirror it to the err ring + CDC. err::report
// stores the pointer (errors.h), not a copy, so the mirrored text lives in a
// persistent static buffer -- same pattern as main.cpp's g_stLines. This also
// makes emit() safe for any source string (literal, driver sentence, local buf).
void emit(Report& rep, const char* name, Severity sev, const char* sentence) {
  static char backing[Report::kMaxItems][sizeof(Item::sentence)];
  uint8_t i = rep.count;
  if (i >= Report::kMaxItems) return;  // sized to the check list; defensive
  Item& it = rep.items[i];
  it.name     = name;
  it.severity = sev;
  snprintf(it.sentence, sizeof it.sentence, "%s", sentence);
  memcpy(backing[i], it.sentence, sizeof it.sentence);  // carries the terminator
  err::report(name, backing[i], toErr(sev));
  rep.count = i + 1;
}

// Read one compass (RESET+SET-cancelled). Calling A to completion then B keeps
// their coil pulses from ever overlapping (mmc5983ma.h sequencing contract). The
// product ID was verified by begin() at boot; a successful cancelled read here is
// the liveness proof. Emits the item; returns |B| in uT, or -1 on a read failure.
float checkCompass(Report& out, MMC5983MA& mag, const char* name) {
  MagSample m;
  if (!mag.readCancelled(m)) {  // driver already reported the bus fault
    char s[sizeof(Item::sentence)];
    snprintf(s, sizeof s, "%s did not respond - check its I2C wiring.", name);
    emit(out, name, Severity::FAIL, s);
    return -1.0f;
  }
  float b = sqrtf(m.field_uT[0] * m.field_uT[0] +
                  m.field_uT[1] * m.field_uT[1] +
                  m.field_uT[2] * m.field_uT[2]);
  char s[sizeof(Item::sentence)], nb[16];
  dtostrf(b, 0, 1, nb);
  if (b < B_MIN_UT || b > B_MAX_UT) {
    snprintf(s, sizeof s, "%s field %s uT is outside the 20-70 uT range - possible metal nearby.", name, nb);
    emit(out, name, Severity::WARN, s);
  } else {
    snprintf(s, sizeof s, "%s OK (field %s uT).", name, nb);
    emit(out, name, Severity::OK, s);
  }
  return b;
}

}  // namespace

void run(Context& ctx, Report& out, bool includeLaserShot) {
  out.count = 0;
  char s[sizeof(Item::sentence)], n1[16];

  // 1. Storage. bootId() is 0 only when the flash filesystem never mounted
  //    (storage.h: 0 is never a live boot_id), so it doubles as the "up" flag.
  {
    uint32_t bid = storage::bootId();
    if (bid != 0) {
      snprintf(s, sizeof s, "Log storage OK (session %lu).", (unsigned long)bid);
      emit(out, "Storage", Severity::OK, s);
    } else {
      emit(out, "Storage", Severity::FAIL,
           "Log storage is down - shots will still send but won't be saved on the device.");
    }
  }

  // 2-4. Magnetic checks. Deliberately run with the display left ON: unlike a survey
  //      shot (which gates the panel off for a uT-clean average), this is a coarse
  //      plausibility gate -- the panel's ~uT-scale magnetic contribution can't
  //      push a reading out of the 20-70 uT window or across the 2 uT agreement
  //      gate, so gating it off would buy nothing.
  float bA = checkCompass(out, ctx.magA, "Compass A");
  float bB = checkCompass(out, ctx.magB, "Compass B");
  if (bA >= 0.0f && bB >= 0.0f) {
    float d = fabsf(bA - bB);
    if (d > STEEL_DB_UT) {
      dtostrf(d, 0, 1, n1);
      snprintf(s, sizeof s, "Compasses disagree by %s uT - check for metal on you or nearby.", n1);
      emit(out, "Compass agreement", Severity::WARN, s);
    } else {
      emit(out, "Compass agreement", Severity::OK, "Compasses agree - no metal nearby.");
    }
  } else {
    emit(out, "Compass agreement", Severity::FAIL, "Can't compare compasses - one did not read.");
  }

  // 5. Tilt sensor: a short still read. WHO_AM_I was checked by begin() at boot; a
  //    successful read here is the liveness proof. Average |G| ~ 1 g when still,
  //    and reject the check (don't fail it) if the device is moving.
  {
    const uint8_t N = 8;
    float sx = 0, sy = 0, sz = 0, sxx = 0, syy = 0, szz = 0;
    bool live = true;
    for (uint8_t i = 0; i < N; i++) {
      ImuSample is;
      if (!ctx.imu.read(is)) { live = false; break; }  // driver reported the fault
      sx += is.accel_g[0]; sxx += is.accel_g[0] * is.accel_g[0];
      sy += is.accel_g[1]; syy += is.accel_g[1] * is.accel_g[1];
      sz += is.accel_g[2]; szz += is.accel_g[2] * is.accel_g[2];
      delay(1);  // >= 1 ms -> a fresh sample at the 1667 Hz ODR (shot.cpp waitStill)
    }
    if (!live) {
      emit(out, "Tilt sensor", Severity::FAIL, "Tilt sensor did not respond - check bus A wiring.");
    } else {
      float mx = sx / N, my = sy / N, mz = sz / N;
      float g  = sqrtf(mx * mx + my * my + mz * mz);
      // Worst-axis spread over the window = motion detector (clamp tiny negative
      // variance from float cancellation on a near-constant still signal).
      float vx = sxx / N - mx * mx; if (vx < 0) vx = 0;
      float vy = syy / N - my * my; if (vy < 0) vy = 0;
      float vz = szz / N - mz * mz; if (vz < 0) vz = 0;
      float v = vx; if (vy > v) v = vy; if (vz > v) v = vz;
      if (sqrtf(v) > STILLNESS_SD_G) {
        emit(out, "Tilt sensor", Severity::WARN, "Couldn't check the tilt sensor - hold still and re-run.");
      } else if (fabsf(g - 1.0f) > G_SANE_TOL) {
        dtostrf(g, 0, 3, n1);
        snprintf(s, sizeof s, "Tilt sensor reads %s g at rest (should be ~1.0) - it may need attention.", n1);
        emit(out, "Tilt sensor", Severity::FAIL, s);
      } else {
        dtostrf(g, 0, 3, n1);
        snprintf(s, sizeof s, "Tilt sensor OK (%s g).", n1);
        emit(out, "Tilt sensor", Severity::OK, s);
      }
    }
  }

  // 6. Calibration: is a COMPLETE cal applied, and how good is it.
  if (cal::calibrated()) {
    dtostrf(cal::current().residual_rms_deg, 0, 1, n1);
    snprintf(s, sizeof s, "Calibrated - typical error %s deg.", n1);
    emit(out, "Calibration", Severity::OK, s);
  } else {
    emit(out, "Calibration", Severity::WARN, "Not calibrated - azimuths will be raw sensor readings.");
  }

  // 6b. Distance reference. A wrong reference is a silent CONSTANT per-leg error,
  //     so make it loud: OK for the flat back (default), WARN when a spike is
  //     active (its length is added to every leg and is easy to forget).
  if (cal::distRef() == cal::DistRef::SPIKE) {
    dtostrf(cal::spikeLengthM(), 0, 2, n1);
    snprintf(s, sizeof s, "Distance reference: SPIKE, +%s m on every leg - is the spike fitted?", n1);
    emit(out, "Distance reference", Severity::WARN, s);
  } else {
    emit(out, "Distance reference", Severity::OK,
         "Distance reference: flat back (instrument back on the station).");
  }

  // 7. Cal-health speaks its own sentence. "Still collecting" comes back as OK
  //    (calhealth.h) -- that is OK-with-note, not a warning.
  {
    calhealth::Status ch = calhealth::status();
    Severity sev = ch.level == calhealth::Level::FAULT ? Severity::FAIL
                 : ch.level == calhealth::Level::WARN  ? Severity::WARN
                                                       : Severity::OK;
    emit(out, "Cal-health", sev, ch.sentence);
  }

  // 8. Laser. Always leaves the rail OFF (idle == OFF, m88b owns this).
  if (includeLaserShot) {
    // Aimed test: the operator has aimed; one SLOW (survey-grade) measure.
    if (!m88b::on()) {
      emit(out, "Laser", Severity::FAIL, "Laser did not power up - check its connector and the battery.");
    } else {
      m88b::Measurement lm = m88b::measure(m88b::Mode::SLOW);
      m88b::off();
      if (!lm.ok) {
        emit(out, "Laser", Severity::FAIL, lm.error);  // driver sentence
      } else {
        bool strong = lm.signal_quality <= LASER_SQ_MAX;
        dtostrf(lm.distance_m, 0, 2, n1);
        snprintf(s, sizeof s, "Laser OK - %s m, %s return.", n1, strong ? "strong" : "weak");
        emit(out, "Laser", strong ? Severity::OK : Severity::WARN, s);
      }
    }
  } else {
    // Quick POST: power up, confirm the module answers, power back down.
    if (m88b::begin()) emit(out, "Laser", Severity::OK, "Laser OK.");
    else               emit(out, "Laser", Severity::FAIL,
                            "Laser did not respond - check its connector and the battery.");
  }

  // 9. Battery: volts + percent + charge state.
  {
    float v   = power::batteryVolts();
    int   pct = power::batteryPercent();
    dtostrf(v, 0, 1, n1);
    if (power::usbPresent()) {
      // Shots are refused while USB powers the board (its current biases the
      // compass -- shot.cpp USB gate), so USB == not ready to shoot: WARN + how-to.
      snprintf(s, sizeof s, "Battery %s V (%d%%) - %s; unplug USB before taking shots.", n1, pct,
               power::chargeActive() ? "charging" : "on USB power");
      emit(out, "Battery", Severity::WARN, s);
    } else if (v < power::VBAT_CRIT_V) {
      // Below the rail-dropout threshold: surveying risks a brown-out mid-shot, so
      // this FAILS the check (worst severity -> verdict "Not ready ..."). Must be
      // tested before the WARN below, since a critical voltage is also < WARN.
      snprintf(s, sizeof s, "Battery critically low: %s V (%d%%) - charge before surveying.", n1, pct);
      emit(out, "Battery", Severity::FAIL, s);
    } else if (v < VBAT_LOW_WARN_V) {
      snprintf(s, sizeof s, "Battery low: %s V (%d%%) - charge soon.", n1, pct);
      emit(out, "Battery", Severity::WARN, s);
    } else {
      snprintf(s, sizeof s, "Battery %s V (%d%%).", n1, pct);
      emit(out, "Battery", Severity::OK, s);
    }
  }

  // 10. Bluetooth. The link speaks its own one-liner (purpose-built for the UI /
  //     self-test). Not connected is fine mid-survey -- shots are kept and sent
  //     later -- so this is always OK severity.
  ctx.link.statusText(s, sizeof s);
  emit(out, "Bluetooth", Severity::OK, s);

  // 11. Display. If you are reading this on the panel it obviously works; the
  //     address detail still matters on CDC. addressStatus() is the plain line.
  emit(out, "Display", ui::foundAddress() != 0 ? Severity::OK : Severity::WARN, ui::addressStatus());

  finalize(out);
  err::report("self-test", out.verdict, toErr(out.worst));  // one summary line on CDC
}

// ===========================================================================
// Pure aggregation / formatting self-check (no hardware). TEST mode.
// ===========================================================================
bool selftest_selfcheck() {
  bool ok = true;
  Report r;

  // All-OK -> "Ready to survey".
  r.count = 3;
  r.items[0].severity = Severity::OK;
  r.items[1].severity = Severity::OK;
  r.items[2].severity = Severity::OK;
  finalize(r);
  ok &= (r.worst == Severity::OK) && (strcmp(r.verdict, "Ready to survey") == 0);

  // One WARN among OKs -> worst WARN.
  r.items[1].severity = Severity::WARN;
  finalize(r);
  ok &= (r.worst == Severity::WARN) &&
        (strcmp(r.verdict, "Usable with warnings - read the list") == 0);

  // A FAIL dominates a WARN -> FAIL, whatever the order.
  r.items[2].severity = Severity::FAIL;   // {OK, WARN, FAIL}
  finalize(r);
  ok &= (r.worst == Severity::FAIL) &&
        (strcmp(r.verdict, "Not ready - fix the failures first") == 0);

  r.items[0].severity = Severity::FAIL;   // FAIL first, WARN last -> still FAIL
  r.items[1].severity = Severity::OK;
  r.items[2].severity = Severity::WARN;
  finalize(r);
  ok &= (r.worst == Severity::FAIL);

  // Severity -> err severity mapping.
  ok &= (toErr(Severity::OK)   == err::Severity::INFO);
  ok &= (toErr(Severity::WARN) == err::Severity::WARN);
  ok &= (toErr(Severity::FAIL) == err::Severity::FAULT);

  assert(ok);
  return ok;
}

}  // namespace selftest
