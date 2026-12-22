#pragma once
#include <stdint.h>

#include "heading.h"  // heading::Vec3

/*
 * Calibration-health monitor for CID -- detects calibration drift with NO
 * external reference, using the physical invariants of a rigid, calibrated
 * instrument:
 *
 *   |G|   gravity magnitude is 1 g in every orientation
 *   |B|   the local field magnitude is the same in every orientation
 *   dip   the angle between gravity and the field is the same in every
 *         orientation (the magnetic dip)
 *
 * The ABSOLUTE values of |B| and dip change from cave to cave, so they prove
 * nothing. What a healthy calibration guarantees is CONSISTENCY ACROSS
 * ORIENTATIONS: feed() keeps a small window of recent shots and status()
 * judges the SPREAD of each invariant over that window, compared against what
 * the calibration itself achieved (the stored fit residual is the baseline --
 * a cal that fitted to 0.2 deg cannot legitimately wobble by 2 deg).
 *
 * The dual MMC5983MA pair is the disambiguator: the two compasses sit ~28 mm
 * apart (routed U1<->U2 = 28.055 mm) and are independently calibrated into the
 * same bore frame, so
 *   - both wobbling TOGETHER (A/B still agreeing)  -> the shared cause is the
 *     calibration (or the instrument itself): flag cal drift.
 *   - A and B DISAGREEING (vector difference)      -> a field gradient across
 *     28 mm = something magnetic nearby: flag the environment, not the cal.
 *
 * Decision table (spreads = sample SD over the window; all thresholds have
 * floors and scale with the cal residual baseline r, see calhealth.cpp):
 *
 *   observation                                verdict (plain English)
 *   ------------------------------------------------------------------------
 *   mean |Ba - Bb| or its spread high          "metal nearby" (environment)
 *   |G| spread high                            "tilt sensor may need recal"
 *   dip spread high, |B| and |G| spreads OK    "compass and tilt sensors
 *                                               disagree - check calibration"
 *                                               (mag<->accel alignment; a knock)
 *   |B| spread high, mags agreeing             "compass calibration may have
 *                                               drifted"
 *   everything under thresholds                OK
 *
 * Wiring (integration wave): after every accepted survey shot -- and from the
 * survey-verify self-test -- call
 *     calhealth::feed(cal::correctMagA(...), cal::correctMagB(...),
 *                     cal::correctAccel(...));
 * with the calibrated, bore-frame vectors, then surface status() when it is
 * not OK. cal::Session::accept() calls reset() automatically.
 */

namespace calhealth {

enum class Level : uint8_t { OK, WARN, FAULT };

struct Status {
  Level       level;
  const char* sentence;  // static storage; never nullptr
};

// Forget the window (new calibration or new survey site).
void reset();

// One accepted shot's calibrated vectors (bore frame; uT / uT / g).
void feed(const heading::Vec3& magA_uT, const heading::Vec3& magB_uT,
          const heading::Vec3& accel_g);

// Judge the current window. With fewer than 8 shots the verdict is OK
// ("not enough data yet" is not a fault).
Status status();

// Synthetic drift scenarios (|G| shift, single-mag disagreement, dip wobble,
// common |B| wobble) must each raise exactly the right flag + sentence.
bool calhealth_selfcheck();

}  // namespace calhealth
