#pragma once
#include <stdint.h>
#include "shot.h"   // shot::ShotResult -- the accepted-shot input
/*
 * Survey-workflow quality layer for CID -- the on-device leg quality gate.
 *
 * DESIGN INTENT: survey accuracy comes from the PROTOCOL, not single-shot
 * precision. Repeated forward shots + front/back (fore/back) closure crush random
 * error and catch blunders, magnetic anomalies and clino zero-error. This module
 * is the live quality gate: it tells the surveyor NOW when a leg smells wrong,
 * while re-shooting still costs seconds.
 *
 * It groups consecutive accepted shots and classifies each new one against the
 * live "leg" (a run of agreeing shots whose running mean is what the surveyor
 * reads):
 *   - a re-shot of the same leg that AGREES  -> folded into the running mean;
 *   - a re-shot that DISAGREES               -> flagged (not folded);
 *   - the BACK-SHOT of the leg (~180 deg round, inclination negated, distance
 *     equal) -> the fore/back closure error is computed and graded.
 *
 * It changes NOTHING about the shot itself: every individual shot still goes to
 * the flash log and the BLE queue exactly as before (main.cpp owns that path).
 * This layer only groups, averages and verdicts on top. It is RAM-only and a
 * live-workflow aid -- the durable record is the shot log -- so it resets on a
 * mode switch, on entering calibration, and at power-up (see reset()).
 *
 * ================================ CLASSIFICATION ============================
 * On each accepted shot, compared against the current group's running mean, in
 * this order (the first match wins):
 *
 *   condition                                              -> Event    announced
 *   ----------------------------------------------------------------------------
 *   no active group (first shot / after a reset)           -> NEW_LEG   no
 *   ENDPOINT within the distance-scaled AGREE radius [+]   -> REPEAT    yes (INFO)
 *   ~180 deg round + inc negated + distance within window  -> BACKSHOT  yes (band)
 *   ~180 deg round + inc negated + distance OUT of window   -> NEW_LEG   yes (WARN) [*]
 *   none of the above, group already has >= 2 shots        -> DISAGREE  yes (WARN)
 *   none of the above, group has 1 shot                    -> NEW_LEG   no
 *
 *   [+] The AGREE criterion is CARTESIAN: the shot's endpoint (unit(az,inc) x
 *   dist) must land within max(10 cm, 1.5% of the leg) of the group's mean
 *   endpoint (survey.cpp constants block). One number replaces the earlier
 *   az/inc/dist window triple: it scales with leg length and is immune to the
 *   near-vertical azimuth singularity (az noise ~1/cos(inc) moves the endpoint
 *   by only dist*cos(inc)*daz -- the factors cancel). Back-shot detection stays
 *   ANGULAR: fore and back endpoints have different origins, so folding az/inc
 *   is the only way to compare them.
 *
 *   [*] The ambiguity guard: a shot that looks like a back-shot on bearing and
 *   inclination but whose distance does NOT match is TAKEN AS a new leg pointing
 *   backward (fore and back traverse the SAME physical leg, so their laser distances
 *   are equal to mm-class -- distance is the discriminator). But this is genuinely
 *   ambiguous: it may instead be a real back-shot whose distance was BLUNDERED, which
 *   would otherwise silently skip the fore/back closure check. So the classification
 *   stays NEW_LEG (the safe default) but it is NOT mute -- a WARN sentence discloses
 *   the mismatch ("Back-shot? distance off X.X m ...") to re-shoot or confirm the leg.
 *
 * A NEW_LEG / DISAGREE / BACKSHOT all (re)seed the group with the incoming shot,
 * so back-shot repeats group together and the next fore leg starts clean. DISAGREE
 * is advisory ("check aim or re-shoot"): it can fire once when you start a new leg
 * after repeating the previous one -- it self-heals because the new shot becomes
 * the seed of the new group, which immediately owns the following shots.
 * ===========================================================================
 */
namespace survey {

enum class Event : uint8_t { NEW_LEG, REPEAT, DISAGREE, BACKSHOT };

// Verdict severity band -- main.cpp maps this to err::Severity for the ring.
enum class Level : uint8_t { INFO, WARN };

// What the UI reads after each accepted shot. disp_* are the values the surveyor
// should read (the running mean, the fore/back-corrected leg, or -- on a
// disagreement -- the raw outlier). verdict is a plain-English sentence for the
// status strip and the err ring (or nullptr when there is nothing to announce);
// warning carries the WORST contributing shot's quality caution forward, so a leg
// built from a flagged shot still says so (nullptr when the leg is clean).
struct LegView {
  Event       event;
  bool        show;          // false -> quiet new leg: the UI just shows the raw shot
  float       disp_dist_m;   // metres (the display converts to feet as it already does)
  float       disp_az_deg;   // 0..360
  float       disp_inc_deg;  // -90..+90
  uint16_t    count;         // shots in the current group after this shot (badge)
  const char* verdict;       // leg verdict sentence for strip + ring, or nullptr
  Level       level;         // verdict band -> INFO / WARN
  const char* warning;       // worst contributing shot's quality warning, or nullptr
};

// Feed one ACCEPTED shot (r.ok == true) into the live leg workflow and get the
// updated leg view. A non-ok shot is ignored (the view is returned unchanged) --
// main.cpp only calls this on the accepted path. The returned reference points at
// static storage that stays valid until the next call.
const LegView& onShot(const shot::ShotResult& r);

// Drop the live leg (mode switch, calibration entry, power-up). Legs are a RAM-only
// live aid; the durable record is the shot log, which this never touches.
void reset();

// Pure-logic self-check (compiled normally; call from TEST mode). Exercises the
// circular azimuth difference (incl. the 359/1 wrap), the endpoint AGREE gate
// (near-vertical repeat the old angular window split, long-leg radius scaling,
// genuine new legs still rejected), back-shot detection true / false /
// ambiguous-distance cases, the fore/back closure math on a synthetic pair with
// known error, and the multi-shot group mean + disagreement trip. Returns true
// iff every vector passes.
bool survey_selfcheck();

}  // namespace survey
