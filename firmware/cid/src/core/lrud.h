#pragma once
#include <stdint.h>
#include "shot.h"   // shot::ShotResult -- the accepted wall-shot input
/*
 * LRUD (Left / Right / Up / Down) passage cross-section layer for CID.
 *
 * At a survey station the caver shoots the passage walls -- Left, then Right,
 * then Up, then Down -- to record the cross-section. Each wall shot is a REAL
 * shot (az / inc / dist) that ALREADY flows through the normal pipeline -> flash
 * log -> BLE queue exactly like a leg shot (main.cpp owns that path). This module
 * is the grouping / annotation layer ON TOP, exactly like core/survey.* is for
 * legs: it takes each accepted wall shot, AUTO-CLASSIFIES it into L / R / U / D
 * by its geometry relative to the current leg bearing, and files it as a splay
 * under that direction. It changes nothing about the shot itself. It is RAM-only
 * and a live-workflow aid -- the durable record is the shot log -- so it resets
 * on a mode switch, on entering calibration, and at power-up (see reset()).
 *
 * COMPLEX WALLS (undercuts / ledges): a direction can hold MORE THAN ONE value
 * (e.g. "L 0.0 / 1.2 m"). Because every wall shot is its own splay, a direction
 * is simply a LIST of distances -- nothing is ever crammed into four fixed fields.
 *
 * ============================ L / R CLASSIFICATION =========================
 * Convention: the surveyor faces ALONG the leg bearing -- the fore direction they
 * shot the leg, i.e. the direction of travel deeper into the passage. With the
 * standard compass convention (azimuth measured CLOCKWISE from north), when you
 * face a bearing B:
 *       your RIGHT hand points to B + 90 deg   (a clockwise quarter turn)
 *       your LEFT  hand points to B - 90 deg   (an anticlockwise quarter turn)
 * Worked example -- travelling East (B = 90): facing east, North (az 0) is on your
 * LEFT and South (az 180) is on your RIGHT. So a horizontal wall shot at az 0 is
 * the LEFT wall and one at az 180 is the RIGHT wall. This is the ordinary "left of
 * the direction of travel" sense (the same handedness a driver means by "left").
 * Formally, with the signed circular difference
 *       d = (wall_az - leg_bearing) wrapped into (-180, 180]:
 *       d ~ -90  ->  LEFT        d ~ +90  ->  RIGHT
 *
 * U / D are decided by INCLINATION: a near-vertical shot is a ceiling shot (UP,
 * bore up, inc > 0) or a floor shot (DOWN, inc < 0), regardless of azimuth (a
 * plumb shot has no meaningful bearing). Vertical is tested first so a steep shot
 * that happens to lie near a perpendicular bearing is still Up / Down, not L / R.
 *
 * EXCEPTIONS: anything not near a perpendicular bin -- an oblique bearing, a
 * mid-steep inclination, or a shot fired straight down the passage -- is kept as
 * an unclassified SPLAY and announced as such. A manual re-tag path (retagLast)
 * lets the operator correct any classification. Tolerance bands + rationale are
 * named constants in the .cpp (all field-tuneable).
 * ===========================================================================
 */
namespace lrud {

enum class Dir : uint8_t { LEFT, RIGHT, UP, DOWN, SPLAY };
constexpr uint8_t kDirCount = 5;

// Pure geometric classifier -- the heart of the module, exercised directly by
// lrud_selfcheck(). All angles in degrees. SPLAY == not near a perpendicular bin.
Dir classify(float leg_bearing_deg, float wall_az_deg, float wall_inc_deg);

// Short label for a direction: "Left" / "Right" / "Up" / "Down" / "Splay".
const char* dirName(Dir d);

// Begin an LRUD station referenced to a leg bearing (degrees); clears all slots.
void begin(float leg_bearing_deg);
bool active();

// What the UI reads after each accepted wall shot.
struct WallView {
  Dir         dir;        // where the shot was filed
  bool        exception;  // true = not near perpendicular; kept as a splay
  const char* note;       // plain-English sentence for the strip + err ring
};

// Feed one ACCEPTED wall shot (r.ok == true) into the live station and get the
// view. A non-ok shot -- or a feed while no station is active -- is ignored (the
// view is returned unchanged). The returned reference points at static storage
// that stays valid until the next call.
const WallView& onWallShot(const shot::ShotResult& r);

// Manually re-tag the MOST RECENT wall shot, cycling its direction
//   forward:  L -> R -> U -> D -> Splay -> L
//   backward: the reverse
// Returns the new direction. No-op returning SPLAY if no shot has been filed yet
// (guard with shotCount()).
Dir retagLast(bool forward);

// --- read the filed slots for rendering (distances are metres; the UI converts) -
uint8_t shotCount();               // total wall shots filed this station
uint8_t count(Dir d);              // how many filed under one direction
float   distanceAt(Dir d, uint8_t i);   // i-th filed distance under a direction (m)

// Drop the live station (mode switch, calibration entry, power-up).
void reset();

// Pure-logic self-check (compiled normally; call from TEST mode). Exercises the
// classifier on hand-derived vectors (incl. the azimuth wrap and the ambiguity
// bands), multi-value-per-direction grouping, and the manual re-tag cycle.
// Returns true iff every vector passes.
bool lrud_selfcheck();

}  // namespace lrud
