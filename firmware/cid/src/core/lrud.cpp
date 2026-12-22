#include "lrud.h"

#include <math.h>          // fabsf
#include <stdio.h>         // snprintf

#include "heading.h"       // heading::wrap360 (REUSED for the circular difference)

namespace lrud {
namespace {

// ---------------------------------------------------------------------------
// Classification tolerance bands -- every one PROVISIONAL; field-tune where
// marked. The instrument's heading math targets ~0.1 deg repeatability, so these
// are NOT about sensor noise: they set how far a real wall shot may sit from the
// ideal perpendicular / vertical and still be auto-filed, versus being kept as a
// splay for the operator to place by hand. Wide enough for irregular passages,
// tight enough to leave an honest "not sure" gap so nothing is force-fit.
// ---------------------------------------------------------------------------

// LEFT / RIGHT azimuth acceptance, measured from the perpendicular-to-leg bearing
// (the ideal wall is exactly +/-90 deg off the leg). A shot within this many
// degrees of that perpendicular is filed L or R. 40 deg (not the full 45 deg that
// would split the compass into four touching quadrants) deliberately leaves a dead
// zone around the 45 deg diagonal: a genuinely diagonal shot (e.g. into a corner)
// lands OUTSIDE the band and is kept as a splay rather than being forced into a
// side. Widen for very irregular passages; narrow for tidy rectangular ones.
constexpr float LR_AZ_TOL_DEG  = 40.0f;   // TODO field-tune

// LEFT / RIGHT inclination cap: an L/R wall shot must be within this many degrees
// of level. Beyond it the shot is too steep to be a side wall. Between this and
// UD_INC_MIN_DEG is an intentional ambiguous band -> splay (neither clearly a side
// wall nor clearly a ceiling/floor shot).
constexpr float LR_INC_MAX_DEG = 45.0f;   // TODO field-tune

// UP / DOWN threshold: a shot steeper than this (|inc|) is a ceiling (up) or floor
// (down) shot whatever its azimuth. 60 deg sits well past the 45 deg diagonal, so
// a near-vertical shot bins cleanly while an obliquely angled wall shot does not
// reach it. Lower it for low, wide passages where "up/down" are only gently tilted.
constexpr float UD_INC_MIN_DEG = 60.0f;   // TODO field-tune

// Wall shots retained per station. A cross-section is normally 4-8 shots; undercuts
// and ledges add a few more. 16 is generous; a 17th overwrites the last (see file()).
constexpr uint8_t MAX_WALL = 16;

// Signed smallest angular difference (a - b), degrees, in (-180, 180], composed
// from the exposed heading::wrap360 -- EXACTLY as survey.cpp does it (the circular
// DIFFERENCE is not exposed directly, so compose it rather than duplicate the math).
inline float circDiffDeg(float a, float b) {
  return heading::wrap360(a - b + 180.0f) - 180.0f;
}

// ---------------------------------------------------------------------------
// Live station state (RAM-only). One flat list of filed shots; the per-direction
// views are derived from it, so a manual re-tag is a one-field edit and the
// insertion order (L before a later L, etc.) is preserved for display.
// ---------------------------------------------------------------------------
struct Entry { Dir dir; float dist_m; };
Entry    s_entry[MAX_WALL];
uint8_t  s_n      = 0;
bool     s_active = false;
float    s_leg    = 0.0f;      // leg bearing this station is referenced to
WallView s_view   = {};        // returned by reference

// Rotating message pool: errors.h keeps the POINTER, not a copy, so a note handed to
// the err ring must stay valid until its ring entry is evicted. The ring holds 16
// entries (errors.cpp kCap), so the pool must be 16 too -- an 8-slot pool would wrap and
// reuse a live buffer on a station with more than 8 wall shots, aliasing an err entry
// that still points at it. Same sizing (and reasoning) as survey.cpp's verdict pool.
constexpr uint8_t kMsgSlots = 16;   // match the 16-entry err ring (errors.cpp kCap)
constexpr uint8_t kMsgLen   = 48;
char    s_msg[kMsgSlots][kMsgLen];
uint8_t s_msgNext = 0;
char* nextMsg() { char* p = s_msg[s_msgNext]; s_msgNext = (uint8_t)((s_msgNext + 1) % kMsgSlots); return p; }

void file(Dir d, float dist_m) {
  if (s_n < MAX_WALL) { s_entry[s_n].dir = d; s_entry[s_n].dist_m = dist_m; s_n++; }
  else                { s_entry[MAX_WALL - 1] = Entry{ d, dist_m }; }   // full: keep newest
}

}  // namespace

// ===========================================================================
Dir classify(float leg_bearing_deg, float wall_az_deg, float wall_inc_deg) {
  // Vertical dominates: a near-vertical shot is a ceiling/floor shot whatever its
  // azimuth (a plumb shot's bearing is meaningless), so test it FIRST.
  if (fabsf(wall_inc_deg) >= UD_INC_MIN_DEG)
    return (wall_inc_deg >= 0.0f) ? Dir::UP : Dir::DOWN;

  // Horizontal wall: near level AND near the perpendicular-to-leg bearing.
  if (fabsf(wall_inc_deg) <= LR_INC_MAX_DEG) {
    const float d = circDiffDeg(wall_az_deg, leg_bearing_deg);  // + = clockwise = right
    if (fabsf(d - 90.0f) <= LR_AZ_TOL_DEG) return Dir::RIGHT;
    if (fabsf(d + 90.0f) <= LR_AZ_TOL_DEG) return Dir::LEFT;
  }

  // Oblique inclination, oblique bearing, or a shot straight down the leg.
  return Dir::SPLAY;
}

const char* dirName(Dir d) {
  switch (d) {
    case Dir::LEFT:  return "Left";
    case Dir::RIGHT: return "Right";
    case Dir::UP:    return "Up";
    case Dir::DOWN:  return "Down";
    default:         return "Splay";
  }
}

void begin(float leg_bearing_deg) {
  s_leg    = leg_bearing_deg;
  s_n      = 0;
  s_active = true;
  s_view   = WallView{};
}

bool active() { return s_active; }

const WallView& onWallShot(const shot::ShotResult& r) {
  if (!r.ok || !s_active) return s_view;      // defensive: main only feeds accepted shots

  Dir d = classify(s_leg, r.az_deg, r.inc_deg);
  file(d, r.dist_m);

  s_view.dir       = d;
  s_view.exception = (d == Dir::SPLAY);
  char* m = nextMsg();
  if (d == Dir::SPLAY) snprintf(m, kMsgLen, "Not near perpendicular - kept as splay.");
  else                 snprintf(m, kMsgLen, "Filed under %s.", dirName(d));   // distance shows in the slot
  s_view.note = m;
  return s_view;
}

Dir retagLast(bool forward) {
  if (s_n == 0) return Dir::SPLAY;            // nothing filed yet (guard with shotCount())
  uint8_t idx = (uint8_t)(s_n - 1);
  uint8_t cur = (uint8_t)s_entry[idx].dir;
  cur = forward ? (uint8_t)((cur + 1) % kDirCount)
                : (uint8_t)((cur + kDirCount - 1) % kDirCount);
  s_entry[idx].dir = (Dir)cur;
  return (Dir)cur;
}

uint8_t shotCount() { return s_n; }

uint8_t count(Dir d) {
  uint8_t c = 0;
  for (uint8_t i = 0; i < s_n; i++) if (s_entry[i].dir == d) c++;
  return c;
}

float distanceAt(Dir d, uint8_t i) {
  uint8_t c = 0;
  for (uint8_t k = 0; k < s_n; k++)
    if (s_entry[k].dir == d) { if (c == i) return s_entry[k].dist_m; c++; }
  return 0.0f;
}

void reset() {
  s_active = false;
  s_n      = 0;
  s_view   = WallView{};
}

// ===========================================================================
// Pure-logic self-check. Compiled normally; called from TEST mode. The
// classification vectors are cross-verified by a Python mirror during development.
// ===========================================================================
namespace {
bool nearly(float a, float b) { return fabsf(a - b) < 0.01f; }

shot::ShotResult wall(float az, float inc, float dist) {   // a clean accepted wall shot
  shot::ShotResult r = {};
  r.ok = true; r.az_deg = az; r.inc_deg = inc; r.dist_m = dist;
  return r;
}
}  // namespace

bool lrud_selfcheck() {
  bool ok = true;

  // (a) classification vectors. Leg bearing 90 deg = travelling East; LEFT is the
  //     North wall (az 0), RIGHT the South wall (az 180). Convention: d ~ -90 LEFT,
  //     d ~ +90 RIGHT (see lrud.h). Cross-checked against a Python mirror.
  ok &= (classify(90.0f,   0.0f,   2.0f) == Dir::LEFT);   // North wall, level -> LEFT
  ok &= (classify(90.0f, 180.0f,   2.0f) == Dir::RIGHT);  // South wall, level -> RIGHT
  ok &= (classify(90.0f,  90.0f,  80.0f) == Dir::UP);     // steep up (any az)  -> UP
  ok &= (classify(90.0f,  90.0f, -80.0f) == Dir::DOWN);   // steep down         -> DOWN
  ok &= (classify(90.0f,  45.0f,   5.0f) == Dir::SPLAY);  // 45 deg off perp    -> splay
  ok &= (classify(90.0f,  90.0f,   0.0f) == Dir::SPLAY);  // straight down leg  -> splay
  ok &= (classify(90.0f,   0.0f,  50.0f) == Dir::SPLAY);  // mid-steep (45..60) -> splay
  ok &= (classify(90.0f,  40.0f,   2.0f) == Dir::LEFT);   // d=-50: LEFT band edge (inclusive)
  ok &= (classify(90.0f,  50.0f,   2.0f) == Dir::SPLAY);  // d=-40: just outside -> splay
  //     Azimuth wrap: leg 350, wall az 260 -> d = -90 -> LEFT; az 80 = 350+90 -> RIGHT.
  ok &= (classify(350.0f, 260.0f,  1.0f) == Dir::LEFT);
  ok &= (classify(350.0f,  80.0f,  1.0f) == Dir::RIGHT);

  // (b) grouping, multiple-values-per-direction (an undercut = two LEFT values),
  //     the splay exception, and the manual re-tag cycle.
  reset();
  begin(90.0f);
  ok &= active();
  ok &= (onWallShot(wall(  0.0f, 1.0f, 1.0f)).dir == Dir::LEFT);   // first LEFT
  ok &= (onWallShot(wall(  0.0f, 1.0f, 2.5f)).dir == Dir::LEFT);   // undercut -> second LEFT
  ok &= (count(Dir::LEFT) == 2);
  ok &= nearly(distanceAt(Dir::LEFT, 0), 1.0f) && nearly(distanceAt(Dir::LEFT, 1), 2.5f);
  ok &= (onWallShot(wall(180.0f, 0.0f, 3.0f)).dir == Dir::RIGHT);
  { const WallView& v = onWallShot(wall(45.0f, 5.0f, 4.0f));       // exception -> splay
    ok &= v.exception && (v.dir == Dir::SPLAY); }
  ok &= (count(Dir::SPLAY) == 1);
  ok &= (shotCount() == 4);

  //     Manual re-tag: cycle the just-taken splay forward (Splay -> Left) then back.
  ok &= (retagLast(true) == Dir::LEFT);
  ok &= (count(Dir::SPLAY) == 0) && (count(Dir::LEFT) == 3);
  ok &= (retagLast(false) == Dir::SPLAY);
  ok &= (count(Dir::SPLAY) == 1);

  reset();                 // leave no live station behind
  ok &= !active();
  return ok;
}

}  // namespace lrud
