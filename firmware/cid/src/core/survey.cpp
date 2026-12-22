#include "survey.h"

#include <avr/dtostrf.h>   // dtostrf() -- not pulled in by Arduino.h on this core
#include <math.h>          // fabsf
#include <stdio.h>         // snprintf

#include "heading.h"       // heading::wrap360, heading::circularMeanDeg (REUSED, not copied)

namespace survey {
namespace {

// ---------------------------------------------------------------------------
// Detection windows and quality bands -- every one PROVISIONAL; field-tune where
// marked. Justified against the instrument's own noise floor (heading math targets
// ~0.1 deg repeatability; the shot pipeline averages N=8 to cut RMS noise by
// sqrt(8) = 2.83x) plus the operator's hand re-aim tremor at a target.
// ---------------------------------------------------------------------------

// --- same-leg AGREE criterion (is this a re-shot of the current leg?) ---
// CARTESIAN ENDPOINT gate (idea from Mr_Zappy PR#17), REPLACING the earlier
// az/inc/dist window triple. Each shot's ENDPOINT = unit(az,inc) * dist; the shot
// agrees with the group iff its endpoint lies within a distance-scaled radius of
// the group's mean endpoint. One physically-meaningful number subsumes all three
// old windows, and it fixes their two real defects:
//   * SCALING -- an angular window is a lateral error PROPORTIONAL to leg length
//     (the old 3 deg = 5 cm at 1 m but 1.6 m at 30 m); the endpoint radius scales
//     with the leg, so long legs are graded as tightly as short ones.
//   * NEAR-VERTICAL SINGULARITY -- the accel-derived azimuth is ill-conditioned
//     near +/-90 deg inclination (az noise grows ~1/cos(inc)), so honest repeats
//     of a steep leg scattered az by tens of degrees and the old window FALSELY
//     SPLIT the leg. The endpoint is immune by construction: an az error moves
//     the endpoint by only dist*cos(inc)*daz -- the cos(inc) shrinks exactly as
//     fast as the az noise grows, so the endpoint error stays bounded at
//     ~dist * (horizontal-plane angular noise) at ANY inclination.
// Back-shot detection below deliberately STAYS angular: fore and back endpoints
// are measured from OPPOSITE stations (different origins), so endpoints cannot
// compare -- folding az/inc is that check's whole point. Nor can the endpoint
// gate steal a vertical back-shot first: its endpoint sits ~2*dist away (z sign
// flips), never inside the radius.
//
// Radius: R = max(FLOOR, FRAC * leg length).
// BCRA Grade 6 asks +/-0.5 deg per reading = sin(0.5 deg) ~= 0.87% of distance
// lateral per shot; two shots contributing RSS ~= 1.2%, rounded up to 1.5% for
// the operator's target-point choice at range.
constexpr float AGREE_ENDPOINT_FRAC    = 0.015f;  // TODO field-tune
// Floor: the laser itself is mm-class, so the short-range budget is target-point
// repeatability (re-lighting "the same" natural feature is cm-class) plus the
// BCRA Grade 6 distance-reading tolerance (+/-10 cm). Matches the old 10 cm
// distance window at short range.
constexpr float AGREE_ENDPOINT_FLOOR_M = 0.10f;   // TODO field-tune

// --- back-shot DETECTION windows (is this the reverse shot of the current leg?) ---
// A real back-shot legitimately carries MORE error than a repeat -- it IS the error
// we are measuring (magnetic anomaly, clino zero-error, blunder). So detection is
// wider than AGREE: wide enough to catch and then GRADE a poor back-shot, yet with
// the inclination-negation and distance gates it will not catch a random new leg.
// Beyond these a shot is not credibly the same leg reversed -> taken as a new leg.
constexpr float BACK_AZ_DEG    = 8.0f;   // TODO field-tune
constexpr float BACK_INC_DEG   = 8.0f;   // TODO field-tune
// Distance is the AMBIGUITY DISCRIMINATOR (see survey.h decision table): fore and
// back traverse the SAME physical leg, so their laser ranges are equal to mm-class
// plus target-point parallax. A "back-shot-shaped" shot whose distance differs by
// more than this is an intentional new leg pointing backward -> new leg, say nothing.
// ABSOLUTE ON PURPOSE (unlike the leg-scaled endpoint radius above): fore and back
// both aim at a FIXED marked station, so their range mismatch measures station-
// targeting error -- bounded by marking practice (~cm), not proportional to leg
// length. The endpoint radius scales because free re-aim scatter is angular
// (tremor x distance); station-to-station distance mismatch is not.
constexpr float BACK_DIST_M    = 0.10f;  // TODO field-tune

// --- fore/back closure quality bands (grade a detected back-shot) ---
// Applied to BOTH the azimuth and inclination closure error; the leg's band is the
// worse of the two. BCRA Grade 6 requires instrument readings accurate to +/-0.5 deg;
// this device targets ~0.1 deg repeatability (10x better), so on THIS instrument a
// well-shot fore/back pair closes well under 0.5 deg -- anything past that is real
// error (aim, anomaly, zero-error), not sensor noise.
constexpr float CLOSURE_GOOD_DEG = 0.5f;  // <= GOOD: meets BCRA Grade 6      // TODO field-tune
constexpr float CLOSURE_POOR_DEG = 1.5f;  // >= POOR: misses Grade 6 by ~3x   // TODO field-tune
// (GOOD boundary is inclusive at 0.5; POOR inclusive at 1.5; between = FAIR.)

// At most this many shots contribute to the running mean. N=8 already crushes RMS
// noise by sqrt(8) (mirroring the shot pipeline's own N_AVG=8), and no cave leg is
// re-shot more. A 9th+ agreeing shot still increments the badge and OVERWRITES the
// oldest ring slot, so past 8 the mean (and the endpoint centroid built from it) is
// a SLIDING WINDOW of the last 8 shots, not a frozen all-time mean.
constexpr uint8_t MAX_GROUP = 8;

// ---------------------------------------------------------------------------
// Reported-verdict storage. errors.h keeps the POINTER, not a copy, so a verdict
// reported to the err ring must stay valid until its ring entry is evicted. The ring
// holds 16 entries (errors.cpp kCap); main.cpp reports every non-null verdict, so a
// rotating pool of 16 slots guarantees a slot is only reused once 16 newer verdicts
// have pushed the old entry out. The live strip re-reads the current slot each frame,
// which is likewise always valid.
// ---------------------------------------------------------------------------
constexpr uint8_t kMsgSlots = 16;
constexpr uint8_t kMsgLen   = 64;
char    s_msg[kMsgSlots][kMsgLen];
uint8_t s_msgNext = 0;
char* nextMsg() { char* p = s_msg[s_msgNext]; s_msgNext = (uint8_t)((s_msgNext + 1) % kMsgSlots); return p; }

// ---------------------------------------------------------------------------
// Live group state (RAM-only).
// ---------------------------------------------------------------------------
bool     s_have = false;                      // an active group exists
float    s_az[MAX_GROUP], s_inc[MAX_GROUP], s_dist[MAX_GROUP];  // ring buffers
uint16_t s_n = 0;                             // shots in the group (badge)
uint8_t  s_worstRank = 0;                     // worst quality-flag rank in the group
const char* s_worstMsg = nullptr;             // its sentence (or nullptr)
LegView  s_view = {};                         // returned by reference

// Signed smallest angular difference (a - b) in (-180, +180], built from the
// exposed heading::wrap360 -- the pipeline needs a circular DIFFERENCE, which
// heading exposes only implicitly, so compose it rather than duplicate the math.
inline float circDiffDeg(float a, float b) {
  return heading::wrap360(a - b + 180.0f) - 180.0f;
}

// ---------------------------------------------------------------------------
// Endpoint math (pure; exercised by the self-check + mirrored in the host gate).
// A shot's endpoint in station-local NED-style coordinates, metres:
//   x = North-ish, y = East-ish, z = up-positive along the bore inclination.
// Only DIFFERENCES between endpoints are used, so the exact frame convention
// cancels; what matters is that it is one consistent bijection of (az,inc,dist).
// ---------------------------------------------------------------------------
constexpr float DEG2RAD = 0.017453292519943295f;
struct Point3 { float x, y, z; };
inline Point3 endpointOf(float az_deg, float inc_deg, float dist_m) {
  float ci = cosf(inc_deg * DEG2RAD);
  return Point3{dist_m * ci * cosf(az_deg * DEG2RAD),
                dist_m * ci * sinf(az_deg * DEG2RAD),
                dist_m * sinf(inc_deg * DEG2RAD)};
}
inline float endpointGapM(const Point3& a, const Point3& b) {
  float dx = a.x - b.x, dy = a.y - b.y, dz = a.z - b.z;
  return sqrtf(dx * dx + dy * dy + dz * dz);
}
inline float agreeRadiusM(float dist_m) {
  float r = AGREE_ENDPOINT_FRAC * dist_m;
  return r > AGREE_ENDPOINT_FLOOR_M ? r : AGREE_ENDPOINT_FLOOR_M;
}

// Worst (highest-priority) quality flag on a shot, matching main.cpp's surfacing
// order steel > field > gyro > unsteady > laser (gyro outranks unsteady: a failed
// tilt cross-check means the INC number itself is suspect, not just noisy; the
// environment flags still outrank both). rank 0 = clean; the message is a stable
// literal owned by shot.cpp, safe to hold by pointer.
uint8_t worstFlagRank(const shot::ShotResult& r, const char** msg) {
  if (r.steel.set)    { *msg = r.steel.message;    return 5; }
  if (r.field.set)    { *msg = r.field.message;    return 4; }
  if (r.gyro.set)     { *msg = r.gyro.message;     return 3; }
  if (r.unsteady.set) { *msg = r.unsteady.message; return 2; }
  if (r.laser.set)    { *msg = r.laser.message;    return 1; }
  *msg = nullptr; return 0;
}

// --- running mean over the group (order-independent, so the ring buffer is fine) --
uint8_t groupLen() { return s_n < MAX_GROUP ? (uint8_t)s_n : MAX_GROUP; }
float meanAz()  { return heading::circularMeanDeg(s_az, groupLen()); }
float meanInc() { float s = 0; uint8_t k = groupLen(); for (uint8_t i = 0; i < k; i++) s += s_inc[i];  return s / k; }
float meanDist(){ float s = 0; uint8_t k = groupLen(); for (uint8_t i = 0; i < k; i++) s += s_dist[i]; return s / k; }
// Group endpoint = VECTOR mean of the member endpoints (recomputed from the ring;
// k <= 8 so the cost is trivial). Deliberately NOT the endpoint of the angular
// means: near vertical the circular mean of legitimately-scattered azimuths is
// ill-defined and its endpoint could sit a radius away from every member --
// falsely breaking the very group the endpoint gate exists to hold together.
// The vector mean is well-defined at any inclination.
Point3 meanEndpoint() {
  Point3 m{0, 0, 0};
  uint8_t k = groupLen();
  for (uint8_t i = 0; i < k; i++) {
    Point3 e = endpointOf(s_az[i], s_inc[i], s_dist[i]);
    m.x += e.x; m.y += e.y; m.z += e.z;
  }
  m.x /= k; m.y /= k; m.z /= k;
  return m;
}

void seed(const shot::ShotResult& r) {   // start a fresh group from one shot
  s_az[0] = r.az_deg; s_inc[0] = r.inc_deg; s_dist[0] = r.dist_m;
  s_n = 1; s_have = true;
  s_worstRank = worstFlagRank(r, &s_worstMsg);
}
void fold(const shot::ShotResult& r) {   // add an agreeing shot to the group
  uint8_t i = (uint8_t)(s_n % MAX_GROUP);
  s_az[i] = r.az_deg; s_inc[i] = r.inc_deg; s_dist[i] = r.dist_m;
  s_n++;
  const char* m; uint8_t rk = worstFlagRank(r, &m);
  if (rk > s_worstRank) { s_worstRank = rk; s_worstMsg = m; }
}

// ---------------------------------------------------------------------------
// Fore/back closure. fold the back azimuth by 180 deg and negate the back
// inclination, then compare to the fore; the corrected leg is the average of the
// two independent estimates. Pure -- exercised directly by the self-check.
// ---------------------------------------------------------------------------
struct Closure {
  float az_err_deg, inc_err_deg, dist_err_m;    // fore vs (back folded)
  float az_corr_deg, inc_corr_deg, dist_corr_m; // corrected (averaged) leg
};
Closure closeLeg(float azF, float incF, float distF, float azB, float incB, float distB) {
  float azBf = heading::wrap360(azB + 180.0f);          // back bearing folded to fore sense
  float incBf = -incB;                                   // back inclination negated to fore sense
  float az2[2] = { azF, azBf };
  Closure c;
  c.az_err_deg   = fabsf(circDiffDeg(azF, azBf));
  c.inc_err_deg  = fabsf(incF - incBf);                  // == |incF + incB|
  c.dist_err_m   = fabsf(distF - distB);
  c.az_corr_deg  = heading::circularMeanDeg(az2, 2);
  c.inc_corr_deg = (incF + incBf) * 0.5f;
  c.dist_corr_m  = (distF + distB) * 0.5f;
  return c;
}

// Band a single-axis closure error. GOOD boundary inclusive at CLOSURE_GOOD_DEG,
// POOR inclusive at CLOSURE_POOR_DEG; strictly between = FAIR.
enum class Band : uint8_t { GOOD, FAIR, POOR };
Band bandOf(float err) {
  if (err <= CLOSURE_GOOD_DEG) return Band::GOOD;
  if (err >= CLOSURE_POOR_DEG) return Band::POOR;
  return Band::FAIR;
}

// ---- LegView builders (each sets s_view and returns it by reference) ----------
const LegView& fillNewLeg(const shot::ShotResult& r) {   // silent; UI shows the raw shot
  s_view.event = Event::NEW_LEG; s_view.show = false;
  s_view.disp_dist_m = r.dist_m; s_view.disp_az_deg = r.az_deg; s_view.disp_inc_deg = r.inc_deg;
  s_view.count = 1;
  s_view.verdict = nullptr; s_view.level = Level::INFO;
  s_view.warning = s_worstMsg;      // this (just-seeded) shot's own worst flag, if any
  return s_view;
}
const LegView& fillRepeat() {   // agreeing re-shot folded into the mean
  s_view.event = Event::REPEAT; s_view.show = true;
  s_view.disp_dist_m = meanDist(); s_view.disp_az_deg = meanAz(); s_view.disp_inc_deg = meanInc();
  s_view.count = s_n;
  char* m = nextMsg();
  snprintf(m, kMsgLen, "%u shots agree - mean shown.", (unsigned)s_n);
  s_view.verdict = m; s_view.level = Level::INFO;
  s_view.warning = s_worstMsg;      // leg built from a flagged shot still says so
  return s_view;
}
const LegView& fillDisagree(const shot::ShotResult& r, uint16_t prevCount) {
  s_view.event = Event::DISAGREE; s_view.show = true;
  s_view.disp_dist_m = r.dist_m; s_view.disp_az_deg = r.az_deg; s_view.disp_inc_deg = r.inc_deg;  // the outlier
  s_view.count = 1;                 // the shot has (re)seeded a new group
  char* m = nextMsg();
  snprintf(m, kMsgLen, "Shot differs from the last %u - check aim or re-shoot.", (unsigned)prevCount);
  s_view.verdict = m; s_view.level = Level::WARN;
  s_view.warning = s_worstMsg;
  return s_view;
}
const LegView& fillBackshot(const Closure& c, uint16_t contrib,
                            uint8_t foreRank, const char* foreMsg) {
  Band b = bandOf(c.az_err_deg) >= bandOf(c.inc_err_deg) ? bandOf(c.az_err_deg) : bandOf(c.inc_err_deg);
  s_view.event = Event::BACKSHOT; s_view.show = true;
  s_view.disp_dist_m = c.dist_corr_m; s_view.disp_az_deg = c.az_corr_deg; s_view.disp_inc_deg = c.inc_corr_deg;
  s_view.count = contrib;
  char az[8], in[8];
  dtostrf(c.az_err_deg, 0, 1, az);
  dtostrf(c.inc_err_deg, 0, 1, in);
  char* m = nextMsg();
  if (b == Band::GOOD) {
    snprintf(m, kMsgLen, "Good leg - fore/back closes %s deg az, %s deg inc.", az, in);
    s_view.level = Level::INFO;
  } else if (b == Band::FAIR) {
    snprintf(m, kMsgLen, "Check leg - fore/back off %s deg az, %s deg inc.", az, in);
    s_view.level = Level::WARN;
  } else {
    snprintf(m, kMsgLen, "Poor leg - fore/back off %s deg az, %s deg inc - re-shoot.", az, in);
    s_view.level = Level::WARN;
  }
  s_view.verdict = m;
  // Carry the worse of the fore group's and the back-shot's quality warning.
  s_view.warning = (foreRank >= s_worstRank) ? foreMsg : s_worstMsg;
  return s_view;
}
// A back-shot-shaped shot (bearing + negated inclination match) whose DISTANCE is OUT
// of the window. Classified NEW_LEG -- fore and back of one leg range equal to mm-class,
// so a mismatched distance means this is not that leg's back-shot -- but UNLIKE a plain
// new leg it is NOT silent: it may instead be a real back-shot whose distance was
// BLUNDERED, and staying mute would skip the fore/back closure check on the very blunder
// class this module exists to catch. So announce the mismatch (WARN, which always wins
// the status strip) and keep the NEW_LEG verdict (the safe default). survey.h table [*].
const LegView& fillAmbiguousBack(const shot::ShotResult& r, float distDiff) {
  s_view.event = Event::NEW_LEG; s_view.show = true;   // NEW_LEG, but announced (not mute)
  s_view.disp_dist_m = r.dist_m; s_view.disp_az_deg = r.az_deg; s_view.disp_inc_deg = r.inc_deg;
  s_view.count = 1;
  char db[8];
  dtostrf(distDiff, 0, 1, db);
  char* m = nextMsg();
  snprintf(m, kMsgLen, "Back-shot? distance off %s m - check target or new leg.", db);
  s_view.verdict = m; s_view.level = Level::WARN;
  s_view.warning = s_worstMsg;      // this (just-seeded) shot's own worst flag, if any
  return s_view;
}

}  // namespace

// ===========================================================================
const LegView& onShot(const shot::ShotResult& r) {
  if (!r.ok) return s_view;                 // defensive: main only calls on accepted shots

  if (!s_have) { seed(r); return fillNewLeg(r); }

  const float maz = meanAz(), minc = meanInc(), mdist = meanDist();

  // 1. Same leg re-shot and it AGREES -> fold into the running mean. The AGREE
  //    criterion is the CARTESIAN ENDPOINT gate (see the constants block up top):
  //    the shot's endpoint must land within the distance-scaled radius of the
  //    group's mean endpoint. Immune to the near-vertical azimuth singularity
  //    and scales correctly with leg length.
  if (endpointGapM(endpointOf(r.az_deg, r.inc_deg, r.dist_m), meanEndpoint())
        <= agreeRadiusM(mdist)) {
    fold(r);
    return fillRepeat();
  }

  // 2. Back-shot shape: ~180 deg round with the inclination negated.
  if (fabsf(circDiffDeg(r.az_deg, heading::wrap360(maz + 180.0f))) <= BACK_AZ_DEG &&
      fabsf(r.inc_deg + minc)                                      <= BACK_INC_DEG) {
    if (fabsf(r.dist_m - mdist) <= BACK_DIST_M) {          // distance matches -> real back-shot
      Closure  c        = closeLeg(maz, minc, mdist, r.az_deg, r.inc_deg, r.dist_m);
      uint16_t contrib  = (uint16_t)(s_n + 1);
      uint8_t  foreRank = s_worstRank; const char* foreMsg = s_worstMsg;
      seed(r);                                             // reseed with the back-shot
      return fillBackshot(c, contrib, foreRank, foreMsg);
    }
    // Distance disagrees. Taken as a new leg that happens to point backward (the safe
    // default) -- but genuinely ambiguous: it may be a real back-shot whose distance was
    // BLUNDERED. Do NOT stay mute; disclose the mismatch (survey.h decision table [*]).
    const float distDiff = fabsf(r.dist_m - mdist);
    seed(r);
    return fillAmbiguousBack(r, distDiff);
  }

  // 3. Neither agrees nor reverses.
  bool     established = (s_n >= 2);
  uint16_t prevCount   = s_n;
  seed(r);                                                 // this shot starts a new group
  if (established) return fillDisagree(r, prevCount);       // established leg broken -> flag it
  return fillNewLeg(r);                                     // a single prior shot -> just a new leg
}

void reset() {
  s_have = false;
  s_n = 0;
  s_worstRank = 0;
  s_worstMsg = nullptr;
  s_view = LegView{};
}

// ===========================================================================
// Pure-math self-check. Compiled normally; called from TEST mode.
// ===========================================================================
namespace {
bool nearly(float a, float b, float eps) { return fabsf(a - b) < eps; }

// Build a clean accepted shot for the vectors below.
shot::ShotResult mk(float az, float inc, float dist) {
  shot::ShotResult r = {};
  r.ok = true; r.az_deg = az; r.inc_deg = inc; r.dist_m = dist;
  return r;
}
}  // namespace

bool survey_selfcheck() {
  bool ok = true;
  const float E = 0.05f;

  // (a) circular azimuth difference, including the 359/1 wrap. circDiff is (a-b),
  //     signed, shortest way round: 1 is +2 deg from 359 (across 0), and 359 is
  //     -2 deg from 1.
  ok &= nearly(circDiffDeg(1.0f, 359.0f),  2.0f, E);
  ok &= nearly(circDiffDeg(359.0f, 1.0f), -2.0f, E);
  ok &= nearly(circDiffDeg(90.0f, 0.0f),  90.0f, E);
  ok &= nearly(circDiffDeg(0.0f, 90.0f), -90.0f, E);
  ok &= nearly(circDiffDeg(10.0f, 350.0f), 20.0f, E);

  // (a2) endpoint math primitives: an identical shot has gap 0; a pure-radial
  //      0.30 m difference reads as exactly 0.30 m; the radius floors at 0.10 m
  //      and scales at 1.5% of the leg beyond the floor.
  ok &= nearly(endpointGapM(endpointOf(90, 5, 10), endpointOf(90, 5, 10)), 0.0f, 1e-4f);
  ok &= nearly(endpointGapM(endpointOf(90, 5, 10), endpointOf(90, 5, 10.3f)), 0.3f, 1e-3f);
  ok &= nearly(agreeRadiusM(1.0f), 0.10f, 1e-4f);    // floored
  ok &= nearly(agreeRadiusM(30.0f), 0.45f, 1e-4f);   // 1.5% of 30 m

  // (b) back-shot detection: true / false / ambiguous-distance.
  //     Establish a fore leg (two agreeing shots at az 90, inc +5, dist 10).
  reset();
  ok &= (survey::onShot(mk(90.0f, 5.0f, 10.0f)).event == Event::NEW_LEG);
  ok &= (survey::onShot(mk(90.0f, 5.0f, 10.0f)).event == Event::REPEAT);
  //   TRUE  : az 270 (=90+180), inc -5 (negated), dist 10 (equal)  -> BACKSHOT.
  ok &= (survey::onShot(mk(270.0f, -5.0f, 10.0f)).event == Event::BACKSHOT);
  //   FALSE (agrees, not a back-shot): a genuine re-shot -- 0.5 deg off at 10 m
  //   puts the endpoint ~0.087 m from the group's, inside the 0.15 m radius --
  //   is a REPEAT, never a BACKSHOT.
  reset();
  survey::onShot(mk(90.0f, 5.0f, 10.0f));
  survey::onShot(mk(90.0f, 5.0f, 10.0f));
  ok &= (survey::onShot(mk(90.5f, 5.0f, 10.01f)).event == Event::REPEAT);
  //   GENUINE NEW LEG still rejected at short range: 2 deg off at 10 m is a
  //   0.35 m endpoint gap -- a different target point, NOT folded (the OLD 3-deg
  //   angular window wrongly accepted exactly this shot).
  reset();
  survey::onShot(mk(90.0f, 5.0f, 10.0f));
  survey::onShot(mk(90.0f, 5.0f, 10.0f));
  ok &= (survey::onShot(mk(92.0f, 5.0f, 10.0f)).event == Event::DISAGREE);

  // (b2) NEAR-VERTICAL repeat: the singularity case the endpoint gate exists for.
  //      At inc 88 the tilt-comp azimuth is ill-conditioned, so an honest repeat
  //      reports az 15 deg away -- the OLD 3-deg az window SPLIT this leg; the
  //      endpoint gap is only ~0.096 m (< 0.15 m radius) -> REPEAT.
  reset();
  survey::onShot(mk(10.0f, 88.0f, 10.0f));
  { const LegView& v = survey::onShot(mk(25.0f, 88.2f, 10.03f));
    ok &= (v.event == Event::REPEAT) && (v.count == 2); }

  // (b3) LONG-LEG scaling: at 30 m the radius is 0.45 m (1.5%), so a 0.5-deg
  //      re-aim (0.26 m) folds, while a 2-deg different target (endpoint 1.05 m
  //      from the FIRST shot; ~0.92 m from the folded 2-shot group mean the gate
  //      actually tests against) breaks the leg -- the OLD 3-deg window wrongly
  //      merged that one.
  reset();
  survey::onShot(mk(90.0f, 0.0f, 30.0f));
  ok &= (survey::onShot(mk(90.5f, 0.0f, 30.05f)).event == Event::REPEAT);
  ok &= (survey::onShot(mk(92.0f, 0.0f, 30.0f)).event == Event::DISAGREE);
  //   AMBIGUOUS: back-shot shape on bearing + inclination, but distance is off by 5 m
  //   -> classified NEW_LEG (the safe default), but NOT silent: it discloses the distance
  //   mismatch (WARN) so a blundered back-shot cannot hide as a mute new leg.
  reset();
  survey::onShot(mk(90.0f, 5.0f, 10.0f));
  survey::onShot(mk(90.0f, 5.0f, 10.0f));
  { const LegView& v = survey::onShot(mk(270.0f, -5.0f, 15.0f));
    ok &= (v.event == Event::NEW_LEG) && (v.show == true) &&
          (v.verdict != nullptr) && (v.level == Level::WARN); }
  //   NEW direction after a single shot -> silent NEW_LEG (not a disagreement).
  reset();
  survey::onShot(mk(90.0f, 5.0f, 10.0f));
  ok &= (survey::onShot(mk(200.0f, 0.0f, 7.0f)).event == Event::NEW_LEG);

  // (c) closure math on a synthetic fore/back pair with a KNOWN error. Fore
  //     (90, +5, 10) vs back (271.8, -4.9, 10.05): folding the back gives 91.8 deg
  //     / +4.9 deg, so az error 1.8, inc error 0.1, dist error 0.05; the corrected
  //     leg is the average -> az 90.9, inc 4.95, dist 10.025.
  { Closure c = closeLeg(90.0f, 5.0f, 10.0f, 271.8f, -4.9f, 10.05f);
    ok &= nearly(c.az_err_deg,   1.8f,   E);
    ok &= nearly(c.inc_err_deg,  0.1f,   E);
    ok &= nearly(c.dist_err_m,   0.05f,  0.005f);
    ok &= nearly(c.az_corr_deg,  90.9f,  0.1f);
    ok &= nearly(c.inc_corr_deg, 4.95f,  E);
    ok &= nearly(c.dist_corr_m,  10.025f, 0.005f);
    ok &= (bandOf(c.az_err_deg) == Band::POOR);      // 1.8 >= 1.5 -> POOR
  }
  //     A perfect pair closes at zero and grades GOOD.
  { Closure c = closeLeg(90.0f, 5.0f, 10.0f, 270.0f, -5.0f, 10.0f);
    ok &= nearly(c.az_err_deg, 0.0f, E) && nearly(c.inc_err_deg, 0.0f, E) && nearly(c.dist_err_m, 0.0f, E);
    ok &= nearly(c.az_corr_deg, 90.0f, E) && nearly(c.inc_corr_deg, 5.0f, E) && nearly(c.dist_corr_m, 10.0f, E);
    ok &= (bandOf(c.az_err_deg) == Band::GOOD);
  }

  // (d) multi-shot group mean (circular, across 0) + disagreement trip. Three
  //     agreeing shots at 359.5 / 0.5 / 0 deg have a circular mean of 0 (a naive
  //     mean would give ~120); a fourth shot at 120 deg breaks the established
  //     leg. (Half-degree spacing: 1 deg apart at 5 m is an 8.7 cm endpoint gap,
  //     inside the 10 cm floor -- the old 359/1 pair, 17 cm apart, is now
  //     correctly a different point.)
  reset();
  survey::onShot(mk(359.5f, 0.0f, 5.0f));
  survey::onShot(mk(0.5f,   0.0f, 5.0f));
  { const LegView& v = survey::onShot(mk(0.0f, 0.0f, 5.0f));
    ok &= (v.event == Event::REPEAT) && (v.count == 3);
    ok &= nearly(circDiffDeg(v.disp_az_deg, 0.0f), 0.0f, 0.2f);   // mean ~ 0 (or 360)
  }
  { const LegView& v = survey::onShot(mk(120.0f, 0.0f, 5.0f));
    ok &= (v.event == Event::DISAGREE) && (v.level == Level::WARN); }

  reset();   // leave no live leg behind
  return ok;
}

}  // namespace survey
