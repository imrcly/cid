#include "calhealth.h"

#include <assert.h>
#include <math.h>
#include <string.h>

#include "cal.h"  // cal::current() -> residual baseline + |B| reference

namespace calhealth {
namespace {

constexpr float RAD2DEG = 57.29577951308232f;
constexpr int   kWin    = 16;  // shots kept; judgments need >= kMinN
constexpr int   kMinN   = 8;

// ---------------------------------------------------------------------------
// Thresholds. Each = max(absolute floor, scale * cal residual baseline).
// The baseline r (deg) is the COMPLETE fit's RMS residual: a calibration that
// closed to r cannot legitimately produce orientation-dependent wobble much
// beyond it, so 4r is "clearly worse than the cal can explain". Floors keep
// the monitor sane when r is tiny (excellent cal) or no cal is stored.
//
//   quantity            floor(WARN)  floor(FAULT)  residual scaling (WARN)
//   |G| spread          10 mg        25 mg         sin(4r) g
//   |B| spread          1.0 uT       2.5 uT        Bref * sin(4r)
//   dip spread          1.5 deg      3.0 deg       4r
//   mean |Ba-Bb|        2.0 uT       4.0 uT        (gradiometer -- absolute;
//                                                   matches shot.cpp's steel
//                                                   threshold of 2 uT)
// FAULT = 2.5x the WARN threshold for the spread-based checks.
// ---------------------------------------------------------------------------
constexpr float kFloorG_warn   = 0.010f, kFloorG_fault   = 0.025f;
constexpr float kFloorB_warn   = 1.0f,   kFloorB_fault   = 2.5f;
constexpr float kFloorDip_warn = 1.5f,   kFloorDip_fault = 3.0f;
constexpr float kDb_warn       = 2.0f,   kDb_fault       = 4.0f;
constexpr float kResidualScale = 4.0f;
constexpr float kFaultOverWarn = 2.5f;

// user-facing sentences (static storage; err ring / UI keep the pointers)
const char* const MSG_OK      = "Sensors consistent - calibration looks healthy.";
const char* const MSG_YOUNG   = "Calibration health: collecting data.";
const char* const MSG_METAL   = "Metal nearby - the two compasses disagree; readings here may be unreliable.";
const char* const MSG_TILT    = "Tilt sensor may need recalibration - gravity readings vary between orientations.";
const char* const MSG_ALIGN   = "Compass and tilt sensors disagree - check calibration (a knock can cause this).";
const char* const MSG_MAGCAL  = "Compass calibration may have drifted - field strength varies between orientations.";

struct Ring {
  float bA[kWin], bB[kWin], dB[kWin], g[kWin], dip[kWin];
  uint8_t n = 0, at = 0;
  void clear() { n = 0; at = 0; }
  void push(float a, float b, float d, float gg, float dp) {
    bA[at] = a; bB[at] = b; dB[at] = d; g[at] = gg; dip[at] = dp;
    at = (uint8_t)((at + 1) % kWin);
    if (n < kWin) n++;
  }
};

Ring g_ring;

// sample mean / SD over the ring (n <= 16: two-pass is exact enough and tiny)
float meanOf(const float* x, int n) {
  float s = 0.0f;
  for (int i = 0; i < n; i++) s += x[i];
  return s / (float)n;
}
float sdOf(const float* x, int n) {
  if (n < 2) return 0.0f;
  float m = meanOf(x, n), s2 = 0.0f;
  for (int i = 0; i < n; i++) { float d = x[i] - m; s2 += d * d; }
  return sqrtf(s2 / (float)(n - 1));
}

}  // namespace

void reset() { g_ring.clear(); }

void feed(const heading::Vec3& magA_uT, const heading::Vec3& magB_uT,
          const heading::Vec3& accel_g) {
  float bA = heading::norm3(magA_uT);   // (norm3 shared with the shot pipeline)
  float bB = heading::norm3(magB_uT);
  float gg = heading::norm3(accel_g);
  heading::Vec3 d{magA_uT.x - magB_uT.x, magA_uT.y - magB_uT.y,
                  magA_uT.z - magB_uT.z};
  float dB = heading::norm3(d);
  // dip from the primary compass: sin(dip) = g_hat . m_hat (bore frame, NED --
  // gravity points down, the field's downward component is sin(dip); DT0058
  // frame conventions).
  float dip = 0.0f;
  if (bA > 1e-3f && gg > 1e-3f) {
    float s = (magA_uT.x * accel_g.x + magA_uT.y * accel_g.y +
               magA_uT.z * accel_g.z) / (bA * gg);
    if (s > 1.0f) s = 1.0f;
    if (s < -1.0f) s = -1.0f;
    dip = asinf(s) * RAD2DEG;
  }
  g_ring.push(bA, bB, dB, gg, dip);
}

Status status() {
  if (g_ring.n < kMinN) return Status{Level::OK, MSG_YOUNG};
  int n = g_ring.n;

  // baselines from the applied calibration (identity-safe defaults otherwise)
  const cal::CalData& c = cal::current();
  float r = (c.flags & cal::kFlagComplete) ? c.residual_rms_deg : 0.0f;
  if (r < 0.05f) r = 0.05f;               // never trust a 0.00 baseline
  float bref = (c.bref_uT > 5.0f) ? c.bref_uT : 50.0f;
  float rSin = sinf(kResidualScale * r * (1.0f / RAD2DEG));

  float gWarn   = (kFloorG_warn > rSin) ? kFloorG_warn : rSin;
  float gFault  = (kFloorG_fault > kFaultOverWarn * gWarn) ? kFloorG_fault
                                                           : kFaultOverWarn * gWarn;
  float bWarn   = (kFloorB_warn > bref * rSin) ? kFloorB_warn : bref * rSin;
  float bFault  = (kFloorB_fault > kFaultOverWarn * bWarn) ? kFloorB_fault
                                                           : kFaultOverWarn * bWarn;
  float dWarn   = (kFloorDip_warn > kResidualScale * r) ? kFloorDip_warn
                                                        : kResidualScale * r;
  float dFault  = (kFloorDip_fault > kFaultOverWarn * dWarn) ? kFloorDip_fault
                                                             : kFaultOverWarn * dWarn;

  float sdG   = sdOf(g_ring.g, n);
  float sdBA  = sdOf(g_ring.bA, n);
  float sdDip = sdOf(g_ring.dip, n);
  float mDb   = meanOf(g_ring.dB, n);
  float sdDb  = sdOf(g_ring.dB, n);

  // Precedence (see decision table in calhealth.h):
  // 1) environment first -- a field gradient between the two compasses means
  //    the SITE is magnetic; nothing below can be blamed on the cal.
  if (mDb > kDb_fault || sdDb > kDb_fault) return Status{Level::FAULT, MSG_METAL};
  if (mDb > kDb_warn || sdDb > kDb_warn)   return Status{Level::WARN, MSG_METAL};

  // 2) gravity magnitude wobble -- purely the accelerometer's problem.
  if (sdG > gFault) return Status{Level::FAULT, MSG_TILT};

  // 3) dip wobble while |B| and |G| are individually steady -- the sensors are
  //    each self-consistent but ROTATED against each other: mag<->accel
  //    alignment (typically a mechanical knock).
  if (sdDip > dWarn && sdBA <= bWarn && sdG <= gWarn)
    return Status{(sdDip > dFault) ? Level::FAULT : Level::WARN, MSG_ALIGN};

  // 4) |B| wobble with the two compasses still agreeing -- both report the
  //    same wrong field, so the shared magnetic correction has drifted.
  if (sdBA > bWarn)
    return Status{(sdBA > bFault) ? Level::FAULT : Level::WARN, MSG_MAGCAL};

  // 5) leftover mild signals
  if (sdG > gWarn)   return Status{Level::WARN, MSG_TILT};
  if (sdDip > dWarn) return Status{Level::WARN, MSG_ALIGN};

  return Status{Level::OK, MSG_OK};
}

// ===========================================================================
// Self-check: each synthetic drift scenario must raise its own flag.
// ===========================================================================
namespace {

// Feed n shots of a synthetic "site": |B| = 48 uT, dip 65 deg, per-shot
// perturbations supplied by the caller. Orientation is irrelevant -- the
// monitor only sees magnitudes and the g/m angle -- so vectors are built
// directly in the bore frame at varying attitudes for realism.
struct Perturb {
  float dbA_uT;   // added to |B| seen by compass A (and B unless split)
  float dbB_uT;   // added to |B| seen by compass B only
  float dg_g;     // added to |G|
  float ddip_deg; // added to the g/m angle
};

void feedScenario(const Perturb* per, int n) {
  for (int i = 0; i < n; i++) {
    float dip = (65.0f + per[i].ddip_deg) * (1.0f / RAD2DEG);
    float bA = 48.0f + per[i].dbA_uT;
    float bB = 48.0f + per[i].dbA_uT + per[i].dbB_uT;
    float gg = 1.0f + per[i].dg_g;
    // g straight down, field in the x-z plane at the dip angle: dot(g_hat,
    // m_hat) = sin(dip) exactly as feed() reconstructs it.
    heading::Vec3 g{0.0f, 0.0f, gg};
    heading::Vec3 mA{bA * cosf(dip), 0.0f, bA * sinf(dip)};
    heading::Vec3 mB{bB * cosf(dip), 0.0f, bB * sinf(dip)};
    feed(mA, mB, g);
  }
}

bool expectStatus(Level lv, const char* msg) {
  Status s = status();
  return s.level == lv && s.sentence == msg;  // pointer compare: static msgs
}

}  // namespace

bool calhealth_selfcheck() {
  bool ok = true;
  const int N = 12;
  Perturb per[N];

  // --- healthy: noise-floor wobble only -> OK
  reset();
  for (int i = 0; i < N; i++)
    per[i] = Perturb{0.1f * ((i % 3) - 1), 0.05f * (i % 2),
                     0.002f * ((i % 2) ? 1 : -1), 0.1f * ((i % 2) ? 1 : -1)};
  feedScenario(per, N);
  ok &= expectStatus(Level::OK, MSG_OK);

  // --- young window -> OK ("collecting data"), never a false alarm
  reset();
  feedScenario(per, kMinN - 1);
  ok &= expectStatus(Level::OK, MSG_YOUNG);

  // --- |G| drifting between orientations -> tilt recalibration
  reset();
  for (int i = 0; i < N; i++)
    per[i] = Perturb{0.0f, 0.0f, 0.035f * ((i % 2) ? 1 : -1), 0.0f};
  feedScenario(per, N);
  ok &= expectStatus(Level::FAULT, MSG_TILT);

  // --- |B| wobble, mags AGREEING -> compass cal drift (not metal)
  reset();
  for (int i = 0; i < N; i++)
    per[i] = Perturb{3.0f * ((i % 2) ? 1 : -1), 0.0f, 0.0f, 0.0f};
  feedScenario(per, N);
  ok &= expectStatus(Level::FAULT, MSG_MAGCAL);

  // --- mags DISAGREEING (gradient across the 28 mm pair) -> metal nearby,
  //     even though A's own |B| also wobbles: environment wins precedence.
  reset();
  for (int i = 0; i < N; i++)
    per[i] = Perturb{3.0f * ((i % 2) ? 1 : -1), 5.0f, 0.0f, 0.0f};
  feedScenario(per, N);
  ok &= expectStatus(Level::FAULT, MSG_METAL);

  // --- dip wobble with |B| and |G| steady -> mag<->accel alignment knock
  reset();
  for (int i = 0; i < N; i++)
    per[i] = Perturb{0.0f, 0.0f, 0.0f, 4.0f * ((i % 2) ? 1 : -1)};
  feedScenario(per, N);
  ok &= expectStatus(Level::FAULT, MSG_ALIGN);

  // --- WARN band: milder dip wobble -> WARN, same sentence
  reset();
  for (int i = 0; i < N; i++)
    per[i] = Perturb{0.0f, 0.0f, 0.0f, 1.8f * ((i % 2) ? 1 : -1)};
  feedScenario(per, N);
  ok &= expectStatus(Level::WARN, MSG_ALIGN);

  reset();
  assert(ok);
  return ok;
}

}  // namespace calhealth
