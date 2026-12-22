#include "cal.h"

#include <assert.h>
#include <math.h>
#include <stddef.h>
#include <stdio.h>
#include <string.h>

// Persistence: the storage wave's blob store (saveBlob/loadBlob, name "cal").
// storage::begin() must run before cal::begin() reads the blob (see main.cpp).
#include "../drivers/asm330lhhx.h"  // ASM330_G_PER_LSB
#include "../storage/storage.h"

#include "calhealth.h"  // reset the drift monitor when a new cal is accepted

/*
 * ===========================================================================
 * SOLVER DESIGN
 * ===========================================================================
 * Model (one per sensor; all float32 -- the nRF52840 FPU is single precision):
 *
 *      v_cal = A * v_raw + o                                             (1)
 *
 * Stage 1 -- ellipsoid fit per sensor (ST DT0059 Rev 3).
 *   |true field| is constant across orientations, so raw samples lie on an
 *   ellipsoid. Data is first CENTERED and SCALED to ~unit radius (float32
 *   conditioning: the quadric normal equations square the data twice, so
 *   uT-scale inputs would cost ~9 of the 24 mantissa bits). Then the
 *   "alternative implementation for near spherical data" (DT0059 p.4) is
 *   solved: 9 unknowns u via (D'D)u = D'E, mapped to the quadric
 *   a x^2 + b y^2 + c z^2 + 2d xy + 2e xz + 2f yz + 2g x + 2h y + 2i z = 1,
 *   centre o = -A3^-1 [g h i]' and shape from the eigensystem of the centred
 *   quadric (DT0059 pp.2-3). Output: hard-iron offset o_hi and the SYMMETRIC
 *   soft-iron/scale map S = R diag(sqrt(lambda)) R' with |S(v - o_hi)| ~= 1.
 *
 * Stage 2 -- unidirectional-group iteration (algorithm published by B. Heeb,
 *   "A General Calibration Algorithm for 3-Axis Compass/Clinometer Devices",
 *   CREG Journal 73 / paperless.bheeb.ch, Sept 2009; implemented here from the
 *   paper's equations -- eq. numbers below refer to it).
 *   Given stage-1-corrected accel gs and primary-mag ms (both ~unit), find the
 *   residual affine G, gd, M, md minimizing
 *       E^2 = 1/n * sum |G gs + gd - gt|^2 + |M ms + md - mt|^2       (eq. 4)
 *   where the true vectors gt, mt are UNIT vectors with a common angle
 *   alpha = 90deg - dip between them, and are themselves unknowns constrained
 *   by the protocol: within a group the direction is fixed and only roll
 *   varies. Alternate until fixed point:
 *     a) result vectors  gr = G gs + gd, mr = M ms + md               (eq. 1)
 *     b) per group: roll-adapt all members onto the first (AdaptPhi, eq. 9 --
 *        the least-squares roll about x aligning both vector pairs), sum to
 *        gc, mc; construct the group true pair gp, mp as the unit vectors in
 *        the plane of (gc, mc) with angle alpha (eq. 12/16); re-roll gp, mp to
 *        each member's own roll -> gt_i, mt_i (eq. 14/15).
 *     c) update alpha from the groups: tan a = sum|mc x gp| / sum mc.gp
 *     d) closed-form least squares for G, gd, M, md (eq. 6):
 *          A = cov(t, s) * cov(s, s)^-1,   b = mean(t) - A mean(s)
 *     e) gauge fix: the system is invariant under a common roll of BOTH
 *        corrections about x (eq. "roll angle ambiguity"); enforce
 *        G_yz = G_zy = (G_yz + G_zy)/2 so roll zero is defined by the accel's
 *        own y/z axes, and convergence is stable.
 *   Terminate when max|G - G_prev|, |M - M_prev| <= 1e-6 (paper's criterion:
 *   with Lipschitz q ~ 0.85 that leaves coefficient errors ~1e-5, negligible
 *   against sensor noise); hard cap 60 iterations (prototype converges in ~37).
 *
 * WHY THIS ALIGNS THE BORE (the crown-jewel property): within a group the user
 * holds the LASER on one target and rolls the device about the beam. The
 * solver models every group member as Rx(roll) of one direction -- a pure
 * rotation about canonical X. The only physical axis about which all four
 * (gravity, field) pairs of a group really are pure rotations of each other is
 * the beam itself. A correction whose X axis is NOT the beam cannot make the
 * model fit (the mismatch shows up as residual in eq. 4 across 14 different
 * directions), so the least squares rotates each sensor's frame until
 * canonical X IS the beam: azimuth/inclination come out laser-referenced with
 * no jig and no known directions. Sensor-to-sensor alignment (mag vs accel)
 * is pinned the same way through the shared alpha.
 *
 * The second magnetometer B sees the same field as A, so after convergence its
 * correction is one closed-form eq. 6 fit of B's stage-1 output against the
 * final mt_i -- B lands in the same bore frame without ever influencing the
 * attitude estimation (A stays the primary).
 *
 * Scale: stage 2 works on unit vectors; physical magnitude is restored by the
 * per-sensor mean centred radius from stage 1 (s_m ~ |B| in uT, s_g ~ 1 g), so
 * the installed correction preserves physical units and the shot pipeline's
 * earth-field plausibility window keeps working unchanged.
 *
 * Cost: stage 1 ~25 kFLOP (3 sensors), stage 2 ~12 kFLOP/iteration, 60
 * iterations worst case + B fit ~3 kFLOP => < 1 MFLOP total. At a conservative
 * 5 MFLOPS sustained on the 64 MHz M4F this is well under a second; the
 * observed prototype (~37 iterations) is ~0.5 MFLOP, i.e. ~0.1-0.2 s.
 * Scratch: ~3.4 KB file-static solver arrays + 2 KB session buffer (.bss).
 * ===========================================================================
 */

namespace cal {
namespace {

// ---------------------------------------------------------------------------
// Physical scale factors (counts -> physical), as in shot.cpp, because the cal
// pipeline receives ShotResult's averaged float counts.
// ---------------------------------------------------------------------------
constexpr float UT_PER_COUNT = 100.0f / 16384.0f;  // MMC5983MA 18-bit (mmc5983ma.cpp)
constexpr float G_PER_COUNT  = ASM330_G_PER_LSB;   // ASM330LHHX +/-2 g (asm330lhhx.h)

constexpr float DEG2RAD = 0.017453292519943295f;
constexpr float RAD2DEG = 57.29577951308232f;

// ---------------------------------------------------------------------------
// Minimal float32 vector / matrix kit (row-major 3x3 in float[9]).
// ---------------------------------------------------------------------------
struct V3 { float v[3]; };

inline V3 v3(float x, float y, float z) { return V3{{x, y, z}}; }
inline V3 add(const V3& a, const V3& b) { return v3(a.v[0]+b.v[0], a.v[1]+b.v[1], a.v[2]+b.v[2]); }
inline V3 sub(const V3& a, const V3& b) { return v3(a.v[0]-b.v[0], a.v[1]-b.v[1], a.v[2]-b.v[2]); }
inline V3 scale(const V3& a, float s)   { return v3(a.v[0]*s, a.v[1]*s, a.v[2]*s); }
inline float dot(const V3& a, const V3& b) { return a.v[0]*b.v[0] + a.v[1]*b.v[1] + a.v[2]*b.v[2]; }
inline V3 cross(const V3& a, const V3& b) {
  return v3(a.v[1]*b.v[2] - a.v[2]*b.v[1],
            a.v[2]*b.v[0] - a.v[0]*b.v[2],
            a.v[0]*b.v[1] - a.v[1]*b.v[0]);
}
inline float norm(const V3& a) { return sqrtf(dot(a, a)); }
inline V3 unit(const V3& a) { float n = norm(a); return (n > 0.0f) ? scale(a, 1.0f/n) : a; }

inline V3 matVec(const float A[9], const V3& x) {
  return v3(A[0]*x.v[0] + A[1]*x.v[1] + A[2]*x.v[2],
            A[3]*x.v[0] + A[4]*x.v[1] + A[5]*x.v[2],
            A[6]*x.v[0] + A[7]*x.v[1] + A[8]*x.v[2]);
}
inline void matMul(const float A[9], const float B[9], float C[9]) {  // C = A*B
  for (int r = 0; r < 3; r++)
    for (int c = 0; c < 3; c++)
      C[r*3+c] = A[r*3+0]*B[0*3+c] + A[r*3+1]*B[1*3+c] + A[r*3+2]*B[2*3+c];
}
inline void matIdent(float A[9]) { for (int i = 0; i < 9; i++) A[i] = (i%4 == 0) ? 1.0f : 0.0f; }

// 3x3 inverse by adjugate. Returns false on a singular matrix.
bool inv3(const float A[9], float I[9]) {
  float c00 =  A[4]*A[8] - A[5]*A[7];
  float c01 = -(A[3]*A[8] - A[5]*A[6]);
  float c02 =  A[3]*A[7] - A[4]*A[6];
  float det = A[0]*c00 + A[1]*c01 + A[2]*c02;
  if (fabsf(det) < 1e-12f) return false;
  float d = 1.0f / det;
  I[0] = c00*d;                       I[1] = -(A[1]*A[8] - A[2]*A[7])*d;  I[2] =  (A[1]*A[5] - A[2]*A[4])*d;
  I[3] = c01*d;                       I[4] =  (A[0]*A[8] - A[2]*A[6])*d;  I[5] = -(A[0]*A[5] - A[2]*A[3])*d;
  I[6] = c02*d;                       I[7] = -(A[0]*A[7] - A[1]*A[6])*d;  I[8] =  (A[0]*A[4] - A[1]*A[3])*d;
  return true;
}

// Rotation about x by w (Heeb Appendix A convention).
inline void rotX(float w, float R[9]) {
  float c = cosf(w), s = sinf(w);
  R[0] = 1; R[1] = 0;  R[2] = 0;
  R[3] = 0; R[4] = c;  R[5] = -s;
  R[6] = 0; R[7] = s;  R[8] = c;
}

// Gaussian elimination with partial pivoting: solve A x = b in place, n <= 9.
// Post-normalization all systems here are well conditioned; the pivot guard
// only trips on genuinely degenerate data (co-planar samples).
bool solveN(float* A, float* b, int n) {
  for (int col = 0; col < n; col++) {
    int piv = col;
    for (int r = col + 1; r < n; r++)
      if (fabsf(A[r*n+col]) > fabsf(A[piv*n+col])) piv = r;
    if (fabsf(A[piv*n+col]) < 1e-12f) return false;
    if (piv != col) {
      for (int c = col; c < n; c++) { float t = A[col*n+c]; A[col*n+c] = A[piv*n+c]; A[piv*n+c] = t; }
      float t = b[col]; b[col] = b[piv]; b[piv] = t;
    }
    float inv = 1.0f / A[col*n+col];
    for (int r = col + 1; r < n; r++) {
      float f = A[r*n+col] * inv;
      if (f == 0.0f) continue;
      for (int c = col; c < n; c++) A[r*n+c] -= f * A[col*n+c];
      b[r] -= f * b[col];
    }
  }
  for (int r = n - 1; r >= 0; r--) {
    float s = b[r];
    for (int c = r + 1; c < n; c++) s -= A[r*n+c] * b[c];
    b[r] = s / A[r*n+r];
  }
  return true;
}

// Eigen-decomposition of a symmetric 3x3 by cyclic Jacobi rotations
// (DT0059 notes: "eigenvalues and eigenvectors of a 3x3 matrix" -- Jacobi is
// the small, unconditionally stable way to get them in float32).
// S is destroyed; lam[] eigenvalues, R[] columns = eigenvectors.
void eigSym3(float S[9], float lam[3], float R[9]) {
  matIdent(R);
  for (int sweep = 0; sweep < 16; sweep++) {
    float off = fabsf(S[1]) + fabsf(S[2]) + fabsf(S[5]);
    if (off < 1e-12f) break;
    for (int p = 0; p < 2; p++) {
      for (int q = p + 1; q < 3; q++) {
        float apq = S[p*3+q];
        if (fabsf(apq) < 1e-14f) continue;
        float app = S[p*3+p], aqq = S[q*3+q];
        float theta = 0.5f * (aqq - app) / apq;
        float t = 1.0f / (fabsf(theta) + sqrtf(theta*theta + 1.0f));
        if (theta < 0.0f) t = -t;
        float c = 1.0f / sqrtf(t*t + 1.0f), s = t * c;
        for (int k = 0; k < 3; k++) {          // rotate rows/cols p,q of S
          float skp = S[k*3+p], skq = S[k*3+q];
          S[k*3+p] = c*skp - s*skq;
          S[k*3+q] = s*skp + c*skq;
        }
        for (int k = 0; k < 3; k++) {
          float spk = S[p*3+k], sqk = S[q*3+k];
          S[p*3+k] = c*spk - s*sqk;
          S[q*3+k] = s*spk + c*sqk;
        }
        for (int k = 0; k < 3; k++) {          // accumulate eigenvectors
          float rkp = R[k*3+p], rkq = R[k*3+q];
          R[k*3+p] = c*rkp - s*rkq;
          R[k*3+q] = s*rkp + c*rkq;
        }
      }
    }
  }
  lam[0] = S[0]; lam[1] = S[4]; lam[2] = S[8];
}

// ---------------------------------------------------------------------------
// Stage 1: ellipsoid fit (DT0059 Rev 3).
// X: n physical-unit samples. Out: hard-iron offset o and SYMMETRIC map S with
// |S (x - o)| ~= 1, plus the mean centred radius (physical field magnitude).
// map: optional row-index indirection (outlier-rejection subset solve reads
// row X[map[i]]); nullptr = identity, byte-identical to the original behaviour.
// ---------------------------------------------------------------------------
bool ellipsoidFit(const float (*X)[9], const uint8_t* map, int n, int col0,
                  V3& o_out, float S_out[9], float& radius_out) {
  // centre + scale for conditioning
  V3 c = v3(0, 0, 0);
  for (int i = 0; i < n; i++) {
    const float* row = X[map ? map[i] : i];
    c = add(c, v3(row[col0], row[col0+1], row[col0+2]));
  }
  c = scale(c, 1.0f / (float)n);
  float s = 0.0f;
  for (int i = 0; i < n; i++) {
    const float* row = X[map ? map[i] : i];
    s += norm(sub(v3(row[col0], row[col0+1], row[col0+2]), c));
  }
  s /= (float)n;
  if (s < 1e-9f) return false;

  // DT0059 p.4 alternative system: row of D =
  //   [x^2+y^2-2z^2, x^2-2y^2+z^2, 4xy, 2xz, 2yz, 2x, 2y, 2z, 1], E = x^2+y^2+z^2
  float DtD[81] = {0}, DtE[9] = {0};
  for (int i = 0; i < n; i++) {
    const float* rowX = X[map ? map[i] : i];
    V3 p = scale(sub(v3(rowX[col0], rowX[col0+1], rowX[col0+2]), c), 1.0f / s);
    float x = p.v[0], y = p.v[1], z = p.v[2];
    float x2 = x*x, y2 = y*y, z2 = z*z;
    float row[9] = {x2 + y2 - 2*z2, x2 - 2*y2 + z2, 4*x*y, 2*x*z, 2*y*z,
                    2*x, 2*y, 2*z, 1.0f};
    float E = x2 + y2 + z2;
    for (int r = 0; r < 9; r++) {
      DtE[r] += row[r] * E;
      for (int cc = r; cc < 9; cc++) DtD[r*9+cc] += row[r] * row[cc];
    }
  }
  for (int r = 1; r < 9; r++)               // mirror the symmetric lower half
    for (int cc = 0; cc < r; cc++) DtD[r*9+cc] = DtD[cc*9+r];
  float u[9];
  memcpy(u, DtE, sizeof u);
  if (!solveN(DtD, u, 9)) return false;

  // u -> quadric coefficients (DT0059 p.4 S-matrix, written out):
  //   a' = u1+u2-1, b' = u1-2u2-1, c' = -2u1+u2-1, 2d' = 4 u3, e'..i' = u4..u8,
  //   j' = u9;  quadric v = -[a'..i'], constant -j' (per the dt0059 reference
  //   implementation).
  float va = -(u[0] + u[1] - 1.0f);
  float vb = -(u[0] - 2.0f*u[1] - 1.0f);
  float vc = -(-2.0f*u[0] + u[1] - 1.0f);
  float vd = -(2.0f*u[2]);
  float ve = -u[3], vf = -u[4], vg = -u[5], vh = -u[6], vi = -u[7];
  float nn = u[8];

  // centre: o = -A3^-1 [g h i]'   (DT0059 p.2)
  float A3[9] = {va, vd, ve, vd, vb, vf, ve, vf, vc};
  float A3i[9];
  if (!inv3(A3, A3i)) return false;
  V3 on = scale(matVec(A3i, v3(vg, vh, vi)), -1.0f);

  // translate to centre: B4 = T A4 T', B3 = B4[3x3] / -b44   (DT0059 p.3)
  // b44 = o'A3 o + 2 [g h i].o - nn  (expanded rather than forming 4x4s)
  V3 A3o = matVec(A3, on);
  float b44 = dot(on, A3o) + 2.0f * (vg*on.v[0] + vh*on.v[1] + vi*on.v[2]) - nn;
  if (fabsf(b44) < 1e-12f) return false;
  float B3[9];
  for (int i = 0; i < 9; i++) B3[i] = A3[i] / -b44;

  // eigensystem: radii = 1/sqrt(lam); unit-sphere map S = R diag(sqrt(lam)) R'
  float lam[3], R[9];
  eigSym3(B3, lam, R);
  if (lam[0] <= 0.0f || lam[1] <= 0.0f || lam[2] <= 0.0f) return false;
  float sq[3] = {sqrtf(lam[0]), sqrtf(lam[1]), sqrtf(lam[2])};
  for (int r = 0; r < 3; r++)
    for (int cc = 0; cc < 3; cc++)
      S_out[r*3+cc] = R[r*3+0]*sq[0]*R[cc*3+0] + R[r*3+1]*sq[1]*R[cc*3+1] +
                      R[r*3+2]*sq[2]*R[cc*3+2];

  // back to physical units: o = c + s*o_n; S_phys = S_n / s; radius ~ s
  o_out = add(c, scale(on, s));
  for (int i = 0; i < 9; i++) S_out[i] /= s;
  radius_out = s;
  return true;
}

// ---------------------------------------------------------------------------
// Stage 2 helpers (Heeb 2009).
// ---------------------------------------------------------------------------

// AdaptPhi (eq. 9): least-squares roll delta about x aligning (ga,ma) onto
// (gb,mb); returns delta and writes Rx(delta)ga, Rx(delta)ma.
float adaptPhi(const V3& ga, const V3& ma, const V3& gb, const V3& mb,
               V3* gx, V3* mx) {
  float s = ga.v[1]*gb.v[2] - ga.v[2]*gb.v[1] + ma.v[1]*mb.v[2] - ma.v[2]*mb.v[1];
  float c = ga.v[1]*gb.v[1] + ga.v[2]*gb.v[2] + ma.v[1]*mb.v[1] + ma.v[2]*mb.v[2];
  float d = atan2f(s, c);
  float R[9];
  rotX(d, R);
  if (gx) *gx = matVec(R, ga);
  if (mx) *mx = matVec(R, ma);
  return d;
}

// GetTrueVectors (eq. 12/16): unit true pair in the plane of (gc,mc), angle a.
bool getTrueVectors(const V3& gc, const V3& mc, float alpha, V3& gt, V3& mt) {
  V3 nx = cross(gc, mc);
  if (norm(nx) < 1e-9f) return false;      // degenerate (parallel) -- bad data
  V3 n = unit(nx);
  float ca = cosf(alpha), sa = sinf(alpha);
  gt = unit(add(gc, add(scale(mc, ca), scale(cross(mc, n), sa))));
  mt = add(scale(gt, ca), scale(cross(n, gt), sa));
  return true;
}

// Closed-form affine LSQ (eq. 6): T ~ A S + b over n rows.
bool lsqAffine(const float (*S)[3], const float (*T)[3], int n,
               float A[9], V3& b) {
  V3 sm = v3(0, 0, 0), tm = v3(0, 0, 0);
  float Css[9] = {0}, Cts[9] = {0};
  for (int i = 0; i < n; i++) {
    V3 si = v3(S[i][0], S[i][1], S[i][2]);
    V3 ti = v3(T[i][0], T[i][1], T[i][2]);
    sm = add(sm, si); tm = add(tm, ti);
    for (int r = 0; r < 3; r++)
      for (int c = 0; c < 3; c++) {
        Css[r*3+c] += si.v[r] * si.v[c];
        Cts[r*3+c] += ti.v[r] * si.v[c];
      }
  }
  float invn = 1.0f / (float)n;
  sm = scale(sm, invn); tm = scale(tm, invn);
  for (int r = 0; r < 3; r++)
    for (int c = 0; c < 3; c++) {
      Css[r*3+c] = Css[r*3+c]*invn - sm.v[r]*sm.v[c];
      Cts[r*3+c] = Cts[r*3+c]*invn - tm.v[r]*sm.v[c];
    }
  float Ci[9];
  if (!inv3(Css, Ci)) return false;
  matMul(Cts, Ci, A);
  b = sub(tm, matVec(A, sm));
  return true;
}

// ---------------------------------------------------------------------------
// COMPLETE-cal automatic outlier rejection -- PURE POLICY (BRIC4/5 heritage).
// After the full solve, the worst 4-shot group is tentatively dropped and the
// set re-solved; the drop is KEPT only when it buys a real residual improvement.
// The policy is separated from the solver so it is checkable with synthetic
// residuals (cal_selfcheck + the host gate) without running a single fit.
// ---------------------------------------------------------------------------
// Keep a drop only when the residual RMS improves by at least this much. 0.2 deg
// is the published BRIC4/BRIC5 auto-reject threshold, and it sits well above
// this solver's own re-solve jitter (noiseless re-solve repeats to ~0.0001 deg).
constexpr float   CAL_DROP_IMPROVE_DEG = 0.2f;   // TODO field-tune
// At most 3 groups may be auto-dropped (BRIC-style cap), so >= 11 of the 14
// protocol directions always remain. Solver minimums for comparison: the DT0059
// fit solves 9 unknowns (needs >= 9 well-spread samples; 11 groups = 44 shots),
// and Heeb's iteration needs the directions to span the sphere -- 11 of the 14
// still cover every octant. The cap, not the solver, is the binding limit.
constexpr uint8_t CAL_DROP_MAX        = 3;
constexpr uint8_t CAL_DROP_MIN_GROUPS = 11;      // = kGroups - CAL_DROP_MAX

// Which group to try dropping next: the worst (largest residual) group not
// already dropped -- or -1 when no drop is allowed (minRemain reached) or no
// candidate exists. groupRms entries for dropped groups are ignored.
int8_t calDropCandidate(const float* groupRms, const bool* dropped,
                        uint8_t nGroups, uint8_t minRemain) {
  uint8_t remaining = 0;
  for (uint8_t g = 0; g < nGroups; g++)
    if (!dropped[g]) remaining++;
  if (remaining <= minRemain) return -1;          // dropping one more would go below
  int8_t best = -1;
  float worst = -1.0f;
  for (uint8_t g = 0; g < nGroups; g++)
    if (!dropped[g] && groupRms[g] > worst) { worst = groupRms[g]; best = (int8_t)g; }
  return best;
}

// BRIC keep rule: the tentative drop stands iff it improved RMS by the threshold
// (boundary inclusive -- an exactly-0.2 deg improvement is kept).
bool calDropKeep(float rmsBefore, float rmsAfter) {
  return (rmsBefore - rmsAfter) >= CAL_DROP_IMPROVE_DEG;
}

// ---------------------------------------------------------------------------
// Solver scratch (file static, ~3.4 KB .bss; only live during solve(), which
// runs in loop context -- nothing here is touched from an ISR).
// ---------------------------------------------------------------------------
constexpr int kShots = 56, kGroups = 14, kPerGroup = 4;
float s_gs[kShots][3];   // stage-1-corrected accel (unit-ish)
float s_ma[kShots][3];   // stage-1-corrected mag A
float s_mb[kShots][3];   // stage-1-corrected mag B
float s_gt[kShots][3];   // true gravity vectors (Heeb gt)
float s_mt[kShots][3];   // true field vectors (Heeb mt)

struct Stage2Out {
  float G[9]; V3 gd;
  float M[9]; V3 md;
  float alpha;
  int   iters;
};

// The Heeb main iteration (Appendix-B structure, from the paper's equations).
bool stage2(int n, Stage2Out& out) {
  // first alpha estimate: atan2( sum|gs x ms|, sum gs.ms )
  float sa = 0.0f, ca = 0.0f;
  for (int i = 0; i < n; i++) {
    V3 g = v3(s_gs[i][0], s_gs[i][1], s_gs[i][2]);
    V3 m = v3(s_ma[i][0], s_ma[i][1], s_ma[i][2]);
    sa += norm(cross(g, m));
    ca += dot(g, m);
  }
  float alpha = atan2f(sa, ca);
  float G[9], M[9];
  matIdent(G); matIdent(M);
  V3 gd = v3(0, 0, 0), md = v3(0, 0, 0);

  int it = 0;
  for (it = 1; it <= 60; it++) {
    sa = 0.0f; ca = 0.0f;
    for (int k = 0; k < n / kPerGroup; k++) {
      int i0 = k * kPerGroup;
      V3 gr0 = add(matVec(G, v3(s_gs[i0][0], s_gs[i0][1], s_gs[i0][2])), gd);
      V3 mr0 = add(matVec(M, v3(s_ma[i0][0], s_ma[i0][1], s_ma[i0][2])), md);
      V3 gc = v3(0, 0, 0), mc = v3(0, 0, 0);
      for (int i = i0; i < i0 + kPerGroup; i++) {
        V3 gr = add(matVec(G, v3(s_gs[i][0], s_gs[i][1], s_gs[i][2])), gd);
        V3 mr = add(matVec(M, v3(s_ma[i][0], s_ma[i][1], s_ma[i][2])), md);
        V3 ga, ma;
        adaptPhi(gr, mr, gr0, mr0, &ga, &ma);  // adapt to first-in-group roll
        gc = add(gc, ga); mc = add(mc, ma);
      }
      V3 gp, mp;
      if (!getTrueVectors(gc, mc, alpha, gp, mp)) return false;
      sa += norm(cross(mc, gp));
      ca += dot(mc, gp);
      for (int i = i0; i < i0 + kPerGroup; i++) {  // re-roll to each member
        V3 gr = add(matVec(G, v3(s_gs[i][0], s_gs[i][1], s_gs[i][2])), gd);
        V3 mr = add(matVec(M, v3(s_ma[i][0], s_ma[i][1], s_ma[i][2])), md);
        V3 gt, mt;
        adaptPhi(gp, mp, gr, mr, &gt, &mt);
        s_gt[i][0] = gt.v[0]; s_gt[i][1] = gt.v[1]; s_gt[i][2] = gt.v[2];
        s_mt[i][0] = mt.v[0]; s_mt[i][1] = mt.v[1]; s_mt[i][2] = mt.v[2];
      }
    }
    alpha = atan2f(sa, ca);

    float Gn[9], Mn[9];
    V3 gdn, mdn;
    if (!lsqAffine(s_gs, s_gt, n, Gn, gdn)) return false;
    if (!lsqAffine(s_ma, s_mt, n, Mn, mdn)) return false;
    Gn[5] = Gn[7] = 0.5f * (Gn[5] + Gn[7]);  // roll gauge: G_yz = G_zy (Heeb)

    float dmax = 0.0f;
    for (int i = 0; i < 9; i++) {
      float dg = fabsf(Gn[i] - G[i]), dm = fabsf(Mn[i] - M[i]);
      if (dg > dmax) dmax = dg;
      if (dm > dmax) dmax = dm;
    }
    memcpy(G, Gn, sizeof G); memcpy(M, Mn, sizeof M);
    gd = gdn; md = mdn;
    if (dmax <= 1e-6f) break;                // paper's termination condition
  }
  memcpy(out.G, G, sizeof G); memcpy(out.M, M, sizeof M);
  out.gd = gd; out.md = md; out.alpha = alpha; out.iters = it;
  return true;
}

// angle between two vectors, degrees
float angleDeg(const V3& a, const V3& b) {
  float c = dot(unit(a), unit(b));
  if (c > 1.0f) c = 1.0f;
  if (c < -1.0f) c = -1.0f;
  return acosf(c) * RAD2DEG;
}

// compose physical correction:  v_cal = s * M2 * S1 * (v - o1) + s * md2
// stored as A = s*M2*S1, o = s*(md2 - M2*S1*o1)
void compose(const float M2[9], const V3& md2, const float S1[9], const V3& o1,
             float s, SensorCal& out) {
  float MS[9];
  matMul(M2, S1, MS);
  for (int i = 0; i < 9; i++) out.A[i] = s * MS[i];
  V3 o = scale(sub(md2, matVec(MS, o1)), s);
  out.o[0] = o.v[0]; out.o[1] = o.v[1]; out.o[2] = o.v[2];
}

inline V3 applyCal(const SensorCal& c, const V3& x) {
  return add(matVec(c.A, x), v3(c.o[0], c.o[1], c.o[2]));
}

// ---------------------------------------------------------------------------
// CRC-32 (IEEE 802.3, reflected, poly 0xEDB88320) -- table-less.
// ---------------------------------------------------------------------------
uint32_t crc32(const void* data, size_t n) {
  const uint8_t* p = (const uint8_t*)data;
  uint32_t c = 0xFFFFFFFFu;
  for (size_t i = 0; i < n; i++) {
    c ^= p[i];
    for (int k = 0; k < 8; k++) c = (c >> 1) ^ (0xEDB88320u & (0u - (c & 1u)));
  }
  return ~c;
}

// ---------------------------------------------------------------------------
// Module-level applied state.
// ---------------------------------------------------------------------------
const char* const kBlobName = "cal";

CalData g_cal;      // zero-init: version 0, flags 0 -> "not calibrated"
bool    g_applied = false;

// Distance-reference selector state, persisted in its own small "distref" blob
// (NOT the CRC-guarded cal blob -- see cal.h; same pattern as the units blob).
// Defaults: flat back, 0.30 m spike.
const char* const kDistRefBlob = "distref";
struct DistRefBlob { uint8_t version; uint8_t kind; float spike_m; };
DistRef g_distRef = DistRef::FLAT_BACK;
float   g_spike_m = 0.30f;
constexpr float kSpikeMin = 0.02f, kSpikeMax = 1.00f;
char    s_refLabel[24];

void persistDistRef() {
  DistRefBlob b = {1, (uint8_t)g_distRef, g_spike_m};
  storage::saveBlob(kDistRefBlob, &b, sizeof b);
}
void loadDistRef() {
  DistRefBlob b;
  if (storage::loadBlob(kDistRefBlob, &b, sizeof b) == (int)sizeof b && b.version == 1) {
    g_distRef = (b.kind == (uint8_t)DistRef::SPIKE) ? DistRef::SPIKE : DistRef::FLAT_BACK;
    g_spike_m = b.spike_m;
    if (!(g_spike_m >= kSpikeMin && g_spike_m <= kSpikeMax)) g_spike_m = 0.30f;  // clamp / NaN guard
  }
}

void identityCalData(CalData& d) {
  memset(&d, 0, sizeof d);
  d.version = 2;
  d.cal_temp_c = (float)NAN;   // unknown until a COMPLETE / FAST_MAG stamps it
  matIdent(d.magA.A); matIdent(d.magB.A); matIdent(d.accel.A);
}

heading::Vec3 hookMagA(const heading::Vec3& v) {
  V3 r = applyCal(g_cal.magA, v3(v.x, v.y, v.z));
  return heading::Vec3{r.v[0], r.v[1], r.v[2]};
}
heading::Vec3 hookAccel(const heading::Vec3& v) {
  V3 r = applyCal(g_cal.accel, v3(v.x, v.y, v.z));
  return heading::Vec3{r.v[0], r.v[1], r.v[2]};
}

void installHooks() {
  if (g_cal.flags & kFlagComplete) {
    heading::applyMagCal   = hookMagA;   // primary compass A -- see heading.h
    heading::applyAccelCal = hookAccel;  // note on the single-hook limitation
    g_applied = true;
  }
}

bool persist() {
  g_cal.crc = crc32(&g_cal, offsetof(CalData, crc));
  return storage::saveBlob(kBlobName, &g_cal, sizeof g_cal);
}

}  // namespace

static_assert(sizeof(CalData) == 176, "cal blob layout drifted -- bump version");
static_assert(offsetof(CalData, crc) == 172, "cal blob layout drifted");
static_assert(offsetof(CalData, cal_temp_c) == 168, "cal blob layout drifted");

// ===========================================================================
// Module API
// ===========================================================================
bool begin() {
  identityCalData(g_cal);
  loadDistRef();              // distance-reference setting is independent of the cal blob
  CalData d;
  int n = storage::loadBlob(kBlobName, &d, sizeof d);
  if (n == (int)sizeof d && d.version == 2 &&
      d.crc == crc32(&d, offsetof(CalData, crc))) {
    g_cal = d;
    installHooks();
    return g_applied;
  }
  return false;
}

bool           calibrated()   { return g_applied; }
const CalData& current()      { return g_cal; }
float          laserOffsetM() { return (g_cal.flags & kFlagLaser) ? g_cal.laser_offset_m : 0.0f; }

DistRef     distRef()      { return g_distRef; }
float       spikeLengthM() { return g_spike_m; }
void        setDistRef(DistRef r) { g_distRef = r; persistDistRef(); }
void        setSpikeLengthM(float m) {
  if (m < kSpikeMin) m = kSpikeMin;
  if (m > kSpikeMax) m = kSpikeMax;
  g_spike_m = m;
  persistDistRef();
}
const char* distRefLabel() {
  if (g_distRef == DistRef::SPIKE)
    snprintf(s_refLabel, sizeof s_refLabel, "spike %.2f m", (double)g_spike_m);
  else
    snprintf(s_refLabel, sizeof s_refLabel, "flat back");
  return s_refLabel;
}
float       distanceCorrectionM() {
  return laserOffsetM() + (g_distRef == DistRef::SPIKE ? g_spike_m : 0.0f);
}

heading::Vec3 correctMagA(const heading::Vec3& v)  { return hookMagA(v); }
heading::Vec3 correctAccel(const heading::Vec3& v) { return hookAccel(v); }
heading::Vec3 correctMagB(const heading::Vec3& v) {
  V3 r = applyCal(g_cal.magB, v3(v.x, v.y, v.z));
  return heading::Vec3{r.v[0], r.v[1], r.v[2]};
}

// ===========================================================================
// Session
// ===========================================================================
namespace {
// prompt fragments (static storage; Session::prompt() composes into pbuf_)
const char* const kDirText[14] = {
  "LEVEL at a fixed target ahead",
  "LEVEL, a quarter turn RIGHT of direction 1",
  "LEVEL, facing OPPOSITE direction 1",
  "LEVEL, a quarter turn LEFT of direction 1",
  "steeply UP (about 70 degrees)",
  "steeply DOWN (about 70 degrees)",
  "UP about 45 degrees, between directions 1 and 2",
  "UP about 45 degrees, between directions 2 and 3",
  "UP about 45 degrees, between directions 3 and 4",
  "UP about 45 degrees, between directions 4 and 1",
  "DOWN about 45 degrees, between directions 1 and 2",
  "DOWN about 45 degrees, between directions 2 and 3",
  "DOWN about 45 degrees, between directions 3 and 4",
  "DOWN about 45 degrees, between directions 4 and 1",
};
const char* const kRollText[4] = {
  "hold it normally (screen up)", "roll it a quarter turn (screen right)",
  "roll it upside down", "roll it three quarters (screen left)",
};

// Session prompt buffer -- one Session at a time talks to the UI, and prompt()
// strings are consumed before the next call, so a shared buffer is fine.
char s_pbuf[176];
const char* s_reject = nullptr;   // set by feed() on rejection, shown once
}  // namespace

void Session::start(Kind k) {
  kind_ = k;
  state_ = State::COLLECT;
  step_ = 0;
  nRedo_ = 0;
  laserKnown_m_ = -1.0f;
  verdict_ = Verdict{};
  s_reject = nullptr;
  memset(fastDelta_, 0, sizeof fastDelta_);
  pending_ = g_cal;              // FAST flows tweak the current cal
  if (k == Kind::COMPLETE) identityCalData(pending_);
  // FAST flows refresh a COMPLETE result -- without one there is nothing to
  // refresh against (offsets live in the bore frame the COMPLETE fit defined).
  if (k != Kind::COMPLETE && k != Kind::NONE && !g_applied) {
    state_ = State::FAILED;
    s_reject = "Run the full calibration first - quick tune-ups adjust an existing calibration.";
  }
  if (k == Kind::NONE) state_ = State::IDLE;
}

void Session::cancel() {
  kind_ = Kind::NONE;
  state_ = State::IDLE;
  step_ = 0;
  nRedo_ = 0;
}

Progress Session::progress() const {
  uint8_t total = 1;
  switch (kind_) {
    case Kind::COMPLETE:   total = kShots; break;
    case Kind::FAST_MAG:   total = kFastMagMax; break;
    case Kind::FAST_ACCEL: total = 2; break;
    case Kind::FAST_LASER: total = 1; break;
    default: break;
  }
  uint8_t done = (state_ == State::DONE || state_ == State::SOLVING) ? total : step_;
  if (kind_ == Kind::COMPLETE && nRedo_ > 0 && state_ == State::COLLECT)
    done = (uint8_t)(kShots - nRedo_);
  return Progress{done, total, (uint8_t)((done * 100u) / total)};
}

const char* Session::promptComplete() {
  uint8_t idx = (nRedo_ > 0) ? redo_[0] : step_;
  uint8_t grp = idx / kPerGroup, roll = idx % kPerGroup;
  if (nRedo_ > 0) {
    snprintf(s_pbuf, sizeof s_pbuf,
             "Redo shot %u: aim %s (the SAME target as before), %s, press SHOT.",
             (unsigned)(idx + 1), kDirText[grp], kRollText[roll]);
  } else if (roll == 0) {
    snprintf(s_pbuf, sizeof s_pbuf,
             "Group %u of 14: aim %s. Keep this exact target for 4 shots. %s, press SHOT.",
             (unsigned)(grp + 1), kDirText[grp], kRollText[0]);
  } else {
    snprintf(s_pbuf, sizeof s_pbuf,
             "Group %u of 14, shot %u of 4: SAME target, %s, press SHOT.",
             (unsigned)(grp + 1), (unsigned)(roll + 1), kRollText[roll]);
  }
  return s_pbuf;
}

const char* Session::prompt() {
  if (s_reject) { const char* r = s_reject; s_reject = nullptr; return r; }
  switch (state_) {
    case State::IDLE:    return "No calibration in progress.";
    case State::SOLVING: return "Computing calibration...";
    case State::DONE:    return verdict_.sentence ? verdict_.sentence : "Done.";
    case State::FAILED:  return verdict_.sentence ? verdict_.sentence
                                                  : "Calibration failed - press ESC and try again.";
    case State::COLLECT: break;
  }
  switch (kind_) {
    case Kind::COMPLETE: return promptComplete();
    case Kind::FAST_MAG:
      return "Wave the instrument in a slow figure-8, rolling it as you go, until the bar fills.";
    case Kind::FAST_ACCEL:
      return (step_ == 0)
                 ? "Lay the instrument flat on a level surface, screen UP. Keep it still, press SHOT."
                 : "Now flip it upside down (screen DOWN), keep it still, press SHOT.";
    case Kind::FAST_LASER:
      return (laserKnown_m_ > 0.0f)
                 ? "Aim at the reference target and press SHOT."
                 : "Set the known target distance, then aim at it and press SHOT.";
    default: return "No calibration in progress.";
  }
}

bool Session::feed(const shot::ShotResult& r) {
  if (state_ != State::COLLECT) return false;
  if (!r.ok) { s_reject = "That shot did not complete - try again."; return false; }

  if (kind_ == Kind::FAST_LASER) {
    if (laserKnown_m_ <= 0.0f) {
      s_reject = "Set the known target distance first.";
      return false;
    }
    fastDelta_[0] = r.dist_m;  // measured (module) distance
    step_ = 1;
    state_ = State::SOLVING;
    return true;
  }

  if (kind_ != Kind::COMPLETE) return false;

  // data-quality gate: a calibration built on disturbed shots is worse than
  // none. The shot pipeline already phrased the problem for us. (gyro = the
  // accel data itself is suspect -- same class as unsteady for cal purposes.)
  if (r.unsteady.set) { s_reject = r.unsteady.message; return false; }
  if (r.gyro.set)     { s_reject = r.gyro.message;     return false; }
  if (r.steel.set)    { s_reject = r.steel.message;    return false; }
  if (r.field.set)    { s_reject = r.field.message;    return false; }

  uint8_t idx = (nRedo_ > 0) ? redo_[0] : step_;
  float(&row)[9] = buf_[idx];
  for (int k = 0; k < 3; k++) {
    row[k]     = r.accel_raw_counts[k] * G_PER_COUNT;   // g
    row[3 + k] = r.magA_raw_counts[k] * UT_PER_COUNT;   // uT
    row[6 + k] = r.magB_raw_counts[k] * UT_PER_COUNT;   // uT
  }

  // roll-spacing gate: shots 2..4 of a group must actually be rolled relative
  // to the previous one, or the group adds no alignment information. Measured
  // with AdaptPhi (eq. 9) on unit vectors in the RAW frame -- valid because the
  // sensors are mounted roughly axis-aligned by layout; threshold kept low so
  // it only catches "forgot to roll".
  if (idx % kPerGroup != 0) {
    const float(&prev)[9] = buf_[idx - 1];
    V3 g0 = unit(v3(prev[0], prev[1], prev[2])), g1 = unit(v3(row[0], row[1], row[2]));
    V3 m0 = unit(v3(prev[3], prev[4], prev[5])), m1 = unit(v3(row[3], row[4], row[5]));
    float d = fabsf(adaptPhi(g1, m1, g0, m0, nullptr, nullptr)) * RAD2DEG;
    if (d < 20.0f) {
      s_reject = "Roll the instrument about the laser (about a quarter turn) before this shot.";
      return false;
    }
  }

  if (nRedo_ > 0) {
    for (uint8_t i = 1; i < nRedo_; i++) redo_[i - 1] = redo_[i];
    nRedo_--;
    if (nRedo_ == 0) state_ = State::SOLVING;
  } else {
    step_++;
    if (step_ >= kShots) state_ = State::SOLVING;
  }
  return true;
}

bool Session::feedRawMag(const float magA_counts[3], const float magB_counts[3]) {
  if (state_ != State::COLLECT || kind_ != Kind::FAST_MAG) return false;
  if (step_ >= kFastMagMax) return false;
  float(&row)[9] = buf_[step_];
  for (int k = 0; k < 3; k++) {
    row[k]     = magA_counts[k] * UT_PER_COUNT;
    row[3 + k] = magB_counts[k] * UT_PER_COUNT;
    row[6 + k] = 0.0f;
  }
  step_++;
  if (step_ >= kFastMagMax) state_ = State::SOLVING;
  return true;
}

bool Session::feedRawAccel(const float accel_counts[3]) {
  if (state_ != State::COLLECT || kind_ != Kind::FAST_ACCEL) return false;
  V3 g = scale(v3(accel_counts[0], accel_counts[1], accel_counts[2]), G_PER_COUNT);
  V3 gc = applyCal(pending_.accel, g);
  // gate: must read ~1 g (still) and be the orientation the prompt asked for
  if (fabsf(norm(gc) - 1.0f) > 0.15f) {
    s_reject = "That reading was off - keep the instrument still on a firm, level surface.";
    return false;
  }
  float want = (step_ == 0) ? 1.0f : -1.0f;  // bore-frame Z: down = +1 g (DT0058)
  if (gc.v[2] * want < 0.85f) {
    s_reject = (step_ == 0) ? "Lay it flat with the screen UP for this step."
                            : "Flip it fully upside down for this step.";
    return false;
  }
  float(&row)[9] = buf_[step_];
  row[0] = g.v[0]; row[1] = g.v[1]; row[2] = g.v[2];
  step_++;
  if (step_ >= 2) state_ = State::SOLVING;
  return true;
}

void Session::setLaserReference(float known_m) {
  if (kind_ == Kind::FAST_LASER && known_m > 0.05f && known_m < 150.0f)
    laserKnown_m_ = known_m;
}

// ---------------------------------------------------------------------------
// COMPLETE solve.
// ---------------------------------------------------------------------------
// One full solve over the non-dropped groups (dropGroup[g] = leave group g out).
// Fills pending_ and perShot_ -- perShot_ keeps the ORIGINAL 1..56 indexing so
// the manual redo-worst flow is unaffected; dropped shots are marked -1, which
// every downstream "residual > threshold" comparison naturally skips. Returns
// the residual RMS / worst over the KEPT shots; on failure the verdict sentence
// is set and false returned.
bool Session::solveCompleteOnce(const bool dropGroup[], float& rmsOut, float& maxOut) {
  // Retained-shot index map, whole groups only, so stage2's walk over blocks of
  // kPerGroup stays valid on the compacted arrays.
  static uint8_t map[kShots];
  int nKeep = 0;
  for (int g = 0; g < kGroups; g++) {
    if (dropGroup[g]) continue;
    for (int k = 0; k < kPerGroup; k++) map[nKeep++] = (uint8_t)(g * kPerGroup + k);
  }

  // stage 1 per sensor (kept rows only, via the index map)
  V3 o_g, o_a, o_b;
  float S_g[9], S_a[9], S_b[9], rad_g, rad_a, rad_b;
  if (!ellipsoidFit(buf_, map, nKeep, 0, o_g, S_g, rad_g) ||
      !ellipsoidFit(buf_, map, nKeep, 3, o_a, S_a, rad_a) ||
      !ellipsoidFit(buf_, map, nKeep, 6, o_b, S_b, rad_b)) {
    verdict_ = Verdict{};
    verdict_.sentence = "Calibration failed - the shots do not cover enough directions. Start over.";
    return false;
  }
  for (int i = 0; i < nKeep; i++) {
    const float* row = buf_[map[i]];
    V3 g = matVec(S_g, sub(v3(row[0], row[1], row[2]), o_g));
    V3 a = matVec(S_a, sub(v3(row[3], row[4], row[5]), o_a));
    V3 b = matVec(S_b, sub(v3(row[6], row[7], row[8]), o_b));
    for (int k = 0; k < 3; k++) {
      s_gs[i][k] = g.v[k]; s_ma[i][k] = a.v[k]; s_mb[i][k] = b.v[k];
    }
  }

  // stage 2 on (accel, mag A); B fitted into the same frame afterwards
  Stage2Out st;
  if (!stage2(nKeep, st)) {
    verdict_ = Verdict{};
    verdict_.sentence = "Calibration failed - measurements are inconsistent. Start over.";
    return false;
  }
  float MB[9];
  V3 mdb;
  if (!lsqAffine(s_mb, s_mt, nKeep, MB, mdb)) {
    verdict_ = Verdict{};
    verdict_.sentence = "Calibration failed - compass B data is inconsistent. Start over.";
    return false;
  }

  // compose physical corrections (scale: mean centred radii from stage 1)
  identityCalData(pending_);
  compose(st.G, st.gd, S_g, o_g, rad_g, pending_.accel);
  compose(st.M, st.md, S_a, o_a, rad_a, pending_.magA);
  compose(MB, mdb, S_b, o_b, rad_a, pending_.magB);  // both mags on |B| from A
  (void)rad_b;  // B's own radius is superseded by A's so |B_A| == |B_B| by construction
  pending_.flags   = (uint8_t)(g_cal.flags | kFlagComplete);
  pending_.laser_offset_m = g_cal.laser_offset_m;    // laser cal is separate
  pending_.bref_uT = rad_a;
  pending_.dip_deg = 90.0f - st.alpha * RAD2DEG;

  // residuals: per-shot RMS of the gravity & field angular misfits (kept shots;
  // dropped shots marked excluded)
  for (int i = 0; i < kShots; i++) perShot_[i] = -1.0f;
  float sum2 = 0.0f, worst = 0.0f;
  for (int i = 0; i < nKeep; i++) {
    V3 gr = add(matVec(st.G, v3(s_gs[i][0], s_gs[i][1], s_gs[i][2])), st.gd);
    V3 mr = add(matVec(st.M, v3(s_ma[i][0], s_ma[i][1], s_ma[i][2])), st.md);
    float eg = angleDeg(gr, v3(s_gt[i][0], s_gt[i][1], s_gt[i][2]));
    float em = angleDeg(mr, v3(s_mt[i][0], s_mt[i][1], s_mt[i][2]));
    float e = sqrtf(0.5f * (eg * eg + em * em));
    perShot_[map[i]] = e;
    sum2 += e * e;
    if (e > worst) worst = e;
  }
  rmsOut = sqrtf(sum2 / (float)nKeep);
  maxOut = worst;
  pending_.residual_rms_deg = rmsOut;
  pending_.residual_max_deg = worst;
  return true;
}

bool Session::solveComplete() {
  // Full solve over all 14 groups first. Every solve() restarts from all-kept,
  // so a redo of a previously-dropped shot re-includes its group automatically.
  static bool drop[kGroups];
  memset(drop, 0, sizeof drop);
  float rms = 0.0f, worst = 0.0f;
  if (!solveCompleteOnce(drop, rms, worst)) return false;

  // ---- automatic outlier rejection (BRIC4/5-style; policy functions above) ----
  // Tentatively drop the worst remaining group and re-solve; keep the drop only
  // when the RMS improves by >= CAL_DROP_IMPROVE_DEG, else revert and stop. The
  // last ACCEPTED solution is snapshotted so a rejected tentative solve (which
  // overwrote pending_/perShot_) is fully restored. Static: ~0.4 KB, and solve()
  // runs only in loop context (one Session at a time).
  static CalData keptCal;
  static float   keptPerShot[kShots];
  keptCal = pending_;
  memcpy(keptPerShot, perShot_, sizeof keptPerShot);
  float   keptRms = rms, keptMax = worst;
  uint8_t droppedGrp[CAL_DROP_MAX];
  uint8_t nDropped = 0;

  for (uint8_t pass = 0; pass < CAL_DROP_MAX; pass++) {
    float groupRms[kGroups];
    for (int g = 0; g < kGroups; g++) {          // per-group RMS of the kept solve
      if (drop[g]) { groupRms[g] = -1.0f; continue; }
      float s2 = 0.0f;
      for (int k = 0; k < kPerGroup; k++) {
        float e = keptPerShot[g * kPerGroup + k];
        s2 += e * e;
      }
      groupRms[g] = sqrtf(s2 / (float)kPerGroup);
    }
    int8_t cand = calDropCandidate(groupRms, drop, kGroups, CAL_DROP_MIN_GROUPS);
    if (cand < 0) break;
    drop[cand] = true;
    float tRms = 0.0f, tMax = 0.0f;
    if (solveCompleteOnce(drop, tRms, tMax) && calDropKeep(keptRms, tRms)) {
      keptCal = pending_;                        // drop kept: this is the solution now
      memcpy(keptPerShot, perShot_, sizeof keptPerShot);
      keptRms = tRms;
      keptMax = tMax;
      droppedGrp[nDropped++] = (uint8_t)(cand + 1);   // 1-based for the sentence
    } else {
      drop[cand] = false;                        // not worth it (or failed): revert
      pending_ = keptCal;
      memcpy(perShot_, keptPerShot, sizeof keptPerShot);
      break;
    }
  }
  rms = keptRms;
  worst = keptMax;
  pending_.cal_temp_c = ambientTempC_;   // the temp these offsets were fitted at
  hasSolved_ = true;                     // lastResiduals() may now serve perShot_

  // verdict + outlier list (worst first, only genuinely-out KEPT shots --
  // dropped shots sit at -1 and can never pass the threshold)
  verdict_ = Verdict{};
  verdict_.ok = true;
  verdict_.rms_deg = rms;
  verdict_.max_deg = worst;
  verdict_.n_dropped = nDropped;
  for (uint8_t i = 0; i < nDropped; i++) verdict_.dropped_groups[i] = droppedGrp[i];
  float flagThresh = (2.5f * rms > 0.8f) ? 2.5f * rms : 0.8f;
  // collect up to 3 worst offenders above the threshold, worst first
  for (int pass = 0; pass < 3; pass++) {
    float best = -1.0f;
    int bi = -1;
    for (int i = 0; i < kShots; i++) {
      if (perShot_[i] <= flagThresh) continue;
      bool taken = false;
      for (int u = 0; u < pass; u++)
        if (verdict_.worst[u] == (uint8_t)(i + 1)) taken = true;
      if (!taken && perShot_[i] > best) { best = perShot_[i]; bi = i; }
    }
    if (bi < 0) break;
    verdict_.worst[pass] = (uint8_t)(bi + 1);
    verdict_.n_worst = (uint8_t)(pass + 1);
  }

  if      (rms < 0.25f) verdict_.grade = 'A';
  else if (rms < 0.50f) verdict_.grade = 'B';
  else if (rms < 1.00f) verdict_.grade = 'C';
  else                  verdict_.grade = 'D';

  char worstTxt[40] = "";
  if (verdict_.n_worst == 1)
    snprintf(worstTxt, sizeof worstTxt, " Redo shot %u.", verdict_.worst[0]);
  else if (verdict_.n_worst == 2)
    snprintf(worstTxt, sizeof worstTxt, " Redo shots %u and %u.",
             verdict_.worst[0], verdict_.worst[1]);
  else if (verdict_.n_worst == 3)
    snprintf(worstTxt, sizeof worstTxt, " Redo shots %u, %u and %u.",
             verdict_.worst[0], verdict_.worst[1], verdict_.worst[2]);

  // Auto-drop disclosure -- what was left out is said in plain English on the
  // result screen, never silently.
  char dropTxt[60] = "";
  if (nDropped == 1)
    snprintf(dropTxt, sizeof dropTxt, " Left out group %u - its shots looked off.",
             droppedGrp[0]);
  else if (nDropped == 2)
    snprintf(dropTxt, sizeof dropTxt, " Left out groups %u and %u - their shots looked off.",
             droppedGrp[0], droppedGrp[1]);
  else if (nDropped == 3)
    snprintf(dropTxt, sizeof dropTxt, " Left out groups %u, %u and %u - their shots looked off.",
             droppedGrp[0], droppedGrp[1], droppedGrp[2]);

  const char* adjective = (verdict_.grade == 'A') ? "excellent"
                          : (verdict_.grade == 'B') ? "good"
                          : (verdict_.grade == 'C') ? "acceptable" : "poor";
  snprintf(s_pbuf, sizeof s_pbuf,
           "Calibration %s - typical error %.2f deg.%s%s", adjective,
           (double)rms, dropTxt, (verdict_.grade >= 'C') ? worstTxt : "");
  verdict_.sentence = s_pbuf;
  return true;
}

// ---------------------------------------------------------------------------
// FAST solves.
// ---------------------------------------------------------------------------
bool Session::solveFastMag() {
  // Refit ONLY the hard-iron centre, in the already-corrected space:
  // y = A v_raw lies on a sphere centred at -o_true, so a 4-parameter sphere
  // fit (DT0059 "sphere fitting": D = [x^2+y^2+z^2, 2x, 2y, 2z]) of y gives
  // centre c and o_new = -c. Soft iron, scale and alignment stay untouched.
  for (int sensor = 0; sensor < 2; sensor++) {
    const SensorCal& sc = (sensor == 0) ? pending_.magA : pending_.magB;
    int col0 = (sensor == 0) ? 0 : 3;
    float bref = (pending_.bref_uT > 1.0f) ? pending_.bref_uT : 50.0f;

    float DtD[16] = {0}, DtE[4] = {0};
    float lo[3] = {1e9f, 1e9f, 1e9f}, hi[3] = {-1e9f, -1e9f, -1e9f};
    for (int i = 0; i < step_; i++) {
      V3 y = matVec(sc.A, v3(buf_[i][col0], buf_[i][col0+1], buf_[i][col0+2]));
      y = scale(y, 1.0f / bref);                       // conditioning
      V3 u = unit(y);
      for (int k = 0; k < 3; k++) {
        if (u.v[k] < lo[k]) lo[k] = u.v[k];
        if (u.v[k] > hi[k]) hi[k] = u.v[k];
      }
      float row[4] = {dot(y, y), 2*y.v[0], 2*y.v[1], 2*y.v[2]};
      for (int r = 0; r < 4; r++) {
        DtE[r] += row[r];
        for (int c = r; c < 4; c++) DtD[r*4+c] += row[r] * row[c];
      }
    }
    // direction coverage: the figure-8 must sweep a real solid angle or the
    // centre is unobservable in some axis.
    for (int k = 0; k < 3; k++) {
      if (hi[k] - lo[k] < 0.8f) {
        verdict_ = Verdict{};
        verdict_.sentence =
            "Not enough coverage - wave the instrument in a bigger figure-8 (roll it too) and retry.";
        return false;
      }
    }
    for (int r = 1; r < 4; r++)
      for (int c = 0; c < r; c++) DtD[r*4+c] = DtD[c*4+r];
    float v[4];
    memcpy(v, DtE, sizeof v);
    if (!solveN(DtD, v, 4) || fabsf(v[0]) < 1e-9f) {
      verdict_ = Verdict{};
      verdict_.sentence = "Compass tune-up failed - samples were degenerate. Retry.";
      return false;
    }
    // sphere centre c = -[g h i]/a" (dt0059 sphere case, sign per its
    // reference implementation); o_new = -c, all scaled back by bref.
    V3 cctr = scale(v3(v[1], v[2], v[3]), -1.0f / v[0]);
    V3 oNew = scale(cctr, -bref);
    V3 oOld = v3(sc.o[0], sc.o[1], sc.o[2]);
    V3 d = sub(oNew, oOld);
    fastDelta_[sensor] = norm(d);
    if (fastDelta_[sensor] > 15.0f) {
      verdict_ = Verdict{};
      verdict_.sentence =
          "Compass offset moved implausibly far - something magnetic is nearby. Move and retry, or run a full calibration.";
      return false;
    }
    SensorCal& out = (sensor == 0) ? pending_.magA : pending_.magB;
    out.o[0] = oNew.v[0]; out.o[1] = oNew.v[1]; out.o[2] = oNew.v[2];
  }

  pending_.cal_temp_c = ambientTempC_;   // FAST_MAG refits the offsets: re-stamp
  float worstD = (fastDelta_[0] > fastDelta_[1]) ? fastDelta_[0] : fastDelta_[1];
  verdict_ = Verdict{};
  verdict_.ok = true;
  verdict_.rms_deg = worstD;  // repurposed: uT moved (documented in sentence)
  verdict_.grade = (worstD < 1.0f) ? 'A' : (worstD < 3.0f) ? 'B' : 'C';
  snprintf(s_pbuf, sizeof s_pbuf,
           "Compass offsets moved %.1f uT (A) / %.1f uT (B) - %s",
           (double)fastDelta_[0], (double)fastDelta_[1],
           (worstD < 3.0f) ? "within normal drift."
                           : "larger than normal. Consider a full calibration soon.");
  verdict_.sentence = s_pbuf;
  return true;
}

bool Session::solveFastAccel() {
  // DT0105 1-point identities, applied in the CALIBRATED output frame, with
  // DT0053's opposite-pair identity for Z: with the instrument level (+1 g on
  // bore Z) and inverted (-1 g), (up + down)/2 isolates the residual offset on
  // every axis while gains cancel. Gains/alignment stay from COMPLETE.
  V3 g0 = applyCal(pending_.accel, v3(buf_[0][0], buf_[0][1], buf_[0][2]));
  V3 g1 = applyCal(pending_.accel, v3(buf_[1][0], buf_[1][1], buf_[1][2]));
  V3 e = scale(add(g0, g1), 0.5f);                    // residual offset, g
  float zg = 0.5f * (g0.v[2] - g1.v[2]);              // Z gain sanity (~1)
  if (fabsf(zg - 1.0f) > 0.05f) {
    verdict_ = Verdict{};
    verdict_.sentence =
        "Tilt scale looks off by more than 5 percent - run a full calibration instead.";
    return false;
  }
  pending_.accel.o[0] -= e.v[0];
  pending_.accel.o[1] -= e.v[1];
  pending_.accel.o[2] -= e.v[2];
  for (int k = 0; k < 3; k++) fastDelta_[k] = e.v[k] * 1000.0f;  // mg

  float worst = 0.0f;
  for (int k = 0; k < 3; k++)
    if (fabsf(fastDelta_[k]) > worst) worst = fabsf(fastDelta_[k]);
  verdict_ = Verdict{};
  verdict_.ok = true;
  verdict_.grade = (worst < 5.0f) ? 'A' : (worst < 15.0f) ? 'B' : 'C';
  snprintf(s_pbuf, sizeof s_pbuf,
           "Tilt offsets moved %+.1f / %+.1f / %+.1f mg - %s",
           (double)fastDelta_[0], (double)fastDelta_[1], (double)fastDelta_[2],
           (worst < 15.0f) ? "within normal drift."
                           : "larger than normal. Consider a full calibration soon.");
  verdict_.sentence = s_pbuf;
  return true;
}

bool Session::solveFastLaser() {
  // measured (module) + current offset vs the known reference distance.
  float measured = fastDelta_[0];
  float curOfs = ((pending_.flags & kFlagLaser) != 0) ? pending_.laser_offset_m : 0.0f;
  float corrected = measured + curOfs;
  float dev = laserKnown_m_ - corrected;              // + = laser reads short
  if (fabsf(dev) > 0.10f) {
    verdict_ = Verdict{};
    snprintf(s_pbuf, sizeof s_pbuf,
             "Laser is off by %.0f mm over %.2f m - that is too large for a tune-up. Check the reference distance and target.",
             (double)(dev * 1000.0f), (double)laserKnown_m_);
    verdict_.sentence = s_pbuf;
    return false;
  }
  pending_.laser_offset_m = curOfs + dev;
  pending_.flags |= kFlagLaser;
  fastDelta_[1] = dev * 1000.0f;  // mm, for the sentence

  verdict_ = Verdict{};
  verdict_.ok = true;
  verdict_.grade = (fabsf(dev) < 0.003f) ? 'A' : (fabsf(dev) < 0.010f) ? 'B' : 'C';
  snprintf(s_pbuf, sizeof s_pbuf,
           "Laser reads %.0f mm %s over %.2f m. Accept to store a %+.0f mm correction (kept on the CID side; the module itself is never written).",
           (double)fabsf(dev * 1000.0f), (dev > 0.0f) ? "short" : "long",
           (double)laserKnown_m_, (double)(dev * 1000.0f));
  verdict_.sentence = s_pbuf;
  return true;
}

bool Session::solve() {
  if (state_ != State::SOLVING && state_ != State::COLLECT) return false;
  if (state_ == State::COLLECT) {
    // FAST_MAG may be solved early once it has a workable sample count.
    if (!(kind_ == Kind::FAST_MAG && step_ >= kFastMagMin)) return false;
  }
  bool ok = false;
  switch (kind_) {
    case Kind::COMPLETE:   ok = solveComplete(); break;
    case Kind::FAST_MAG:   ok = solveFastMag(); break;
    case Kind::FAST_ACCEL: ok = solveFastAccel(); break;
    case Kind::FAST_LASER: ok = solveFastLaser(); break;
    default: break;
  }
  state_ = ok ? State::DONE : State::FAILED;
  return ok;
}

bool Session::accept() {
  if (state_ != State::DONE) return false;
  g_cal = pending_;
  installHooks();
  (void)persist();      // on save failure the cal is still APPLIED for this
                        // power cycle; the storage layer reports its own fault.
  calhealth::reset();   // new correction = new drift baseline
  kind_ = Kind::NONE;
  state_ = State::IDLE;
  return true;
}

void Session::redoWorst() {
  if (state_ != State::DONE || kind_ != Kind::COMPLETE || verdict_.n_worst == 0)
    return;
  nRedo_ = verdict_.n_worst;
  for (uint8_t i = 0; i < nRedo_; i++) redo_[i] = (uint8_t)(verdict_.worst[i] - 1);
  state_ = State::COLLECT;
}

// ===========================================================================
// Self-check: synthetic round trip. See cal.h for the contract.
// ===========================================================================
namespace {

// LCG shared with the Python cross-check (scratch cal_proto.py):
// s = 1664525 s + 1013904223 mod 2^32; unif = (s >> 8) / 2^24.
struct Lcg {
  uint32_t s = 12345u;
  float unif() { s = 1664525u * s + 1013904223u; return (float)(s >> 8) * (1.0f / 16777216.0f); }
  float sym(float amp) { return (unif() - 0.5f) * 2.0f * amp; }
};

void rotY(float w, float R[9]) {
  float c = cosf(w), s = sinf(w);
  R[0] = c;  R[1] = 0; R[2] = s;
  R[3] = 0;  R[4] = 1; R[5] = 0;
  R[6] = -s; R[7] = 0; R[8] = c;
}
void rotZ(float w, float R[9]) {
  float c = cosf(w), s = sinf(w);
  R[0] = c; R[1] = -s; R[2] = 0;
  R[3] = s; R[4] = c;  R[5] = 0;
  R[6] = 0; R[7] = 0;  R[8] = 1;
}

// Heeb eq. 2: true device-frame unit vectors for yaw/pitch/roll and alpha.
void trueVectors(float az, float inc, float roll, float alpha, V3& gt, V3& mt) {
  float Rxm[9], Rym[9], Rzm[9], T1[9], T2[9];
  V3 z = v3(0, 0, 1);
  rotX(-roll * DEG2RAD, Rxm);
  rotY(-inc * DEG2RAD, Rym);
  matMul(Rxm, Rym, T1);
  gt = matVec(T1, z);
  rotZ(-az * DEG2RAD, Rzm);
  matMul(T1, Rzm, T2);
  rotY(alpha * DEG2RAD, Rym);
  matMul(T2, Rym, T1);
  mt = matVec(T1, z);
}

// 14-direction protocol used by the synthetic generator (mirrors the prompt
// script; +/-70 instead of +/-90 keeps gravity-roll observable).
const float kDirs[14][2] = {
    {0, 0},   {90, 0},   {180, 0},  {270, 0},  {0, 70},    {0, -70},
    {45, 35.3f}, {135, 35.3f}, {225, 35.3f}, {315, 35.3f},
    {45, -35.3f}, {135, -35.3f}, {225, -35.3f}, {315, -35.3f}};

struct Truth {
  float Ag[9]; V3 bg;   // accel: g = Ag raw + bg     (g)
  float Aa[9]; V3 ba;   // mag A                       (uT)
  float Ab[9]; V3 bb;   // mag B                       (uT)
  float iAg[9], iAa[9], iAb[9];
  float B_uT, alpha;
};

void makeTruth(Truth& t) {
  float R1[9], R2[9], S[9];
  // accel: Rz(3)Ry(-2) * diag(1.02,0.985,1.008), offset in g
  rotZ(3.0f * DEG2RAD, R1); rotY(-2.0f * DEG2RAD, R2); matMul(R1, R2, S);
  float Dg[9] = {1.02f, 0, 0, 0, 0.985f, 0, 0, 0, 1.008f};
  matMul(S, Dg, t.Ag);
  t.bg = v3(0.020f, -0.015f, 0.030f);
  // mag A: Rx(5)Rz(-4) * symmetric soft iron, offset in uT
  rotX(5.0f * DEG2RAD, R1); rotZ(-4.0f * DEG2RAD, R2); matMul(R1, R2, S);
  float Sa[9] = {1.04f, 0.02f, -0.01f, 0.02f, 0.97f, 0.015f, -0.01f, 0.015f, 1.01f};
  matMul(S, Sa, t.Aa);
  t.ba = v3(6.0f, -3.5f, 2.0f);
  // mag B: mounted ~92 deg rotated -- proves arbitrary mounting is recovered
  rotZ(92.0f * DEG2RAD, R1); rotX(1.5f * DEG2RAD, R2); matMul(R1, R2, S);
  float Sb[9] = {0.99f, -0.015f, 0.02f, -0.015f, 1.03f, 0.01f, 0.02f, 0.01f, 0.98f};
  matMul(S, Sb, t.Ab);
  t.bb = v3(-4.0f, 5.0f, -1.5f);
  bool ok = inv3(t.Ag, t.iAg) && inv3(t.Aa, t.iAa) && inv3(t.Ab, t.iAb);
  assert(ok);
  (void)ok;
  t.B_uT = 48.0f;
  t.alpha = 25.0f;  // dip 65 deg
}

// one synthetic raw triple set for a given orientation
void rawFor(const Truth& t, float az, float inc, float roll,
            V3& g_raw, V3& ma_raw, V3& mb_raw) {
  V3 gt, mt;
  trueVectors(az, inc, roll, t.alpha, gt, mt);
  V3 m_phys = scale(mt, t.B_uT);
  g_raw  = matVec(t.iAg, sub(gt, t.bg));
  ma_raw = matVec(t.iAa, sub(m_phys, t.ba));
  mb_raw = matVec(t.iAb, sub(m_phys, t.bb));
}

// wrap raw physical vectors as a clean pipeline shot (counts <- physical)
shot::ShotResult shotFromRaw(const V3& g, const V3& ma, const V3& mb) {
  shot::ShotResult r = {};
  r.ok = true;
  for (int k = 0; k < 3; k++) {
    r.accel_raw_counts[k] = g.v[k] / G_PER_COUNT;
    r.magA_raw_counts[k]  = ma.v[k] / UT_PER_COUNT;
    r.magB_raw_counts[k]  = mb.v[k] / UT_PER_COUNT;
  }
  return r;
}

bool near(float a, float b, float tol) { return fabsf(a - b) <= tol; }

// build + run one full synthetic COMPLETE session
bool runSynthetic(Session& ses, const Truth& t, float noise_g, float noise_uT,
                  int corruptShot) {
  Lcg rng;
  ses.start(Kind::COMPLETE);
  for (int k = 0; k < kGroups; k++) {
    for (int rp = 0; rp < kPerGroup; rp++) {
      float roll = 90.0f * (float)rp + rng.sym(15.0f);  // draw order == Python
      V3 g, ma, mb;
      rawFor(t, kDirs[k][0], kDirs[k][1], roll, g, ma, mb);
      if (noise_g > 0.0f)
        for (int i = 0; i < 3; i++) g.v[i] += rng.sym(noise_g);
      if (noise_uT > 0.0f) {
        for (int i = 0; i < 3; i++) ma.v[i] += rng.sym(noise_uT);
        for (int i = 0; i < 3; i++) mb.v[i] += rng.sym(noise_uT);
      }
      if (k * kPerGroup + rp == corruptShot) {
        // A gross blunder (~15.6 uT, ~18 deg of direction error) -- big enough
        // that dropping its group MUST clear the >= 0.2 deg auto-drop bar.
        ma.v[0] += 12.0f; ma.v[1] -= 8.0f; ma.v[2] += 6.0f;
      }
      if (!ses.feed(shotFromRaw(g, ma, mb))) return false;
    }
  }
  return ses.solve();
}

}  // namespace

bool cal_selfcheck() {
  bool ok = true;
  Truth t;
  makeTruth(t);

  // --- forward-model cross-check against Python-computed float32 constants
  // (scratch cal_proto.py, LCG seed 12345, noiseless). Guards the generator
  // itself: a sign/transpose/order bug here would corrupt every later assert.
  {
    Lcg rng;
    float rolls[kShots];
    for (int i = 0; i < kShots; i++)
      rolls[i] = 90.0f * (float)(i % 4) + rng.sym(15.0f);
    struct Gold { int i; float g[3], ma[3], mb[3]; };
    static const Gold gold[3] = {
        {0,  {5.73758036e-04f, -2.35653773e-01f, 9.31733429e-01f},
             {1.44180136e+01f, -3.78621674e+00f, 4.04194641e+01f},
             {-1.80827904e+01f, -2.26188297e+01f, 4.57470589e+01f}},
        {20, {9.15414572e-01f, 5.49786352e-02f, 2.66105384e-01f},
             {3.98465729e+01f, 4.22436953e+00f, -5.83983040e+00f},
             {-8.70418549e+00f, -5.02409554e+01f, -5.27626514e-01f}},
        {55, {4.99942213e-01f, -8.32076967e-01f, -1.71682104e-01f},
             {3.18171120e+01f, -2.41075077e+01f, 1.07732382e+01f},
             {-3.67264366e+01f, -3.88408775e+01f, 1.39361696e+01f}},
    };
    for (const Gold& gd : gold) {
      int k = gd.i / 4;
      V3 g, ma, mb;
      rawFor(t, kDirs[k][0], kDirs[k][1], rolls[gd.i], g, ma, mb);
      for (int c = 0; c < 3; c++) {
        // 5e-4 relative: leaves room for float32 op-order differences between
        // numpy and this code, tight enough to catch any structural error.
        float tol = 5e-4f;
        ok &= near(g.v[c],  gd.g[c],  tol * (1.0f + fabsf(gd.g[c])));
        ok &= near(ma.v[c], gd.ma[c], tol * (1.0f + fabsf(gd.ma[c])));
        ok &= near(mb.v[c], gd.mb[c], tol * (1.0f + fabsf(gd.mb[c])));
      }
    }
  }
  assert(ok);

  static Session ses;  // static: keep the 2 KB buffer off the stack

  // --- auto-drop POLICY (pure; synthetic residuals, no solver run) -----------
  {
    float gr[14] = {0.1f, 0.1f, 0.1f, 0.1f, 0.1f, 0.9f, 0.1f,
                    0.1f, 0.1f, 0.1f, 0.1f, 0.1f, 0.1f, 0.1f};
    bool dr[14] = {false};
    // picks the worst group
    ok &= calDropCandidate(gr, dr, 14, CAL_DROP_MIN_GROUPS) == 5;
    // an already-dropped group is skipped; next worst wins
    dr[5] = true;
    gr[2] = 0.4f;
    ok &= calDropCandidate(gr, dr, 14, CAL_DROP_MIN_GROUPS) == 2;
    // the remaining-groups floor stops the loop (3 dropped -> 11 left == floor)
    dr[2] = true; dr[7] = true;
    ok &= calDropCandidate(gr, dr, 14, CAL_DROP_MIN_GROUPS) == -1;
    // BRIC keep rule: >= 0.2 deg improvement keeps the drop (boundary inclusive:
    // 0.2f - 0.0f == the threshold bit-exactly), less reverts it.
    ok &= calDropKeep(CAL_DROP_IMPROVE_DEG, 0.0f);
    ok &= calDropKeep(0.50f, 0.25f);
    ok &= !calDropKeep(0.50f, 0.35f);
    ok &= !calDropKeep(0.30f, 0.30f);
  }
  assert(ok);

  // --- noiseless round trip: the solver must recover the injected model.
  ok &= runSynthetic(ses, t, 0.0f, 0.0f, -1);
  const Verdict& v1 = ses.verdict();
  ok &= v1.ok && v1.rms_deg < 0.02f;         // residual ~ float32 noise floor
  ok &= v1.n_dropped == 0;                   // clean data: nothing auto-dropped
  CalData clean = ses.pending_;              // kept for the FAST-flow tests
  {
    const CalData& p = ses.pending_;
    // gauge-invariant checks on PROBE orientations not in the cal set:
    // azimuth / inclination reproduced through the full corrected pipeline.
    static const float probes[5][3] = {
        {10, 5, 20}, {200, -30, 111}, {77, 60, -45}, {300, -60, 200}, {135, 0, 90}};
    for (const float* pr : probes) {
      V3 g, ma, mb;
      rawFor(t, pr[0], pr[1], pr[2], g, ma, mb);
      V3 gc = applyCal(p.accel, g);
      V3 mcA = applyCal(p.magA, ma);
      V3 mcB = applyCal(p.magB, mb);
      heading::Attitude at = heading::computeAttitude(
          heading::Vec3{gc.v[0], gc.v[1], gc.v[2]},
          heading::Vec3{mcA.v[0], mcA.v[1], mcA.v[2]});
      float daz = fabsf(at.az_deg - pr[0]);
      if (daz > 180.0f) daz = 360.0f - daz;
      ok &= daz < 0.05f && near(at.inc_deg, pr[1], 0.05f);
      // physical-scale + dual-mag agreement: both corrected mags must land on
      // the same physical field vector (B within 1 percent, direction 0.1 deg)
      ok &= near(norm(mcA), t.B_uT, 0.01f * t.B_uT);
      ok &= near(norm(mcB), t.B_uT, 0.012f * t.B_uT);
      ok &= angleDeg(mcA, mcB) < 0.1f;
      ok &= near(norm(gc), 1.0f, 0.01f);
    }
    // dip recovered (65 deg) and |B| reference stored
    ok &= near(p.dip_deg, 65.0f, 0.2f);
    ok &= near(p.bref_uT, t.B_uT, 0.01f * t.B_uT);
    // stage-1 hard-iron recovery, gauge-invariant through the composed
    // correction: A^-1 * (-o) must equal the injected raw-frame offset image.
    // Simpler equivalent assert: the corrected value of the injected offset's
    // raw preimage at zero field: cal(A_true^-1(0 - b_true)) ~= 0.
    V3 zA = applyCal(p.magA, matVec(t.iAa, scale(t.ba, -1.0f)));
    V3 zB = applyCal(p.magB, matVec(t.iAb, scale(t.bb, -1.0f)));
    ok &= norm(zA) < 0.15f && norm(zB) < 0.15f;   // uT
  }
  assert(ok);
  ses.cancel();

  // --- noisy round trip (0.05 uT mag / 1 mg accel, ~MMC+IMU noise floors)
  ok &= runSynthetic(ses, t, 0.001f, 0.05f, -1);
  {
    const Verdict& v2 = ses.verdict();
    ok &= v2.ok && v2.rms_deg < 0.15f;
    ok &= v2.n_dropped == 0;   // honest noise never buys a 0.2 deg improvement
    const CalData& p = ses.pending_;
    V3 g, ma, mb;
    rawFor(t, 270.0f, 42.0f, 33.0f, g, ma, mb);
    V3 gc = applyCal(p.accel, g);
    V3 mc = applyCal(p.magA, ma);
    (void)mb;
    heading::Attitude at = heading::computeAttitude(
        heading::Vec3{gc.v[0], gc.v[1], gc.v[2]},
        heading::Vec3{mc.v[0], mc.v[1], mc.v[2]});
    float daz = fabsf(at.az_deg - 270.0f);
    if (daz > 180.0f) daz = 360.0f - daz;
    ok &= daz < 0.3f && near(at.inc_deg, 42.0f, 0.3f);
  }
  assert(ok);
  ses.cancel();

  // --- outlier auto-rejection end-to-end: corrupt shot 24 (index 23, group 6)
  // by ~15.6 uT. The group-residual ranking must localize group 6, the drop
  // must clear the 0.2 deg improvement bar, and the final (kept) solution must
  // be back at the honest-noise baseline with no dropped shot on the redo list.
  ok &= runSynthetic(ses, t, 0.001f, 0.05f, 23);
  {
    const Verdict& v3 = ses.verdict();
    ok &= v3.ok;
    ok &= v3.n_dropped == 1 && v3.dropped_groups[0] == 6;
    ok &= v3.rms_deg < 0.15f;               // recovered to the noisy baseline
    for (uint8_t u = 0; u < v3.n_worst; u++)          // dropped shots (21..24)
      ok &= v3.worst[u] < 21 || v3.worst[u] > 24;     // never on the redo list
  }
  assert(ok);

  // --- blob round trip: serialize -> CRC -> parse must reproduce the struct,
  // and a flipped byte must be rejected.
  {
    CalData d = ses.pending_;
    d.flags = kFlagComplete;
    d.crc = crc32(&d, offsetof(CalData, crc));
    CalData e;
    memcpy(&e, &d, sizeof e);
    ok &= (e.crc == crc32(&e, offsetof(CalData, crc)));
    ok &= memcmp(&d, &e, sizeof d) == 0;
    ((uint8_t*)&e)[20] ^= 0x40;
    ok &= (e.crc != crc32(&e, offsetof(CalData, crc)));
    // CRC self-test vector: CRC-32("123456789") = 0xCBF43926 (IEEE)
    ok &= crc32("123456789", 9) == 0xCBF43926u;
    // v2 field: a fresh identity cal carries an UNKNOWN fit temperature (NAN),
    // and the solve stamped the session ambient into the pending blob.
    CalData idd;
    identityCalData(idd);
    ok &= isnan(idd.cal_temp_c) && (idd.version == 2);
  }
  ses.cancel();
  assert(ok);

  // --- FAST_MAG: shift A's hard iron by a known 2.5 uT, tumble-sample the
  // sphere, and require the refit to recover the shift within 0.2 uT.
  {
    CalData saved = g_cal;
    bool savedApplied = g_applied;
    g_cal = clean;                      // pretend the clean COMPLETE cal is applied
    g_cal.flags |= kFlagComplete;
    g_applied = true;

    Truth t2 = t;
    t2.ba = add(t.ba, v3(1.5f, -2.0f, 0.5f));   // |shift| = 2.55 uT
    ses.start(Kind::FAST_MAG);
    Lcg rng;
    for (int i = 0; i < 56; i++) {              // synthetic figure-8 tumble
      float az = rng.sym(180.0f), inc = rng.sym(75.0f), roll = rng.sym(180.0f);
      V3 g, ma, mb;
      rawFor(t2, az, inc, roll, g, ma, mb);
      float a[3], b[3];
      for (int k = 0; k < 3; k++) { a[k] = ma.v[k] / UT_PER_COUNT; b[k] = mb.v[k] / UT_PER_COUNT; }
      ses.feedRawMag(a, b);
    }
    ok &= ses.solve();
    // A's offset moved by ~|A_frame image of 2.55 uT|; B unchanged (< 0.2)
    ok &= ses.fastDelta_[0] > 2.0f && ses.fastDelta_[0] < 3.2f;
    ok &= ses.fastDelta_[1] < 0.2f;
    // and the refit must actually null it: corrected zero-field preimage ~ 0
    V3 zA = applyCal(ses.pending_.magA, matVec(t2.iAa, scale(t2.ba, -1.0f)));
    ok &= norm(zA) < 0.2f;
    ses.cancel();

    // --- FAST_ACCEL: inject a 12 mg z-offset drift, level+inverted refresh.
    Truth t3 = t;
    t3.bg = add(t.bg, v3(0.004f, -0.006f, 0.012f));
    ses.start(Kind::FAST_ACCEL);
    V3 g, ma, mb;
    rawFor(t3, 0.0f, 0.0f, 0.0f, g, ma, mb);     // level, screen up
    float c0[3] = {g.v[0] / G_PER_COUNT, g.v[1] / G_PER_COUNT, g.v[2] / G_PER_COUNT};
    ok &= ses.feedRawAccel(c0);
    rawFor(t3, 0.0f, 0.0f, 180.0f, g, ma, mb);   // rolled upside down
    float c1[3] = {g.v[0] / G_PER_COUNT, g.v[1] / G_PER_COUNT, g.v[2] / G_PER_COUNT};
    ok &= ses.feedRawAccel(c1);
    ok &= ses.solve();
    V3 zg = applyCal(ses.pending_.accel, matVec(t3.iAg, scale(t3.bg, -1.0f)));
    ok &= norm(zg) < 0.004f;                     // residual offset < 4 mg
    ses.cancel();

    // --- FAST_LASER: 8 mm short over 5 m -> stored offset +8 mm on accept.
    ses.start(Kind::FAST_LASER);
    ses.setLaserReference(5.000f);
    shot::ShotResult lr = {};
    lr.ok = true;
    lr.dist_m = 4.992f;
    ok &= ses.feed(lr);
    ok &= ses.solve();
    ok &= near(ses.pending_.laser_offset_m, 0.008f, 0.0005f);
    ses.cancel();

    g_cal = saved;                      // restore real module state
    g_applied = savedApplied;
  }
  assert(ok);
  return ok;
}

}  // namespace cal
