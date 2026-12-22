#include "heading.h"

#include <math.h>

namespace heading {

static const float RAD2DEG = 57.29577951f;

// Identity BY DESIGN: the fine sensor->bore alignment is solved on device and
// carried inside the cal hooks below (see heading.h + core/cal.h). These stay
// as coarse pre-calibration axis maps only.
const Mount MOUNT_MAG_A = {{1, 0, 0, 0, 1, 0, 0, 0, 1}};
const Mount MOUNT_MAG_B = {{1, 0, 0, 0, 1, 0, 0, 0, 1}};
const Mount MOUNT_ACCEL = {{1, 0, 0, 0, 1, 0, 0, 0, 1}};

static Vec3 identityCal(const Vec3& v) { return v; }
CalFn applyMagCal   = identityCal;
CalFn applyAccelCal = identityCal;

Vec3 applyMount(const Vec3& v, const Mount& t) {
  return Vec3{
      t.m[0] * v.x + t.m[1] * v.y + t.m[2] * v.z,
      t.m[3] * v.x + t.m[4] * v.y + t.m[5] * v.z,
      t.m[6] * v.x + t.m[7] * v.y + t.m[8] * v.z};
}

float norm3(const Vec3& v) { return sqrtf(v.x * v.x + v.y * v.y + v.z * v.z); }

float wrap360(float d) {
  d = fmodf(d, 360.0f);
  if (d < 0.0f) d += 360.0f;
  return d;
}

// DT0058 Rev 3, steps 1-3. Gx/Gy/Gz = accel; Bx/By/Bz = mag; both canonical.
Attitude computeAttitude(const Vec3& a, const Vec3& m) {
  // Step 1 -- roll about the bore.  Phi = atan2(Gy, Gz).
  float phi  = atan2f(a.y, a.z);
  float sphi = sinf(phi), cphi = cosf(phi);

  // Step 2 -- inclination (pitch).  Gz2 = Gy*sinPhi + Gz*cosPhi, which equals
  // +sqrt(Gy^2+Gz^2) >= 0, so atan2(-Gx, Gz2) is DT0058's atan(-Gx/Gz2) with the
  // +/-90 deg singularity resolved for free (DT0140 endorses atan2 as the
  // best-conditioned, discontinuity-free form). Range is exactly [-90, +90].
  float gz2    = a.y * sphi + a.z * cphi;
  float theta  = atan2f(-a.x, gz2);
  float stheta = sinf(theta), ctheta = cosf(theta);

  // Step 3 -- tilt-compensated magnetic heading.  Psi = atan2(By2, Bx3).
  float by2 = m.z * sphi - m.y * cphi;
  float bz2 = m.y * sphi + m.z * cphi;
  float bx3 = m.x * ctheta + bz2 * stheta;
  float psi = atan2f(by2, bx3);

  return Attitude{wrap360(psi * RAD2DEG), theta * RAD2DEG, phi * RAD2DEG};
}

float circularMeanDeg(const float* deg, uint16_t n) {
  float s = 0.0f, c = 0.0f;
  for (uint16_t i = 0; i < n; i++) {
    s += sinf(deg[i] / RAD2DEG);
    c += cosf(deg[i] / RAD2DEG);
  }
  return wrap360(atan2f(s, c) * RAD2DEG);
}

}  // namespace heading
