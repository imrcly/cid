#pragma once
#include <stdint.h>
/*
 * Heading / attitude math for a CID survey shot -- PURE, host-testable free
 * functions. No I2C, no millis, no driver includes: given calibrated vectors it
 * returns azimuth / inclination / roll. The shot pipeline (shot.cpp) feeds it
 * the averaged, mounting-corrected sensor vectors.
 *
 * Reference frame (ST DT0058 Rev 3, Figure 1 -- "reference/dt0058-...pdf"):
 *   X = laser bore / forward (points magnetic North when level, heading 0)
 *   Y = right                (points East when level, heading 0)
 *   Z = down
 * Accelerometer sign per DT0058: an axis pointing DOWN reads +1 g (right-handed
 * NED). The physical sensors do NOT sit in this frame -- the per-sensor Mount
 * below rotates each into it (see the loud TODO on the placeholders).
 *
 * Azimuth is MAGNETIC: no declination is applied (TopoDroid adds declination
 * app-side). Equations implemented are DT0058 steps 1-3, cross-checked against
 * DT0140 Rev 1 ("reference/dt0140-...pdf") which recommends atan2 as the
 * best-conditioned inverse-trig form and gives the sqrt(N) averaging rule.
 */
namespace heading {

struct Vec3 { float x, y, z; };

// 3x3 row-major axis map (entries normally in {-1,0,1}); rotates a sensor-frame
// vector into the canonical X=bore / Y=right / Z=down frame described above.
struct Mount { int8_t m[9]; };
Vec3 applyMount(const Vec3& v, const Mount& t);

// ONE coarse transform per sensor, IDENTITY by design. The real sensor->bore
// alignment is solved by the on-device calibration (core/cal.h) and lives
// INSIDE the applyMagCal/applyAccelCal corrections below (an affine cannot be
// represented by this integer axis map). The Mounts remain as a pre-calibration
// escape hatch: if hardware bring-up shows a sensor needs a gross axis flip to
// make the UNCALIBRATED attitude readable, it goes here -- and the subsequent
// COMPLETE calibration absorbs whatever remains.
extern const Mount MOUNT_MAG_A;
extern const Mount MOUNT_MAG_B;
extern const Mount MOUNT_ACCEL;

// Calibration hooks, identity until cal::begin() (or a cal::Session::accept())
// installs the solved corrections. Each acts on PHYSICAL-unit vectors (uT / g)
// in the sensor's raw frame and returns bore-frame physical vectors, so
// magnitudes stay meaningful (|B| plausibility window, |G| = 1 g).
//
// LIMITATION (deliberate, documented): the shot pipeline routes BOTH
// magnetometers through the single applyMagCal pointer, which carries the
// PRIMARY compass-A correction. Compass B's distinct correction exists as
// cal::correctMagB(); until the integration wave wires it into the B path,
// B-through-A's-cal only cancels the common-mode error (chips are matched to
// ~1% and co-oriented by layout), which the 2 uT steel threshold tolerates.
typedef Vec3 (*CalFn)(const Vec3&);
extern CalFn applyMagCal;
extern CalFn applyAccelCal;

// Tilt-compensated attitude (DT0058 steps 1-3) from calibrated, canonical-frame
// accel + mag vectors (units are free -- only ratios matter).
struct Attitude {
  float az_deg;    // magnetic azimuth, 0..360
  float inc_deg;   // inclination, -90..+90, + = bore up   (DT0058 pitch Theta)
  float roll_deg;  // roll about the bore, -180..+180       (DT0058 roll Phi)
};
Attitude computeAttitude(const Vec3& accel, const Vec3& mag);

// Shared helpers.
float norm3(const Vec3& v);
float wrap360(float deg);
// Circular mean of angles in degrees (atan2 of summed unit vectors). The
// pipeline averages VECTORS, so it never needs this; it exists for, and is
// exercised by, shot_selfcheck_math() as the correct way to average angles.
float circularMeanDeg(const float* deg, uint16_t n);

}  // namespace heading
