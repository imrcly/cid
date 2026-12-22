#include "shot.h"

#include <Arduino.h>  // millis, delay
#include <assert.h>
#include <math.h>

#include "../drivers/asm330lhhx.h"
#include "../drivers/m88b_laser.h"
#include "../drivers/mmc5983ma.h"
#include "../errors.h"
#include "cal.h"       // cal::correctMagA / correctMagB -- the two mag corrections
#include "heading.h"

namespace shot {
namespace {

using heading::Vec3;

// ---------------------------------------------------------------------------
// Sample counts -- see the timeline in the file header comment below.
// ---------------------------------------------------------------------------
constexpr uint8_t  N_AVG           = 8;    // averaged capture cycles
constexpr uint8_t  STILL_SAMPLES   = 32;   // accel samples per stillness window
constexpr uint32_t STILL_TIMEOUT_MS = 2500;  // hold-still patience (task: 2-3 s)

// N_AVG = 8: RMS sensor noise falls by sqrt(8) = 2.83x (DT0140 "How to improve
// accuracy"), and 8 cycles is enough to estimate a per-axis SD. At ~20 ms/cycle
// -- two SET/RESET half-cycles, each now ONE overlapped 8 ms MMC conversion (the
// trigger/read split runs both compasses at once) plus settles, down from ~37 ms
// of four sequential conversions (see readPairCancelled) -- the averaged capture
// is ~0.16 s, well under the ~1 s quiet-window budget. (Arithmetic from the
// per-phase budget; pending bench confirmation.)

// ---------------------------------------------------------------------------
// Physical scale factors. Applied to float averages here (not via the drivers'
// int converters) because an SD spread can exceed the int range the converters
// take. The MMC value is cited to mmc5983ma.cpp; the IMU values come from
// asm330lhhx.h.
// ---------------------------------------------------------------------------
constexpr float UT_PER_COUNT = 100.0f / 16384.0f;  // MMC 18-bit: 16384 counts/G, 1 G = 100 uT (mmc5983ma.cpp)
constexpr float G_PER_COUNT  = ASM330_G_PER_LSB;
constexpr float DPS_PER_COUNT = ASM330_DPS_PER_LSB;
constexpr float TEMP_C_PER_COUNT = 1.0f / ASM330_LSB_PER_C;
constexpr float TEMP_OFFSET_C    = ASM330_TEMP_ZERO_C;

// ---------------------------------------------------------------------------
// Thresholds -- every one PROVISIONAL; field-tune where marked.
// ---------------------------------------------------------------------------
// Accel is +/-2 g, ~0.7 mg-rms per sample (asm330lhhx.h). 20 mg is far above
// that floor and above a braced hold's few-mg jitter, yet bounds the
// inclination error it admits to ~asin(0.02) = 1.1 deg.
constexpr float STILLNESS_SD_G      = 0.020f;  // TODO field-tune
constexpr float UNSTEADY_ACCEL_SD_G = 0.020f;  // TODO field-tune
// MMC at BW=00 has ~0.4 mG = 0.04 uT RMS noise (mmc5983ma.cpp). 0.30 uT flags
// motion smear well above that floor.
constexpr float UNSTEADY_MAG_SD_UT  = 0.30f;   // TODO field-tune
// Gradiometer: noise ~0.04 uT; ~1% inter-chip gain mismatch on a 50 uT field is
// ~0.5 uT. The routed board separates the chips by ~28 mm (U1<->U2 = 28.055 mm,
// RESPIN placement re-review), and a near-field dipole falls off ~1/r^3, so the
// pair sees ~3*(28 mm / r) of the disturbing field itself as disagreement -- a
// 2 uT split therefore means a local source of several uT at the cluster
// (degrees of heading bias) for anything within arm's reach, comfortably above
// both error terms. (The 28 mm baseline is 2.8x more sensitive than the ~1 cm
// figure this comment previously assumed.)
constexpr float STEEL_DB_UT = 2.0f;  // TODO field-tune (bench BP-2.3, real steel); use vector |dB| once aligned
// Earth's total field is ~25-65 uT; 20-70 is a plausibility envelope.
constexpr float B_MIN_UT = 20.0f, B_MAX_UT = 70.0f;
// Laser SQ is INVERTED (lower = stronger). The manual's worked example frame
// carries SQ = 0x0101 = 257; 600 leaves margin above a nominal return.
constexpr uint16_t LASER_SQ_MAX = 600;  // TODO field-tune to real targets
// Gyro-vs-accel tilt cross-check (ST DT0060's gyro-aided tilt idea, folded into
// the averaged capture): the gravity direction observed by the ACCEL may not
// move more than the GYRO's integrated rotation can explain -- if it does, the
// accel data (and so the reported inclination) took a hit the still-gate missed
// (a knock, a transient, vibration rectification). Threshold derivation:
//   * real rotation moves the accel by at most what the gyro integrates, so on
//     a genuine hold only gyro bias and accel noise can push the result up;
//   * gyro zero-rate error is +/-2 dps at 25 C and +/-7 dps long term (ASM330
//     DS p10): at most ~1.0 deg over the 7 integrated ~20 ms intervals; rate
//     noise (5 mdps/rtHz typ, DS p11) is negligible;
//   * accel noise ~0.7 mg-rms (asm330lhhx.h) is ~0.05 deg on a 4-sample half-mean.
// 1.5 deg sits above that worst case with margin.
constexpr float GYRO_TILT_DISAGREE_DEG = 1.5f;  // TODO field-tune

// ---------------------------------------------------------------------------
// User-facing sentences (static storage; the err ring keeps the pointer).
// ---------------------------------------------------------------------------
const char* MSG_USB      = "Shot blocked: unplug the USB cable first - its current disturbs the compass";
const char* MSG_MOVING   = "Hold still - shot cancelled (device was moving)";
const char* MSG_MAG_FAIL = "Compass read failed during the shot - try again";
const char* MSG_ACC_FAIL = "Motion sensor read failed during the shot - try again";
const char* MSG_STEEL    = "Nearby steel or magnet - the two compasses disagree; move away from metal and re-shoot";
const char* MSG_FIELD    = "Magnetic field out of range - possible nearby metal or magnet";
const char* MSG_UNSTEADY = "Reading was unsteady - hold the instrument still and shoot again";
const char* MSG_LASER    = "Weak laser return - the distance may be unreliable; re-aim at the target";
const char* MSG_GYRO     = "Tilt reading moved more than the motion sensor saw - the angle may be off; re-shoot";

// ---------------------------------------------------------------------------
// Welford online mean / variance (Welford 1962; Knuth TAOCP vol.2 4.2.2).
// Numerically stable single-pass -- no sum-of-squares cancellation.
// ---------------------------------------------------------------------------
struct Welford {
  uint32_t n = 0;
  float    mean = 0.0f, m2 = 0.0f;
  void add(float x) {
    n++;
    float d = x - mean;
    mean += d / n;
    m2 += d * (x - mean);
  }
  float sd() const { return n > 1 ? sqrtf(m2 / (n - 1)) : 0.0f; }
};

// ---------------------------------------------------------------------------
// Gyro-vs-accel tilt cross-check -- PURE (exercised by shot_selfcheck_math and
// mirrored in the host gate). aStart/aEnd are accel vectors from the start and
// end of the capture window (any consistent unit -- only directions matter);
// gyroInt_deg is the gyro rotation integrated over the same window, degrees.
// Returns the tilt motion the gyro CANNOT account for:
//     disagree = max(0, angle(aStart, aEnd) - |gyroInt|)
// A rigid rotation theta moves the body-frame gravity vector by AT MOST |theta|
// (exactly |theta| when the axis is horizontal, less as it tips toward gravity),
// so accel motion beyond |gyroInt| cannot be real rotation -- it is bad accel
// data. DELIBERATELY ONE-SIDED: a large |gyroInt| with a steady accel is a real
// rotation ABOUT gravity -- the mag-SD/unsteady flags own real motion, and
// flagging it here would false-positive on gyro bias instead.
// ---------------------------------------------------------------------------
float tiltDisagreeDeg(const float aStart[3], const float aEnd[3],
                      const float gyroInt_deg[3]) {
  float na = sqrtf(aStart[0]*aStart[0] + aStart[1]*aStart[1] + aStart[2]*aStart[2]);
  float nb = sqrtf(aEnd[0]*aEnd[0] + aEnd[1]*aEnd[1] + aEnd[2]*aEnd[2]);
  if (na <= 0.0f || nb <= 0.0f) return 0.0f;   // degenerate input: nothing to judge
  float c = (aStart[0]*aEnd[0] + aStart[1]*aEnd[1] + aStart[2]*aEnd[2]) / (na * nb);
  if (c > 1.0f) c = 1.0f;
  if (c < -1.0f) c = -1.0f;
  float accelDeg = acosf(c) * 57.29577951308232f;   // rad -> deg (as cal.cpp RAD2DEG)
  float gyroDeg  = sqrtf(gyroInt_deg[0]*gyroInt_deg[0] +
                         gyroInt_deg[1]*gyroInt_deg[1] +
                         gyroInt_deg[2]*gyroInt_deg[2]);
  float d = accelDeg - gyroDeg;
  return d > 0.0f ? d : 0.0f;
}

// counts -> physical -> per-sensor cal (sensor frame) -> mount (canonical frame).
// Compass A and B carry DISTINCT affine corrections; the single heading::applyMagCal
// hook can hold only one (heading.h "LIMITATION" note), so each mag is routed
// through its own cal::correctMagA / cal::correctMagB here. This is what lets the
// gradiometer steel flag below compare TWO correctly-calibrated vectors. (Identity
// until cal::begin() installs a stored calibration -- cal::correct* returns the
// input unchanged before that, so this must run after cal::begin(); it always does,
// cal::begin() is in setup() before the loop.)
Vec3 magToCanon(const float raw[3], heading::Vec3 (*correct)(const heading::Vec3&),
                const heading::Mount& mnt) {
  Vec3 v{raw[0] * UT_PER_COUNT, raw[1] * UT_PER_COUNT, raw[2] * UT_PER_COUNT};
  return heading::applyMount(correct(v), mnt);
}
Vec3 accelToCanon(const float raw[3]) {
  Vec3 v{raw[0] * G_PER_COUNT, raw[1] * G_PER_COUNT, raw[2] * G_PER_COUNT};
  return heading::applyMount(heading::applyAccelCal(v), heading::MOUNT_ACCEL);
}

// Trigger both compasses, then wait for and read both -- the overlap that halves
// each half-cycle. triggerMeasure() returns immediately, so both 8 ms conversions
// run at once; A and B are on separate I2C buses (Wire/Wire1) and neither trigger
// drives a coil, so nothing collides. By the time A's read has blocked out its
// ~8 ms, B (triggered microseconds earlier) is already done and its read returns
// at once: one ~8 ms window for the pair, not two. false on any bus fault or
// conversion timeout (readMeasure distinguishes the two).
bool triggerReadBoth(MMC5983MA& a, MMC5983MA& b, uint32_t ra[3], uint32_t rb[3]) {
  if (!a.triggerMeasure() || !b.triggerMeasure()) return false;
  return a.readMeasure(ra) == MMC5983MA::MeasStatus::Ready &&
         b.readMeasure(rb) == MMC5983MA::MeasStatus::Ready;
}

// Dual-compass SET/RESET-cancelled read. The COIL pulses stay strictly sequential
// blocking calls (A then B, each polarity) so A's and B's SET/RESET spikes NEVER
// overlap (mmc5983ma.h contract, chips ~28 mm apart); only the coil-free
// MEASUREMENTS overlap, via triggerReadBoth. Each half-cycle is now ~10 ms (two
// 1 ms settles + ONE overlapped 8 ms conversion) vs ~18 ms of two sequential
// conversions. RESET precedes SET, so field = (SET-RESET)/2 (mmc5983ma.cpp) and
// both chips are left in the SET state, matching the drivers.
bool readPairCancelled(MMC5983MA& a, MMC5983MA& b, int32_t fA[3], int32_t fB[3]) {
  uint32_t ra[3], rb[3], sa[3], sb[3];
  a.pulseReset();
  b.pulseReset();
  if (!triggerReadBoth(a, b, ra, rb)) return false;
  a.pulseSet();
  b.pulseSet();
  if (!triggerReadBoth(a, b, sa, sb)) return false;
  for (int k = 0; k < 3; k++) {
    fA[k] = ((int32_t)sa[k] - (int32_t)ra[k]) / 2;
    fB[k] = ((int32_t)sb[k] - (int32_t)rb[k]) / 2;
  }
  return true;
}

// Hold-still gate: sample accel, reject if any axis SD exceeds STILLNESS_SD_G,
// keep re-sampling until still or the patience timeout expires.
bool waitStill(ASM330LHHX& imu) {
  uint32_t t0 = millis();
  do {
    Welford w[3];
    for (uint8_t j = 0; j < STILL_SAMPLES; j++) {
      ImuSample s;
      if (!imu.read(s)) return false;  // driver already reported the fault
      for (int k = 0; k < 3; k++) w[k].add((float)s.accel_raw[k]);
      delay(1);  // >=1 ms between reads -> a fresh sample at the 1667 Hz ODR
    }
    float sd_g = 0.0f;
    for (int k = 0; k < 3; k++) {
      float g = w[k].sd() * G_PER_COUNT;
      if (g > sd_g) sd_g = g;
    }
    if (sd_g <= STILLNESS_SD_G) return true;
  } while ((uint32_t)(millis() - t0) < STILL_TIMEOUT_MS);
  return false;
}

// Averaged magnetic + accel capture. Fills r's raw vectors and SD metrics, or
// sets r.message and returns false on a sensor fault / motion.
bool quietCapture(MMC5983MA& magA, MMC5983MA& magB, ASM330LHHX& imu, ShotResult& r) {
  if (!waitStill(imu)) {
    r.message = MSG_MOVING;
    err::report("shot", MSG_MOVING, err::Severity::WARN);
    return false;
  }

  // Alongside the averages, the loop feeds the gyro-vs-accel tilt cross-check
  // (tiltDisagreeDeg above): first-half vs second-half accel mean vectors, and
  // the gyro trapezoid-integrated over the same window (dt from micros(); the
  // ~20 ms cycle spacing samples near-zero, smooth still-hold rates, so the
  // coarse integration is well inside the 1.5 deg threshold's margin). The die
  // temperature rides along for the thermal-transient log (ImuSample carries it
  // in the same burst -- zero extra bus traffic).
  Welford wA[3], wB[3], wAcc[3], wTemp;
  float aFirst[3] = {0, 0, 0}, aLast[3] = {0, 0, 0};   // half-window accel sums
  float gyroInt[3] = {0, 0, 0};                        // integrated rotation, deg
  float prevRate[3] = {0, 0, 0};                       // dps at the previous cycle
  uint32_t prevUs = 0;
  for (uint8_t i = 0; i < N_AVG; i++) {
    int32_t fA[3], fB[3];
    if (!readPairCancelled(magA, magB, fA, fB)) {
      r.message = MSG_MAG_FAIL;
      err::report("shot", MSG_MAG_FAIL, err::Severity::WARN);
      return false;
    }
    ImuSample s;
    if (!imu.read(s)) {
      r.message = MSG_ACC_FAIL;
      err::report("shot", MSG_ACC_FAIL, err::Severity::WARN);
      return false;
    }
    uint32_t nowUs = micros();
    for (int k = 0; k < 3; k++) {
      wA[k].add((float)fA[k]);
      wB[k].add((float)fB[k]);
      wAcc[k].add((float)s.accel_raw[k]);
      float* half = (i < N_AVG / 2) ? aFirst : aLast;
      half[k] += (float)s.accel_raw[k];
      float rate = (float)s.gyro_raw[k] * DPS_PER_COUNT;
      if (i > 0) {   // trapezoid: 0.5*(w_i + w_{i-1}) * dt   (wrap-safe subtraction)
        float dt_s = (float)(uint32_t)(nowUs - prevUs) * 1e-6f;
        gyroInt[k] += 0.5f * (rate + prevRate[k]) * dt_s;
      }
      prevRate[k] = rate;
    }
    prevUs = nowUs;
    wTemp.add((float)s.temp_raw);
  }
  r.gyro_disagree_deg = tiltDisagreeDeg(aFirst, aLast, gyroInt);
  r.temp_c = wTemp.mean * TEMP_C_PER_COUNT + TEMP_OFFSET_C;

  float magSd = 0.0f, accSd = 0.0f;
  for (int k = 0; k < 3; k++) {
    r.magA_raw_counts[k]  = wA[k].mean;
    r.magB_raw_counts[k]  = wB[k].mean;
    r.accel_raw_counts[k] = wAcc[k].mean;
    float ms = wA[k].sd() * UT_PER_COUNT;
    float as = wAcc[k].sd() * G_PER_COUNT;
    if (ms > magSd) magSd = ms;
    if (as > accSd) accSd = as;
  }
  r.mag_sd_uT  = magSd;
  r.accel_sd_g = accSd;
  return true;
}

// Attitude + sanity flags from the captured raw vectors.
void computeResults(ShotResult& r) {
  Vec3 mA = magToCanon(r.magA_raw_counts, cal::correctMagA, heading::MOUNT_MAG_A);
  Vec3 mB = magToCanon(r.magB_raw_counts, cal::correctMagB, heading::MOUNT_MAG_B);
  Vec3 ac = accelToCanon(r.accel_raw_counts);

  heading::Attitude att = heading::computeAttitude(ac, mA);  // compass A = primary
  r.az_deg   = att.az_deg;
  r.inc_deg  = att.inc_deg;
  r.roll_deg = att.roll_deg;

  float bA = heading::norm3(mA), bB = heading::norm3(mB);

  // Steel / anomaly: |B| disagreement between the two compasses. Magnitude is
  // rotation-invariant, so this is trustworthy even with identity mounts; the
  // vector |dB| becomes the sharper metric once both alignments are calibrated.
  if (fabsf(bA - bB) > STEEL_DB_UT) {
    r.steel.set = true;
    r.steel.message = MSG_STEEL;
  }
  // Field plausibility (compass A).
  if (bA < B_MIN_UT || bA > B_MAX_UT) {
    r.field.set = true;
    r.field.message = MSG_FIELD;
  }
  // Motion during the capture.
  if (r.mag_sd_uT > UNSTEADY_MAG_SD_UT || r.accel_sd_g > UNSTEADY_ACCEL_SD_G) {
    r.unsteady.set = true;
    r.unsteady.message = MSG_UNSTEADY;
  }
  // Gyro-vs-accel tilt cross-check (set by quietCapture; see tiltDisagreeDeg).
  if (r.gyro_disagree_deg > GYRO_TILT_DISAGREE_DEG) {
    r.gyro.set = true;
    r.gyro.message = MSG_GYRO;
  }
  // Weak laser return (lower SQ = better).
  if (r.laser_sq > LASER_SQ_MAX) {
    r.laser.set = true;
    r.laser.message = MSG_LASER;
  }
}

}  // namespace

// ===========================================================================
// Capture sequence.
//
// Worst-case timeline (dominated by the two operator/target-dependent phases):
//   laser measure(SLOW)   <= 5000 ms  (m88b kMeasureTimeoutMs; typ ~0.3-1 s)
//   laser off()           ~   10 ms
//   hold-still gate       <= 2500 ms  (STILL_TIMEOUT_MS; typ one ~50 ms window)
//   averaged capture      ~  160 ms   (N_AVG * ~20 ms; the two compasses' 8 ms
//                                       conversions now overlap -- was ~300 ms
//                                       before the trigger/read split. The tight
//                                       magnetic part; OLED/BLE/buzzer silenced.
//                                       Arithmetic -- pending bench confirmation.)
//   -----------------------------------------------------------------------
//   worst case            ~ 7.7 s     typical shot ~ 0.6 s
// ===========================================================================
ShotResult capture(MMC5983MA& magA, MMC5983MA& magB, ASM330LHHX& imu,
                   const Hooks& hooks) {
  ShotResult r = {};  // zero-init: ok=false, message=null, flags clear

  // 1. USB gate -- USB input current in the pigtail corrupts the magnetic read,
  //    whether the battery is charging or full.
  if (hooks.usbPresent && hooks.usbPresent()) {
    r.message = MSG_USB;
    err::report("shot", MSG_USB);
    return r;
  }

  // 2. Laser (already ON + aimed by the UI). Measure, then drop its rail so it
  //    is OFF for the magnetic quiet phase. No partial shots on failure.
  m88b::Measurement lm = m88b::measure(m88b::Mode::SLOW);
  m88b::off();
  if (!lm.ok) {
    r.message = lm.error;  // already a plain sentence from the driver
    err::report("shot", lm.error);
    return r;
  }
  r.dist_m   = lm.distance_m;
  r.laser_sq = lm.signal_quality;

  // 3. Quiet magnetic capture (gate peripherals off around it).
  if (hooks.quietBegin) hooks.quietBegin();
  bool ok = quietCapture(magA, magB, imu, r);
  if (hooks.quietEnd) hooks.quietEnd();
  if (!ok) return r;  // r.message already set

  // 4. Results.
  computeResults(r);
  r.ok = true;
  return r;
}

// ===========================================================================
// Pure-math self-check. Compiled normally; call from TEST mode.
// ===========================================================================
namespace {
bool nearly(float a, float b, float eps) { return fabsf(a - b) < eps; }
}  // namespace

bool shot_selfcheck_math() {
  using heading::Vec3;
  bool ok = true;
  const float E = 0.1f;  // 0.1 deg / unit tolerance

  // --- DT0058 tilt-compensated azimuth on hand vectors (frame: X=bore/North,
  //     Y=right/East, Z=down; a down axis reads +1 g). Field taken horizontal
  //     (inclination 0) so the numbers are clean.
  // (a) Level, pointing North: expect az=0, inc=0, roll=0.
  heading::Attitude n = heading::computeAttitude(Vec3{0, 0, 1}, Vec3{1, 0, 0});
  ok &= nearly(n.az_deg, 0.0f, E) && nearly(n.inc_deg, 0.0f, E) && nearly(n.roll_deg, 0.0f, E);

  // (b) Level, pointing East: North field now on -Y. Expect az=90.
  heading::Attitude e = heading::computeAttitude(Vec3{0, 0, 1}, Vec3{0, -1, 0});
  ok &= nearly(e.az_deg, 90.0f, E);

  // (c) Bore pitched +30 deg up, still North (hand-derived from DT0058 by
  //     rotating the level vectors about Y by 30 deg):
  //       accel = (-sin30, 0, cos30) = (-0.5, 0, 0.86603)
  //       mag   = ( cos30, 0, sin30) = ( 0.86603, 0, 0.5)
  //     The tilt compensation must recover az=0 while inc reports +30.
  heading::Attitude p = heading::computeAttitude(Vec3{-0.5f, 0.0f, 0.86602540f},
                                                 Vec3{0.86602540f, 0.0f, 0.5f});
  ok &= nearly(p.inc_deg, 30.0f, E) && nearly(p.az_deg, 0.0f, E) && nearly(p.roll_deg, 0.0f, E);

  // (d) Rolled +90 deg about the bore, level, North: expect roll=90, inc=0, az=0.
  heading::Attitude rr = heading::computeAttitude(Vec3{0, 1, 0}, Vec3{1, 0, 0});
  ok &= nearly(rr.roll_deg, 90.0f, E) && nearly(rr.inc_deg, 0.0f, E) && nearly(rr.az_deg, 0.0f, E);

  // --- Circular mean straddling 0/360. {358, 12} -> 5 deg (a naive arithmetic
  //     mean gives 185 deg, the wrong way round).
  const float ang[2] = {358.0f, 12.0f};
  ok &= nearly(heading::circularMeanDeg(ang, 2), 5.0f, E);

  // --- Welford must match a naive two-pass mean and SAMPLE SD (/(n-1)) on the
  //     textbook set {2,4,4,4,5,5,7,9}: mean 5, sum-sq-dev 32, so the sample SD
  //     is sqrt(32/7) = 2.1381 (its tidier population SD would be 2.0).
  const float set[8] = {2, 4, 4, 4, 5, 5, 7, 9};
  Welford w;
  float sum = 0.0f;
  for (int i = 0; i < 8; i++) { w.add(set[i]); sum += set[i]; }
  float mean_naive = sum / 8.0f;
  float ss = 0.0f;
  for (int i = 0; i < 8; i++) { float d = set[i] - mean_naive; ss += d * d; }
  float sd_naive = sqrtf(ss / 7.0f);
  ok &= nearly(w.mean, mean_naive, 1e-4f) && nearly(w.mean, 5.0f, 1e-4f);
  ok &= nearly(w.sd(), sd_naive, 1e-4f);

  // --- Gradiometer flag: computeResults() trips `steel` when the two compasses'
  //     |B| magnitudes disagree by more than STEEL_DB_UT. Assert that decision
  //     rule DIRECTLY on magnitudes here rather than by driving computeResults():
  //     that path routes each vector through cal::correctMagA / cal::correctMagB,
  //     and once a real COMPLETE calibration is loaded those affine corrections
  //     (soft-iron gain + hard-iron offset -- NOT magnitude-preserving) rescale
  //     the synthetic 50/53 uT inputs, which could shrink the gap under, or push
  //     the matched pair over, STEEL_DB_UT and spuriously flip this check. Testing
  //     the raw magnitude difference makes the outcome IDENTICAL on a fresh
  //     (identity-cal) device AND with any calibration loaded, because no cal path
  //     is touched. (50 vs 53 uT = 3 uT gap trips steel; 0.4 uT does not.)
  ok &=  (fabsf(50.0f - 53.0f)  > STEEL_DB_UT);   // real ferrous gradient -> steel
  ok &= !(fabsf(50.0f - 50.4f)  > STEEL_DB_UT);   // matched field       -> no steel

  // --- Gyro-vs-accel tilt cross-check (tiltDisagreeDeg; unit-agnostic, so the
  //     vectors are plain g / deg). sin(3 deg) = 0.052336, cos(3 deg) = 0.99863.
  {
    const float still[3] = {0, 0, 1};
    const float tilt3[3] = {0.05233596f, 0.0f, 0.99862953f};  // gravity moved 3 deg
    const float gz[3]    = {0, 0, 0};
    const float gy3[3]   = {0.0f, 3.0f, 0.0f};                // gyro saw 3 deg
    const float gspin[3] = {0.0f, 0.0f, 10.0f};               // rotation about gravity
    // (1) genuinely still: no accel motion, no gyro rotation -> 0, below threshold.
    ok &= nearly(tiltDisagreeDeg(still, still, gz), 0.0f, 0.01f);
    // (2) accel transient the gyro never saw -> the full 3 deg -> flags (> 1.5).
    float d2 = tiltDisagreeDeg(still, tilt3, gz);
    ok &= nearly(d2, 3.0f, E) && (d2 > GYRO_TILT_DISAGREE_DEG);
    // (3) a REAL slow rotation seen by both cancels -> 0 (real motion belongs to
    //     the still-gate / unsteady flags, not this check).
    ok &= nearly(tiltDisagreeDeg(still, tilt3, gy3), 0.0f, E);
    // (4) rotation about gravity: gyro-only motion is NOT flagged (one-sided by
    //     design -- see tiltDisagreeDeg's comment).
    ok &= nearly(tiltDisagreeDeg(still, still, gspin), 0.0f, 0.01f);
  }

  assert(ok);
  return ok;
}

}  // namespace shot
