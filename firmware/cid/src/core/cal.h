#pragma once
#include <stdint.h>
#include <math.h>     // NAN (ambientTempC_ default)

#include "heading.h"  // heading::Vec3 (public vector type)
#include "shot.h"     // shot::ShotResult (COMPLETE / FAST_LASER input)

/*
 * On-device calibration for CID -- the whole point of this instrument is that
 * calibration needs NO external reference and NO external computer: everything
 * below runs on the nRF52840, from raw shot vectors to the stored correction.
 *
 * ---------------------------------------------------------------------------
 * What is calibrated
 * ---------------------------------------------------------------------------
 * One affine correction per sensor, acting on physical-unit vectors in the
 * sensor's raw axis frame and returning vectors in the CANONICAL BORE FRAME
 * (heading.h: X = laser bore, Y = right, Z = down):
 *
 *      v_cal = A * v_raw + o          A: 3x3 float,  o: offset vector
 *
 *   - accel:  in g,  out g   (|out| = 1 g when still)
 *   - magA/B: in uT, out uT  (|out| = local field strength)
 *
 * A folds together, per sensor: soft-iron / axis gain / cross-axis (a symmetric
 * 3x3, ST DT0059) AND the mounting rotation INCLUDING the sensor-to-laser-bore
 * alignment (the polar decomposition A = Q * S separates them: S symmetric =
 * shape, Q = alignment). o is the hard-iron / zero-g offset mapped through A.
 * Because the fine alignment lives here, heading.h's MOUNT_* matrices stay
 * identity -- see the note there.
 *
 * ---------------------------------------------------------------------------
 * COMPLETE calibration (survey grade, DistoX-class)
 * ---------------------------------------------------------------------------
 * Protocol: 14 directions x 4 rolls = 56 shots. Within each group of 4 the
 * LASER stays aimed at one fixed target while the device is rolled ~0/90/180/
 * 270 deg about the beam ("unidirectional groups"). Neither the direction nor
 * the exact roll needs to be known -- only "same target" matters.
 *
 * Solver (see cal.cpp for the full derivation and citations):
 *   Stage 1  per-sensor ellipsoid fit (ST DT0059 Rev 3) -> hard-iron offset +
 *            soft-iron symmetric 3x3; data normalized to the unit sphere for
 *            float32 conditioning.
 *   Stage 2  iterative least squares over the unidirectional groups (algorithm
 *            published by B. Heeb, "A General Calibration Algorithm for 3-Axis
 *            Compass/Clinometer Devices", CREG Journal 73, 2009) -> the full
 *            affine per sensor, magnetic dip, per-shot residuals. The group
 *            constraint is what references everything to the LASER: the only
 *            axis about which all 4 shots of a group can be pure rotations of
 *            each other is the beam itself, so the converged correction maps
 *            the physical beam axis onto canonical X.
 *   Stage 3  automatic outlier rejection (BRIC4/5-style): if re-solving without
 *            the worst 4-shot group improves the residual RMS by >= 0.2 deg the
 *            group is dropped and the loop repeats -- at most 3 groups, so at
 *            least 11 of the 14 directions always remain (comfortably above the
 *            solver's minimums; see cal.cpp). Complements the manual redo-worst
 *            flow: the verdict names any dropped group in plain English, and a
 *            redo re-solves from all 14 groups again.
 * Runs in well under a second per solve (< 1 MFLOP, ~40 iterations typical);
 * the drop loop is at most 4 solves.
 *
 * ---------------------------------------------------------------------------
 * FAST per-subsystem calibrations
 * ---------------------------------------------------------------------------
 *   FAST_MAG    hard-iron offset refresh only (soft iron + alignment kept from
 *               COMPLETE). "Wave the device in a figure-8" ~10 s while the UI
 *               streams raw compass samples in; sphere-centre refit (DT0059
 *               sphere case) in the corrected space.
 *   FAST_ACCEL  2-point zero-offset check/refresh (DT0105 1-point identities,
 *               level + inverted; DT0053 pair identity for Z). Gains kept.
 *   FAST_LASER  measured-vs-known-distance check. The stored offset changes
 *               ONLY on explicit accept(). (The M88B module also has its own
 *               measure-offset register 0x0012; CID deliberately keeps the
 *               offset on OUR side so the module always reports untouched
 *               distances -- transparency over convenience.)
 *
 * ---------------------------------------------------------------------------
 * Session state machine (UI-agnostic -- no display code in here)
 * ---------------------------------------------------------------------------
 *   start(kind) -> repeat { prompt() -> feed*(...) } -> solve() -> verdict()
 *               -> accept() | redoWorst() -> ... | cancel()
 * prompt() always returns the current plain-English instruction; progress()
 * gives step/total/percent for a progress bar. All strings are static or in a
 * static buffer owned by the Session.
 *
 * ---------------------------------------------------------------------------
 * Persistence -- versioned blob, storage::saveBlob/loadBlob (name "cal")
 * ---------------------------------------------------------------------------
 * Layout V2 (little-endian, native packing -- all fields naturally aligned;
 * sizeof == 176, static_asserted in cal.cpp):
 *
 *   offset size  field
 *        0    1  version        = 2
 *        1    1  flags          bit0: COMPLETE cal valid; bit1: laser offset valid
 *        2    2  reserved       = 0
 *        4   48  magA           SensorCal { float o[3]; float A[9]; }  (uT)
 *       52   48  magB           SensorCal                              (uT)
 *      100   48  accel          SensorCal                              (g)
 *      148    4  laser_offset_m float: add to module distance
 *      152    4  bref_uT        float: |B| at calibration time (reporting/health)
 *      156    4  dip_deg        float: magnetic dip at calibration time
 *      160    4  residual_rms_deg  float: achieved fit quality (health baseline)
 *      164    4  residual_max_deg  float
 *      168    4  cal_temp_c     float: IMU die temp when the OFFSETS were fitted
 *                               (stamped by COMPLETE and FAST_MAG accepts; NAN =
 *                               unknown). Thermal-transient awareness: offsets
 *                               are the temp-sensitive term, so main.cpp prompts
 *                               a FAST-mag refresh once the die temp has moved
 *                               far from this value.
 *      172    4  crc            CRC-32 (IEEE 802.3 reflected, poly 0xEDB88320)
 *                               over bytes [0..172)
 *
 * V2 (2026-07-12) grew V1 by cal_temp_c. V1 blobs are NOT read -- deliberately:
 * pre-production, zero fielded devices hold one (first boards are still at fab),
 * and a bench unit simply recalibrates. The version check makes a stale blob
 * read as "not calibrated" instead of misparsing.
 */

namespace cal {

// --------------------------------------------------------------------------
// Applied calibration state (module level).
// --------------------------------------------------------------------------
struct SensorCal {
  float o[3];  // offset, physical units (uT / g)
  float A[9];  // row-major 3x3
};

struct CalData {
  uint8_t   version;
  uint8_t   flags;  // bit0: complete cal valid, bit1: laser offset valid
  uint16_t  reserved;
  SensorCal magA, magB, accel;
  float     laser_offset_m;
  float     bref_uT;
  float     dip_deg;
  float     residual_rms_deg;
  float     residual_max_deg;
  float     cal_temp_c;   // IMU die temp at offset-fit time (NAN = unknown)
  uint32_t  crc;
};

static constexpr uint8_t kFlagComplete = 0x01;
static constexpr uint8_t kFlagLaser    = 0x02;

// Load the blob from storage (if present + CRC-valid) and install the heading
// hooks. Safe to call with no blob stored: hooks stay identity. Returns true
// iff a valid COMPLETE calibration was loaded and applied.
bool begin();

bool           calibrated();    // COMPLETE cal currently applied
const CalData& current();       // applied state (zeros/identity if none)
float          laserOffsetM();  // 0 until a FAST_LASER accept

// --------------------------------------------------------------------------
// Distance reference selector -- the physical datum a reported leg length is
// measured FROM, layered on top of the laser offset:
//   FLAT_BACK (default) the instrument's flat back rests on the station; the
//                       laser offset already trims the aperture-to-back gap.
//   SPIKE               a rigid spike of known length reaches a recessed
//                       station, so its length is ADDED to every reported leg.
// A wrong reference is a CONSTANT per-leg error, so it is surfaced loudly (shot
// status line + survey-verify checklist). The selection persists in its own
// small settings blob (name "distref"), NOT in the CRC-guarded cal blob -- the
// same pattern the display-units setting already uses. begin() loads it.
enum class DistRef : uint8_t { FLAT_BACK, SPIKE };

DistRef     distRef();              // active reference (default FLAT_BACK)
float       spikeLengthM();         // stored spike length, metres (default 0.30)
void        setDistRef(DistRef r);  // select + persist
void        setSpikeLengthM(float m);  // clamp [0.02, 1.00] m + persist
const char* distRefLabel();         // "flat back" / "spike 0.30 m" (static buffer)

// Additive correction applied to a reported leg length: the laser offset plus
// the spike length when SPIKE is active. The reporting paths (main.cpp) add
// this to shot::ShotResult.dist_m before it reaches the leg layer / BLE / flash
// log; the calibration path deliberately does NOT (it needs the raw module
// distance). Returns 0 with no laser cal and the flat-back default.
float       distanceCorrectionM();

// Per-sensor corrections, physical units in -> bore-frame physical units out.
// correctMagA/correctAccel are what cal installs into heading::applyMagCal /
// heading::applyAccelCal. correctMagB exists because the shot pipeline's single
// applyMagCal hook can only carry ONE mag correction (see heading.h note): the
// integration wave wires this into the compass-B path and into calhealth.
heading::Vec3 correctMagA(const heading::Vec3& uT);
heading::Vec3 correctMagB(const heading::Vec3& uT);
heading::Vec3 correctAccel(const heading::Vec3& g);

// --------------------------------------------------------------------------
// Self-check (pure math, compiled normally; run from TEST mode).
// Generates synthetic measurements from a known forward model (hard iron +
// soft iron + mount rotations + dip), cross-checked against constants computed
// independently in Python, runs the REAL solver on them and asserts recovery:
//   - probe az/inc reproduced within 0.05 deg (noiseless), 0.3 deg (noisy)
//   - residual RMS < 0.02 deg (noiseless)
//   - |B| scale within 1 percent; hard-iron offsets nulled within 0.15 uT
//   - an injected outlier shot is localized as the worst residual
//   - blob serialize -> CRC -> parse round trip; FAST flows recover injected
//     drifts (mag offset shift, accel offset drift, laser offset)
// Returns true iff every assertion passes.
// --------------------------------------------------------------------------
bool cal_selfcheck();

// --------------------------------------------------------------------------
// Calibration session.
// --------------------------------------------------------------------------
enum class Kind : uint8_t { NONE, COMPLETE, FAST_MAG, FAST_ACCEL, FAST_LASER };

enum class State : uint8_t {
  IDLE,      // no session
  COLLECT,   // feeding measurements; prompt() says what to do next
  SOLVING,   // solve() is the next call (COMPLETE: takes < 1 s)
  DONE,      // verdict() ready; accept() / redoWorst() / cancel()
  FAILED,    // solve failed; prompt() carries the reason; cancel() to leave
};

struct Progress {
  uint8_t step;     // measurements accepted so far
  uint8_t total;    // measurements wanted
  uint8_t percent;  // 0..100
};

struct Verdict {
  bool        ok;
  char        grade;         // 'A' excellent / 'B' good / 'C' acceptable / 'D' poor
  float       rms_deg;       // typical (RMS) angular error over the kept shots
  float       max_deg;       // worst kept shot
  uint8_t     n_worst;       // shots flagged for redo (0..3)
  uint8_t     worst[3];      // 1-based shot numbers, worst first
  // COMPLETE only: groups automatically left out by the outlier-rejection loop
  // (BRIC4/5-style: a group is dropped when re-solving without it improves the
  // residual by >= 0.2 deg; at most 3 groups; see cal.cpp). The sentence names
  // them in plain English; the redo list above covers only KEPT shots.
  uint8_t     n_dropped;
  uint8_t     dropped_groups[3];  // 1-based group numbers, in drop order
  const char* sentence;      // plain-English summary (static buffer)
};

class Session {
 public:
  void  start(Kind k);
  void  cancel();                        // back to IDLE, nothing changed
  Kind  kind() const { return kind_; }
  State state() const { return state_; }

  const char* prompt();                  // current instruction / status sentence
  Progress    progress() const;

  // COMPLETE: one calibration shot (uses magA/magB/accel raw counts + flags).
  // FAST_LASER: one measurement shot at the known-distance target.
  // Returns false if the measurement was rejected -- prompt() says why.
  bool feed(const shot::ShotResult& r);

  // FAST_MAG: stream raw compass counts (both chips, SET/RESET-cancelled, as in
  // ShotResult) at a few Hz while the user waves the device. Session stops
  // accepting once it has enough (progress()==100%).
  bool feedRawMag(const float magA_counts[3], const float magB_counts[3]);

  // FAST_ACCEL: one averaged, still, raw accel triple per step
  // (step 1 = level screen-up, step 2 = upside-down).
  bool feedRawAccel(const float accel_counts[3]);

  // FAST_LASER: the true target distance, set before feeding the shot.
  void setLaserReference(float known_m);

  // Ambient (IMU die) temperature for the thermal-transient log: main.cpp sets
  // it when a session starts; COMPLETE and FAST_MAG solves stamp it into the
  // blob's cal_temp_c (the temp the offsets were fitted at). NAN = unknown.
  void setAmbientTempC(float c) { ambientTempC_ = c; }

  bool solve();                          // COLLECT/SOLVING -> DONE or FAILED
  const Verdict& verdict() const { return verdict_; }

  // DONE only: apply the pending result + persist the blob. -> IDLE.
  bool accept();

  // COMPLETE + DONE only: mark the flagged worst shots for re-measurement and
  // go back to COLLECT (prompt() directs each redo). No-op if none flagged.
  void redoWorst();

  // Bench diagnostic: the last COMPLETE solve's full per-shot residual array
  // (deg), ORIGINAL 1..56 indexing; -1 marks a shot excluded by the auto-drop
  // loop. n = 0 until a COMPLETE solve has run this power cycle. Feeds the
  // TEST-mode residual CSV dump (main.cpp) -- the residual-structure evaluation
  // (accel 2nd-order term vs mag RBF) needs more than the 3 worst indices.
  const float* lastResiduals(uint8_t& n) const {
    n = hasSolved_ ? kShots : 0;
    return perShot_;
  }

 private:
  friend bool cal_selfcheck();           // reads pending_/fastDelta_ to assert

  static constexpr uint8_t kGroups = 14, kPerGroup = 4;
  static constexpr uint8_t kShots  = kGroups * kPerGroup;  // 56
  static constexpr uint8_t kFastMagMin = 30, kFastMagMax = kShots;

  Kind    kind_  = Kind::NONE;
  State   state_ = State::IDLE;
  uint8_t step_  = 0;                    // accepted measurements
  uint8_t redo_[3];                      // shot indices queued for redo
  uint8_t nRedo_ = 0;
  float   laserKnown_m_ = -1.0f;
  float   ambientTempC_ = (float)NAN;    // see setAmbientTempC()
  bool    hasSolved_ = false;            // a COMPLETE solve ran (lastResiduals)
  Verdict verdict_ = {};

  // Measurement store, unioned across kinds (largest: COMPLETE).
  //   COMPLETE : row i = [accel g x3][magA uT x3][magB uT x3]
  //   FAST_MAG : row i = [magA uT x3][magB uT x3][unused x3]
  //   FAST_ACCEL: rows 0..1 = [accel g x3] ...
  float buf_[kShots][9];

  // Pending (solved, not yet accepted) results.
  CalData pending_;
  float   perShot_[kShots];              // per-shot residual, deg (COMPLETE)
  float   fastDelta_[3];                 // FAST flows: what changed (see .cpp)

  bool solveComplete();      // drop-loop driver: full solve + auto outlier rejection
  bool solveCompleteOnce(const bool dropGroup[], float& rmsOut, float& maxOut);
  bool solveFastMag();
  bool solveFastAccel();
  bool solveFastLaser();
  const char* promptComplete();
};

}  // namespace cal
