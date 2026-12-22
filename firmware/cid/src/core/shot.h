#pragma once
#include <stdint.h>
/*
 * Survey-shot capture pipeline for CID.
 *
 * One call -- shot::capture() -- runs the whole magnetic-cleanliness sequence:
 *   1. refuse while USB powers the board (its current biases the compass)
 *   2. fire the laser (measure + power its rail down)
 *   3. QUIET phase: hold-still gate, then an averaged dual-magnetometer +
 *      accelerometer capture with the OLED/BLE/buzzer silenced
 *   4. compute azimuth / inclination / roll + sanity flags
 *
 * The laser must already be ON and aimed (the UI does on()/pointerOn() while the
 * operator aims); capture() owns the measure() and the off().
 *
 * ShotResult is deliberately self-contained (no BLE / storage / driver types):
 * the survey outputs feed the BLE queue and the raw vectors + flags feed the
 * flash shot-log in a later wave.
 */

class MMC5983MA;  // drivers/mmc5983ma.h  (one per I2C bus: A on Wire, B on Wire1)
class ASM330LHHX;  // drivers/asm330lhhx.h

namespace shot {

// Caller-provided hooks. The pipeline never touches the OLED / BLE / buzzer
// directly; the integrator wires these to the real subsystems.
struct Hooks {
  bool (*usbPresent)();    // true = USB cable connected -> shot refused
  void (*quietBegin)();    // OLED off, BLE paused, buzzer silenced (magnetic quiet)
  void (*quietEnd)();      // undo quietBegin()
};

// A sanity flag paired with its ready-to-report sentence (message is nullptr
// while the flag is clear).
struct Flag {
  bool        set;
  const char* message;
};

struct ShotResult {
  bool        ok;       // true = usable shot; false = refused / aborted
  const char* message;  // status sentence; abort reason, or nullptr when ok & clean

  // Survey outputs (feed the BLE queue).
  float dist_m;
  float az_deg;    // magnetic azimuth, 0..360
  float inc_deg;   // inclination, -90..+90, + = bore up
  float roll_deg;  // roll about the bore, -180..+180

  // Quality metrics.
  uint16_t laser_sq;    // module signal quality (LOWER = stronger / better)
  float    mag_sd_uT;   // worst-axis magnetic SD over the capture (compass A)
  float    accel_sd_g;  // worst-axis accel SD over the capture
  float    gyro_disagree_deg;  // accel tilt motion unexplained by the gyro (see .cpp)
  float    temp_c;      // IMU die temperature averaged over the capture (thermal log)

  // Sanity flags -- each carries its own plain-English message. Surfacing
  // priority (survey.cpp worstFlagRank + main.cpp firstWarning, keep in sync):
  // steel > field > gyro > unsteady > laser.
  Flag steel;     // ferrous / magnet gradient between compass A and B
  Flag field;     // |B| outside the plausible earth-field window
  Flag gyro;      // accel-vs-gyro tilt cross-check failed (inclination suspect)
  Flag unsteady;  // motion during the magnetic capture
  Flag laser;     // weak laser return

  // Averaged RAW vectors for the calibration / flash-log pipeline (sensor frame,
  // BEFORE mount + cal). Mags: SET/RESET-cancelled, offset-corrected counts.
  // Accel: raw counts. Stored as float to keep the average's fractional bits.
  float magA_raw_counts[3];
  float magB_raw_counts[3];
  float accel_raw_counts[3];
};

// Run the full capture. magA is on bus A (Wire), magB on bus B (Wire1), imu on
// bus A. On any refusal/abort, ok=false and message holds the reason (also sent
// to err::report). Blocking; worst case is bounded by the laser SLOW timeout
// plus the hold-still timeout (see shot.cpp for the budget).
ShotResult capture(MMC5983MA& magA, MMC5983MA& magB, ASM330LHHX& imu,
                   const Hooks& hooks);

// Pure-math self-check (compiled normally; call from TEST mode). Asserts the
// DT0058 tilt-compensated azimuth on hand vectors, the circular mean across
// 0/360, Welford vs a naive mean/SD, one gradiometer-flag trip, and the
// gyro-vs-accel tilt cross-check (still / accel transient / real rotation /
// rotation about gravity). Returns true iff every vector passes.
bool shot_selfcheck_math();

}  // namespace shot
