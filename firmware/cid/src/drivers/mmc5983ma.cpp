#include "mmc5983ma.h"

#include <assert.h>
#include <math.h>

#include "../board.h"
#include "../errors.h"

// Register map and bit definitions -- MMC5983MA datasheet (DS pN = page N).
namespace {

// Registers (DS p13).
constexpr uint8_t REG_XOUT0      = 0x00;  // 0x00..0x06 = X/Y/Z out, then TOUT
constexpr uint8_t REG_TOUT       = 0x07;
constexpr uint8_t REG_STATUS     = 0x08;
constexpr uint8_t REG_INT_CTRL_0 = 0x09;
constexpr uint8_t REG_INT_CTRL_1 = 0x0A;
constexpr uint8_t REG_PRODUCT_ID = 0x2F;

constexpr uint8_t PRODUCT_ID_VALUE = 0x30;  // DS p16 reset value 0011_0000

// STATUS bits (DS p14).
constexpr uint8_t MEAS_M_DONE = 0x01;  // magnetic measurement complete
constexpr uint8_t MEAS_T_DONE = 0x02;  // temperature measurement complete

// INTERNAL CONTROL 0 command bits (DS p14-15). All self-clearing.
constexpr uint8_t TM_M     = 0x01;  // take magnetic measurement
constexpr uint8_t TM_T     = 0x02;  // take temperature measurement
constexpr uint8_t DO_SET   = 0x08;  // SET pulse   (500 ns coil current, DS p15)
constexpr uint8_t DO_RESET = 0x10;  // RESET pulse (500 ns coil current, DS p15)

// INTERNAL CONTROL 1 (DS p15).
constexpr uint8_t SW_RST = 0x80;  // soft reset; power-on time 10 ms
constexpr uint8_t BW_00  = 0x00;  // BW[1:0]=00 -> 8 ms/meas, lowest noise 0.4 mG

// 18-bit unsigned output is centred on this null-field midpoint (DS p2:
// 131072 counts at 18-bit operation).
constexpr int32_t NULL_18BIT = 131072;

// Timing. (The measurement timeout now lives in the class as
// MMC5983MA::kMeasTimeoutMs so the shot pipeline's overlapped read can share it.)
constexpr uint32_t SR_SETTLE_MS = 1;  // let the 500 ns SET/RESET pulse finish/settle

bool nearly(float a, float b) { return fabsf(a - b) < 0.05f; }

}  // namespace

// ---------------------------------------------------------------------------
// Conversions. 18-bit sensitivity is 16384 counts/G (DS p2); 1 G = 100 uT.
// ---------------------------------------------------------------------------
float mmc5983ma_counts_to_uT(int32_t signed_counts) {
  return signed_counts * (100.0f / 16384.0f);
}

// Temperature: 0.8 degC/LSB, code 0x00 = -75 degC (DS p14).
float mmc5983ma_tout_to_celsius(uint8_t tout) {
  return -75.0f + tout * 0.8f;
}

// Hand-computed vectors straight from the datasheet constants above.
bool mmc5983ma_selfcheck_conversions() {
  bool ok = true;
  // 16384 counts = 1 G = 100 uT; -8192 = -0.5 G = -50 uT (DS p2).
  ok &= nearly(mmc5983ma_counts_to_uT(16384), 100.0f);
  ok &= nearly(mmc5983ma_counts_to_uT(-8192), -50.0f);
  ok &= nearly(mmc5983ma_counts_to_uT(0), 0.0f);
  // -75 + 125*0.8 = 25 degC; code 0 = -75 degC (DS p14).
  ok &= nearly(mmc5983ma_tout_to_celsius(125), 25.0f);
  ok &= nearly(mmc5983ma_tout_to_celsius(0), -75.0f);
  assert(ok);
  return ok;
}

// ---------------------------------------------------------------------------
MMC5983MA::MMC5983MA(TwoWire& bus, const char* name) : bus_(bus), name_(name) {}

bool MMC5983MA::begin() {
  uint8_t id = 0;
  if (!readRegs(REG_PRODUCT_ID, &id, 1) || id != PRODUCT_ID_VALUE) {
    err::report(name_, "magnetometer not responding (MMC5983MA product ID mismatch)");
    return false;
  }
  // Soft reset to a known state, then wait out the 10 ms power-on time (DS p15).
  if (!writeReg(REG_INT_CTRL_1, SW_RST)) {
    err::report(name_, "magnetometer did not accept the reset command");
    return false;
  }
  delay(15);
  // Bandwidth 00 = 8 ms/measurement, the lowest-noise setting (0.4 mG RMS,
  // DS p2). Best for a hold-still averaged survey shot; shots are static.
  if (!writeReg(REG_INT_CTRL_1, BW_00)) {
    err::report(name_, "magnetometer did not accept its bandwidth setting");
    return false;
  }
  // Leave the film in a known SET state (degauss after any power-up field
  // exposure, DS p10) so a following plain read() has the marked polarity.
  // The SET write is intentionally NOT return-checked here: pulseSet() is the
  // shared gradiometer primitive (void by contract, mmc5983ma.h), any bus fault
  // is already caught by the product-ID read above, and it re-surfaces on the
  // first measureRaw() timeout.
  pulseSet();
  return true;
}

// measureRaw() is split into a non-blocking trigger and a poll-and-read so the
// gradiometer pipeline can run both compasses' 8 ms conversions concurrently
// (trigger A, trigger B, read A, read B). measureRaw() below recombines them,
// preserving the ORIGINAL blocking do-while byte-for-byte -- so read(),
// readCancelled() and the self-test are entirely unaffected.
bool MMC5983MA::triggerMeasure() {
  if (!writeReg(REG_INT_CTRL_0, TM_M)) return false;  // trigger one conversion
  meas_start_ms_ = millis();
  return true;
}

MMC5983MA::MeasStatus MMC5983MA::readMeasure(uint32_t raw[3], uint32_t timeout_ms) {
  uint8_t status = 0;
  do {
    if (millis() - meas_start_ms_ > timeout_ms) return MeasStatus::NotReady;
    if (!readRegs(REG_STATUS, &status, 1)) return MeasStatus::Failed;
  } while (!(status & MEAS_M_DONE));

  uint8_t b[7];
  if (!readRegs(REG_XOUT0, b, 7)) return MeasStatus::Failed;
  // 18-bit unsigned: [17:10] in Xout0, [9:2] in Xout1, [1:0] in XYZout2 (DS p13).
  raw[0] = ((uint32_t)b[0] << 10) | ((uint32_t)b[1] << 2) | ((b[6] >> 6) & 0x03);
  raw[1] = ((uint32_t)b[2] << 10) | ((uint32_t)b[3] << 2) | ((b[6] >> 4) & 0x03);
  raw[2] = ((uint32_t)b[4] << 10) | ((uint32_t)b[5] << 2) | ((b[6] >> 2) & 0x03);
  return MeasStatus::Ready;
}

bool MMC5983MA::measureRaw(uint32_t raw[3]) {
  if (!triggerMeasure()) return false;
  return readMeasure(raw, kMeasTimeoutMs) == MeasStatus::Ready;
}

bool MMC5983MA::read(MagSample& out) {
  uint32_t raw[3];
  if (!measureRaw(raw)) {
    err::report(name_, "magnetometer read timed out", err::Severity::WARN);
    return false;
  }
  for (int i = 0; i < 3; i++) {
    int32_t s = (int32_t)raw[i] - NULL_18BIT;  // subtract null midpoint (DS p2)
    out.field_raw[i]  = s;
    out.field_uT[i]   = mmc5983ma_counts_to_uT(s);
    out.offset_raw[i] = 0;  // no SET/RESET pair -> bridge offset not separable
  }
  return true;
}

bool MMC5983MA::readCancelled(MagSample& out) {
  uint32_t r_reset[3], r_set[3];
  // RESET first, then SET, so the sensor is left in the SET state on exit
  // (matches begin() and plain read()); the field formula is order-independent.
  pulseReset();
  if (!measureRaw(r_reset)) {
    err::report(name_, "magnetometer SET/RESET read timed out", err::Severity::WARN);
    return false;
  }
  pulseSet();
  if (!measureRaw(r_set)) {
    err::report(name_, "magnetometer SET/RESET read timed out", err::Severity::WARN);
    return false;
  }
  for (int i = 0; i < 3; i++) {
    int32_t s_set   = (int32_t)r_set[i];
    int32_t s_reset = (int32_t)r_reset[i];
    int32_t field   = (s_set - s_reset) / 2;              // offset-free (DS p9 polarity)
    int32_t offset  = (s_set + s_reset) / 2 - NULL_18BIT;  // bridge offset diagnostic
    out.field_raw[i]  = field;
    out.field_uT[i]   = mmc5983ma_counts_to_uT(field);
    out.offset_raw[i] = offset;
  }
  return true;
}

bool MMC5983MA::readTemperature(float& celsius) {
  // TM_T and TM_M must not be asserted together; issued as separate one-shots (DS p14).
  if (!writeReg(REG_INT_CTRL_0, TM_T)) {
    err::report(name_, "magnetometer temperature read failed", err::Severity::WARN);
    return false;
  }
  uint32_t t0 = millis();
  uint8_t status = 0;
  do {
    if (millis() - t0 > kMeasTimeoutMs) {
      err::report(name_, "magnetometer temperature read timed out", err::Severity::WARN);
      return false;
    }
    if (!readRegs(REG_STATUS, &status, 1)) return false;
  } while (!(status & MEAS_T_DONE));

  uint8_t tout = 0;
  if (!readRegs(REG_TOUT, &tout, 1)) return false;
  celsius = mmc5983ma_tout_to_celsius(tout);
  return true;
}

void MMC5983MA::pulseSet() {
  writeReg(REG_INT_CTRL_0, DO_SET);
  delay(SR_SETTLE_MS);
}

void MMC5983MA::pulseReset() {
  writeReg(REG_INT_CTRL_0, DO_RESET);
  delay(SR_SETTLE_MS);
}

// --- I2C helpers (repeated-start read; nRF52 Wire SUSPEND/RESUME) ------------
bool MMC5983MA::writeReg(uint8_t reg, uint8_t val) {
  bus_.beginTransmission(I2C_ADDR_MMC5983MA);
  bus_.write(reg);
  bus_.write(val);
  return bus_.endTransmission() == 0;
}

bool MMC5983MA::readRegs(uint8_t reg, uint8_t* buf, uint8_t n) {
  bus_.beginTransmission(I2C_ADDR_MMC5983MA);
  bus_.write(reg);
  if (bus_.endTransmission(false) != 0) return false;      // repeated start (no stop)
  if (bus_.requestFrom((uint8_t)I2C_ADDR_MMC5983MA, (size_t)n) != n) return false;
  for (uint8_t i = 0; i < n; i++) buf[i] = bus_.read();
  return true;
}
