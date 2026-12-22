#include "asm330lhhx.h"

#include <assert.h>
#include <math.h>

#include "../board.h"
#include "../errors.h"

// Registers -- ASM330LHHX DS13197 Rev 9 (DS pN = page N).
namespace {

constexpr uint8_t REG_WHO_AM_I  = 0x0F;  // fixed 6Bh (DS p51)
constexpr uint8_t REG_CTRL1_XL  = 0x10;  // accel ODR / FS / LPF2 (DS p51)
constexpr uint8_t REG_CTRL2_G   = 0x11;  // gyro ODR / FS (DS p52)
constexpr uint8_t REG_CTRL3_C   = 0x12;  // BDU, IF_INC, SW_RESET (DS p53)
constexpr uint8_t REG_CTRL8_XL  = 0x17;  // accel LPF2 cutoff (DS p57)
constexpr uint8_t REG_OUT_TEMP_L = 0x20; // burst start: temp, gyro XYZ, accel XYZ (DS p62-64)

constexpr uint8_t WHOAMI_VALUE = 0x6B;

constexpr uint8_t CTRL3_SW_RESET = 0x01;
constexpr uint8_t CTRL3_IF_INC   = 0x04;  // auto-increment for the burst (reset default 1)
constexpr uint8_t CTRL3_BDU      = 0x40;  // LSB/MSB of one word come from the same sample
// CTRL8_XL: HPCF_XL = 010 -> LPF2 cutoff ODR/20 when LPF2_XL_EN = 1 (DS p58 Table 62).
constexpr uint8_t CTRL8_LPF2_ODR_20 = 0x40;
// CTRL1_XL: ODR_XL = 1000 (1667 Hz, high performance) | FS_XL = 00 (+/-2 g) |
// LPF2_XL_EN = 1 (DS p51 Tables 43-44).
constexpr uint8_t CTRL1_XL_CFG = 0x82;
// CTRL2_G: ODR_G = 1000 (1667 Hz) | FS_G = 11 (+/-2000 dps) (DS p52 Tables 46-47).
constexpr uint8_t CTRL2_G_CFG = 0x8C;
constexpr uint32_t TURN_ON_MS = 35;  // Ton, power-down to stable output (DS p13)

bool nearly(float a, float b) { return fabsf(a - b) < 0.05f; }

int16_t le16(const uint8_t* p) { return (int16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8)); }

}  // namespace

// ---------------------------------------------------------------------------
float asm330_accel_to_g(int16_t raw)     { return raw * ASM330_G_PER_LSB; }
float asm330_gyro_to_dps(int16_t raw)    { return raw * ASM330_DPS_PER_LSB; }
float asm330_temp_to_celsius(int16_t raw) { return raw / ASM330_LSB_PER_C + ASM330_TEMP_ZERO_C; }

// Hand vectors straight from the datasheet constants.
bool asm330_selfcheck_conversions() {
  bool ok = true;
  ok &= nearly(asm330_accel_to_g(16393), 1.0f);     // 16393 * 0.061 mg = 999.97 mg
  ok &= nearly(asm330_accel_to_g(-8197), -0.5f);    // -500.0 mg
  ok &= nearly(asm330_gyro_to_dps(14286), 1000.0f); // 14286 * 70 mdps = 1000.02 dps
  ok &= nearly(asm330_gyro_to_dps(-143), -10.0f);   // -10.01 dps
  ok &= nearly(asm330_temp_to_celsius(0), 25.0f);   // 0 LSB = 25 degC (Table 4 note 3)
  ok &= nearly(asm330_temp_to_celsius(-6400), 0.0f);
  assert(ok);
  return ok;
}

// ---------------------------------------------------------------------------
ASM330LHHX::ASM330LHHX(TwoWire& bus) : bus_(bus) {}

bool ASM330LHHX::begin() {
  uint8_t id = 0;
  if (!readRegs(REG_WHO_AM_I, &id, 1) || id != WHOAMI_VALUE) {
    err::report("motion sensor", "IMU not responding (ASM330LHHX WHO_AM_I mismatch)");
    return false;
  }
  if (!writeReg(REG_CTRL3_C, CTRL3_IF_INC | CTRL3_SW_RESET)) {
    err::report("motion sensor", "IMU did not accept the reset command");
    return false;
  }
  uint8_t c3 = CTRL3_SW_RESET;
  for (uint8_t i = 0; i < 10 && (c3 & CTRL3_SW_RESET); i++) {  // the bit self-clears (DS p53)
    delay(1);
    if (!readRegs(REG_CTRL3_C, &c3, 1)) c3 = CTRL3_SW_RESET;
  }
  if (c3 & CTRL3_SW_RESET) {
    err::report("motion sensor", "IMU did not come out of reset");
    return false;
  }
  // Accel before gyro: powering the accel into high-performance mode while the gyro
  // already runs needs a six-step sequence (DS p30 section 6.1); this order avoids it.
  if (!writeReg(REG_CTRL3_C, CTRL3_BDU | CTRL3_IF_INC) ||
      !writeReg(REG_CTRL8_XL, CTRL8_LPF2_ODR_20) ||
      !writeReg(REG_CTRL1_XL, CTRL1_XL_CFG) ||
      !writeReg(REG_CTRL2_G, CTRL2_G_CFG)) {
    err::report("motion sensor", "IMU did not accept its configuration");
    return false;
  }
  delay(TURN_ON_MS);
  return true;
}

bool ASM330LHHX::read(ImuSample& out) {
  // 14 contiguous bytes: TEMP(2) GYRO_XYZ(6) ACCEL_XYZ(6), little-endian two's
  // complement (DS p62-64).
  uint8_t b[14];
  if (!readRegs(REG_OUT_TEMP_L, b, 14)) {
    err::report("motion sensor", "IMU read failed", err::Severity::WARN);
    return false;
  }
  out.temp_raw = le16(&b[0]);
  for (int i = 0; i < 3; i++) {
    out.gyro_raw[i]  = le16(&b[2 + 2 * i]);
    out.accel_raw[i] = le16(&b[8 + 2 * i]);
    out.accel_g[i]   = asm330_accel_to_g(out.accel_raw[i]);
    out.gyro_dps[i]  = asm330_gyro_to_dps(out.gyro_raw[i]);
  }
  out.temp_c = asm330_temp_to_celsius(out.temp_raw);
  return true;
}

bool ASM330LHHX::readTemperature(float& celsius) {
  uint8_t b[2];
  if (!readRegs(REG_OUT_TEMP_L, b, 2)) {
    err::report("motion sensor", "IMU temperature read failed", err::Severity::WARN);
    return false;
  }
  celsius = asm330_temp_to_celsius(le16(b));
  return true;
}

// --- I2C helpers (repeated-start read; nRF52 Wire SUSPEND/RESUME) ------------
bool ASM330LHHX::writeReg(uint8_t reg, uint8_t val) {
  bus_.beginTransmission(I2C_ADDR_ASM330LHHX);
  bus_.write(reg);
  bus_.write(val);
  return bus_.endTransmission() == 0;
}

bool ASM330LHHX::readRegs(uint8_t reg, uint8_t* buf, uint8_t n) {
  bus_.beginTransmission(I2C_ADDR_ASM330LHHX);
  bus_.write(reg);
  if (bus_.endTransmission(false) != 0) return false;      // repeated start (no stop)
  if (bus_.requestFrom((uint8_t)I2C_ADDR_ASM330LHHX, (size_t)n) != n) return false;
  for (uint8_t i = 0; i < n; i++) buf[i] = bus_.read();
  return true;
}
