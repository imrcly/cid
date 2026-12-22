#pragma once
#include <Arduino.h>
#include <Wire.h>
/*
 * ASM330LHHX -- ST 6-axis IMU (accel + gyro), U3, I2C addr 0x6A (SA0 = GND) on
 * bus A (Wire). Datasheet: reference/ASM330LHHXTR.pdf (DS13197 Rev 9); "DS pN" =
 * page N.
 *
 * Role in CID: static inclinometer. During a survey shot the device is held
 * still, so the accelerometer runs at the SMALLEST full-scale range (+/-2 g,
 * 0.061 mg/LSB) for best gravity resolution, behind its LPF2 at ODR/20 (~83 Hz):
 * 60 ug/rtHz typ (DS p11) gives ~0.7 mg-rms per sample. The gyro is +/-2000 dps
 * for the shot's motion cross-check, not navigation.
 *
 * Bus selection is latched at power-up from INT1 (P1.14): INT1 low or floating
 * keeps I2C on; INT1 high leaves the part I3C-only (DS p28). Firmware never
 * configures P1.14 as an output.
 */

// Scale factors for the configuration set in begin() (DS p10, Table 4 p14).
constexpr float ASM330_G_PER_LSB   = 0.061e-3f;  // +/-2 g:     0.061 mg/LSB
constexpr float ASM330_DPS_PER_LSB = 70.0e-3f;   // +/-2000 dps: 70 mdps/LSB
constexpr float ASM330_LSB_PER_C   = 256.0f;     // temperature: 256 LSB/degC, 0 LSB = 25 degC
constexpr float ASM330_TEMP_ZERO_C = 25.0f;

// --- Pure conversions (no I2C; host-testable). -------------------------------
float asm330_accel_to_g(int16_t raw);
float asm330_gyro_to_dps(int16_t raw);
float asm330_temp_to_celsius(int16_t raw);
bool  asm330_selfcheck_conversions();     // asserts hand vectors

struct ImuSample {
  int16_t accel_raw[3];  // X,Y,Z counts
  int16_t gyro_raw[3];   // X,Y,Z counts
  int16_t temp_raw;
  float   accel_g[3];    // X,Y,Z g
  float   gyro_dps[3];   // X,Y,Z deg/s
  float   temp_c;
};

class ASM330LHHX {
 public:
  explicit ASM330LHHX(TwoWire& bus);  // bus A (Wire), already begun by main

  bool begin();  // WHO_AM_I, reset, configure, power on; false+report on fail

  // One burst read of temp+gyro+accel. Both sensors run at 1667 Hz, so reads
  // spaced >= 1 ms apart return fresh samples.
  bool read(ImuSample& out);
  bool readTemperature(float& celsius);

 private:
  bool writeReg(uint8_t reg, uint8_t val);
  bool readRegs(uint8_t reg, uint8_t* buf, uint8_t n);

  TwoWire& bus_;
};
