#pragma once
#include <Arduino.h>
#include <Wire.h>
/*
 * MMC5983MA -- MEMSIC 3-axis AMR magnetometer (I2C, fixed addr 0x30).
 * Datasheet: reference/MMC5983MA.pdf, MEMSIC Rev A (4/3/2019). "DS pN" = page N.
 *
 * CID wires two identical parts on separate buses as a gradiometer, so this
 * class takes the TwoWire bus at construction (Wire = bus A, Wire1 = bus B) and
 * one instance serves each. SPI is ignored -- the board is I2C only (DS p1).
 *
 * SET/RESET offset cancellation is the core technique. The AMR bridge has a
 * temperature-dependent offset; a SET or RESET current pulse flips the film
 * magnetization so the field response inverts while the offset does not
 * (DS p10 theory of operation). Reading once after RESET and once after SET and
 * combining removes the offset and the fixed null-field midpoint:
 *
 *     field  = (out_SET - out_RESET) / 2      // offset-free, signed, 0-centred
 *     offset = (out_SET + out_RESET) / 2 - null   // bridge offset, diagnostic
 *
 * The +axis polarity is the one marked after a SET (DS p9), hence SET - RESET.
 *
 * SEQUENCING CONTRACT (the two coils sit ~28 mm apart -- routed U1<->U2 =
 * 28.055 mm; their SET/RESET current spikes must never overlap): pulseSet()/pulseReset() are fully blocking and
 * drive the coil only while executing, so on a single-threaded loop, pulsing
 * compass A to completion and THEN compass B guarantees no overlap. A plain
 * MEASUREMENT (TM_M) drives no coil, so the two chips' ~8 ms conversions may
 * safely run at the same time: the gradiometer pipeline pulses A then B
 * (sequential, per this contract), then triggerMeasure()s both and
 * readMeasure()s both -- overlapping the two conversion windows to roughly halve
 * the cancelled cycle. The chips are on separate I2C buses (Wire/Wire1), so even
 * their interleaved register traffic cannot collide. Sequence the two compasses
 * ONLY through these primitives (pulseSet/pulseReset + triggerMeasure/readMeasure,
 * or the blocking measureRaw = trigger + read); never wrap them so both COILS
 * pulse at once.
 *
 * Data-ready also drives an INT pin (MMC_A_INT / MMC_B_INT in board.h); wave 1
 * polls the status register instead -- see readMeasure(). INT is a later option.
 */

// --- Pure conversions (no I2C; host-testable). Fixed to the 18-bit config. ---
float mmc5983ma_counts_to_uT(int32_t signed_counts);   // offset-free counts -> uT
float mmc5983ma_tout_to_celsius(uint8_t tout);          // TOUT byte -> degC
bool  mmc5983ma_selfcheck_conversions();                // asserts hand vectors

struct MagSample {
  int32_t field_raw[3];   // X,Y,Z offset-corrected counts (calibration consumes this)
  float   field_uT[3];    // X,Y,Z microtesla
  int32_t offset_raw[3];  // extracted bridge offset, counts (readCancelled only;
                          // 0 from plain read() -- not separable there)
};

class MMC5983MA {
 public:
  // name must be a string literal (stored by pointer for err::report), e.g.
  // "compass A". bus is Wire (bus A) or Wire1 (bus B), already begun by main.
  MMC5983MA(TwoWire& bus, const char* name);

  bool begin();  // verify product ID, reset, set bandwidth, leave SET; false+report on fail

  bool read(MagSample& out);           // single conversion (streaming / TEST mode)
  bool readCancelled(MagSample& out);  // RESET+SET pair, offset-free (survey shot)
  bool readTemperature(float& celsius);

  // Explicit SET/RESET primitives + one raw conversion, for the gradiometer
  // pipeline to sequence the two compasses without overlapping coil pulses.
  void pulseSet();    // blocking: SET current pulse, then settle
  void pulseReset();  // blocking: RESET current pulse, then settle
  bool measureRaw(uint32_t raw[3]);  // trigger one measurement, return 18-bit unsigned

  // Non-blocking split of measureRaw(), so the pipeline can overlap BOTH
  // compasses' ~8 ms conversions: triggerMeasure() A, triggerMeasure() B, then
  // readMeasure() A, readMeasure() B. Safe because a conversion drives no coil
  // and the two chips are on separate buses (see the contract up top); only the
  // SET/RESET pulses must stay sequential. measureRaw() is exactly
  // triggerMeasure() + readMeasure(), so its callers are byte-for-byte unchanged.
  enum class MeasStatus : uint8_t { Ready, NotReady, Failed };
  static constexpr uint32_t kMeasTimeoutMs = 20;  // 8 ms conv @ BW=00 + margin (DS p15)

  bool       triggerMeasure();  // write TM_M, stamp the start; false on I2C bus fault
  // Poll a triggerMeasure(), blocking up to timeout_ms (measured from the
  // triggerMeasure timestamp) for MEAS_M_DONE. Ready = raw[] filled; NotReady =
  // not finished within the budget; Failed = I2C bus fault (so the caller can
  // tell "still converting" from "sensor gone").
  MeasStatus readMeasure(uint32_t raw[3], uint32_t timeout_ms = kMeasTimeoutMs);

 private:
  bool writeReg(uint8_t reg, uint8_t val);
  bool readRegs(uint8_t reg, uint8_t* buf, uint8_t n);

  TwoWire&    bus_;
  const char* name_;
  uint32_t    meas_start_ms_ = 0;  // triggerMeasure() timestamp; readMeasure()'s timeout base
};
